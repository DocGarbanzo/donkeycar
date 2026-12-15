"""
Build a donkey car from a car yaml file.

A car yaml file lists the parts of the vehicle loop in the order they run.
Parts exchange data only through vehicle memory, by their `inputs`,
`outputs` and `run_condition` keys.  Objects that are not parts but that
several parts use, such as a PID controller or a tub, are `resources`: the
yaml declares them once by name and parts receive them as arguments.

    description: what this car does
    options:                  # command line options of `donkey drive`
      model: null             # --model VALUE
      js: false               # --js
    values:                   # derived once, in order, as val.NAME
      model_type: = opt.type or cfg.DEFAULT_MODEL_TYPE
    memory:                   # values in memory before the first loop
      user/mode: user
    loop:                     # arguments of Vehicle.start()
      rate_hz: = cfg.DRIVE_LOOP_HZ
      max_loop_count: = cfg.MAX_LOOPS
    resources:
      - name: pid
        type: transform.PIDController
        arguments: {p: = cfg.PID_P}
    parts:
      - include: common/web_controller.yaml
        enable: not opt.js
      - type: camera.PiCamera
        name: camera
        enable: cfg.CAMERA_TYPE == 'PICAM'
        arguments: {image_w: = cfg.IMAGE_W, image_h: = cfg.IMAGE_H}
        outputs: [cam/image_array]
        threaded: true
      - resource: pid         # adds the resource itself to the loop
        inputs: [cte]
        outputs: [pilot/angle]

A string value that starts with '=' is a Python expression.  `enable` is
always an expression.  Expressions see these names:

    cfg     the car configuration
    opt     the options of this run
    val     the values of the `values` block, derived once from cfg and
            opt, for example `val.model_type`
    memory  the vehicle memory
    res     the resources made so far (not in `enable`, `inputs`,
            `outputs`, `threaded` and `run_condition`, which are known
            before anything is made)
    fn      the plan functions registered with factory.plan_function

A dictionary value with a `type` key is made by the part factory and passed
as an object, for example a pin inside an actuator.

A list item {enable: <expression>, items: [...]} adds its items to the list
only if the expression is true, for example the keys a tub records:

    inputs: [cam/image_array, {enable: cfg.HAVE_ODOM, items: [enc/speed]}]

The items may also be an expression that gives a list:

    inputs: [{enable: true, items: "= cfg.KEYS.split(',')"}, cam/image_array]
"""
import logging
import os
import re
from dataclasses import dataclass, field
from types import SimpleNamespace
from typing import Any, Callable

import yaml

from donkeycar.assembly import factory
from donkeycar.config import TEMPLATES_PATH
from donkeycar.memory import Memory
from donkeycar.vehicle import Vehicle

logger = logging.getLogger(__name__)

EXPRESSION_PREFIX = '='
TOP_KEYS = {'description', 'options', 'values', 'memory', 'loop',
            'resources', 'parts'}
INCLUDED_KEYS = {'description', 'resources', 'parts'}
PART_KEYS = {'name', 'type', 'resource', 'arguments', 'inputs', 'outputs',
             'threaded', 'run_condition', 'enable'}
RESOURCE_KEYS = {'name', 'type', 'arguments', 'enable'}
INCLUDE_KEYS = {'include', 'enable'}
NESTED_KEYS = {'type', 'arguments'}
LOOP_KEYS = {'rate_hz', 'max_loop_count'}
CONDITIONAL_KEYS = {'enable', 'items'}
RESOURCE_NAME = re.compile(r'\bres\.([A-Za-z_]\w*)')
SAFE_BUILTINS = {f.__name__: f for f in (
    abs, all, any, bool, dict, float, getattr, hasattr, int, isinstance,
    len, list, max, min, round, set, sorted, str, tuple)}


@dataclass
class PartPlan:
    """ One part of the loop, as the yaml describes it. """
    name: str
    entry: dict[str, Any]
    inputs: list[str]
    outputs: list[str]
    threaded: bool
    run_condition: str | None
    resources: list[str]


@dataclass
class CarPlan:
    """
    The parts and resources of a car yaml file for one set of options, in
    loop order, before any object is made.
    """
    car_file: str
    resources: list[dict[str, Any]]
    parts: list[PartPlan]
    initial_memory: dict[str, Any]

    def resource_users(self) -> dict[str, list[str]]:
        """ The parts that use each resource. """
        users: dict[str, list[str]] = {r['name']: [] for r in self.resources}
        uses = [(name, part.name) for part in self.parts
                for name in part.resources]
        for resource, user in uses:
            users[resource].append(user)
        return users

    def type_of(self, part: PartPlan) -> str:
        """ The yaml type of a part, or of the resource it is. """
        if 'type' in part.entry:
            return part.entry['type']
        by_name = {r['name']: r for r in self.resources}
        return by_name[part.entry['resource']]['type']


@dataclass
class CarAssembly:
    """ A vehicle built from a car plan, with its loop settings. """
    vehicle: Vehicle
    plan: CarPlan
    loop: dict[str, Any] = field(default_factory=dict)

    def start(self) -> Any:
        """ Run the vehicle loop with the loop settings of the yaml. """
        return self.vehicle.start(**self.loop)


class CarBuilder:
    """
    Plans and builds a Vehicle from a car yaml file.
    """
    def __init__(self, cfg: Any, car_file: str,
                 options: dict[str, Any] | None = None) -> None:
        """
        :param cfg:      the car configuration
        :param car_file: path of the car yaml file
        :param options:  option values of this run; they replace the
                         defaults in the yaml `options` block
        """
        self.cfg = cfg
        self.car_file = car_file
        self.spec = load_car_file(car_file)
        self.options = merge_options(self.spec.get('options') or {},
                                     options or {})
        self.memory = Memory()
        self.res = SimpleNamespace()
        self.val = SimpleNamespace()
        self.names = {'cfg': cfg, 'opt': SimpleNamespace(**self.options),
                      'val': self.val, 'memory': self.memory,
                      'res': self.res,
                      'fn': SimpleNamespace(**factory.plan_functions())}
        self._evaluate_values()

    def _evaluate_values(self) -> None:
        """ Evaluate the `values` block in order, into `val`. """
        for name, value in (self.spec.get('values') or {}).items():
            setattr(self.val, name, self.resolve(value))

    def evaluate(self, expression: str) -> Any:
        """ Evaluate a Python expression over cfg, opt, val, memory, res
        and fn. """
        try:
            return eval(expression, {'__builtins__': SAFE_BUILTINS},
                        self.names)
        except Exception as e:
            raise ValueError(f"{self.car_file}: cannot evaluate "
                             f"'{expression}': {e}") from e

    def resolve(self, value: Any) -> Any:
        """
        Resolve a yaml value: evaluate expressions, make nested objects and
        resolve the items of lists and dictionaries.
        """
        if isinstance(value, str):
            return self._resolve_string(value)
        if isinstance(value, list):
            return self._resolve_list(value)
        if not isinstance(value, dict):
            return value
        if 'type' in value:
            return self._make_nested(value)
        return {k: self.resolve(v) for k, v in value.items()}

    def _resolve_list(self, values: list[Any]) -> list[Any]:
        """ Resolve list items, leaving out disabled conditional items. """
        return [item for value in values
                for item in self._resolve_item(value)]

    def _resolve_item(self, value: Any) -> list[Any]:
        """ A list item as a list: a conditional item gives its items if
        its `enable` is true, and none otherwise. """
        if not is_conditional(value, self.car_file):
            return [self.resolve(value)]
        if not self.is_enabled(value):
            return []
        items = value['items']
        if isinstance(items, str):
            return self._evaluate_items(items)
        return self._resolve_list(items)

    def _evaluate_items(self, expression: str) -> list[Any]:
        """ The items of a conditional list item given as an expression,
        like the keys of a comma separated config setting. """
        items = self.resolve(expression)
        if not isinstance(items, (list, tuple)):
            raise ValueError(f'{self.car_file}: the items expression '
                             f"'{expression}' must give a list, not "
                             f'{items!r}')
        return list(items)

    def _resolve_string(self, value: str) -> Any:
        if not value.startswith(EXPRESSION_PREFIX):
            return value
        return self.evaluate(expression_text(value))

    def _make_nested(self, spec: dict[str, Any]) -> Any:
        check_keys(spec, NESTED_KEYS, self.car_file)
        arguments = self.resolve(spec.get('arguments') or {})
        return factory.make(spec['type'], arguments)

    def is_enabled(self, entry: dict[str, Any]) -> bool:
        """ True if an entry has no `enable` or it evaluates to true. """
        enable = entry.get('enable', True)
        if isinstance(enable, bool):
            return enable
        return bool(self.evaluate(expression_text(str(enable))))

    def plan(self) -> CarPlan:
        """ The enabled parts and resources, without making any object. """
        resources, entries = expand_includes(self.spec, self.car_file,
                                             self.is_enabled)
        check_resources(resources, self.car_file)
        resources = resource_order(resources, self.car_file)
        declared = {r['name'] for r in resources}
        parts: list[PartPlan] = []
        for entry in entries:
            parts.append(self._plan_part(entry, parts, declared))
        return CarPlan(self.car_file, resources, parts,
                       dict(self.spec.get('memory') or {}))

    def _plan_part(self, entry: dict[str, Any], planned: list[PartPlan],
                   declared: set[str]) -> PartPlan:
        check_part(entry, self.car_file)
        used = [entry['resource']] if 'resource' in entry else []
        used += resources_used(entry)
        undeclared = set(used) - declared
        if undeclared:
            raise ValueError(f'{self.car_file}: part {part_name(entry)} uses '
                             f'resources that are not declared or not '
                             f'enabled: {sorted(undeclared)}')
        return PartPlan(
            name=unique_name(planned, part_name(entry)), entry=entry,
            inputs=self.resolve(entry.get('inputs') or []),
            outputs=self.resolve(entry.get('outputs') or []),
            threaded=bool(self.resolve(entry.get('threaded', False))),
            run_condition=self.resolve(entry.get('run_condition')),
            resources=list(dict.fromkeys(used)))

    def build(self) -> CarAssembly:
        """ Make all resources and parts and add the parts to a vehicle. """
        plan = self.plan()
        self.memory.update(plan.initial_memory)
        vehicle = Vehicle(mem=self.memory)
        for entry in plan.resources:
            self._make_resource(entry)
        for part in plan.parts:
            vehicle.add(self._make_part(part.entry), inputs=part.inputs,
                        outputs=part.outputs, threaded=part.threaded,
                        run_condition=part.run_condition, name=part.name)
        logger.info(f'Built car from {self.car_file} with '
                    f'{len(vehicle.parts)} parts')
        return CarAssembly(vehicle, plan, self.loop_settings())

    def _make_resource(self, entry: dict[str, Any]) -> None:
        arguments = self.resolve(entry.get('arguments') or {})
        setattr(self.res, entry['name'],
                factory.make(entry['type'], arguments))

    def _make_part(self, entry: dict[str, Any]) -> Any:
        if 'resource' in entry:
            return self.evaluate(f"res.{entry['resource']}")
        arguments = self.resolve(entry.get('arguments') or {})
        return factory.make(entry['type'], arguments)

    def loop_settings(self) -> dict[str, Any]:
        """ The arguments of Vehicle.start(), from config and yaml. """
        loop = self.spec.get('loop') or {}
        check_keys(loop, LOOP_KEYS, self.car_file)
        settings = {'rate_hz': self.cfg.DRIVE_LOOP_HZ,
                    'max_loop_count': self.cfg.MAX_LOOPS}
        settings.update({k: self.resolve(v) for k, v in loop.items()})
        return settings


def expression_text(value: str) -> str:
    """ The python expression of a yaml value, without the '=' prefix. """
    if value.startswith(EXPRESSION_PREFIX):
        value = value[len(EXPRESSION_PREFIX):]
    return value.strip()


def is_conditional(value: Any, car_file: str) -> bool:
    """
    True for a conditional list item: {enable: ..., items: [...]}.  A
    dictionary with only one of the two keys, or with others, is an error.
    """
    if not isinstance(value, dict) or not set(value) & CONDITIONAL_KEYS:
        return False
    if set(value) != CONDITIONAL_KEYS:
        raise ValueError(f'{car_file}: a conditional list item needs '
                         f'exactly the keys enable and items: {value}')
    return True


def check_part(entry: dict[str, Any], car_file: str) -> None:
    """ Check the keys of a part entry and that it names one source. """
    check_keys(entry, PART_KEYS, car_file)
    if ('type' in entry) == ('resource' in entry):
        raise ValueError(f"{car_file}: a part needs exactly one of 'type' "
                         f"or 'resource': {entry}")
    if 'resource' in entry and 'arguments' in entry:
        raise ValueError(f"{car_file}: part from resource "
                         f"'{entry['resource']}' takes no arguments")


def check_resources(resources: list[dict[str, Any]], car_file: str) -> None:
    """ Check the keys of resource entries and that names are unique. """
    for entry in resources:
        check_keys(entry, RESOURCE_KEYS, car_file)
    names = [r['name'] for r in resources]
    duplicates = {n for n in names if names.count(n) > 1}
    if duplicates:
        raise ValueError(f'{car_file}: resources declared twice: '
                         f'{sorted(duplicates)}')


def resource_order(resources: list[dict[str, Any]],
                   car_file: str) -> list[dict[str, Any]]:
    """
    The resources in the order they are made: as declared, except that a
    resource comes after the resources its arguments name.  So a car file
    can pass a resource of a file it includes, whose resources are listed
    after its own.
    """
    names = {r['name'] for r in resources}
    for entry in resources:
        check_declared(entry, names, car_file)
    pending = list(resources)
    ordered: list[dict[str, Any]] = []
    while pending:
        made = {r['name'] for r in ordered}
        ready = [r for r in pending
                 if set(resources_used(r)) & names <= made]
        if not ready:
            raise ValueError(f'{car_file}: resources that need each other: '
                             f'{sorted(r["name"] for r in pending)}')
        ordered.append(ready[0])
        pending.remove(ready[0])
    return ordered


def check_declared(entry: dict[str, Any], declared: set[str],
                   car_file: str) -> None:
    """ Raise if the arguments of a resource name a resource that is not
    declared or not enabled. """
    undeclared = set(resources_used(entry)) - declared
    if undeclared:
        raise ValueError(f"{car_file}: resource {entry['name']} uses "
                         f"resources that are not declared or not enabled: "
                         f"{sorted(undeclared)}")


def resources_used(entry: dict[str, Any]) -> list[str]:
    """ The resources the arguments of an entry name as res.NAME, in the
    order they first appear. """
    names = RESOURCE_NAME.findall(str(entry.get('arguments', '')))
    return list(dict.fromkeys(names))


def load_car_file(car_file: str) -> dict[str, Any]:
    """ Read a car yaml file and check its top level keys. """
    with open(car_file) as f:
        spec = yaml.safe_load(f) or {}
    if not isinstance(spec, dict):
        raise ValueError(f'{car_file}: expected a mapping at the top level')
    check_keys(spec, TOP_KEYS, car_file)
    bad = [k for k in spec.get('options') or {} if not isinstance(k, str)]
    if bad:
        raise ValueError(f'{car_file}: option names must be text, not '
                         f'{bad}; yaml reads on, off, yes and no as true or '
                         f'false')
    return spec


def check_keys(entry: dict[str, Any], allowed: set[str],
               car_file: str) -> None:
    """ Reject keys a yaml entry must not have, which are usually typos. """
    unknown = set(entry) - allowed
    if unknown:
        raise ValueError(f'{car_file}: unknown keys {sorted(unknown)} in '
                         f'{entry}; allowed are {sorted(allowed)}')


def merge_options(defaults: dict[str, Any],
                  values: dict[str, Any]) -> dict[str, Any]:
    """ Replace option defaults with given values; reject unknown names. """
    unknown = set(values) - set(defaults)
    if unknown:
        raise ValueError(f'Unknown options {sorted(unknown)}; the car file '
                         f'declares {sorted(defaults)}')
    return {**defaults, **values}


def find_include(include: str, car_file: str) -> str:
    """
    Find an included yaml file: next to the including file first, then in
    the shipped templates.
    """
    local = os.path.join(os.path.dirname(os.path.abspath(car_file)), include)
    if os.path.exists(local):
        return os.path.realpath(local)
    shipped = os.path.join(TEMPLATES_PATH, include)
    if os.path.exists(shipped):
        return os.path.realpath(shipped)
    raise FileNotFoundError(f'{car_file}: include {include} found neither '
                            f'at {local} nor at {shipped}')


def expand_includes(spec: dict[str, Any], car_file: str,
                    is_enabled: Callable[[dict[str, Any]], bool],
                    seen: tuple[str, ...] = ()) -> tuple[list, list]:
    """
    Flatten the resources and parts of a car file and of the files it
    includes, keeping their order and leaving out disabled entries.  The
    resources of the car file come before those of the files it includes.

    :return: tuple of (resource entries, part entries)
    """
    resources = [r for r in spec.get('resources') or [] if is_enabled(r)]
    parts: list[dict[str, Any]] = []
    for entry in spec.get('parts') or []:
        if not is_enabled(entry):
            continue
        if 'include' not in entry:
            parts.append(entry)
            continue
        check_keys(entry, INCLUDE_KEYS, car_file)
        path = find_include(entry['include'], car_file)
        if path in seen:
            raise ValueError(f'{car_file}: include cycle through {path}')
        sub_spec = load_car_file(path)
        check_keys(sub_spec, INCLUDED_KEYS, path)
        sub_resources, sub_parts = expand_includes(sub_spec, path,
                                                   is_enabled, seen + (path,))
        resources += sub_resources
        parts += sub_parts
    return resources, parts


def part_name(entry: dict[str, Any]) -> str:
    """ The name of a part entry: given, or from its type or resource. """
    if 'name' in entry:
        return entry['name']
    if 'resource' in entry:
        return entry['resource']
    return entry['type'].rpartition('.')[2]


def unique_name(planned: list[PartPlan], name: str) -> str:
    """ Make a part name unique among the planned parts. """
    taken = {part.name for part in planned}
    if name not in taken:
        return name
    count = 1
    while f'{name}#{count}' in taken:
        count += 1
    return f'{name}#{count}'
