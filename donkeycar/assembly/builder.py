"""
Build a donkey car from a car yaml file.

A car yaml file lists the parts of the vehicle loop in the order they run.
Parts exchange data only through vehicle memory, by their `inputs`,
`outputs` and `run_condition` keys.  A part can also get another part, or a
member of one, as an argument: `part.NAME` names the part with that
`name`, for example the tub writer whose tub a tub wiper cleans.  A part
whose class takes an argument `name` gets its `name` there, unless its
arguments give one.  Parts are
made in an order where every part comes after the parts its arguments
name; they run in the order of the yaml.

    description: what this car does
    options:                  # command line options of `donkey drive`
      model: null             # --model VALUE
      js: false               # --js
    values:                   # derived once, in order, as val.NAME
      model_type: = opt.type or cfg.DEFAULT_MODEL_TYPE
    memory:                   # values in memory before the first loop
      user/mode: user
    loop:                     # arguments of Vehicle.start()
      rate_hz: cfg.DRIVE_LOOP_HZ
      max_loop_count: cfg.MAX_LOOPS
    parts:
      - include: common/web_controller.yaml
        enable: not opt.js
      - type: camera.PiCamera
        name: camera
        enable: cfg.CAMERA_TYPE == 'PICAM'
        arguments: {image_w: cfg.IMAGE_W, image_h: cfg.IMAGE_H}
        outputs: [cam/image_array]
        threaded: true
      - type: tub_v2.TubWriter
        name: tub_writer
        arguments: {base_path: cfg.DATA_PATH, inputs: [cam/image_array],
                    types: [image_array]}
        inputs: [cam/image_array]
      - type: tub_v2.TubWiper
        arguments: {tub: part.tub_writer.tub}
        inputs: [user/wipe]

A string value that is a plain lookup, a name and attributes joined by dots
like `cfg.IMAGE_W`, `opt.model` or `part.tub_writer.tub`, is the value it
names.  A string value that starts with '=' is a Python expression, for
calculations like `= 2 * val.loop_hz`.  `enable` is always an expression.
Lookups and expressions see these names:

    cfg     the car configuration
    opt     the options of this run
    val     the values of the `values` block, derived once from cfg and
            opt, for example `val.model_type`
    memory  the vehicle memory
    part    the parts by name, in `arguments` only, as the other keys are
            known before any part is made

Before any part is made, the builder calls the class method check(cfg) of
every enabled part whose class has one; it raises to refuse the
configuration, for example a monochrome camera for a colour line follower.

A dictionary value with a `type` key is made by the part factory and passed
as an object, for example a pin inside an actuator.

A list item {enable: <expression>, items: [...]} adds its items to the list
only if the expression is true, for example the keys a tub records:

    inputs: [cam/image_array, {enable: cfg.HAVE_ODOM, items: [enc/speed]}]

The items may also be an expression that gives a list:

    inputs: [{enable: true, items: "= cfg.KEYS.split(',')"}, cam/image_array]
"""
import ast
import inspect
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
TOP_KEYS = {'description', 'options', 'values', 'memory', 'loop', 'parts'}
INCLUDED_KEYS = {'description', 'parts'}
PART_KEYS = {'name', 'type', 'arguments', 'inputs', 'outputs', 'threaded',
             'run_condition', 'enable'}
INCLUDE_KEYS = {'include', 'enable'}
NESTED_KEYS = {'type', 'arguments'}
LOOP_KEYS = {'rate_hz', 'max_loop_count'}
CONDITIONAL_KEYS = {'enable', 'items'}
# the names a lookup or an expression of a car yaml file starts with
LOOKUP_NAMES = ('cfg', 'opt', 'val', 'part', 'memory')
LOOKUP_NAME_PATTERN = '|'.join(LOOKUP_NAMES)
LOOKUP = re.compile(rf"({LOOKUP_NAME_PATTERN})(\.[A-Za-z_]\w*)+")
# a lookup inside a longer string, but not in a path or a file name, where
# it follows a letter, digit, '.', '/', '\\', '~', ':', or a '-' after a
# letter or digit; a '-' that makes a value negative, as in -cfg.X, counts
LOOKUP_IN_TEXT = re.compile(
    rf"(?<![\w./\\~:])(?<!\w-)({LOOKUP_NAME_PATTERN})\.[A-Za-z_]")
PART_NAME = re.compile(r'\bpart\.([A-Za-z_]\w*)')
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
    uses: list[str]       # the parts its arguments name as part.NAME


@dataclass
class CarPlan:
    """
    The parts of a car yaml file for one set of options, in loop order,
    before any object is made.
    """
    car_file: str
    parts: list[PartPlan]
    initial_memory: dict[str, Any]

    def part_users(self) -> dict[str, list[str]]:
        """ The parts that other parts use, each with its users. """
        users: dict[str, list[str]] = {}
        uses = [(name, part.name) for part in self.parts for name in part.uses]
        for name, user in uses:
            users.setdefault(name, []).append(user)
        return users

    def build_order(self) -> list[PartPlan]:
        """ The parts in the order they are made: in loop order, except
        that a part comes after the parts it uses. """
        pending = list(self.parts)
        ordered: list[PartPlan] = []
        while pending:
            made = {part.name for part in ordered}
            ready = [p for p in pending if set(p.uses) <= made]
            if not ready:
                raise ValueError(f'{self.car_file}: parts that use each '
                                 f'other: {sorted(p.name for p in pending)}')
            ordered.append(ready[0])
            pending.remove(ready[0])
        return ordered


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
        self.parts = SimpleNamespace()
        self.val = SimpleNamespace()
        # the keys are LOOKUP_NAMES
        self.names = {'cfg': cfg, 'opt': SimpleNamespace(**self.options),
                      'val': self.val, 'memory': self.memory,
                      'part': self.parts}
        self._evaluate_values()

    def _evaluate_values(self) -> None:
        """ Evaluate the `values` block in order, into `val`. """
        for name, value in (self.spec.get('values') or {}).items():
            setattr(self.val, name, self.resolve(value))

    def evaluate(self, expression: str) -> Any:
        """ Evaluate a Python expression over cfg, opt, val, memory and
        part. """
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
        check_marked(value, self.car_file)
        if not is_marked(value):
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
        """ The enabled parts, without making any object. """
        entries = expand_includes(self.spec, self.car_file, self.is_enabled)
        parts: list[PartPlan] = []
        for entry in entries:
            parts.append(self._plan_part(entry, parts))
        check_uses(parts, self.car_file)
        for part in parts:
            self._check_class(part)
        memory = {key: self.resolve(value) for key, value
                  in (self.spec.get('memory') or {}).items()}
        plan = CarPlan(self.car_file, parts, memory)
        plan.build_order()
        return plan

    def _plan_part(self, entry: dict[str, Any],
                   planned: list[PartPlan]) -> PartPlan:
        check_keys(entry, PART_KEYS, self.car_file)
        if 'type' not in entry:
            raise ValueError(f"{self.car_file}: a part needs a 'type': "
                             f"{entry}")
        # the arguments are resolved, and so checked again, when the part
        # is made; they are checked now, so --analyze finds a missing '='
        for text in argument_texts(entry.get('arguments')):
            check_marked(text, self.car_file)
        return PartPlan(
            name=unique_name(planned, part_name(entry)), entry=entry,
            inputs=self.resolve(entry.get('inputs') or []),
            outputs=self.resolve(entry.get('outputs') or []),
            threaded=bool(self.resolve(entry.get('threaded', False))),
            run_condition=self.resolve(entry.get('run_condition')),
            uses=parts_used(entry))

    def _check_class(self, part: PartPlan) -> None:
        """ Call the class method check(cfg) of a part's class, if it has
        one, so a wrong configuration stops the car before any part is
        made. """
        check = class_check(part.entry['type'])
        if not check:
            return
        try:
            check(self.cfg)
        except Exception as e:
            raise ValueError(f'{self.car_file}: part {part.name}: {e}') \
                from e

    def build(self) -> CarAssembly:
        """ Make all parts, each after the parts it uses, and add them to
        a vehicle in loop order. """
        plan = self.plan()
        self.memory.update(plan.initial_memory)
        for part in plan.build_order():
            setattr(self.parts, part.name, self._make_part(part))
        vehicle = Vehicle(mem=self.memory)
        for part in plan.parts:
            vehicle.add(getattr(self.parts, part.name), inputs=part.inputs,
                        outputs=part.outputs, threaded=part.threaded,
                        run_condition=part.run_condition, name=part.name)
        logger.info(f'Built car from {self.car_file} with '
                    f'{len(vehicle.parts)} parts')
        return CarAssembly(vehicle, plan, self.loop_settings())

    def _make_part(self, part: PartPlan) -> Any:
        arguments = self.resolve(part.entry.get('arguments') or {})
        return factory.make(part.entry['type'], with_name(part, arguments))

    def loop_settings(self) -> dict[str, Any]:
        """ The arguments of Vehicle.start(), from config and yaml. """
        loop = self.spec.get('loop') or {}
        check_keys(loop, LOOP_KEYS, self.car_file)
        settings = {'rate_hz': self.cfg.DRIVE_LOOP_HZ,
                    'max_loop_count': self.cfg.MAX_LOOPS}
        settings.update({k: self.resolve(v) for k, v in loop.items()})
        return settings


def is_marked(text: str) -> bool:
    """ True for a text the builder evaluates: a plain lookup, or a text
    that starts with '='. """
    return text.startswith(EXPRESSION_PREFIX) or bool(LOOKUP.fullmatch(text))


def is_unmarked_expression(text: str) -> bool:
    """ True for a text without '=' that is a Python expression using a
    lookup, like `2 * cfg.X`; a path or a URL is not. """
    if is_marked(text) or not LOOKUP_IN_TEXT.search(text):
        return False
    try:
        ast.parse(text, mode='eval')
    except SyntaxError:
        return False
    return True


def check_marked(text: str, car_file: str) -> None:
    """ Refuse a Python expression that uses a lookup but does not start
    with '=': it would stay text instead of being evaluated. """
    if not is_unmarked_expression(text):
        return
    raise ValueError(f'{car_file}: "{text}" uses a lookup but does not '
                     f'start with "=": write "= {text}" for a Python '
                     f'expression, or "= {text!r}" for this text')


def argument_texts(value: Any) -> list[str]:
    """ The strings of a part's arguments, nested ones too, but not the
    `enable` of a conditional item, which is always an expression. """
    if isinstance(value, str):
        return [value]
    if isinstance(value, dict) and set(value) == CONDITIONAL_KEYS:
        value = [value['items']]
    if isinstance(value, dict):
        value = list(value.values())
    if not isinstance(value, list):
        return []
    return [text for item in value for text in argument_texts(item)]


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


def check_uses(parts: list[PartPlan], car_file: str) -> None:
    """ Raise if a part uses a part that is not in the car, not enabled or
    not given its name, once, by a `name` key that it also keeps in the
    loop (a part without a name may have taken it first). """
    names = [part.entry.get('name') for part in parts]
    kept = {part.name for part in parts if part.entry.get('name') == part.name}
    for part in parts:
        unknown = [n for n in part.uses
                   if names.count(n) != 1 or n not in kept]
        if unknown:
            raise ValueError(f'{car_file}: part {part.name} uses parts that '
                             f'are not in the car, not enabled or not named '
                             f'uniquely: {sorted(unknown)}')


def class_check(type_name: str) -> Callable[[Any], None] | None:
    """ The class method check(cfg) of the class a type makes, or None;
    an instance method of that name is not called. """
    made = factory.part_class(type_name)
    check = getattr(made, 'check', None)
    if not inspect.ismethod(check) or check.__self__ is not made:
        return None
    return check


def with_name(part: PartPlan, arguments: dict[str, Any]) -> dict[str, Any]:
    """ The arguments of a part with a `name` key, with its name in the
    loop as the argument name if its class takes one and the arguments do
    not give it. """
    if 'name' not in part.entry or 'name' in arguments:
        return arguments
    if not factory.takes_argument(part.entry['type'], 'name'):
        return arguments
    return {**arguments, 'name': part.name}


def parts_used(entry: dict[str, Any]) -> list[str]:
    """ The parts the lookups and expressions of an entry's arguments name
    as part.NAME, in the order they first appear; not a text like a path
    with part.NAME in it. """
    texts = [text for text in argument_texts(entry.get('arguments'))
             if is_marked(text)]
    names = [name for text in texts for name in PART_NAME.findall(text)]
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
                    seen: tuple[str, ...] = ()) -> list[dict[str, Any]]:
    """
    Flatten the parts of a car file and of the files it includes, keeping
    their order and leaving out disabled entries.

    :return: the part entries
    """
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
        parts += expand_includes(sub_spec, path, is_enabled, seen + (path,))
    return parts


def part_name(entry: dict[str, Any]) -> str:
    """ The name of a part entry: given, or from its type. """
    if 'name' in entry:
        return entry['name']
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
