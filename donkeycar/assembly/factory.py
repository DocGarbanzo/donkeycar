"""
The part factory: turns the `type` of a car yaml entry into a callable that
makes the object.

A type is either the name of a creator registered with `@creator`, or the
dotted path of a class or function.  A dotted path is looked up in
donkeycar.parts first, so `camera.PiCamera` and
`donkeycar.parts.camera.PiCamera` name the same class.

Creators are for objects whose construction needs more than keyword
arguments, for example a pilot that loads its model file.  Every other part
is made straight from its class, with the arguments the yaml gives.

Plan functions, registered with `@plan_function`, are what car yaml
expressions call as `fn.<name>`, for decisions that the plan must take before
any part is made, for example whether a pilot reads the lap percentages.
"""
import importlib
import inspect
import logging
from types import ModuleType
from typing import Any, Callable

logger = logging.getLogger(__name__)

PARTS_PACKAGE = 'donkeycar.parts'
CREATORS: dict[str, Callable[..., Any]] = {}
PLAN_FUNCTIONS: dict[str, Callable[..., Any]] = {}


def add_to_registry(registry: dict[str, Callable[..., Any]], kind: str,
                    name: str, func: Callable[..., Any]) -> None:
    """ Register a function under a name that must not be taken yet. """
    if name in registry:
        raise ValueError(f"{kind} '{name}' is already registered")
    registry[name] = func


def creator(name: str, makes: type | None = None
            ) -> Callable[[Callable[..., Any]], Callable[..., Any]]:
    """
    Register a function as the creator of the part type `name`.

    :param name:  the type name used in car yaml files
    :param makes: the class of the objects the creator makes, for the loop
                  analyzer, which reads its class attributes
    :return:      decorator that registers the function and returns it
    """
    def register(func: Callable[..., Any]) -> Callable[..., Any]:
        add_to_registry(CREATORS, 'Part type', name, func)
        func.makes = makes  # type: ignore[attr-defined]
        return func
    return register


def plan_function(name: str
                  ) -> Callable[[Callable[..., Any]], Callable[..., Any]]:
    """
    Register a function that car yaml expressions call as `fn.<name>`.

    :param name: the name the expressions use
    :return:     decorator that registers the function and returns it
    """
    def register(func: Callable[..., Any]) -> Callable[..., Any]:
        add_to_registry(PLAN_FUNCTIONS, 'Plan function', name, func)
        return func
    return register


def plan_functions() -> dict[str, Callable[..., Any]]:
    """ The registered plan functions by name. """
    import donkeycar.assembly.creators  # noqa: F401
    return dict(PLAN_FUNCTIONS)


def resolve_type(type_name: str) -> Callable[..., Any]:
    """
    Find the callable that makes objects of a car yaml type.

    :param type_name: a registered creator name or a dotted path
    :return:          the creator, class or function
    """
    # importing the creators registers them; done here so that importing
    # this module alone does not pull in every part
    import donkeycar.assembly.creators  # noqa: F401
    if type_name in CREATORS:
        return CREATORS[type_name]
    module_name, _, attribute = type_name.rpartition('.')
    if not module_name:
        raise ValueError(f"Unknown part type '{type_name}': not a registered "
                         f"creator and not a dotted path")
    module = _import_module(module_name)
    if not hasattr(module, attribute):
        raise ValueError(f"Unknown part type '{type_name}': module "
                         f"{module.__name__} has no '{attribute}'")
    return getattr(module, attribute)


def _import_module(module_name: str) -> ModuleType:
    """ Import a module from donkeycar.parts, or by its full name. """
    candidates = [f'{PARTS_PACKAGE}.{module_name}', module_name]
    for candidate in candidates:
        module = _try_import(candidate)
        if module:
            return module
    raise ValueError(f"No module '{module_name}' in {PARTS_PACKAGE} or as a "
                     f"top level module")


def _try_import(candidate: str) -> ModuleType | None:
    """
    Import a module, or return None if it does not exist.  A module that
    exists but misses one of its own dependencies raises, so that the
    missing dependency is reported rather than an unknown type.
    """
    try:
        return importlib.import_module(candidate)
    except ModuleNotFoundError as e:
        if not _is_candidate_missing(e, candidate):
            raise
        return None


def _is_candidate_missing(error: ModuleNotFoundError, candidate: str) -> bool:
    """ True if the error says the candidate module or a parent is absent. """
    missing = error.name or ''
    return candidate == missing or candidate.startswith(missing + '.')


def takes_argument(type_name: str, argument: str) -> bool:
    """ True if the callable of a type has a parameter of that name; false
    also for a callable whose signature cannot be read. """
    try:
        parameters = inspect.signature(resolve_type(type_name)).parameters
    except (ValueError, TypeError):
        return False
    return argument in parameters


def make(type_name: str, arguments: dict[str, Any]) -> Any:
    """
    Make an object of a car yaml type.

    :param type_name: a registered creator name or a dotted path
    :param arguments: keyword arguments, already resolved
    :return:          the new object
    """
    factory = resolve_type(type_name)
    try:
        return factory(**arguments)
    except TypeError as e:
        raise TypeError(f"Cannot make '{type_name}' with arguments "
                        f"{sorted(arguments)}: {e}") from e


def part_class(type_name: str) -> type | None:
    """
    The class of the objects a type makes, if it can be known without
    making one; None otherwise.  Used to read class attributes for the loop
    analyzer, so a type that cannot be imported here gives None.
    """
    try:
        made_by = resolve_type(type_name)
    except Exception as e:
        logger.info(f"Cannot look up type '{type_name}': {e}")
        return None
    if isinstance(made_by, type):
        return made_by
    return getattr(made_by, 'makes', None)
