"""
The part factory: turns the `type` of a car yaml entry into a callable that
makes the object.

A type is the dotted path of a class, a function or a class method that
makes the part, like `camera.PiCamera` or
`controls.behaviors.UserSteering.from_config`.  The longest prefix of a
dotted path that is a module is looked up in donkeycar.parts first, so
`camera.PiCamera` and `donkeycar.parts.camera.PiCamera` name the same
class.  A part is made from its type with the keyword arguments the yaml
gives.
"""
import importlib
import inspect
import logging
from types import ModuleType
from typing import Any, Callable

logger = logging.getLogger(__name__)

PARTS_PACKAGE = 'donkeycar.parts'


def resolve_type(type_name: str) -> Callable[..., Any]:
    """
    Find the callable that makes objects of a car yaml type.

    :param type_name: a dotted path
    :return:          the class, class method or function
    """
    if '.' not in type_name:
        raise ValueError(f"Unknown part type '{type_name}': not a dotted "
                         f"path")
    names = type_name.split('.')
    module, depth = _import_longest_prefix(names)
    return _get_attributes(module, names, depth, type_name)


def _get_attributes(module: ModuleType, names: list[str], depth: int,
                    type_name: str) -> Any:
    """ Get the names of a dotted path after its module in turn; an error
    names the path before the missing name. """
    found: Any = module
    for i in range(depth, len(names)):
        if not hasattr(found, names[i]):
            raise ValueError(f"Unknown part type '{type_name}': "
                             f"{'.'.join(names[:i])} has no '{names[i]}'")
        found = getattr(found, names[i])
    return found


def _import_longest_prefix(names: list[str]) -> tuple[ModuleType, int]:
    """
    Import the module of the longest prefix of a dotted path that is one,
    in donkeycar.parts or by its full name, so that the rest of the path
    names a class, a function or a class method in it.

    :param names: the dotted path split at its dots
    :return:      the module and the number of names its name takes
    """
    for depth in range(len(names) - 1, 0, -1):
        module = _import_module('.'.join(names[:depth]))
        if module:
            return module, depth
    raise ValueError(f"No module '{names[0]}' in {PARTS_PACKAGE} or as a "
                     f"top level module")


def _import_module(module_name: str) -> ModuleType | None:
    """ Import a module from donkeycar.parts, or by its full name; None if
    neither exists. """
    for candidate in (f'{PARTS_PACKAGE}.{module_name}', module_name):
        module = _try_import(candidate)
        if module:
            return module
    return None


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

    :param type_name: a dotted path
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
    making one: the class itself, or the class of a class method that makes
    the part, which must return an object of its class; None otherwise.
    Used to read class attributes for the loop analyzer, so a type that
    cannot be imported here gives None.
    """
    try:
        made_by = resolve_type(type_name)
    except Exception as e:
        logger.info(f"Cannot look up type '{type_name}': {e}")
        return None
    if isinstance(made_by, type):
        return made_by
    maker_of = getattr(made_by, '__self__', None)
    if isinstance(maker_of, type):
        return maker_of
    return None
