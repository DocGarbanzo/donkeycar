"""
The list of the building blocks of a car yaml file: the part classes in
donkeycar.parts, with their arguments and the first paragraph of their
docstring, and the class methods that make parts, so that a car can be
put together without reading the code.

A part class is a class with a `run` or `run_threaded` method.  A class
method makes a part if its return annotation is its class.  Each entry is
named by its type, the dotted path a car yaml file gives as `type`, and
shows the first paragraph of the docstring.  Functions that make parts,
like controls.behaviors.behavior_press, are not listed.  A package whose
import ends the program (SystemExit) while the modules are searched stops
the listing.
"""
import importlib
import inspect
import pkgutil
import textwrap
from dataclasses import dataclass
from typing import Any

from donkeycar.assembly.factory import PARTS_PACKAGE

PART_METHODS = ('run', 'run_threaded')
WIDTH = 79
INDENT = '    '


@dataclass(frozen=True)
class PartEntry:
    """ One building block: its yaml type, arguments and summary. """
    type: str
    arguments: str
    summary: str

    def text(self) -> str:
        """ The entry: type with arguments, then the summary indented. """
        summary = textwrap.fill(self.summary, WIDTH, initial_indent=INDENT,
                                subsequent_indent=INDENT)
        return f'{self.type}{self.arguments}\n{summary}'


@dataclass(frozen=True)
class ModuleList:
    """ The entries of one module of donkeycar.parts, or why it could not
    be imported on this computer. """
    name: str
    entries: list[PartEntry]
    error: str = ''

    def text(self) -> str:
        """ The entries, or why the module could not be imported. """
        if self.error:
            return f'{self.name}: not importable here: {self.error}'
        return '\n'.join(entry.text() for entry in self.entries)


def module_names(prefix: str = '') -> list[str]:
    """
    The modules of donkeycar.parts, named relative to it, like
    `controls.behaviors`.

    :param prefix: only this module and the modules inside it; all if empty
    :return:       the module names, sorted
    """
    package = importlib.import_module(PARTS_PACKAGE)
    start = PARTS_PACKAGE + '.'
    found = pkgutil.walk_packages(package.__path__, start,
                                  onerror=lambda name: None)
    names = sorted(info.name[len(start):] for info in found)
    if not prefix:
        return names
    return [n for n in names if n == prefix or n.startswith(prefix + '.')]


def list_module(name: str) -> ModuleList:
    """ The part classes and part making class methods of one module. """
    try:
        module = importlib.import_module(f'{PARTS_PACKAGE}.{name}')
    except (Exception, SystemExit) as e:
        return ModuleList(name, [], f'{type(e).__name__}: {e}')
    classes = [c for _, c in inspect.getmembers(module, inspect.isclass)
               if c.__module__ == module.__name__ and is_part_class(c)]
    entries = [e for c in classes for e in class_entries(name, c)]
    return ModuleList(name, entries)


def list_parts(prefix: str = '') -> list[ModuleList]:
    """ The lists of the modules of donkeycar.parts under a prefix. """
    return [list_module(name) for name in module_names(prefix)]


def is_part_class(cls: type) -> bool:
    """ True for a class with a run or run_threaded method. """
    return any(callable(getattr(cls, m, None)) for m in PART_METHODS)


def class_entries(module_name: str, cls: type) -> list[PartEntry]:
    """ The entry of a part class and those of its class methods that make
    a part. """
    path = f'{module_name}.{cls.__name__}'
    return [entry_of(path, cls)] + [
        entry_of(f'{path}.{name}', method)
        for name, method in part_making_methods(cls)]


def entry_of(path: str, made_by: Any) -> PartEntry:
    """ The entry of a class or class method under its yaml type. """
    return PartEntry(path, arguments_of(made_by), summary_of(made_by))


def part_making_methods(cls: type) -> list[tuple[str, Any]]:
    """ The class methods of a class whose return annotation is the class,
    by name, as bound methods. """
    methods = [(name, getattr(cls, name)) for name, value
               in vars(cls).items() if isinstance(value, classmethod)]
    return [(name, method) for name, method in methods
            if returns_class(method, cls)]


def returns_class(method: Any, cls: type) -> bool:
    """ True if the return annotation of a method names the class, as the
    class or as its name in a string. """
    try:
        annotation = inspect.signature(method).return_annotation
    except (TypeError, ValueError):
        return False
    return annotation is cls or annotation == cls.__name__


def arguments_of(made_by: Any) -> str:
    """ The arguments of a class or method, with defaults, like
    `(image_w=160, image_h=120)`; `(...)` if they cannot be read. """
    try:
        signature = inspect.signature(made_by)
    except (TypeError, ValueError):
        return '(...)'
    return str(signature.replace(return_annotation=inspect.Parameter.empty))


def summary_of(made_by: Any) -> str:
    """ The first paragraph of its own docstring as one line, not that of
    a base class, or a note that there is none. """
    doc = inspect.cleandoc(made_by.__doc__ or '')
    if not doc:
        return '(no docstring)'
    return ' '.join(doc.split('\n\n')[0].split())


def parts_text(prefix: str = '') -> str:
    """ The text `donkey parts` prints. """
    modules = list_parts(prefix)
    if not modules:
        return f'No module {prefix} in {PARTS_PACKAGE}'
    return '\n'.join(module.text() for module in modules
                     if module.entries or module.error)
