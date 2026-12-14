"""
Move the settings of a car's own config.py into its myconfig.py.

Cars created before the central config have a full copy of a template
config in config.py.  The central config now holds the defaults, so a car
only needs the settings whose values differ from it.  This keeps myconfig.py
as it is and appends the statements of config.py whose values differ from
the central config and that myconfig.py does not set itself.
"""
import ast
import logging
import os
import shutil

from donkeycar.config import CAR_CONFIG, CENTRAL_CONFIG, MYCONFIG, Config

logger = logging.getLogger(__name__)

# path settings follow the car directory, which load_config() sets
PATH_KEYS = {'CAR_PATH', 'PACKAGE_PATH', 'DATA_PATH', 'MODELS_PATH'}
BACKUP_SUFFIX = '.bak'


def load_file(path: str, car_path: str | None = None) -> Config:
    """ Load one config file; CAR_PATH is preset for the central config. """
    cfg = Config()
    preset = {'CAR_PATH': car_path} if car_path else None
    cfg.from_pyfile(path, preset=preset)
    return cfg


def settings(cfg: Config) -> dict:
    """ The upper case settings of a config. """
    return {k: v for k, v in vars(cfg).items() if k.isupper()}


def statement_sources(path: str) -> list[tuple[list[str], str, ast.AST]]:
    """
    The top level assignments and function definitions of a python file
    as (defined names, source text with the comments above it, node).
    """
    with open(path) as f:
        source = f.read()
    lines = source.splitlines()
    nodes = [(defined_names(node), node) for node in ast.parse(source).body]
    return [(names, '\n'.join(lines[comment_start(lines, node.lineno - 1):
                                    node.end_lineno]), node)
            for names, node in nodes if names]


def comment_start(lines: list[str], index: int) -> int:
    """ The first line of the comment block right above line `index`. """
    while index > 0 and lines[index - 1].lstrip().startswith('#'):
        index -= 1
    return index


def import_sources(path: str) -> list[str]:
    """ The top level import statements of a python file. """
    with open(path) as f:
        source = f.read()
    return [ast.get_source_segment(source, node)
            for node in ast.parse(source).body
            if isinstance(node, (ast.Import, ast.ImportFrom))]


def defined_names(node: ast.AST) -> list[str]:
    """ The names a top level statement defines. """
    if isinstance(node, ast.Assign):
        return [n.id for t in node.targets for n in ast.walk(t)
                if isinstance(n, ast.Name)]
    if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
        return [node.target.id]
    if isinstance(node, ast.FunctionDef):
        return [node.name]
    return []


def used_names(node: ast.AST) -> set[str]:
    """ The names a statement reads. """
    return {n.id for n in ast.walk(node) if isinstance(n, ast.Name)
            and isinstance(n.ctx, ast.Load)}


def differs(a: object, b: object) -> bool:
    """ True if two setting values differ; values that cannot be compared,
    like arrays, count as different. """
    try:
        return bool(a != b)
    except Exception:
        return True


def literal_text(name: str, value: object) -> str | None:
    """ `NAME = value` if the value can be written as a python literal. """
    text = repr(value)
    try:
        same = ast.literal_eval(text) == value
    except (ValueError, SyntaxError, TypeError):
        return None
    return f'{name} = {text}' if same else None


def comment_lines(text: str) -> str:
    """ The comment lines at the start of a statement's source text. """
    lines = []
    for line in text.splitlines():
        if not line.lstrip().startswith('#'):
            break
        lines.append(line)
    return '\n'.join(lines + [''])


def differing_statements(config_path: str, myconfig_path: str,
                         car_path: str) -> list[str]:
    """
    The settings of config.py whose values differ from the central config
    and that myconfig.py does not set.  A value that is a python literal is
    written as such, so it does not depend on other settings of config.py;
    other values keep their source, with the functions they use.
    """
    own = settings(load_file(config_path))
    central = settings(load_file(CENTRAL_CONFIG, car_path))
    personal = set(settings(load_file(myconfig_path))) \
        if os.path.exists(myconfig_path) else set()
    changed = {k for k, v in own.items() if k not in PATH_KEYS
               and k not in personal
               and (k not in central or differs(central[k], v))}
    sources = statement_sources(config_path)
    picked = [(names, text, node) for names, text, node in sources
              if set(names) & changed and not set(names) & PATH_KEYS]
    literals = [literal_texts(names, own) for names, _, _ in picked]
    texts = [moved_text(text, lit)
             for (_, text, _), lit in zip(picked, literals)]
    needed = set().union(*(used_names(node) for (_, _, node), lit
                           in zip(picked, literals) if lit is None))
    functions = [text for names, text, node in sources
                 if isinstance(node, ast.FunctionDef) and names[0] in needed]
    return functions + texts


def literal_texts(names: list[str], own: dict) -> list[str] | None:
    """ `NAME = value` for every name of a statement, if all are literal
    settings; None otherwise. """
    texts = [literal_text(n, own[n]) if n in own else None for n in names]
    return texts if all(texts) else None  # type: ignore[return-value]


def moved_text(text: str, literals: list[str] | None) -> str:
    """ The text of a moved statement: its comments and literal values, or
    its source if a value is no literal. """
    if literals is None:
        return text
    return comment_lines(text) + '\n'.join(literals)


def append_block(myconfig_path: str, statements: list[str]) -> None:
    """ Append the moved statements to myconfig.py under a heading. """
    with open(myconfig_path, 'a') as f:
        f.write(f'\n\n# Settings moved from {CAR_CONFIG}, which differ from '
                f'the central config\n\n' + '\n\n'.join(statements) + '\n')


def migrate_car_config(car_path: str, myconfig: str = MYCONFIG
                       ) -> str | None:
    """
    Move the settings of the car's config.py that differ from the central
    config into myconfig.py.  Both files are first copied to *.bak, then
    config.py is removed.

    :param car_path: the car directory
    :param myconfig: the personal config file name
    :return:         path of the updated myconfig.py, or None if the car
                     has no config.py
    """
    config_path = os.path.join(car_path, CAR_CONFIG)
    if not os.path.exists(config_path):
        return None
    myconfig_path = os.path.join(car_path, myconfig)
    statements = differing_statements(config_path, myconfig_path, car_path)
    backups = [p for p in (config_path, myconfig_path) if os.path.exists(p)]
    for path in backups:
        shutil.copyfile(path, path + BACKUP_SUFFIX)
    if statements:
        # imports first: moved statements that are no literals may use them
        append_block(myconfig_path, import_sources(config_path) + statements)
    os.remove(config_path)
    logger.info(f'Moved {len(statements)} settings from {config_path} to '
                f'{myconfig_path}; backups end in {BACKUP_SUFFIX}')
    return myconfig_path
