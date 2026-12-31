"""
Move the settings of a car's own config.py into its myconfig.py.

Cars created before the central config have a full copy of a template
config in config.py.  The central config now holds the defaults, so a car
only needs the settings whose values differ from it.  This keeps myconfig.py
as it is and appends the statements of config.py whose values differ from
the central config and that myconfig.py does not set itself.

Some settings were renamed in the central config because two templates
used one name for different things.  A config of such a template is
recognised by settings only it has, and its settings are moved under the
new names.
"""
import ast
import logging
import os
import shutil
from dataclasses import dataclass

from donkeycar.config import CAR_CONFIG, CENTRAL_CONFIG, MYCONFIG, Config

logger = logging.getLogger(__name__)

# the car directory, which load_config() sets: never moved
ROOT_PATH_KEYS = {'CAR_PATH', 'PACKAGE_PATH'}
# folders of the car directory: moved only if they are elsewhere
CAR_FOLDER_KEYS = {'DATA_PATH', 'MODELS_PATH'}
BACKUP_SUFFIX = '.bak'


@dataclass(frozen=True)
class Renaming:
    """
    Settings of one kind of car config that have new names in the central
    config.  A config is of that kind if it has all settings of
    `all_of` and at least one of `any_of`, where an empty set asks
    nothing.
    """
    renames: dict[str, str]
    all_of: frozenset[str] = frozenset()
    any_of: frozenset[str] = frozenset()

    def applies_to(self, names: set[str]) -> bool:
        """ True if a config with these setting names is of this kind. """
        if not self.all_of <= names:
            return False
        return not self.any_of or bool(self.any_of & names)


PID_NAMES = ('PID_P', 'PID_I', 'PID_D')
RENAMINGS = (
    # cv_control used the PID settings of path_follow for its own PID
    Renaming(renames={**{n: 'CV_' + n for n in PID_NAMES},
                      'PID_P_DELTA': 'CV_PID_P_DELTA',
                      'PID_D_DELTA': 'CV_PID_D_DELTA',
                      'THROTTLE_STEP': 'CV_THROTTLE_STEP'},
             all_of=frozenset({'SCAN_Y', 'TARGET_PIXEL'})),
    # donkey3 and donkey5 used them for their speed control
    Renaming(renames={n: 'SPEED_' + n for n in PID_NAMES},
             any_of=frozenset({'ODOMETER_GPIO', 'LAP_TIMER_GPIO'})),
    # donkey5 has its steering, throttle and RC receiver on the Pico, the
    # other cars on PCA9685 channels and pigpio pins
    Renaming(renames={'STEERING_CHANNEL': 'PICO_STEERING_GPIO',
                      'THROTTLE_CHANNEL': 'PICO_THROTTLE_GPIO',
                      'STEERING_RC_GPIO': 'PICO_STEERING_RC_GPIO',
                      'THROTTLE_RC_GPIO': 'PICO_THROTTLE_RC_GPIO'},
             any_of=frozenset({'CH3_RC_GPIO', 'BATTERY_GPIO'})),
)


def renames_of(names: set[str]) -> dict[str, str]:
    """ The new names of the renamed settings of a config with these
    setting names, as {old name: new name}. """
    renames: dict[str, str] = {}
    for renaming in RENAMINGS:
        if renaming.applies_to(names):
            renames.update(renaming.renames)
    return renames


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


def differs_from_central(key: str, value: object, central: dict) -> bool:
    """ True if a setting of config.py differs from the central config; a
    folder of the car counts as the same if it is the same folder. """
    if key not in central:
        return True
    default = central[key]
    if key in CAR_FOLDER_KEYS and isinstance(value, str) \
            and isinstance(default, str):
        return os.path.realpath(value) != os.path.realpath(default)
    return differs(default, value)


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
    and that myconfig.py does not set, under their new names if they were
    renamed.  A value that is a python literal is written as such, so it
    does not depend on other settings of config.py; other values keep their
    source, with the functions they use, followed by the new names.  A
    renamed setting that myconfig.py sets gets its new name too.  A setting
    set in no top level statement, like in an if block, is written as a
    literal.  Raises ValueError, before any file is changed, for a setting
    that cannot be moved this way.
    """
    own = settings(load_file(config_path))
    renames = renames_of(set(own))
    own = {renames.get(k, k): v for k, v in own.items()}
    central = settings(load_file(CENTRAL_CONFIG, car_path))
    personal = set(settings(load_file(myconfig_path))) \
        if os.path.exists(myconfig_path) else set()
    aliases = personal_aliases(renames, personal)
    personal = {renames.get(k, k) for k in personal}
    changed = {k for k, v in own.items() if k not in ROOT_PATH_KEYS
               and k not in personal and differs_from_central(k, v, central)}
    sources = statement_sources(config_path)
    picked = [(names, text, node) for names, text, node in sources
              if new_names(names, renames) & changed
              and not set(names) & ROOT_PATH_KEYS]
    literals = [literal_texts(new_names(names, renames) & changed, own)
                for names, _, _ in picked]
    sources_kept = [(names, node) for (names, _, node), lit
                    in zip(picked, literals) if lit is None]
    check_personal(sources_kept, renames, personal)
    texts = [moved_text(text, lit, names, renames)
             for (names, text, _), lit in zip(picked, literals)]
    needed = set().union(*(used_names(node) for _, node in sources_kept))
    functions = [text for names, text, node in sources
                 if isinstance(node, ast.FunctionDef) and names[0] in needed]
    moved = set().union(*(new_names(names, renames)
                          for names, _, _ in picked))
    return functions + texts + unsourced_literals(changed - moved, own) \
        + aliases


def check_personal(sources_kept: list[tuple[list[str], ast.AST]],
                   renames: dict[str, str], personal: set[str]) -> None:
    """ Refuse a statement whose source is moved and that also sets a
    setting myconfig.py sets: it would set that setting again. """
    clashes = sorted(set().union(*(new_names(names, renames) & personal
                                   for names, _ in sources_kept)))
    if clashes:
        raise ValueError(f'{CAR_CONFIG}: a statement that is no literal '
                         f'also sets {clashes}, which {MYCONFIG} sets: '
                         f'move it by hand')


def unsourced_literals(names: set[str], own: dict) -> list[str]:
    """ `NAME = value` for settings set in no top level statement of
    config.py, like in an if block; refuses a value that is no literal. """
    texts = {name: literal_text(name, own[name]) for name in sorted(names)}
    missing = [name for name, text in texts.items() if text is None]
    if missing:
        raise ValueError(f'{CAR_CONFIG}: {missing} are set in no top level '
                         f'statement and are no literals: move them by hand')
    return list(texts.values())


def personal_aliases(renames: dict[str, str],
                     personal: set[str]) -> list[str]:
    """ `NEW = OLD` for each renamed setting that myconfig.py sets under
    its old name only. """
    return [f'{renames[k]} = {k}' for k in sorted(personal)
            if k in renames and renames[k] not in personal]


def new_names(names: list[str], renames: dict[str, str]) -> set[str]:
    """ The names a statement defines, renamed. """
    return {renames.get(n, n) for n in names}


def literal_texts(names: set[str], own: dict) -> list[str] | None:
    """ `NAME = value` for every name of a statement, if all are literal
    settings; None otherwise. """
    texts = [literal_text(n, own[n]) if n in own else None
             for n in sorted(names)]
    return texts if all(texts) else None  # type: ignore[return-value]


def moved_text(text: str, literals: list[str] | None, names: list[str],
               renames: dict[str, str]) -> str:
    """ The text of a moved statement: its comments and literal values, or
    its source if a value is no literal, then its renamed settings set
    under their new names. """
    if literals is not None:
        return comment_lines(text) + '\n'.join(literals)
    aliases = [f'{renames[n]} = {n}' for n in names if n in renames]
    return '\n'.join([text] + aliases)


MOVED_HEADING = f'Settings moved from {CAR_CONFIG}, which differ from the ' \
    f'central config'
RENAMED_HEADING = 'Renamed settings, under their new names'


def append_block(myconfig_path: str, statements: list[str],
                 heading: str = MOVED_HEADING) -> None:
    """ Append statements to myconfig.py under a heading. """
    with open(myconfig_path, 'a') as f:
        f.write(f'\n\n# {heading}\n\n' + '\n\n'.join(statements) + '\n')


def rename_migrated_settings(car_path: str, myconfig: str = MYCONFIG
                             ) -> str | None:
    """
    For a car whose config.py was moved before some settings were renamed:
    its backup config.py.bak tells the kind of car, and myconfig.py gets
    `NEW = OLD` for each renamed setting it sets under its old name only.

    :param car_path: the car directory
    :param myconfig: the personal config file name
    :return:         path of the updated myconfig.py, or None if nothing
                     was renamed
    """
    backup = os.path.join(car_path, CAR_CONFIG + BACKUP_SUFFIX)
    myconfig_path = os.path.join(car_path, myconfig)
    if not (os.path.exists(backup) and os.path.exists(myconfig_path)):
        return None
    renames = renames_of(set(settings(load_file(backup))))
    aliases = personal_aliases(renames, set(settings(
        load_file(myconfig_path))))
    if not aliases:
        return None
    append_block(myconfig_path, aliases, RENAMED_HEADING)
    logger.info(f'Renamed settings in {myconfig_path}: {aliases}')
    return myconfig_path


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
