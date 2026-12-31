"""
Run a car from its car yaml file, or analyze its loop.  This is what
`donkey drive --template car.yaml` does in a car directory.
"""
import argparse
import configparser
import logging
import logging.handlers
import os
from typing import Any

from donkeycar.assembly.analyzer import CarLoopAnalyzer
from donkeycar.assembly.builder import CarBuilder, CarPlan, load_car_file
from donkeycar.config import CAR_CONFIG, MYCONFIG, load_config

logger = logging.getLogger(__name__)

LOG_FORMAT = '%(asctime)s [%(levelname)s] %(name)s %(funcName)s: %(message)s'
LOG_FILE_BYTES = 100_000_000
LOG_FILE_COUNT = 10


def add_option_arguments(parser: argparse.ArgumentParser,
                         defaults: dict[str, Any]) -> None:
    """
    Add the options a car yaml declares to a command line parser.  An
    option with default false becomes a flag; any other option takes a
    value, converted to the type of its default when there is one.
    """
    for name, default in defaults.items():
        flag = f'--{name}'
        if default is False:
            parser.add_argument(flag, action='store_true', dest=name,
                                help='car option, default false')
            continue
        parser.add_argument(flag, type=option_type(default), default=default,
                            dest=name, help=f'car option, default {default}')


def option_type(default: Any) -> Any:
    """ The converter of a command line value, from the option default. """
    if isinstance(default, bool):
        return parse_bool
    if default is None:
        return str
    if isinstance(default, (list, dict)):
        raise ValueError(f'A car option must default to a single value, '
                         f'not {default}')
    return type(default)


def parse_bool(text: str) -> bool:
    """ Read a true or false command line value. """
    if text.lower() in ('1', 'true', 'yes', 'on'):
        return True
    if text.lower() in ('0', 'false', 'no', 'off'):
        return False
    raise argparse.ArgumentTypeError(f'expected true or false, got {text}')


def parse_options(car_file: str, args: list[str]) -> dict[str, Any]:
    """ The option values of a run, from the command line arguments, and
    `verbose`, which every car has. """
    defaults = load_car_file(car_file).get('options') or {}
    parser = argparse.ArgumentParser(
        prog=f'donkey drive --template {car_file}',
        description='Drive the car of a car yaml file. The car options '
                    'below are declared in its options block.',
        epilog=f'Also: --myconfig FILE, the personal config (default '
               f'{MYCONFIG}); --analyze [PDF], do not drive but print the '
               f'car loop analysis and write its graph to PDF.')
    parser.add_argument('--verbose', action='store_true',
                        help='set the donkeycar logger to DEBUG')
    add_option_arguments(parser, defaults)
    return vars(parser.parse_args(args))


def setup_logging(car_path: str) -> None:
    """
    Log to the console and, if the car directory has a logs folder, to a
    rotating file in it.  A logging.conf in the car directory sets the
    level of single loggers; it is read with configparser, so the console
    and file handlers stay in place.
    """
    handlers = [logging.StreamHandler()] + log_file_handlers(car_path)
    logging.basicConfig(handlers=handlers, format=LOG_FORMAT, force=True,
                        level=logging.getLogger().level)
    apply_logging_conf(os.path.join(car_path, 'logging.conf'))


def log_file_handlers(car_path: str) -> list[logging.Handler]:
    """ A rotating log file in the logs folder of the car, if it has one. """
    log_dir = os.path.join(car_path, 'logs')
    if not os.path.isdir(log_dir):
        return []
    handler = logging.handlers.RotatingFileHandler(
        os.path.join(log_dir, 'log.txt'), maxBytes=LOG_FILE_BYTES,
        backupCount=LOG_FILE_COUNT)
    handler.doRollover()
    return [handler]


def apply_logging_conf(path: str) -> None:
    """ Set logger levels from the [logger_*] sections of a logging.conf. """
    if not os.path.exists(path):
        return
    parser = configparser.ConfigParser()
    parser.read(path)
    sections = [parser[s] for s in parser.sections()
                if s.startswith('logger_') and parser[s].get('level')]
    for section in sections:
        name = section.get('qualname', '') or None
        logging.getLogger(name).setLevel(section['level'].upper())
    logger.info(f'Applied logger levels from {path}')


def analyze(plan: CarPlan, pdf_path: str) -> str:
    """ Print the loop report and write the loop graph to a PDF. """
    analyzer = CarLoopAnalyzer(plan)
    print(analyzer.report())
    return analyzer.write_pdf(pdf_path)


def default_pdf_path(car_file: str) -> str:
    """ The PDF next to the car file: car.yaml gives car_loop.pdf. """
    base = os.path.splitext(os.path.abspath(car_file))[0]
    return f'{base}_loop.pdf'


def drive(car_file: str, option_args: list[str], myconfig: str = MYCONFIG,
          analyze_to: str | None = None, car_path: str | None = None) -> Any:
    """
    Load the config, build the car of a car yaml file and run its loop; or,
    with analyze_to, only analyze its loop.

    :param car_file:    the car yaml file
    :param option_args: command line arguments for the options of the yaml
    :param myconfig:    personal config file in the car directory
    :param analyze_to:  PDF path for the loop graph; nothing is made or run
    :param car_path:    car directory, default the current directory
    :return:            the result of Vehicle.start(), or the PDF path
    """
    # options first, so that --help works in any car folder
    options = parse_options(car_file, option_args)
    verbose = options.pop('verbose')
    car_path = os.path.abspath(car_path or os.getcwd())
    legacy_config = os.path.join(car_path, CAR_CONFIG)
    if os.path.exists(legacy_config):
        raise RuntimeError(f'{legacy_config} exists. Car yaml files use the '
                           f'central config: run "donkey update" in the car '
                           f'directory to move its settings to {myconfig}.')
    cfg = load_config(legacy_config, myconfig=myconfig, car_path=car_path)
    builder = CarBuilder(cfg, car_file, options)
    if analyze_to:
        return analyze(builder.plan(), analyze_to)
    setup_logging(car_path)
    if verbose:
        logging.getLogger('donkeycar').setLevel(logging.DEBUG)
    logger.info(f'Starting car {car_file} with options {options}')
    # the car screen of the UI reads this to stop the car
    logger.info(f'PID: {os.getpid()}')
    return builder.build().start()
