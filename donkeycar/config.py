import os
import types
import logging

logger = logging.getLogger(__name__)

# the shipped car templates and the central config
TEMPLATES_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              'templates')
CENTRAL_CONFIG = os.path.join(TEMPLATES_PATH, 'config.py')
# the config file of a car made before the central config
CAR_CONFIG = 'config.py'
# the personal settings of a car
MYCONFIG = 'myconfig.py'


class Config:
    
    def from_pyfile(self, filename, preset=None):
        """
        Load the upper case names of a python file.

        :param filename: the python file
        :param preset:   names to define before the file runs
        """
        d = types.ModuleType('config')
        d.__file__ = filename
        d.__dict__.update(preset or {})
        try:
            with open(filename, mode='rb') as config_file:
                exec(compile(config_file.read(), filename, 'exec'), d.__dict__)
        except IOError as e:
            e.strerror = (f'Unable to load configuration file {e.strerror} '
                          f'from path: {filename}')
            raise
        self.from_object(d)
        return True

    def from_object(self, obj):
        for key in dir(obj):
            if key.isupper():
                setattr(self, key, getattr(obj, key))

    def from_dict(self, d, keys=[]):
        msg = 'Overwriting config with: '
        for k, v in d.items():
            if k.isupper():
                if k in keys or not keys:
                    setattr(self, k, v)
                    msg += f'{k}:{v}, '
        logger.info(msg)

    def __str__(self):
        result = []
        for key in dir(self):
            if key.isupper():
                result.append((key, getattr(self, key)))
        return str(result)

    def show(self):
        for attr in dir(self):
            if attr.isupper():
                print(attr, ":", getattr(self, attr))

    def to_pyfile(self, path):
        lines = []
        for attr in dir(self):
            if attr.isupper():
                v = getattr(self, attr)
                if isinstance(v, str):
                    v = f'"{v}"'
                lines.append(f'{attr} = {v}{os.linesep}')
        with open(path, 'w') as f:
            f.writelines(lines)


def find_legacy_config(car_path=None):
    """
    The config.py of a car created before the central config, or None: in
    car_path if given, else in the directory of the running script or in
    the current directory.
    """
    paths = [os.path.join(directory, CAR_CONFIG)
             for directory in legacy_config_directories(car_path)]
    return next((path for path in paths if os.path.exists(path)), None)


def legacy_config_directories(car_path):
    """ The directories to look for a car's own config.py in: car_path if
    given, else the directory of the running script and the current one. """
    if car_path:
        return [os.path.expanduser(car_path)]
    import __main__ as main
    main_file = getattr(main, '__file__', None)
    if not main_file:
        return [os.path.curdir]
    return [os.path.dirname(os.path.realpath(main_file)), os.path.curdir]


def base_config(config_path, car_path, myconfig):
    """
    The config before personal settings: the car's own config.py if it has
    one, else the central config for the car folder.
    """
    cfg = Config()
    if not (config_path and os.path.exists(config_path)):
        logger.info(f'Loading the central config {CENTRAL_CONFIG}')
        cfg.from_pyfile(CENTRAL_CONFIG, preset={'CAR_PATH': car_path})
        return cfg
    logger.warning(f'Loading the car\'s own config file {config_path}. '
                   f'Cars no longer need one: run "donkey update" in the '
                   f'car directory to move its settings to {myconfig}.')
    cfg.from_pyfile(config_path)
    return cfg


def load_config(config_path=None, myconfig=MYCONFIG, car_path=None):
    """
    Load the configuration of a car.

    The central config of the donkeycar package holds the defaults of all
    settings; the car's myconfig.py replaces some of them.  A car created
    before the central config has its own config.py, which is then loaded
    instead of the central config.

    :param config_path: a car's own config.py; None looks for one in
                        car_path, or without car_path next to the running
                        script and in the current directory
    :param myconfig:    file name or path of the personal settings
    :param car_path:    the car directory; defaults to the directory of
                        config_path, or the current directory
    :return:            the Config
    """
    if config_path is None:
        config_path = find_legacy_config(car_path)
    if car_path is None:
        car_path = os.path.dirname(os.path.abspath(config_path)) \
            if config_path else os.getcwd()
    car_path = os.path.abspath(os.path.expanduser(car_path))
    cfg = base_config(config_path, car_path, myconfig)
    personal_cfg_path = os.path.join(car_path, os.path.expanduser(myconfig))
    if not os.path.exists(personal_cfg_path):
        logger.warning(f"personal config: file not found {personal_cfg_path}")
        return cfg
    logger.info(f"loading personal config over-rides from {personal_cfg_path}")
    personal_cfg = Config()
    personal_cfg.from_pyfile(personal_cfg_path)
    cfg.from_object(personal_cfg)
    return cfg
