"""
Creators of part types that need more than keyword arguments to be made.
Each is registered with @creator under the type name the car yaml uses.

Plan functions, registered with @plan_function, are called by car yaml
expressions as `fn.<name>` while the plan is made, before any part exists.
"""
import logging
import socket
from typing import Any

from donkeycar.assembly.factory import creator, plan_function
from donkeycar.parts.plot import Plotter

logger = logging.getLogger(__name__)

SIM_PORT = 9091
SIM_LOOP_HZ = 20
# whether a model type reads lap percentages; it depends on the type only
_USES_LAP_PCT: dict[str | None, bool] = {}


@plan_function('trained_config')
def trained_config(cfg: Any, model_path: str) -> Any:
    """
    The config with the settings a model was trained with, like its
    TRANSFORMATIONS, taken from the pilot database into cfg.  Without an
    entry of the model in the database cfg stays as it is.

    :param cfg:        the car configuration, changed in place
    :param model_path: the model file
    :return:           cfg
    """
    pilot_type(cfg, model_path, None)
    return cfg


@plan_function('pilot_type')
def pilot_type(cfg: Any, model_path: str, model_type: str | None
               ) -> str | None:
    """
    The model type of a model file: the type stored in the pilot database,
    or the given one if the database has no entry.  Like trained_config it
    takes the training settings of the model into cfg.

    :param cfg:        the car configuration, changed in place
    :param model_path: the model file
    :param model_type: the type if the database has no entry
    :return:           the model type
    """
    from donkeycar.pipeline.database import update_config_from_database
    return update_config_from_database(cfg, model_path, model_type)


@plan_function('pilot_uses_lap_pct')
def pilot_uses_lap_pct(cfg: Any, model_type: str | None) -> bool:
    """
    True if a pilot of the model type reads the lap percentages.  Answering
    needs a pilot object without its weights, so the answer is kept per
    model type.

    :param cfg:        the car configuration
    :param model_type: the model type
    :return:           whether the pilot reads lap percentages
    """
    if model_type in _USES_LAP_PCT:
        return _USES_LAP_PCT[model_type]
    from donkeycar.utils import get_model_by_type
    _USES_LAP_PCT[model_type] = \
        get_model_by_type(model_type, cfg).use_lap_pct()
    return _USES_LAP_PCT[model_type]


@creator('pilot')
def pilot(cfg: Any, model_path: str, model_type: str | None = None) -> Any:
    """
    A pilot of a model type with the weights of a model file loaded.

    :param cfg:        the car configuration
    :param model_path: the model file
    :param model_type: the model type, None for cfg.DEFAULT_MODEL_TYPE
    :return:           the pilot
    """
    from donkeycar.utils import get_model_by_type
    logger.info(f'Using auto-pilot {model_path} of type {model_type}')
    model = get_model_by_type(model_type, cfg)
    model.load(model_path)
    return model


@creator('plotter', makes=Plotter)
def plotter(names: list[str]) -> Plotter:
    """
    A Plotter that prints its inputs under the given names.

    :param names: one name per input
    :return:      the plotter
    """
    return Plotter(*names)


@creator('donkey_gym')
def donkey_gym(loop_hz: int, **arguments: Any) -> Any:
    """
    A DonkeyGymEnv that starts a new simulator only if none answers at the
    host already.

    :param loop_hz:   the rate of the vehicle loop, which must be 20 Hz
    :param arguments: the arguments of DonkeyGymEnv except new_sim
    :return:          the gym environment
    """
    from donkeycar.parts.dgym import DonkeyGymEnv
    if loop_hz != SIM_LOOP_HZ:
        raise ValueError(f'Sim needs {SIM_LOOP_HZ}Hz, not {loop_hz}')
    host = arguments.get('host', '127.0.0.1')
    port = arguments.get('port', SIM_PORT)
    return DonkeyGymEnv(new_sim=not is_listening(host, port), **arguments)


def is_listening(host: str, port: int) -> bool:
    """ True if a server accepts connections at the host and port. """
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        return sock.connect_ex((host, port)) == 0
