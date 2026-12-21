"""
Creators of part types that need more than keyword arguments to be made.
Each is registered with @creator under the type name the car yaml uses.

Plan functions, registered with @plan_function, are called by car yaml
expressions as `fn.<name>` while the plan is made, before any part exists.
"""
import logging
from typing import Any

from donkeycar.assembly.factory import creator, plan_function

logger = logging.getLogger(__name__)

# whether a model type reads lap percentages; it depends on the type only
_USES_LAP_PCT: dict[str | None, bool] = {}


@creator('pilot')
def pilot(cfg: Any, model_type: str | None = None,
          model_path: str | None = None) -> Any:
    """
    The pilot of a model type, as `donkey train` makes it for that type,
    with its model file loaded if one is given.

    :param cfg:        the car configuration
    :param model_type: the model type, like 'linear'; None for
                       cfg.DEFAULT_MODEL_TYPE
    :param model_path: the model file, or None for an untrained pilot
    """
    from donkeycar.parts.pilot_loader import check_model_path, load_pilot
    from donkeycar.utils import get_model_by_type
    if model_path:
        # refuse an unknown file before making a model, which can take long
        check_model_path(model_path)
    made = get_model_by_type(model_type, cfg)
    if not model_path:
        return made
    load_pilot(made, model_path)
    return made


@plan_function('pilot_type')
def pilot_type(cfg: Any, model_path: str, model_type: str | None
               ) -> str | None:
    """
    The model type of a model file: the type stored in the pilot database,
    or the given one if the database has no entry.  It also takes the
    settings the model was trained with, like its TRANSFORMATIONS, from the
    database into cfg, so a car file computes it once in its values block
    and reads those settings from cfg afterwards.

    :param cfg:        the car configuration, changed in place
    :param model_path: the model file; without one cfg stays as it is
    :param model_type: the type if the database has no entry
    :return:           the model type
    """
    if not model_path:
        return model_type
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


@plan_function('donkeycar_log_level')
def donkeycar_log_level() -> int:
    """ The level of the donkeycar logger, which --verbose sets to DEBUG. """
    return logging.getLogger('donkeycar').getEffectiveLevel()
