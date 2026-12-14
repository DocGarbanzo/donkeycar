"""
Creators of part types that need more than keyword arguments to be made.
Each is registered with @creator under the type name the car yaml uses.
"""
import logging
import os
from typing import Any

from donkeycar.assembly.factory import creator
from donkeycar.parts.datastore import TubHandler
from donkeycar.parts.tub_v2 import TubWriter

logger = logging.getLogger(__name__)


@creator('new_tub_writer', makes=TubWriter)
def make_new_tub_writer(path: str, inputs: list[str], types: list[str],
                        metadata: list[str] | None = None) -> Any:
    """
    A tub writer that records into a new tub folder under `path`, named
    tub_<number>_<date> with the next free number, as TubHandler names it.
    """
    os.makedirs(path, exist_ok=True)
    tub_path = TubHandler(path=path).create_tub_path()
    return TubWriter(tub_path, inputs=inputs, types=types,
                     metadata=metadata or [])


@creator('model_pilot')
def make_model_pilot(model_type: str, cfg: Any,
                     model_path: str | None = None) -> Any:
    """
    The pilot of a model type, as `donkey train` makes it for that type,
    that loads its model from model_path if one is given.
    """
    from donkeycar.utils import get_model_by_type
    pilot = get_model_by_type(model_type, cfg)
    if model_path:
        pilot.load(model_path)
    return pilot
