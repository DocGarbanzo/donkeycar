"""
Creators of part types that need more than keyword arguments to be made.
Each is registered with @creator under the type name the car yaml uses.
"""
import logging

from donkeycar.assembly.factory import creator  # noqa: F401

logger = logging.getLogger(__name__)
