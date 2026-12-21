"""
Plan functions, registered with @plan_function, are called by car yaml
expressions as `fn.<name>` while the plan is made, before any part exists.
"""
import logging

from donkeycar.assembly.factory import plan_function

logger = logging.getLogger(__name__)


@plan_function('donkeycar_log_level')
def donkeycar_log_level() -> int:
    """ The level of the donkeycar logger, which --verbose sets to DEBUG. """
    return logging.getLogger('donkeycar').getEffectiveLevel()
