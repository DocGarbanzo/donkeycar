"""
Creators of part types that need more than keyword arguments to be made.
Each is registered with @creator under the type name the car yaml uses.
"""
import logging
from typing import Any

from donkeycar.assembly.factory import creator
from donkeycar.parts.controls import (
    AxisButton,
    StopVehicleGesture,
    UserSteering,
    UserThrottle,
    get_behavior_map,
    get_control_scaling,
    is_bound_to_axis,
)
from donkeycar.parts.controls import mapping as behaviors
from donkeycar.parts.pipe import Pipe

logger = logging.getLogger(__name__)


@creator('controller_steering', makes=UserSteering)
def controller_steering(cfg: Any) -> UserSteering:
    """
    The steering a controller drives, scaled the way CONTROLLER_TYPE wants:
    a gamepad by JOYSTICK_STEERING_SCALE, an RC receiver not at all.
    """
    scaling = get_control_scaling(cfg)
    return UserSteering(scale=scaling.steering_scale,
                        dead_zone=cfg.JOYSTICK_DEADZONE)


@creator('controller_throttle', makes=UserThrottle)
def controller_throttle(cfg: Any) -> UserThrottle:
    """
    The throttle a controller drives, scaled and turned the way
    CONTROLLER_TYPE wants: a gamepad by JOYSTICK_MAX_THROTTLE and
    JOYSTICK_THROTTLE_DIR, an RC receiver not at all.
    """
    scaling = get_control_scaling(cfg)
    return UserThrottle(direction=scaling.throttle_direction,
                        scale=scaling.throttle_scale,
                        dead_zone=cfg.JOYSTICK_DEADZONE)


@creator('behavior_press')
def behavior_press(cfg: Any, behavior: str, direction: int = 1) -> Any:
    """
    A part that turns a behavior into a press for a run condition.  Bound
    to an axis, like a dpad reported as an axis, it is an AxisButton, which
    fires once when the axis is pushed in `direction` and not again on
    release.  Bound to a button, or unbound, it passes the behavior on.

    :param cfg:       the car configuration, for the behavior map
    :param behavior:  the behavior memory key
    :param direction: which way along an axis counts, 1 or -1
    """
    if is_bound_to_axis(get_behavior_map(cfg), behavior):
        return AxisButton(direction=direction)
    return Pipe()


@creator('stop_vehicle_gesture', makes=StopVehicleGesture)
def stop_vehicle_gesture(cfg: Any) -> StopVehicleGesture:
    """
    The stop vehicle gesture for the controller of the configuration: a
    chord when the behavior map binds the stop to an axis, else the stop
    button while the modifier is held.
    """
    behavior_map = get_behavior_map(cfg)
    return StopVehicleGesture(
        axes=is_bound_to_axis(behavior_map, behaviors.STOP_VEHICLE),
        modifier=behaviors.STOP_VEHICLE_MODIFIER in behavior_map)


@creator('pilot')
def pilot(cfg: Any, model_type: str, model_path: str | None = None) -> Any:
    """
    The pilot of a model type, as `donkey train` makes it for that type,
    with its model file loaded if one is given.

    :param cfg:        the car configuration
    :param model_type: the model type, like 'linear'
    :param model_path: the model file, or None for an untrained pilot
    """
    from donkeycar.parts.pilot_loader import check_model_path, load_pilot
    from donkeycar.utils import get_model_by_type
    if not model_path:
        return get_model_by_type(model_type, cfg)
    # refuse an unknown file before making a model, which can take long
    check_model_path(model_path)
    made = get_model_by_type(model_type, cfg)
    load_pilot(made, model_path)
    return made
