"""
Creators of part types that need more than keyword arguments to be made.
Each is registered with @creator under the type name the car yaml uses.

Plan functions, registered with @plan_function, are called by car yaml
expressions as `fn.<name>` while the plan is made, before any part exists.
"""
import importlib
import logging
import os
import socket
from typing import Any

from donkeycar.assembly.factory import creator, plan_function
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
from donkeycar.parts.plot import Plotter

logger = logging.getLogger(__name__)

SIM_PORT = 9091
SIM_LOOP_HZ = 20
# whether a model type reads lap percentages; it depends on the type only
_USES_LAP_PCT: dict[str | None, bool] = {}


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


@creator('plotter', makes=Plotter)
def plotter(names: list[str]) -> Plotter:
    """
    A Plotter that prints its inputs under the given names.

    :param names: one name per input
    :return:      the plotter
    """
    return Plotter(*names)


@creator('donkey_gym')
def donkey_gym(loop_hz: int | None = None, hide_cuda: bool = False,
               **arguments: Any) -> Any:
    """
    A DonkeyGymEnv that starts a new simulator only if none answers at the
    host already.

    :param loop_hz:   the rate of the vehicle loop, if the car needs the
                      simulator rate of SIM_LOOP_HZ; None to not check it
    :param hide_cuda: hide the CUDA devices first: the simulator uses CUDA,
                      and a pilot that uses it as well runs out of
                      resources; the cars list the simulator before their
                      pilot, so it is made first
    :param arguments: the arguments of DonkeyGymEnv except new_sim
    :return:          the gym environment
    """
    from donkeycar.parts.dgym import DonkeyGymEnv
    from donkeycar.utils import hide_cuda_devices
    if loop_hz is not None and loop_hz != SIM_LOOP_HZ:
        raise ValueError(f'Sim needs {SIM_LOOP_HZ}Hz, not {loop_hz}')
    if hide_cuda:
        hide_cuda_devices()
    host = arguments.get('host', '127.0.0.1')
    port = arguments.get('port', SIM_PORT)
    return DonkeyGymEnv(new_sim=not is_listening(host, port), **arguments)


def is_listening(host: str, port: int) -> bool:
    """ True if a server accepts connections at the host and port. """
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        return sock.connect_ex((host, port)) == 0


@creator('cv_controller')
def cv_controller(cfg: Any, pid: Any, module: str, class_name: str) -> Any:
    """
    The computer vision controller of the cv_control car: the class
    `class_name` of module `module`, made as class_name(pid, cfg), the way
    custom controllers expect it.  A controller keeps the PID controller
    as its attribute pid, which the PID tuning parts adjust.

    :param cfg:        the car configuration
    :param pid:        the steering PID controller
    :param module:     the dotted module name, like CV_CONTROLLER_MODULE
    :param class_name: the class name, like CV_CONTROLLER_CLASS
    """
    controller_class = getattr(importlib.import_module(module), class_name)
    controller = controller_class(pid, cfg)
    if getattr(controller, 'pid', None) is not pid:
        raise ValueError(f'{module}.{class_name} must keep its PID '
                         f'controller as the attribute pid, which the PID '
                         f'tuning behaviors adjust')
    return controller


@plan_function('donkeycar_log_level')
def donkeycar_log_level() -> int:
    """ The level of the donkeycar logger, which --verbose sets to DEBUG. """
    return logging.getLogger('donkeycar').getEffectiveLevel()


@plan_function('check_colour_camera')
def check_colour_camera(cfg: Any) -> bool:
    """ Refuse a camera the cv controller cannot use, before any hardware
    is made; true otherwise. """
    from donkeycar.parts.line_follower import check_colour_camera as check
    check(cfg)
    return True


@plan_function('check_pose_settings')
def check_pose_settings(cfg: Any) -> bool:
    """ Refuse the retired GPS_SOURCE = 'mighty' before any hardware is
    made; true otherwise. """
    from donkeycar.parts.mighty import check_pose_settings as check
    check(cfg)
    return True


@creator('t265')
def t265(cfg: Any) -> Any:
    """
    The Intel Realsense T265 pose camera, without image output, which the
    python API does not deliver.  With wheel odometry (HAVE_ODOM) it reads
    the odometry calibration file WHEEL_ODOM_CALIB, which must exist.
    """
    calibration = cfg.WHEEL_ODOM_CALIB if cfg.HAVE_ODOM else None
    if calibration and not os.path.exists(calibration):
        raise FileNotFoundError(
            f'{calibration}: you must supply a json file when using odom '
            f'with T265. There is a sample file in templates: cp '
            f'donkeycar/donkeycar/templates/calibration_odometry.json .')
    from donkeycar.parts.realsense2 import RS_T265
    return RS_T265(image_output=False, calib_filename=calibration)
