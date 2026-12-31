"""
Parts that decide who drives: the user or the pilot.
"""


class DriveMode:
    """
    Chooses the steering and throttle that go to the drivetrain, from the
    user or from the pilot, by the drive mode.
    """
    def __init__(self, ai_throttle_mult: float = 1.0) -> None:
        """
        :param ai_throttle_mult: scale throttle in autopilot mode
        """
        self.ai_throttle_mult = ai_throttle_mult

    def run(self, mode, user_steering, user_throttle, pilot_steering,
            pilot_throttle):
        """
        :param mode:           'user'|'local_angle'|'local'
        :param user_steering:  steering value in user (manual) mode
        :param user_throttle:  throttle value in user (manual) mode
        :param pilot_steering: steering value in autopilot mode
        :param pilot_throttle: throttle value in autopilot mode
        :return: tuple of (steering, throttle); the throttle is scaled by
                 ai_throttle_mult in autopilot mode
        """
        if mode == 'user':
            return user_steering, user_throttle
        steering = pilot_steering if pilot_steering else 0.0
        if mode == 'local_angle':
            return steering, user_throttle
        throttle = pilot_throttle * self.ai_throttle_mult \
            if pilot_throttle else 0.0
        return steering, throttle


class UserPilotCondition:
    """
    Gives the run conditions of the user and the pilot parts, and the image
    the web page shows.
    """
    def __init__(self, show_pilot_image: bool = False) -> None:
        """
        :param show_pilot_image: True to show the pilot image in pilot
                                 mode, False to show the user image
        """
        self.show_pilot_image = show_pilot_image

    def run(self, mode, user_image, pilot_image):
        """
        :param mode:        'user'|'local_angle'|'local'
        :param user_image:  image to show in user mode
        :param pilot_image: image to show in pilot mode
        :return: tuple of (user condition, pilot condition, web image)
        """
        if mode == 'user':
            return True, False, user_image
        image = pilot_image if self.show_pilot_image else user_image
        return False, True, image


class PilotCondition:
    """ True when the pilot drives, that is in every mode but 'user'. """
    def run(self, mode):
        return mode != 'user'


class AiRecordingCondition:
    """
    Records always while the pilot drives; in 'user' mode the recording
    state the user set decides.
    """
    def run(self, mode, recording):
        """
        :param mode:      'user'|'local_angle'|'local'
        :param recording: the recording state the user set
        :return: True in a pilot mode, else recording
        """
        if mode == 'user':
            return recording
        return True
