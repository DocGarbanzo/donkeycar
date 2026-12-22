import importlib
import logging
from typing import Any

import cv2
import numpy as np
from simple_pid import PID

logger = logging.getLogger(__name__)


def colour_camera_error(cfg):
    """
    The reason the cv_control car cannot start with this camera, or None.

    LineFollower finds the line by HSV colour (COLOR_THRESHOLD_LOW/HIGH)
    and cannot run on greyscale images, so it needs a colour camera with
    IMAGE_DEPTH = 3.  The simulator gives colour images, so it is not
    checked.
    """
    if getattr(cfg, "DONKEY_GYM", False):
        return None
    reason = ("its autopilot, donkeycar.parts.line_follower.LineFollower, "
              "finds the line by colour (COLOR_THRESHOLD_LOW/HIGH)")
    alternative = ("or set CV_CONTROLLER_MODULE and CV_CONTROLLER_CLASS to "
                   "a controller that works on greyscale images.")
    if getattr(cfg, "CAMERA_TYPE", None) == "MIGHTY":
        return (f'cv_control cannot start: {reason}, but CAMERA_TYPE = '
                f'"MIGHTY" is a monochrome camera. In myconfig.py choose a '
                f'colour camera (e.g. PICAM, WEBCAM or CVCAM) with '
                f'IMAGE_DEPTH = 3, {alternative}')
    if getattr(cfg, "IMAGE_DEPTH", 3) == 1:
        return (f'cv_control cannot start: {reason}, but IMAGE_DEPTH = 1 '
                f'gives greyscale images. In myconfig.py set IMAGE_DEPTH = '
                f'3, {alternative}')
    return None


def check_colour_camera(cfg):
    """ Raise ValueError if the line follower cannot use the camera. """
    error = colour_camera_error(cfg)
    if error:
        raise ValueError(error)


def cv_controller(cfg: Any, pid: Any, module: str, class_name: str) -> Any:
    """
    A computer vision controller that the configuration names, like a
    custom CV_CONTROLLER_MODULE and CV_CONTROLLER_CLASS of the cv_control
    car: the class `class_name` of module `module`, made as
    class_name(pid, cfg), the way custom controllers expect it.  The
    controller must keep the PID controller as its attribute pid, which
    the PID tuning parts adjust.

    :param cfg:        the car configuration
    :param pid:        the steering PID controller
    :param module:     the dotted module name, like CV_CONTROLLER_MODULE
    :param class_name: the class name, like CV_CONTROLLER_CLASS
    :return:           the controller
    """
    controller_class = getattr(importlib.import_module(module), class_name)
    controller = controller_class(pid, cfg)
    if getattr(controller, 'pid', None) is not pid:
        raise ValueError(f'{module}.{class_name} must keep its PID '
                         f'controller as the attribute pid, which the PID '
                         f'tuning behaviors adjust')
    return controller


class LineFollower:
    '''
    OpenCV based controller
    This controller takes a horizontal slice of the image at a set Y coordinate.
    Then it converts to HSV and does a color thresh hold to find the yellow pixels.
    It does a histogram to find the pixel of maximum yellow. Then is uses that iPxel
    to guid a PID controller which seeks to maintain the max yellow at the same point
    in the image.

    It needs a colour camera: its class method check refuses a monochrome one
    before the car makes any part.
    '''
    @classmethod
    def check(cls, cfg):
        """ Refuse a camera without colour images, see
        colour_camera_error. """
        check_colour_camera(cfg)

    def __init__(self, pid, cfg):
        self.overlay_image = cfg.OVERLAY_IMAGE
        self.scan_y = cfg.SCAN_Y   # num pixels from the top to start horiz scan
        self.scan_height = cfg.SCAN_HEIGHT  # num pixels high to grab from horiz scan
        self.color_thr_low = np.asarray(cfg.COLOR_THRESHOLD_LOW)  # hsv dark yellow
        self.color_thr_hi = np.asarray(cfg.COLOR_THRESHOLD_HIGH)  # hsv light yellow
        self.target_pixel = cfg.TARGET_PIXEL  # of the N slots above, which is the ideal relationship target
        self.target_threshold = cfg.TARGET_THRESHOLD # minimum distance from target_pixel before a steering change is made.
        self.confidence_threshold = cfg.CONFIDENCE_THRESHOLD  # percentage of yellow pixels that must be in target_pixel slice
        self.steering = 0.0 # from -1 to 1
        self.throttle = cfg.THROTTLE_INITIAL # from -1 to 1
        # how much to change throttle when off the line; CV_THROTTLE_STEP in
        # the central config, THROTTLE_STEP in an older cv_control config
        self.delta_th = cfg.CV_THROTTLE_STEP \
            if hasattr(cfg, 'CV_THROTTLE_STEP') else cfg.THROTTLE_STEP
        self.throttle_max = cfg.THROTTLE_MAX
        self.throttle_min = cfg.THROTTLE_MIN

        self.pid = pid


    def get_i_color(self, cam_img):
        '''
        get the horizontal index of the color at the given slice of the image
        input: cam_image, an RGB numpy array
        output: index of max color, value of cumulative color at that index, and mask of pixels in range
        '''
        # take a horizontal slice of the image
        iSlice = self.scan_y
        scan_line = cam_img[iSlice : iSlice + self.scan_height, :, :]

        # convert to HSV color space
        img_hsv = cv2.cvtColor(scan_line, cv2.COLOR_RGB2HSV)

        # make a mask of the colors in our range we are looking for
        mask = cv2.inRange(img_hsv, self.color_thr_low, self.color_thr_hi)

        # which index of the range has the highest amount of yellow?
        hist = np.sum(mask, axis=0)
        max_yellow = np.argmax(hist)

        return max_yellow, hist[max_yellow], mask


    def run(self, cam_img):
        '''
        main runloop of the CV controller
        input: cam_image, an RGB numpy array
        output: steering, throttle, and the image.
        If overlay_image is True, then the output image
        includes and overlay that shows how the 
        algorithm is working; otherwise the image
        is just passed-through untouched. 
        '''
        if cam_img is None:
            return 0, 0, False, None

        max_yellow, confidence, mask = self.get_i_color(cam_img)
        conf_thresh = 0.001

        if self.target_pixel is None:
            # Use the first run of get_i_color to set our relationship with the yellow line.
            # You could optionally init the target_pixel with the desired value.
            self.target_pixel = max_yellow
            logger.info(f"Automatically chosen line position = {self.target_pixel}")

        if self.pid.setpoint != self.target_pixel:
            # this is the target of our steering PID controller
            self.pid.setpoint = self.target_pixel

        if confidence >= self.confidence_threshold:
            # invoke the controller with the current yellow line position
            # get the new steering value as it chases the ideal
            self.steering = self.pid(max_yellow)

            # slow down linearly when away from ideal, and speed up when close
            if abs(max_yellow - self.target_pixel) > self.target_threshold:
                # we will be turning, so slow down
                if self.throttle > self.throttle_min:
                    self.throttle -= self.delta_th
                if self.throttle < self.throttle_min:
                    self.throttle = self.throttle_min
            else:
                # we are going straight, so speed up
                if self.throttle < self.throttle_max:
                    self.throttle += self.delta_th
                if self.throttle > self.throttle_max:
                    self.throttle = self.throttle_max
        else:
            logger.info(f"No line detected: confidence {confidence} < {self.confidence_threshold}")

        # show some diagnostics
        if self.overlay_image:
            cam_img = self.overlay_display(cam_img, mask, max_yellow, confidence)

        return self.steering, self.throttle, cam_img

    def overlay_display(self, cam_img, mask, max_yellow, confidense):
        '''
        composite mask on top the original image.
        show some values we are using for control
        '''

        mask_exp = np.stack((mask, ) * 3, axis=-1)
        iSlice = self.scan_y
        img = np.copy(cam_img)
        img[iSlice : iSlice + self.scan_height, :, :] = mask_exp
        # img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)

        display_str = []
        display_str.append("STEERING:{:.1f}".format(self.steering))
        display_str.append("THROTTLE:{:.2f}".format(self.throttle))
        display_str.append("I YELLOW:{:d}".format(max_yellow))
        display_str.append("CONF:{:.2f}".format(confidense))

        y = 10
        x = 10

        for s in display_str:
            cv2.putText(img, s, color=(0, 0, 0), org=(x ,y), fontFace=cv2.FONT_HERSHEY_SIMPLEX, fontScale=0.4)
            y += 10

        return img

