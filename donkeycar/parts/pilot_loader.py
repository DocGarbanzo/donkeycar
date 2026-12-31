"""
The pilot part, which drives with the model of a model file, and the
loading of that file at start and again when the file changes.

A model file is either a whole model (.h5, .keras, .tflite, .trt, .pth) or
a .json architecture with its weights in a .weights file of the same name.
"""
import copy
import logging
import time
from typing import Any, Sequence

from donkeycar.parts.image_transformations import ImageTransformations

logger = logging.getLogger(__name__)

WHOLE_MODEL_EXTENSIONS = ('.h5', '.trt', '.tflite', '.pth', '.keras')
JSON_EXTENSION = '.json'
WEIGHTS_EXTENSION = '.weights'


def is_whole_model(model_path):
    """ True if the file holds the whole model, weights included. """
    return any(ext in model_path for ext in WHOLE_MODEL_EXTENSIONS)


def check_model_path(model_path):
    """ Raise ValueError for a model file of an unknown format. """
    if is_whole_model(model_path) or JSON_EXTENSION in model_path:
        return
    raise ValueError(f'Unknown extension type of model file {model_path}')


def load_model(pilot, model_path):
    """ Load a whole model into the pilot. """
    start = time.time()
    print('loading model', model_path)
    pilot.load(model_path)
    print(f'finished loading in {time.time() - start} sec.')


def load_weights(pilot, weights_path):
    """ Load weights into the pilot's model; a failure is only printed. """
    start = time.time()
    try:
        print('loading model weights', weights_path)
        pilot.model.load_weights(weights_path)
        print(f'finished loading in {time.time() - start} sec.')
    except Exception as e:
        print(e)
        print('ERR>> problems loading weights', weights_path)


def load_model_json(pilot, json_path):
    """ Make the pilot's model from a .json architecture file. """
    start = time.time()
    print('loading model json', json_path)
    from tensorflow.python import keras
    try:
        with open(json_path, 'r') as handle:
            pilot.model = keras.models.model_from_json(handle.read())
        print(f'finished loading json in {time.time() - start} sec.')
    except Exception as e:
        print(e)
        print("ERR>> problems loading model json", json_path)


def weights_path_of(json_path):
    """ The weights file that belongs to a .json model file. """
    return json_path.replace(JSON_EXTENSION, WEIGHTS_EXTENSION)


def load_pilot(pilot, model_path):
    """ Load a model file into the pilot, as the car starts. """
    check_model_path(model_path)
    if is_whole_model(model_path):
        load_model(pilot, model_path)
        return
    load_model_json(pilot, model_path)
    load_weights(pilot, weights_path_of(model_path))


def reload_pilot(pilot, model_path):
    """
    Load a changed model file into the pilot while driving: the whole
    model, or for a .json model only its weights.
    """
    if is_whole_model(model_path):
        load_model(pilot, model_path)
        return
    load_weights(pilot, weights_path_of(model_path))


class PilotReloader:
    """
    Reloads the pilot's model file when its input is true, for example
    when a FileWatcher saw the file change.
    """
    def __init__(self, pilot, model_path):
        """
        :param pilot:      the pilot whose model is reloaded
        :param model_path: the model file
        """
        self.pilot = pilot
        self.model_path = model_path

    def run(self, reload):
        if reload:
            reload_pilot(self.pilot, self.model_path)

    def shutdown(self):
        return


#: the memory key of the IMU vector a model reads if use_imu()
IMU_INPUT = 'car/imu'
#: the memory key of the lap percentages a model reads if use_lap_pct()
LAP_PCT_INPUT = 'lap_pct'
#: the inputs a pilot passes on only if its model reads them, with the
#: model method that tells
MODEL_INPUTS = {IMU_INPUT: 'use_imu', LAP_PCT_INPUT: 'use_lap_pct'}


class Pilot:
    """
    Drives with the model of a model file: it gives what the model gives,
    usually steering and throttle, from the camera image and the other
    inputs the model reads.

    The pilot database (database.json in MODELS_PATH) holds the type of a
    trained model and the settings it was trained with, like its
    TRANSFORMATIONS and ROI_CROP_*.  The pilot makes its model with a copy
    of the car configuration that has these settings, and applies the
    image transformations of TRANSFORMATIONS and POST_TRANSFORMATIONS to
    its image itself, as in training.  The car configuration is not
    changed.  Without a database entry the model type is `model_type`, or
    DEFAULT_MODEL_TYPE if that is None.

    `inputs` are the memory keys of its loop inputs, the image first: a car
    yaml gives the same list to both, with a yaml anchor.  The list holds
    every input the pilot could use: IMU_INPUT goes to the model only if
    model.use_imu() and LAP_PCT_INPUT only if model.use_lap_pct() (see
    MODEL_INPUTS); every other input always.
    """
    def __init__(self, cfg: Any, model_path: str | None = None,
                 model_type: str | None = None,
                 inputs: Sequence[str] = ('cam/image_array',)) -> None:
        """
        :param cfg:        the car configuration
        :param model_path: the model file, or None for an untrained model
        :param model_type: the model type if the pilot database has none
        :param inputs:     the memory keys of the loop inputs, image first
        """
        # imported here: the database module imports pandas
        from donkeycar.pipeline.database import trained_model
        stored_type, settings = trained_model(cfg, model_path)
        self.model_type = stored_type or model_type or cfg.DEFAULT_MODEL_TYPE
        self.cfg = with_settings(cfg, settings)
        self.model = make_model(self.cfg, self.model_type, model_path)
        self.transformations = ImageTransformations(
            self.cfg, 'TRANSFORMATIONS', 'POST_TRANSFORMATIONS')
        self.used = used_inputs(self.model, list(inputs))

    def run(self, image: Any, *values: Any) -> Any:
        """
        :param image:  the camera image
        :param values: the other inputs, in the order of `inputs`
        :return:       the outputs of the model
        """
        if image is not None:
            image = self.transformations.run(image)
        return self.model.run(image, *(values[i] for i in self.used))

    def shutdown(self) -> None:
        self.model.shutdown()


def with_settings(cfg: Any, settings: dict[str, Any]) -> Any:
    """ A copy of the car configuration with the given settings. """
    changed = copy.copy(cfg)
    for name, value in settings.items():
        setattr(changed, name, value)
    return changed


def make_model(cfg: Any, model_type: str | None,
               model_path: str | None) -> Any:
    """ The model of a type, as `donkey train` makes it for that type,
    with its model file loaded if one is given. """
    # imported here: utils imports the model modules lazily, and tests
    # replace get_model_by_type there
    from donkeycar.utils import get_model_by_type
    if model_path:
        # refuse an unknown file before making a model, which can take long
        check_model_path(model_path)
    model = get_model_by_type(model_type, cfg)
    if model_path:
        load_pilot(model, model_path)
    return model


def used_inputs(model: Any, inputs: list[str]) -> list[int]:
    """
    The positions, after the image, of the inputs the model reads.

    :param model:  the model
    :param inputs: the memory keys of the pilot's inputs, image first
    :return:       positions in the inputs after the image
    """
    unread = {key for key, method in MODEL_INPUTS.items()
              if not reads(model, method)}
    missing = set(MODEL_INPUTS) - unread - set(inputs)
    if missing:
        raise ValueError(f'The model reads {sorted(missing)}, which are '
                         f'not among the pilot inputs {inputs}')
    others = inputs[1:]
    return [i for i, key in enumerate(others) if key not in unread]


def reads(model: Any, method: str) -> bool:
    """ What a method like use_lap_pct() of the model says; False for a
    model without it. """
    answer = getattr(model, method, None)
    return bool(answer and answer())
