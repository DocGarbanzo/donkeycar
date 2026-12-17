"""
Loading a pilot's model file at start and again when the file changes.

A model file is either a whole model (.h5, .keras, .tflite, .trt, .pth) or
a .json architecture with its weights in a .weights file of the same name.
"""
import time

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
