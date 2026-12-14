import argparse
import ast
import io
import os
import shutil
import stat
import sys
import time
import logging
from socket import socket, AF_INET, SOCK_DGRAM
from threading import Thread
from progress.bar import IncrementalBar

import donkeycar as dk
from donkeycar.management.joystick_creator import CreateJoystick
from donkeycar.management.tub import TubManager
from donkeycar.management.imupath import ImuPathCommand
from donkeycar.management.segment import SegmentCommand
from donkeycar.config import (CAR_CONFIG, CENTRAL_CONFIG, MYCONFIG,
                              TEMPLATES_PATH)
from donkeycar.config_migration import migrate_car_config
from donkeycar.utils import normalize_image, load_image, math

PACKAGE_PATH = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
HELP_CONFIG = f'{CAR_CONFIG} in the car folder, which only cars made ' \
    f'before the central config have. default: ./{CAR_CONFIG}'
logger = logging.getLogger(__name__)

SCRIPT_PATH = os.path.join(PACKAGE_PATH, '..', 'scripts')
CAR_FILE_SUFFIX = '.yaml'
CAR_FILE = 'car' + CAR_FILE_SUFFIX
# <template>_<command>.yaml holds another command of a car template
COMMAND_SEPARATOR = '_'
DEFAULT_TEMPLATE = 'donkey5'

ONE_BYTE_SCALE = 1.0 / 255.0


def make_dir(path):
    real_path = os.path.expanduser(path)
    print('making dir ', real_path)
    if not os.path.exists(real_path):
        os.makedirs(real_path)
    return real_path


def load_config(config_path, myconfig=MYCONFIG):
    """
    Load the config of the car whose folder holds config_path.  The file
    itself is only needed by cars that still have their own config.py;
    other cars use the central config and their myconfig.py.
    """
    conf = os.path.expanduser(config_path)
    car_path = os.path.dirname(os.path.abspath(conf))
    if not os.path.isdir(car_path):
        logger.error(f"No car folder at {car_path}. Add --config to specify "
                     f"a file in the car folder or run from the car folder.")
        return None
    try:
        return dk.load_config(conf, myconfig, car_path=car_path)
    except Exception as e:
        logger.error(f"Exception {e} while loading config of {car_path}")
        return None


class BaseCommand(object):
    pass


class CreateCar(BaseCommand):

    def parse_args(self, args):
        parser = argparse.ArgumentParser(prog='createcar',
                                         usage='%(prog)s [options]')
        parser.add_argument('--path', default=None,
                            help='path where to create car folder')
        parser.add_argument('--template', default=None,
                            help='name of the car yaml template to use, '
                                 f'one of {car_templates()}')
        parser.add_argument('--overwrite', action='store_true',
                            help='should replace existing files')
        return parser.parse_args(args)

    def run(self, args):
        args = self.parse_args(args)
        self.create_car(path=args.path,
                        template=args.template,
                        overwrite=args.overwrite)

    def create_car(self, path, template=DEFAULT_TEMPLATE, overwrite=False):
        """
        Set up a car folder: the data, models and logs folders, the car
        yaml file car.yaml and the personal config myconfig.py.  The car
        has no config.py; the central config of the package holds the
        defaults.
        """
        template = template or DEFAULT_TEMPLATE
        check_template(template)
        path = make_dir(path or '~/mycar')
        print(f"Creating car folder: {path}")
        for folder in ('models', 'data', 'logs'):
            make_dir(os.path.join(path, folder))
        copy_batch_train(path, overwrite)
        if template not in car_templates():
            create_python_car(template, path, overwrite)
            return
        copy_car_file(template, path, overwrite)
        create_myconfig(path)
        print("Donkey setup complete. Start the car in its folder with: "
              f"donkey drive --template {CAR_FILE}")


def yaml_names():
    """ The names of all yaml files in the templates folder. """
    return sorted(os.path.splitext(f)[0] for f in os.listdir(TEMPLATES_PATH)
                  if f.endswith(CAR_FILE_SUFFIX))


def car_templates():
    """
    The names of the car yaml templates that ship with donkeycar.  A file
    <template>_<command>.yaml beside <template>.yaml holds another command
    of that car, like its calibration, and is no template of its own.
    """
    names = yaml_names()
    return [n for n in names if not split_command(n, names)]


def split_command(name, names):
    """ (template, command) if `name` is a command file of one of the
    templates in `names`, else None. """
    split = [(t, name[len(t + COMMAND_SEPARATOR):]) for t in names
             if name.startswith(t + COMMAND_SEPARATOR)]
    return split[0] if split else None


def command_files(template):
    """ The command files of a template as {command: yaml name}. """
    names = yaml_names()
    splits = {n: split_command(n, names) for n in names}
    return {split[1]: n for n, split in splits.items()
            if split and split[0] == template}


def template_file(name, suffix):
    """ The path of a file in the templates folder. """
    return os.path.join(TEMPLATES_PATH, name + suffix)


def is_python_template(template):
    """ True for a Python car template with its config file. """
    return os.path.exists(template_file(template, '.py')) and \
        os.path.exists(template_file('cfg_' + template, '.py'))


def check_template(template, python_too=True):
    """ Raise if there is no car yaml template, or with python_too no
    Python car template either, of this name. """
    if template in car_templates():
        return
    if python_too and is_python_template(template):
        return
    raise ValueError(f'No car template {template}; the templates are '
                     f'{car_templates()}')


def copy_car_file(template, path, overwrite):
    """
    Copy the car yaml template to car.yaml in the car folder, and each of
    its command files <template>_<command>.yaml to <command>.yaml.
    """
    check_template(template, python_too=False)
    copies = {command + CAR_FILE_SUFFIX: name
              for command, name in command_files(template).items()}
    # the car file last, so a command file can never take its place
    copies[CAR_FILE] = template
    for target, name in copies.items():
        copy_template_file(name, os.path.join(path, target), overwrite)


def copy_template_file(name, target, overwrite):
    """ Copy one yaml file of the templates folder unless it exists. """
    if os.path.exists(target) and not overwrite:
        print(f'{target} already exists. Delete it or use --overwrite to '
              f'replace it.')
        return
    print(f"Copying car template {name} to {target}")
    shutil.copyfile(template_file(name, CAR_FILE_SUFFIX), target)


def create_myconfig(path, config=CENTRAL_CONFIG):
    """
    Create myconfig.py from its template, followed by the config with
    every line commented out, so all settings are at hand.
    """
    target = os.path.join(path, MYCONFIG)
    if os.path.exists(target):
        return
    print("Copying my car config overrides")
    shutil.copyfile(template_file('myconfig', '.py'), target)
    with open(target, 'a') as mcfg:
        mcfg.writelines('# ' + line for line in config_body(config))


def config_body(config):
    """ The lines of a config file after its docstring. """
    with open(config) as f:
        source = f.read()
    body = ast.parse(source).body
    has_docstring = body and isinstance(body[0], ast.Expr) and \
        isinstance(body[0].value, ast.Constant)
    start = body[0].end_lineno if has_docstring else 0
    return source.splitlines(keepends=True)[start:]


def create_python_car(template, path, overwrite):
    """
    Copy a Python car template to manage.py and its config to config.py.
    Only for the Python templates not yet converted to car yaml files;
    removed together with them.
    """
    app = template_file(template, '.py')
    config = template_file('cfg_' + template, '.py')
    copies = [(app, 'manage.py'), (config, CAR_CONFIG)]
    kept = [n for _, n in copies if os.path.exists(os.path.join(path, n))
            and not overwrite]
    for name in kept:
        print(f'{name} already exists. Delete it and rerun createcar to '
              f'replace.')
    for source, name in [c for c in copies if c[1] not in kept]:
        shutil.copyfile(source, os.path.join(path, name))
    os.chmod(os.path.join(path, 'manage.py'), stat.S_IRWXU)
    create_myconfig(path, config)


def copy_batch_train(path, overwrite):
    """ Copy the batch training script into the car folder. """
    target = os.path.join(path, 'batch_train.sh')
    if os.path.exists(target) and not overwrite:
        print('batch_train.sh already exists. Delete it and rerun '
              'createcar to replace.')
        return
    print("Copying batch_train.sh. Adjust before training.")
    shutil.copyfile(os.path.join(SCRIPT_PATH, 'batch_train.sh'), target)
    os.chmod(target, stat.S_IRWXU)


class UpdateCar(BaseCommand):
    """
    Run in a car folder.  Moves the settings of an old car config.py into
    myconfig.py and, with --template, replaces car.yaml by the template.
    """

    def parse_args(self, args):
        parser = argparse.ArgumentParser(prog='update',
                                         usage='%(prog)s [options]')
        parser.add_argument('--template', default=None,
                            help='car yaml template to copy to car.yaml, '
                                 f'one of {car_templates()}')
        parser.add_argument('--myconfig', default=MYCONFIG,
                            help='personal config file of the car')
        return parser.parse_args(args)

    def run(self, args):
        args = self.parse_args(args)
        car_path = os.getcwd()
        moved_to = migrate_car_config(car_path, args.myconfig)
        if moved_to:
            print(f'Moved the settings of config.py that differ from the '
                  f'central config to {moved_to}; config.py is removed.')
        if args.template:
            copy_car_file(args.template, car_path, overwrite=True)
        create_myconfig(car_path)


class Drive(BaseCommand):
    """
    Run in a car folder: build the car of a car yaml file and drive it, or
    analyze its loop.
    """

    def parse_args(self, args):
        # no help here: --help goes on to the parser of the car options,
        # which lists them together with these
        parser = argparse.ArgumentParser(prog='drive', add_help=False,
                                         allow_abbrev=False)
        parser.add_argument('--template', default=CAR_FILE,
                            help=f'car yaml file, default {CAR_FILE}')
        parser.add_argument('--myconfig', default=MYCONFIG,
                            help='personal config file of the car')
        parser.add_argument('--analyze', nargs='?', const='', default=None,
                            metavar='PDF',
                            help='do not drive; print the car loop analysis '
                                 'and write its graph to PDF, default '
                                 '<car file>_loop.pdf')
        return parser.parse_known_args(args)

    def run(self, args):
        from donkeycar.assembly.drive import default_pdf_path, drive
        parsed, option_args = self.parse_args(args)
        analyze_to = None
        if parsed.analyze is not None:
            analyze_to = parsed.analyze or default_pdf_path(parsed.template)
        drive(parsed.template, option_args, myconfig=parsed.myconfig,
              analyze_to=analyze_to)


class FindCar(BaseCommand):
    def parse_args(self, args):
        pass

    def run(self, args):
        print('Looking up your computer IP address...')
        s = socket(AF_INET, SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        print('Your IP address: %s ' % s.getsockname()[0])
        s.close()

        print("Finding your car's IP address...")
        cmd = "sudo nmap -sP " + ip + "/24 | awk '/^Nmap/{ip=$NF}/B8:27:EB/{print ip}'"
        cmdRPi4 = "sudo nmap -sP " + ip + "/24 | awk '/^Nmap/{ip=$NF}/DC:A6:32/{print ip}'"
        print("Your car's ip address is:")
        os.system(cmd)
        os.system(cmdRPi4)


class CalibrateCar(BaseCommand):

    def parse_args(self, args):
        parser = argparse.ArgumentParser(prog='calibrate',
                                         usage='%(prog)s [options]')
        parser.add_argument('--channel', help="The channel you'd like to "
                                              "calibrate [0-15]")
        parser.add_argument('--address', default='0x40',
                            help="The i2c address you'd like to calibrate "
                                 "[default 0x40]")
        parser.add_argument('--bus', default=None,
                            help="The i2c bus you'd like to calibrate "
                                 "[default autodetect]")
        parser.add_argument('--pwmFreq', default=60,
                            help="The frequency to use for the PWM")
        parser.add_argument('--arduino', dest='arduino', action='store_true',
                            help='Use arduino pin for PWM '
                                 '(calibrate pin=<channel>)')
        parser.add_argument('--pwm_pin', default=None,
                            help='The PWM pin to calibrate in the usual '
                                 'format like "PCA9685:1:60.13"')
        parser.set_defaults(arduino=False)
        parsed_args = parser.parse_args(args)
        return parsed_args

    def run(self, args):
        args = self.parse_args(args)

        if args.arduino:
            from donkeycar.parts.actuator import ArduinoFirmata

            channel = int(args.channel)
            arduino_controller = ArduinoFirmata(servo_pin=channel)
            print('init Arduino PWM on pin %d' % (channel))
            input_prompt = "Enter a PWM setting to test ('q' for quit) (0-180): "

        elif args.pwm_pin is not None:
            from donkeycar.parts.actuator import PulseController
            from donkeycar.parts import pins

            pwm_pin = None
            try:
                pwm_pin = pins.pwm_pin_by_id(args.pwm_pin)
            except ValueError as e:
                print(e)
                print("See pins.py for a description of pin specification strings.")
                exit(-1)
            print(f'init pin {args.pwm_pin}')
            freq = int(args.pwmFreq)
            print(f"Using PWM freq: {freq}")
            c = PulseController(pwm_pin)
            input_prompt = "Enter a PWM setting to test ('q' for quit) (0-1500): "
            print()

        else:
            from donkeycar.parts.actuator import PCA9685
            from donkeycar.parts.sombrero import Sombrero

            Sombrero()  # setup pins for Sombrero hat

            channel = int(args.channel)
            busnum = None
            if args.bus:
                busnum = int(args.bus)
            address = int(args.address, 16)
            print('init PCA9685 on channel %d address %s bus %s'
                  %(channel, str(hex(address)), str(busnum)))
            freq = int(args.pwmFreq)
            print(f"Using PWM freq: {freq}")
            c = PCA9685(channel, address=address, busnum=busnum, frequency=freq)
            input_prompt = "Enter a PWM setting to test ('q' for quit) " \
                           "(0-1500): "
            print()

        while True:
            try:
                val = input(input_prompt)
                if val == 'q' or val == 'Q':
                    break
                pmw = int(val)
                if args.arduino == True:
                    arduino_controller.set_pulse(channel, pmw)
                else:
                    c.run(pmw)
            except KeyboardInterrupt:
                print("\nKeyboardInterrupt received, exit.")
                break
            except Exception as ex:
                print(f"Oops, {ex}")


class MakeMovieShell(BaseCommand):
    '''
    take the make movie args and then call make movie command
    with lazy imports
    '''
    def __init__(self):
        self.deg_to_rad = math.pi / 180.0

    def parse_args(self, args):
        parser = argparse.ArgumentParser(prog='makemovie')
        parser.add_argument('--tub', help='The tub to make movie from')
        parser.add_argument(
            '--out',
            default='tub_movie.mp4',
            help='The movie filename to create. default: tub_movie.mp4')
        parser.add_argument('--config', default='./config.py', help=HELP_CONFIG)
        parser.add_argument('--model', default=None, help='the model to use to show control outputs')
        parser.add_argument('--type', default=None, required=False, help='the model type to load')
        parser.add_argument('--salient', action="store_true", help='should we overlay salient map showing activations')
        parser.add_argument('--start', type=int, default=0, help='first frame to process')
        parser.add_argument('--end', type=int, default=-1, help='last frame to process')
        parser.add_argument('--scale', type=int, default=2, help='make image frame output larger by X mult')
        parser.add_argument(
            '--draw-user-input',
            default=True, action='store_false',
            help='show user input on the video')
        parsed_args = parser.parse_args(args)
        return parsed_args, parser

    def run(self, args):
        '''
        Load the images from a tub and create a movie from them.
        Movie
        '''
        args, parser = self.parse_args(args)
        from donkeycar.management.makemovie import MakeMovie

        mm = MakeMovie()
        mm.run(args, parser)


class ShowHistogram(BaseCommand):

    def parse_args(self, args):
        parser = argparse.ArgumentParser(prog='tubhist',
                                         usage='%(prog)s [options]')
        parser.add_argument('--tub', nargs='+', help='paths to tubs')
        parser.add_argument('--record', default=None,
                            help='name of record to create histogram')
        parser.add_argument('--out', default=None,
                            help='path where to save histogram end with .png')
        parsed_args = parser.parse_args(args)
        return parsed_args

    def show_histogram(self, tub_paths, record_name, out):
        """
        Produce a histogram of record type frequency in the given tub
        """
        import pandas as pd
        from matplotlib import pyplot as plt
        from donkeycar.parts.tub_v2 import Tub

        output = out or os.path.basename(tub_paths)
        path_list = tub_paths.split(",")
        records = [record for path in path_list for record
                   in Tub(path, read_only=True)]
        df = pd.DataFrame(records)
        df.drop(columns=["_index", "_timestamp_ms"], inplace=True)
        # this prints it to screen
        if record_name is not None:
            df[record_name].hist(bins=50)
        else:
            df.hist(bins=50)

        try:
            if out is not None:
                filename = output
            else:
                if record_name is not None:
                    filename = f"{output}_hist_{record_name.replace('/', '_')}.png"
                else:
                    filename = f"{output}_hist.png"
            plt.savefig(filename)
            logger.info(f'saving image to: {filename}')
        except Exception as e:
            logger.error(str(e))
        plt.show()

    def run(self, args):
        args = self.parse_args(args)
        if isinstance(args.tub, list):
            args.tub = ','.join(args.tub)
        self.show_histogram(args.tub, args.record, args.out)


class ShowCnnActivations(BaseCommand):

    def __init__(self):
        import matplotlib.pyplot as plt
        self.plt = plt

    def get_activations(self, image_path, model_path, cfg):
        '''
        Extracts features from an image

        returns activations/features
        '''
        from tensorflow.keras.models import load_model, Model

        model_path = os.path.expanduser(model_path)
        image_path = os.path.expanduser(image_path)

        model = load_model(model_path, compile=False)
        image = load_image(image_path, cfg)[None, ...]

        conv_layer_names = self.get_conv_layers(model)
        input_layer = model.get_layer(name='img_in').input
        activations = []
        for conv_layer_name in conv_layer_names:
            output_layer = model.get_layer(name=conv_layer_name).output

            layer_model = Model(inputs=[input_layer], outputs=[output_layer])
            activations.append(layer_model.predict(image)[0])
        return activations

    def create_figure(self, activations):
        import math
        cols = 6

        for i, layer in enumerate(activations):
            fig = self.plt.figure()
            fig.suptitle(f'Layer {i+1}')

            print(f'layer {i+1} shape: {layer.shape}')
            feature_maps = layer.shape[2]
            rows = math.ceil(feature_maps / cols)

            for j in range(feature_maps):
                self.plt.subplot(rows, cols, j + 1)

                self.plt.imshow(layer[:, :, j])

        self.plt.show()

    def get_conv_layers(self, model):
        conv_layers = []
        for layer in model.layers:
            if layer.__class__.__name__ == 'Conv2D':
                conv_layers.append(layer.name)
        return conv_layers

    def parse_args(self, args):
        parser = argparse.ArgumentParser(prog='cnnactivations',
                                         usage='%(prog)s [options]')
        parser.add_argument('--image', help='path to image')
        parser.add_argument('--model', default=None, help='path to model')
        parser.add_argument('--config', default='./config.py', help=HELP_CONFIG)

        parsed_args = parser.parse_args(args)
        return parsed_args

    def run(self, args):
        args = self.parse_args(args)
        cfg = load_config(args.config)
        activations = self.get_activations(args.image, args.model, cfg)
        self.create_figure(activations)


class ShowPredictionPlots(BaseCommand):

    def plot_predictions(self, cfg, tub_paths, model_path, limit, model_type,
                         noshow, dark=False):
        """
        Plot model predictions for angle and throttle against data from tubs.
        """
        import matplotlib.pyplot as plt
        import pandas as pd
        from pathlib import Path
        from donkeycar.pipeline.types import TubDataset

        model_path = os.path.expanduser(model_path)
        model = dk.utils.get_model_by_type(model_type, cfg)
        # This just gets us the text for the plot title:
        if model_type is None:
            model_type = cfg.DEFAULT_MODEL_TYPE
        model.load(model_path)

        user_angles = []
        user_throttles = []
        pilot_angles = []
        pilot_throttles = []

        base_path = Path(os.path.expanduser(tub_paths)).absolute().as_posix()
        dataset = TubDataset(config=cfg, tub_paths=[base_path],
                             seq_size=model.seq_size())
        records = dataset.get_records()[:limit]
        bar = IncrementalBar('Inferencing', max=len(records))

        output_names = list(model.output_shapes()[1].keys())
        for tub_record in records:
            input_dict = model.x_transform(
                tub_record, lambda x: normalize_image(x))
            pilot_angle, pilot_throttle = \
                model.inference_from_dict(input_dict)
            user_angle = tub_record.underlying['user/angle']
            user_throttle = tub_record.underlying['user/throttle']
            user_angles.append(user_angle)
            user_throttles.append(user_throttle)
            pilot_angles.append(pilot_angle)
            pilot_throttles.append(pilot_throttle)
            bar.next()

        bar.finish()
        angles_df = pd.DataFrame({'user_angle': user_angles,
                                  'pilot_angle': pilot_angles})
        throttles_df = pd.DataFrame({'user_throttle': user_throttles,
                                     'pilot_throttle': pilot_throttles})
        if dark:
            plt.style.use('dark_background')
        fig = plt.figure('Tub Plot')
        fig.set_layout_engine('tight')
        title = f"Model Predictions\nTubs: {tub_paths}\nModel: {model_path}\n" \
                f"Type: {model_type}"
        fig.suptitle(title)
        ax1 = fig.add_subplot(211)
        ax2 = fig.add_subplot(212)
        angles_df.plot(ax=ax1)
        throttles_df.plot(ax=ax2)
        ax1.legend(loc=4)
        ax2.legend(loc=4)
        plt.savefig(model_path + '_pred.png')
        logger.info(f'Saving tubplot at {model_path}_pred.png')
        if not noshow:
            plt.show()

    def parse_args(self, args):
        parser = argparse.ArgumentParser(prog='tubplot', usage='%(prog)s [options]')
        parser.add_argument('--tub', nargs='+', help='The tub to make plot from')
        parser.add_argument('--model', default=None, help='model for predictions')
        parser.add_argument('--limit', type=int, default=1000, help='how many records to process')
        parser.add_argument('--type', default=None, help='model type')
        parser.add_argument('--noshow', default=False, action="store_true",
                            help='if plot is shown in window')
        parser.add_argument('--config', default='./config.py', help=HELP_CONFIG)

        parsed_args = parser.parse_args(args)
        return parsed_args

    def run(self, args):
        args = self.parse_args(args)
        args.tub = ','.join(args.tub)
        cfg = load_config(args.config)
        self.plot_predictions(cfg, args.tub, args.model, args.limit,
                              args.type, args.noshow)


class Train(BaseCommand):

    def parse_args(self, args):
        HELP_FRAMEWORK = 'the AI framework to use (tensorflow|pytorch). ' \
                         'Defaults to config.DEFAULT_AI_FRAMEWORK'
        parser = argparse.ArgumentParser(prog='train', usage='%(prog)s [options]')
        parser.add_argument('--tub', nargs='+', help='tub data for training')
        parser.add_argument('--model', default=None, help='output model name')
        parser.add_argument('--type', default=None, help='model type')
        parser.add_argument('--config', default='./config.py', help=HELP_CONFIG)
        parser.add_argument('--myconfig', default='./myconfig.py',
                            help='file name of myconfig file, defaults to '
                                 'myconfig.py')
        parser.add_argument('--framework',
                            choices=['tensorflow', 'pytorch', None],
                            required=False,
                            help=HELP_FRAMEWORK)
        parser.add_argument('--checkpoint', type=str,
                            help='location of checkpoint to resume training from')
        parser.add_argument('--transfer', type=str, help='transfer model')
        parser.add_argument('--comment', type=str,
                            help='comment added to model database - use '
                                 'double quotes for multiple words')
        parsed_args = parser.parse_args(args)
        return parsed_args

    def run(self, args):
        args = self.parse_args(args)
        my_cfg = args.myconfig
        cfg = load_config(args.config, my_cfg)
        if args.tub:
            args.tub = ','.join(args.tub)
        else:
            args.tub = cfg.DATA_PATH

        framework = args.framework if args.framework \
            else getattr(cfg, 'DEFAULT_AI_FRAMEWORK', 'tensorflow')

        if framework == 'tensorflow':
            from donkeycar.pipeline.training import train
            train(cfg, args.tub, args.model, args.type, args.transfer,
                  args.comment)
        elif framework == 'pytorch':
            from donkeycar.parts.pytorch.torch_train import train
            train(cfg, args.tub, args.model, args.type,
                  checkpoint_path=args.checkpoint)
        else:
            logger.error(f"Unrecognized framework: {framework}. Please specify "
                         f"one of 'tensorflow' or 'pytorch'")


class ModelDatabase(BaseCommand):

    def parse_args(self, args):
        parser = argparse.ArgumentParser(prog='models',
                                         usage='%(prog)s [options]')
        parser.add_argument('--config', default='./config.py', help=HELP_CONFIG)
        parser.add_argument('--group', action="store_true",
                            default=False,
                            help='group tubs and plot separately')
        parsed_args = parser.parse_args(args)
        return parsed_args

    def run(self, args):
        from donkeycar.pipeline.database import PilotDatabase
        args = self.parse_args(args)
        cfg = load_config(args.config)
        p = PilotDatabase(cfg)
        pilot_txt, tub_txt, _ = p.pretty_print(args.group)
        print(pilot_txt)
        print(tub_txt)


class Gui(BaseCommand):
    def run(self, args):
        os.environ.setdefault('KIVY_LOG_MODE', 'MIXED')
        os.environ.setdefault('TF_CPP_MIN_LOG_LEVEL', '3')
        os.environ.setdefault('TF_LITE_LOG_VERBOSITY', '-1')
        from donkeycar.management.ui.ui import main
        main()


class Monitor(BaseCommand):
    def __init__(self):
        self.t = Thread(target=self.update, args=())
        self.t.daemon = True
        self.my_socket = None
        self.buf = 16000
        self.count = 0
        self.socket_data = (None, None)

    def update(self):
        while True:
            self.socket_data = self.my_socket.recvfrom(self.buf)

    def parse_args(self, args):
        parser = argparse.ArgumentParser(prog='monitor',
                                         usage='%(prog)s [options]')
        parser.add_argument('--scale', help='scale frame size', default=1.0)
        parser.add_argument('--config', default='./config.py',
                            help='location of config file to use. default: '
                                 './config.py')
        parsed_args = parser.parse_args(args)
        return parsed_args

    def run(self, args):
        from PIL import Image
        import cv2
        import numpy as np

        args = self.parse_args(args)
        cfg = load_config(args.config)
        address = (cfg.PC_HOSTNAME, cfg.FPV_PORT)
        self.my_socket = socket(AF_INET, SOCK_DGRAM)
        self.my_socket.bind(address)
        cv2.namedWindow('Donkey FPV', cv2.WINDOW_NORMAL)
        scale = float(args.scale)
        self.t.start()
        print('Donkey FPV monitor starting up on host {} port {}. Receiving '
              'data from {}. Frame scaling by {}'
              .format(*address, self.socket_data[1], scale))
        count = 0
        proc_time = 0.0
        last_time = time.time()

        try:
            while True:
                if self.socket_data[0] is None:
                    continue
                b = io.BytesIO(self.socket_data[0])
                image = Image.open(b)
                img_np = np.array(image) * ONE_BYTE_SCALE
                img_scaled = cv2.resize(img_np, None, fx=scale, fy=scale) \
                    if scale != 1.0 else img_np
                img_scaled_bgr = img_scaled[..., ::-1]
                cv2.imshow('Donkey FPV', img_scaled_bgr)
                cv2.waitKey(1)
                now = time.time()
                proc_time += now - last_time
                last_time = now
                count += 1
        except KeyboardInterrupt:
            pass

        cv2.destroyAllWindows()
        self.my_socket.close()
        print('Processed {0:} frames with average rate {1:3.1f}fps'
              .format(count, count / proc_time))


def execute_from_command_line():
    """
    This is the function linked to the "donkey" terminal command.
    """
    commands = {
        'createcar': CreateCar,
        'drive': Drive,
        'findcar': FindCar,
        'calibrate': CalibrateCar,
        'tubclean': TubManager,
        'tubplot': ShowPredictionPlots,
        'tubhist': ShowHistogram,
        'makemovie': MakeMovieShell,
        'createjs': CreateJoystick,
        'cnnactivations': ShowCnnActivations,
        'update': UpdateCar,
        'train': Train,
        'models': ModelDatabase,
        'ui': Gui,
        'monitor': Monitor,
        'imupath': ImuPathCommand,
        'segment': SegmentCommand,
    }

    args = sys.argv[:]

    if len(args) > 1 and args[1] in commands.keys():
        command = commands[args[1]]
        c = command()
        c.run(args[2:])
    else:
        dk.utils.eprint('Usage: The available commands are:')
        dk.utils.eprint(list(commands.keys()))


if __name__ == "__main__":
    execute_from_command_line()
