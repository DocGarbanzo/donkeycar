import os
import re
from functools import partial
from subprocess import Popen, PIPE, STDOUT
import logging

from kivy.clock import Clock
from kivy.properties import NumericProperty, ObjectProperty, StringProperty, \
    ListProperty, BooleanProperty

from donkeycar.management.ui.common import get_app_screen, AppScreen, status
from donkeycar.management.ui.rc_file_handler import rc_handler


logger = logging.getLogger(__name__)


def pid_in(line):
    """ The process id in a line 'PID: 12345' that donkey drive logs, or
    None if the line has none. """
    found = re.search(r'PID: (\d+)', line)
    return int(found.group(1)) if found else None


class CarScreen(AppScreen):
    """ Screen for interacting with the car. """
    config = ObjectProperty(force_dispatch=True, allownone=True)
    files = ListProperty()
    car_dir = StringProperty(rc_handler.data.get('robot_car_dir', '~/mycar'))
    event = ObjectProperty(None, allownone=True)
    connection = ObjectProperty(None, allownone=True)
    pid = NumericProperty(None, allownone=True)
    pilots = ListProperty()
    is_connected = BooleanProperty(False)

    def initialise(self):
        self.event = Clock.schedule_interval(self.connected, 3)

    def list_remote_dir(self, dir):
        if self.is_connected:
            cmd = f'ssh {self.config.PI_USERNAME}@{self.config.PI_HOSTNAME}' + \
                  f' "ls {dir}"'
            listing = os.popen(cmd).read()
            adjusted_listing = listing.split('\n')[1:-1]
            return adjusted_listing
        else:
            return []

    def list_car_dir(self, dir):
        self.car_dir = dir
        self.files = self.list_remote_dir(dir)
        # non-empty, if directory found
        if self.files:
            rc_handler.data['robot_car_dir'] = dir
            status(f'Successfully loaded directory: {dir}')

    def update_pilots(self):
        model_dir = os.path.join(self.car_dir, 'models')
        self.pilots = self.list_remote_dir(model_dir)

    def pull(self, tub_dir):
        target = f'{self.config.PI_USERNAME}@{self.config.PI_HOSTNAME}' + \
               f':{os.path.join(self.car_dir, tub_dir)}'
        dest = self.config.DATA_PATH
        if not self.ids.create_dir.active:
            target += '/'
        cmd = ['rsync', '-rv', '--progress', '--partial', target, dest]
        logger.info('car pull: ' + str(cmd))
        proc = Popen(cmd, shell=False, stdout=PIPE, text=True,
                     encoding='utf-8', universal_newlines=True)
        repeats = 100
        call = partial(self.show_progress, proc, repeats, True)
        event = Clock.schedule_interval(call, 0.0001)

    def send_pilot(self):
        # add trailing '/'
        src = os.path.join(self.config.MODELS_PATH, '')
        # check if any sync buttons are pressed and update path accordingly
        buttons = ['h5', 'keras', 'tflite', 'trt']
        select = [btn for btn in buttons if self.ids[f'btn_{btn}'].state
                  == 'down']
        # build filter: for example this rsyncs all .tflite and .trt models
        # --include=*.trt/*** --include=*.tflite --exclude=*
        filter = ['--include=database.json']
        for ext in select:
            if ext == 'trt':
                ext += '/***'
            filter.append(f'--include=*.{ext}')
        # if nothing selected, sync all
        if not select:
            filter.append('--include=*')
        else:
            filter.append('--exclude=*')
        dest = f'{self.config.PI_USERNAME}@{self.config.PI_HOSTNAME}:' + \
               f'{os.path.join(self.car_dir, "models")}'
        cmd = ['rsync', '-rv', '--progress', '--partial', *filter, src, dest]
        logger.info('car push: ' + ' '.join(cmd))
        proc = Popen(cmd, shell=False, stdout=PIPE,
                     encoding='utf-8', universal_newlines=True)
        repeats = 0
        call = partial(self.show_progress, proc, repeats, False)
        event = Clock.schedule_interval(call, 0.0001)

    def show_progress(self, proc, repeats, is_pull, e):
        # find 'to-check=33/4551)' in OSX or 'to-chk=33/4551)' in
        # Linux which is end of line
        pattern = r'to-(check|chk)=(.*)\)'

        def end():
            # call ended this stops the schedule
            if is_pull:
                button = self.ids.pull_tub
                self.ids.pull_bar.value = 0
                # merge in previous deleted indexes which now might have been
                # overwritten
                old_tub = get_app_screen('tub').ids.tub_loader.tub
                if old_tub is not None:
                    deleted_indexes = old_tub.manifest.deleted_indexes
                    get_app_screen('tub').ids.tub_loader.update_tub()
                    if deleted_indexes:
                        new_tub = get_app_screen('tub').ids.tub_loader.tub
                        new_tub.manifest.add_deleted_indexes(deleted_indexes)
            else:
                button = self.ids.send_pilots
                self.ids.push_bar.value = 0
                self.update_pilots()
            button.disabled = False

        if proc.poll() is not None:
            end()
            return False
        # find the next repeats lines with update info
        count = 0
        for line in iter(proc.stdout.readline, ''):
            self.pid = pid_in(line)
            if self.pid:
                logger.info(f'car connect: donkey drive PID: {self.pid}')
                return
            logger.info(f'car connect: {line}')

    def stop(self):
        if self.pid:
            cmd = f'ssh {self.config.PI_USERNAME}@{self.config.PI_HOSTNAME} '\
                  + f'kill -SIGINT {self.pid}'
            out = os.popen(cmd).read()
            logger.info(f"car connect: Kill PID {self.pid} + {out}")
            self.pid = None
