import os
import subprocess
import sys
import tarfile

from donkeycar import utils
import pytest

tf_available = pytest.mark.skipif(
    not __import__('importlib').util.find_spec('tensorflow'),
    reason='TensorFlow not installed'
)

#: the donkey command of the donkeycar package these tests import, which
#: need not be the one the `donkey` script in PATH runs
DONKEY = [sys.executable, '-m', 'donkeycar.management.base']
#: the folder that holds the donkeycar package these tests import
PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))


def is_error(err):
    for e in err:
        # Catch error if 'Error' is in the stderr output.
        if 'Error' in e.decode():
            return True
        # Catch error when the wrong command is used.
        if 'Usage:' in e.decode():
            return True
    return False


@pytest.fixture(autouse=True)
def package_path(monkeypatch):
    """ The commands run in a car folder import this donkeycar package. """
    monkeypatch.setenv('PYTHONPATH', PACKAGE_ROOT)


@pytest.fixture
def cardir(tmpdir_factory):
    path = tmpdir_factory.mktemp('mycar')
    return path


def test_createcar(cardir):
    cmd = DONKEY + ['createcar', '--path', str(cardir)]
    out, err, proc_id = utils.run_shell_command(cmd)
    assert is_error(err) is False
    assert os.path.exists(os.path.join(cardir, 'car.yaml'))
    assert not os.path.exists(os.path.join(cardir, 'manage.py'))


@tf_available
def test_drivesim(cardir):
    cmd = DONKEY + ['createcar', '--path', str(cardir), '--template',
                    'square']
    out, err, proc_id = utils.run_shell_command(cmd, timeout=10)
    assert not is_error(err), err
    with open(os.path.join(cardir, 'myconfig.py'), 'a') as myconfig:
        # port 0: a web server of another test may still hold the default
        myconfig.write('\nSQUARE_MAX_LOOPS = 20\nWEB_CONTROL_PORT = 0\n')
    cmd = DONKEY + ['drive', '--template', 'car.yaml']
    proc = subprocess.run(cmd, cwd=cardir, capture_output=True, timeout=120)
    err = proc.stderr.splitlines()
    if is_error(err) is True:
        print('out', proc.stdout)
        print('error: ', err)
        raise ValueError(err)
    assert proc.returncode == 0


def test_bad_command_fails():
    cmd = DONKEY + ['not a comand']
    out, err, proc_id = utils.run_shell_command(cmd)
    print(err)
    print(out)
    assert is_error(err) is True


@tf_available
def test_tubplot(cardir):
    model_dir = os.path.join(cardir, 'models')
    os.mkdir(model_dir)
    model_path = os.path.join(model_dir, 'model.keras')
    from donkeycar.parts.keras import KerasLinear
    KerasLinear().interpreter.model.save(model_path)

    this_dir = os.path.dirname(os.path.abspath(__file__))
    with tarfile.open(os.path.join(this_dir, 'tub', 'tub.tar.gz')) as file:
        file.extractall(cardir, filter='data')
    tub_dir = os.path.join(cardir, 'tub')
    # a car without config.py: the central config and its myconfig.py
    cfg_file = os.path.join(cardir, 'myconfig.py')
    with open(cfg_file, "w+") as f:
        f.writelines(["# config file\n", "IMAGE_H = 120\n",
                      "IMAGE_W = 160\n", "IMAGE_DEPTH = 3\n", "\n"])
    cmd = DONKEY + ['tubplot', '--tub', tub_dir, '--model', model_path,
                    '--type', 'linear', '--noshow']
    with subprocess.Popen(cmd, cwd=cardir, stdout=subprocess.PIPE) as pipe:
        line = '\nStart test: \n'
        while line:
            print(line, end='')
            line = pipe.stdout.readline().decode()
    assert os.path.exists(model_path + '_pred.png')
