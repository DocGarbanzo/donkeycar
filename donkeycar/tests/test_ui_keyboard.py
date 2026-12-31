"""
A screen of the UI binds the keyboard once only, so that a click on the top
bar of a screen that has the keyboard does not make every key arrive twice
(space then starts and at once stops the tub replay), and it gets the
keyboard back after a file chooser popup closes.

The tests make no kivy widget: without a display, as on the macOS CI
runner, kivy has no window, and a widget stops the tests when it asks for
one.  The screens below use the keyboard methods of AppScreen itself.
"""
from types import SimpleNamespace

import pytest
from kivy.event import EventDispatcher

from donkeycar.management.ui import common
from donkeycar.management.ui.common import (AppScreen, ControlPanel,
                                             FileChooserBase)


class FakeKeyboard:
    """ The keyboard Window.request_keyboard returns: it calls the bound
    key handlers on a key press. """
    def __init__(self):
        self.handlers = []

    def bind(self, on_key_down):
        self.handlers.append(on_key_down)

    def unbind(self, on_key_down):
        self.handlers.remove(on_key_down)

    def press(self, text):
        for handler in list(self.handlers):
            handler(self, (32, 'spacebar'), text, [])


class KeyboardScreen:
    """ A screen with the keyboard methods of AppScreen, without a kivy
    widget. """
    bind_keyboard = AppScreen.bind_keyboard
    keyboard_close = AppScreen.keyboard_close

    def __init__(self):
        # as AppScreen.__init__ sets it
        self._keyboard = None


class KeyScreen(KeyboardScreen):
    """ A screen that counts the key presses it gets. """
    def __init__(self):
        super().__init__()
        self.pressed = []

    def on_keyboard(self, keyboard, scancode, text=None, modifier=None):
        self.pressed.append(text)


class Chooser(EventDispatcher, FileChooserBase):
    """ A file chooser, like the tub loader, without a kivy widget. """


class FakePopup:
    """ The file chooser popup: it calls its bound handlers when it is
    dismissed. """
    def __init__(self, **kwargs):
        self.handlers = {}

    def bind(self, **handlers):
        self.handlers.update(handlers)

    def open(self):
        pass

    def dispatch(self, event):
        self.handlers[event](self)


@pytest.fixture
def keyboard(monkeypatch):
    """ A fake keyboard from a fake window, which there may not be. """
    fake = FakeKeyboard()
    window = SimpleNamespace(
        request_keyboard=lambda close, target, input_type: fake)
    monkeypatch.setattr(common, 'Window', window)
    return fake


def test_binding_twice_gives_each_key_once(keyboard):
    screen = KeyScreen()
    screen.bind_keyboard()
    screen.bind_keyboard()
    keyboard.press(' ')
    assert screen.pressed == [' ']


def test_screen_gets_the_keyboard_back_after_a_file_chooser(keyboard,
                                                             monkeypatch):
    screen = KeyScreen()
    screen.bind_keyboard()
    screen.keyboard_close()
    app = SimpleNamespace(root=SimpleNamespace(ids=SimpleNamespace(
        sm=SimpleNamespace(current_screen=screen))))
    monkeypatch.setattr(common.App, 'get_running_app', lambda: app)
    monkeypatch.setattr(common, 'FileChooserPopup', FakePopup)
    chooser = Chooser(title="Choose a tub")
    chooser.open_popup()
    chooser.popup.dispatch('on_dismiss')
    keyboard.press(' ')
    assert screen.pressed == [' ']


def test_screen_binds_again_after_keyboard_close(keyboard):
    screen = KeyScreen()
    screen.bind_keyboard()
    screen.keyboard_close()
    assert keyboard.handlers == []
    screen.bind_keyboard()
    screen.bind_keyboard()
    keyboard.press(' ')
    assert screen.pressed == [' ']


class FakePanel:
    """ The part of a control panel that its space key handler uses. """
    def __init__(self):
        self.clock = None
        self.calls = []

    def start(self, fwd, continuous):
        self.calls.append(('start', fwd, continuous))
        self.clock = SimpleNamespace(is_triggered=True)

    def stop(self):
        self.calls.append(('stop',))
        self.clock = None

    def set_button_status(self, disabled):
        pass


class PanelScreen(KeyboardScreen):
    """ A screen that passes its keys to a control panel, like the tub
    screen. """
    def __init__(self):
        super().__init__()
        self.panel = FakePanel()

    def on_keyboard(self, keyboard, scancode, text=None, modifier=None):
        ControlPanel.on_keyboard(self.panel, keyboard, scancode, text,
                                 modifier)


def test_one_space_press_after_repeated_binds_starts_the_replay(
        keyboard, monkeypatch):
    monkeypatch.setattr(common, 'status', lambda msg: None)
    screen = PanelScreen()
    screen.bind_keyboard()
    # clicks on the top bar bind again
    screen.bind_keyboard()
    screen.bind_keyboard()
    keyboard.press(' ')
    assert screen.panel.calls == [('start', True, True)]
    keyboard.press(' ')
    assert screen.panel.calls == [('start', True, True), ('stop',)]
