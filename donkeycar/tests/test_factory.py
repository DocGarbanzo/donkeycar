"""
Tests of the part factory: a yaml type is a dotted path to a class, a
function or a class method that makes the part.
"""
import pytest

from donkeycar.assembly import factory
from donkeycar.parts.transform import Lambda
from donkeycar.parts.tub_v2 import Tub

# Name of a dependency that is not installed, to make an import fail.
MISSING_DEPENDENCY = 'surely_not_installed_x'


class Maker:
    """ A part class with a class method that makes it. """
    def __init__(self, value):
        self.value = value

    @classmethod
    def doubled(cls, value):
        return cls(2 * value)

    def run(self):
        return self.value


INSTANCE = Maker(1)


def test_a_dotted_path_names_a_class_method_of_a_parts_class():
    assert factory.resolve_type('tub_v2.Tub.images') == Tub.images
    assert factory.part_class('tub_v2.Tub.images') is Tub


def test_a_class_method_of_any_module_makes_the_part():
    type_name = f'{__name__}.Maker.doubled'
    assert factory.part_class(type_name) is Maker
    assert factory.make(type_name, {'value': 3}).value == 6


def test_a_class_and_a_full_path_still_resolve():
    assert factory.resolve_type('transform.Lambda') is Lambda
    assert factory.resolve_type('donkeycar.parts.transform.Lambda') is Lambda
    assert factory.part_class('transform.Lambda') is Lambda


def test_an_unknown_attribute_is_named_in_the_error():
    with pytest.raises(ValueError, match="Tub has no 'no_such'"):
        factory.resolve_type('tub_v2.Tub.no_such')
    with pytest.raises(ValueError, match="tub_v2 has no 'NoSuch'"):
        factory.resolve_type('tub_v2.NoSuch.make')
    assert factory.part_class('tub_v2.NoSuch.make') is None


def test_a_function_has_no_part_class():
    assert factory.part_class('donkeycar.utils.get_model_by_type') is None


def test_the_full_path_of_a_class_method_resolves_like_the_short_one():
    full = 'donkeycar.parts.tub_v2.Tub.images'
    assert factory.resolve_type(full) == Tub.images
    assert factory.part_class(full) is Tub


def test_a_missing_dependency_is_raised_for_a_class_method_path(
        tmp_path, monkeypatch):
    (tmp_path / 'needs_missing_cm.py').write_text(
        f'import {MISSING_DEPENDENCY}\n')
    monkeypatch.syspath_prepend(str(tmp_path))
    with pytest.raises(ModuleNotFoundError, match=MISSING_DEPENDENCY):
        factory.resolve_type('needs_missing_cm.Part.make')


def test_an_unknown_module_in_a_long_path_is_named():
    with pytest.raises(ValueError, match="No module 'no_such_module'"):
        factory.resolve_type('no_such_module.Part.make')


def test_a_module_of_donkeycar_parts_wins_over_a_top_level_one(
        tmp_path, monkeypatch):
    (tmp_path / 'transform.py').write_text('class Lambda:\n    pass\n')
    monkeypatch.syspath_prepend(str(tmp_path))
    assert factory.resolve_type('transform.Lambda') is Lambda


def test_a_method_of_an_instance_has_no_part_class():
    type_name = f'{__name__}.INSTANCE.run'
    assert factory.part_class(type_name) is None

