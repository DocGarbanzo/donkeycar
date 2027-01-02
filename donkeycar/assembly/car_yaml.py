"""
Read car yaml files, with the yaml tag `!if` for values that are there only
when a condition holds:

    inputs:
      - cam/image_array
      - !if [&odom cfg.HAVE_ODOM, enc/speed]      # a list item, or several
    fields:
      !if [*odom, enc/speed]: float               # an entry of a mapping

The first value of `!if` is the condition, a Python expression like
`enable`; the others are the items.  On a mapping key it has exactly one
item, the key, as the condition decides about the whole entry.  The
builder adds the items, or the entry, only when the condition is true.
"""
from dataclasses import dataclass
from typing import Any

import yaml

IF_TAG = '!if'
MERGE_TAG = 'tag:yaml.org,2002:merge'


@dataclass(frozen=True)
class Conditional:
    """ The value of a `!if` tag: a condition and the items it gives. """
    condition: Any
    items: tuple


def entry_key(key: Any) -> Any:
    """ The key of a mapping entry: the one item of a !if key, else the key
    itself (also a !if with more items, which the builder refuses). """
    if isinstance(key, Conditional) and len(key.items) == 1:
        return key.items[0]
    return key


class CarYamlLoader(yaml.SafeLoader):
    """ The safe yaml loader with the `!if` tag, which refuses a key twice
    in a mapping: yaml would keep only the last of them. """

    def construct_mapping(self, node: yaml.MappingNode,
                          deep: bool = False) -> dict:
        # the keys written in this mapping, not those a merge key (<<)
        # brings in, which these may replace
        keys = [entry_key(self.construct_object(key, deep=True))
                for key, _ in node.value if key.tag != MERGE_TAG]
        twice = sorted({str(key) for key in keys if keys.count(key) > 1})
        if twice:
            raise yaml.constructor.ConstructorError(
                None, None, f'a mapping has the key {twice[0]!r} twice',
                node.start_mark)
        return super().construct_mapping(node, deep=deep)


def construct_conditional(loader: CarYamlLoader,
                          node: yaml.Node) -> Conditional:
    """ Make a Conditional of a `!if [condition, item, ...]` node. """
    if not isinstance(node, yaml.SequenceNode) or len(node.value) < 2:
        raise yaml.constructor.ConstructorError(
            None, None, f'{IF_TAG} needs a list of a condition and at least '
            f'one item, like {IF_TAG} [cfg.HAVE_ODOM, enc/speed]',
            node.start_mark)
    condition, *items = loader.construct_sequence(node, deep=True)
    return Conditional(condition, tuple(items))


CarYamlLoader.add_constructor(IF_TAG, construct_conditional)


def load_yaml(path: str) -> Any:
    """ The content of a car yaml file; ValueError if it is no valid
    yaml. """
    with open(path) as f:
        try:
            return yaml.load(f, Loader=CarYamlLoader)
        except (yaml.YAMLError, TypeError) as e:
            # TypeError: a !if key with a list item cannot be a dict key
            raise ValueError(f'{path}: {e}') from e
