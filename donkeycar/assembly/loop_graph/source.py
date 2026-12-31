"""
The car loop as a graph in the dot language of graphviz.

One box per part, in loop order in one column.  An arrow joins the part
that writes keys to each part that reads them, with the keys as its label:
blue when read in the same loop, green when read in the next loop, purple
when written or read directly in memory and grey from the memory set before
the loop.  A dashed orange arrow joins a part to each part that gets it as
an argument.  Red boxes beside a part list its keys that no part writes or
reads.  The labels of the memory arrows are not laid out by dot: their keys
are kept in the attribute 'keys' and placed afterwards by labels.py.
"""
import random
from collections import Counter, defaultdict
from dataclasses import dataclass

from donkeycar.assembly.analyzer import (
    DIRECT, INITIAL, NOT_WRITTEN, PREVIOUS_LOOP, SAME_LOOP, VEHICLE,
    CarLoopAnalyzer)

COLOR = {SAME_LOOP: 'blue', PREVIOUS_LOOP: 'darkgreen', DIRECT: '#b48ed6',
         INITIAL: 'gray40'}
FONT_COLOR = {DIRECT: '#9a6cc4'}
LONG = 3       # rows from the writer to the reader of a long arrow
FAN_OUT = 3    # a writer with more long arrows has its labels at readers
KEYS = 'keys'  # the attribute that holds the keys of an arrow
GRAPH = dict(fontsize='20', labelloc='t', rankdir='TB', ranksep='0.1',
             remincross='true', mclimit='20')
NODE = dict(fillcolor='lightyellow', fontname='Helvetica', height='0.3',
            margin='0.08,0.03', shape='box', style='rounded,filled')
EDGE = dict(fontname='Helvetica', fontsize='10')
RED_BOX = dict(color='red', fillcolor='mistyrose', fontcolor='red',
               fontsize='9', height='0.3', margin='0.05,0.02', shape='box',
               style='filled')
ARGUMENT = dict(label='part argument', color='orange',
                fontcolor='darkorange', style='dashed')


@dataclass(frozen=True)
class Layout:
    """ The settings of one try to lay out the graph. """
    nodesep: str
    seed: int


def quoted(value: str) -> str:
    """ A dot string; a line break in it stays a line break. """
    return '"' + str(value).replace('"', '\\"') + '"'


def attributes(values: dict[str, str]) -> str:
    """ Attributes in dot, sorted by name. """
    return ' '.join(f'{name}={quoted(values[name])}'
                    for name in sorted(values))


class DotSource:
    """ The statements of a dot graph, in the order they are added. """
    def __init__(self) -> None:
        self.lines: list[str] = []

    def node(self, name: str, **values: str) -> None:
        self.lines.append(f'\t{quoted(name)} [{attributes(values)}]')

    def edge(self, tail: str, head: str, **values: str) -> None:
        self.lines.append(
            f'\t{quoted(tail)} -> {quoted(head)} [{attributes(values)}]')

    def same_rank(self, *names: str) -> None:
        self.lines += ['\t{', '\t\trank=same'] + \
            [f'\t\t{quoted(n)}' for n in names] + ['\t}']

    def graph(self, **values: str) -> None:
        self.lines.append(f'\t{attributes(values)}')

    def defaults(self, kind: str, values: dict[str, str]) -> None:
        self.lines.append(f'\t{kind} [{attributes(values)}]')

    def text(self) -> str:
        return 'digraph car {\n' + '\n'.join(self.lines) + '\n}\n'


def style(kind: str) -> dict[str, str]:
    """ The colours of an arrow of a kind of link. """
    if kind == DIRECT:
        return dict(color=COLOR[kind], fontcolor=FONT_COLOR[kind],
                    penwidth='0.6', fontsize='10')
    return dict(color=COLOR[kind], fontcolor=COLOR[kind])


def column(analyzer: CarLoopAnalyzer) -> list[str]:
    """ The parts in loop order, then the vehicle loop if a part sends it
    a key. """
    names = [p.name for p in analyzer.parts]
    return names + ([VEHICLE] if reads_vehicle(analyzer) else [])


def reads_vehicle(analyzer: CarLoopAnalyzer) -> bool:
    """ Whether a part sends the vehicle loop a key. """
    return any(lk.reader == VEHICLE for lk in analyzer.links)


def add_parts(dot: DotSource, analyzer: CarLoopAnalyzer) -> None:
    """ The boxes, kept in one column by heavy invisible arrows. """
    for index, part in enumerate(analyzer.parts):
        dot.node(part.name, label=f'{index}: {part.name}')
    names = column(analyzer)
    for above, below in zip(names, names[1:]):
        dot.edge(above, below, style='invis', weight='2')
    if any(lk.writer == INITIAL for lk in analyzer.links):
        dot.node(INITIAL, label='memory before loop', shape='ellipse',
                 fillcolor='white', color=COLOR[INITIAL],
                 fontcolor=COLOR[INITIAL])
    if reads_vehicle(analyzer):
        dot.node(VEHICLE, label='vehicle loop', shape='ellipse',
                 fillcolor='gray90')


def linked_keys(analyzer: CarLoopAnalyzer) -> dict[tuple, list[str]]:
    """ The keys of each writer, reader and kind of link. """
    pairs = defaultdict(list)
    for lk in analyzer.links:
        if lk.kind == NOT_WRITTEN:
            continue
        pairs[(lk.writer, lk.reader, lk.kind)].append(lk.key)
    return pairs


def is_long(writer: str, reader: str, row: dict[str, int]) -> bool:
    """ Whether an arrow down the loop spans LONG rows or more. """
    return writer in row and row.get(reader, 0) - row[writer] >= LONG


def long_arrows(pairs: dict[tuple, list[str]],
                row: dict[str, int]) -> Counter:
    """ How many long arrows each writer has that point down the loop. """
    return Counter(writer for writer, reader, kind in pairs
                   if kind != PREVIOUS_LOOP and is_long(writer, reader, row))


def add_links(dot: DotSource, analyzer: CarLoopAnalyzer,
              layout: Layout) -> None:
    """ One arrow per writer, reader and kind of link, its keys kept for
    labels.py.  A key read in the next loop is laid out as an arrow from
    the reader down to the writer, drawn pointing up. """
    row = {name: i for i, name in enumerate(column(analyzer))}
    pairs = linked_keys(analyzer)
    fan = long_arrows(pairs, row)
    items = list(pairs.items())
    if layout.seed:
        random.Random(layout.seed).shuffle(items)
    for (writer, reader, kind), keys in items:
        values = {KEYS: '\n'.join(keys), **style(kind)}
        if kind == PREVIOUS_LOOP:
            dot.edge(reader, writer, labelend='head', dir='back',
                     headport='e', **values)
            continue
        fans = is_long(writer, reader, row) and fan[writer] > FAN_OUT
        end = 'head' if fans else 'tail'
        dot.edge(writer, reader, labelend=end, **values)


def add_red_box(dot: DotSource, part: str, keys: list[str],
                label: str, left: bool) -> None:
    """ One red box with the keys of a part, on the part's row. """
    name = f'{label} {part}'
    dot.node(name, label=label + ':\n' + '\n'.join(keys), **RED_BOX)
    dot.same_rank(name, part)
    ends = (name, part) if left else (part, name)
    dot.edge(*ends, color='red', weight='50')


def add_problems(dot: DotSource, analyzer: CarLoopAnalyzer) -> None:
    """ Red boxes: keys no part writes on the left, unread on the right. """
    unwritten, unread = defaultdict(list), defaultdict(list)
    for lk in analyzer.unwritten_inputs():
        unwritten[lk.reader].append(lk.key)
    for part, key in analyzer.unread_outputs():
        unread[part].append(key)
    for part, keys in unwritten.items():
        add_red_box(dot, part, keys, 'not written', left=True)
    for part, keys in unread.items():
        add_red_box(dot, part, keys, 'not read', left=False)


def dot_source(analyzer: CarLoopAnalyzer, layout: Layout) -> str:
    """ The car loop in dot, for one try to lay it out. """
    dot = DotSource()
    dot.graph(label=f'Car loop of {analyzer.plan.car_file}',
              nodesep=layout.nodesep, **GRAPH)
    dot.defaults('node', NODE)
    dot.defaults('edge', EDGE)
    add_parts(dot, analyzer)
    add_links(dot, analyzer, layout)
    add_problems(dot, analyzer)
    arguments = [(used, user) for used, users in
                 analyzer.plan.part_users().items() for user in users]
    for used, user in arguments:
        dot.edge(used, user, **ARGUMENT)
    return dot.text()
