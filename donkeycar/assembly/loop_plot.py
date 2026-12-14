"""
Draw the car loop analysis as a graph with matplotlib and networkx.

The parts stand in one column in loop order, the first part at the top.
Each box lists what the part reads and writes; keys that no part writes or
reads are marked in red.  An arrow joins the part that writes a key to each
part that reads it: blue arrows bend right and point down the loop (read
in the same loop), green arrows bend left and point up (read in the next
loop), purple ones are keys written or read directly in memory.  Resources
stand in a column to the right, joined by dashed orange lines to the parts
that use them.
"""
from typing import Any

import matplotlib
import networkx as nx

from donkeycar.assembly.analyzer import (
    COLORS, DIRECT, INITIAL, NOT_WRITTEN, PREVIOUS_LOOP, RESOURCE, SAME_LOOP,
    VEHICLE, CarLoopAnalyzer)

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402  (backend must be set first)
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import FancyArrowPatch  # noqa: E402

ROW = 1.0               # height of one part in plot units
INCH_PER_ROW = 0.75
WIDTH = 13.0
RESOURCE_X = 4.6
LEFT_X = -5.0          # the left edge of the plot
LINK_X = 1.4           # where arrows leave and join the column
BULGE = 0.25           # inches an arc between neighbours bulges
BULGE_PER_ROW = 0.08   # inches it bulges further per row of length
MAX_BULGE = 2.0        # the furthest, in inches, an arc bulges
FONT = 6.5


def rows(analyzer: CarLoopAnalyzer) -> dict[str, int]:
    """ The row of each part, and of the vehicle loop below the last part. """
    names = [p.name for p in analyzer.parts] + [VEHICLE]
    return {name: i for i, name in enumerate(names)}


def link_graph(analyzer: CarLoopAnalyzer) -> nx.MultiDiGraph:
    """ The parts as nodes and every memory link between them as an edge. """
    graph = nx.MultiDiGraph()
    graph.add_nodes_from(rows(analyzer))
    edges = [(lk.writer, lk.reader, {'kind': lk.kind, 'key': lk.key})
             for lk in analyzer.links
             if lk.writer in graph and lk.reader in graph]
    graph.add_edges_from(edges)
    return graph


def box_text(analyzer: CarLoopAnalyzer, index: int) -> str:
    """ The text of a part's box: name, keys read and written. """
    info = analyzer.parts[index]
    from_start = [lk.key for lk in analyzer.links
                  if lk.reader == info.name and lk.kind == INITIAL]
    lines = [f'{index}: {info.name}']
    if info.reads:
        lines.append('in: ' + ', '.join(info.reads))
    if info.outputs:
        lines.append('out: ' + ', '.join(info.outputs))
    if from_start:
        lines.append('set before loop: ' + ', '.join(from_start))
    return '\n'.join(lines)


def problems_text(analyzer: CarLoopAnalyzer, name: str) -> str:
    """ The keys of a part that no part writes or reads. """
    unwritten = [lk.key for lk in analyzer.unwritten_inputs()
                 if lk.reader == name]
    unread = [key for part, key in analyzer.unread_outputs() if part == name]
    lines = []
    if unwritten:
        lines.append('not written: ' + ', '.join(unwritten))
    if unread:
        lines.append('not read: ' + ', '.join(unread))
    return '\n'.join(lines)


def draw_parts(analyzer: CarLoopAnalyzer, ax: Any) -> None:
    """ A box per part, then one for the vehicle loop itself. """
    for index in range(len(analyzer.parts)):
        draw_part(analyzer, index, ax)
    box(ax, (0, -rows(analyzer)[VEHICLE] * ROW), 'vehicle loop', 'lightgray')


def draw_part(analyzer: CarLoopAnalyzer, index: int, ax: Any) -> None:
    """ The box of a part, with its problems in red beside it. """
    y = -index * ROW
    box(ax, (0, y), box_text(analyzer, index), 'lightyellow')
    problems = problems_text(analyzer, analyzer.parts[index].name)
    if not problems:
        return
    # at the left edge, beyond the arcs of links read in the next loop
    ax.text(LEFT_X + 0.1, y, problems, ha='left', va='center',
            fontsize=FONT, color=COLORS[NOT_WRITTEN])


def box(ax: Any, xy: tuple[float, float], text: str, color: str) -> None:
    """ Text in a rounded box, centred at xy. """
    ax.text(xy[0], xy[1], text, ha='center', va='center', fontsize=FONT,
            bbox={'boxstyle': 'round', 'facecolor': color})


def arrow(ax: Any, start: tuple, end: tuple, look: tuple[str, str],
          rad: float) -> None:
    """ An arrow from start to end; look is (colour, line style). """
    color, style = look
    ax.add_patch(FancyArrowPatch(
        start, end, connectionstyle=f'arc3,rad={rad}', arrowstyle='-|>',
        mutation_scale=8, color=color, linestyle=style, linewidth=0.8,
        shrinkA=12, shrinkB=12))


def draw_links(analyzer: CarLoopAnalyzer, ax: Any) -> None:
    """ One arrow per pair of parts and kind of link. """
    row = rows(analyzer)
    graph = link_graph(analyzer)
    arrows = {(writer, reader, data['kind'])
              for writer, reader, data in graph.edges(data=True)}
    for writer, reader, kind in arrows:
        # beside the column: links read later in the loop on the right,
        # links read in the next loop on the left; a negative rad bends
        # an arrow to its left, away from the boxes on either side
        x = -LINK_X if kind == PREVIOUS_LOOP else LINK_X
        arrow(ax, (x, -row[writer] * ROW), (x, -row[reader] * ROW),
              (COLORS[kind], 'solid'), -bend(row[reader] - row[writer]))


def bend(rows_apart: int) -> float:
    """
    The rad of an arc between parts that many rows apart.  matplotlib
    bulges an arc by rad times its length on the page; this keeps the bulge
    growing with the distance, so arcs nest, but within MAX_BULGE inches of
    the column.
    """
    count = max(abs(rows_apart), 1)
    bulge = min(BULGE + BULGE_PER_ROW * count, MAX_BULGE)
    # the curve reaches half way to its control point
    return 2 * bulge / (count * INCH_PER_ROW)


def draw_resources(analyzer: CarLoopAnalyzer, ax: Any) -> None:
    """ The resources in a column to the right, joined to their users. """
    users = analyzer.plan.resource_users()
    spacing = len(analyzer.parts) * ROW / max(len(users), 1)
    height = {name: -i * spacing for i, name in enumerate(users)}
    for name, y in height.items():
        box(ax, (RESOURCE_X, y), f'resource: {name}', 'lavender')
    row = rows(analyzer)
    uses = [(name, part) for name, parts in users.items() for part in parts]
    for name, part in uses:
        arrow(ax, (RESOURCE_X - 0.5, height[name]), (LINK_X, -row[part] * ROW),
              (COLORS[RESOURCE], 'dashed'), 0.0)


def legend(ax: Any) -> None:
    """ Explain the colours of the arrows. """
    kinds = {'read in the same loop': COLORS[SAME_LOOP],
             'read in the next loop': COLORS[PREVIOUS_LOOP],
             'written or read directly in memory': COLORS[DIRECT],
             'not written / not read': COLORS[NOT_WRITTEN],
             'resource used by part': COLORS[RESOURCE]}
    handles = [Line2D([0], [0], color=c, label=k) for k, c in kinds.items()]
    ax.legend(handles=handles, loc='lower right', fontsize=FONT)


def plot_loop(analyzer: CarLoopAnalyzer) -> Any:
    """
    :return: a matplotlib figure of the car loop
    """
    count = len(analyzer.parts)
    height = max(4.0, INCH_PER_ROW * (count + 1) + 1.5)
    figure, ax = plt.subplots(figsize=(WIDTH, height))
    draw_links(analyzer, ax)
    draw_parts(analyzer, ax)
    draw_resources(analyzer, ax)
    legend(ax)
    ax.set_title(f'Car loop of {analyzer.plan.car_file}', fontsize=9)
    ax.set_xlim(LEFT_X, RESOURCE_X + 1.2)
    ax.set_ylim(-(count + 1) * ROW, ROW)
    ax.axis('off')
    figure.tight_layout()
    return figure
