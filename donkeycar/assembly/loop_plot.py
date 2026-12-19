"""
Draw the car loop analysis as a graph with matplotlib and networkx.

The parts stand in one column in loop order, the first part at the top.
Each box lists what the part reads and writes, wrapped to a few lines; keys
that no part writes or reads are marked in red at the left edge.  An arrow
joins the part that writes a key to each part that reads it: blue arrows
run on the right and point down the loop (read in the same loop), green
arrows run on the left and point up (read in the next loop), purple ones are
keys written or read directly in memory.  Each arrow leaves its box by a
straight line to a lane beside the widest box, bends along the lane, and
joins its reader by a straight line, so no arc crosses a box; the arcs
bulge no further than the red notes on the left and the resources and the
legend on the right.  Resources stand in a column to the right, joined by
dashed orange lines to the right lane beside each part that uses them.  The
arrows are drawn last, from the edges the boxes have on the drawn page.
"""
import textwrap
from dataclasses import dataclass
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
INCH_PER_ROW = 0.75    # height of one part on the page, before the layout
WIDTH = 13.0
RESOURCE_X = 4.6
LEFT_X = -5.0          # the left edge of the plot
BOX_CHARS = 60         # the longest line of a box
NOTE_CHARS = 45        # the longest line of a red note
LANE_GAP = 0.15        # plot units between the widest box and a lane
SELF_LOOP = 0.12       # half the height of a loop on a box
SELF_RAD = 1.5         # how far the loop on a box bulges, for its height
BULGE = 0.25           # inches an arc between neighbours bulges
BULGE_PER_ROW = 0.08   # inches it bulges further per row of length
MAX_BULGE = 2.0        # the furthest, in inches, an arc bulges
MARGIN = 0.1           # inches an arc keeps from the notes and resources
FONT = 6.5
LEGEND = 'legend'      # the gid of the legend


def rows(analyzer: CarLoopAnalyzer) -> dict[str, int]:
    """ The row of each part, and of the vehicle loop below the last part. """
    names = [p.name for p in analyzer.parts] + [VEHICLE]
    return {name: i for i, name in enumerate(names)}


def heights(analyzer: CarLoopAnalyzer) -> dict[str, float]:
    """ The height in plot units of each part's box, the first at the top. """
    return {name: -row * ROW for name, row in rows(analyzer).items()}


def part_gid(name: str) -> str:
    """ The gid of a part's box, by which edges() finds it. """
    return f'part:{name}'


def side(kind: str) -> int:
    """ The side of the boxes a link runs on: 0 left, 1 right. """
    return 0 if kind == PREVIOUS_LOOP else 1


def outward(on_side: int, upward: bool) -> int:
    """
    The sign of the rad that bends an arc away from the boxes.  matplotlib
    bends an arc with a positive rad to the right of its way, so an arc
    on the right bends right going up and left going down.
    """
    sign = 1 if upward else -1
    return sign if on_side == 1 else -sign


def link_graph(analyzer: CarLoopAnalyzer) -> nx.MultiDiGraph:
    """ The parts as nodes and every memory link between them as an edge. """
    graph = nx.MultiDiGraph()
    graph.add_nodes_from(rows(analyzer))
    edges = [(lk.writer, lk.reader, {'kind': lk.kind, 'key': lk.key})
             for lk in analyzer.links
             if lk.writer in graph and lk.reader in graph]
    graph.add_edges_from(edges)
    return graph


def listed(label: str, keys: list[str], width: int) -> str:
    """ A label and its keys, wrapped to lines of at most width. """
    return textwrap.fill(f'{label}: ' + ', '.join(keys), width=width,
                         subsequent_indent='  ', break_long_words=False,
                         break_on_hyphens=False)


def box_text(analyzer: CarLoopAnalyzer, index: int) -> str:
    """ The text of a part's box: name, keys read and written. """
    info = analyzer.parts[index]
    from_start = [lk.key for lk in analyzer.links
                  if lk.reader == info.name and lk.kind == INITIAL]
    lists = [('in', info.reads), ('out', info.outputs),
             ('set before loop', from_start)]
    return '\n'.join([f'{index}: {info.name}'] + [
        listed(label, keys, BOX_CHARS) for label, keys in lists if keys])


def problems_text(analyzer: CarLoopAnalyzer, name: str) -> str:
    """ The keys of a part that no part writes or reads. """
    unwritten = [lk.key for lk in analyzer.unwritten_inputs()
                 if lk.reader == name]
    unread = [key for part, key in analyzer.unread_outputs() if part == name]
    lists = [('not written', unwritten), ('not read', unread)]
    return '\n'.join(listed(label, keys, NOTE_CHARS)
                     for label, keys in lists if keys)


def draw_parts(analyzer: CarLoopAnalyzer, ax: Any) -> None:
    """ A box per part, then one for the vehicle loop itself. """
    height = heights(analyzer)
    for index, info in enumerate(analyzer.parts):
        box(ax, (0, height[info.name]), box_text(analyzer, index),
            'lightyellow', part_gid(info.name))
        draw_problems(analyzer, ax, info.name, height[info.name])
    box(ax, (0, height[VEHICLE]), 'vehicle loop', 'lightgray',
        part_gid(VEHICLE))


def draw_problems(analyzer: CarLoopAnalyzer, ax: Any, name: str,
                  y: float) -> None:
    """ The keys of a part that no part writes or reads, in red. """
    problems = problems_text(analyzer, name)
    if not problems:
        return
    # at the left edge; the arcs on the left keep clear of it
    ax.text(LEFT_X + 0.1, y, problems, ha='left', va='center',
            fontsize=FONT, color=COLORS[NOT_WRITTEN], gid=f'note:{name}')


def box(ax: Any, xy: tuple[float, float], text: str, color: str,
        gid: str) -> None:
    """ Text in a rounded box, centred at xy; gid names it for edges(). """
    ax.text(xy[0], xy[1], text, ha='center', va='center', fontsize=FONT,
            bbox={'boxstyle': 'round', 'facecolor': color}, gid=gid)


@dataclass
class Page:
    """ Where the boxes and notes are on the drawn page. """
    edge: dict[str, tuple[float, float]]   # left and right, by gid
    lane: tuple[float, float]              # the left and right lane
    room: tuple[float, float]              # inches an arc may bulge
    inch_per_row: float                    # inches of one row on the page


def measure(figure: Any, ax: Any) -> Page:
    """ The edges of every box and note, in plot units, and the lanes. """
    renderer = figure.canvas.get_renderer()
    to_data = ax.transData.inverted()
    edge = {}
    for text in ax.texts:
        artist = text.get_bbox_patch() or text
        extent = artist.get_window_extent(renderer)
        (left, _), (right, _) = to_data.transform(
            [(extent.x0, extent.y0), (extent.x1, extent.y1)])
        edge[text.get_gid()] = (left, right)
    (x0, y0), (x1, y1) = ax.transData.transform([(0, 0), (1, ROW)])
    legend_box = ax.get_legend().get_window_extent(renderer)
    (legend_left, _), = to_data.transform([(legend_box.x0, legend_box.y0)])
    edge[LEGEND] = (legend_left, legend_left)
    lane = lanes(edge)
    return Page(edge, lane, rooms(edge, lane, (x1 - x0) / figure.dpi),
                (y1 - y0) / figure.dpi)


def lanes(edge: dict[str, tuple[float, float]]) -> tuple[float, float]:
    """ The left and right lane, just outside the widest part box. """
    parts = [e for gid, e in edge.items() if gid.startswith('part:')]
    return (min(e[0] for e in parts) - LANE_GAP,
            max(e[1] for e in parts) + LANE_GAP)


def rooms(edge: dict[str, tuple[float, float]], lane: tuple[float, float],
          inch_per_unit: float) -> tuple[float, float]:
    """ The inches an arc may bulge left of the left lane, before the red
    notes, and right of the right lane, before the resources and the
    legend. """
    notes = [e[1] for gid, e in edge.items() if gid.startswith('note:')]
    resources = [e[0] for gid, e in edge.items()
                 if gid.startswith('resource:') or gid == LEGEND]
    left = (lane[0] - max(notes, default=LEFT_X)) * inch_per_unit - MARGIN
    right = (min(resources, default=lane[1] + MAX_BULGE / inch_per_unit)
             - lane[1]) * inch_per_unit - MARGIN
    return (min(left, MAX_BULGE), min(right, MAX_BULGE))


@dataclass
class Stroke:
    """ How a line is drawn: colour, line style, bend and arrow head. """
    color: str
    style: str = 'solid'
    rad: float = 0.0
    head: bool = True


def arrow(ax: Any, ends: tuple[tuple, tuple], stroke: Stroke,
          gid: str) -> None:
    """ A line from the first end to the second, drawn by stroke. """
    ax.add_patch(FancyArrowPatch(
        *ends, connectionstyle=f'arc3,rad={stroke.rad}',
        arrowstyle='-|>' if stroke.head else '-', mutation_scale=8,
        color=stroke.color, linestyle=stroke.style, linewidth=0.8,
        shrinkA=0, shrinkB=0, gid=gid))


Link = tuple[str, str, str]   # writer, reader and kind of a link


def draw_links(analyzer: CarLoopAnalyzer, ax: Any, page: Page) -> None:
    """ One arrow per pair of parts and kind of link. """
    graph = link_graph(analyzer)
    links = {(writer, reader, data['kind'])
             for writer, reader, data in graph.edges(data=True)}
    height = heights(analyzer)
    others = [link for link in links if link[0] != link[1]]
    bulge = bulges(others, height, page)
    for link in others:
        draw_link(ax, page, height, link, bulge[link])
    for writer, _, kind in set(links) - set(others):
        draw_self_link(ax, page, height[writer], (writer, kind))


def rows_apart(height: dict[str, float], link: Link) -> float:
    """ The number of rows between the writer and the reader of a link. """
    return abs(height[link[1]] - height[link[0]]) / ROW


def bulges(links: list[Link], height: dict[str, float],
           page: Page) -> dict[Link, float]:
    """
    The inches each arc bulges from its lane: more the longer it is, so
    arcs nest, and on each side scaled down together to fit the room.
    """
    wanted = {link: BULGE + BULGE_PER_ROW * rows_apart(height, link)
              for link in links}
    scale = {on: fit(page.room[on], [b for link, b in wanted.items()
                                     if side(link[2]) == on])
             for on in (0, 1)}
    return {link: b * scale[side(link[2])] for link, b in wanted.items()}


def fit(room: float, wanted: list[float]) -> float:
    """ The factor that brings the largest of the bulges within room. """
    largest = max(wanted, default=0.0)
    if largest <= room:
        return 1.0
    return max(room, 0.0) / largest


def draw_link(ax: Any, page: Page, height: dict[str, float], link: Link,
              bulge: float) -> None:
    """
    A link as a line from the writer's box out to its lane, an arc along
    the lane bulging bulge inches and an arrow into the reader's box.
    """
    writer, reader, kind = link
    on = side(kind)
    y_writer, y_reader = height[writer], height[reader]
    x_lane = page.lane[on]
    gid = f'{writer}:{reader}:{kind}'
    color = COLORS[kind]
    arrow(ax, ((page.edge[part_gid(writer)][on], y_writer),
               (x_lane, y_writer)), Stroke(color, head=False), f'stub:{gid}')
    # matplotlib bulges an arc by half of rad times its length
    length = rows_apart(height, link) * page.inch_per_row
    rad = 2 * bulge / length * outward(on, y_reader > y_writer)
    arrow(ax, ((x_lane, y_writer), (x_lane, y_reader)),
          Stroke(color, rad=rad, head=False), f'link:{gid}')
    reader_edge = page.edge[part_gid(reader)][on]
    arrow(ax, ((x_lane, y_reader), (reader_edge, y_reader)), Stroke(color),
          f'head:{gid}')


def draw_self_link(ax: Any, page: Page, y: float,
                   link: tuple[str, str]) -> None:
    """ A loop on the edge of a part that reads what it wrote. """
    name, kind = link
    on = side(kind)
    x = page.edge[part_gid(name)][on]
    rad = SELF_RAD * outward(on, upward=False)
    arrow(ax, ((x, y + SELF_LOOP), (x, y - SELF_LOOP)),
          Stroke(COLORS[kind], rad=rad), f'self:{name}:{kind}')


def resource_heights(analyzer: CarLoopAnalyzer) -> dict[str, float]:
    """ The height of each resource, spread along the column of parts. """
    users = analyzer.plan.resource_users()
    spacing = len(analyzer.parts) * ROW / max(len(users), 1)
    return {name: -i * spacing for i, name in enumerate(users)}


def draw_resources(analyzer: CarLoopAnalyzer, ax: Any) -> None:
    """ The resources in a column to the right. """
    for name, y in resource_heights(analyzer).items():
        box(ax, (RESOURCE_X, y), f'resource: {name}', 'lavender',
            f'resource:{name}')


def draw_uses(analyzer: CarLoopAnalyzer, ax: Any, page: Page) -> None:
    """
    A dashed line from each resource to the right lane beside each part
    that uses it, and a dashed arrow from there into the part's box.
    """
    resource_y = resource_heights(analyzer)
    height = heights(analyzer)
    uses = [(name, part) for name, parts in
            analyzer.plan.resource_users().items() for part in parts]
    x_lane = page.lane[1]
    for name, part in uses:
        y = height[part]
        start = (page.edge[f'resource:{name}'][0], resource_y[name])
        arrow(ax, (start, (x_lane, y)),
              Stroke(COLORS[RESOURCE], 'dashed', head=False),
              f'use:{name}:{part}')
        arrow(ax, ((x_lane, y), (page.edge[part_gid(part)][1], y)),
              Stroke(COLORS[RESOURCE], 'dashed'), f'usehead:{name}:{part}')


def legend(ax: Any) -> None:
    """ Explain the colours of the arrows. """
    kinds = {'read in the same loop': COLORS[SAME_LOOP],
             'read in the next loop': COLORS[PREVIOUS_LOOP],
             'written or read directly in memory': COLORS[DIRECT],
             'not written / not read': COLORS[NOT_WRITTEN],
             'resource used by part': COLORS[RESOURCE]}
    handles = [Line2D([0], [0], color=c, label=k) for k, c in kinds.items()]
    shown = ax.legend(handles=handles, loc='lower right', fontsize=FONT)
    shown.set_gid(LEGEND)


def plot_loop(analyzer: CarLoopAnalyzer) -> Any:
    """
    :return: a matplotlib figure of the car loop
    """
    count = len(analyzer.parts)
    height = max(4.0, INCH_PER_ROW * (count + 1) + 1.5)
    figure, ax = plt.subplots(figsize=(WIDTH, height))
    draw_parts(analyzer, ax)
    draw_resources(analyzer, ax)
    legend(ax)
    ax.set_title(f'Car loop of {analyzer.plan.car_file}', fontsize=9)
    ax.set_xlim(LEFT_X, RESOURCE_X + 1.2)
    ax.set_ylim(-(count + 1) * ROW, ROW)
    ax.axis('off')
    figure.tight_layout()
    # the boxes have their size only on the drawn page
    figure.canvas.draw()
    page = measure(figure, ax)
    draw_links(analyzer, ax, page)
    draw_uses(analyzer, ax, page)
    return figure
