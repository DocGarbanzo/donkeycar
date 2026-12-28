"""
Tests of the layout of the car loop graph: boxes and notes do not overlap,
everything lies on the page, and arrows start and end at the boxes without
crossing a box or a note.
"""
from contextlib import contextmanager
from itertools import combinations
from typing import Any, Iterator

import matplotlib.pyplot as plt
import numpy as np
import pytest
from matplotlib.path import Path

from donkeycar.assembly.analyzer import (
    DIRECT, PREVIOUS_LOOP, USED_BY, VEHICLE, CarLoopAnalyzer)
from donkeycar.assembly.builder import CarBuilder
from donkeycar.assembly.loop_plot import (
    LEGEND, ROW, box_text, plot_loop, side)
from donkeycar.tests.test_car_builder import THIS, write
from donkeycar.tests.yaml_car_fakes import car_config, plan

CARS = ['donkey5.yaml', 'complete.yaml', 'path_follow.yaml', 'donkey3.yaml',
        'cv_control.yaml']
PIXELS = 3     # how far an arrow end may be from the edge of its box
SAMPLES = 50   # points per arrow when looking for crossings
# a car whose last part writes memory directly for a part above it, so a
# link goes up the column on the right
UPWARD_CAR = f"""
    memory:
      start: 1
    parts:
      - type: {THIS}.Adder
        name: first
        inputs: [start]
        outputs: [early]
      - type: {THIS}.Adder
        name: second
        inputs: [early]
        outputs: [late]
        run_condition: /event/go
      - type: {THIS}.EventWriter
        arguments: {{memory: = memory}}
    """
# a car whose first part reads what the second writes, so it gets it in the
# next loop, and whose second part also reads a key that nothing writes
LATER_WRITER_CAR = f"""
    parts:
      - type: {THIS}.Adder
        name: first
        inputs: [late]
        outputs: [early]
      - type: {THIS}.Adder
        name: second
        inputs: [early, nowhere]
        outputs: [late]
    """


def shipped_car(tmp_path: Any, car_file: str) -> CarLoopAnalyzer:
    return CarLoopAnalyzer(plan(car_config(tmp_path), car_file))


def built_car(tmp_path: Any, text: str) -> CarLoopAnalyzer:
    """ The analyzer of a car written from the yaml text. """
    car = write(tmp_path / 'car.yaml', text)
    return CarLoopAnalyzer(CarBuilder(car_config(tmp_path), car).plan())


@contextmanager
def drawn_car(tmp_path: Any, car_file: str) -> Iterator[tuple]:
    """ The analyzer of a car, its drawn figure and its renderer; the
    figure is closed afterwards. """
    analyzer = built_car(tmp_path, UPWARD_CAR) if car_file == 'upward' \
        else shipped_car(tmp_path, car_file)
    figure = plot_loop(analyzer)
    figure.canvas.draw()
    try:
        yield analyzer, figure, figure.canvas.get_renderer()
    finally:
        plt.close(figure)


@pytest.fixture(params=CARS + ['upward'])
def drawn(request, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    with drawn_car(tmp_path, request.param) as result:
        yield result


def extents(figure: Any, renderer: Any, kind: str) -> dict[str, Any]:
    """ The window extent of each box or note whose gid starts with kind. """
    found = {}
    for text in figure.axes[0].texts:
        gid = text.get_gid() or ''
        if not gid.startswith(kind + ':'):
            continue
        artist = text.get_bbox_patch() or text
        found[gid.split(':', 1)[1]] = artist.get_window_extent(renderer)
    return found


def all_extents(figure: Any, renderer: Any) -> dict[str, Any]:
    """ The extents of the boxes, notes and the legend. """
    found = {f'{kind} {name}': extent
             for kind in ('part', 'note')
             for name, extent in extents(figure, renderer, kind).items()}
    legend = figure.axes[0].get_legend()
    assert legend.get_gid() == LEGEND
    found[LEGEND] = legend.get_window_extent(renderer)
    return found


def arrows(figure: Any, kind: str) -> list[tuple[tuple[str, ...], Any]]:
    """ The arrows whose gid starts with kind, with the gid's names. """
    return [(tuple(patch.get_gid().split(':')[1:]), patch)
            for patch in figure.axes[0].patches
            if (patch.get_gid() or '').startswith(kind + ':')]


def points(arrow: Any) -> Any:
    """
    Points along an arrow on the drawn page, in pixels: its curves
    flattened to lines, which are then split into SAMPLES pieces each.
    """
    path = arrow.get_transform().transform_path(arrow.get_path())
    return np.concatenate([Path(lines).interpolated(SAMPLES).vertices
                           for lines in path.to_polygons(closed_only=False)])


def test_every_part_has_a_box(drawn):
    analyzer, figure, renderer = drawn
    boxes = extents(figure, renderer, 'part')
    assert set(boxes) == {p.name for p in analyzer.parts} | {VEHICLE}


def test_boxes_and_notes_do_not_overlap(drawn):
    _, figure, renderer = drawn
    overlaps = [(a, b) for (a, ea), (b, eb) in
                combinations(all_extents(figure, renderer).items(), 2)
                if ea.overlaps(eb)]
    assert overlaps == []


def test_everything_lies_on_the_page(drawn):
    _, figure, renderer = drawn
    page = figure.bbox
    outside = [name for name, e in all_extents(figure, renderer).items()
               if e.x0 < page.x0 or e.x1 > page.x1
               or e.y0 < page.y0 or e.y1 > page.y1]
    assert outside == []


def near_edge(point: Any, extent: Any, left: bool) -> bool:
    """ Whether a point lies on the left or right edge of a box. """
    x = extent.x0 if left else extent.x1
    return abs(point[0] - x) <= PIXELS and \
        extent.y0 - PIXELS <= point[1] <= extent.y1 + PIXELS


def ends_at(arrow: Any, extent: Any, left: bool) -> bool:
    """ Whether the tip of the arrow, one of its points, lies on the left
    or right edge of the box. """
    return any(near_edge(p, extent, left) for p in points(arrow))


def test_link_arrows_start_and_end_at_the_box_edges(drawn):
    _, figure, renderer = drawn
    boxes = extents(figure, renderer, 'part')
    heads = dict(arrows(figure, 'head'))
    stubs = arrows(figure, 'stub')
    assert len(stubs) > 0 and len(stubs) == len(heads)
    for (writer, reader, kind), stub in stubs:
        left = kind == PREVIOUS_LOOP
        assert near_edge(points(stub)[0], boxes[writer], left), stub
        assert ends_at(heads[(writer, reader, kind)], boxes[reader], left)


def inside(point: Any, extent: Any) -> bool:
    """ Whether a point lies inside a box, more than PIXELS from its edge. """
    return extent.x0 + PIXELS < point[0] < extent.x1 - PIXELS and \
        extent.y0 + PIXELS < point[1] < extent.y1 - PIXELS


def crossed(arrow: Any, boxes: dict[str, Any]) -> set[str]:
    """ The boxes and notes a point along the arrow lies inside. """
    return {name for name, extent in boxes.items()
            if any(inside(p, extent) for p in points(arrow))}


def test_no_arrow_crosses_a_box_or_a_note(drawn):
    _, figure, renderer = drawn
    boxes = all_extents(figure, renderer)
    kinds = ('stub', 'link', 'head', 'self')
    crossings = {(kind, names, name) for kind in kinds
                 for names, arrow in arrows(figure, kind)
                 for name in crossed(arrow, boxes)}
    assert crossings == set()


def test_a_part_reading_its_own_output_has_a_loop(drawn):
    analyzer, figure, _ = drawn
    own = {lk.reader for lk in analyzer.links if lk.writer == lk.reader}
    loops = {names[0] for names, _ in arrows(figure, 'self')}
    assert loops == own


def test_an_upward_link_bends_away_from_the_boxes(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    with drawn_car(tmp_path, 'upward') as (analyzer, figure, _):
        upward = [lk for lk in analyzer.links if lk.kind == DIRECT]
        assert [(lk.writer, lk.reader) for lk in upward] == \
            [('EventWriter', 'second')]
        (link,) = [a for names, a in arrows(figure, 'link')
                   if names[:2] == ('EventWriter', 'second')]
        lane = points(link)[0][0]
        assert min(p[0] for p in points(link)) >= lane - PIXELS
        assert max(p[0] for p in points(link)) > lane + PIXELS


def reach(arrow: Any) -> tuple[float, float]:
    """ The length of an arc along its lane and how far it bulges from
    the lane, both in pixels. """
    line = points(arrow)
    return (abs(line[-1][1] - line[0][1]),
            max(abs(p[0] - line[0][0]) for p in line))


@pytest.mark.parametrize('on', [0, 1])
def test_longer_arcs_bulge_further(drawn, on):
    """ Arcs on one side nest: of two arcs that differ in length by a row
    or more, the longer one bulges further. """
    _, figure, _ = drawn
    arcs = sorted(reach(a) for names, a in arrows(figure, 'link')
                  if side(names[2]) == on)
    row = figure.axes[0].transData.transform([(0, 0), (0, ROW)])
    row_pixels = abs(row[1][1] - row[0][1])
    pairs = [(b1, b2) for (l1, b1), (l2, b2) in combinations(arcs, 2)
             if l2 - l1 >= row_pixels - PIXELS]
    assert [(b1, b2) for b1, b2 in pairs if b2 <= b1] == []


def offsets(arrow: Any) -> tuple[Any, Any]:
    """ The heights of the points along an arc, from top to bottom, and
    how far each bulges from the lane, in pixels. """
    line = points(arrow)
    order = np.argsort(line[:, 1])
    return line[order, 1], np.abs(line[order, 0] - line[0][0])


def inner_crosses(inner: Any, outer: Any) -> bool:
    """ Whether an arc within the rows of another bulges past it. """
    (y_in, x_in), (y_out, x_out) = offsets(inner), offsets(outer)
    return bool(np.any(x_in > np.interp(y_in, y_out, x_out) + PIXELS))


@pytest.mark.parametrize('on', [0, 1])
def test_nested_arcs_do_not_cross(drawn, on):
    """ Of two arcs on one side, one within the rows of the other, even
    when both start or end at the same part, the inner never crosses the
    outer, so the arcs of one key to several readers fan out. """
    _, figure, _ = drawn
    arcs = [(names, offsets(a), a) for names, a in arrows(figure, 'link')
            if side(names[2]) == on]
    crossing = [(n1, n2) for (n1, (y1, _), a1), (n2, (y2, _), a2)
                in combinations(arcs, 2) for inner, outer, ys in
                [(a1, a2, (y1, y2)), (a2, a1, (y2, y1))]
                if ys[1][0] - PIXELS <= ys[0][0]
                and ys[0][-1] <= ys[1][-1] + PIXELS
                and ys[1][-1] - ys[1][0] > ys[0][-1] - ys[0][0] + PIXELS
                and inner_crosses(inner, outer)]
    assert crossing == []


def test_a_box_names_the_writer_of_each_key_it_reads(tmp_path,
                                                      monkeypatch):
    """ donkey5: the IMU keys tub_writer reads carry the number of the
    BNO055 part that writes them. """
    monkeypatch.chdir(tmp_path)
    analyzer = shipped_car(tmp_path, 'donkey5.yaml')
    number = {p.name: i for i, p in enumerate(analyzer.parts)}
    text = box_text(analyzer, number['tub_writer']).replace('\n', ' ')
    imu = number['BNO055Ada']
    for key in ('car/accel', 'car/gyro', 'car/euler', 'car/pos'):
        assert f'{key}\u00a0({imu})' in text
    assert f'cam/image_array\u00a0({number["PiCamera"]})' in text
    assert 'pilot/angle,' in text and 'pilot/angle\u00a0(' not in text


def test_a_key_read_in_the_next_loop_names_its_later_writer(tmp_path,
                                                             monkeypatch):
    """ first's box names second, the part below it that writes late,
    which first reads in the next loop. An unwritten key has no number. """
    monkeypatch.chdir(tmp_path)
    analyzer = built_car(tmp_path, LATER_WRITER_CAR)
    number = {p.name: i for i, p in enumerate(analyzer.parts)}
    first = box_text(analyzer, number['first'])
    second = box_text(analyzer, number['second'])
    assert f'in: late\u00a0({number["second"]})\n' in first
    assert number['second'] > number['first']
    assert f'in: early\u00a0({number["first"]}), nowhere\nout:' in second


def test_used_by_arrows_join_the_used_part_and_its_users(drawn):
    analyzer, figure, renderer = drawn
    boxes = extents(figure, renderer, 'part')
    heads = dict(arrows(figure, 'head'))
    stubs = dict(arrows(figure, 'stub'))
    expected = {(used, user, USED_BY) for used, users in
                analyzer.plan.part_users().items() for user in users}
    drawn_used_by = {names for names in stubs if names[2] == USED_BY}
    assert drawn_used_by == expected
    assert {names for names in heads if names[2] == USED_BY} == expected
    for (used, user, kind) in expected:
        assert near_edge(points(stubs[(used, user, kind)])[0], boxes[used],
                         left=False)
        assert ends_at(heads[(used, user, kind)], boxes[user], left=False)


def test_a_part_given_to_a_part_has_a_dashed_link(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    analyzer = built_car(tmp_path, f"""
        parts:
          - type: {THIS}.Adder
            name: shared
            inputs: [x, y]
          - type: {THIS}.Holder
            name: user
            arguments: {{item: = part.shared}}
        """)
    figure = plot_loop(analyzer)
    try:
        gids = {names: patch for names, patch in arrows(figure, 'link')}
        assert set(gids) == {('shared', 'user', USED_BY)}
        assert gids[('shared', 'user', USED_BY)].get_linestyle() == 'dashed'
        assert figure.axes[0].get_legend().get_texts()[-1].get_text() == \
            'part given to a part as an argument'
    finally:
        plt.close(figure)
