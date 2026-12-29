"""
Tests of the car loop graph drawn with graphviz: every part and link is
shown, labels cover no box and no other label and sit beside their own
arrow, arrows that leave one part do not cross and arrows of different
colours reach a part at different points.
"""
import copy
import os
import re
import shutil
import subprocess
from collections import defaultdict
from typing import Any

import numpy as np
import pytest

import donkeycar.assembly.loop_graph as loop_graph
from donkeycar.assembly.analyzer import (
    NOT_WRITTEN, PREVIOUS_LOOP, CarLoopAnalyzer)
from donkeycar.assembly.loop_graph import (
    NODESEPS, SEEDS, best_layout, finished, write_loop_pdf)
from donkeycar.assembly.loop_graph.ends import (
    CORNER, SPREAD, clashing, ends_at, shift_ends, touching_point)
from donkeycar.assembly.loop_graph.labels import (
    FONT, GAP, LINE, label_box, overlap)
from donkeycar.assembly.loop_graph.laid import (
    NODE_LINE, Edge, Node, edges, flat, nodes, point, sample, value)
from donkeycar.assembly.loop_graph.source import (
    COLOR, Layout, dot_source)
from donkeycar.assembly.loop_graph.uncross import first_crossing, uncross
from donkeycar.assembly.builder import CarBuilder
from donkeycar.tests.test_car_builder import THIS, write
from donkeycar.tests.yaml_car_fakes import car_config, plan

CARS = ['donkey5.yaml', 'cv_control.yaml', 'complete.yaml']
MEMORY = set(COLOR.values())     # the colours of the memory arrows
KEY_LINES = 4          # the keys in the label of the IMU arrow of donkey5
APART = 1.0            # pt: arrow ends of two colours must differ by more
# the end of an arrow in the synthetic box tests
BOX = Node(0, 0, 50, 15)      # centre and half width and height, in pt
TOP = BOX.half_height         # the y of the top side of BOX
FAR = 100                     # the y of the far end of the test arrows
pytestmark = pytest.mark.skipif(shutil.which('dot') is None,
                                reason='graphviz is not installed')


def analyzer_of(car_dir: Any, car_file: str) -> CarLoopAnalyzer:
    here = os.getcwd()
    os.chdir(car_dir)
    try:
        return CarLoopAnalyzer(plan(car_config(car_dir), car_file))
    finally:
        os.chdir(here)


@pytest.fixture(scope='module')
def drawn(tmp_path_factory) -> dict[str, tuple]:
    """ The analyzer and the finished laid out graph of each car. """
    found = {}
    for car in CARS:
        analyzer = analyzer_of(tmp_path_factory.mktemp(car), car)
        found[car] = (analyzer, finished(best_layout(analyzer)))
    return found


def labelled(text: str) -> list[tuple[Edge, str, Any]]:
    """ The arrows with a placed label, the label and its box. """
    placed = [(edge, value(edge.attrs, 'label'), value(edge.attrs, 'lp'))
              for edge in edges(text)]
    return [(edge, label, label_box(label, *point(lp)))
            for edge, label, lp in placed if label and lp]


def distance(box: Any, points: np.ndarray) -> float:
    """ The distance in pt from a box to the nearest of the points. """
    dx = np.maximum(np.maximum(box[0] - points[:, 0],
                               points[:, 0] - box[2]), 0)
    dy = np.maximum(np.maximum(box[1] - points[:, 1],
                               points[:, 1] - box[3]), 0)
    return float(np.min(np.hypot(dx, dy)))


@pytest.mark.parametrize('car', CARS)
def test_every_part_has_a_box(drawn, car):
    analyzer, text = drawn[car]
    assert {p.name for p in analyzer.parts} <= set(nodes(text))


@pytest.mark.parametrize('car', CARS)
def test_every_link_is_an_arrow_labelled_with_its_keys(drawn, car):
    analyzer, text = drawn[car]
    expected = defaultdict(list)
    links = [lk for lk in analyzer.links if lk.kind != NOT_WRITTEN]
    for lk in links:
        expected[(lk.writer, lk.reader)].append(lk.key)
    shown = defaultdict(list)
    arrows = [(e, label) for e, label, _ in labelled(text)
              if e.color in MEMORY]
    for edge, label in arrows:
        shown[edge.ends()] += label.split('\n')
    assert {k: sorted(v) for k, v in shown.items()} == \
        {k: sorted(v) for k, v in expected.items()}


@pytest.mark.parametrize('car', CARS)
def test_labels_cover_no_box_and_no_other_label(drawn, car):
    _, text = drawn[car]
    boxes = [n.box() for n in nodes(text).values()]
    labels = [(label, box) for _, label, box in labelled(text)]
    on_labels = [(a, b) for i, (a, box_a) in enumerate(labels)
                 for b, box_b in labels[i + 1:] if overlap(box_a, box_b)]
    assert on_labels == []
    memory = [(label, box) for edge, label, box in labelled(text)
              if edge.color in MEMORY]
    assert [label for label, box in memory
            if any(overlap(box, b) for b in boxes)] == []


def test_a_label_of_several_keys_sits_beside_its_arrow(drawn):
    """ donkey5: the four IMU keys BNO055Ada sends tub_writer have their
    label just left of that arrow, not far away. """
    _, text = drawn['donkey5.yaml']
    imu = ('BNO055Ada', 'tub_writer')
    (edge, label, box), = [found for found in labelled(text)
                           if found[0].ends() == imu]
    assert label.split('\n') == ['car/accel', 'car/gyro', 'car/euler',
                                 'car/pos']
    assert box[3] - box[1] == KEY_LINES * LINE * FONT
    assert distance(box, sample(np.array(edge.ctrl))) <= GAP + 1


def crossing_pairs(text: str, writer: str) -> list[tuple[str, str]]:
    """ The pairs of arrows of one colour from a writer that cross. """
    mine = [e for e in edges(text) if e.tail == writer and not e.back]
    return [(a.head, b.head) for i, a in enumerate(mine) for b in mine[i + 1:]
            if a.color == b.color and first_crossing(a.ctrl, b.ctrl)]


def test_arrows_from_the_camera_do_not_cross(drawn):
    """ cv_control: the camera sends cam/image_array to three parts; dot
    lets two of its arrows cross, the drawn graph does not. """
    _, text = drawn['cv_control.yaml']
    readers = {e.head for e in edges(text) if e.tail == 'camera'}
    assert {'pilot', 'UserPilotCondition', 'tub_writer'} <= readers
    assert crossing_pairs(text, 'camera') == []


def test_no_arrows_from_one_part_cross_in_donkey5(drawn):
    analyzer, text = drawn['donkey5.yaml']
    crossing = [(p.name, pair) for p in analyzer.parts
                for pair in crossing_pairs(text, p.name)]
    assert crossing == []


def test_arrows_of_two_colours_reach_a_part_apart(drawn):
    """ donkey5: the grey user/mode from the memory set before the loop
    and the blue car/lap_updated from lap_timer reach LEDStatusPi at two
    points. """
    _, text = drawn['donkey5.yaml']
    into = {e.ends()[0]: e for e in edges(text)
            if e.head == 'LEDStatusPi'}
    grey, blue = into['initial memory'], into['lap_timer']
    assert grey.color != blue.color
    assert np.linalg.norm(grey.ctrl[-1] - blue.ctrl[-1]) > APART


def straight(tail: str, head: str, points: list) -> Edge:
    """ An edge whose curve runs straight through the points. """
    ctrl = [np.array(points[0], float)]
    for a, b in zip(points, points[1:]):
        a, b = np.array(a, float), np.array(b, float)
        ctrl += [a + (b - a) / 3, a + 2 * (b - a) / 3, b]
    return Edge(tail, head, (0, 0), 'color=blue', '', 'blue', False, ctrl)


def test_two_arrows_from_one_part_are_uncrossed_and_keep_their_ends():
    a = straight('w', 'r1', [(0, 0), (-50, -10), (-100, -100)])
    b = straight('w', 'r2', [(0, -7), (-50, 5), (-60, -100)])
    assert first_crossing(a.ctrl, b.ctrl) is not None
    assert uncross([a, b]) >= 1
    assert first_crossing(a.ctrl, b.ctrl) is None
    assert np.allclose(a.ctrl[-1], (-100, -100))
    assert np.allclose(b.ctrl[-1], (-60, -100))
    assert {tuple(a.ctrl[0]), tuple(b.ctrl[0])} == {(0, 0), (0, -7)}


def test_a_label_with_line_breaks_has_a_line_per_key():
    one = label_box('car/accel', 0, 0)
    four = label_box('car/accel\ncar/gyro\ncar/euler\ncar/pos', 0, 0)
    assert four[3] - four[1] == pytest.approx(4 * (one[3] - one[1]))
    assert four[2] - four[0] == pytest.approx(one[2] - one[0])


def test_a_missing_graphviz_is_named(tmp_path, monkeypatch):
    analyzer = analyzer_of(tmp_path, 'basic.yaml')
    monkeypatch.setattr('donkeycar.assembly.loop_graph.shutil.which',
                        lambda program: None)
    with pytest.raises(RuntimeError, match='graphviz'):
        write_loop_pdf(analyzer, str(tmp_path / 'loop.pdf'))


def red_boxes(text: str) -> dict[str, list[str]]:
    """ The keys listed in each red box, by the name of the box. """
    found = {}
    for m in re.finditer(NODE_LINE, flat(text), re.M):
        name = m.group(1).strip('"')
        if not name.startswith(('not written ', 'not read ')):
            continue
        found[name] = value(m.group(2), 'label').split('\n')[1:]
    return found


@pytest.mark.parametrize('car', CARS)
def test_red_boxes_list_exactly_the_unwritten_and_unread_keys(drawn, car):
    analyzer, text = drawn[car]
    expected = defaultdict(list)
    for lk in analyzer.unwritten_inputs():
        expected[f'not written {lk.reader}'].append(lk.key)
    for part, key in analyzer.unread_outputs():
        expected[f'not read {part}'].append(key)
    assert expected
    assert red_boxes(text) == dict(expected)


@pytest.mark.parametrize('car', CARS)
def test_a_next_loop_arrow_is_laid_out_backwards(drawn, car):
    """ A green arrow runs from its reader to its writer with dir=back;
    no other arrow is laid out backwards. """
    analyzer, text = drawn[car]
    green = {(lk.writer, lk.reader) for lk in analyzer.links
             if lk.kind == PREVIOUS_LOOP}
    shown = edges(text)
    assert {e.ends() for e in shown if e.back} == green
    assert {e.ends() for e in shown
            if e.color == COLOR[PREVIOUS_LOOP]} == green


def test_the_next_loop_arrows_of_cv_control_exist(drawn):
    analyzer, _ = drawn['cv_control.yaml']
    assert any(lk.kind == PREVIOUS_LOOP for lk in analyzer.links)


def test_the_dot_source_gives_a_green_arrow_the_reader_as_tail(drawn):
    analyzer, _ = drawn['cv_control.yaml']
    source = dot_source(analyzer, Layout(NODESEPS[0], 0))
    link = next(lk for lk in analyzer.links if lk.kind == PREVIOUS_LOOP)
    lines = source.splitlines()
    line = next(ln for ln in lines
                if ln.strip().startswith(f'"{link.reader}" -> '
                                         f'"{link.writer}"')
                and link.key in ln)
    assert 'dir="back"' in line
    assert sum('dir="back"' in ln for ln in lines) == \
        len({(lk.writer, lk.reader) for lk in analyzer.links
             if lk.kind == PREVIOUS_LOOP})


def arrow(tail: str, head: str, points: list, color: str = 'blue') -> Edge:
    """ An arrow straight through the points. """
    one = straight(tail, head, points)
    one.color = color
    return one


def moved(before: list, after: list) -> set:
    """ The (arrow, end) pairs whose end differs between two copies. """
    return {(i, start) for i, (a, b) in enumerate(zip(before, after))
            for start, k in ((True, 0), (False, -1))
            if not np.array_equal(a.ctrl[k], b.ctrl[k])}


def test_ends_moves_only_the_ends_that_lie_together():
    """ Two arrows leave the top of a box together and move apart, each by
    half the spread, in the order of where they go; an arrow that leaves
    it from far along the same side and one that arrives at the bottom
    stay. """
    near = 20          # x of the far ends of the two arrows that leave
    apart = 30         # x of the start of the arrow far along the side
    found = [arrow('box', 'l', [(0, TOP), (-near, FAR)]),
             arrow('box', 'r', [(0, TOP), (near, FAR)]),
             arrow('box', 'far', [(apart, TOP), (apart, FAR)]),
             arrow('up', 'box', [(0, -FAR), (0, -TOP)])]
    before = copy.deepcopy(found)
    assert shift_ends(found, {'box': BOX}) == 2
    assert moved(before, found) == {(0, True), (1, True)}
    assert found[0].ctrl[0][0] == -SPREAD / 2
    assert found[1].ctrl[0][0] == SPREAD / 2


def test_ends_leaves_edges_alone_that_do_not_clash():
    found = [arrow('box', 'l', [(-30, TOP), (-30, FAR)]),
             arrow('box', 'r', [(30, TOP), (30, FAR)])]
    before = copy.deepcopy(found)
    assert shift_ends(found, {'box': BOX}) == 0
    assert moved(before, found) == set()


@pytest.mark.parametrize('car', CARS)
def test_ends_moves_on_shipped_cars_only_ends_that_clash(drawn, car):
    """ Of the laid out graph, an end that moves lies with another end
    of the same side and box, and every other end stays; in each car some
    ends move. """
    analyzer = drawn[car][0]
    laid = flat(best_layout(analyzer))
    found, boxes = edges(laid), nodes(laid)
    before = copy.deepcopy(found)
    shift_ends(found, boxes)
    together = {(ends[k].edge, ends[k].start)
                for name, ends in ends_at(before, boxes).items()
                for k in clashing(ends, [e.side(boxes[name]) for e in ends])}
    assert moved(before, found) <= together
    assert moved(before, found)
    assert outside_their_side(found, boxes, moved(before, found)) == []


def outside_their_side(found: list, boxes: dict, ends: set) -> list:
    """ The moved ends that touch their box closer than CORNER to the end
    of its side, or off it. """
    return [(found[i].tail, found[i].head, start) for i, start in ends
            if off_side(found[i], start, boxes)]


def off_side(edge: Edge, start: bool, boxes: dict) -> bool:
    """ Whether an end touches its box closer than CORNER to the end of
    its side, or off it. """
    box = boxes[edge.tail if start else edge.head]
    line = np.array(edge.ctrl if start else edge.ctrl[::-1])
    at = touching_point(edge.start if start else edge.tip, line)
    dx, dy = abs(at[0] - box.x), abs(at[1] - box.y)
    on_top_or_bottom = dy / box.half_height >= dx / box.half_width
    along, half = (dx, box.half_width) if on_top_or_bottom else \
        (dy, box.half_height)
    return along > half - CORNER + 0.01


def test_the_layout_with_the_fewest_touching_points_wins(monkeypatch):
    """ Of all tries, the one that touches least is kept, even if it is
    the widest; among equal ones the narrowest. """
    tries = [Layout(n, s) for n in NODESEPS for s in SEEDS]
    fewest = 1                   # touching points of the best tries
    most = 5                     # touching points of the others
    wide, narrow = 900.0, 400.0  # pt
    best_wide, best_narrow = tries[2], tries[7]
    touch = {t: most for t in tries}
    size = {t: narrow for t in tries}
    touch[best_wide] = touch[best_narrow] = fewest
    size[best_wide], size[best_narrow] = wide, narrow
    monkeypatch.setattr(loop_graph, 'laid_out',
                        lambda analyzer, layout: layout)
    monkeypatch.setattr(loop_graph, 'touching', lambda laid: touch[laid])
    monkeypatch.setattr(loop_graph, 'width', lambda laid: size[laid])
    assert loop_graph.best_layout(None) == best_narrow
    size[best_narrow] = wide + 1
    assert loop_graph.best_layout(None) == best_wide


def test_a_missing_layout_engine_names_its_package(tmp_path, monkeypatch):
    """ Newer Ubuntu ships neato's layout as a package of its own: without
    it neato fails, and the error names that package. """
    analyzer = analyzer_of(tmp_path, 'basic.yaml')
    real = subprocess.run

    def without_neato(args, **kwargs):
        if args[0] != 'neato':
            return real(args, **kwargs)
        return subprocess.CompletedProcess(
            args, 1, '', 'There is no layout engine support for "neato"')
    monkeypatch.setattr('donkeycar.assembly.loop_graph.subprocess.run',
                        without_neato)
    with pytest.raises(RuntimeError, match='libgvplugin-neato-layout8'):
        write_loop_pdf(analyzer, str(tmp_path / 'loop.pdf'))


def built_analyzer(car_dir: Any, text: str) -> CarLoopAnalyzer:
    """ The analyzer of a car written from yaml text. """
    car = write(car_dir / 'car.yaml', text)
    return CarLoopAnalyzer(CarBuilder(car_config(car_dir), car).plan())


def test_a_car_without_arrows_is_drawn(tmp_path):
    """ A car of one part that reads and writes nothing has no arrow. """
    analyzer = built_analyzer(tmp_path, f"""
        parts:
          - type: {THIS}.Adder
            name: alone
        """)
    path = write_loop_pdf(analyzer, str(tmp_path / 'loop.pdf'))
    with open(path, 'rb') as f:
        assert f.read(4) == b'%PDF'


def test_keys_with_brackets_and_invis_keep_their_labels(tmp_path):
    """ A ] in a key does not end the attributes of its arrow, and a key
    with 'invis' in its name does not hide its arrow. """
    analyzer = built_analyzer(tmp_path, f"""
        parts:
          - type: {THIS}.Adder
            name: imu
            outputs: ["imu[0]"]
          - type: {THIS}.Adder
            name: camera
            outputs: [camera/invisible]
          - type: {THIS}.Adder
            name: reader
            inputs: ["imu[0]", camera/invisible]
        """)
    text = finished(best_layout(analyzer))
    shown = {e.ends(): label for e, label, _ in labelled(text)}
    assert shown[('imu', 'reader')] == 'imu[0]'
    assert shown[('camera', 'reader')] == 'camera/invisible'


def test_ends_near_a_corner_stay_on_their_side():
    """ Two arrows leave the top of a box together near its right corner:
    moved apart, both ends stay within the side, CORNER from its end. """
    corner = BOX.half_width - 1
    found = [arrow('box', 'l', [(corner, TOP), (corner - 20, FAR)]),
             arrow('box', 'r', [(corner, TOP), (corner + 20, FAR)])]
    assert shift_ends(found, {'box': BOX}) == 2
    xs = sorted(e.ctrl[0][0] for e in found)
    assert xs[1] == pytest.approx(BOX.half_width - CORNER)
    assert xs[1] - xs[0] == pytest.approx(SPREAD)
