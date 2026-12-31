"""
Move the ends of arrows apart where dot lets them meet at one point of a
box: arrows that leave a box together, whatever their colours, and arrows
of different colours that reach the same box.  Each end moves along the
side of the box it touches, so the layout stays as dot made it.
"""
import logging
from dataclasses import dataclass
from itertools import permutations

import numpy as np

from donkeycar.assembly.loop_graph.laid import (
    NEAR, Edge, Node, dense, point, run_length, sample, segment_hits)

logger = logging.getLogger(__name__)

APPROACH = 25.0     # pt of an arrow from the box, to tell how it arrives
SPREAD = 8.0        # pt between the moved ends
CORNER = 4.0        # pt a moved end keeps from the corners of the box
AWAY = 100          # pt along an arrow to the point that tells its way
MOST_ORDERS = 5     # the most ends whose orders are all tried
FADE = 40           # points of an arrow along which a move fades out


@dataclass
class End:
    """ One end of an arrow at a box. """
    edge: int           # the index of the arrow
    start: bool         # the first end of its curve, else the last
    piece: np.ndarray   # its points within APPROACH of the box
    color: str
    leaves: bool        # the drawn arrow leaves the box here
    line: np.ndarray    # the arrow from this end, a point per pt
    at: np.ndarray      # where it touches the box: its arrowhead point

    def side(self, node: Node) -> str:
        """ The side of the box this end touches. """
        tip = self.piece[0]
        dx = (tip[0] - node.x) / node.half_width
        dy = (tip[1] - node.y) / node.half_height
        if abs(dy) >= abs(dx):
            return 'top' if dy > 0 else 'bottom'
        return 'right' if dx > 0 else 'left'


def end_piece(line: np.ndarray) -> np.ndarray:
    """ The points of a line within APPROACH pt of its first point. """
    run = run_length(line)
    return line[(run > 3) & (run < APPROACH)]


def touching_point(heads: list[str], line: np.ndarray) -> np.ndarray:
    """ Where an end touches its box: the point of its arrowhead, else
    the end of its line. """
    return point(heads[0][2:]) if heads else line[0]


def edge_ends(i: int, edge: Edge, boxes: dict[str, Node]) -> list:
    """ The box and the end of an arrow at each of its two boxes. """
    line = dense(sample(np.array(edge.ctrl)))
    ends = [(name, End(i, start, end_piece(from_end), edge.color,
                       edge.leaves_at(start), from_end,
                       touching_point(heads, from_end)))
            for name, start, from_end, heads in (
                (edge.tail, True, line, edge.start),
                (edge.head, False, line[::-1], edge.tip))]
    return [(name, end) for name, end in ends
            if name in boxes and len(end.piece)]


def ends_at(edges: list[Edge], boxes: dict[str, Node]) -> dict:
    """ The ends of the arrows at each box. """
    found: dict[str, list[End]] = {}
    pairs = [pair for i, edge in enumerate(edges)
             for pair in edge_ends(i, edge, boxes)]
    for name, end in pairs:
        found.setdefault(name, []).append(end)
    return found


def clash(a: End, b: End) -> bool:
    """ Whether two ends at one side lie together and must move apart.
    It counts the points of a near b, so it is not symmetric; side_moves
    asks it for each pair in the order of the ends. """
    distance = np.linalg.norm(a.piece[:, None] - b.piece[None], axis=2)
    near = np.sum(np.min(distance, axis=1) < NEAR)
    return near >= 3 and ((a.leaves and b.leaves) or a.color != b.color)


def crossings(a: np.ndarray, b: np.ndarray) -> int:
    """ How often two lines cross. """
    return int(np.sum(segment_hits(a, b)[2]))


def moved_line(line: np.ndarray, offset: float, axis: int) -> np.ndarray:
    """ An arrow with its end moved by offset, fading along FADE points. """
    line = line.copy()
    line[:, axis] += offset * np.clip(1 - np.arange(len(line)) * 3 / FADE,
                                      0, 1)
    return line


def offsets(count: int, spread: float) -> list[float]:
    return [(n - (count - 1) / 2) * spread for n in range(count)]


@dataclass(frozen=True)
class Side:
    """ One side of a box along which ends move: the axis it runs along,
    its centre on that axis, the room each way from the centre and the
    spread between moved ends. """
    axis: int
    centre: float
    room: float
    spread: float

    @classmethod
    def of(cls, node: Node, side: str, count: int) -> 'Side':
        axis = 0 if side in ('top', 'bottom') else 1
        centre, half = (node.x, node.half_width) if axis == 0 else \
            (node.y, node.half_height)
        room = max(half - CORNER, 0.0)
        return cls(axis, centre, room,
                   min(SPREAD, 2 * room / max(count - 1, 1)))

    def targets(self, order: list[End]) -> list[float]:
        """ Where the ends go, in this order: spread around the middle of
        where they are now, moved as little as needed to lie within room
        of the centre; on a side shorter than 2 CORNER all go to its
        centre.  Ends that clash through a chain move as one group, and
        may come close to an end that does not clash. """
        offs = offsets(len(order), self.spread)
        low = self.centre - self.room - offs[0]
        high = self.centre + self.room - offs[-1]
        now = float(np.mean([end.at[self.axis] for end in order]))
        return [min(max(now, low), high) + off for off in offs]

    def shifts(self, order: list[End]) -> list[float]:
        """ How far each end moves along the side, in this order. """
        return [place - end.at[self.axis]
                for end, place in zip(order, self.targets(order))]


def fewest_crossings(members: list[End], span: Side) -> list[End]:
    """ The order of the ends along the side in which the arrows, moved
    to their places, cross each other the least; first the given order. """
    if len(members) > MOST_ORDERS:
        return members
    return list(min(permutations(members),
                    key=lambda order: order_crossings(list(order), span)))


def order_crossings(order: list[End], span: Side) -> int:
    """ How often the arrows cross with their ends moved in this order. """
    lines = [moved_line(end.line[::3], shift, span.axis)
             for end, shift in zip(order, span.shifts(order))]
    return sum(crossings(a, b) for i, a in enumerate(lines)
               for b in lines[i + 1:])


def clashing(ends: list[End], sides: list[str]) -> set[int]:
    """ The ends at a box that lie together with another end of the same
    side; sides holds the side of each end. """
    return {k for a in range(len(ends)) for b in range(a + 1, len(ends))
            if sides[a] == sides[b] and clash(ends[a], ends[b])
            for k in (a, b)}


def side_moves(node: Node, ends: list[End]) -> dict:
    """ The moves of the ends at one box that lie together, by side. """
    sides = [end.side(node) for end in ends]
    together = sorted(clashing(ends, sides))
    moves = {}
    for side in ('top', 'bottom', 'left', 'right'):
        members = [ends[k] for k in together if sides[k] == side]
        moves.update(moves_on_side(node, members, side))
    return moves


def moves_on_side(node: Node, members: list[End], side: str) -> dict:
    """ The moves of the ends on one side of a box that lie together. """
    if len(members) < 2:
        return {}
    span = Side.of(node, side, len(members))
    # in the order of where the arrows go, so moving does not cross
    members = sorted(members, key=lambda end: end.line[
        min(len(end.line) - 1, AWAY)][span.axis])
    order = fewest_crossings(members, span)
    return {(end.edge, end.start): shift_along(span.axis, shift)
            for end, shift in zip(order, span.shifts(order))}


def shift_along(axis: int, shift: float) -> tuple[float, float]:
    """ A move by shift along an axis. """
    return (shift, 0.0) if axis == 0 else (0.0, shift)


def move(edge: Edge, start: bool, shift: tuple[float, float]) -> None:
    """ Move one end of an edge: its first or last two control points and
    its arrowhead point. """
    d = np.array(shift)
    picks = (0, 1) if start else (-2, -1)
    for k in picks:
        edge.ctrl[k] = edge.ctrl[k] + d
    tokens = edge.start if start else edge.tip
    for n, token in enumerate(tokens):
        x, y = point(token[2:]) + d
        tokens[n] = f'{token[:2]}{x:.2f},{y:.2f}'


def shift_ends(edges: list[Edge], boxes: dict[str, Node]) -> int:
    """ Move apart the ends that lie together; the number moved. """
    moves = {}
    for name, ends in ends_at(edges, boxes).items():
        moves.update(side_moves(boxes[name], ends))
    for (i, start), shift in moves.items():
        move(edges[i], start, shift)
    logger.debug(f'moved {len(moves)} arrow ends apart')
    return len(moves)
