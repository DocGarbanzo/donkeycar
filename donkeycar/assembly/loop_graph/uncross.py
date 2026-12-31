"""
Uncross arrows that need not cross: two arrows of one colour that leave or
enter the same box and cross exchange their pieces up to the crossing.
Both still join the same boxes but no longer cross, and they are pushed
apart where they met.  This is done only when the labels of both stay
with their arrows: the arrows have the same keys, or each label lies
beyond the crossing.
"""
import logging

import numpy as np

from donkeycar.assembly.loop_graph.laid import (
    SAMPLES, Edge, curve_points, piece, pieces, point, segment_hits, value)

logger = logging.getLogger(__name__)

PUSH = 4.0          # pt each arrow keeps from the point where two met
REACH = 80.0        # pt along which that push fades out on both sides
ROUNDS = 20         # the most passes over all pairs of arrows

Curve = list[np.ndarray]    # the control points of a piecewise cubic


def split(ctrl: Curve, seg: int, t: float) -> tuple[Curve, Curve]:
    """ A curve cut at parameter t of piece seg: the control points of
    the part before and of the part after the cut. """
    p0, p1, p2, p3 = piece(ctrl, seg)
    a, b, c = p0 + t * (p1 - p0), p1 + t * (p2 - p1), p2 + t * (p3 - p2)
    d, e = a + t * (b - a), b + t * (c - b)
    f = d + t * (e - d)
    return list(ctrl[:3 * seg + 1]) + [a, d, f], \
        [f, e, c] + list(ctrl[3 * seg + 3:])


def sampled(ctrl: Curve) -> tuple[np.ndarray, list]:
    """ Points along a curve, with the piece and parameter of each. """
    where = [(seg, t) for seg in range(pieces(ctrl))
             for t in np.linspace(0, 1, SAMPLES, endpoint=False)]
    pts = np.vstack(curve_points(ctrl, SAMPLES, False) + [ctrl[-1][None]])
    return pts, where + [(pieces(ctrl) - 1, 1.0)]


def parameter(where: list, k: int, fraction: float) -> tuple[int, float]:
    """ The piece and parameter a fraction of the way from point k. """
    seg, t = where[k]
    nxt = where[k + 1]
    return seg, t + fraction * ((nxt[1] if nxt[0] == seg else 1.0) - t)


def first_crossing(a: Curve, b: Curve):
    """ Where two curves first cross, from their start: the piece and
    parameter on each, or None. """
    pa, wa = sampled(a)
    pb, wb = sampled(b)
    u, v, crossing = segment_hits(pa, pb)
    hit = np.argwhere(crossing)
    if len(hit) == 0:
        return None
    i, j = hit[0]
    return parameter(wa, i, u[i, j]), parameter(wb, j, v[i, j])


def joined(before: Curve, after: Curve) -> Curve:
    """ Two curves joined at their mean end point, so that the control
    points on both sides of the joint lie on one line. """
    joint = (before[-1] + after[0]) / 2
    c2, d1 = before[-2], after[1]
    u = (d1 - c2) / max(np.linalg.norm(d1 - c2), 1e-9)
    back, ahead = np.linalg.norm(joint - c2), np.linalg.norm(d1 - joint)
    return before[:-2] + [joint - u * back, joint, joint + u * ahead] + \
        after[2:]


def pushed(ctrl: Curve, joint: np.ndarray, push: np.ndarray) -> Curve:
    """ The control points near the joint moved by push, fading with the
    distance; the ends of the arrow stay. """
    inner = [c + push * max(0.0, 1 - np.linalg.norm(c - joint) / REACH)
             for c in ctrl[1:-1]]
    return [ctrl[0]] + inner + [ctrl[-1]]


def label_beyond(edge: Edge, ctrl: Curve, hit: tuple[int, float]) -> bool:
    """ Whether the label of an arrow lies beyond the crossing, seen from
    the shared end; an arrow without a label passes. """
    lp = value(edge.attrs, 'lp')
    if lp is None:
        return True
    pts, _ = sampled(ctrl)
    nearest = np.argmin(np.linalg.norm(pts - point(lp), axis=1))
    return nearest / max(len(pts) - 1, 1) >= (hit[0] + hit[1]) / pieces(ctrl)


def shared_end(a: Edge, b: Edge) -> bool | None:
    """ True if two arrows start at the same box, False if they end at the
    same box, None if neither. """
    if a.tail == b.tail:
        return True
    if a.head == b.head:
        return False
    return None


def push_side(a1: Curve, b1: Curve) -> np.ndarray:
    """ The push for the new first arrow: towards the side the second was
    on before the crossing. """
    k = max(len(a1) - 4, 0)
    direction = a1[-1] - a1[k]
    other = b1[-4 if len(b1) > 3 else 0]
    side = np.sign(direction[0] * (other[1] - a1[k][1])
                   - direction[1] * (other[0] - a1[k][0])) or 1
    normal = np.array([-direction[1], direction[0]])
    return normal / max(np.linalg.norm(normal), 1e-9) * PUSH * side


def try_swap(a: Edge, b: Edge) -> bool:
    """ Exchange the pieces of two arrows up to their first crossing, if
    they share a box and the rules allow it. """
    at_start = shared_end(a, b)
    if a.color != b.color or at_start is None:
        return False
    ca = a.ctrl if at_start else a.ctrl[::-1]
    cb = b.ctrl if at_start else b.ctrl[::-1]
    hit = first_crossing(ca, cb)
    if hit is None:
        return False
    keep = value(a.attrs, 'label') == value(b.attrs, 'label') or \
        (label_beyond(a, ca, hit[0]) and label_beyond(b, cb, hit[1]))
    if not keep:
        return False
    a1, a2 = split(ca, *hit[0])
    b1, b2 = split(cb, *hit[1])
    push = push_side(a1, b1)
    new_a, new_b = joined(b1, a2), joined(a1, b2)
    new_a = pushed(new_a, new_a[len(b1) - 1], push)
    new_b = pushed(new_b, new_b[len(a1) - 1], -push)
    a.ctrl, b.ctrl = (new_a, new_b) if at_start else \
        (new_a[::-1], new_b[::-1])
    if at_start:
        a.start, b.start = b.start, a.start
    else:
        a.tip, b.tip = b.tip, a.tip
    return True


def uncross(edges: list[Edge]) -> int:
    """ Uncross the arrows that share a box; the number of pairs. """
    swaps = 0
    for _ in range(ROUNDS):
        done = sum(try_swap(edges[i], edges[j]) for i in range(len(edges))
                   for j in range(i + 1, len(edges)))
        swaps += done
        if not done:
            break
    logger.debug(f'uncrossed {swaps} pairs of arrows')
    return swaps
