"""
Draw the car loop as a graph with graphviz.

dot lays out the graph several times, with other node gaps and orders of
the arrows; the layout in which arrows run along each other the least,
then the narrowest, is kept.  Its labels are placed, arrow ends that meet
at a box moved apart and arrows that need not cross uncrossed; neato then
draws it as laid out.  The programs dot and neato of graphviz must be
installed.
"""
import logging
import shutil
import subprocess
from collections import defaultdict
from itertools import product

import numpy as np

from donkeycar.assembly.analyzer import CarLoopAnalyzer
from donkeycar.assembly.loop_graph.ends import shift_ends
from donkeycar.assembly.loop_graph.labels import place_labels
from donkeycar.assembly.loop_graph.laid import (
    NEAR, edges, flat, nodes, run_length, sample, width, with_edges)
from donkeycar.assembly.loop_graph.source import Layout, dot_source
from donkeycar.assembly.loop_graph.uncross import uncross

logger = logging.getLogger(__name__)

# newer Debian and Ubuntu ship each layout of graphviz as a package
HINT = ('; a missing layout engine comes with its package, e.g. sudo apt '
        'install libgvplugin-neato-layout8')
NODESEPS = ('0.08', '0.1', '0.12')   # inches between boxes of one row
SEEDS = range(4)                      # orders of the arrows, 0 as found
PARALLEL = 0.94     # |cos| of the angle between directions: about 20 deg
END = 12.0          # pt: ignore this much around the ends of each arrow


def run(program: str, args: list[str], text: str) -> str:
    """ The output of a graphviz program for a graph. """
    if shutil.which(program) is None:
        raise RuntimeError(f'{program} of graphviz is not installed: '
                           f'install graphviz, e.g. apt install graphviz '
                           f'or brew install graphviz')
    done = subprocess.run([program] + args, input=text, text=True,
                          capture_output=True)
    if done.returncode == 0:
        return done.stdout
    hint = HINT if 'no layout engine' in done.stderr else ''
    raise RuntimeError(f'{program} failed: {done.stderr.strip()}{hint}')


def laid_out(analyzer: CarLoopAnalyzer, layout: Layout) -> str:
    """ One layout by dot, with its labels placed. """
    return place_labels(run('dot', ['-Tdot'], dot_source(analyzer, layout)))


def inner(points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """ The points of a curve away from its two ends, with directions. """
    along = run_length(points)
    keep = (along > END) & (along < along[-1] - END)
    d = np.gradient(points, axis=0)
    d /= np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)
    return points[keep], d[keep]


def close_pairs(points: np.ndarray, radius: float) -> np.ndarray:
    """ The pairs i < j of points at most radius apart, found cell by cell
    of a grid as wide as radius. """
    cells = defaultdict(list)
    for i, cell in enumerate(map(tuple, np.floor(points / radius))):
        cells[cell].append(i)
    pairs = []
    for (cx, cy), members in cells.items():
        near = [k for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                for k in cells.get((cx + dx, cy + dy), ())]
        a, b = np.array(members), np.array(near)
        d = np.linalg.norm(points[a][:, None] - points[b][None], axis=2)
        i, j = np.nonzero((d <= radius) & (a[:, None] < b[None]))
        pairs.append(np.column_stack([a[i], b[j]]))
    return np.vstack(pairs) if pairs else np.zeros((0, 2), int)


def touching(laid: str) -> float:
    """ The points at which two arrows run closer than NEAR in almost the
    same direction.  Arrows into the same part are not counted: where
    they meet, it is clear where they end. """
    found = edges(flat(laid))
    if not found:
        return 0.0
    readers = np.array([e.ends()[1] for e in found])
    parts = [inner(sample(np.array(e.ctrl))) for e in found]
    owner = np.concatenate([np.full(len(p), i)
                            for i, (p, _) in enumerate(parts)])
    pts = np.vstack([p for p, _ in parts])
    dirs = np.vstack([d for _, d in parts])
    close = close_pairs(pts, NEAR)
    if len(close) == 0:
        return 0.0
    a, b = close[:, 0], close[:, 1]
    ok = (readers[owner[a]] != readers[owner[b]]) \
        & (np.abs(np.sum(dirs[a] * dirs[b], axis=1)) > PARALLEL)
    return float(len(np.unique(a[ok])))


def best_layout(analyzer: CarLoopAnalyzer) -> str:
    """ The layout with the fewest touching points, then the narrowest. """
    tried = [rated(laid_out(analyzer, Layout(nodesep, seed)))
             for nodesep, seed in product(NODESEPS, SEEDS)]
    return min(tried, key=lambda t: t[:2])[2]


def rated(laid: str) -> tuple[float, float, str]:
    """ A layout with its touching points and its width. """
    return touching(laid), width(laid), laid


def finished(laid: str) -> str:
    """ The laid out graph with arrow ends moved apart and arrows that
    share a box uncrossed. """
    text = flat(laid)
    drawn = edges(text)
    shift_ends(drawn, nodes(text))
    uncross(drawn)
    return with_edges(text, drawn)


def write_loop_pdf(analyzer: CarLoopAnalyzer, path: str) -> str:
    """ Draw the car loop into a PDF file; the path written. """
    laid = finished(best_layout(analyzer))
    run('neato', ['-n2', '-Tpdf', '-o', path], laid)
    return path
