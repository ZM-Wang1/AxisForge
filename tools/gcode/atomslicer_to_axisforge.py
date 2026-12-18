#!/usr/bin/env python3
"""Convert AtomSlicer 3-axis G-code into a file the AxisForge G-code parser accepts.

AtomSlicer writes printer-specific start and end code (Klipper BED_MESH_PROFILE, T0,
purge lines, park moves beyond this bed) and places the part for its own bed. This
keeps only the toolpath after the purge block, recentres the deposited part on the
AxisForge bed and marks layers with ;LAYER:n.

AtomSlicer starts every continuous cycle with exactly one non-extruding move (E0).
Each such move that is followed by deposition therefore starts a new layer; a final
E0 move with no deposition after it is the end lift and stays with the last layer.

AtomSlicer paths are dense (~0.3 mm segments) and almost every vertex bends slightly.
AxisForge's look-ahead blends and speed-caps each such corner (max_corner_speed_mm_s)
and samples it with extra points (max_continuous_points), so consecutive depositing
moves are merged with Douglas-Peucker within --simplify mm; merged E is the exact sum.

Usage:
    atomslicer_to_axisforge.py in.gcode out.gcode [--layers 0-2] [--simplify 0.02]
"""

import argparse
from dataclasses import dataclass, replace
import re
import sys

import numpy as np

PURGE_DONE = '; done purging extruder'
MOTION = re.compile(
    r'^G1 X(?P<x>\S+) Y(?P<y>\S+) Z(?P<z>\S+) E(?P<e>\S+) F(?P<f>\S+)(?P<rest>.*)$')
E_ONLY = re.compile(r'^G1 E(?P<e>\S+) F\S+')
HEADER = ('; Converted from AtomSlicer 3-axis G-code by atomslicer_to_axisforge.py\n'
          'G21 ; millimetres\nG90 ; absolute XYZ\nM83 ; relative extrusion\n')


@dataclass(frozen=True)
class Move:
    """One G1 XYZ move; e is relative filament in mm, rest keeps the normal comment."""

    xyz: tuple
    e: float
    f: str
    rest: str

    @property
    def printing(self):
        return self.e > 0

    def line(self):
        x, y, z = self.xyz
        return f'G1 X{x:.6f} Y{y:.6f} Z{z:.6f} E{self.e:.6f} F{self.f}{self.rest}'


def read_body(path):
    """Return Move objects and E-only lines (str) after the purge block."""
    with open(path) as source:
        lines = source.read().splitlines()
    try:
        start = next(i for i, line in enumerate(lines) if line.strip() == PURGE_DONE) + 1
    except StopIteration:
        raise ValueError(f'{path}: missing "{PURGE_DONE}"; not AtomSlicer 3-axis G-code')
    body = []
    for line in lines[start:]:
        match = MOTION.match(line)
        if match:
            body.append(Move((float(match['x']), float(match['y']), float(match['z'])),
                             float(match['e']), match['f'], match['rest']))
        elif E_ONLY.match(line):
            body.append(line)
        # Fan, temperature, mode switches and park moves are dropped.
    if not any(isinstance(item, Move) and item.printing for item in body):
        raise ValueError(f'{path}: no depositing moves found')
    return body


def layer_starts(body):
    """Indices of the E0 moves that enter a layer (a later print must follow)."""
    starts, previous = [], None
    for index, item in enumerate(body):
        if not isinstance(item, Move):
            continue
        if not item.printing and previous is not False:
            starts.append(index)
        previous = item.printing
    last_print = max(i for i, item in enumerate(body)
                     if isinstance(item, Move) and item.printing)
    return [i for i in starts if i < last_print]


def parse_layers(text, count):
    """Return an inclusive layer range from 'N' or 'A-B'."""
    if text is None:
        return 0, count - 1
    match = re.fullmatch(r'(\d+)(?:-(\d+))?', text)
    if match is None:
        raise ValueError(f'--layers must be N or A-B, got {text!r}')
    first = int(match[1])
    last = int(match[2]) if match[2] is not None else first
    if not 0 <= first <= last < count:
        raise ValueError(f'--layers {text} is outside 0-{count - 1}')
    return first, last


def douglas_peucker(points, tolerance):
    """Return kept vertex indices; every dropped vertex is within tolerance of its chord."""
    keep = np.zeros(len(points), dtype=bool)
    keep[[0, -1]] = True
    stack = [(0, len(points) - 1)]
    while stack:
        first, last = stack.pop()
        if last - first < 2:
            continue
        chord = points[last] - points[first]
        inner = points[first + 1:last] - points[first]
        length = np.linalg.norm(chord)
        if length < 1e-12:
            distances = np.linalg.norm(inner, axis=1)
        else:
            distances = np.linalg.norm(np.cross(inner, chord / length), axis=1)
        worst = int(np.argmax(distances))
        if distances[worst] > tolerance:
            split = first + 1 + worst
            keep[split] = True
            stack += [(first, split), (split, last)]
    return np.flatnonzero(keep)


def simplify(items, tolerance):
    """Merge runs of depositing moves with one feed; markers and E-only lines split runs."""
    if tolerance <= 0:
        return items
    result, run, start = [], [], None

    def flush():
        if run:
            points = np.array([start] + [move.xyz for move in run])
            kept = douglas_peucker(points, tolerance)
            for a, b in zip(kept[:-1], kept[1:]):
                result.append(replace(run[b - 1], xyz=tuple(points[b]),
                                      e=sum(move.e for move in run[a:b])))
            run.clear()

    position = None
    for item in items:
        if (isinstance(item, Move) and item.printing and position is not None and
                (not run or run[-1].f == item.f)):
            if not run:
                start = position
            run.append(item)
        else:
            flush()
            result.append(item)
        if isinstance(item, Move):
            position = item.xyz
    flush()
    return result


def main(argv=None):
    """Convert, recentre and report; exit non-zero instead of writing a bad file."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('input')
    parser.add_argument('output')
    parser.add_argument('--layers', help='Keep only layer N or layers A-B (0-based)')
    parser.add_argument('--simplify', type=float, default=0.02,
                        help='Douglas-Peucker tolerance in mm for depositing runs; 0 keeps '
                             'every source vertex [0.02]')
    parser.add_argument('--bed', nargs=2, type=float, default=(235.0, 235.0),
                        metavar=('X', 'Y'), help='Bed size in mm [235 235]')
    parser.add_argument('--margin', type=float, default=5.0,
                        help='Minimum distance from the bed edge in mm [5]')
    args = parser.parse_args(argv)

    body = read_body(args.input)
    starts = layer_starts(body)
    if not starts:
        raise ValueError('no layer entry moves found')
    first, last = parse_layers(args.layers, len(starts))
    end = starts[last + 1] if last + 1 < len(starts) else len(body)

    # Recentre on the deposited part of the whole file, so subsets keep their place.
    printed = np.array([item.xyz for item in body if isinstance(item, Move) and item.printing])
    shift = np.r_[np.asarray(args.bed) / 2 - (printed[:, :2].min(0) + printed[:, :2].max(0)) / 2,
                  0.0]

    items, markers = [], {index: number for number, index in enumerate(starts)}
    for index in range(starts[first], end):
        item = body[index]
        if index in markers:
            items.append(f';LAYER:{markers[index]}')
        if isinstance(item, Move):
            item = replace(item, xyz=tuple(np.asarray(item.xyz) + shift))
        items.append(item)
    source_moves = sum(isinstance(item, Move) for item in items)
    items = simplify(items, args.simplify)

    moves = [item for item in items if isinstance(item, Move)]
    xyz = np.array([move.xyz for move in moves])
    total_e = sum(move.e for move in moves if move.printing) + sum(
        max(0.0, float(E_ONLY.match(item)['e'])) for item in items
        if isinstance(item, str) and E_ONLY.match(item))
    with open(args.output, 'w') as target:
        target.write(HEADER)
        for item in items:
            target.write((item.line() if isinstance(item, Move) else item) + '\n')

    lo, hi = xyz[:, :2].min(0), xyz[:, :2].max(0)
    print(f'{args.input} -> {args.output}')
    print(f'layers {first}-{last} of {len(starts)}; moves {source_moves} -> {len(moves)} '
          f'(simplify {args.simplify:g} mm); positive E {total_e:.3f} mm')
    print(f'shift XY ({shift[0]:+.3f}, {shift[1]:+.3f}) mm; X {lo[0]:.2f}..{hi[0]:.2f}  '
          f'Y {lo[1]:.2f}..{hi[1]:.2f}  Z {xyz[:, 2].min():.3f}..{xyz[:, 2].max():.3f} mm')
    if (np.any(lo < args.margin) or np.any(hi > np.asarray(args.bed) - args.margin) or
            not np.all(np.isfinite(xyz))):
        raise ValueError(f'part does not fit the {args.bed[0]:g}x{args.bed[1]:g} mm bed '
                         f'with a {args.margin:g} mm margin')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError) as error:
        sys.exit(f'error: {error}')
