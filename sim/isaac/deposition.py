"""Depositing toolpath of an AxisForge G-code file, for drawing already-printed layers.

Pure Python (no Isaac Sim), so it can be checked against AxisForge's own parser. Covers
what AxisForge executes for converted AtomSlicer jobs: absolute XYZ, relative or absolute E
(M83/M82, G92 E), G0/G1 moves and ;LAYER:n markers. A move deposits when it changes XYZ and
E increases; any other XYZ move ends the strand.
"""

import re

import numpy as np

LAYER = re.compile(r';\s*LAYER:\s*(-?\d+)', re.IGNORECASE)  # same pattern as AxisForge
WORD = re.compile(r'([A-Za-z])\s*([-+]?(?:\d+\.?\d*|\.\d+))')


def gcode_offset_mm(params):
    """AxisForge GCodeConfig.transform for a flat bed: DH base = G-code + offset (mm)."""
    offset = np.array([params['x_offset'], params['y_offset'], params['z_offset']], dtype=float)
    if params.get('origin_at_center', False):
        offset[:2] += np.asarray(params['bed_size_mm'], dtype=float) / 2
    return offset


def parse_layer_range(text):
    """'N' or 'A-B' (inclusive) -> (A, B)."""
    match = re.fullmatch(r'\s*(\d+)\s*(?:-\s*(\d+))?\s*', text or '')
    if not match:
        raise ValueError(f'layers must be N or A-B, got {text!r}')
    first = int(match[1])
    last = int(match[2]) if match[2] is not None else first
    if last < first:
        raise ValueError(f'layers {text!r}: end before start')
    return first, last


def read_deposition(path, layers=None):
    """Return [(layer, vertices)] with vertices an (n, 3) G-code array in mm, n >= 2.

    layers=(A, B) keeps moves inside ;LAYER:A .. ;LAYER:B; None keeps every layer.
    """
    position = np.zeros(3)
    e_position, relative_e = 0.0, False
    layer, strands, strand = None, [], None
    with open(path) as source:
        for number, raw in enumerate(source, 1):
            marker = LAYER.search(raw)
            if marker:
                layer, strand = int(marker[1]), None
            code = raw.split(';', 1)[0]
            words = {letter.upper(): float(value) for letter, value in WORD.findall(code)}
            g, m = words.get('G'), words.get('M')
            if g == 91:
                raise ValueError(f'{path}:{number}: relative XYZ (G91) is not supported')
            if m in (82, 83):
                relative_e = m == 83
            if g == 92 and 'E' in words:
                e_position = words['E']
            if g not in (0, 1):
                continue
            target = position.copy()
            for index, axis in enumerate('XYZ'):
                if axis in words:
                    target[index] = words[axis]
            delta_e = 0.0
            if 'E' in words:
                delta_e = words['E'] if relative_e else words['E'] - e_position
                e_position += delta_e
            if np.array_equal(target, position):
                continue  # E-only (prime, retract) or F-only: no geometry
            selected = layers is None or (layer is not None and layers[0] <= layer <= layers[1])
            if delta_e > 0 and selected:
                if strand is None:
                    strand = [position.copy()]
                    strands.append((layer, strand))
                strand.append(target.copy())
            else:
                strand = None
            position = target
    return [(number, np.asarray(vertices)) for number, vertices in strands]
