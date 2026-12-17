"""
Warehouses seen from above, for learning to explore one without a map.

Gazebo is far too slow to train in, so this keeps only what exploring needs:
racks as solid rectangles at flight height, and the forward range sensor as a
fan of rays. `random_world` makes a different warehouse every time;
`project_world` is the one the project flies, read from layout.json and only
ever used to test.

What the vehicle is told beforehand is the area to take stock of, a rectangle.
Not where the racks are, how many there are or how wide the aisles are.
"""

import json
import os
from dataclasses import dataclass, field

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CELL = 0.05
RACK_DEPTH = 1.10
MARGIN = 2.4            # free floor around the racks, inside the given area


@dataclass
class World:
    """Solid cells, plus the shelf faces as (x, y_low, y_high, side)."""
    solid: np.ndarray
    origin: tuple                   # world x, y of the grid's corner
    start: tuple                    # world x, y of take-off
    faces: list = field(default_factory=list)
    # The rack blocks as build() was given them, and the y they run over: what
    # a three dimensional world (bullet_fly.py) is built from.
    rows: list = field(default_factory=list)
    span: tuple = (0.0, 0.0)

    def to_grid(self, x, y):
        return x - self.origin[0], y - self.origin[1]


def build(rows, y_low, y_high, start):
    """
    rows: (x_left, x_right, [faces]) per rack block, a face being -1 for the
    side looking towards smaller x and +1 for the other.
    """
    x0 = min(r[0] for r in rows) - MARGIN
    x1 = max(r[1] for r in rows) + MARGIN
    y0, y1 = y_low - MARGIN, y_high + MARGIN
    solid = np.zeros((round((y1 - y0) / CELL), round((x1 - x0) / CELL)),
                     np.uint8)
    solid[[0, -1], :] = 1
    solid[:, [0, -1]] = 1
    faces = []
    b, t = round((y_low - y0) / CELL), round((y_high - y0) / CELL)
    for left, right, sides in rows:
        a, c = round((left - x0) / CELL), round((right - x0) / CELL)
        solid[b:t, a:c] = 1
        for side in sides:
            faces.append((left if side < 0 else right, y_low, y_high, side))
    return World(solid, (x0, y0), start, faces, list(rows), (y_low, y_high))


def random_world(rng):
    """Two outer rows and one to four islands, aisles 0.5 to 2.6 m wide."""
    islands = int(rng.integers(1, 5))
    widths = rng.uniform(0.5, 2.6, islands + 1)
    length = rng.uniform(8, 20)
    x, rows = RACK_DEPTH, [(0.0, RACK_DEPTH, [1])]
    for k, width in enumerate(widths):
        x += float(np.round(width / CELL) * CELL)
        last = k == len(widths) - 1
        deep = RACK_DEPTH * (1 if last else 2)
        rows.append((x, x + deep, [-1] if last else [-1, 1]))
        x += deep
    total = x
    # Take-off somewhere on the free floor at one end of the racks.
    start = (float(rng.uniform(0.5, total - 0.5)),
             float(rng.choice([-1.2, length + 1.2])))
    return build(rows, 0.0, length, start)


def project_world():
    with open(os.path.join(HERE, os.pardir, "scanner", "layout.json"),
              encoding="utf-8") as handle:
        layout = json.load(handle)
    xs = sorted((f["face_x"], -1 if f["yaw_deg"] > 0 else 1)
                for f in layout["aisle_faces"])
    rows, k = [], 0
    while k < len(xs):
        x, side = xs[k]
        if side > 0:                          # an outer row on the left
            rows.append((x - RACK_DEPTH, x, [1]))
            k += 1
        elif k + 1 < len(xs) and xs[k + 1][1] > 0:
            rows.append((x, xs[k + 1][0], [-1, 1]))
            k += 2
        else:
            rows.append((x, x + RACK_DEPTH, [-1]))
            k += 1
    return build(rows, -8.1, 8.1, (layout["spawn_x"], layout["spawn_y"]))
