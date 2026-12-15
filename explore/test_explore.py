#!/usr/bin/env python3
"""Exploring, mapping and finding the racks. No simulator."""

import sys

import numpy as np
from scipy import ndimage

from explorer import CELL, KERNEL, Explorer, cheapest, nearest
from find_racks import find_faces, read_template, to_layout
from world import project_world, random_world

failed = 0


def case(name, ok):
    global failed
    failed += not ok
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}")


# Distances on an empty floor, and round a wall with one gap.
open_ = np.ones((40, 60), np.uint8)
even = np.ones((40, 60), np.float32)
dist, back = np.empty((40, 60), np.float32), np.empty((40, 60), np.int32)
KERNEL.distances(open_, even, 60, 40, CELL, 0, dist, back)
case("straight distance", abs(dist[0, 59] - 59 * CELL) < 1e-3)
open_[:, 30] = 0
KERNEL.distances(open_, even, 60, 40, CELL, 0, dist, back)
case("no way through a wall", dist[0, 59] < 0)
open_[39, 30] = 1
KERNEL.distances(open_, even, 60, 40, CELL, 0, dist, back)
case("round it by the gap", dist[0, 59] > 59 * CELL + 1)


def closest(flight):
    """Room to the nearest rack along a flight, as (least, median) metres."""
    room = ndimage.distance_transform_edt(flight.world.solid == 0) * CELL
    at = np.array(flight.track)
    d = room[(at[:, 1] / CELL).astype(int), (at[:, 0] / CELL).astype(int)]
    return d.min(), np.median(d)


template = read_template()
real = project_world()
for seed, rule in ((0, nearest), (1, nearest), (2, cheapest)):
    flight = Explorer(real, np.random.default_rng(seed))
    hit_something = False
    while not flight.done:
        flight.go(rule(flight))
        hit_something |= bool(real.solid[int(flight.y / CELL),
                                         int(flight.x / CELL)])
    layout = to_layout(find_faces(flight), template)
    found = [f["face_x"] for f in layout["aisle_faces"]]
    true = [f["face_x"] for f in template["aisle_faces"]]
    case(f"flight {seed}: all 8 shelf faces, within 4 cm",
         len(found) == 8 and np.allclose(sorted(found), sorted(true),
                                         atol=0.04))
    case(f"flight {seed}: rack ends within 0.3 m",
         abs(layout["y_south"] - template["y_south"]) < 0.3
         and abs(layout["y_north"] - template["y_north"]) < 0.3)
    case(f"flight {seed}: never inside a rack", not hit_something)
    least, usual = closest(flight)
    case(f"flight {seed}: keeps {least:.2f} m from the racks", least >= 0.15)

lost = 0
for seed in range(6):
    world = random_world(np.random.default_rng(seed))
    flight = Explorer(world, np.random.default_rng(seed))
    while not flight.done:
        flight.go(nearest(flight))
    faces = find_faces(flight)
    lost += sum(not any(f["side"] == s and abs(f["x"] - x) < 0.05
                        for f in faces) for x, _, _, s in world.faces)
case("no shelf face lost in six other warehouses", lost == 0)

print("  all passed" if not failed else f"  {failed} FAILED")
sys.exit(bool(failed))
