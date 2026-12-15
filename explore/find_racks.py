"""
From what the range sensor touched to a layout the scanner can fly.

A shelf face is a long straight line of returns at one x, seen from one side.
The racks are taken to be straight and parallel to y, which is how the
warehouse is described to the vehicle; everything else about them is measured.
"""

import json
import os

import numpy as np

from world import CELL, HERE

MIN_FACE_M = 2.0                 # shorter lines are posts, ends and noise
BIN = 0.02
REACH = 0.04                     # returns this far from a peak belong to it
Y_BIN = 0.10
EDGE_M = 0.15                    # lines this near the area's edge are its edge
MAX_AISLE_M = 4.0
WIDTH_ERROR_M = 0.03
RUN_OUT_M = 0.9                  # the vehicle clears the racks by this much


def find_faces(explorer):
    """Shelf faces as dicts of x, y_low, y_high and side, sorted by x."""
    hits = np.vstack(explorer.hits)
    ox, oy = explorer.world.origin
    width, height = explorer.w * CELL, explorer.h * CELL
    hits = hits[(hits[:, 0] > EDGE_M) & (hits[:, 0] < width - EDGE_M)
                & (hits[:, 1] > EDGE_M) & (hits[:, 1] < height - EDGE_M)]
    faces = []
    for side in (-1, 1):
        # A face looking towards smaller x is hit by rays going to larger x.
        # Grazing rays say little about x, so they are left out.
        mine = hits[hits[:, 2] * side < -0.3]
        while len(mine):
            # The x with the longest line of returns, not the most returns: an
            # aisle flown twice has many hits and is no longer for it.
            xb = (mine[:, 0] / BIN).astype(int)
            yb = (mine[:, 1] / Y_BIN).astype(int)
            pairs = np.unique(np.column_stack([xb, yb]), axis=0)
            spans = np.bincount(pairs[:, 0])
            peak = (np.argmax(spans) + 0.5) * BIN
            near = np.abs(mine[:, 0] - peak) <= REACH
            line = mine[near]
            length = len(np.unique((line[:, 1] / Y_BIN).astype(int))) * Y_BIN
            if length < MIN_FACE_M:
                break
            low, high = np.percentile(line[:, 1], [0.5, 99.5])
            faces.append({"x": float(np.median(line[:, 0]) + ox),
                          "y_low": float(low + oy), "y_high": float(high + oy),
                          "side": side})
            mine = mine[np.abs(mine[:, 0] - peak) > 3 * REACH]
    return sorted(faces, key=lambda f: (f["x"], f["side"]))


def to_layout(faces, template):
    """
    A layout.json for the faces found. The vehicle, its cameras, the shelf
    levels and the floor markers come from the template, being known before the
    flight; the racks come from the faces alone.
    """
    layout = {k: v for k, v in template.items()
              if k not in ("aisle_faces", "aisles", "y_south", "y_north")}
    layout["_comment"] = ["Written by explore/find_racks.py from a flight "
                          "that had no map."]
    aisles, out = [], []
    for left, right in zip(faces[:-1], faces[1:]):
        # An aisle lies between a face looking right and the next looking left.
        width = right["x"] - left["x"]
        # An aisle measured a little wider than the two cameras reach together
        # is one at their limit, seen through the sensor's own error. Taken at
        # its word it would cost two passes instead of one.
        reach = layout["hires_max_standoff"] + layout["rear_max_standoff"]
        if 0 < width - reach <= WIDTH_ERROR_M:
            extra = (width - reach) / 2 + 0.0005
            left, right = ({**left, "x": left["x"] + extra},
                           {**right, "x": right["x"] - extra})
            width = right["x"] - left["x"]
        if left["side"] != 1 or right["side"] != -1 or width > MAX_AISLE_M:
            continue
        number = len(aisles) + 1
        aisles.append({"id": number, "centre_x": round(
            (left["x"] + right["x"]) / 2, 3), "width": round(width, 3)})
        for face in (left, right):
            out.append({"name": chr(ord("A") + len(out)),
                        "face_x": round(face["x"], 3),
                        "yaw_deg": -90 if face["side"] > 0 else 90,
                        "aisle": number})
    layout["aisles"], layout["aisle_faces"] = aisles, out
    layout["y_south"] = round(min(f["y_low"] for f in faces) - RUN_OUT_M, 2)
    layout["y_north"] = round(max(f["y_high"] for f in faces) + RUN_OUT_M, 2)
    return layout


def read_template():
    """The hand-written layout, with its relative paths made absolute."""
    folder = os.path.normpath(os.path.join(HERE, os.pardir, "scanner"))
    with open(os.path.join(folder, "layout.json"), encoding="utf-8") as handle:
        template = json.load(handle)
    for key in ("marker_map", "output", "navigation_report"):
        template[key] = os.path.normpath(os.path.join(folder, template[key]))
    return template
