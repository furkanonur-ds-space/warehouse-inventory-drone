"""
Write a copy of scanner/layout.json with the spawn point moved a little.

    python3 scripts/vary_layout.py SEED OUT.json [--shift 0.2] [--turn 10]
                                   [--base LAYOUT]

Repeated flights of one route were the same flight five times: the same pad,
the same heading, the same simulator. Their spread then says nothing about how
the result holds up. Each repeat now starts from a spawn point moved by up to
SHIFT metres in x and y and turned by up to TURN degrees, drawn from SEED, so
the repeats differ the way a vehicle set down by hand differs, and no more.

The scanner and the simulator both read the copy (WAREHOUSE_LAYOUT), so the
scanner knows where it was put. Paths in the layout are made absolute, since
they are relative to the layout file and the copy lives elsewhere. The shift
and turn are also written to OUT's folder as vary.json. --base starts from
another layout, such as the one an exploration wrote (a flight with no map).
"""

import argparse
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
LAYOUT = os.path.join(HERE, os.pardir, "scanner", "layout.json")
PATH_KEYS = ("marker_map", "output", "navigation_report")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("seed", type=int)
    parser.add_argument("out")
    parser.add_argument("--shift", type=float, default=0.2)
    parser.add_argument("--turn", type=float, default=10.0)
    parser.add_argument("--base", default=LAYOUT)
    args = parser.parse_args()

    with open(args.base, encoding="utf-8") as handle:
        layout = json.load(handle)
    base = os.path.dirname(os.path.abspath(args.base))
    for key in PATH_KEYS:
        layout[key] = os.path.normpath(os.path.join(base, layout[key]))

    rng = np.random.default_rng(args.seed)
    dx, dy = rng.uniform(-args.shift, args.shift, 2)
    turn = rng.uniform(-args.turn, args.turn)
    vary = {"seed": args.seed, "dx": round(float(dx), 3),
            "dy": round(float(dy), 3), "yaw_deg": round(float(turn), 1),
            "spawn_x": layout["spawn_x"], "spawn_y": layout["spawn_y"],
            "base": os.path.abspath(args.base)}
    layout["spawn_x"] = round(layout["spawn_x"] + dx, 3)
    layout["spawn_y"] = round(layout["spawn_y"] + dy, 3)
    layout["spawn_yaw_deg"] = vary["yaw_deg"]

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as handle:
        json.dump(layout, handle, indent=1)
    with open(os.path.join(os.path.dirname(os.path.abspath(args.out)),
                           "vary.json"), "w", encoding="utf-8") as handle:
        json.dump(vary, handle, indent=1)
    print(f"spawn moved {vary['dx']:+.3f} {vary['dy']:+.3f} m, "
          f"turned {vary['yaw_deg']:+.1f} deg (seed {args.seed})")


if __name__ == "__main__":
    main()
