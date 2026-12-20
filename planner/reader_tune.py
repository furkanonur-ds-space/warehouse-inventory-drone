"""
Which settings suit each QR reader, on frames recorded in one flight.

    python3 planner/reader_tune.py FRAMES OUT.json [--jobs 4] [--every 1]
                                   [--only SETTINGS.json] [--load 1.0]

FRAMES is what RECORD_FRAMES wrote. Every reader reads the same frames through
the scanner's own preparation (scale, strips, second pass) for each setting.
Only the warehouse's own labels count; anything else read is listed as wrong.

"labels" is what a setting reads when it may look at every frame. In flight a
slow reader loses frames, so the flight's queue is replayed as well: per
camera, frames arrive at the times they were taken stretched by --wall (wall
time over simulated time, 2.1 in the reader flights), each takes its measured
time times --load (how much slower the decoder is in flight than here), two
wait and the oldest is dropped. "kept" is the labels that survive that. Times
are only right with --jobs 1.

The frames must come from a flight that is not used for the comparison itself,
or the settings would be chosen on the flights they are judged by.
"""

import argparse
import concurrent.futures
import glob
import json
import os
import statistics
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TRUTH = os.path.join(HERE, os.pardir, "warehouse", "ground_truth.json")
DEFAULT = {"QR_MAX_PX": "4.0", "QR_MIN_PX": "0", "QR_STRIPS": "0",
           "QR_OPTION": ""}
SCALES = [("4.0", "0"), ("4.0", "3"), ("4.0", "4"), ("6", "4"), ("0", "0"),
          ("0", "4")]
OPTIONS = {"wechat": ["factor=0.5", "factor=1"], "zbar": [],
           "zxing": ["binarizer=GlobalHistogram"],
           "opencv": ["eps=0.1", "eps=0.3"],
           "opencv_aruco": ["pyramid=2", "pyramid=3"]}


def grid():
    for reader, options in OPTIONS.items():
        for most, least in SCALES:
            for strips in ("0", "1", "2"):
                yield {"QR_READER": reader, "QR_MAX_PX": most,
                       "QR_MIN_PX": least, "QR_STRIPS": strips,
                       "QR_OPTION": ""}
        for option in options:
            for least in ("0", "4"):
                yield {"QR_READER": reader, "QR_MAX_PX": "4.0",
                       "QR_MIN_PX": least, "QR_STRIPS": "0",
                       "QR_OPTION": option}


def survivors(rows, wall, load, depth=2):
    """The rows a decoder thread would have got to, as in CameraDecoder."""
    kept, free, queue = [], 0.0, []

    def work(until):
        nonlocal free
        while queue and max(free, queue[0][0]) < until:
            at, row = queue.pop(0)
            free = max(free, at) + row["ms"] * load / 1e3
            kept.append(row)

    for row in rows:
        at = row["at"] * wall
        work(at)
        if len(queue) == depth:
            queue.pop(0)
        queue.append((at, row))
    work(float("inf"))
    return kept


def summary(rows, truth, wall, load):
    every_row = [r for camera in rows.values() for r in camera]
    count = {}
    for row in every_row:
        for value in row["read"]:
            count[value] = count.get(value, 0) + 1

    def labels(some):
        return {v for r in some for v in r["read"]} & truth

    def replay(speed):
        return [r for camera in rows.values()
                for r in survivors(camera, speed, load)]

    flown, real = replay(wall), replay(1.0)
    cells = {}
    for camera, some in rows.items():
        for row in some:
            cells.setdefault(f"{camera} {row['depth']:.2f} m",
                             []).append(row["ms"])
    return {"frames": len(every_row), "labels": len(labels(every_row)),
            "kept": len(labels(flown)), "kept_frames": len(flown),
            "kept_readings": sum(len(r["read"]) for r in flown),
            "kept_real_time": len(labels(real)),
            "once": sum(n == 1 for v, n in count.items() if v in truth),
            "wrong": sorted(set(count) - truth),
            "ms_mean": round(statistics.mean(r["ms"] for r in every_row), 1),
            "ms_cells": {k: round(statistics.median(v), 1)
                         for k, v in sorted(cells.items())}}


def one(folder, every, wall, load):
    """Child: read the frames with the settings in the environment."""
    sys.path.insert(0, os.path.join(HERE, os.pardir, "scanner"))
    import time
    import cv2
    import scanner
    cv2.setNumThreads(1)
    cams = {cam.name: cam for cam in (scanner.HIRES, scanner.REAR)}
    for cam in cams.values():
        cam.process.start()
    truth = {c["payload"] for c in json.load(open(TRUTH, encoding="utf-8"))[
        "codes"] if c["type"] == "box_qr"}
    rows = {name: [] for name in cams}
    paths = sorted(glob.glob(os.path.join(folder, "camera_*.png")))[::every]
    if not paths:
        sys.exit(f"no frames in {folder}")
    for path in paths:
        name, _, depth, at = os.path.basename(path)[:-4].rsplit("_", 3)
        cam, depth = cams[name], float(depth)
        cam.depth = depth
        bgr = cv2.imread(path)
        started = time.perf_counter()
        scale = scanner.decode_scale(depth, cam.hfov_deg, bgr.shape[1])
        if scale != 1.0:
            bgr = cv2.resize(bgr, None, fx=scale, fy=scale,
                             interpolation=cv2.INTER_AREA if scale < 1.0
                             else cv2.INTER_CUBIC)
        hits = scanner.decode_qr(bgr, cam)
        rows[name].append({"at": float(at), "depth": depth,
                           "ms": (time.perf_counter() - started) * 1e3,
                           "read": [hit[0] for hit in hits]})
    for cam in cams.values():
        cam.process.close()
    print("RESULT " + json.dumps(summary(rows, truth, wall, load)))
    sys.stdout.flush()
    os._exit(0)


def run(settings, folder, every, wall, load):
    out = subprocess.run(
        [sys.executable, os.path.abspath(__file__), folder, "-", "--one",
         "--every", str(every), "--wall", str(wall), "--load", str(load)], env={**os.environ, **settings},
        capture_output=True, text=True)
    for line in out.stdout.splitlines():
        if line.startswith("RESULT "):
            return {**settings, **json.loads(line[7:])}
    return {**settings, "error": out.stderr[-400:]}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("frames")
    parser.add_argument("out")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--every", type=int, default=1)
    parser.add_argument("--wall", type=float, default=2.1)
    parser.add_argument("--load", type=float, default=1.0)
    parser.add_argument("--only", help="JSON file with a list of settings")
    parser.add_argument("--one", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.one:
        one(args.frames, args.every, args.wall, args.load)
    todo = json.load(open(args.only)) if args.only else list(grid())
    done = []
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        for row in pool.map(lambda s: run(s, args.frames, args.every, args.wall, args.load), todo):
            done.append(row)
            print(row["QR_READER"], row["QR_MAX_PX"], row["QR_MIN_PX"],
                  row["QR_STRIPS"], row["QR_OPTION"] or "-",
                  row.get("labels"), row.get("kept"),
                  row.get("kept_readings"), row.get("kept_real_time"),
                  row.get("ms_mean"), len(row.get("wrong", [])),
                  row.get("error", ""), flush=True)
            with open(args.out, "w", encoding="utf-8") as handle:
                json.dump(done, handle, indent=1)


if __name__ == "__main__":
    main()
