"""
How the QR readers compare in flight: what each read and how long it took.

    python3 planner/reader_report.py ~/bitirme/ucuslar nsga-ii_vary \
        nsga-ii_okuyucu_zbar nsga-ii_okuyucu_opencv_aruco nsga-ii_okuyucu_opencv

Each folder holds flights 1..N of one reader over the same route and seeds.
Read from navigation_report.json: the codes decoded, the median decode time of
the high resolution camera while passing the aisles, and simulated time over
wall time between its frames, so that a reader flown on a slower or faster
simulator can be seen.
"""

import glob
import json
import os
import statistics
import sys


def main():
    root = os.path.expanduser(sys.argv[1])
    print(f"{'flights':30}{'n':>3}{'codes':>11}{'decode ms':>12}{'sim/wall':>10}")
    for name in sys.argv[2:]:
        codes, decode, rate = [], [], []
        for path in sorted(glob.glob(os.path.join(root, name, "[0-9]*",
                                                  "navigation_report.json"))):
            report = json.load(open(path, encoding="utf-8"))
            for key, v in report["frame_timing"].items():
                if ("before" in key or "hires" not in key
                        or not isinstance(v.get("decode_ms"), dict)):
                    continue
                decode.append(v["decode_ms"]["median"])
                rate.append(v["stamp_gap_ms"]["median"]
                            / v["arrival_gap_ms"]["median"])
            log = os.path.join(os.path.dirname(path), "scan.log")
            with open(log, encoding="utf-8", errors="replace") as handle:
                found = [line for line in handle if "Codes decoded" in line]
            codes.append(int(found[-1].split(":")[1]) if found else None)
        read = [c for c in codes if c is not None]
        print(f"{name:30}{len(codes):3d}{min(read):6d}-{max(read):<4d}"
              f"{statistics.median(decode):12.0f}{statistics.median(rate):10.2f}")


if __name__ == "__main__":
    main()
