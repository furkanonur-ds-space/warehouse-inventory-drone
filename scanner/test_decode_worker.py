#!/usr/bin/env python3
"""The decoders in a child process: same answers, and a crash is survived."""

import os
import signal
import sys
import time

import cv2
import numpy as np

from decode_worker import PLAIN, WECHAT, DecoderProcess, IsolatedDecoder

failed = 0


def case(name, ok):
    global failed
    failed += not ok
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}")


def frame(texts, side=110):
    """A grey 1024x768 frame with one code per text across it."""
    image = np.full((768, 1024, 3), 170, np.uint8)
    for k, text in enumerate(texts):
        code = cv2.QRCodeEncoder.create().encode(text)
        code = cv2.resize(code, (side, side), interpolation=cv2.INTER_NEAREST)
        x = 60 + k * 320
        image[290:310 + side, x - 10:x + side + 10] = 255
        image[300:300 + side, x:x + side] = code[..., None]
    return image


process = DecoderProcess("test")
isolated = IsolatedDecoder(process, WECHAT)
plain = IsolatedDecoder(process, PLAIN)
direct = cv2.wechat_qrcode_WeChatQRCode()

same = read = 0
for k in range(12):
    image = frame([f"WH1|A|{k:02d}|1|SKU{1000 + k}"])
    a, b = isolated.detectAndDecode(image), direct.detectAndDecode(image)
    read += len(b[0])
    same += (list(a[0]) == list(b[0])
             and all(np.allclose(p, q) for p, q in zip(a[1], b[1])))
case(f"same values and corners as in one process ({read} codes)",
     same == 12 and read >= 10)
case("an empty frame gives nothing",
     len(isolated.detectAndDecode(np.full((768, 1024, 3), 170, np.uint8))[0])
     == 0)
image = cv2.cvtColor(frame(["plain"], 200), cv2.COLOR_BGR2GRAY)
case("the second decoder too", plain.detectAndDecode(image)[0]
     == cv2.QRCodeDetector().detectAndDecode(image)[0])

image = frame(["WH1|B|01|2|SKU1"])
want = list(direct.detectAndDecode(image)[0])
time.sleep(6)                     # a flight gives the spare minutes to load
os.kill(process.child.pid, signal.SIGABRT)
start = time.perf_counter()
got = list(isolated.detectAndDecode(image)[0])
took = time.perf_counter() - start
case(f"killed, and the same frame still read by the spare ({took:.2f} s)",
     got == want and len(want) == 1 and took < 0.5)
case("the restart is counted", process.restarts == 1)

start = time.perf_counter()
for _ in range(30):
    isolated.detectAndDecode(image)
child = time.perf_counter() - start
start = time.perf_counter()
for _ in range(30):
    direct.detectAndDecode(image)
here = time.perf_counter() - start
case(f"costs little more: {1000 * child / 30:.1f} ms a frame, "
     f"{1000 * here / 30:.1f} in one process", child < here + 30 * 0.015)

children = [process.child, process.spare]
process.close()
case("nothing left running", all(c.poll() is not None for c in children))

print("  all passed" if not failed else f"  {failed} FAILED")
sys.exit(bool(failed))
