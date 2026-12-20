"""
The QR decoders, in a process of their own.

OpenCV's WeChat decoder now and then writes where it should not. The scanner
then dies some time later, somewhere unrelated: on 13 December 2026 two flights
in a row ended with "corrupted double-linked list", one core dump showing the
interpreter growing a list and the other gRPC freeing a buffer. About one
flight in nine had ended that way since August.

The fault is inside the library, so it cannot be fixed here, but it can be
kept away from the flight. Each camera's decoders run in a child process with
a memory of its own, with a second child already loaded and waiting. When the
first dies the second takes over and the frame is tried once more. Starting one
from nothing takes seconds on a loaded machine, and a label in the narrowest
aisle is in view for 0.15 s.

IsolatedDecoder stands where the two cv2 objects stood: detectAndDecode() takes
the same image and returns the same values and corners.
"""

import mmap
import os
import pickle
import struct
import subprocess
import sys
import threading

import numpy as np

WECHAT, PLAIN = 0, 1
# Other QR readers, for comparing them (QR_READER in scanner.py). Each answers
# in WeChat's shape, a list of values and a list of corner arrays, so the strip
# search and the filing behind it stay the same whichever reader finds codes.
OPENCV, OPENCV_ARUCO, ZBAR, ZXING = 2, 3, 4, 5
MULTI = (WECHAT, OPENCV, OPENCV_ARUCO, ZBAR, ZXING)
MAX_BYTES = 1280 * 800 * 3 * 4    # the largest frame; the fallback upscales
_HEADER = struct.Struct("<4i")    # which decoder, height, width, channels
_SIZE = struct.Struct("<i")


def _read(stream, count):
    data = b""
    while len(data) < count:
        part = stream.read(count - len(data))
        if not part:
            raise EOFError
        data += part
    return data


OPTION_NAMES = {WECHAT: "factor", OPENCV: "eps", OPENCV_ARUCO: "pyramid",
                ZXING: "binarizer"}


def reader_option(which, text):
    """
    One setting of a reader's own, from QR_OPTION, as (name, value).

    wechat        factor=F       size the frame is searched at, 0 to 1
    opencv        eps=E          tolerance of the finder pattern search
    opencv_aruco  pyramid=N      smallest module in the search pyramid, px
    zxing         binarizer=B    LocalAverage (its default), GlobalHistogram
                                 or FixedThreshold
    """
    if not text:
        return "", None
    key, _, value = text.partition("=")
    if key != OPTION_NAMES.get(which):
        raise ValueError(f"{key} is not a setting of this reader")
    if key == "binarizer":
        if value not in ("LocalAverage", "GlobalHistogram", "FixedThreshold"):
            raise ValueError(f"no binarizer {value}")
        return key, value
    return key, float(value)


class DecoderProcess:
    """One child, with both decoders in it. Used by one camera's thread."""

    def __init__(self, name):
        self.name = name
        self.restarts = 0
        self.child = self.spare = None
        self.memory = None
        self.lock = threading.Lock()

    def _start(self):
        if self.memory is None:
            # Memory without a name: it goes when the last process holding it
            # goes, however that one ended.
            self.handle = os.memfd_create("qr_frame")
            os.ftruncate(self.handle, MAX_BYTES)
            self.memory = mmap.mmap(self.handle, MAX_BYTES)
        self.child = self.spare or self._launch()
        self.spare = self._launch()

    def _launch(self):
        return subprocess.Popen(
            [sys.executable, "-u", os.path.abspath(__file__),
             str(self.handle)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            pass_fds=(self.handle,))

    def start(self):
        """Load the children now rather than on the first frame."""
        with self.lock:
            if self.child is None:
                self._start()

    def ask(self, which, image):
        """What the decoder returned, or None if it died twice on this image."""
        image = np.ascontiguousarray(image)
        if image.nbytes > MAX_BYTES:
            return None
        channels = 1 if image.ndim == 2 else image.shape[2]
        with self.lock:
            for _ in range(2):
                if self.child is None:
                    self._start()
                np.ndarray(image.shape, np.uint8, self.memory)[...] = image
                try:
                    self.child.stdin.write(_HEADER.pack(
                        which, image.shape[0], image.shape[1], channels))
                    self.child.stdin.flush()
                    size, = _SIZE.unpack(_read(self.child.stdout, _SIZE.size))
                    return pickle.loads(_read(self.child.stdout, size))
                except (EOFError, OSError):
                    status = self.child.wait()
                    self.child = None
                    self.restarts += 1
                    print(f"[WARN] {self.name}: the QR decoder died "
                          f"({status}) and was started again, "
                          f"{self.restarts} so far")
        return None

    def close(self):
        with self.lock:
            for child in (self.child, self.spare):
                if child is None:
                    continue
                child.stdin.close()
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
            self.child = self.spare = None
            if self.memory is not None:
                self.memory.close()
                os.close(self.handle)
                self.memory = None


class IsolatedDecoder:
    """One of the two decoders of a DecoderProcess, called like the cv2 one."""

    def __init__(self, process, which):
        self.process, self.which = process, which

    def detectAndDecode(self, image):
        answer = self.process.ask(self.which, image)
        if answer is None:
            return ((), ()) if self.which in MULTI else ("", None, None)
        return answer


def serve(handle):
    import cv2
    import ctypes
    cv2.setNumThreads(1)
    # No core dump. Under WSL one is half a gigabyte on the Windows disk and
    # holds the dying process up for seconds. 4 is PR_SET_DUMPABLE.
    ctypes.CDLL(None).prctl(4, 0, 0, 0, 0)
    memory = mmap.mmap(handle, MAX_BYTES, prot=mmap.PROT_READ)
    wechat, plain = cv2.wechat_qrcode_WeChatQRCode(), cv2.QRCodeDetector()
    multi = {OPENCV: cv2.QRCodeDetector(), OPENCV_ARUCO: cv2.QRCodeDetectorAruco()}
    # The reader was checked against its option in scanner.py.
    text = os.environ.get("QR_OPTION", "")
    key, setting = next((reader_option(w, text) for w in MULTI
                         if OPTION_NAMES.get(w) == text.partition("=")[0]),
                        ("", None))
    if key == "factor":
        wechat.setScaleFactor(setting)
    elif key == "pyramid":
        params = cv2.QRCodeDetectorAruco.Params()
        params.minModuleSizeInPyramid = setting
        multi[OPENCV_ARUCO] = cv2.QRCodeDetectorAruco(params)
    elif key == "eps":
        multi[OPENCV].setEpsX(setting)
        multi[OPENCV].setEpsY(setting)
    zbar = zxing = None
    source, sink = sys.stdin.buffer, sys.stdout.buffer
    while True:
        try:
            which, height, width, channels = _HEADER.unpack(
                _read(source, _HEADER.size))
        except EOFError:
            return
        shape = (height, width) if channels == 1 else (height, width, channels)
        image = np.ndarray(shape, np.uint8, memory).copy()
        try:
            if which == WECHAT:
                values, quads = wechat.detectAndDecode(image)
                answer = (list(values), [np.array(q) for q in quads])
            elif which in multi:
                ok, values, quads, _ = multi[which].detectAndDecodeMulti(image)
                if not ok or quads is None:
                    answer = ([], [])
                else:
                    answer = (list(values), [np.array(q) for q in quads])
            elif which == ZBAR:
                if zbar is None:
                    from pyzbar import pyzbar as zbar
                # zbar reads only the first channel of a colour image, which
                # in BGR is blue: give it grey, as the OpenCV readers see.
                if image.ndim == 3:
                    image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
                try:
                    found = zbar.decode(image,
                                        symbols=[zbar.ZBarSymbol.QRCODE])
                except Exception:  # a pyzbar error must not end the worker
                    found = []
                answer = ([s.data.decode("utf-8", "replace") for s in found],
                          [np.array([(p.x, p.y) for p in s.polygon], float)
                           for s in found])
            elif which == ZXING:
                if zxing is None:
                    import zxingcpp as zxing
                    extra = ({"binarizer": getattr(zxing.Binarizer, setting)}
                             if key == "binarizer" else {})
                try:
                    found = zxing.read_barcodes(
                        image, formats=zxing.BarcodeFormat.QRCode, **extra)
                except Exception:  # an error of its own must not end the worker
                    found = []
                corners = ("top_left", "top_right", "bottom_right",
                           "bottom_left")
                answer = ([f.text for f in found],
                          [np.array([(getattr(f.position, c).x,
                                      getattr(f.position, c).y)
                                     for c in corners], float)
                           for f in found])
            else:
                value, quad, _ = plain.detectAndDecode(image)
                answer = (value, quad, None)
        except cv2.error:
            answer = None
        data = pickle.dumps(answer)
        sink.write(_SIZE.pack(len(data)) + data)
        sink.flush()


if __name__ == "__main__":
    serve(int(sys.argv[1]))
