"""Native GCF1 Rice decoder for the Babo viewer."""
import ctypes as ct
from functools import lru_cache
from pathlib import Path
import struct
import sys

import numpy as np


class DecoderUnavailable(RuntimeError):
    pass


class Params(ct.Structure):
    _fields_ = [("width", ct.c_uint16), ("height", ct.c_uint16),
                ("codec", ct.c_int), ("predictor", ct.c_int),
                ("shift", ct.c_uint8), ("window_bits", ct.c_uint8)]


@lru_cache(maxsize=1)
def native_decoder():
    name = {"darwin": "libgraycodec.dylib", "win32": "graycodec.dll"}.get(sys.platform, "libgraycodec.so")
    path = Path(__file__).resolve().parent / "build" / name
    try:
        lib = ct.CDLL(str(path))
    except OSError as error:
        raise DecoderUnavailable("build the Rice decoder with cmake -S tools/viewer -B tools/viewer/build "
                           "and cmake --build tools/viewer/build --config Release") from error
    fn = lib.gray_decode
    fn.argtypes = [ct.POINTER(Params), ct.c_char_p, ct.c_size_t, ct.c_void_p, ct.c_size_t]
    fn.restype = ct.c_int
    return fn


def decode(frame):
    if len(frame) < 16:
        raise ValueError("short GCF1 header")
    magic, codec, predictor, shift, window, w, h, length = struct.unpack_from("<4s4BHHI", frame)
    if (magic != b"GCF1" or codec != 2 or predictor > 3 or shift > 2 or window or
            not 0 < w*h <= 1024*1024 or length != len(frame) - 16):
        raise ValueError("invalid GCF1 Rice header")
    pixels = np.empty((h, w), dtype=np.uint8)
    params = Params(w, h, codec, predictor, shift, window)
    if not native_decoder()(ct.byref(params), frame, len(frame), pixels.ctypes.data, pixels.size):
        raise ValueError("invalid Rice payload")
    return pixels
