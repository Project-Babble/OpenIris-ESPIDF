import struct
import unittest

import numpy as np

import rice_decoder
import viewer


class RiceTest(unittest.TestCase):
    def test_partial_usb_read_and_padding(self):
        pixels = bytes(range(44))
        blocks = b"\xff" + pixels[:32] + b"\xff" + pixels[32:]
        frame = struct.pack("<4s4BHHI", b"GCF1", 2, 3, 0, 0, 44, 1, len(blocks)) + blocks
        packet = bytes([2, viewer.EOF]) + frame + b"\0"

        class Endpoint:
            parts = iter([packet[:64], packet[64:]])

            def read(self, *args, **kwargs):
                return next(self.parts)

        received = next(viewer.frames(Endpoint(), 0x83, 128))
        self.assertEqual(received, frame)
        np.testing.assert_array_equal(rice_decoder.decode(received), np.arange(44).reshape(1, 44))
        with self.assertRaises(ValueError):
            rice_decoder.decode(received[:-1])

    def test_zeros(self):
        frame = struct.pack("<4s4BHHI", b"GCF1", 2, 3, 0, 0, 32, 1, 5) + b"\0" + 4*b"\xff"
        np.testing.assert_array_equal(rice_decoder.decode(frame), np.zeros((1, 32)))


if __name__ == "__main__":
    unittest.main()
