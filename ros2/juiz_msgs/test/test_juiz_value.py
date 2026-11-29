"""Tests of juiz_value without ROS 2: python3 -m pytest ros2/juiz_msgs/test (or python3 ros2/juiz_msgs/test/test_juiz_value.py)."""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import juiz_value  # noqa: E402

# {"x": 1.5, "n": -3, "big": 2**40, "s": "hi", "ok": true, "none": null, "list": [1, 2]} in MessagePack
# (the same bytes are in test_value.cpp)
SAMPLE = bytes.fromhex(
    "87a178cb3ff8000000000000a16efda3626967cf0000010000000000a173a26869a26f6bc3a46e6f6e65c0a46c697374920102"
)


class TestJuizValue(unittest.TestCase):
    def test_decode_sample(self):
        self.assertEqual(
            juiz_value.decode(SAMPLE),
            {"x": 1.5, "n": -3, "big": 2**40, "s": "hi", "ok": True, "none": None, "list": [1, 2]},
        )

    def test_round_trip(self):
        values = [
            None, True, False, 0, 127, 128, 255, 256, 65535, 65536, 2**32, 2**64 - 1, -1, -32, -33, -(2**63),
            0.5, -1.25e300, "", "a" * 31, "b" * 32, "c" * 300, "日本語", b"\x00\x01", [], list(range(20)),
            {}, {str(i): i for i in range(20)}, {"nested": {"a": [1, {"b": None}]}},
        ]
        for v in values:
            self.assertEqual(juiz_value.decode_msgpack(juiz_value.encode_msgpack(v)), v, v)

    def test_non_finite_floats_are_strings(self):
        self.assertEqual(juiz_value.decode(juiz_value.encode_msgpack([math.nan, math.inf, -math.inf])),
                         ["NaN", "Infinity", "-Infinity"])

    def test_json_and_messages(self):
        class Msg:
            encoding = "json"
            data = b'{"c": [1, "x"]}'

        self.assertEqual(juiz_value.decode(Msg()), {"c": [1, "x"]})
        Msg.encoding = ""
        Msg.data = SAMPLE
        self.assertEqual(juiz_value.decode(Msg())["s"], "hi")

    def test_errors(self):
        for bad in [b"", b"\xc1", b"\x92\x01", b"\x01\x02", b"\x81\x01\x02", b"\xa2a"]:
            with self.assertRaises(juiz_value.DecodeError, msg=bad):
                juiz_value.decode(bad)
        with self.assertRaises(juiz_value.DecodeError):
            juiz_value.decode(b"{", "json")
        with self.assertRaises(juiz_value.DecodeError):
            juiz_value.decode(SAMPLE, "cbor")
        with self.assertRaises(ValueError):
            juiz_value.encode_msgpack({1: 2})
        with self.assertRaises(ValueError):
            juiz_value.encode_msgpack(2**64)


if __name__ == "__main__":
    unittest.main()
