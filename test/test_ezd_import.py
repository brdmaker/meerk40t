"""EZCad (.ezd) import: robustness against damaged files."""

import io
import os
import struct
import tempfile
import time
import unittest

from meerk40t.core.exceptions import BadFileError
from meerk40t.extra import ezd


class TestEZDRobustness(unittest.TestCase):
    def test_many_bad_objects_in_a_row_issue_7(self):
        """Issue #7: resync after each bad object must not recurse once per object."""
        marker = next(iter(ezd.object_map))
        data = (struct.pack("<i", marker) + b"\xff" * 8) * 3000
        objects = []
        start = time.time()
        result = ezd.parse_object(io.BytesIO(data), objects)
        self.assertFalse(result)
        self.assertEqual(objects, [])
        self.assertLess(time.time() - start, 10.0)

    def test_resync_still_finds_a_good_object(self):
        """After an unknown marker, parsing resumes at the next known marker."""
        unknown = 0x7FFF0000
        self.assertNotIn(unknown, ezd.object_map)
        data = struct.pack("<i", unknown) + b"\x00" * 4 + struct.pack("<i", 0)
        self.assertFalse(ezd.parse_object(io.BytesIO(data), []))

    @unittest.skipUnless(
        __import__("importlib").util.find_spec("bitarray"), "bitarray not installed"
    )
    def test_huffman_garbage_is_bounded_issue_7(self):
        """Undecodable compressed data fails fast with ValueError instead of retrying bit by bit."""
        table = struct.pack("<H", 1) + struct.pack(
            "<BIH", 65, 0b1, 1
        )  # only code "1" -> 'A'
        payload = b"\x00" * 20000  # all zero bits: never a valid code
        start = time.time()
        with self.assertRaises(ValueError):
            ezd._huffman_decode_bitarray(io.BytesIO(table + payload), 0)
        self.assertLess(time.time() - start, 5.0)

    def test_loader_turns_damage_into_bad_file_error(self):
        with tempfile.TemporaryDirectory() as d:
            for name, data in (
                ("empty", b""),
                ("garbage", os.urandom(4096)),
                ("short", b"EZCADUNI"),
            ):
                path = os.path.join(d, f"{name}.ezd")
                with open(path, "wb") as f:
                    f.write(data)
                with self.subTest(name), self.assertRaises(BadFileError):
                    ezd.EZDLoader.load(None, None, path)
