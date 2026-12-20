"""
Mark-cell interface (meerk40t/balormk/cell.py): the commands a vision runner uses, run against the simulated LMC
board, and the JSON server.
"""

import json
import socket
import time
import unittest

from meerk40t.balormk.cell import CellServer, MarkCell
from meerk40t.balormk.simulator import GalvoSimulator
from meerk40t.core.units import UNITS_PER_MM
from test import bootstrap


class CellTestBase(unittest.TestCase):
    def setUp(self):
        self.kernel = bootstrap.bootstrap()
        self.kernel.console("service device start -i balor 0\n")
        self.service = self.kernel.device
        self.service.lmc_simulator = True
        self.kernel.console("operation* delete\n")
        # A 10 x 4 mm rectangle centred at (40, 30) mm, cut at 50 %.
        self.kernel.console("rect 35mm 28mm 10mm 4mm cut -p 500 -s 100\n")
        # Creating the rect also classified it into a default operation: keep only the cut.
        for op in list(self.service.elements.ops()):
            if op.type != "op cut":
                op.remove_node()
        self.cell = MarkCell(self.service)

    def tearDown(self):
        self.kernel()

    def ok(self, request):
        reply = self.cell.handle(request)
        self.assertTrue(reply.get("ok"), reply)
        return reply

    def refused(self, request, text):
        reply = self.cell.handle(request)
        self.assertFalse(reply.get("ok"), reply)
        self.assertIn(text, reply.get("error", ""))
        return reply

    def bbox_mm(self):
        nodes = list(self.service.elements.elems())
        boxes = [n.bounds for n in nodes]
        x0 = min(b[0] for b in boxes) / UNITS_PER_MM
        y0 = min(b[1] for b in boxes) / UNITS_PER_MM
        x1 = max(b[2] for b in boxes) / UNITS_PER_MM
        y1 = max(b[3] for b in boxes) / UNITS_PER_MM
        return x0, y0, x1, y1

    def simulator(self):
        sim = self.service.driver.connection.connection
        self.assertIsInstance(sim, GalvoSimulator)
        return sim


class TestCellCommands(CellTestBase):
    def test_hello_and_unknown(self):
        reply = self.ok({"cmd": "hello"})
        self.assertEqual(reply["protocol"], 1)
        self.refused({"cmd": "fly"}, "unknown command")
        self.refused(["not", "an", "object"], "JSON object")

    def test_place_needs_teach_and_numbers(self):
        self.refused({"cmd": "place", "x": 1, "y": 2}, "teach")
        self.ok({"cmd": "teach", "x": 40, "y": 30})
        self.refused({"cmd": "place", "x": "a", "y": 2}, "numbers")
        self.refused({"cmd": "place", "x": float("nan"), "y": 2}, "finite")

    def test_place_moves_and_rotates_the_design(self):
        self.ok({"cmd": "teach", "x": 40, "y": 30, "angle": 0})
        self.ok({"cmd": "place", "x": 60, "y": 45, "angle": 90})
        x0, y0, x1, y1 = self.bbox_mm()
        self.assertAlmostEqual((x0 + x1) / 2, 60, delta=0.01)
        self.assertAlmostEqual((y0 + y1) / 2, 45, delta=0.01)
        self.assertAlmostEqual(
            x1 - x0, 4, delta=0.01
        )  # rotated: width and height swapped
        self.assertAlmostEqual(y1 - y0, 10, delta=0.01)

    def test_place_is_absolute(self):
        self.ok({"cmd": "teach", "x": 40, "y": 30, "angle": 0})
        self.ok({"cmd": "place", "x": 55, "y": 20, "angle": 33})
        direct = self.bbox_mm()
        self.ok({"cmd": "place", "x": 10, "y": 70, "angle": -120})
        self.ok({"cmd": "place", "x": 55, "y": 20, "angle": 33})
        for a, b in zip(direct, self.bbox_mm()):
            self.assertAlmostEqual(a, b, delta=1e-6)
        self.ok({"cmd": "place", "x": 40, "y": 30, "angle": 0})
        for a, b in zip((35, 28, 45, 32), self.bbox_mm()):
            self.assertAlmostEqual(a, b, delta=1e-6)

    def test_belt_output_and_interlock(self):
        self.ok({"cmd": "teach", "x": 40, "y": 30})
        self.ok({"cmd": "io", "belt": True})
        self.assertTrue(self.simulator().board.ports & (1 << 4))
        self.refused({"cmd": "run"}, "belt is on")
        self.assertEqual(self.simulator().marks(), [])
        self.ok({"cmd": "abort"})
        self.assertFalse(self.simulator().board.ports & (1 << 4))
        self.assertFalse(self.ok({"cmd": "status"})["belt"])

    def test_belt_bit_and_active_low_settings(self):
        self.service.cell_belt_bit = 6
        self.service.cell_belt_active_low = True
        self.ok({"cmd": "io", "belt": True})
        self.assertFalse(self.simulator().board.ports & (1 << 6))
        self.ok({"cmd": "io", "belt": False})
        self.assertTrue(self.simulator().board.ports & (1 << 6))

    def test_run_marks_at_the_placed_pose(self):
        """The marks the board receives move with place: 20 mm in x is 20 mm of galvo travel."""
        self.ok({"cmd": "teach", "x": 40, "y": 30, "angle": 0})
        self.ok({"cmd": "run", "wait": True, "timeout": 30})
        sim = self.simulator()
        first = sim.marks()
        self.assertEqual(len(first), 4)
        sim.clear()
        self.ok({"cmd": "place", "x": 60, "y": 30, "angle": 0})
        reply = self.ok({"cmd": "run", "wait": True, "timeout": 30})
        self.assertIn("time_s", reply)
        second = sim.marks()
        self.assertEqual(len(second), 4)
        # Board coordinates back to scene mm through the device's view (it may swap or flip axes).
        view = self.service.view

        def scene_mm(mark):
            x, y = view.iposition(mark.x0, mark.y0)
            return x / UNITS_PER_MM, y / UNITS_PER_MM

        before = sorted(scene_mm(m) for m in first)
        after = sorted(scene_mm(m) for m in second)
        for (ax, ay), (bx, by) in zip(before, after):
            self.assertAlmostEqual(bx - ax, 20.0, delta=0.05)
            self.assertAlmostEqual(by - ay, 0.0, delta=0.05)
        # And the marks are where the design is: the rect's corners at 55..65 x 28..32 mm.
        xs = [p[0] for p in after]
        ys = [p[1] for p in after]
        self.assertAlmostEqual(min(xs), 55.0, delta=0.05)
        self.assertAlmostEqual(max(xs), 65.0, delta=0.05)
        self.assertAlmostEqual(min(ys), 28.0, delta=0.05)
        self.assertAlmostEqual(max(ys), 32.0, delta=0.05)
        sim.assert_safe(max_power=50)
        self.assertEqual(self.ok({"cmd": "status"})["state"], "idle")


class TestCellServer(CellTestBase):
    def request(self, sock, reader, obj):
        sock.sendall((json.dumps(obj) + "\n").encode())
        return json.loads(reader.readline())

    def test_json_lines_over_localhost(self):
        server = CellServer(self.cell, port=0)
        port = server.start()
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=10) as s:
                reader = s.makefile("r")
                self.assertTrue(self.request(s, reader, {"cmd": "hello"})["ok"])
                s.sendall(b"this is not json\n")
                self.assertEqual(json.loads(reader.readline())["error"], "not JSON")
                self.service.cell_token = "secret"
                self.assertIn(
                    "token", self.request(s, reader, {"cmd": "hello"})["error"]
                )
                self.assertTrue(
                    self.request(s, reader, {"cmd": "hello", "token": "secret"})["ok"]
                )
        finally:
            server.stop()
        self.assertEqual(server.host, "127.0.0.1")

    def test_console_command_starts_and_stops(self):
        self.kernel.console("cellserver start --port 0\n")
        server = self.service._cell_server
        self.assertIsNotNone(server)
        with socket.create_connection(("127.0.0.1", server.port), timeout=10) as s:
            reader = s.makefile("r")
            self.assertTrue(self.request(s, reader, {"cmd": "status"})["ok"])
        self.kernel.console("cellserver stop\n")
        self.assertIsNone(self.service._cell_server)
        time.sleep(0.3)
