"""
Tests for the simulated LMC board (meerk40t/balormk/simulator.py).

The first group drives the simulator with raw packets and checks the board model itself. The second group runs
MeerK40t's real galvo driver and controller against it and checks the burn log.
"""

import struct
import unittest

from meerk40t.balormk import controller as c
from meerk40t.balormk.simulator import (
    LIST_PAUSED,
    LIST_RUNNING,
    STATUS_BUSY,
    STATUS_READY,
    GalvoSimulator,
)
from test import bootstrap


def single(cmd, v1=0, v2=0, v3=0, v4=0, v5=0):
    return struct.pack("<6H", cmd, v1, v2, v3, v4, v5)


def packet(*commands):
    """Build a 0xC00 list packet, padded with listEndOfList like GalvoController does."""
    data = bytearray(c.empty)
    for i, cmd in enumerate(commands):
        data[i * 12 : i * 12 + 12] = struct.pack(
            "<6H", *(list(cmd) + [0] * (6 - len(cmd)))
        )
    return bytes(data)


def words(sim, cmd, *args):
    sim.write(0, single(cmd, *args))
    return struct.unpack("<4H", sim.read(0))


def open_sim(**kwargs):
    sim = GalvoSimulator(**kwargs)
    sim.open(0)
    return sim


SQUARE = (
    (c.listMarkSpeed, 100),
    (c.listJumpSpeed, 1000),
    (c.listMarkCurrent, 0x800),
    (c.listJumpTo, 1000, 1000),
    (c.listMarkTo, 2000, 1000),
    (c.listMarkTo, 2000, 2000),
    (c.listMarkTo, 1000, 2000),
    (c.listMarkTo, 1000, 1000),
)


class TestGalvoSimulatorBoard(unittest.TestCase):
    def test_rejects_bad_packet_length(self):
        sim = open_sim()
        with self.assertRaises(ValueError):
            sim.write(0, b"\x00" * 13)

    def test_closed_board_raises_connection_error(self):
        sim = GalvoSimulator()
        with self.assertRaises(ConnectionError):
            sim.write(0, single(c.GetVersion))

    def test_status_and_identity_replies(self):
        sim = open_sim(serial=b"SIM12345", version=(7, 8))
        sim.write(0, single(c.GetSerialNo))
        self.assertEqual(sim.read(0), b"SIM12345")
        w = words(sim, c.GetVersion)
        self.assertEqual((w[0], w[1]), (7, 8))
        self.assertTrue(w[3] & STATUS_READY)
        self.assertFalse(w[3] & STATUS_BUSY)
        sim.input_ports = 0x8001
        self.assertEqual(words(sim, c.ReadPort)[1], 0x8001)

    def test_lists_wait_for_execute(self):
        sim = open_sim()
        sim.write(0, packet(*SQUARE))
        self.assertEqual(sim.burns, [])
        self.assertEqual(words(sim, c.GetListStatus)[3], 0)
        words(sim, c.ExecuteList)
        self.assertEqual(len(sim.marks()), 4)
        self.assertTrue(words(sim, c.GetListStatus)[3] & LIST_RUNNING)
        # Further lists run as they arrive while executing.
        sim.write(0, packet((c.listMarkTo, 3000, 3000)))
        self.assertEqual(len(sim.marks()), 5)
        self.assertEqual(words(sim, c.GetPositionXY)[1:3], (3000, 3000))

    def test_stop_list_holds_and_restart_resumes(self):
        sim = open_sim()
        words(sim, c.ExecuteList)
        words(sim, c.StopList)
        self.assertTrue(words(sim, c.GetListStatus)[3] & LIST_PAUSED)
        sim.write(0, packet(*SQUARE))
        self.assertEqual(sim.marks(), [])
        words(sim, c.RestartList)
        self.assertEqual(len(sim.marks()), 4)

    def test_stop_execute_drops_pending_lists(self):
        sim = open_sim()
        sim.write(0, packet(*SQUARE))
        words(sim, c.StopExecute)
        words(sim, c.ExecuteList)
        self.assertEqual(sim.marks(), [])

    def test_timing_of_marks_jumps_and_delays(self):
        sim = open_sim()
        sim.write(
            0,
            packet(
                (c.listJumpSpeed, 1000),
                (c.listMarkSpeed, 100),
                (c.listMarkCurrent, 0xFFF),
                (c.listLaserOnDelay, 50),
                (c.listLaserOffDelay, 20),
                (
                    c.listJumpTo,
                    0x8000 + 1000,
                    0x8000,
                ),  # 1000 units at 1000/ms = 1000 us
                (
                    c.listMarkTo,
                    0x8000 + 2000,
                    0x8000,
                ),  # 1000 units at 100/ms = 10000 us
                (c.listDelayTime, 30),  # 300 us
                (c.listLaserOnPoint, 500),  # 5000 us dwell
            ),
        )
        words(sim, c.ExecuteList)
        jump, mark, dwell = sim.burns
        self.assertAlmostEqual(jump.duration, 1000.0)
        self.assertFalse(jump.laser)
        self.assertAlmostEqual(mark.t0, 1000.0 + 50.0)
        self.assertAlmostEqual(mark.duration, 10000.0)
        self.assertAlmostEqual(dwell.t0, mark.t1 + 20.0 + 300.0)
        self.assertAlmostEqual(dwell.duration, 5000.0)
        self.assertAlmostEqual(dwell.power, 100.0)

    def test_fiber_power_and_frequency(self):
        sim = open_sim(source="fiber")
        sim.write(
            0,
            packet(
                (c.listQSwitchPeriod, 1000),
                (c.listMarkCurrent, 0x800),
                *SQUARE[:2],
                SQUARE[3],
                SQUARE[4],
            ),
        )
        words(sim, c.ExecuteList)
        mark = sim.marks()[0]
        self.assertAlmostEqual(mark.frequency, 20.0)
        self.assertAlmostEqual(mark.power, 0x800 * 100.0 / 0xFFF)

    def test_co2_power_follows_frequency(self):
        """CO2 power is a ratio of the frequency: the same ratio at twice the frequency is twice the power."""
        sim = open_sim(source="co2")
        sim.write(
            0,
            packet(
                (c.listMarkSpeed, 100),
                (c.listMarkFreq, 500),  # 10000 / 500 = 20 kHz
                (c.listMarkPowerRatio, 500),  # 200 * 50% / 20 kHz
                (c.listMarkTo, 1000, 1000),
                (c.listMarkFreq, 250),  # 40 kHz, ratio unchanged
                (c.listMarkTo, 2000, 2000),
            ),
        )
        words(sim, c.ExecuteList)
        first, second = sim.marks()
        self.assertAlmostEqual(first.power, 50.0)
        self.assertAlmostEqual(second.power, 100.0)
        self.assertEqual([v.rule for v in sim.check(max_power=50)], ["power-limit"])

    def test_uv_power_invert(self):
        sim = open_sim(source="uv", power_invert=True)
        sim.write(
            0,
            packet(
                (c.listMarkSpeed, 100),
                (c.listMarkFreq, 500),
                (c.listMarkPowerRatio, 300),
                (c.listMarkTo, 10, 10),
            ),
        )
        words(sim, c.ExecuteList)
        self.assertAlmostEqual(sim.marks()[0].power, 100.0 - 30.0)

    def test_check_flags_unset_power_speed_repeats_region_unknown(self):
        sim = open_sim()
        sim.write(
            0,
            packet(
                (c.listMarkTo, 100, 100),  # no speed, no power
                (c.listMarkSpeed, 100),
                (c.listMarkCurrent, 0x400),
                (c.listMarkTo, 200, 100),
                (c.listMarkTo, 100, 100),  # same segment back again
                (0x80FE, 1, 2),  # not a known list command
            ),
        )
        words(sim, c.ExecuteList)
        rules = sorted({v.rule for v in sim.check(region=(150, 0, 0xFFFF, 0xFFFF))})
        self.assertEqual(
            rules,
            [
                "outside-region",
                "power-unset",
                "repeat-burn",
                "speed-unset",
                "unknown-command",
            ],
        )
        self.assertNotIn("repeat-burn", {v.rule for v in sim.check(allow_repeats=True)})

    def test_correction_table_and_settings(self):
        sim = open_sim()
        words(sim, c.WriteCorTable, 1)
        sim.write(0, single(c.WriteCorLine, 5, 6, 0))
        sim.write(0, single(c.WriteCorLine, 7, 8, 1))
        words(sim, c.SetFpkParam2, 1, 2, 3, 4)
        words(sim, c.WritePort, 0x101)
        self.assertTrue(sim.board.correction_table_enabled)
        self.assertEqual(sim.board.correction_lines, [(5, 6), (7, 8)])
        self.assertEqual(sim.board.fpk_param2, (1, 2, 3, 4))
        self.assertEqual(sim.board.ports, 0x101)


class TestGalvoSimulatorWithDriver(unittest.TestCase):
    def run_driver(self, source="fiber", script=None):
        """Start a balor device, give its driver a simulator, run script(kernel, driver) and return the simulator."""
        from meerk40t.balormk.driver import BalorDriver

        kernel = bootstrap.bootstrap()
        try:
            kernel.console("service device start -i balor 0\n")
            service = kernel.device
            service.source = source
            sim = GalvoSimulator(source=source)
            driver = BalorDriver(service, connection_factory=lambda log, dev: sim)
            script(kernel, driver)
        finally:
            kernel()
        return sim

    def test_connect_initialises_board(self):
        sim = self.run_driver(
            script=lambda kernel, driver: driver.connection.connect_if_needed()
        )
        self.assertTrue(sim.is_open(0))
        self.assertIsNotNone(sim.board.laser_mode)
        self.assertIsNotNone(sim.board.control_mode)
        self.assertTrue(sim.board.z_enabled)

    def test_fpk2_parameters_reach_board_issue_4(self):
        """Issue #4: all four First Pulse Killer 2 parameters are sent, p4 from fpk2_p4."""

        def script(kernel, driver):
            service = driver.service
            service.fpk2_p1, service.fpk2_p2, service.fpk2_p3, service.fpk2_p4 = (
                11,
                22,
                33,
                44,
            )
            driver.connection.connect_if_needed()

        sim = self.run_driver(script=script)
        self.assertEqual(sim.board.fpk_param2, (11, 22, 33, 44))

    def test_bad_correction_file_falls_back_to_blank_issue_5(self):
        """Issue #5: a truncated or bogus .cor must not break the connection; the board gets no correction."""
        import os
        import tempfile

        from meerk40t.balormk import corfile

        good = corfile.cor_bytes([(10, -10)] * corfile.CELLS, 65536 / 110.0)
        for name, data in (("truncated", good[:-100]), ("bogus", b"Testing...")):
            with self.subTest(name), tempfile.TemporaryDirectory() as d:
                path = os.path.join(d, "bad.cor")
                with open(path, "wb") as f:
                    f.write(data)
                logged = []

                def script(kernel, driver):
                    service = driver.service
                    service.corfile = path
                    service.corfile_enabled = True
                    kernel.channel(f"{service.safe_label}/usb").watch(logged.append)
                    driver.connection.connect_if_needed()

                sim = self.run_driver(script=script)
                self.assertTrue(sim.is_open(0))
                self.assertFalse(sim.board.correction_table_enabled)
                self.assertTrue(any("not used" in str(m) for m in logged), logged)

    def test_good_correction_file_is_uploaded(self):
        import os
        import tempfile

        from meerk40t.balormk import corfile

        table = [((i % 50) - 25, 7) for i in range(corfile.CELLS)]
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "good.cor")
            corfile.write_cor(path, table, 65536 / 110.0)

            def script(kernel, driver):
                driver.service.corfile = path
                driver.service.corfile_enabled = True
                driver.connection.connect_if_needed()

            sim = self.run_driver(script=script)
        self.assertEqual(sim.correction_table(), table)

    def test_rect_cut_burns_a_closed_square(self):
        from meerk40t.core.laserjob import LaserJob

        def script(kernel, driver):
            kernel.console("operation* delete\n")
            kernel.console(
                "rect 2cm 2cm 1cm 1cm cut -s 15 -p 500 plan copy-selected preprocess validate blob preopt optimize\n"
            )
            LaserJob(
                "sim", list(kernel.planner.default_plan.plan), driver=driver
            ).execute()

        sim = self.run_driver(script=script)
        marks = sim.marks()
        self.assertEqual(len(marks), 4)
        self.assertEqual((marks[0].x0, marks[0].y0), (marks[-1].x1, marks[-1].y1))
        for m in marks:
            self.assertAlmostEqual(m.power, 50.0, delta=0.1)
        self.assertEqual(sim.check(max_power=50), [])

    def test_simulate_setting_selects_simulator(self):
        kernel = bootstrap.bootstrap()
        try:
            kernel.console("service device start -i balor 0\n")
            service = kernel.device
            service.lmc_simulator = True
            con = service.driver.connection
            con.connect_if_needed()
            self.assertIsInstance(con.connection, GalvoSimulator)
            self.assertEqual(service.location(), "simulator")
        finally:
            kernel()

    def test_pulse_uses_requested_power_issue_1(self):
        """Issue #1: pulse with power 200 (20%) must not fire at 100%."""
        sim = self.run_driver(script=lambda kernel, driver: driver.pulse(50, power=200))
        self.assertEqual(len(sim.dwells()), 1)
        self.assertAlmostEqual(sim.dwells()[0].duration, 50000.0)
        sim.assert_safe(max_power=20)
        self.assertAlmostEqual(sim.dwells()[0].power, 20.0, delta=0.1)

    def test_pulse_default_power_issue_1(self):
        """Issue #1: a bare dwell or pulse uses default_power (out of 1000), not 100%."""

        def script(kernel, driver):
            driver.service.default_power = 300.0
            driver.dwell(10)

        sim = self.run_driver(script=script)
        self.assertAlmostEqual(sim.dwells()[0].power, 30.0, delta=0.1)

    def test_co2_frequency_change_keeps_power_issue_2(self):
        """Issue #2: 50% at 20 kHz, then 50% at 40 kHz, must stay at 50%."""

        def script(kernel, driver):
            con = driver.connection
            con.program_mode()
            con.set_settings({"power": 500, "frequency": 20, "speed": 100})
            con.goto(0x7000, 0x7000)
            con.mark(0x7400, 0x7000)
            con.set_settings({"power": 500, "frequency": 40, "speed": 100})
            con.mark(0x7400, 0x7400)
            con.rapid_mode()

        sim = self.run_driver(source="co2", script=script)
        self.assertEqual(len(sim.marks()), 2)
        sim.assert_safe(max_power=50)
        for mark in sim.marks():
            self.assertAlmostEqual(mark.power, 50.0, delta=0.5)
        # The first pulse killer (2000 / kHz) followed the frequency too.
        self.assertEqual(sim.list_state.co2_fpk, (50, 50))


class TestCorrectionFiles(unittest.TestCase):
    """corfile.py: reading, writing and applying correction tables, and fitting a distortion model."""

    DISTORTION = dict(sx=1.02, sy=0.985, bx=0.03, by=-0.02, tx=0.01, ty=-0.008)

    def lens(self, lens_mm=110.0):
        from meerk40t.balormk import corfile

        return corfile.Distortion(
            lens_mm, center=corfile.PATTERN_CENTER, **self.DISTORTION
        )

    def test_encode_decode_values(self):
        from meerk40t.balormk import corfile

        for v in (0, 1, -1, 1234, -1234, 0x7FFF, -0x7FFF):
            self.assertEqual(corfile.decode_value(corfile.encode_value(v)), v)
        self.assertEqual(corfile.encode_value(-5), 0x8005)

    def test_write_then_read_both_readers_agree(self):
        """A written file reads back the same, also through the controller's own reader."""
        import os
        import tempfile

        from meerk40t.balormk import corfile

        table = [((i % 97) - 48, (i % 31) - 15) for i in range(corfile.CELLS)]
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "t.cor")
            corfile.write_cor(path, table, 65536 / 110.0)
            self.assertEqual(os.path.getsize(path), corfile.FLOAT_FILE_SIZE)
            cor = corfile.read_cor(path)
            self.assertEqual(cor.kind, "float")
            self.assertEqual(cor.table, table)
            self.assertAlmostEqual(cor.lens_size_mm, 110.0)
            reader = c.GalvoController.__new__(c.GalvoController)
            words = reader._read_correction_file(path)
            self.assertEqual(words, corfile.encode_table(table))
            self.assertAlmostEqual(
                c.GalvoController.get_scale_from_correction_file(path), 65536 / 110.0
            )

    def test_int_format_and_invalid_files(self):
        from meerk40t.balormk import corfile

        data = b"\x00" * corfile.LABEL_SIZE + b"\x00" * 6 + struct.pack("<d", 500.0)
        data += struct.pack(f"<{corfile.CELLS * 2}i", *([3, -4] * corfile.CELLS))
        cor = corfile.parse_cor(data)
        self.assertEqual((cor.kind, cor.scale, cor.table[0]), ("int", 500.0, (3, -4)))
        with self.assertRaises(corfile.CorFileError):
            corfile.parse_cor(b"Testing...")
        with self.assertRaises(corfile.CorFileError):
            corfile.parse_cor(corfile.cor_bytes(corfile.blank_table(), 600.0)[:-8])

    def test_correct_interpolates_between_grid_points(self):
        from meerk40t.balormk import corfile

        table = corfile.blank_table()
        table = list(table)
        table[corfile._index(1, 1)] = (100, -40)
        self.assertEqual(corfile.correct(table, 1024, 1024), (1124, 984))
        self.assertEqual(corfile.correct(table, 512, 1024), (512 + 50, 1024 - 20))
        self.assertEqual(corfile.correct(table, 3000, 3000), (3000, 3000))

    def test_fit_recovers_distortion(self):
        from meerk40t.balormk import corfile

        true = self.lens()
        model = corfile.fit_distortion(corfile.predicted_distances(true), 110.0)
        for got, want in zip(model.params(), true.params()):
            self.assertAlmostEqual(got, want, places=5)

    def test_generated_table_cancels_distortion(self):
        from meerk40t.balormk import corfile

        true = self.lens()
        table = corfile.generate_table(
            corfile.fit_distortion(corfile.predicted_distances(true), 110.0)
        )
        per_mm = 65536 / 110.0
        for gx in range(4000, 62000, 3000):
            for gy in range(4000, 62000, 3000):
                px, py = true.physical(*corfile.correct(table, gx, gy))
                self.assertAlmostEqual(
                    px, (gx - corfile.PATTERN_CENTER) / per_mm, delta=0.005
                )
                self.assertAlmostEqual(
                    py, (gy - corfile.PATTERN_CENTER) / per_mm, delta=0.005
                )

    def test_calibration_without_ezcad_end_to_end(self):
        """
        On a simulated distorted lens: burn the calibration pattern with the real driver, measure it, set cf_1..cf_12,
        run cor_generate --use, reconnect (the table is uploaded) and burn again. The corrected burn must be true.
        """
        import os
        import tempfile

        from meerk40t.balormk import corfile
        from meerk40t.balormk.driver import BalorDriver
        from meerk40t.core.geomstr import Geomstr

        def pattern():
            g = Geomstr()
            for (x0, y0), (x1, y1) in corfile.pattern_points():
                g.line(complex(x0, y0), complex(x1, y1), settings=0)
            g.settings(0, {"power": 200, "speed": 1000})
            return g

        def measure(sim):
            return [
                sim.measure(x0, y0, x1, y1)
                for (x0, y0), (x1, y1) in corfile.pattern_points()
            ]

        sim = GalvoSimulator(lens_size_mm=110.0, distortion=self.lens())
        kernel = bootstrap.bootstrap()
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "cal.cor")
            try:
                kernel.console("service device start -i balor 0\n")
                service = kernel.device
                service.lens_size = "110mm"
                driver = BalorDriver(service, connection_factory=lambda log, dev: sim)
                driver.geometry(pattern())
                before = measure(sim)
                for i, value in enumerate(before, start=1):
                    setattr(service, f"cf_{i}", value)
                kernel.console(f"cor_generate --use {path}\n")
                self.assertTrue(os.path.exists(path))
                self.assertTrue(service.corfile_enabled)
                driver.connection.disconnect()
                sim.clear()
                driver.geometry(pattern())
                after = measure(sim)
            finally:
                kernel()
        self.assertIsNotNone(sim.correction_table())
        ideal = corfile.predicted_distances(
            corfile.Distortion(110.0, center=corfile.PATTERN_CENTER)
        )
        worst_before = max(abs(a - b) for a, b in zip(before, ideal))
        worst_after = max(abs(a - b) for a, b in zip(after, ideal))
        self.assertGreater(worst_before, 1.0)
        self.assertLess(worst_after, 0.02)


class TestGalvoGreyscalePower(unittest.TestCase):
    def test_grey_pixels_after_cut_boundary_issue_3(self):
        """
        Issue #3: set_settings() at the start of each cut resets the board to the op's full power, so the first grey
        pixels of the next cut must set the scaled power again even when their grey level equals the last one.
        """
        from meerk40t.balormk.driver import BalorDriver
        from meerk40t.core.cutcode.plotcut import PlotCut

        def cut(y):
            p = PlotCut(settings={"power": 600, "speed": 100})
            for i in range(5):
                p.plot_append(0x7000 + i * 200, y, 0.5)
            return p

        sim = GalvoSimulator()
        kernel = bootstrap.bootstrap()
        try:
            kernel.console("service device start -i balor 0\n")
            driver = BalorDriver(kernel.device, connection_factory=lambda log, dev: sim)
            driver.plot(cut(0x7000))
            driver.plot(cut(0x7400))
            driver.plot_start()
        finally:
            kernel()
        marks = sim.marks()
        self.assertGreater(len(marks), 2)
        for m in marks:
            self.assertAlmostEqual(m.power, 30.0, delta=0.1)
