"""
Galvo (LMC / EZCAD-type board) simulator.

A stateful stand-in for the BJJCZ LMC controller board that GalvoController talks to over USB. It implements the
same small connection interface as USBConnection and MockConnection (open, close, is_open, write, read), so the
real driver and controller code run unchanged against it.

Unlike MockConnection, which only prints packets and answers reads with random bytes, the simulator:

* keeps the board state the controller sets (ports, modes, delays, first pulse killer, correction table, ...),
* buffers command lists and runs them when the controller asks (ExecuteList, StopList, RestartList, StopExecute,
  ResetList),
* executes each list on a virtual clock: jumps and marks at the current speeds, delays, dwells, power and frequency,
* records a burn log: one Burn per jump, mark or dwell, with times, positions, laser state, power and frequency,
* checks safety invariants on that log (see GalvoSimulator.check),
* applies the uploaded correction table and an optional lens distortion model (corfile.Distortion), so each Burn
  also says where it lands on the work surface in mm. With a distortion set, MeerK40t's calibration burn can be
  "measured" (GalvoSimulator.measure), a correction file generated from it, and the result checked.

Execution is instantaneous in wall time: a list runs as soon as it may run, and status reads report READY and never
BUSY afterwards. Times in the burn log are virtual microseconds.

Command meanings follow the encodings used by GalvoController (balormk/controller.py); they come from community
reverse engineering, not from a vendor specification. Commands the simulator does not model are recorded in
``unknown`` rather than guessed at. The simulator checks what MeerK40t sends; it does not model how material burns.
"""

import math
import struct
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

# Status bits returned in word 3 of GetVersion (see controller.BUSY / READY / AXIS).
STATUS_BUSY = 0x04
STATUS_READY = 0x20

# GetListStatus word 3 bits (see GalvoController.get_execution_status).
LIST_RUNNING = 0x0004
LIST_PAUSED = 0x0008

GALVO_FULL = 0x10000  # galvo units across the whole field

SINGLE_PACKET = 0xC
LIST_PACKET = 0xC00


@dataclass
class Burn:
    """One motion or dwell executed by the simulated board."""

    kind: str  # "jump", "mark" or "dwell"
    t0: float  # start, virtual microseconds since the simulator was created
    t1: float  # end
    x0: int  # galvo units, 0..0xFFFF, 0x8000 is the field centre
    y0: int
    x1: int
    y1: int
    laser: bool  # True when the laser is emitting during this segment
    power: Optional[
        float
    ]  # effective power in percent of the source's maximum, None if never set
    frequency: Optional[float]  # kHz, None if never set
    ports: int = 0  # output port bits at the time
    list_index: int = 0  # number of the list packet this came from (1-based)
    # Where the start and end land on the work surface, mm from the field centre, after the board's correction
    # table and the simulated lens distortion.
    p0: Tuple[float, float] = (0.0, 0.0)
    p1: Tuple[float, float] = (0.0, 0.0)

    @property
    def duration(self) -> float:
        return self.t1 - self.t0

    @property
    def length(self) -> float:
        return math.hypot(self.x1 - self.x0, self.y1 - self.y0)

    @property
    def physical_length(self) -> float:
        """Straight distance in mm between where the start and end land."""
        return math.hypot(self.p1[0] - self.p0[0], self.p1[1] - self.p0[1])


@dataclass
class Violation:
    rule: str
    message: str
    burn: Optional[Burn] = None

    def __str__(self):
        return f"{self.rule}: {self.message}"


@dataclass
class BoardState:
    """Settings the controller writes to the board."""

    laser_enabled: bool = False
    ports: int = 0
    analog_port_1: int = 0
    analog_port_2: int = 0
    analog_port_x: int = 0
    control_mode: Optional[int] = None
    laser_mode: Optional[int] = None
    delay_mode: Optional[int] = None
    timing: Optional[int] = None
    standby: Tuple[int, int] = (0, 0)
    first_pulse_killer: Optional[int] = None
    pwm_half_period: Optional[int] = None
    pwm_pulse_width: Optional[int] = None
    fiber_mo: int = 0
    fpk_param2: Tuple[int, int, int, int] = (0, 0, 0, 0)
    fly_res: Tuple[int, int, int, int] = (0, 0, 0, 0)
    z_enabled: bool = False
    correction_table_enabled: bool = False
    correction_lines: List[Tuple[int, int]] = field(default_factory=list)


@dataclass
class ListState:
    """Settings that list commands change while a list runs."""

    jump_speed: Optional[int] = None  # galvo units per ms
    mark_speed: Optional[int] = None  # galvo units per ms
    laser_on_delay: int = 0  # us, signed
    laser_off_delay: int = 0  # us, signed
    jump_delay: int = 0  # us, signed
    polygon_delay: int = 0  # us
    mark_current: Optional[int] = None  # fiber: 0..0xFFF
    qswitch_period: Optional[int] = None  # fiber: 20000 / kHz
    mark_freq: Optional[int] = None  # co2/uv: 10000 / kHz
    power_ratio: Optional[int] = None  # co2/uv: 200 * percent / kHz
    co2_fpk: Optional[Tuple[int, int]] = None
    pulse_width: Optional[int] = None


def _signed_delay(value, sign_word):
    return -value if sign_word & 0x8000 else value


class GalvoSimulator:
    """
    Connection object for GalvoController that simulates an LMC board.

    @param source: laser source the board drives: "fiber", "co2" or "uv". Decides how power and frequency
        commands are read.
    @param lens_size_mm: field size, used only for the mm helpers.
    @param power_invert: UV machines with inverted power (service.power_invert): report 100 - commanded power.
    @param serial: 8-byte serial number reply.
    @param version: (word0, word1) of the GetVersion reply.
    @param distortion: a corfile.Distortion describing where mirror positions land on the work surface (the
        simulated lens). None: an ideal lens, lens_size_mm across the field.
    """

    def __init__(
        self,
        source="fiber",
        lens_size_mm=110.0,
        power_invert=False,
        serial=b"meerk40t",
        version=(0x0001, 0x0001),
        channel=None,
        distortion=None,
    ):
        self.source = source
        self.lens_size_mm = float(lens_size_mm)
        self.power_invert = power_invert
        self.serial = bytes(serial)[:8].ljust(8, b"\x00")
        self.version = version
        self.channel = channel
        self.distortion = distortion
        self._correction_cache = None

        self.devices = {}
        self.board = BoardState()
        self.list_state = ListState()

        self.x = 0x8000
        self.y = 0x8000
        self.time_us = 0.0
        self.input_ports = 0

        self.executing = False
        self.paused = False
        self.pending: List[bytes] = []
        self.lists_received = 0
        self.lists_executed = 0

        self.burns: List[Burn] = []
        self.events: List[Tuple[float, str, tuple]] = []
        self.unknown: List[Tuple[str, int, tuple]] = []
        self.mark_count = 0

        self._reply: Optional[bytes] = None

    # ------------------------------------------------------------------
    # Connection interface (same as USBConnection / MockConnection)
    # ------------------------------------------------------------------

    def is_open(self, index=0):
        return bool(self.devices.get(index))

    def open(self, index=0):
        self.devices[index] = True
        self._log("Simulated LMC board connected.")
        return index

    def close(self, index=0):
        if index in self.devices:
            del self.devices[index]
            self._log("Simulated LMC board disconnected.")

    def write(self, index=0, packet=None):
        if packet is None:
            return
        if not self.devices.get(index):
            raise ConnectionError("Simulated board is not open.")
        size = len(packet)
        if size == SINGLE_PACKET:
            words = struct.unpack("<6H", bytes(packet))
            self._reply = self._single(words)
        elif size == LIST_PACKET:
            self._receive_list(bytes(packet))
        else:
            raise ValueError(f"Invalid LMC packet length {size}, expected 12 or 3072.")

    def read(self, index=0):
        if not self.devices.get(index):
            raise ConnectionError("Simulated board is not open.")
        reply = (
            self._reply
            if self._reply is not None
            else self._words(0, 0, 0, self._status())
        )
        self._reply = None
        return reply

    # ------------------------------------------------------------------
    # Results
    # ------------------------------------------------------------------

    def marks(self) -> List[Burn]:
        return [b for b in self.burns if b.kind == "mark"]

    def dwells(self) -> List[Burn]:
        return [b for b in self.burns if b.kind == "dwell"]

    def emitting(self) -> List[Burn]:
        """Every segment during which the laser emits (marks and dwells)."""
        return [b for b in self.burns if b.laser]

    def max_power(self) -> Optional[float]:
        powers = [b.power for b in self.emitting() if b.power is not None]
        return max(powers) if powers else None

    def burn_time_us(self) -> float:
        return sum(b.duration for b in self.emitting())

    def to_mm(self, x, y) -> Tuple[float, float]:
        """Galvo units to mm from the field's top-left corner."""
        scale = self.lens_size_mm / GALVO_FULL
        return x * scale, y * scale

    def clear(self):
        """Forget the burn log and events, keep the board state."""
        self.burns.clear()
        self.events.clear()
        self.unknown.clear()

    def summary(self) -> str:
        marks = self.marks()
        dwells = self.dwells()
        max_power = self.max_power()
        lines = [
            f"source={self.source} lists received={self.lists_received} executed={self.lists_executed}",
            f"jumps={len(self.burns) - len(marks) - len(dwells)} marks={len(marks)} dwells={len(dwells)}",
            f"burn time={self.burn_time_us() / 1000.0:.3f} ms, job time={self.time_us / 1000.0:.3f} ms",
            f"max power={'unset' if max_power is None else f'{max_power:.1f}%'}",
            f"correction table={'on' if self.correction_table() is not None else 'off'}",
        ]
        if self.unknown:
            lines.append(f"unknown commands={len(self.unknown)}")
        return "\n".join(lines)

    def check(
        self,
        max_power: Optional[float] = None,
        allow_repeats: bool = False,
        region: Optional[Tuple[int, int, int, int]] = None,
        tolerance: float = 0.1,
    ) -> List[Violation]:
        """
        Check the burn log against safety invariants.

        Always checked:
        * "power-unset": the laser emits before any power was set in this program.
        * "speed-unset": a mark runs before any mark speed was set (it would run at an undefined speed).
        * "unknown-command": the board received a command the simulator does not model.

        Optional:
        @param max_power: "power-limit": no emitting segment may exceed this power in percent.
        @param allow_repeats: unless True, "repeat-burn": the same segment (either direction) is marked twice.
        @param region: (x0, y0, x1, y1) in galvo units, "outside-region": every emitting segment must stay inside.
        @param tolerance: percent added to max_power, for the rounding of power values into board units.
        @return: list of Violation, empty when the log is clean.
        """
        violations = []
        seen = {}
        for b in self.emitting():
            if b.power is None:
                violations.append(
                    Violation(
                        "power-unset",
                        f"laser emits with no power set at t={b.t0:.0f}us",
                        b,
                    )
                )
            elif max_power is not None and b.power > max_power + tolerance:
                violations.append(
                    Violation(
                        "power-limit",
                        f"{b.kind} at {b.power:.1f}% exceeds {max_power:.1f}% at t={b.t0:.0f}us",
                        b,
                    )
                )
            if b.kind == "mark" and b.t1 == math.inf:
                violations.append(
                    Violation(
                        "speed-unset",
                        f"mark with no mark speed set at t={b.t0:.0f}us",
                        b,
                    )
                )
            if region is not None:
                rx0, ry0, rx1, ry1 = region
                for px, py in ((b.x0, b.y0), (b.x1, b.y1)):
                    if not (rx0 <= px <= rx1 and ry0 <= py <= ry1):
                        violations.append(
                            Violation(
                                "outside-region",
                                f"{b.kind} reaches ({px}, {py}) outside {region}",
                                b,
                            )
                        )
                        break
            if b.kind == "mark" and not allow_repeats and b.length > 0:
                key = tuple(sorted(((b.x0, b.y0), (b.x1, b.y1))))
                if key in seen:
                    violations.append(
                        Violation(
                            "repeat-burn",
                            f"segment {key[0]}->{key[1]} marked again at t={b.t0:.0f}us",
                            b,
                        )
                    )
                else:
                    seen[key] = b
        for name, code, args in self.unknown:
            violations.append(
                Violation("unknown-command", f"{name} 0x{code:04x} {args}")
            )
        return violations

    def assert_safe(self, **kwargs):
        violations = self.check(**kwargs)
        if violations:
            raise AssertionError(
                "Galvo simulator violations:\n" + "\n".join(str(v) for v in violations)
            )

    # ------------------------------------------------------------------
    # Internals
    # ------------------------------------------------------------------

    def _log(self, message):
        if self.channel is not None:
            self.channel(message)

    def _status(self):
        # Lists run instantly, so the board is always ready and never busy afterwards.
        return STATUS_READY

    @staticmethod
    def _words(w0=0, w1=0, w2=0, w3=0):
        return struct.pack("<4H", w0 & 0xFFFF, w1 & 0xFFFF, w2 & 0xFFFF, w3 & 0xFFFF)

    def _event(self, name, args=()):
        self.events.append((self.time_us, name, tuple(args)))

    def _single(self, words):
        from meerk40t.balormk import controller as c

        cmd, v1, v2, v3, v4, v5 = words
        name = c.single_command_lookup.get(cmd, None)
        status = self._status()
        if name is None:
            self.unknown.append(("single", cmd, (v1, v2, v3, v4, v5)))
            return self._words(0, 0, 0, status)
        self._event(name, (v1, v2, v3, v4, v5))
        b = self.board

        if cmd == c.GetSerialNo:
            return self.serial
        if cmd == c.GetVersion:
            return self._words(self.version[0], self.version[1], 0, status)
        if cmd == c.GetListStatus:
            bits = 0
            if self.executing:
                bits |= LIST_RUNNING
            if self.paused:
                bits |= LIST_PAUSED
            return self._words(0, 0, 0, bits)
        if cmd == c.GetPositionXY:
            return self._words(0, self.x, self.y, status)
        if cmd == c.ReadPort:
            return self._words(0, self.input_ports, 0, 0)
        if cmd == c.GetMarkCount:
            return self._words(
                0, self.mark_count & 0xFFFF, (self.mark_count >> 16) & 0xFFFF, status
            )
        if cmd == c.GetMarkTime:
            ms = int(self.time_us / 1000.0)
            return self._words(0, ms & 0xFFFF, (ms >> 16) & 0xFFFF, status)

        if cmd == c.EnableLaser:
            b.laser_enabled = True
        elif cmd == c.DisableLaser:
            b.laser_enabled = False
        elif cmd == c.ExecuteList:
            self.executing = True
            self._run_pending()
        elif cmd == c.StopList:
            self.paused = True
        elif cmd == c.RestartList:
            self.paused = False
            self._run_pending()
        elif cmd == c.StopExecute:
            self.executing = False
            self.paused = False
            self.pending.clear()
        elif cmd == c.ResetList:
            self.executing = False
            self.paused = False
            self.pending.clear()
        elif cmd == c.WritePort:
            b.ports = v1
        elif cmd == c.WriteAnalogPort1:
            b.analog_port_1 = v1
        elif cmd == c.WriteAnalogPort2:
            b.analog_port_2 = v1
        elif cmd == c.WriteAnalogPortX:
            b.analog_port_x = v1
        elif cmd == c.SetControlMode:
            b.control_mode = v1
        elif cmd == c.SetLaserMode:
            b.laser_mode = v1
        elif cmd == c.SetDelayMode:
            b.delay_mode = v1
        elif cmd == c.SetTiming:
            b.timing = v1
        elif cmd == c.SetStandby:
            b.standby = (v1, v2)
        elif cmd == c.SetFirstPulseKiller:
            b.first_pulse_killer = v1
        elif cmd == c.SetPwmHalfPeriod:
            b.pwm_half_period = v1
        elif cmd == c.SetPwmPulseWidth:
            b.pwm_pulse_width = v1
        elif cmd == c.Fiber_SetMo:
            b.fiber_mo = v1
        elif cmd == c.SetFpkParam2:
            b.fpk_param2 = (v1, v2, v3, v4)
        elif cmd == c.SetFlyRes:
            b.fly_res = (v1, v2, v3, v4)
        elif cmd == c.EnableZ:
            b.z_enabled = True
        elif cmd == c.DisableZ:
            b.z_enabled = False
        elif cmd == c.WriteCorTable:
            b.correction_table_enabled = bool(v1)
            b.correction_lines = []
            self._correction_cache = None
        elif cmd == c.WriteCorLine:
            if v3 == 0:
                b.correction_lines = []
            b.correction_lines.append((v1, v2))
            self._correction_cache = None
        elif cmd == c.GotoXY:
            self._move("jump", v1, v2, speed=None, laser=False)
        return self._words(0, 0, 0, status)

    def _receive_list(self, packet):
        self.lists_received += 1
        if self.executing and not self.paused:
            self._execute(packet, self.lists_received)
        else:
            self.pending.append(packet)

    def _run_pending(self):
        if not self.executing or self.paused:
            return
        first = self.lists_received - len(self.pending) + 1
        pending, self.pending = self.pending, []
        for offset, packet in enumerate(pending):
            self._execute(packet, first + offset)

    def _power_percent(self) -> Optional[float]:
        s = self.list_state
        if self.source == "fiber":
            if s.mark_current is None:
                return None
            power = s.mark_current * 100.0 / 0xFFF
        else:
            if s.power_ratio is None:
                return None
            frequency = self._frequency_khz()
            if not frequency:
                return None
            power = s.power_ratio * frequency / 200.0
            if self.power_invert:
                power = 100.0 - power
        return power

    def _frequency_khz(self) -> Optional[float]:
        s = self.list_state
        if self.source == "fiber":
            period = s.qswitch_period
            base = 20000.0
        else:
            period = s.mark_freq
            base = 10000.0
        if not period:
            return None
        return base / period

    def correction_table(self):
        """The uploaded correction table as signed (dx, dy), or None when none is active."""
        from meerk40t.balormk import corfile

        b = self.board
        if not b.correction_table_enabled or len(b.correction_lines) != corfile.CELLS:
            return None
        if self._correction_cache is None:
            self._correction_cache = corfile.decode_table(b.correction_lines)
        return self._correction_cache

    def mirror_position(self, x, y) -> Tuple[float, float]:
        """Where the board drives the mirrors for commanded (x, y): the correction table applied."""
        from meerk40t.balormk import corfile

        table = self.correction_table()
        if table is None:
            return float(x), float(y)
        return corfile.correct(table, x, y)

    def physical(self, x, y) -> Tuple[float, float]:
        """Where commanded (x, y) lands on the work surface, mm from the field centre."""
        mx, my = self.mirror_position(x, y)
        if self.distortion is not None:
            return self.distortion.physical(mx, my)
        scale = self.lens_size_mm / GALVO_FULL
        return (mx - 0x8000) * scale, (my - 0x8000) * scale

    def measure(self, x0, y0, x1, y1, tolerance=1.5) -> float:
        """
        Length in mm of the burned mark commanded from (x0, y0) to (x1, y1) (either direction), as a caliper
        would measure it on the work surface. Raises LookupError if no such mark was burned.
        """

        def near(ax, ay, bx, by):
            return abs(ax - bx) <= tolerance and abs(ay - by) <= tolerance

        for b in self.marks():
            if (near(b.x0, b.y0, x0, y0) and near(b.x1, b.y1, x1, y1)) or (
                near(b.x0, b.y0, x1, y1) and near(b.x1, b.y1, x0, y0)
            ):
                return b.physical_length
        raise LookupError(f"no mark burned from ({x0}, {y0}) to ({x1}, {y1})")

    def _move(self, kind, x, y, speed, laser, list_index=0):
        distance = math.hypot(x - self.x, y - self.y)
        if speed is None:
            duration = 0.0
        elif speed <= 0:
            duration = 0.0 if distance == 0 else math.inf
        else:
            duration = distance / speed * 1000.0  # speed is galvo units per ms
        t0 = self.time_us
        t1 = t0 + duration
        self.burns.append(
            Burn(
                kind=kind,
                t0=t0,
                t1=t1,
                x0=self.x,
                y0=self.y,
                x1=x,
                y1=y,
                laser=laser,
                power=self._power_percent() if laser else None,
                frequency=self._frequency_khz(),
                ports=self.board.ports,
                list_index=list_index,
                p0=self.physical(self.x, self.y),
                p1=self.physical(x, y),
            )
        )
        if duration != math.inf:
            self.time_us = t1
        self.x, self.y = x, y

    def _execute(self, packet, list_index):
        from meerk40t.balormk import controller as c

        self.lists_executed += 1
        s = self.list_state
        for i in range(0, len(packet), 12):
            cmd, v1, v2, v3, v4, v5 = struct.unpack("<6H", packet[i : i + 12])
            if cmd == c.listEndOfList:
                break
            if cmd == c.listJumpTo:
                if s.jump_delay > 0:
                    self.time_us += s.jump_delay
                self._move("jump", v1, v2, s.jump_speed, False, list_index)
            elif cmd == c.listMarkTo:
                self.time_us += max(0, s.laser_on_delay)
                speed = s.mark_speed if s.mark_speed is not None else 0
                self._move("mark", v1, v2, speed, True, list_index)
                self.time_us += max(0, s.laser_off_delay) + s.polygon_delay
                self.mark_count += 1
            elif cmd == c.listLaserOnPoint:
                duration = v1 * 10.0  # 10 us units
                self.burns.append(
                    Burn(
                        kind="dwell",
                        t0=self.time_us,
                        t1=self.time_us + duration,
                        x0=self.x,
                        y0=self.y,
                        x1=self.x,
                        y1=self.y,
                        laser=True,
                        power=self._power_percent(),
                        frequency=self._frequency_khz(),
                        ports=self.board.ports,
                        list_index=list_index,
                        p0=self.physical(self.x, self.y),
                        p1=self.physical(self.x, self.y),
                    )
                )
                self.time_us += duration
            elif cmd == c.listDelayTime:
                self.time_us += v1 * 10.0  # 10 us units
            elif cmd == c.listJumpSpeed:
                s.jump_speed = v1
            elif cmd == c.listMarkSpeed:
                s.mark_speed = v1
            elif cmd == c.listLaserOnDelay:
                s.laser_on_delay = _signed_delay(v1, v2)
            elif cmd == c.listLaserOffDelay:
                s.laser_off_delay = _signed_delay(v1, v2)
            elif cmd == c.listJumpDelay:
                s.jump_delay = _signed_delay(v1, v2)
            elif cmd == c.listPolygonDelay:
                s.polygon_delay = v1 * 10  # 10 us units
            elif cmd == c.listMarkCurrent:
                s.mark_current = v1
            elif cmd == c.listQSwitchPeriod:
                s.qswitch_period = v1
            elif cmd == c.listMarkFreq:
                s.mark_freq = v1
            elif cmd == c.listMarkPowerRatio:
                s.power_ratio = v1
            elif cmd == c.listSetCo2FPK:
                s.co2_fpk = (v1, v2)
            elif cmd == c.listFiberYLPMPulseWidth:
                s.pulse_width = v1
            elif cmd == c.listWritePort:
                self.board.ports = v1
            elif cmd == c.listReadyMark:
                self._event("listReadyMark")
            elif cmd in c.list_command_lookup:
                # Known to the controller, not modelled here: keep a record.
                self._event(c.list_command_lookup[cmd], (v1, v2, v3, v4, v5))
            else:
                self.unknown.append(("list", cmd, (v1, v2, v3, v4, v5)))
