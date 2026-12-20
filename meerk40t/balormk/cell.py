"""
Mark cell interface: lets an outside program (a vision "runner") drive a galvo marking cell.

The runner finds each part with a camera and tells MeerK40t where it is; MeerK40t holds the design, plans the job,
applies the galvo correction and drives the laser. The runner also switches the belt, through an output of the
LMC board, so that MeerK40t knows the belt state and can refuse to mark while it runs.

Protocol: newline-delimited JSON over TCP, one request and one reply per line, on 127.0.0.1 only. If the device
setting ``cell_token`` is not empty, every request must carry it as "token".

Requests ("cmd" plus arguments) and replies (always "ok", plus "error" when ok is false):

    {"cmd": "hello"}                                  -> {"ok": true, "protocol": 1, "device": "...", "belt": false}
    {"cmd": "teach", "x": 50, "y": 50, "angle": 0}    -> {"ok": true, "elements": 3}
        The design as it is now in the scene sits on a part at this pose (mm, degrees, scene coordinates).
    {"cmd": "place", "x": 61.2, "y": 48.9, "angle": 12.5}
        -> {"ok": true}   Moves the design onto a part at this pose. Absolute: relative to the taught pose,
                          never to the previous place, so nothing drifts.
    {"cmd": "run", "wait": true, "timeout": 60}       -> {"ok": true, "time_s": 1.23}
        Plans and marks the design. Refused while the belt is on. With wait, replies when the job is done.
    {"cmd": "status"}                                 -> {"ok": true, "state": "idle|running", "belt": false,
                                                          "placed": {...}, "taught": {...}}
    {"cmd": "abort"}                                  -> {"ok": true}   Belt off, then stops the job (estop).
    {"cmd": "io", "belt": true}                       -> {"ok": true, "belt": true}
        Switches the belt output (setting cell_belt_bit, default 4 = Out4; cell_belt_active_low inverts it).

Poses are in mm in MeerK40t's scene coordinates (as the rulers show them) and degrees clockwise on screen.
"""

import json
import math
import socket
import threading
import time

from meerk40t.core.units import UNITS_PER_MM
from meerk40t.svgelements import Matrix

PROTOCOL = 1
DEFAULT_PORT = 2082


class CellError(Exception):
    pass


class MarkCell:
    """The command logic, independent of the socket so it can be tested directly."""

    def __init__(self, service):
        self.service = service
        self.lock = threading.RLock()
        self.taught = None  # (x_mm, y_mm, angle_deg)
        self.originals = {}  # node -> original Matrix at teach time
        self.placed = None
        self.belt = False
        self.running = False
        self.last_time_s = None

    # ------------------------------------------------------------------
    # Dispatch
    # ------------------------------------------------------------------

    def handle(self, request: dict) -> dict:
        try:
            if not isinstance(request, dict):
                raise CellError("request must be a JSON object")
            token = self.service.setting(str, "cell_token", "")
            if token and request.get("token") != token:
                raise CellError("bad or missing token")
            cmd = request.get("cmd")
            method = getattr(self, f"cmd_{cmd}", None) if isinstance(cmd, str) else None
            if method is None:
                raise CellError(f"unknown command: {cmd!r}")
            with self.lock:
                reply = method(request)
            reply.setdefault("ok", True)
            return reply
        except CellError as e:
            return {"ok": False, "error": str(e)}
        except Exception as e:  # never let one request kill the server thread
            return {"ok": False, "error": f"{type(e).__name__}: {e}"}

    # ------------------------------------------------------------------
    # Commands
    # ------------------------------------------------------------------

    def cmd_hello(self, request):
        return {
            "protocol": PROTOCOL,
            "device": str(self.service.label),
            "belt": self.belt,
        }

    def cmd_status(self, request):
        return {
            "state": (
                "running"
                if self.running or not self.service.spooler.is_idle
                else "idle"
            ),
            "belt": self.belt,
            "taught": _pose_dict(self.taught),
            "placed": _pose_dict(self.placed),
            "last_time_s": self.last_time_s,
        }

    def cmd_teach(self, request):
        pose = _pose(request)
        elements = self.service.elements
        nodes = list(elements.elems())
        if not nodes:
            raise CellError("no design elements to teach")
        self.originals = {node: Matrix(node.matrix) for node in nodes}
        self.taught = pose
        self.placed = pose
        return {"elements": len(nodes)}

    def cmd_place(self, request):
        if self.taught is None:
            raise CellError("teach a reference pose first")
        if self.running:
            raise CellError("a job is running")
        pose = _pose(request)
        transform = pose_transform(self.taught, pose)
        elements = self.service.elements
        with elements.node_lock:
            for node, original in self.originals.items():
                if node.parent is None:
                    raise CellError("the design changed since teach; teach again")
                node.matrix = Matrix(original) * transform
                node.modified()
        self.placed = pose
        return {}

    def cmd_io(self, request):
        if "belt" not in request:
            raise CellError("io needs belt: true or false")
        on = bool(request["belt"])
        if on and self.running:
            raise CellError("a job is running")
        self.set_belt(on)
        return {"belt": self.belt}

    def cmd_run(self, request):
        if self.belt:
            raise CellError(
                "belt is on: switch it off and let the part settle before marking"
            )
        if self.running or not self.service.spooler.is_idle:
            raise CellError("a job is running")
        if not list(self.service.elements.elems()):
            raise CellError("no design elements")
        wait = bool(request.get("wait", True))
        timeout = float(request.get("timeout", 120.0))
        start = time.time()
        self.running = True
        try:
            self.service(
                "plan clear copy preprocess validate blob preopt optimize spool\n"
            )
            if not wait:
                return {"started": True}
            # The spooler runs the job in its own thread; it is done when the queue is empty again.
            while not self.service.spooler.is_idle:
                if time.time() - start > timeout:
                    raise CellError(f"job did not finish within {timeout} s")
                time.sleep(0.005)
        finally:
            if wait:
                self.running = False
        self.last_time_s = round(time.time() - start, 3)
        return {"time_s": self.last_time_s}

    def cmd_abort(self, request):
        # Belt off first: whatever else fails, the part must stop.
        self.set_belt(False)
        self.service("estop\n")
        self.running = False
        return {}

    # ------------------------------------------------------------------
    # Belt output
    # ------------------------------------------------------------------

    def set_belt(self, on):
        bit = int(self.service.setting(int, "cell_belt_bit", 4))
        active_low = bool(self.service.setting(bool, "cell_belt_active_low", False))
        con = self.service.driver.connection
        level = on != active_low
        if level:
            con.port_on(bit)
        else:
            con.port_off(bit)
        con.write_port()
        self.belt = on


def _pose(request):
    try:
        x = float(request["x"])
        y = float(request["y"])
        angle = float(request.get("angle", 0.0))
    except (KeyError, TypeError, ValueError):
        raise CellError("pose needs numbers x, y (mm) and optionally angle (degrees)")
    if not all(math.isfinite(v) for v in (x, y, angle)):
        raise CellError("pose values must be finite")
    return x, y, angle


def _pose_dict(pose):
    if pose is None:
        return None
    return {"x": pose[0], "y": pose[1], "angle": pose[2]}


def pose_transform(reference, pose) -> Matrix:
    """Matrix (scene units) that moves something at the reference pose to the given pose."""
    x0, y0, a0 = reference
    x1, y1, a1 = pose
    m = Matrix()
    m.post_translate(-x0 * UNITS_PER_MM, -y0 * UNITS_PER_MM)
    m.post_rotate(math.radians(a1 - a0))
    m.post_translate(x1 * UNITS_PER_MM, y1 * UNITS_PER_MM)
    return m


class CellServer:
    """Newline-delimited JSON server on 127.0.0.1 for MarkCell."""

    def __init__(self, cell: MarkCell, port=DEFAULT_PORT, host="127.0.0.1"):
        self.cell = cell
        self.host = host
        self.port = port
        self.sock = None
        self.thread = None
        self._stop = threading.Event()

    def start(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((self.host, self.port))
        self.port = self.sock.getsockname()[1]
        self.sock.listen(2)
        self.sock.settimeout(0.2)
        self.thread = threading.Thread(
            target=self._accept_loop, name=f"cell-{self.port}", daemon=True
        )
        self.thread.start()
        return self.port

    def stop(self):
        self._stop.set()
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                conn, _addr = self.sock.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            threading.Thread(target=self._serve, args=(conn,), daemon=True).start()

    def _serve(self, conn):
        with conn:
            reader = conn.makefile("r", encoding="utf-8", newline="\n")
            for line in reader:
                if self._stop.is_set():
                    return
                line = line.strip()
                if not line:
                    continue
                if len(line) > 65536:
                    reply = {"ok": False, "error": "request too long"}
                else:
                    try:
                        request = json.loads(line)
                    except ValueError:
                        reply = {"ok": False, "error": "not JSON"}
                    else:
                        reply = self.cell.handle(request)
                try:
                    conn.sendall((json.dumps(reply) + "\n").encode("utf-8"))
                except OSError:
                    return


def plugin(service, lifecycle):
    if lifecycle == "service":
        return "provider/device/balor"
    if lifecycle != "added":
        return
    _ = service._

    @service.console_option(
        "port", "p", type=int, default=DEFAULT_PORT, help=_("TCP port (127.0.0.1 only)")
    )
    @service.console_argument("action", type=str, help=_("start, stop or status"))
    @service.console_command(
        "cellserver",
        help="cellserver <start|stop|status> : "
        + _("Mark-cell interface for a vision runner"),
    )
    def cellserver(command, channel, _, action=None, port=DEFAULT_PORT, **kwargs):
        """
        cellserver start: listen on 127.0.0.1 (default port 2082) for a runner (newline-delimited JSON:
        hello, teach, place, run, status, abort, io). Set cell_token to require a token in every request.
        cellserver stop: close it.
        """
        server = getattr(service, "_cell_server", None)
        if action == "start":
            if server is not None:
                channel(
                    _("Cell server already listening on port {port}").format(
                        port=server.port
                    )
                )
                return
            cell = getattr(service, "_cell", None) or MarkCell(service)
            service._cell = cell
            server = CellServer(cell, port=port)
            try:
                server.start()
            except OSError as e:
                channel(
                    _("Could not start the cell server: {error}").format(error=str(e))
                )
                return
            service._cell_server = server
            channel(
                _("Cell server listening on 127.0.0.1:{port}").format(port=server.port)
            )
        elif action == "stop":
            if server is not None:
                server.stop()
                service._cell_server = None
            channel(_("Cell server stopped"))
        else:
            if server is None:
                channel(_("Cell server is not running"))
            else:
                channel(
                    _("Cell server listening on 127.0.0.1:{port}").format(
                        port=server.port
                    )
                )
