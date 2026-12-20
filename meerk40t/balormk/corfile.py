"""
Galvo field correction (.cor) files and calibration without EZCAD.

An LMC board corrects lens and mirror distortion with a 65 x 65 grid of (dx, dy) offsets in galvo units, uploaded
on connect (WriteCorTable then 4225 WriteCorLine). This module:

* reads and writes .cor files in both formats the controller reads (EZCAD's float "LMC1COR_1.0" and the older
  integer format), and validates them;
* applies a table to a point the way the board is assumed to (bilinear interpolation between grid points);
* models galvo field distortion (scale, pincushion/barrel, trapezoid) and fits that model to the 12 distances
  measured on MeerK40t's calibration burn (the cf_1 .. cf_12 settings);
* generates the correction table that cancels a fitted distortion.

What is known and what is assumed:
* File layouts, the 65 x 65 size and the sign/magnitude encoding of the words sent to the board come from the
  readers in controller.py (community reverse engineering).
* ASSUMED: grid point spacing is 1024 galvo units (65 points span the whole 0..0x10000 field); the first index in
  file order is the row (y) and the second the column (x); the board adds (dx, dy) to the commanded position and
  interpolates bilinearly. ``OUTER_AXIS`` holds the axis assumption so it can be flipped in one place. These need
  confirming on a real board, for example by uploading a table that only shifts one corner and burning a square.
* Files written here carry only the scale (galvo units per mm) in the float header; the other 62 header values
  EZCAD stores are left zero. Whether EZCAD accepts such a file is not verified.
"""

import math
import struct
from dataclasses import dataclass
from typing import List, Sequence, Tuple

GRID = 65
CELLS = GRID * GRID
STEP = 1024  # galvo units between grid points
CENTER = 0x8000
FIELD = 0x10000

# Which axis the outer loop of the file order walks. "y": entries go row by row (assumed).
OUTER_AXIS = "y"

FLOAT_LABEL = "LMC1COR_1.0"
LABEL_SIZE = 0x16
FLOAT_HEADER_SIZE = 0x1FA  # 2 bytes, then 63 doubles; double 43 is the scale
INT_HEADER_SIZE = 0xE  # 6 bytes, then the scale as one double
FLOAT_SCALE_INDEX = 43
FLOAT_FILE_SIZE = LABEL_SIZE + FLOAT_HEADER_SIZE + CELLS * 16
INT_FILE_SIZE = LABEL_SIZE + INT_HEADER_SIZE + CELLS * 8

# Calibration pattern (same geometry as balormk/gui/corscene.py cor_file_line_associated): 12 segments in units of
# the pattern half size, centred on 0x7FFF. Measured distance i belongs to setting cf_{i+1}.
PATTERN_CENTER = 0x7FFF
PATTERN_HALF = 0x6666
PATTERN_SEGMENTS = (
    ((-1, -1), (0, -1)),
    ((0, -1), (1, -1)),
    ((1, -1), (1, 0)),
    ((1, 0), (1, 1)),
    ((1, 1), (0, 1)),
    ((0, 1), (-1, 1)),
    ((-1, 1), (-1, 0)),
    ((-1, 0), (-1, -1)),
    ((-1.019, 0), (0, 0)),
    ((0, 0), (1.019, 0)),
    ((0, -1.019), (0, 0)),
    ((0, 0), (0, 1.019)),
)


class CorFileError(ValueError):
    """The file is not a usable correction file."""


@dataclass
class CorFile:
    table: List[Tuple[int, int]]  # CELLS signed (dx, dy) in galvo units, file order
    scale: float  # galvo units per mm, from the header
    kind: str  # "float" or "int"

    @property
    def lens_size_mm(self) -> float:
        return FIELD / self.scale if self.scale else 0.0


# ----------------------------------------------------------------------
# Encoding of single values as sent to the board
# ----------------------------------------------------------------------


def encode_value(value) -> int:
    """Signed offset to the board's 16-bit word: magnitude in the low 15 bits, 0x8000 for negative."""
    v = int(round(value))
    v = max(-0x7FFF, min(0x7FFF, v))
    return v if v >= 0 else (-v) | 0x8000


def decode_value(word) -> int:
    return -(word & 0x7FFF) if word & 0x8000 else word & 0x7FFF


def encode_table(table: Sequence[Tuple[float, float]]) -> List[List[int]]:
    return [[encode_value(dx), encode_value(dy)] for dx, dy in table]


def decode_table(words: Sequence[Tuple[int, int]]) -> List[Tuple[int, int]]:
    return [(decode_value(a), decode_value(b)) for a, b in words]


def blank_table() -> List[Tuple[int, int]]:
    return [(0, 0)] * CELLS


# ----------------------------------------------------------------------
# Files
# ----------------------------------------------------------------------


def read_cor(filename) -> CorFile:
    """Read and validate a .cor file. Raises OSError if it cannot be opened, CorFileError if it is not valid."""
    with open(filename, "rb") as f:
        data = f.read()
    return parse_cor(data)


def parse_cor(data: bytes) -> CorFile:
    if len(data) < LABEL_SIZE:
        raise CorFileError(f"correction file too short ({len(data)} bytes)")
    label = data[:LABEL_SIZE]
    try:
        decoded = label.decode("utf-16-le")
    except UnicodeDecodeError:
        decoded = ""
    table = []
    if decoded == FLOAT_LABEL:
        if len(data) < FLOAT_FILE_SIZE:
            raise CorFileError(
                f"float correction file truncated: {len(data)} bytes, expected {FLOAT_FILE_SIZE}"
            )
        header = struct.unpack_from("<63d", data, LABEL_SIZE + 2)
        scale = header[FLOAT_SCALE_INDEX]
        values = struct.unpack_from(
            f"<{CELLS * 2}d", data, LABEL_SIZE + FLOAT_HEADER_SIZE
        )
        for i in range(CELLS):
            dx, dy = values[2 * i], values[2 * i + 1]
            if not (math.isfinite(dx) and math.isfinite(dy)):
                raise CorFileError(
                    f"correction file has a non-finite value at entry {i}"
                )
            table.append((int(round(dx)), int(round(dy))))
        kind = "float"
    else:
        if len(data) < INT_FILE_SIZE:
            raise CorFileError(
                f"correction file truncated or not a correction file: {len(data)} bytes, expected {INT_FILE_SIZE}"
            )
        (scale,) = struct.unpack_from("<d", data, LABEL_SIZE + 6)
        values = struct.unpack_from(
            f"<{CELLS * 2}i", data, LABEL_SIZE + INT_HEADER_SIZE
        )
        table = [(values[2 * i], values[2 * i + 1]) for i in range(CELLS)]
        kind = "int"
    for dx, dy in table:
        if abs(dx) > 0x7FFF or abs(dy) > 0x7FFF:
            raise CorFileError(
                "correction file has an offset larger than the board accepts (32767)"
            )
    if not math.isfinite(scale) or scale < 0:
        raise CorFileError("correction file has an invalid scale")
    return CorFile(table=table, scale=scale, kind=kind)


def write_cor(filename, table: Sequence[Tuple[float, float]], scale: float):
    """Write a float format (LMC1COR_1.0) correction file. scale is galvo units per mm."""
    with open(filename, "wb") as f:
        f.write(cor_bytes(table, scale))


def cor_bytes(table: Sequence[Tuple[float, float]], scale: float) -> bytes:
    if len(table) != CELLS:
        raise ValueError(f"correction table needs {CELLS} entries, got {len(table)}")
    header = [0.0] * 63
    header[FLOAT_SCALE_INDEX] = float(scale)
    out = bytearray(FLOAT_LABEL.encode("utf-16-le"))
    out += b"\x00\x00"
    out += struct.pack("<63d", *header)
    flat = []
    for dx, dy in table:
        flat.append(float(max(-0x7FFF, min(0x7FFF, round(dx)))))
        flat.append(float(max(-0x7FFF, min(0x7FFF, round(dy)))))
    out += struct.pack(f"<{CELLS * 2}d", *flat)
    return bytes(out)


# ----------------------------------------------------------------------
# Applying a table
# ----------------------------------------------------------------------


def _index(col, row) -> int:
    if OUTER_AXIS == "y":
        return row * GRID + col
    return col * GRID + row


def table_at(table, col, row) -> Tuple[int, int]:
    return table[_index(col, row)]


def correct(table, x, y) -> Tuple[float, float]:
    """Position the board drives the mirrors to for commanded (x, y), with bilinear interpolation."""
    fx = min(max(x / STEP, 0.0), GRID - 1.0)
    fy = min(max(y / STEP, 0.0), GRID - 1.0)
    c0 = min(int(fx), GRID - 2)
    r0 = min(int(fy), GRID - 2)
    tx = fx - c0
    ty = fy - r0
    d00 = table_at(table, c0, r0)
    d10 = table_at(table, c0 + 1, r0)
    d01 = table_at(table, c0, r0 + 1)
    d11 = table_at(table, c0 + 1, r0 + 1)
    dx = (d00[0] * (1 - tx) + d10[0] * tx) * (1 - ty) + (
        d01[0] * (1 - tx) + d11[0] * tx
    ) * ty
    dy = (d00[1] * (1 - tx) + d10[1] * tx) * (1 - ty) + (
        d01[1] * (1 - tx) + d11[1] * tx
    ) * ty
    return x + dx, y + dy


# ----------------------------------------------------------------------
# Distortion model, fitting and table generation
# ----------------------------------------------------------------------


@dataclass
class Distortion:
    """
    Where a mirror position lands on the work surface, in mm from the field centre.

    With u, v the position relative to the centre in units of ``half`` galvo units:
        X = k * (sx * u * (1 + bx * v^2) + tx * u * v)
        Y = k * (sy * v * (1 + by * u^2) + ty * u * v)
    k is the nominal mm per u (half * lens_mm / 65536). sx, sy are scale errors (1.0 is exact), bx, by are
    pincushion (> 0) or barrel (< 0) bow of the lines along each axis, tx, ty are trapezoid (keystone) terms.
    """

    lens_mm: float
    sx: float = 1.0
    sy: float = 1.0
    bx: float = 0.0
    by: float = 0.0
    tx: float = 0.0
    ty: float = 0.0
    half: float = PATTERN_HALF
    center: float = CENTER

    @property
    def k(self) -> float:
        return self.half * self.lens_mm / FIELD

    def params(self):
        return [self.sx, self.sy, self.bx, self.by, self.tx, self.ty]

    def with_params(self, p):
        return Distortion(self.lens_mm, *p, half=self.half, center=self.center)

    def physical(self, x, y) -> Tuple[float, float]:
        u = (x - self.center) / self.half
        v = (y - self.center) / self.half
        px = self.k * (self.sx * u * (1 + self.bx * v * v) + self.tx * u * v)
        py = self.k * (self.sy * v * (1 + self.by * u * u) + self.ty * u * v)
        return px, py

    def inverse(self, px, py) -> Tuple[float, float]:
        """Mirror position that lands on (px, py) mm, by Newton's method."""
        x = self.center + px / self.k * self.half
        y = self.center + py / self.k * self.half
        h = 1.0
        for _ in range(30):
            fx, fy = self.physical(x, y)
            ex, ey = fx - px, fy - py
            if abs(ex) < 1e-9 and abs(ey) < 1e-9:
                break
            ax, ay = self.physical(x + h, y)
            bx_, by_ = self.physical(x, y + h)
            j11, j21 = (ax - fx) / h, (ay - fy) / h
            j12, j22 = (bx_ - fx) / h, (by_ - fy) / h
            det = j11 * j22 - j12 * j21
            if det == 0:
                break
            x -= (j22 * ex - j12 * ey) / det
            y -= (-j21 * ex + j11 * ey) / det
        return x, y


def pattern_points(half=PATTERN_HALF, center=PATTERN_CENTER):
    """The 12 calibration segments in galvo units, ((x0, y0), (x1, y1))."""
    return [
        (
            (center + half * a[0], center + half * a[1]),
            (center + half * b[0], center + half * b[1]),
        )
        for a, b in PATTERN_SEGMENTS
    ]


def predicted_distances(
    model: Distortion, half=PATTERN_HALF, center=PATTERN_CENTER
) -> List[float]:
    out = []
    for (x0, y0), (x1, y1) in pattern_points(half, center):
        ax, ay = model.physical(x0, y0)
        bx, by = model.physical(x1, y1)
        out.append(math.hypot(bx - ax, by - ay))
    return out


def fit_distortion(
    measured_mm: Sequence[float], lens_mm: float, half=PATTERN_HALF
) -> Distortion:
    """
    Fit the distortion model to the 12 measured lengths (mm, in cf_1 .. cf_12 order) of the calibration burn.

    The lengths are straight distances between each segment's end points, so the fit sees scale, bow and
    trapezoid; it cannot see a shift or a rotation of the whole field.
    """
    measured = [float(m) for m in measured_mm]
    if len(measured) != len(PATTERN_SEGMENTS):
        raise ValueError(f"need {len(PATTERN_SEGMENTS)} distances, got {len(measured)}")
    if any(not math.isfinite(m) or m <= 0 for m in measured):
        raise ValueError("every measured distance must be a positive number")
    model = Distortion(lens_mm, half=half, center=PATTERN_CENTER)
    p = model.params()
    n = len(p)
    for _ in range(50):
        current = model.with_params(p)
        r = [a - b for a, b in zip(predicted_distances(current, half), measured)]
        jac = []
        for i in range(n):
            q = list(p)
            q[i] += 1e-6
            rq = predicted_distances(model.with_params(q), half)
            jac.append([(rq[j] - (r[j] + measured[j])) / 1e-6 for j in range(len(r))])
        # Normal equations (J^T J) dp = -J^T r, solved by Gaussian elimination.
        a = [
            [sum(jac[i][k] * jac[j][k] for k in range(len(r))) for j in range(n)]
            for i in range(n)
        ]
        g = [-sum(jac[i][k] * r[k] for k in range(len(r))) for i in range(n)]
        for i in range(n):
            a[i][i] += 1e-12
        dp = _solve(a, g)
        p = [pi + di for pi, di in zip(p, dp)]
        if max(abs(d) for d in dp) < 1e-12:
            break
    return model.with_params(p)


def _solve(a, b):
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(m[r][col]))
        m[col], m[pivot] = m[pivot], m[col]
        if abs(m[col][col]) < 1e-30:
            continue
        for r in range(n):
            if r != col:
                f = m[r][col] / m[col][col]
                for c in range(col, n + 1):
                    m[r][c] -= f * m[col][c]
    return [m[i][n] / m[i][i] if abs(m[i][i]) > 1e-30 else 0.0 for i in range(n)]


def generate_table(model: Distortion) -> List[Tuple[int, int]]:
    """
    Correction table that cancels ``model``: commanded position g is driven to the mirror position that lands
    where an undistorted lens of ``model.lens_mm`` would put g.
    """
    table = [None] * CELLS
    per_mm = FIELD / model.lens_mm
    for row in range(GRID):
        for col in range(GRID):
            gx = min(col * STEP, FIELD - 1)
            gy = min(row * STEP, FIELD - 1)
            want_x = (gx - model.center) / per_mm
            want_y = (gy - model.center) / per_mm
            ox, oy = model.inverse(want_x, want_y)
            dx = max(-0x7FFF, min(0x7FFF, int(round(ox - gx))))
            dy = max(-0x7FFF, min(0x7FFF, int(round(oy - gy))))
            table[_index(col, row)] = (dx, dy)
    return table


def calibrate(measured_mm: Sequence[float], lens_mm: float, half=PATTERN_HALF):
    """Fit and generate in one step. Returns (model, table, scale in galvo units per mm)."""
    model = fit_distortion(measured_mm, lens_mm, half)
    return model, generate_table(model), FIELD / lens_mm
