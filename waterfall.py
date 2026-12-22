#!/usr/bin/env python3
"""ezqc waterfall viewer: live UVC line-scan modes (Y16 / GREY / YUYV, 2048x1 & 1024x512).

Requires PyQt6 and numpy, plus:
    Linux: v4l2-ctl (v4l-utils) for live capture & exposure
    macOS: Xcode Command Line Tools (clang) to auto-build macos_uvc.c (CoreMediaIO + IOKit)
    python3 -m venv --system-site-packages .venv && .venv/bin/pip install numpy
    .venv/bin/python waterfall.py                         # live, auto-detects the camera
    .venv/bin/python waterfall.py --mode grey-2048        # start in 2048x1 8-bit 465 l/s mode
    .venv/bin/python waterfall.py --file rec.y16          # replay a recording

Values are in the active mode's native scale:
    Y16:  0..8191 (0 = black ref, saturation ~6250; 2048x1 is 12-bit diff doubled)
    GREY: 0..255  (8-bit full range = Y16 >> 5, saturation ~195; ~2x faster)
    YUYV: 16..235 (BT.601 studio luma channel extracted from YUY2)

Flat-field: cover the sensor and press D (dark), light it evenly and press L (flat), then N
toggles the correction, which removes per-pixel sensitivity (PRNU) and illumination falloff.
Recordings are always raw. References are saved next to snapshots and reload with
--dark/--flat.

Keys: 1-6 switch mode   Space pause   A auto levels   C colour map   I invert   H flip X
      M max hold        X saturation  D dark ref      L flat ref     N flat-field
      F profile scale   +/- gamma     R record        S snapshot     0 reset zoom   Q quit
Mouse: wheel zooms horizontally, drag pans, double-click resets, hover reads out.
"""

import argparse
import collections
from dataclasses import dataclass
import datetime
import glob
import os
import subprocess
import sys
import threading
import time

import numpy as np
from PyQt6 import QtCore, QtGui, QtWidgets

SAT_RGB = 0xFFFF2020
REF_LINES = 64  # lines averaged for a dark or flat reference
IS_MACOS = sys.platform == "darwin"

_MACOS_HELPER_LOCK = threading.Lock()
_MACOS_HELPER_PATH: str | None = None


def _mono_font(pt: int = 8) -> QtGui.QFont:
    f = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont)
    f.setPointSize(pt)
    return f


def ensure_macos_helper() -> str:
    """Return path to the macOS CoreMediaIO/IOKit helper, compiling it if needed."""
    global _MACOS_HELPER_PATH
    with _MACOS_HELPER_LOCK:
        if _MACOS_HELPER_PATH and os.path.isfile(_MACOS_HELPER_PATH):
            return _MACOS_HELPER_PATH
        here = os.path.dirname(os.path.abspath(__file__))
        src = os.path.join(here, "macos_uvc.c")
        exe = os.path.join(here, "macos_uvc")
        need_build = not os.path.isfile(exe)
        if not need_build and os.path.isfile(src):
            need_build = os.path.getmtime(src) > os.path.getmtime(exe)
        if need_build:
            if not os.path.isfile(src):
                raise FileNotFoundError(f"missing {src}")
            cmd = [
                "clang", "-O2", "-Wall", "-Wextra", src,
                "-framework", "CoreFoundation",
                "-framework", "CoreMediaIO",
                "-framework", "CoreMedia",
                "-framework", "CoreVideo",
                "-framework", "IOKit",
                "-o", exe,
            ]
            subprocess.run(cmd, check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        _MACOS_HELPER_PATH = exe
        return exe


@dataclass(frozen=True)
class Mode:
    key: str
    label: str
    width: int
    frame_h: int
    v4l2_fmt: str
    bpp: int
    kind: str  # "y16" | "grey" | "yuyv"
    full_scale: int
    line_period_s: float

    @property
    def line_bytes(self) -> int:
        return self.width * self.bpp

    @property
    def line_rate(self) -> float:
        return 1.0 / self.line_period_s

    def sat_from_y16(self, y16_sat: int) -> int:
        if self.kind == "y16":
            return y16_sat
        if self.kind == "grey":
            return min(255, y16_sat >> 5)
        return min(235, 16 + (min(y16_sat, 8191) * 219) // 8191)


MODES: list[Mode] = [
    Mode("y16-2048",  "2048x1 Y16 (185 l/s)",    2048,   1, "Y16 ", 2, "y16",  8191, 0.00540),
    Mode("grey-2048", "2048x1 GREY (278 l/s)",   2048,   1, "GREY", 1, "grey",  255, 0.00360),
    Mode("yuyv-2048", "2048x1 YUYV (185 l/s)",   2048,   1, "YUYV", 2, "yuyv",  255, 0.00540),
    Mode("y16-1024",  "1024x512 Y16 (278 l/s)",  1024, 512, "Y16 ", 2, "y16",  8191, 0.00360),
    Mode("grey-1024", "1024x512 GREY (385 l/s)", 1024, 512, "GREY", 1, "grey",  255, 0.00260),
    Mode("yuyv-1024", "1024x512 YUYV (278 l/s)", 1024, 512, "YUYV", 2, "yuyv",  255, 0.00360),
]
MODE_BY_KEY = {m.key: m for m in MODES}


def get_exposure_ms(dev: str) -> float | None:
    try:
        if IS_MACOS:
            out = subprocess.check_output(
                [ensure_macos_helper(), "get-exp"],
                stderr=subprocess.DEVNULL, text=True, timeout=2.0,
            )
            tok = out.strip()
            return int(tok) * 0.1 if tok.isdigit() else None
        out = subprocess.check_output(
            ["v4l2-ctl", "-d", dev, "--get-ctrl=exposure_time_absolute"],
            stderr=subprocess.DEVNULL, text=True, timeout=2.0,
        )
        for tok in out.replace(":", " ").split():
            if tok.isdigit():
                return int(tok) * 0.1
    except Exception:
        pass
    return None


def set_exposure_ms(dev: str, ms: float) -> bool:
    units = max(5, min(1000, int(round(ms * 10))))
    try:
        if IS_MACOS:
            subprocess.run(
                [ensure_macos_helper(), "set-exp", str(units)],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True, timeout=2.0,
            )
            return True
        subprocess.run(
            ["v4l2-ctl", "-d", dev, f"--set-ctrl=exposure_time_absolute={units}"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True, timeout=2.0,
        )
        return True
    except Exception:
        return False

# Colour maps as key points (0..1 -> RGB 0..255), interpolated to 256 entries.
CMAPS = {
    "gray": [(0, (0, 0, 0)), (1, (255, 255, 255))],
    "inferno": [(0.0, (0, 0, 4)), (0.13, (31, 12, 72)), (0.25, (85, 15, 109)),
                (0.38, (136, 34, 106)), (0.5, (186, 54, 85)), (0.63, (227, 89, 51)),
                (0.75, (249, 140, 10)), (0.88, (249, 201, 50)), (1.0, (252, 255, 164))],
    "viridis": [(0.0, (68, 1, 84)), (0.13, (71, 44, 122)), (0.25, (59, 81, 139)),
                (0.38, (44, 113, 142)), (0.5, (33, 144, 141)), (0.63, (39, 173, 129)),
                (0.75, (92, 200, 99)), (0.88, (170, 220, 50)), (1.0, (253, 231, 37))],
}


def cmap_table(name, invert=False):
    pts = CMAPS[name]
    x = np.array([p[0] for p in pts])
    rgb = np.array([p[1] for p in pts], dtype=float)
    t = np.linspace(0, 1, 256)
    if invert:
        t = t[::-1]
    r, g, b = (np.interp(t, x, rgb[:, k]).astype(np.uint32) for k in range(3))
    return 0xFF000000 | (r << 16) | (g << 8) | b


def find_device():
    """Find the ezqc camera (V4L2 node on Linux, CoreMediaIO name on macOS)."""
    if IS_MACOS:
        try:
            out = subprocess.check_output(
                [ensure_macos_helper(), "find"],
                stderr=subprocess.DEVNULL, text=True, timeout=2.0,
            ).strip()
            return out or None
        except Exception:
            return None
    for node in sorted(glob.glob("/sys/class/video4linux/video*")):
        try:
            with open(os.path.join(node, "name")) as f:
                name = f.read().strip()
            with open(os.path.join(node, "index")) as f:
                index = f.read().strip()
        except OSError:
            continue
        if name == "ezqc line scan" and index == "0":
            return "/dev/" + os.path.basename(node)
    return None


class Source(threading.Thread):
    """Reads lines on a background thread into a deque; the GUI drains it."""

    def __init__(self, mode: Mode, device=None, path=None, rate=None, loop=False):
        super().__init__(daemon=True)
        self.mode = mode
        self.device, self.path, self.loop = device, path, loop
        self.rate = rate or mode.line_rate
        self.lines = collections.deque(maxlen=20000)
        self.status = "starting"
        self.active_device = device
        self.running = True
        self.proc = None

    def stop(self):
        self.running = False
        proc = self.proc
        if proc:
            try:
                if IS_MACOS:
                    proc.terminate()
                else:
                    proc.kill()
            except OSError:
                pass

    def _parse_line(self, buf: bytearray) -> np.ndarray:
        if self.mode.kind == "y16":
            return np.frombuffer(bytes(buf), dtype="<u2")
        if self.mode.kind == "grey":
            return np.frombuffer(bytes(buf), dtype=np.uint8).astype(np.uint16)
        return np.frombuffer(bytes(buf), dtype=np.uint8)[0::2].astype(np.uint16)

    def run(self):
        if self.path:
            self._replay()
            return
        while self.running:
            dev = self.device or find_device()
            if not dev:
                self.status = "camera not found, retrying"
                time.sleep(0.5)
                continue
            self.active_device = dev
            self._capture(dev)
            if self.running:
                time.sleep(0.5)  # device busy or unplugged: retry

    def _capture(self, dev):
        m = self.mode
        if IS_MACOS:
            try:
                helper = ensure_macos_helper()
            except Exception as exc:
                self.status = f"macos_uvc build failed: {exc}"
                self.running = False
                return
            cmd = [
                helper, "stream",
                "--device", dev,
                "--width", str(m.width),
                "--height", str(m.frame_h),
                "--fmt", m.kind,
            ]
        else:
            cmd = [
                "v4l2-ctl", "-d", dev,
                f"--set-fmt-video=width={m.width},height={m.frame_h},pixelformat={m.v4l2_fmt}",
                "--stream-mmap", "--stream-to=-",
            ]
        try:
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                         bufsize=0)
        except FileNotFoundError:
            self.status = "macos_uvc not found" if IS_MACOS else "v4l2-ctl not found"
            self.running = False
            return
        self.status = f"live {dev} [{m.key}]"
        line_bytes = m.line_bytes
        buf = bytearray(line_bytes)
        view = memoryview(buf)
        while self.running:
            got = 0
            while got < line_bytes:
                n = self.proc.stdout.readinto(view[got:])
                if not n:
                    break
                got += n
            if got < line_bytes:
                break
            self.lines.append(self._parse_line(buf))
        if self.proc.stdout:
            try:
                self.proc.stdout.close()
            except OSError:
                pass
        if IS_MACOS:
            try:
                rc = self.proc.wait(timeout=1.5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                rc = self.proc.wait()
        else:
            rc = self.proc.wait()
        self.proc = None
        if self.running:
            self.status = f"{dev}: stream ended (rc={rc})"

    def _replay(self):
        m = self.mode
        dtype = "<u2" if m.kind == "y16" else np.uint8
        data = np.fromfile(self.path, dtype=dtype)
        n = data.size // m.width
        if n == 0:
            self.status = "file holds no complete lines"
            return
        lines = data[: n * m.width].reshape(n, m.width).astype(np.uint16, copy=False)
        self.status = f"replay {os.path.basename(self.path)} [{m.key}] ({n} lines)"
        t0, i = time.monotonic(), 0
        while self.running:
            due = int((time.monotonic() - t0) * self.rate)
            while i < due and self.running:
                if i >= n:
                    if not self.loop:
                        self.status += " - end"
                        return
                    t0, i, due = time.monotonic(), 0, 0
                    break
                self.lines.append(lines[i])
                i += 1
            time.sleep(0.005)


class View:
    """Horizontal range shared by the waterfall and the profile."""

    def __init__(self, width: int, flip_x: bool = False):
        self.width = width
        self.flip_x = flip_x
        self.x0, self.x1 = 0.0, float(width)

    def set_width(self, width: int):
        self.width = width
        self.reset()

    def reset(self):
        self.x0, self.x1 = 0.0, float(self.width)

    def zoom(self, at, factor):
        span = min(self.width, max(32.0, (self.x1 - self.x0) * factor))
        x0 = at - (at - self.x0) * span / (self.x1 - self.x0)
        self.x0 = min(max(0.0, x0), self.width - span)
        self.x1 = self.x0 + span

    def pan(self, dx):
        span = self.x1 - self.x0
        self.x0 = min(max(0.0, self.x0 + dx), self.width - span)
        self.x1 = self.x0 + span

    def to_px(self, frac):
        if self.flip_x:
            return self.x1 - frac * (self.x1 - self.x0)
        return self.x0 + frac * (self.x1 - self.x0)

    def px_to_frac(self, px):
        span = max(self.x1 - self.x0, 1e-9)
        if self.flip_x:
            return (self.x1 - px) / span
        return (px - self.x0) / span


class Waterfall(QtWidgets.QWidget):
    hovered = QtCore.pyqtSignal(object)  # (x, row) or None
    view_changed = QtCore.pyqtSignal()

    def __init__(self, view, rows, mode: Mode):
        super().__init__()
        self.view, self.rows = view, rows
        self.width_px = mode.width
        self.lut = np.zeros(65536, dtype=np.uint32)
        self.transform = lambda lines: lines
        self.sat_level, self.show_sat = 6150, True
        self.cursor = None
        self.image = None
        self.rate = mode.line_rate
        self.drag = None
        self._alloc(mode.width)
        self.setMouseTracking(True)
        self.setMinimumHeight(200)

    def _alloc(self, width: int):
        # Each line is written twice, so rows [pos, pos+rows) are always contiguous, newest
        # first: raw values for readout, and colour-mapped pixels so only new lines are mapped.
        self.width_px = width
        self.raw = np.zeros((2 * self.rows, width), dtype=np.uint16)
        self.buf = np.zeros((2 * self.rows, width), dtype=np.uint16)
        self.rgb = np.zeros((2 * self.rows, width), dtype=np.uint32)
        self.pos, self.filled = self.rows, 0
        self.cursor = None
        self.image = None

    def reset_mode(self, mode: Mode, sat_level: int):
        self.sat_level = sat_level
        self.rate = mode.line_rate
        self._alloc(mode.width)
        self.update()

    def _colour(self, raw, disp):
        rgb = self.lut[disp]
        if self.show_sat:
            rgb[raw >= self.sat_level] = SAT_RGB
        return rgb

    def push(self, lines):
        lines = np.asarray(lines)
        disp = self.transform(lines)
        rgb = self._colour(lines, disp)
        for k in range(len(lines)):
            self.pos = self.pos - 1 if self.pos > 0 else self.rows - 1
            for r in (self.pos, self.pos + self.rows):
                self.raw[r], self.buf[r], self.rgb[r] = lines[k], disp[k], rgb[k]
        self.filled = min(self.rows, self.filled + len(lines))

    def recolour(self):
        self.rgb[:] = self._colour(self.raw, self.buf)

    def set_lut(self, lut):
        self.lut = lut
        self.recolour()

    def retransform(self):
        self.buf[:] = self.transform(self.raw)
        self.recolour()

    def recent_raw(self, n):
        return self.raw[self.pos:self.pos + min(n, self.filled)]

    def window(self):
        return self.buf[self.pos:self.pos + self.rows]

    def render(self):
        self._frame = self.rgb[self.pos:self.pos + self.rows]  # contiguous; kept alive for paint
        self.image = QtGui.QImage(self._frame.data, self.width_px, self.rows, self.width_px * 4,
                                  QtGui.QImage.Format.Format_RGB32)
        self.update()

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.fillRect(self.rect(), QtGui.QColor(0, 0, 0))
        if self.image is not None:
            zoomed = (self.view.x1 - self.view.x0) < self.width()
            p.setRenderHint(QtGui.QPainter.RenderHint.SmoothPixmapTransform, not zoomed)
            src = QtCore.QRectF(self.view.x0, 0, self.view.x1 - self.view.x0, self.rows)
            if self.view.flip_x:
                p.save()
                p.translate(self.width(), 0)
                p.scale(-1.0, 1.0)
                p.drawImage(QtCore.QRectF(self.rect()), self.image, src)
                p.restore()
            else:
                p.drawImage(QtCore.QRectF(self.rect()), self.image, src)
        if self.cursor is not None:
            x, row = self.cursor
            fx = self.view.px_to_frac(x + 0.5) * self.width()
            fy = (row + 0.5) / self.rows * self.height()
            p.setPen(QtGui.QPen(QtGui.QColor(90, 200, 255, 110), 1))
            p.drawLine(int(fx), 0, int(fx), self.height())
            p.drawLine(0, int(fy), self.width(), int(fy))
        # Time scale: seconds into the past, at the measured line rate.
        p.setPen(QtGui.QColor(255, 255, 255, 170))
        p.setFont(_mono_font(8))
        span_s = self.rows / max(self.rate, 1e-3)
        step = next(s for s in (0.05, 0.1, 0.25, 0.5, 1, 2, 5, 10, 30, 60, 1e9)
                    if span_s / s <= 8)
        t = step
        while t < span_s:
            y = int(t * self.rate / self.rows * self.height())
            p.drawLine(self.width() - 8, y, self.width(), y)
            p.drawText(self.width() - 60, y - 2, f"-{t:g} s")
            t += step

    def _locate(self, pos):
        x = int(self.view.to_px(pos.x() / max(self.width(), 1)))
        row = int(pos.y() / max(self.height(), 1) * self.rows)
        return min(max(x, 0), self.width_px - 1), min(max(row, 0), self.rows - 1)

    def mouseMoveEvent(self, e):
        if self.drag is not None:
            sign = -1.0 if self.view.flip_x else 1.0
            dx = sign * (self.drag - e.position().x()) / self.width() * (self.view.x1 - self.view.x0)
            self.view.pan(dx)
            self.drag = e.position().x()
            self.render()
            self.view_changed.emit()
        self.cursor = self._locate(e.position())
        self.hovered.emit(self.cursor)
        self.update()

    def leaveEvent(self, _):
        self.cursor = None
        self.hovered.emit(None)
        self.update()

    def mousePressEvent(self, e):
        self.drag = e.position().x()

    def mouseReleaseEvent(self, _):
        self.drag = None

    def mouseDoubleClickEvent(self, _):
        self.view.reset()
        self.render()
        self.view_changed.emit()

    def wheelEvent(self, e):
        at = self.view.to_px(e.position().x() / max(self.width(), 1))
        self.view.zoom(at, 0.8 if e.angleDelta().y() > 0 else 1.25)
        self.render()
        self.view_changed.emit()


class Profile(QtWidgets.QWidget):
    def __init__(self, view, full_scale_val: int):
        super().__init__()
        self.view = view
        self.line = self.hold = self.cursor_line = None
        self.cursor_x = None
        self.full_scale_val = full_scale_val
        self.lo, self.hi = 0, full_scale_val
        self.full_scale = False
        self.setMinimumHeight(140)

    def reset_mode(self, full_scale_val: int):
        self.full_scale_val = full_scale_val
        self.line = self.hold = self.cursor_line = None
        self.cursor_x = None
        self.lo, self.hi = 0, full_scale_val
        self.update()

    def _poly(self, data, ymax):
        x0, x1 = int(self.view.x0), int(np.ceil(self.view.x1))
        seg = data[x0:x1].astype(float)
        w, h = self.width(), self.height()
        if seg.size > w:  # min/max decimation keeps narrow features visible
            k = int(np.ceil(seg.size / w))
            seg = seg[: seg.size // k * k].reshape(-1, k)
            seg = np.stack([seg.min(1), seg.max(1)], 1).ravel()
        xs = np.linspace(w, 0, seg.size) if self.view.flip_x else np.linspace(0, w, seg.size)
        ys = h - 4 - seg / ymax * (h - 8)
        return QtGui.QPolygonF([QtCore.QPointF(a, b) for a, b in zip(xs, ys)])

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.fillRect(self.rect(), QtGui.QColor(18, 18, 22))
        if self.line is None:
            return
        min_span = 16.0 if self.full_scale_val <= 255 else 64.0
        ymax = self.full_scale_val if self.full_scale else max(
            min_span, self.hi * 1.15, float(self.line.max()) * 1.05)
        h = self.height()
        dash = QtGui.QPen(QtGui.QColor(120, 120, 140), 1, QtCore.Qt.PenStyle.DashLine)
        p.setPen(dash)
        for level in (self.lo, self.hi):
            y = h - 4 - level / ymax * (h - 8)
            p.drawLine(0, int(y), self.width(), int(y))
        for data, colour in ((self.hold, (255, 120, 60)), (self.cursor_line, (90, 200, 255)),
                             (self.line, (235, 235, 235))):
            if data is not None:
                p.setPen(QtGui.QPen(QtGui.QColor(*colour), 1))
                p.drawPolyline(self._poly(data, ymax))
        if self.cursor_x is not None:
            fx = self.view.px_to_frac(self.cursor_x + 0.5)
            p.setPen(QtGui.QColor(90, 200, 255, 160))
            p.drawLine(int(fx * self.width()), 0, int(fx * self.width()), h)
        p.setPen(QtGui.QColor(200, 200, 200))
        p.setFont(_mono_font(8))
        x_lo, x_hi = int(self.view.x0), int(self.view.x1) - 1
        x_lbl = f"{x_hi}..{x_lo} (R->L)" if self.view.flip_x else f"{x_lo}..{x_hi}"
        p.drawText(6, 14, f"y 0..{ymax:.0f}{' (F: full scale)' if self.full_scale else ''}"
                          f"   x {x_lbl}"
                          "   white: latest  blue: cursor row  orange: max hold")


class Main(QtWidgets.QMainWindow):
    def __init__(self, source: Source, rows, sat=6150, dark=None, flat=None,
                 device=None, replay_path=None, flip_x=False):
        super().__init__()
        self.source = source
        self.mode = source.mode
        self.device_arg = device
        self.replay_path = replay_path
        self.y16_sat = sat
        self.view = View(self.mode.width, flip_x=flip_x)
        self.wf = Waterfall(self.view, rows, self.mode)
        self.profile = Profile(self.view, self.mode.full_scale)
        self.paused = False
        self.record = None
        self.recorded = 0
        self.lines_seen = 0
        self.last_line = 0.0
        self.rate_t, self.rate_n = time.monotonic(), 0
        self.hover = None
        self.latest = None
        self.auto_lo = self.auto_hi = None  # set from the first data, then tracked
        self.dark, self.flat, self.gain = None, None, None
        self.wf.sat_level = self.mode.sat_from_y16(sat)
        self._update_title()

        bar = self.addToolBar("controls")
        bar.setMovable(False)

        self.mode_box = QtWidgets.QComboBox()
        for m in MODES:
            self.mode_box.addItem(m.label, m.key)
        self.mode_box.setCurrentIndex(MODES.index(self.mode))
        self.mode_box.setEnabled(replay_path is None)
        bar.addWidget(self.mode_box)

        self.exp_box = QtWidgets.QDoubleSpinBox(
            minimum=0.5, maximum=100.0, singleStep=0.1, decimals=1,
            value=2.2, prefix="exp ", suffix=" ms",
        )
        self.exp_box.setKeyboardTracking(False)
        self.exp_box.setEnabled(replay_path is None)
        if replay_path is None:
            dev = device or find_device()
            if dev:
                cur_exp = get_exposure_ms(dev)
                if cur_exp is not None:
                    self.exp_box.setValue(cur_exp)
        bar.addWidget(self.exp_box)
        bar.addSeparator()

        self.auto = QtWidgets.QCheckBox("Auto levels")
        self.auto.setChecked(True)
        self.lo = QtWidgets.QSpinBox(maximum=self.mode.full_scale, prefix="black ")
        self.hi = QtWidgets.QSpinBox(maximum=self.mode.full_scale, prefix="white ",
                                     value=min(1000, self.mode.full_scale))
        self.gamma = QtWidgets.QDoubleSpinBox(minimum=0.2, maximum=4.0, singleStep=0.1,
                                              value=1.0, prefix="gamma ")
        self.cmap = QtWidgets.QComboBox()
        self.cmap.addItems(list(CMAPS))
        self.invert = QtWidgets.QCheckBox("Invert")
        self.flip_x = QtWidgets.QCheckBox("Flip X")
        self.flip_x.setChecked(flip_x)
        self.hold = QtWidgets.QCheckBox("Max hold")
        self.sat = QtWidgets.QCheckBox(f"Sat ≥{self.wf.sat_level}")
        self.sat.setChecked(True)
        self.ff = QtWidgets.QCheckBox("Flat-field")
        self.ff.setEnabled(False)
        for w in (self.auto, self.lo, self.hi, self.gamma, self.cmap, self.invert, self.flip_x,
                  self.hold, self.sat):
            bar.addWidget(w)
        bar.addSeparator()
        bar.addAction("Dark ref", self.capture_dark)
        bar.addAction("Flat ref", self.capture_flat)
        bar.addWidget(self.ff)
        bar.addSeparator()
        for text, slot in (("Pause", self.toggle_pause), ("Record", self.toggle_record),
                           ("Snapshot", self.snapshot)):
            bar.addAction(text, slot)

        split = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        split.addWidget(self.wf)
        split.addWidget(self.profile)
        split.setSizes([600, 180])
        self.setCentralWidget(split)
        self.status = QtWidgets.QLabel()
        self.statusBar().addWidget(self.status, 1)

        self.mode_box.currentIndexChanged.connect(self._on_mode_box)
        self.exp_box.valueChanged.connect(self._on_exposure_changed)
        for w in (self.lo, self.hi, self.gamma):
            w.valueChanged.connect(self.levels_changed)
        self.cmap.currentIndexChanged.connect(self.rebuild_lut)
        self.invert.toggled.connect(self.rebuild_lut)
        self.flip_x.toggled.connect(self.toggle_flip_x)
        self.auto.toggled.connect(self.rebuild_lut)
        self.hold.toggled.connect(lambda on: setattr(self.profile, "hold", None))
        self.sat.toggled.connect(self.toggle_sat)
        self.ff.toggled.connect(self.apply_correction)
        if dark is not None and dark.shape == (self.mode.width,):
            self.dark = dark
        if flat is not None and flat.shape == (self.mode.width,):
            self.flat = flat
            self.update_gain()
            self.ff.setChecked(self.gain is not None)  # a reference given on the CLI is meant to be used
        self.wf.hovered.connect(self.on_hover)
        self.wf.view_changed.connect(self.profile.update)
        self.rebuild_lut()

        self.timer = QtCore.QTimer(self, interval=16, timeout=self.tick)
        self.timer.start()
        self.resize(1500, 860)

    def _update_title(self):
        self.setWindowTitle(f"ezqc waterfall - {self.mode.label}")

    def _on_mode_box(self, idx: int):
        key = self.mode_box.itemData(idx)
        if key and key != self.mode.key:
            self.switch_mode(key)

    def _on_exposure_changed(self, ms: float):
        dev = self.source.active_device or self.device_arg or find_device()
        if not dev:
            return
        if set_exposure_ms(dev, ms):
            self.statusBar().showMessage(f"exposure set to {ms:.1f} ms", 2500)
        else:
            self.statusBar().showMessage(f"failed to set exposure on {dev}", 3000)

    def switch_mode(self, key: str):
        if self.replay_path is not None or key not in MODE_BY_KEY:
            return
        new_mode = MODE_BY_KEY[key]
        if new_mode == self.mode:
            return
        if self.record:
            self.toggle_record()

        # Stop old stream and wait for ffmpeg to release the V4L2 node before reopening.
        self.source.stop()
        self.source.join(timeout=2.0)

        old_mode = self.mode
        self.mode = new_mode
        self._update_title()

        idx = MODES.index(new_mode)
        if self.mode_box.currentIndex() != idx:
            self.mode_box.blockSignals(True)
            self.mode_box.setCurrentIndex(idx)
            self.mode_box.blockSignals(False)

        if old_mode.width != new_mode.width or old_mode.kind != new_mode.kind:
            self.dark = self.flat = self.gain = None
            self.ff.blockSignals(True)
            self.ff.setChecked(False)
            self.ff.setEnabled(False)
            self.ff.blockSignals(False)
            self.wf.transform = lambda lines: lines

        sat_level = new_mode.sat_from_y16(self.y16_sat)
        self.sat.setText(f"Sat ≥{sat_level}")
        self.lo.blockSignals(True)
        self.hi.blockSignals(True)
        self.lo.setMaximum(new_mode.full_scale)
        self.hi.setMaximum(new_mode.full_scale)
        self.lo.setValue(0)
        self.hi.setValue(new_mode.full_scale)
        self.lo.blockSignals(False)
        self.hi.blockSignals(False)

        self.view.set_width(new_mode.width)
        self.wf.reset_mode(new_mode, sat_level)
        self.profile.reset_mode(new_mode.full_scale)
        self.auto_lo = self.auto_hi = None
        self.latest = None
        self.hover = None
        self.lines_seen = 0
        self.rate_t, self.rate_n = time.monotonic(), 0
        self.rebuild_lut()

        self.source = Source(new_mode, device=self.device_arg)
        self.source.start()
        self.statusBar().showMessage(f"switched to {new_mode.label}", 3000)

    # --- flat-field ------------------------------------------------------------------
    def capture_ref(self):
        recent = self.wf.recent_raw(REF_LINES)
        if len(recent) < REF_LINES // 2:
            self.statusBar().showMessage("not enough lines yet for a reference", 3000)
            return None
        return recent.astype(np.float32).mean(axis=0)

    def capture_dark(self):
        ref = self.capture_ref()
        if ref is not None:
            self.dark = ref
            self.statusBar().showMessage(f"dark reference: mean {ref.mean():.1f}", 4000)
            self.update_gain()

    def capture_flat(self):
        ref = self.capture_ref()
        if ref is not None:
            self.flat = ref
            sat = np.count_nonzero(ref >= self.wf.sat_level)
            msg = f"flat reference: mean {ref.mean():.0f}"
            if sat:
                msg += f", WARNING {sat} px saturated - lower the light"
            self.statusBar().showMessage(msg, 6000)
            self.update_gain()

    def update_gain(self):
        if self.flat is None:
            return
        dark = self.dark if self.dark is not None else np.zeros(self.mode.width, np.float32)
        span = self.flat - dark
        # Pixels with almost no flat signal (dead, or outside the lit area) are left at unit
        # gain rather than amplified into noise.
        floor = 2.0 if self.mode.full_scale <= 255 else 8.0
        good = span > max(floor, 0.05 * float(np.median(span)))
        self.gain = np.where(good, float(np.median(span[good])) / np.where(good, span, 1), 1.0
                             ).astype(np.float32) if good.any() else None
        self.ff.setEnabled(self.gain is not None)
        if self.ff.isChecked():
            self.apply_correction(True)

    def apply_correction(self, on):
        if on and self.gain is not None:
            dark = self.dark if self.dark is not None else np.zeros(self.mode.width, np.float32)
            gain = self.gain
            hi_clip = self.mode.full_scale
            self.wf.transform = lambda lines: np.clip(
                (lines.astype(np.float32) - dark) * gain, 0, hi_clip).astype(np.uint16)
        else:
            self.wf.transform = lambda lines: lines
        self.wf.retransform()
        self.auto_lo = None  # re-seed auto levels for the new value range
        if self.auto.isChecked():
            self.update_auto_levels()
        self.rebuild_lut()

    def toggle_sat(self, on):
        self.wf.show_sat = on
        self.wf.recolour()
        self.wf.render()

    def toggle_flip_x(self, on):
        self.view.flip_x = on
        self.wf.update()
        self.profile.update()

    # --- display mapping -------------------------------------------------------------
    def levels(self):
        if self.auto.isChecked() and self.auto_lo is not None:
            return self.auto_lo, self.auto_hi
        return float(self.lo.value()), float(self.hi.value())

    def levels_changed(self):
        if not self.auto.isChecked():
            self.rebuild_lut()

    def rebuild_lut(self):
        lo, hi = self.levels()
        hi = max(hi, lo + 4)
        t = np.clip((np.arange(65536, dtype=np.float32) - lo) / (hi - lo), 0, 1)
        t **= 1.0 / self.gamma.value()
        self.wf.set_lut(cmap_table(self.cmap.currentText(), self.invert.isChecked())[
            (t * 255).astype(np.uint8)])
        self.profile.lo, self.profile.hi = lo, hi
        self.wf.render()
        self.profile.update()

    def update_auto_levels(self):
        n = min(self.wf.filled, 128)  # ~0.5 s of recent lines
        if n == 0:
            return
        sample = self.wf.window()[:n:2, ::2]
        lo, hi = np.percentile(sample, (0.5, 99.8))
        min_span = 8 if self.mode.full_scale <= 255 else 32
        hi = max(hi, lo + min_span)
        if self.auto_lo is None:  # first data: lock on immediately
            self.auto_lo, self.auto_hi = float(lo), float(hi)
        else:
            a = 0.5  # smoothing, so levels do not pump on every line
            self.auto_lo += a * (lo - self.auto_lo)
            self.auto_hi += a * (hi - self.auto_hi)
        self.lo.blockSignals(True)
        self.hi.blockSignals(True)
        self.lo.setValue(int(self.auto_lo))
        self.hi.setValue(int(self.auto_hi))
        self.lo.blockSignals(False)
        self.hi.blockSignals(False)

    # --- main loop -------------------------------------------------------------------
    def tick(self):
        batch = []
        q = self.source.lines
        while q:
            batch.append(q.popleft())
        now = time.monotonic()
        if batch:
            self.lines_seen += len(batch)
            self.last_line = now
            self.rate_n += len(batch)
            self.latest = batch[-1]
            if self.record:
                rec_dtype = "<u2" if self.mode.kind == "y16" else np.uint8
                self.record.write(np.asarray(batch, dtype=rec_dtype).tobytes())
                self.recorded += len(batch)
            if self.hold.isChecked():
                m = np.max(batch, axis=0)
                self.profile.hold = m if self.profile.hold is None else np.maximum(
                    self.profile.hold, m)
            if not self.paused:
                self.wf.push(batch)
                self.profile.line = self.wf.window()[0].copy()
                if self.auto.isChecked() and self.auto_lo is None and self.wf.filled >= 8:
                    self.update_auto_levels()
                    self.rebuild_lut()
        rate_window = 1.5 if self.mode.frame_h > 1 else 0.25
        if now - self.rate_t >= rate_window:
            self.wf.rate = 0.7 * self.wf.rate + 0.3 * (self.rate_n / (now - self.rate_t)) \
                if self.rate_n else self.wf.rate
            self.rate_t, self.rate_n = now, 0
            if self.auto.isChecked() and not self.paused:
                self.update_auto_levels()
                self.rebuild_lut()
        if batch and not self.paused:
            self.wf.render()
            self.profile.update()
        self.update_status()

    def update_status(self):
        live = time.monotonic() - self.last_line < 2.0
        parts = [self.source.status, f"{self.wf.rate:6.1f} lines/s" if live else "no data"]
        if self.latest is not None:
            l = self.latest
            sat = np.count_nonzero(l >= self.wf.sat_level) / self.mode.width * 100
            parts.append(f"raw min {l.min()} mean {l.mean():.0f} max {l.max()}  "
                         f"saturated {sat:.1f}%")
        if self.hover is not None:
            x, row = self.hover
            raw = int(self.wf.raw[self.wf.pos + row, x])
            shown = int(self.wf.window()[row, x])
            val = f"raw {raw}" + (f" corrected {shown}" if self.ff.isChecked() else "")
            parts.append(f"x {x}  t -{row / max(self.wf.rate, 1e-3) * 1000:.0f} ms  {val}")
        if self.ff.isChecked():
            parts.append("FLAT-FIELD")
        if self.paused:
            parts.append("PAUSED")
        if self.record:
            parts.append(f"REC {self.recorded} lines")
        self.status.setText("   |   ".join(parts))

    def on_hover(self, where):
        self.hover = where
        if where is None:
            self.profile.cursor_x = self.profile.cursor_line = None
        else:
            x, row = where
            self.profile.cursor_x = x
            self.profile.cursor_line = self.wf.window()[row].copy()
        self.profile.update()

    # --- actions ---------------------------------------------------------------------
    def toggle_pause(self):
        self.paused = not self.paused

    def toggle_record(self):
        if self.record:
            self.record.close()
            self.record = None
            return
        ext = "y16" if self.mode.kind == "y16" else "y8"
        name = datetime.datetime.now().strftime(f"ezqc_%Y%m%d_%H%M%S_{self.mode.key}.{ext}")
        self.record = open(name, "wb")
        self.recorded = 0
        fmt_desc = "u16le" if self.mode.kind == "y16" else "u8"
        self.statusBar().showMessage(
            f"recording raw {self.mode.width} x {fmt_desc} lines to {name}", 4000)

    def snapshot(self):
        stamp = datetime.datetime.now().strftime(f"ezqc_%Y%m%d_%H%M%S_{self.mode.key}")
        rows = max(self.wf.filled, 1)
        data = self.wf.window()[:rows]
        scale = 8 if self.mode.kind == "y16" else 257
        scaled = np.ascontiguousarray(np.minimum(data.astype(np.uint32) * scale, 65535)
                                      .astype(np.uint16))
        img16 = QtGui.QImage(scaled.data, self.mode.width, rows, self.mode.width * 2,
                             QtGui.QImage.Format.Format_Grayscale16)
        img16.save(f"{stamp}_raw16.png")
        for name, ref in (("dark", self.dark), ("flat", self.flat)):
            if ref is not None:
                np.save(f"{stamp}_{name}.npy", ref)
        self.grab().save(f"{stamp}_view.png")
        self.statusBar().showMessage(
            f"saved {stamp}_raw16.png (values x{scale}) and {stamp}_view.png", 4000)

    def keyPressEvent(self, e):
        k, K = e.key(), QtCore.Qt.Key
        if K.Key_1 <= k <= K.Key_6 and self.replay_path is None:
            idx = int(k - K.Key_1)
            if idx < len(MODES):
                self.switch_mode(MODES[idx].key)
            return
        if k == K.Key_Space:
            self.toggle_pause()
        elif k == K.Key_A:
            self.auto.toggle()
        elif k == K.Key_C:
            self.cmap.setCurrentIndex((self.cmap.currentIndex() + 1) % self.cmap.count())
        elif k == K.Key_I:
            self.invert.toggle()
        elif k == K.Key_H:
            self.flip_x.toggle()
        elif k == K.Key_M:
            self.hold.toggle()
        elif k in (K.Key_Plus, K.Key_Equal):
            self.gamma.setValue(self.gamma.value() + 0.1)
            self.rebuild_lut()
        elif k == K.Key_Minus:
            self.gamma.setValue(self.gamma.value() - 0.1)
            self.rebuild_lut()
        elif k == K.Key_X:
            self.sat.toggle()
        elif k == K.Key_D:
            self.capture_dark()
        elif k == K.Key_L:
            self.capture_flat()
        elif k == K.Key_N:
            if self.ff.isEnabled():
                self.ff.toggle()
        elif k == K.Key_F:
            self.profile.full_scale = not self.profile.full_scale
            self.profile.update()
        elif k == K.Key_R:
            self.toggle_record()
        elif k == K.Key_S:
            self.snapshot()
        elif k in (K.Key_0, K.Key_Home):
            self.view.reset()
            self.wf.render()
            self.profile.update()
        elif k == K.Key_Q:
            self.close()

    def closeEvent(self, e):
        self.source.stop()
        self.source.join(timeout=2.0)
        if self.record:
            self.record.close()
        super().closeEvent(e)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--device", help="V4L2 node (Linux) or camera name (macOS) (default: find 'ezqc line scan')")
    ap.add_argument("--mode", choices=list(MODE_BY_KEY), default="y16-2048",
                    help="camera capture / replay mode (default: y16-2048)")
    ap.add_argument("--file", help="replay a raw recording (u16le for y16, u8 for grey/yuyv)")
    ap.add_argument("--rate", type=float, help="replay lines/s (default: mode's camera rate)")
    ap.add_argument("--loop", action="store_true", help="loop the replay")
    ap.add_argument("--rows", type=int, default=1000, help="waterfall history in lines")
    ap.add_argument("--sat", type=int, default=6150,
                    help="Y16 raw value treated as saturated (scaled for 8-bit modes; default 6150)")
    ap.add_argument("--dark", help="dark reference .npy (from a snapshot)")
    ap.add_argument("--flat", help="flat reference .npy (from a snapshot)")
    ap.add_argument("--flip-x", action="store_true", help="display X axis right-to-left (R -> L)")
    ap.add_argument("--screenshot", metavar="PNG", help=argparse.SUPPRESS)
    ap.add_argument("--after", type=float, default=3.0, help=argparse.SUPPRESS)
    args = ap.parse_args()

    mode = MODE_BY_KEY[args.mode]
    app = QtWidgets.QApplication(sys.argv)
    source = Source(mode, device=args.device, path=args.file, rate=args.rate, loop=args.loop)
    source.start()
    load = lambda f: np.load(f).astype(np.float32) if f else None
    win = Main(source, args.rows, args.sat, load(args.dark), load(args.flat),
               device=args.device, replay_path=args.file, flip_x=args.flip_x)
    win.show()
    if args.screenshot:  # non-interactive check: grab the window after a delay and exit
        def shoot():
            win.grab().save(args.screenshot)
            print(win.status.text())
            app.quit()
        QtCore.QTimer.singleShot(int(args.after * 1000), shoot)
    code = app.exec()
    win.source.stop()
    win.source.join(timeout=2.0)
    sys.exit(code)


if __name__ == "__main__":
    main()
