#!/usr/bin/env python3
"""
UTi690B Thermal Studio — Live 192x256 Per-Pixel Radiometric Viewer,
S-Curve Histogram Contrast Lab & Thermal Oscilloscope.

Streams calibrated 16-bit per-pixel temperatures directly from the running
UTi690B / UTi260B over its external USB-C CDC-ACM console (~24 FPS) without
interrupting the camera's onboard LCD, buttons, or auto-NUC.

Raw pixel formula (verified against V1.2.28 irayRaw @ 0x0012ce54):
    T_celsius = raw_u16 / 16.0 - 273.15   (0.0625 C resolution)
"""

import array
import csv
import ctypes
import fcntl
import glob
import gzip
import json
import math
import os
import select
import signal
import socket
import struct
import sys
import termios
import threading
import time
from collections import deque
from datetime import datetime

import gi
gi.require_version("Gtk", "3.0")
gi.require_version("Gdk", "3.0")
from gi.repository import Gdk, GdkPixbuf, GLib, Gtk
try:
    from gi.repository import GLibUnix
except Exception:
    GLibUnix = None
import cairo
from PIL import Image

# Native orientation of irayRaw in UTi260B_Thermal (.bss @ 0x0012ce54)
NATIVE_W = 192
NATIVE_H = 256
RAW_OFFSET = 3668       # 1232468 - 300 * 4096
RAW_BYTES = 98304       # 192 * 256 * 2
CHUNK_BYTES = 102400    # 25 * 4096
FRAME_MAGIC = b"IRAYF001"
REC_MAGIC = b"UTIRAY01"

DEFAULT_OUT_DIR = os.path.expanduser("~/Pictures/UTi690B_Thermal")
CONFIG_DIR = os.path.expanduser("~/.config/uti690b-studio")
PRESETS_FILE = os.path.join(CONFIG_DIR, "presets.json")
LAST_STATE_FILE = os.path.join(CONFIG_DIR, "last_state.json")
MAX_HISTORY_SAMPLES = 180000  # ~2+ hours @ 24 FPS

# Optional native C99 float32 LWIR optical deconvolution + DDE + upscaling kernel
ENHANCE_LIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "libthermal_enhance.so")
ENHANCE_LIB = None
try:
    if os.path.exists(ENHANCE_LIB_PATH):
        _lib = ctypes.CDLL(ENHANCE_LIB_PATH)
        _lib.enhance_thermal_frame.argtypes = [
            ctypes.c_void_p, ctypes.c_int, ctypes.c_int,
            ctypes.c_void_p, ctypes.c_int,
            ctypes.c_float, ctypes.c_float, ctypes.c_int, ctypes.c_float, ctypes.c_float,
            ctypes.c_int, ctypes.c_float, ctypes.c_float,
            ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int, ctypes.c_float, ctypes.c_void_p,
        ]
        _lib.enhance_thermal_frame.restype = None
        if hasattr(_lib, "decode_delta_u16"):
            _lib.decode_delta_u16.argtypes = [
                ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_int,
            ]
            _lib.decode_delta_u16.restype = ctypes.c_int
        ENHANCE_LIB = _lib
except Exception:
    ENHANCE_LIB = None

# Decon sub-presets: (id, label, scale, temporal_3dnr, spatial_bilat, deconv_iters, psf_sigma, dde_gain)
ENHANCE_PRESETS = [
    ("off", "Off (Raw 192×256 Sensor)", 1, 0.0, 0.0, 0, 0.85, 0.0),
    ("deconv_pure", "Pure Optical Deconv (3DNR Only, No Blur)", 3, 0.55, 0.0, 4, 0.85, 0.0),
    ("balanced", "Balanced Optical Deconv + DDE (3×)", 3, 0.55, 0.25, 4, 0.85, 0.90),
    ("pcb", "PCB Micro-Detail Deconv + DDE (3×)", 3, 0.65, 0.20, 5, 0.90, 1.50),
    ("max4x", "Max 4× Scientific Detail", 4, 0.70, 0.25, 6, 0.95, 1.80),
    ("custom", "Custom Settings", None, None, None, None, None, None),
]

# Built-in Full-App Workspace Presets (capture ALL display, span, curve, decon, split & scope settings)
BUILTIN_WORKSPACE_PRESETS = {
    "Balanced PCB (Ironbow 3×)": {
        "colormap_name": "Ironbow (True Black)", "unit": "C", "rotation": 0,
        "smooth_scale": True, "show_extrema": True, "show_center": True,
        "span_mode": "auto_pct", "manual_min_c": 20.0, "manual_max_c": 45.0,
        "curve_mid": 0.50, "curve_s": 0.40,
        "enh_scale": 3, "enh_denoise": 0.55, "enh_spatial": 0.25, "enh_deconv_iters": 4,
        "enh_psf_sigma": 0.85, "enh_dde_gain": 0.90,
        "enh_split_mode": 0, "enh_split_pos": 0.50,
        "scope_timebase_s": 30.0, "scope_y_auto": True,
        "scope_y_min_c": 15.0, "scope_y_max_c": 45.0,
        "scope_traces": {"max": True, "avg": True, "min": True, "center": False, "roi_max": False},
    },
    "PCB Micro-Detail (Turbo 3×)": {
        "colormap_name": "Turbo (PCB Inspect)", "unit": "C", "rotation": 0,
        "smooth_scale": True, "show_extrema": True, "show_center": True,
        "span_mode": "auto_pct", "manual_min_c": 22.0, "manual_max_c": 60.0,
        "curve_mid": 0.48, "curve_s": 0.80,
        "enh_scale": 3, "enh_denoise": 0.65, "enh_spatial": 0.20, "enh_deconv_iters": 5,
        "enh_psf_sigma": 0.90, "enh_dde_gain": 1.50,
        "enh_split_mode": 0, "enh_split_pos": 0.50,
        "scope_timebase_s": 30.0, "scope_y_auto": True,
        "scope_y_min_c": 20.0, "scope_y_max_c": 70.0,
        "scope_traces": {"max": True, "avg": True, "min": False, "center": False, "roi_max": True},
    },
    "Pure Deconv (Zero Spatial Blur)": {
        "colormap_name": "Ironbow (True Black)", "unit": "C", "rotation": 0,
        "smooth_scale": True, "show_extrema": True, "show_center": True,
        "span_mode": "auto_pct", "manual_min_c": 20.0, "manual_max_c": 45.0,
        "curve_mid": 0.50, "curve_s": 0.0,
        "enh_scale": 3, "enh_denoise": 0.55, "enh_spatial": 0.0, "enh_deconv_iters": 4,
        "enh_psf_sigma": 0.85, "enh_dde_gain": 0.0,
        "enh_split_mode": 0, "enh_split_pos": 0.50,
        "scope_timebase_s": 30.0, "scope_y_auto": True,
        "scope_y_min_c": 15.0, "scope_y_max_c": 45.0,
        "scope_traces": {"max": True, "avg": True, "min": True, "center": False, "roi_max": False},
    },
    "Thermal Survey (Inferno 3×)": {
        "colormap_name": "Inferno", "unit": "C", "rotation": 0,
        "smooth_scale": True, "show_extrema": True, "show_center": True,
        "span_mode": "auto_pct", "manual_min_c": 18.0, "manual_max_c": 40.0,
        "curve_mid": 0.50, "curve_s": 0.25,
        "enh_scale": 3, "enh_denoise": 0.50, "enh_spatial": 0.25, "enh_deconv_iters": 3,
        "enh_psf_sigma": 0.80, "enh_dde_gain": 0.70,
        "enh_split_mode": 0, "enh_split_pos": 0.50,
        "scope_timebase_s": 60.0, "scope_y_auto": True,
        "scope_y_min_c": 15.0, "scope_y_max_c": 45.0,
        "scope_traces": {"max": True, "avg": True, "min": True, "center": False, "roi_max": False},
    },
    "Raw Radiometric (1× Unprocessed)": {
        "colormap_name": "Ironbow (True Black)", "unit": "C", "rotation": 0,
        "smooth_scale": False, "show_extrema": True, "show_center": True,
        "span_mode": "auto_full", "manual_min_c": 20.0, "manual_max_c": 40.0,
        "curve_mid": 0.50, "curve_s": 0.0,
        "enh_scale": 1, "enh_denoise": 0.0, "enh_spatial": 0.0, "enh_deconv_iters": 0,
        "enh_psf_sigma": 0.85, "enh_dde_gain": 0.0,
        "enh_split_mode": 0, "enh_split_pos": 0.50,
        "scope_timebase_s": 30.0, "scope_y_auto": True,
        "scope_y_min_c": 15.0, "scope_y_max_c": 45.0,
        "scope_traces": {"max": True, "avg": True, "min": True, "center": False, "roi_max": False},
    },
}

# Distinct high-contrast colors (RGB 0..1) for Spot Probes S1..S8
SPOT_COLORS = [
    (0.18, 0.95, 0.55),  # S1 emerald
    (0.20, 0.85, 1.00),  # S2 cyan
    (1.00, 0.55, 0.90),  # S3 pink
    (1.00, 0.78, 0.20),  # S4 gold
    (0.68, 0.52, 1.00),  # S5 violet
    (0.55, 1.00, 0.25),  # S6 lime
    (1.00, 0.48, 0.25),  # S7 tangerine
    (0.95, 0.95, 0.95),  # S8 white
]


def raw_to_c(u16: int) -> float:
    return u16 / 16.0 - 273.15


def temp_val(temp_c: float, unit: str) -> float:
    if unit == "F":
        return temp_c * 9.0 / 5.0 + 32.0
    if unit == "K":
        return temp_c + 273.15
    return temp_c


def delta_val(delta_c: float, unit: str) -> float:
    if unit == "F":
        return delta_c * 9.0 / 5.0
    return delta_c


def unit_suffix(unit: str) -> str:
    return "°F" if unit == "F" else ("K" if unit == "K" else "°C")


def fmt_temp(temp_c: float, unit: str, digits: int = 1) -> str:
    return f"{temp_val(temp_c, unit):.{digits}f} {unit_suffix(unit)}"


def fmt_delta(delta_c: float, unit: str, digits: int = 2) -> str:
    return f"{delta_val(delta_c, unit):.{digits}f} {unit_suffix(unit)}"


def eval_tone_curve(u: float, midpoint: float, s_strength: float) -> float:
    """Smooth symmetric monotonic [0,1] -> [0,1] tone curve with midpoint shift + bipolar S-curve.
    s_strength > 0: classic S-curve (boosts midtone contrast, compresses lows/highs).
    s_strength < 0: inverse S-curve (boosts lows & knocks down highs, expanding shadow/highlight detail).
    """
    if u <= 0.0:
        return 0.0
    if u >= 1.0:
        return 1.0
    m = max(0.05, min(0.95, midpoint))
    if abs(m - 0.5) > 1e-4:
        gamma = math.log(0.5) / math.log(m)
        um = math.pow(u, gamma)
    else:
        um = u
    if abs(s_strength) <= 1e-4:
        return um
    k = abs(s_strength) * 4.0
    s0 = 1.0 / (1.0 + math.exp(0.5 * k))
    s1 = 1.0 / (1.0 + math.exp(-0.5 * k))
    if s_strength > 0.0:
        sv = 1.0 / (1.0 + math.exp(-k * (um - 0.5)))
        return max(0.0, min(1.0, (sv - s0) / (s1 - s0)))
    # Negative S-curve: exact analytical inverse (logit) — lifts lows & pulls down highs
    y = s0 + um * (s1 - s0)
    y = max(1e-7, min(1.0 - 1e-7, y))
    return max(0.0, min(1.0, 0.5 + math.log(y / (1.0 - y)) / k))


def build_colormaps():
    def interp_lut(stops):
        lut = []
        for i in range(256):
            t = i / 255.0
            for j in range(len(stops) - 1):
                t0, c0 = stops[j]
                t1, c1 = stops[j + 1]
                if t <= t1:
                    u = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                    r = int(round(c0[0] + (c1[0] - c0[0]) * u))
                    g = int(round(c0[1] + (c1[1] - c0[1]) * u))
                    b = int(round(c0[2] + (c1[2] - c0[2]) * u))
                    lut.append((r, g, b))
                    break
        flat = bytes(v for rgb in lut for v in rgb)
        return lut, flat

    maps = {}
    maps["Ironbow (True Black)"] = interp_lut([
        (0.00, (0, 0, 0)),
        (0.12, (20, 6, 56)),
        (0.28, (78, 12, 126)),
        (0.46, (172, 26, 122)),
        (0.66, (236, 84, 24)),
        (0.84, (255, 194, 18)),
        (1.00, (255, 255, 240)),
    ])
    maps["Inferno"] = interp_lut([
        (0.00, (0, 0, 4)),
        (0.18, (40, 11, 84)),
        (0.38, (120, 28, 109)),
        (0.58, (187, 55, 84)),
        (0.76, (249, 142, 9)),
        (0.92, (252, 224, 96)),
        (1.00, (252, 255, 164)),
    ])
    maps["Turbo (PCB Inspect)"] = interp_lut([
        (0.00, (48, 18, 59)),
        (0.16, (65, 69, 171)),
        (0.32, (42, 165, 228)),
        (0.50, (70, 232, 128)),
        (0.68, (218, 228, 52)),
        (0.84, (251, 118, 28)),
        (1.00, (180, 18, 18)),
    ])
    maps["Lava"] = interp_lut([
        (0.00, (0, 0, 0)),
        (0.20, (22, 16, 60)),
        (0.42, (130, 18, 72)),
        (0.65, (230, 56, 20)),
        (0.85, (255, 180, 25)),
        (1.00, (255, 255, 255)),
    ])
    maps["Rainbow HC"] = interp_lut([
        (0.00, (0, 0, 0)),
        (0.15, (0, 24, 160)),
        (0.32, (0, 185, 235)),
        (0.50, (25, 220, 45)),
        (0.68, (250, 230, 15)),
        (0.84, (245, 55, 15)),
        (1.00, (255, 255, 255)),
    ])
    maps["White Hot"] = interp_lut([
        (0.00, (0, 0, 0)),
        (1.00, (255, 255, 255)),
    ])
    maps["Black Hot"] = interp_lut([
        (0.00, (255, 255, 255)),
        (1.00, (0, 0, 0)),
    ])
    return maps


COLORMAPS = build_colormaps()


def make_swatch_pixbuf(lut, width=56, height=14):
    buf = bytearray(width * height * 3)
    for x in range(width):
        idx = int(round(x * 255.0 / max(1, width - 1)))
        r, g, b = lut[idx]
        for y in range(height):
            o = (y * width + x) * 3
            if y == 0 or y == height - 1 or x == 0 or x == width - 1:
                buf[o] = 70
                buf[o + 1] = 76
                buf[o + 2] = 90
            else:
                buf[o] = r
                buf[o + 1] = g
                buf[o + 2] = b
    raw = bytes(buf)
    pb = GdkPixbuf.Pixbuf.new_from_data(raw, GdkPixbuf.Colorspace.RGB, False, 8, width, height, width * 3)
    pb._keep_ref = raw
    return pb


BRIDGE_UDP_PORT = 6901
WIRE_MAGIC_DELTA = b"IRAYD001"
WIRE_MAGIC_STATUS = b"IRAYSTAT"

_DISCOVERED_BRIDGES = {}
_BRIDGE_LOCK = threading.Lock()


def start_udp_bridge_discovery():
    def _loop():
        sock = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except Exception:
                pass
            sock.bind(("", BRIDGE_UDP_PORT))
            sock.settimeout(1.0)
            while True:
                try:
                    data, addr = sock.recvfrom(1024)
                    info = json.loads(data.decode("utf-8", "replace"))
                    ip = info.get("ip") or addr[0]
                    port = int(info.get("port", 6900))
                    if ip and ip != "0.0.0.0":
                        uri = f"tcp://{ip}:{port}"
                        with _BRIDGE_LOCK:
                            _DISCOVERED_BRIDGES[uri] = {
                                "name": info.get("name", "UTi690B-P4-Bridge"),
                                "ip": ip,
                                "port": port,
                                "usb": int(info.get("usb", 0)),
                                "cam": int(info.get("cam", 0)),
                                "fps": float(info.get("fps", 0.0)),
                                "seen": time.time(),
                            }
                except socket.timeout:
                    pass
                except Exception:
                    pass
                now = time.time()
                with _BRIDGE_LOCK:
                    stale = [k for k, v in _DISCOVERED_BRIDGES.items() if now - v["seen"] > 8.0]
                    for k in stale:
                        del _DISCOVERED_BRIDGES[k]
        except Exception:
            pass
        finally:
            if sock:
                try:
                    sock.close()
                except Exception:
                    pass

    threading.Thread(target=_loop, daemon=True).start()


def decode_delta_frame(payload: bytes):
    """Bit-exact lossless decoder for ESP32-P4 IRAYD001 delta-int8 frames."""
    n_pix = NATIVE_W * NATIVE_H
    if ENHANCE_LIB is not None and hasattr(ENHANCE_LIB, "decode_delta_u16"):
        dst = (ctypes.c_uint16 * n_pix)()
        got = ENHANCE_LIB.decode_delta_u16(payload, len(payload), dst, n_pix)
        if got == n_pix:
            return bytes(dst)
        return None
    # Pure-Python fallback
    if len(payload) < 2:
        return None
    out = array.array("H", [0]) * n_pix
    prev = payload[0] | (payload[1] << 8)
    out[0] = prev
    pos = 2
    idx = 1
    plen = len(payload)
    while pos < plen and idx < n_pix:
        b = payload[pos]
        pos += 1
        if b == 0x80:
            if pos + 2 > plen:
                return None
            prev = payload[pos] | (payload[pos + 1] << 8)
            pos += 2
        else:
            d = b - 256 if b >= 128 else b
            prev = (prev + d) & 0xFFFF
        out[idx] = prev
        idx += 1
    if idx != n_pix:
        return None
    if sys.byteorder != "little":
        out.byteswap()
    return out.tobytes()


def find_camera_ports():
    ports = []
    by_id_all = sorted(glob.glob("/dev/serial/by-id/*"))
    id_name_by_dev = {}
    uti_devs = []
    for p in by_id_all:
        real = os.path.realpath(p)
        base_id = os.path.basename(p)
        id_name_by_dev[real] = base_id
        if "Composite_Gadget" in base_id or "2184000" in base_id:
            if real not in uti_devs:
                uti_devs.append(real)

    seen = set()
    for real in uti_devs:
        seen.add(real)
        ports.append((f"{os.path.basename(real)} (UTi690B USB-C)", real, True))

    # Wireless ESP32-P4 Wi-Fi 6 bridges discovered via UDP beacon (port 6901)
    now = time.time()
    with _BRIDGE_LOCK:
        for uri, info in sorted(_DISCOVERED_BRIDGES.items()):
            if now - info["seen"] <= 8.0:
                st = "Cam Ready" if info.get("cam") else ("USB Attached" if info.get("usb") else "Waiting for Cam")
                label = f"Wi-Fi: {info['ip']} ({info['name']} · {st})"
                ports.append((label, uri, True))

    for p in sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*")):
        real = os.path.realpath(p)
        if real not in seen:
            seen.add(real)
            raw_id = id_name_by_dev.get(real, "")
            short_id = raw_id.replace("usb-", "").split("-if")[0]
            if len(short_id) > 26:
                short_id = short_id[:26] + "…"
            label = f"{os.path.basename(real)} ({short_id})" if short_id else os.path.basename(real)
            ports.append((label, real, False))
    return ports


class SerialStreamWorker(threading.Thread):
    def __init__(self, dev_path, on_frame, on_status, on_error):
        super().__init__(daemon=True)
        self.dev_path = dev_path
        self.on_frame = on_frame
        self.on_status = on_status
        self.on_error = on_error
        self.stop_evt = threading.Event()
        self.fd = None

    def stop(self):
        self.stop_evt.set()

    def _write_all(self, fd, data: bytes):
        view = memoryview(data)
        deadline = time.time() + 2.5
        while view and not self.stop_evt.is_set():
            rem = max(0.05, deadline - time.time())
            _, w, _ = select.select([], [fd], [], min(0.25, rem))
            if not w:
                if time.time() >= deadline:
                    raise TimeoutError("USB-C serial write timeout")
                continue
            try:
                n = os.write(fd, view)
                view = view[n:]
            except BlockingIOError:
                time.sleep(0.02)

    def _read_until(self, fd, markers, timeout):
        end = time.time() + timeout
        out = b""
        while time.time() < end and not self.stop_evt.is_set():
            r, _, _ = select.select([fd], [], [], 0.1)
            if r:
                try:
                    c = os.read(fd, 8192)
                    if c:
                        out += c
                        s = out.decode("utf-8", "replace")
                        if any(m in s for m in markers):
                            time.sleep(0.1)
                            break
                except BlockingIOError:
                    pass
        return out.decode("utf-8", "replace")

    def run(self):
        fd = None
        try:
            self.on_status(f"Opening {self.dev_path}...")
            fd = os.open(self.dev_path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            self.fd = fd
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                self.on_error(
                    f"{os.path.basename(self.dev_path)} is already in use by another Thermal Studio window!"
                )
                return
            try:
                fcntl.ioctl(fd, termios.TIOCEXCL)
            except Exception:
                pass
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            attrs[4] = termios.B115200
            attrs[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSANOW, attrs)

            self.on_status("Connecting to UTi690B console...")
            time.sleep(0.15)
            self._write_all(fd, b"\x03\nstty sane 2>/dev/null\n")
            time.sleep(0.25)
            self._read_until(fd, (), 0.25)

            logged_in = False
            for _ in range(5):
                if self.stop_evt.is_set():
                    return
                self._write_all(fd, b"\n")
                s = self._read_until(fd, ("root@UNIT", "login:", "Password:"), 1.8)
                if "root@UNIT" in s:
                    logged_in = True
                    break
                if "Password:" in s:
                    self._write_all(fd, b"\n")
                    self._read_until(fd, ("login:",), 2.5)
                self._write_all(fd, b"root\n")
                u = self._read_until(fd, ("Password:", "root@UNIT"), 1.8)
                if "root@UNIT" in u:
                    logged_in = True
                    break
                if "Password:" in u:
                    self._write_all(fd, b"uti160e\n")
                    res = self._read_until(fd, ("root@UNIT", "Login incorrect"), 2.2)
                    if "root@UNIT" in res:
                        logged_in = True
                        break

            if not logged_in:
                self.on_error("Could not log into UTi690B USB-C console (make sure camera is in USB Disk mode).")
                return

            self.on_status("Starting 192x256 radiometric stream...")
            self._write_all(fd, b"/etc/rc.d/iray_stream.sh 0\n")

            buf = bytearray()
            frame_len = len(FRAME_MAGIC) + CHUNK_BYTES
            self.on_status("Streaming live (192x256 @ 0.0625 °C)")

            while not self.stop_evt.is_set():
                r, _, _ = select.select([fd], [], [], 0.2)
                if not r:
                    continue
                try:
                    chunk = os.read(fd, 65536)
                except BlockingIOError:
                    continue
                except OSError as e:
                    self.on_error(f"USB-C read error: {e}")
                    return
                if not chunk:
                    self.on_error("USB-C device disconnected.")
                    return
                buf.extend(chunk)

                latest = None
                while True:
                    idx = buf.find(FRAME_MAGIC)
                    if idx == -1:
                        if len(buf) > 16:
                            del buf[:-8]
                        break
                    # Check if a newer FRAME_MAGIC appears inside this frame (truncated/dropped bytes)
                    next_m = buf.find(FRAME_MAGIC, idx + len(FRAME_MAGIC), idx + frame_len)
                    if next_m != -1:
                        del buf[:next_m]
                        continue
                    if len(buf) - idx < frame_len:
                        if idx > 0:
                            del buf[:idx]
                        break
                    start = idx + len(FRAME_MAGIC) + RAW_OFFSET
                    cand = bytes(buf[start : start + RAW_BYTES])
                    del buf[: idx + frame_len]
                    # Fast radiometric sanity guard (-85 C .. +726 C => 3000..16000 u16)
                    # Rejects any rare USB packet slip before it can corrupt display or oscilloscope!
                    if len(cand) == RAW_BYTES:
                        check_vals = array.array("H")
                        check_vals.frombytes(cand)
                        if sys.byteorder != "little":
                            check_vals.byteswap()
                        if min(check_vals) >= 3000 and max(check_vals) <= 16000:
                            latest = cand

                if latest is not None:
                    self.on_frame(latest, time.time())

        except Exception as e:
            if not self.stop_evt.is_set():
                self.on_error(f"Connection failed: {e}")
        finally:
            if fd is not None:
                try:
                    os.write(fd, b"\x03\n")
                    time.sleep(0.1)
                    os.write(fd, b"stty sane 2>/dev/null\n")
                    time.sleep(0.05)
                except Exception:
                    pass
                try:
                    os.close(fd)
                except Exception:
                    pass


class TCPStreamWorker(threading.Thread):
    """Wireless TCP client for the ESP32-P4 Wi-Fi 6 Radiometric Bridge (lossless IRAYD001).

    Includes TCP keepalives + a 5 s dead-stream watchdog with seamless automatic
    reconnect so brief Wi-Fi hiccups or half-open sockets never freeze long captures.
    """

    STALL_TIMEOUT_S = 5.0

    def __init__(self, uri, on_frame, on_status, on_error):
        super().__init__(daemon=True)
        self.uri = uri
        self.on_frame = on_frame
        self.on_status = on_status
        self.on_error = on_error
        self.stop_evt = threading.Event()
        self.sock = None

    def _close_sock(self):
        sock = self.sock
        self.sock = None
        if sock:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except Exception:
                pass
            try:
                sock.close()
            except Exception:
                pass

    def stop(self):
        self.stop_evt.set()
        self._close_sock()

    def _recv_exact(self, sock, n):
        buf = bytearray()
        last_rx = time.monotonic()
        while len(buf) < n and not self.stop_evt.is_set():
            try:
                chunk = sock.recv(n - len(buf))
            except socket.timeout:
                if time.monotonic() - last_rx >= self.STALL_TIMEOUT_S:
                    raise TimeoutError(f"No data for {self.STALL_TIMEOUT_S:.0f}s (stalled/half-open link)")
                continue
            if not chunk:
                return None
            last_rx = time.monotonic()
            buf.extend(chunk)
        return bytes(buf) if len(buf) == n else None

    def run(self):
        host_port = self.uri.replace("tcp://", "", 1)
        host, port_s = host_port.rsplit(":", 1)
        port = int(port_s)
        attempt = 0

        while not self.stop_evt.is_set():
            attempt += 1
            try:
                if attempt == 1:
                    self.on_status(f"Connecting to ESP32-P4 Wi-Fi bridge at {host}:{port}...")
                else:
                    self.on_status(f"Reconnecting to ESP32-P4 Wi-Fi bridge ({host}:{port}, try #{attempt})...")

                sock = socket.create_connection((host, port), timeout=4.0)
                self.sock = sock
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
                for opt_name, val in (("TCP_KEEPIDLE", 3), ("TCP_KEEPINTVL", 2), ("TCP_KEEPCNT", 3)):
                    opt = getattr(socket, opt_name, None)
                    if opt is not None:
                        try:
                            sock.setsockopt(socket.IPPROTO_TCP, opt, val)
                        except OSError:
                            pass
                sock.settimeout(0.5)
                self.on_status(f"Connected wirelessly to {host}:{port} — starting stream...")

                while not self.stop_evt.is_set():
                    hdr = self._recv_exact(sock, 12)
                    if hdr is None:
                        raise ConnectionError("remote bridge closed stream")
                    magic = hdr[:8]
                    plen = struct.unpack("<I", hdr[8:12])[0]
                    if plen > 200000:
                        raise ValueError(f"wireless stream framing error (len={plen})")
                    payload = self._recv_exact(sock, plen)
                    if payload is None:
                        raise ConnectionError("remote bridge closed mid-frame")

                    attempt = 0  # healthy packet received — reset retry counter
                    if magic == WIRE_MAGIC_STATUS:
                        self.on_status(payload.decode("utf-8", "replace"))
                    elif magic == WIRE_MAGIC_DELTA:
                        raw = decode_delta_frame(payload)
                        if raw is not None and len(raw) == RAW_BYTES:
                            self.on_frame(raw, time.time())
            except Exception as e:
                self._close_sock()
                if self.stop_evt.is_set():
                    return
                self.on_status(f"Wi-Fi link interrupted ({e}) — auto-reconnecting...")
                for _ in range(15):  # 1.5 s backoff, wake immediately on stop()
                    if self.stop_evt.is_set():
                        return
                    time.sleep(0.1)
            finally:
                self._close_sock()


class ThermalStudioApp(Gtk.Window):
    def __init__(self):
        super().__init__(title="UTi690B Thermal Studio — Radiometric Viewer & Thermal Oscilloscope")
        self.set_default_size(1640, 940)
        self.set_border_width(6)

        settings = Gtk.Settings.get_default()
        if settings:
            settings.set_property("gtk-application-prefer-dark-theme", True)

        # Connection & playback state
        self.worker = None
        self.connected = False
        self.paused = False
        self.unit = "C"
        self.colormap_name = "Ironbow (True Black)"
        self.span_mode = "auto_pct"  # auto_pct, auto_full, manual
        self.manual_min_c = 20.0
        self.manual_max_c = 40.0
        self.curve_mid = 0.50       # 0.10 .. 0.90
        self.curve_s = 0.0          # -2.0 .. +2.0
        self.curve_lut256 = bytes(range(256))
        self.smooth_scale = True
        self.rotation = 0
        self.show_extrema = True
        self.show_center = True

        # Optical Deconvolution, DDE & Float32 Upscaling state (display only — radiometric values untouched!)
        self.enh_scale = 3 if ENHANCE_LIB else 1
        self.enh_denoise = 0.55 if ENHANCE_LIB else 0.0   # Motion-adaptive temporal 3DNR (zero spatial blur!)
        self.enh_spatial = 0.25 if ENHANCE_LIB else 0.0   # Optional edge-preserving bilateral spatial denoise (0 = OFF!)
        self.enh_deconv_iters = 4 if ENHANCE_LIB else 0
        self.enh_psf_sigma = 0.85
        self.enh_dde_gain = 0.90 if ENHANCE_LIB else 0.0
        self.enh_split_mode = 0    # 0=off, 1=vertical (L/R), 2=horizontal (T/B)
        self.enh_split_pos = 0.50  # 0.05 .. 0.95
        self.dragging_split = False
        self._enh_updating_ui = False
        self._applying_preset = False
        self.custom_presets = {}
        self.active_preset_key = ""
        self.scope_trace_checks = {}
        self._temporal_buf = (ctypes.c_float * (NATIVE_W * NATIVE_H))()
        self._temporal_prev = (ctypes.c_float * (NATIVE_W * NATIVE_H))()
        self._temporal_valid = False
        self.pixbuf_w = NATIVE_W
        self.pixbuf_h = NATIVE_H

        # Frame state
        self.raw_bytes = None
        self.frame_vals = None
        self.disp_w = NATIVE_W
        self.disp_h = NATIVE_H
        self.cur_min_c = 20.0
        self.cur_max_c = 30.0
        self.cur_avg_c = 25.0
        self.cur_span_min_c = 20.0
        self.cur_span_max_c = 30.0
        self.min_xy = (0, 0)
        self.max_xy = (0, 0)
        self.hist_bins = [0.0] * 64
        self._hist_max_smooth = 100.0
        self._smooth_lo = None
        self._smooth_hi = None
        self.hist_lo_u16 = 4700
        self.hist_hi_u16 = 4900
        self.pixbuf = None
        self._pixbuf_bytes = b""

        # Interactive image probes & ROI (unified click vs click-drag!)
        self.hover_xy = None
        self.spots = []        # list of dicts: {'id': int, 'x': int, 'y': int, 'color': (r,g,b), 'graph': bool}
        self.next_spot_id = 1
        self.roi = None        # (x0, y0, x1, y1)
        self.press_canvas_xy = None
        self.press_img_xy = None
        self.dragging_roi = False
        self.img_rect = (0, 0, 1, 1)

        # FPS
        self.fps_times = deque(maxlen=30)

        # --- Thermal Oscilloscope State ---
        self.scope_t0 = None
        self.scope_paused = False
        self.scope_follow = True
        self.scope_timebase_s = 30.0     # total window width in seconds
        self.scope_view_end_t = 30.0     # right edge time (when not following)
        self.scope_y_auto = True
        self.scope_y_min_c = 15.0
        self.scope_y_max_c = 45.0
        self.scope_cur_y_lo = 15.0
        self.scope_cur_y_hi = 45.0
        self.scope_plot_rect = (60, 18, 400, 140)

        # Full captured history since Clear:
        # each entry: (t_rel, max_c, avg_c, min_c, center_c, roi_max_c_or_None, {spot_id: temp_c})
        self.scope_hist = deque(maxlen=MAX_HISTORY_SAMPLES)
        self.scope_traces = {
            "max": True,
            "avg": True,
            "min": True,
            "center": False,
            "roi_max": False,
        }

        # Oscilloscope measurement cursors (in time_s and temp_C)
        self.show_x_cursors = False
        self.show_y_cursors = False
        self.cx1_t = 5.0
        self.cx2_t = 15.0
        self.cy1_c = 22.0
        self.cy2_c = 32.0
        self.scope_drag_mode = None  # 'x1', 'x2', 'y1', 'y2', 'pan'
        self.scope_pan_anchor_x = 0.0
        self.scope_pan_anchor_end_t = 0.0
        self.scope_hover_xy = None
        self._last_scope_readout = ""
        self._known_uti_port = None
        self.auto_connect = True
        self._manual_disconnected = False

        # Recording & playback
        self.recording = False
        self.rec_file = None
        self.rec_csv_file = None
        self.rec_csv_writer = None
        self.rec_count = 0
        self.rec_t0 = 0.0
        self.rec_path = None
        self.playback_frames = []
        self.playback_idx = 0
        self.playback_playing = False
        self.playback_timer_id = None

        os.makedirs(DEFAULT_OUT_DIR, exist_ok=True)
        os.makedirs(CONFIG_DIR, exist_ok=True)
        start_udp_bridge_discovery()
        self._load_custom_presets()
        self._rebuild_curve_lut()
        self._build_ui()
        self._populate_workspace_preset_combo()
        self._restore_last_state()
        self._refresh_ports()
        self._load_sample_if_exists()

        self.connect("delete-event", self._on_close)
        self.connect("key-press-event", self._on_key_press)
        GLib.timeout_add(1500, self._poll_hotplug)
        GLib.timeout_add(450, self._startup_autoconnect)
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                if GLibUnix is not None and hasattr(GLibUnix, "signal_add"):
                    GLibUnix.signal_add(GLib.PRIORITY_DEFAULT, sig, self._on_close)
                else:
                    GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, sig, self._on_close)
            except Exception:
                pass

    def _rebuild_curve_lut(self):
        self.curve_lut256 = bytes(
            int(round(eval_tone_curve(i / 255.0, self.curve_mid, self.curve_s) * 255.0))
            for i in range(256)
        )

    def _build_ui(self):
        root = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
        self.add(root)

        # --- Top Toolbar ---
        top = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        root.pack_start(top, False, False, 0)

        self.port_combo = Gtk.ComboBoxText()
        self.port_combo.set_size_request(230, -1)
        top.pack_start(self.port_combo, False, False, 0)

        btn_refresh = Gtk.Button(label="↻")
        btn_refresh.set_tooltip_text("Refresh USB-C serial ports")
        btn_refresh.connect("clicked", lambda *_: self._refresh_ports())
        top.pack_start(btn_refresh, False, False, 0)

        self.btn_connect = Gtk.Button(label="Connect Live")
        self.btn_connect.get_style_context().add_class("suggested-action")
        self.btn_connect.connect("clicked", self._on_toggle_connect)
        top.pack_start(self.btn_connect, False, False, 0)

        self.chk_autoconnect = Gtk.CheckButton(label="Auto-Connect")
        self.chk_autoconnect.set_active(True)
        self.chk_autoconnect.set_tooltip_text("Automatically connect whenever UTi690B USB-C is detected")
        self.chk_autoconnect.connect("toggled", self._on_autoconnect_toggled)
        top.pack_start(self.chk_autoconnect, False, False, 0)

        self.btn_pause = Gtk.ToggleButton(label="Freeze Image (Space)")
        self.btn_pause.connect("toggled", self._on_pause_toggled)
        top.pack_start(self.btn_pause, False, False, 0)

        top.pack_start(Gtk.Separator(orientation=Gtk.Orientation.VERTICAL), False, False, 4)

        btn_snap = Gtk.Button(label="Snapshot (PNG+CSV)")
        btn_snap.connect("clicked", self._on_snapshot)
        top.pack_start(btn_snap, False, False, 0)

        self.btn_rec = Gtk.ToggleButton(label="● Record Radiometric")
        self.btn_rec.connect("toggled", self._on_toggle_record)
        top.pack_start(self.btn_rec, False, False, 0)

        btn_open = Gtk.Button(label="Open Recording")
        btn_open.connect("clicked", self._on_open_recording)
        top.pack_start(btn_open, False, False, 0)

        self.lbl_fps = Gtk.Label(label="0.0 FPS")
        self.lbl_fps.set_xalign(1.0)
        top.pack_end(self.lbl_fps, False, False, 6)

        # --- Main Horizontal Split: (Left = Thermal + Scope Paned) | (Right = Sidebar) ---
        mid = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        root.pack_start(mid, True, True, 0)

        vpaned = Gtk.Paned(orientation=Gtk.Orientation.VERTICAL)
        vpaned.set_position(560)
        mid.pack_start(vpaned, True, True, 0)

        # Top pane: Thermal Canvas + Playback Bar
        top_pane = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=4)
        vpaned.pack1(top_pane, resize=True, shrink=False)

        self.canvas = Gtk.DrawingArea()
        self.canvas.set_size_request(520, 360)
        self.canvas.add_events(
            Gdk.EventMask.POINTER_MOTION_MASK
            | Gdk.EventMask.BUTTON_PRESS_MASK
            | Gdk.EventMask.BUTTON_RELEASE_MASK
            | Gdk.EventMask.LEAVE_NOTIFY_MASK
        )
        self.canvas.connect("draw", self._on_draw_canvas)
        self.canvas.connect("motion-notify-event", self._on_mouse_move)
        self.canvas.connect("button-press-event", self._on_mouse_press)
        self.canvas.connect("button-release-event", self._on_mouse_release)
        self.canvas.connect("leave-notify-event", self._on_mouse_leave)
        top_pane.pack_start(self.canvas, True, True, 0)

        self.pb_box = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        self.btn_pb_play = Gtk.ToggleButton(label="▶ Play")
        self.btn_pb_play.connect("toggled", self._on_pb_play)
        self.pb_box.pack_start(self.btn_pb_play, False, False, 0)
        self.pb_scale = Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL, 0, 1, 1)
        self.pb_scale.set_draw_value(False)
        self.pb_scale.connect("value-changed", self._on_pb_scrub)
        self.pb_box.pack_start(self.pb_scale, True, True, 0)
        self.lbl_pb = Gtk.Label(label="0 / 0")
        self.pb_box.pack_start(self.lbl_pb, False, False, 4)
        top_pane.pack_start(self.pb_box, False, False, 0)

        # Bottom pane: Thermal Oscilloscope Panel
        scope_box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=4)
        vpaned.pack2(scope_box, resize=True, shrink=False)

        # Scope controls row 1: Timebase, Y-scale, Pause/Follow/Clear, Cursors
        sc_bar1 = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        scope_box.pack_start(sc_bar1, False, False, 0)

        self.btn_scope_pause = Gtk.ToggleButton(label="⏸ Hold Scope")
        self.btn_scope_pause.connect("toggled", self._on_scope_pause_toggled)
        sc_bar1.pack_start(self.btn_scope_pause, False, False, 0)

        btn_sc_live = Gtk.Button(label="▶ Live Edge")
        btn_sc_live.set_tooltip_text("Snap view back to live trailing edge")
        btn_sc_live.connect("clicked", self._on_scope_live_edge)
        sc_bar1.pack_start(btn_sc_live, False, False, 0)

        btn_sc_clear = Gtk.Button(label="Clear")
        btn_sc_clear.connect("clicked", self._on_scope_clear)
        sc_bar1.pack_start(btn_sc_clear, False, False, 0)

        sc_bar1.pack_start(Gtk.Separator(orientation=Gtk.Orientation.VERTICAL), False, False, 2)

        sc_bar1.pack_start(Gtk.Label(label="Span (s):"), False, False, 0)
        self.entry_timebase = Gtk.Entry()
        self.entry_timebase.set_width_chars(6)
        self.entry_timebase.set_text("30")
        self.entry_timebase.set_tooltip_text("Total oscilloscope time span in seconds (press Enter to apply)")
        self.entry_timebase.connect("activate", self._on_timebase_apply)
        self.entry_timebase.connect("focus-out-event", lambda *_: self._on_timebase_apply(self.entry_timebase))
        sc_bar1.pack_start(self.entry_timebase, False, False, 0)

        btn_tb_in = Gtk.Button(label="−")
        btn_tb_in.set_tooltip_text("Zoom in time (shorter span)")
        btn_tb_in.connect("clicked", lambda *_: self._zoom_timebase(0.65))
        sc_bar1.pack_start(btn_tb_in, False, False, 0)

        btn_tb_out = Gtk.Button(label="+")
        btn_tb_out.set_tooltip_text("Zoom out time (longer span)")
        btn_tb_out.connect("clicked", lambda *_: self._zoom_timebase(1.5))
        sc_bar1.pack_start(btn_tb_out, False, False, 0)

        sc_bar1.pack_start(Gtk.Separator(orientation=Gtk.Orientation.VERTICAL), False, False, 2)

        self.chk_y_auto = Gtk.CheckButton(label="Y Auto")
        self.chk_y_auto.set_active(True)
        self.chk_y_auto.connect("toggled", self._on_scope_y_auto_toggled)
        sc_bar1.pack_start(self.chk_y_auto, False, False, 0)

        sc_bar1.pack_start(Gtk.Label(label="Y:"), False, False, 0)
        self.spin_y_min = Gtk.SpinButton.new_with_range(-50.0, 500.0, 1.0)
        self.spin_y_min.set_digits(1)
        self.spin_y_min.set_value(15.0)
        self.spin_y_min.set_width_chars(5)
        self.spin_y_min.connect("value-changed", self._on_scope_y_manual_changed)
        sc_bar1.pack_start(self.spin_y_min, False, False, 0)

        sc_bar1.pack_start(Gtk.Label(label=".."), False, False, 0)
        self.spin_y_max = Gtk.SpinButton.new_with_range(-50.0, 500.0, 1.0)
        self.spin_y_max.set_digits(1)
        self.spin_y_max.set_value(45.0)
        self.spin_y_max.set_width_chars(5)
        self.spin_y_max.connect("value-changed", self._on_scope_y_manual_changed)
        sc_bar1.pack_start(self.spin_y_max, False, False, 0)

        sc_bar1.pack_start(Gtk.Separator(orientation=Gtk.Orientation.VERTICAL), False, False, 2)

        self.btn_x_cur = Gtk.ToggleButton(label="X Cursors (Δt)")
        self.btn_x_cur.connect("toggled", self._on_x_cursors_toggled)
        sc_bar1.pack_start(self.btn_x_cur, False, False, 0)

        self.btn_y_cur = Gtk.ToggleButton(label="Y Cursors (ΔT)")
        self.btn_y_cur.connect("toggled", self._on_y_cursors_toggled)
        sc_bar1.pack_start(self.btn_y_cur, False, False, 0)

        # Scope controls row 2: Trace toggles + live cursor delta readout
        sc_bar2 = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        scope_box.pack_start(sc_bar2, False, False, 0)

        for key, label in [("max", "Max"), ("avg", "Avg"), ("min", "Min"), ("center", "Center"), ("roi_max", "ROI Max")]:
            cb = Gtk.CheckButton(label=label)
            cb.set_active(self.scope_traces[key])
            cb.connect("toggled", self._on_scope_trace_toggled, key)
            self.scope_trace_checks[key] = cb
            sc_bar2.pack_start(cb, False, False, 0)

        self.spot_trace_box = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=4)
        sc_bar2.pack_start(self.spot_trace_box, False, False, 0)

        self.lbl_scope_readout = Gtk.Label(label="3.0 s/div | Scroll: zoom time | Drag: pan history | Drag X1/X2/Y1/Y2 handles")
        self.lbl_scope_readout.set_xalign(1.0)
        sc_bar2.pack_end(self.lbl_scope_readout, True, True, 4)

        # Scope drawing area
        self.scope_canvas = Gtk.DrawingArea()
        self.scope_canvas.set_size_request(-1, 210)
        self.scope_canvas.add_events(
            Gdk.EventMask.POINTER_MOTION_MASK
            | Gdk.EventMask.BUTTON_PRESS_MASK
            | Gdk.EventMask.BUTTON_RELEASE_MASK
            | Gdk.EventMask.SCROLL_MASK
            | Gdk.EventMask.LEAVE_NOTIFY_MASK
        )
        self.scope_canvas.connect("draw", self._on_draw_scope)
        self.scope_canvas.connect("button-press-event", self._on_scope_press)
        self.scope_canvas.connect("button-release-event", self._on_scope_release)
        self.scope_canvas.connect("motion-notify-event", self._on_scope_motion)
        self.scope_canvas.connect("scroll-event", self._on_scope_scroll)
        self.scope_canvas.connect("leave-notify-event", self._on_scope_leave)
        scope_box.pack_start(self.scope_canvas, True, True, 0)

        # --- Right 2-Column No-Scroll Control Deck (Widescreen Instrument Layout) ---
        right_deck = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        right_deck.set_size_request(670, -1)
        mid.pack_start(right_deck, False, False, 0)

        # Full-App Workspace Presets Bar (spans both control columns!)
        fr_wp = Gtk.Frame(label="Workspace Presets (All Settings)")
        right_deck.pack_start(fr_wp, False, False, 0)
        hb_wp = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        hb_wp.set_border_width(6)
        fr_wp.add(hb_wp)

        self.wp_combo = Gtk.ComboBoxText()
        self.wp_combo.connect("changed", self._on_wp_selected)
        hb_wp.pack_start(self.wp_combo, True, True, 0)

        btn_wp_save = Gtk.Button(label="Save As…")
        btn_wp_save.set_tooltip_text("Save ALL current settings (palette, span, curve, decon, split & scope) as a named preset")
        btn_wp_save.connect("clicked", self._on_wp_save_as)
        hb_wp.pack_start(btn_wp_save, False, False, 0)

        self.btn_wp_update = Gtk.Button(label="Update")
        self.btn_wp_update.set_tooltip_text("Overwrite the selected custom preset with current settings")
        self.btn_wp_update.connect("clicked", self._on_wp_update)
        hb_wp.pack_start(self.btn_wp_update, False, False, 0)

        self.btn_wp_del = Gtk.Button(label="Delete")
        self.btn_wp_del.set_tooltip_text("Delete the selected custom preset")
        self.btn_wp_del.connect("clicked", self._on_wp_delete)
        hb_wp.pack_start(self.btn_wp_del, False, False, 0)

        # Two balanced side-by-side columns so every control fits on screen with ZERO scrolling
        cols = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        right_deck.pack_start(cols, True, True, 0)

        col_a = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        col_a.set_size_request(325, -1)
        cols.pack_start(col_a, True, True, 0)

        col_b = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        col_b.set_size_request(335, -1)
        cols.pack_start(col_b, True, True, 0)

        # Column A: Telemetry + Display/Palette + Probes/ROI
        fr_stats = Gtk.Frame(label="Live Radiometric Telemetry")
        col_a.pack_start(fr_stats, False, False, 0)
        grid = Gtk.Grid(column_spacing=8, row_spacing=4)
        grid.set_border_width(8)
        fr_stats.add(grid)

        self.lbl_cursor = Gtk.Label(label="—")
        self.lbl_max = Gtk.Label(label="—")
        self.lbl_avg = Gtk.Label(label="—")
        self.lbl_min = Gtk.Label(label="—")
        self.lbl_roi = Gtk.Label(label="None (click+drag on image)")
        self.lbl_roi.set_line_wrap(True)

        for r, (k, lbl) in enumerate([
            ("Cursor:", self.lbl_cursor),
            ("Frame Max:", self.lbl_max),
            ("Frame Avg:", self.lbl_avg),
            ("Frame Min:", self.lbl_min),
            ("ROI Box:", self.lbl_roi),
        ]):
            kl = Gtk.Label(label=k)
            kl.set_xalign(0.0)
            lbl.set_xalign(0.0)
            grid.attach(kl, 0, r, 1, 1)
            grid.attach(lbl, 1, r, 1, 1)

        # Display & Palette frame (WITH VISUAL COLOR BAND SWATCHES!)
        fr_disp = Gtk.Frame(label="Display & Palette")
        col_a.pack_start(fr_disp, False, False, 0)
        vb_d = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
        vb_d.set_border_width(8)
        fr_disp.add(vb_d)

        self.cm_store = Gtk.ListStore(str, GdkPixbuf.Pixbuf)
        for name, (lut, _) in COLORMAPS.items():
            self.cm_store.append([name, make_swatch_pixbuf(lut, 64, 14)])
        self.cm_combo = Gtk.ComboBox.new_with_model(self.cm_store)
        cell_px = Gtk.CellRendererPixbuf()
        cell_tx = Gtk.CellRendererText()
        self.cm_combo.pack_start(cell_px, False)
        self.cm_combo.add_attribute(cell_px, "pixbuf", 1)
        self.cm_combo.pack_start(cell_tx, True)
        self.cm_combo.add_attribute(cell_tx, "text", 0)
        self.cm_combo.set_active(0)
        self.cm_combo.connect("changed", self._on_colormap_changed)
        vb_d.pack_start(self.cm_combo, False, False, 0)

        hb_u = Gtk.Box(spacing=6)
        hb_u.pack_start(Gtk.Label(label="Units:"), False, False, 0)
        self.unit_combo = Gtk.ComboBoxText()
        for u in ("C", "F", "K"):
            self.unit_combo.append_text(u)
        self.unit_combo.set_active(0)
        self.unit_combo.connect("changed", self._on_unit_changed)
        hb_u.pack_start(self.unit_combo, True, True, 0)

        hb_u.pack_start(Gtk.Label(label="Rot:"), False, False, 0)
        self.rot_combo = Gtk.ComboBoxText()
        for r in ("0° (Portrait)", "90° CW", "180°", "270° CCW"):
            self.rot_combo.append_text(r)
        self.rot_combo.set_active(0)
        self.rot_combo.connect("changed", self._on_rot_changed)
        hb_u.pack_start(self.rot_combo, True, True, 0)
        vb_d.pack_start(hb_u, False, False, 0)

        self.chk_smooth = Gtk.CheckButton(label="Smooth interpolation (off = raw pixels)")
        self.chk_smooth.set_active(True)
        self.chk_smooth.connect("toggled", self._on_opt_changed)
        vb_d.pack_start(self.chk_smooth, False, False, 0)

        hb_mk = Gtk.Box(spacing=6)
        self.chk_extrema = Gtk.CheckButton(label="Min/Max")
        self.chk_extrema.set_active(True)
        self.chk_extrema.connect("toggled", self._on_opt_changed)
        hb_mk.pack_start(self.chk_extrema, True, True, 0)

        self.chk_center = Gtk.CheckButton(label="Center")
        self.chk_center.set_active(True)
        self.chk_center.connect("toggled", self._on_opt_changed)
        hb_mk.pack_start(self.chk_center, True, True, 0)
        vb_d.pack_start(hb_mk, False, False, 0)

        # Probes & ROI frame (in Column A)
        fr_tools = Gtk.Frame(label="Probes, ROI & Split Controls")
        col_a.pack_start(fr_tools, False, False, 0)
        vb_t = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
        vb_t.set_border_width(8)
        fr_tools.add(vb_t)

        hb_clr = Gtk.Box(spacing=6)
        btn_clr_spots = Gtk.Button(label="Clear Spots")
        btn_clr_spots.connect("clicked", self._on_clear_spots)
        hb_clr.pack_start(btn_clr_spots, True, True, 0)
        btn_clr_roi = Gtk.Button(label="Clear ROI")
        btn_clr_roi.connect("clicked", self._on_clear_roi)
        hb_clr.pack_start(btn_clr_roi, True, True, 0)
        vb_t.pack_start(hb_clr, False, False, 0)

        lbl_hint = Gtk.Label(
            label="• Single left-click: place spot probe (S1..S8)\n"
                  "• Click + hold + drag: draw ROI box\n"
                  "• Right-click spot / ROI: remove it\n"
                  "• Drag glowing split handle: wipe Raw vs Enhanced\n"
                  "• Spots auto-appear on the oscilloscope!"
        )
        lbl_hint.set_xalign(0.0)
        lbl_hint.set_line_wrap(True)
        vb_t.pack_start(lbl_hint, False, False, 0)

        # Column B: Span + Histogram + S-Curve, and Detail Upscale & Deconvolution
        fr_span = Gtk.Frame(label="Span, Histogram & S-Curve Stretch")
        col_b.pack_start(fr_span, False, False, 0)
        vb_s = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=5)
        vb_s.set_border_width(8)
        fr_span.add(vb_s)

        self.span_combo = Gtk.ComboBoxText()
        self.span_combo.append("auto_pct", "Auto Contrast (2%–98% Stretch)")
        self.span_combo.append("auto_full", "Auto Full Span (Min–Max)")
        self.span_combo.append("manual", "Manual Span Lock (°C)")
        self.span_combo.set_active_id("auto_pct")
        self.span_combo.connect("changed", self._on_span_mode_changed)
        vb_s.pack_start(self.span_combo, False, False, 0)

        hb_sp = Gtk.Box(spacing=6)
        hb_sp.pack_start(Gtk.Label(label="Min °C:"), False, False, 0)
        self.spin_min = Gtk.SpinButton.new_with_range(-40.0, 450.0, 0.5)
        self.spin_min.set_digits(1)
        self.spin_min.set_value(20.0)
        self.spin_min.connect("value-changed", self._on_manual_span_changed)
        hb_sp.pack_start(self.spin_min, True, True, 0)

        hb_sp.pack_start(Gtk.Label(label="Max °C:"), False, False, 0)
        self.spin_max = Gtk.SpinButton.new_with_range(-40.0, 450.0, 0.5)
        self.spin_max.set_digits(1)
        self.spin_max.set_value(40.0)
        self.spin_max.connect("value-changed", self._on_manual_span_changed)
        hb_sp.pack_start(self.spin_max, True, True, 0)
        vb_s.pack_start(hb_sp, False, False, 0)

        btn_lock = Gtk.Button(label="Lock Current Frame Span")
        btn_lock.connect("clicked", self._on_lock_current_span)
        vb_s.pack_start(btn_lock, False, False, 0)

        # Histogram + Curve Canvas
        self.hist_canvas = Gtk.DrawingArea()
        self.hist_canvas.set_size_request(-1, 95)
        self.hist_canvas.connect("draw", self._on_draw_histogram)
        vb_s.pack_start(self.hist_canvas, False, False, 0)

        # Midpoint slider
        hb_mid = Gtk.Box(spacing=6)
        self.lbl_mid = Gtk.Label(label="Midpoint: 50%")
        self.lbl_mid.set_width_chars(14)
        self.lbl_mid.set_xalign(0.0)
        hb_mid.pack_start(self.lbl_mid, False, False, 0)
        self.scale_mid = Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL, 0.10, 0.90, 0.01)
        self.scale_mid.set_value(0.50)
        self.scale_mid.set_draw_value(False)
        self.scale_mid.connect("value-changed", self._on_curve_changed)
        hb_mid.pack_start(self.scale_mid, True, True, 0)
        vb_s.pack_start(hb_mid, False, False, 0)

        # S-Curve strength slider (-2.0 .. +2.0)
        hb_sc = Gtk.Box(spacing=6)
        self.lbl_scurve = Gtk.Label(label="S-Curve: +0.00")
        self.lbl_scurve.set_width_chars(15)
        self.lbl_scurve.set_xalign(0.0)
        hb_sc.pack_start(self.lbl_scurve, False, False, 0)
        self.scale_scurve = Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL, -2.0, 2.0, 0.05)
        self.scale_scurve.set_value(0.0)
        self.scale_scurve.set_draw_value(False)
        self.scale_scurve.set_tooltip_text("Positive: classic S-curve (midtone contrast) | Negative: inverse S-curve (lifts lows & knocks down highs)")
        self.scale_scurve.add_mark(0.0, Gtk.PositionType.BOTTOM, None)
        self.scale_scurve.connect("value-changed", self._on_curve_changed)
        hb_sc.pack_start(self.scale_scurve, True, True, 0)
        vb_s.pack_start(hb_sc, False, False, 0)

        btn_reset_curve = Gtk.Button(label="Reset Midpoint & S-Curve")
        btn_reset_curve.connect("clicked", self._on_reset_curve)
        vb_s.pack_start(btn_reset_curve, False, False, 0)

        # Detail Upscaling & Optical PSF Deconvolution Frame (Column B)
        fr_enh = Gtk.Frame(label="Detail Upscale & Optical Deconvolution")
        col_b.pack_start(fr_enh, False, False, 0)
        vb_e = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=5)
        vb_e.set_border_width(8)
        fr_enh.add(vb_e)

        self.enh_preset_combo = Gtk.ComboBoxText()
        for pid, plabel, *_ in ENHANCE_PRESETS:
            self.enh_preset_combo.append(pid, plabel)
        self.enh_preset_combo.set_active_id("balanced" if ENHANCE_LIB else "off")
        self.enh_preset_combo.connect("changed", self._on_enh_preset_changed)
        vb_e.pack_start(self.enh_preset_combo, False, False, 0)

        hb_up = Gtk.Box(spacing=6)
        hb_up.pack_start(Gtk.Label(label="Float32 Upscale:"), False, False, 0)
        self.enh_scale_combo = Gtk.ComboBoxText()
        for sc in (1, 2, 3, 4):
            self.enh_scale_combo.append(str(sc), f"{sc}× ({NATIVE_W*sc}×{NATIVE_H*sc})")
        self.enh_scale_combo.set_active_id(str(self.enh_scale))
        self.enh_scale_combo.connect("changed", self._on_enh_slider_changed)
        hb_up.pack_start(self.enh_scale_combo, True, True, 0)
        vb_e.pack_start(hb_up, False, False, 0)

        hb_dn = Gtk.Box(spacing=6)
        self.lbl_enh_dn = Gtk.Label(label=f"3DNR Temporal: {int(round(self.enh_denoise*100))}%")
        self.lbl_enh_dn.set_width_chars(17)
        self.lbl_enh_dn.set_xalign(0.0)
        hb_dn.pack_start(self.lbl_enh_dn, False, False, 0)
        self.scale_enh_dn = Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL, 0.0, 1.0, 0.05)
        self.scale_enh_dn.set_value(self.enh_denoise)
        self.scale_enh_dn.set_draw_value(False)
        self.scale_enh_dn.set_tooltip_text("Multi-frame motion-adaptive noise reduction (ZERO spatial blur — great before PSF deconvolution!)")
        self.scale_enh_dn.connect("value-changed", self._on_enh_slider_changed)
        hb_dn.pack_start(self.scale_enh_dn, True, True, 0)
        vb_e.pack_start(hb_dn, False, False, 0)

        hb_spn = Gtk.Box(spacing=6)
        self.lbl_enh_sp = Gtk.Label(label=f"Spatial Smooth: {int(round(self.enh_spatial*100))}%")
        self.lbl_enh_sp.set_width_chars(17)
        self.lbl_enh_sp.set_xalign(0.0)
        hb_spn.pack_start(self.lbl_enh_sp, False, False, 0)
        self.scale_enh_sp = Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL, 0.0, 1.0, 0.05)
        self.scale_enh_sp.set_value(self.enh_spatial)
        self.scale_enh_sp.set_draw_value(False)
        self.scale_enh_sp.set_tooltip_text("Edge-preserving bilateral spatial denoise (100% OFF at 0% — no hidden blur!)")
        self.scale_enh_sp.connect("value-changed", self._on_enh_slider_changed)
        hb_spn.pack_start(self.scale_enh_sp, True, True, 0)
        vb_e.pack_start(hb_spn, False, False, 0)

        hb_rl = Gtk.Box(spacing=6)
        self.lbl_enh_rl = Gtk.Label(label=f"PSF Deconv: {self.enh_deconv_iters} it")
        self.lbl_enh_rl.set_width_chars(17)
        self.lbl_enh_rl.set_xalign(0.0)
        hb_rl.pack_start(self.lbl_enh_rl, False, False, 0)
        self.scale_enh_rl = Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL, 0, 8, 1)
        self.scale_enh_rl.set_value(self.enh_deconv_iters)
        self.scale_enh_rl.set_draw_value(False)
        self.scale_enh_rl.connect("value-changed", self._on_enh_slider_changed)
        hb_rl.pack_start(self.scale_enh_rl, True, True, 0)
        vb_e.pack_start(hb_rl, False, False, 0)

        hb_psf = Gtk.Box(spacing=6)
        self.lbl_enh_psf = Gtk.Label(label=f"PSF Radius: {self.enh_psf_sigma:.2f}px")
        self.lbl_enh_psf.set_width_chars(17)
        self.lbl_enh_psf.set_xalign(0.0)
        hb_psf.pack_start(self.lbl_enh_psf, False, False, 0)
        self.scale_enh_psf = Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL, 0.40, 1.40, 0.05)
        self.scale_enh_psf.set_value(self.enh_psf_sigma)
        self.scale_enh_psf.set_draw_value(False)
        self.scale_enh_psf.connect("value-changed", self._on_enh_slider_changed)
        hb_psf.pack_start(self.scale_enh_psf, True, True, 0)
        vb_e.pack_start(hb_psf, False, False, 0)

        hb_dde = Gtk.Box(spacing=6)
        self.lbl_enh_dde = Gtk.Label(label=f"DDE Detail: {self.enh_dde_gain:.2f}")
        self.lbl_enh_dde.set_width_chars(17)
        self.lbl_enh_dde.set_xalign(0.0)
        hb_dde.pack_start(self.lbl_enh_dde, False, False, 0)
        self.scale_enh_dde = Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL, 0.0, 2.5, 0.05)
        self.scale_enh_dde.set_value(self.enh_dde_gain)
        self.scale_enh_dde.set_draw_value(False)
        self.scale_enh_dde.connect("value-changed", self._on_enh_slider_changed)
        hb_dde.pack_start(self.scale_enh_dde, True, True, 0)
        vb_e.pack_start(hb_dde, False, False, 0)

        # Movable Horizontal / Vertical Split Compare controls
        hb_split = Gtk.Box(spacing=6)
        hb_split.pack_start(Gtk.Label(label="Split Wipe:"), False, False, 0)
        self.split_combo = Gtk.ComboBoxText()
        self.split_combo.append("0", "Off")
        self.split_combo.append("1", "Vertical (L: Raw | R: Enh)")
        self.split_combo.append("2", "Horizontal (T: Raw / B: Enh)")
        self.split_combo.set_active_id("0")
        self.split_combo.connect("changed", self._on_enh_split_changed)
        hb_split.pack_start(self.split_combo, True, True, 0)

        btn_flip_split = Gtk.Button(label="⇄ Flip")
        btn_flip_split.set_tooltip_text("Toggle split orientation between Vertical and Horizontal")
        btn_flip_split.connect("clicked", self._on_flip_split)
        hb_split.pack_start(btn_flip_split, False, False, 0)
        vb_e.pack_start(hb_split, False, False, 0)

        if not ENHANCE_LIB:
            fr_enh.set_sensitive(False)
            fr_enh.set_tooltip_text("Native libthermal_enhance.so not found")

        # Status bar
        self.lbl_status = Gtk.Label(label="Ready — connect camera in USB Disk mode and click Connect Live.")
        self.lbl_status.set_xalign(0.0)
        root.pack_start(self.lbl_status, False, False, 2)

        self.show_all()
        self.pb_box.hide()

    # ---------------- Ports & Connection ----------------
    def _refresh_ports(self):
        prev_dev = self.port_combo.get_active_id()
        self.port_combo.remove_all()
        ports = find_camera_ports()
        uti_ports = [p for p in ports if p[2]]
        other_ports = [p for p in ports if not p[2]]

        if uti_ports:
            for label, dev, _ in uti_ports:
                self.port_combo.append(dev, label)
            for label, dev, _ in other_ports:
                self.port_combo.append(dev, label)
            self._known_uti_port = uti_ports[0][1]
            if prev_dev and any(dev == prev_dev for _, dev, _ in ports):
                self.port_combo.set_active_id(prev_dev)
            else:
                self.port_combo.set_active(0)
        else:
            self._known_uti_port = None
            self.port_combo.append("", "(UTi690B not detected — set USB Disk)")
            for label, dev, _ in other_ports:
                self.port_combo.append(dev, label)
            self.port_combo.set_active(0)

    def _on_autoconnect_toggled(self, cb):
        self.auto_connect = cb.get_active()
        if self.auto_connect:
            self._manual_disconnected = False
            if not self.connected and self._known_uti_port:
                self._connect_live(self._known_uti_port)

    def _startup_autoconnect(self):
        if self.auto_connect and not self.connected and not self._manual_disconnected:
            self._refresh_ports()
            if self._known_uti_port:
                self._connect_live(self._known_uti_port)
        return False

    def _poll_hotplug(self):
        if not self.connected:
            ports = find_camera_ports()
            uti = next((dev for _, dev, is_uti in ports if is_uti), None)
            if uti != self._known_uti_port:
                self._refresh_ports()
                if uti:
                    self._manual_disconnected = False
                    if self.auto_connect:
                        self.lbl_status.set_text(f"UTi690B detected on {os.path.basename(uti)} — auto-connecting...")
                        self._connect_live(uti)
                    else:
                        self.lbl_status.set_text(f"UTi690B detected on {os.path.basename(uti)} — click Connect Live!")
                else:
                    self._manual_disconnected = False
                    self.lbl_status.set_text("UTi690B disconnected — power on camera & select USB Disk mode.")
        return True

    def _load_sample_if_exists(self):
        sample = os.path.join(os.path.dirname(os.path.abspath(__file__)), "live_irayRaw.bin")
        if os.path.exists(sample) and os.path.getsize(sample) == RAW_BYTES:
            self._ingest_frame(open(sample, "rb").read(), time.time(), count_fps=False, log_scope=False)
            self.lbl_status.set_text("Loaded sample 192x256 frame — waiting for UTi690B USB-C...")

    def _connect_live(self, dev):
        if not dev or self.connected:
            return
        self._stop_playback()
        self.pb_box.hide()
        self.connected = True
        self._manual_disconnected = False
        self._temporal_valid = False
        self.btn_connect.set_label("Disconnect")
        self.fps_times.clear()
        if dev.startswith("tcp://"):
            self.worker = TCPStreamWorker(
                dev,
                on_frame=lambda b, ts: GLib.idle_add(self._on_live_frame, b, ts),
                on_status=lambda s: GLib.idle_add(self.lbl_status.set_text, s),
                on_error=lambda e: GLib.idle_add(self._on_worker_error, e),
            )
        else:
            self.worker = SerialStreamWorker(
                dev,
                on_frame=lambda b, ts: GLib.idle_add(self._on_live_frame, b, ts),
                on_status=lambda s: GLib.idle_add(self.lbl_status.set_text, s),
                on_error=lambda e: GLib.idle_add(self._on_worker_error, e),
            )
        self.worker.start()

    def _on_toggle_connect(self, _btn):
        if self.connected:
            self._manual_disconnected = True
            self._disconnect()
        else:
            dev = self.port_combo.get_active_id()
            if not dev:
                self._refresh_ports()
                dev = self.port_combo.get_active_id()
            if not dev:
                self.lbl_status.set_text("UTi690B not detected — power on camera, select USB Mode → USB Disk, then Connect Live.")
                return
            self._connect_live(dev)

    def _disconnect(self):
        if self.worker:
            self.worker.stop()
            self.worker = None
        self.connected = False
        self.btn_connect.set_label("Connect Live")
        if self.recording:
            self.btn_rec.set_active(False)
        self.lbl_status.set_text("Disconnected cleanly (camera USB-C console released).")
        self.lbl_fps.set_text("0.0 FPS")

    def _on_worker_error(self, msg):
        self._disconnect()
        self._known_uti_port = None
        self.lbl_status.set_text(msg)

    # ---------------- Full-App Workspace Presets & Auto-Restore ----------------
    def _load_custom_presets(self):
        self.custom_presets = {}
        try:
            if os.path.exists(PRESETS_FILE):
                data = json.load(open(PRESETS_FILE, "r", encoding="utf-8"))
                if isinstance(data, dict):
                    self.custom_presets = data
        except Exception:
            self.custom_presets = {}

    def _save_custom_presets(self):
        try:
            os.makedirs(CONFIG_DIR, exist_ok=True)
            with open(PRESETS_FILE, "w", encoding="utf-8") as f:
                json.dump(self.custom_presets, f, indent=2)
        except Exception as e:
            self.lbl_status.set_text(f"Failed to save presets: {e}")

    def _collect_workspace_state(self):
        return {
            "colormap_name": self.colormap_name,
            "unit": self.unit,
            "rotation": self.rotation,
            "smooth_scale": self.smooth_scale,
            "show_extrema": self.show_extrema,
            "show_center": self.show_center,
            "span_mode": self.span_mode,
            "manual_min_c": round(self.manual_min_c, 2),
            "manual_max_c": round(self.manual_max_c, 2),
            "curve_mid": round(self.curve_mid, 3),
            "curve_s": round(self.curve_s, 3),
            "enh_scale": self.enh_scale,
            "enh_denoise": round(self.enh_denoise, 3),
            "enh_spatial": round(self.enh_spatial, 3),
            "enh_deconv_iters": self.enh_deconv_iters,
            "enh_psf_sigma": round(self.enh_psf_sigma, 3),
            "enh_dde_gain": round(self.enh_dde_gain, 3),
            "enh_split_mode": self.enh_split_mode,
            "enh_split_pos": round(self.enh_split_pos, 3),
            "scope_timebase_s": round(self.scope_timebase_s, 2),
            "scope_y_auto": self.scope_y_auto,
            "scope_y_min_c": round(self.scope_y_min_c, 2),
            "scope_y_max_c": round(self.scope_y_max_c, 2),
            "scope_traces": dict(self.scope_traces),
        }

    def _apply_workspace_state(self, st):
        if not isinstance(st, dict):
            return
        self._applying_preset = True
        self._enh_updating_ui = True
        try:
            # Display & Palette
            cm = st.get("colormap_name", self.colormap_name)
            if cm in COLORMAPS:
                self.colormap_name = cm
                for idx, row in enumerate(self.cm_store):
                    if row[0] == cm:
                        self.cm_combo.set_active(idx)
                        break
            u = st.get("unit", self.unit)
            if u in ("C", "F", "K"):
                self.unit = u
                self.unit_combo.set_active(["C", "F", "K"].index(u))
            rot = int(st.get("rotation", self.rotation))
            if rot in (0, 90, 180, 270):
                old_rot = self.rotation
                self.rotation = rot
                self.rot_combo.set_active([0, 90, 180, 270].index(rot))
                if rot != old_rot:
                    self._temporal_valid = False
            self.smooth_scale = bool(st.get("smooth_scale", self.smooth_scale))
            self.show_extrema = bool(st.get("show_extrema", self.show_extrema))
            self.show_center = bool(st.get("show_center", self.show_center))
            self.chk_smooth.set_active(self.smooth_scale)
            self.chk_extrema.set_active(self.show_extrema)
            self.chk_center.set_active(self.show_center)

            # Span, Histogram & S-Curve
            sm = st.get("span_mode", self.span_mode)
            if sm in ("auto_pct", "auto_full", "manual"):
                self.span_mode = sm
                self.span_combo.set_active_id(sm)
            self.manual_min_c = float(st.get("manual_min_c", self.manual_min_c))
            self.manual_max_c = float(st.get("manual_max_c", self.manual_max_c))
            self.spin_min.set_value(self.manual_min_c)
            self.spin_max.set_value(self.manual_max_c)
            self._smooth_lo = None
            self._smooth_hi = None
            self.curve_mid = max(0.10, min(0.90, float(st.get("curve_mid", self.curve_mid))))
            self.curve_s = max(-2.0, min(2.0, float(st.get("curve_s", self.curve_s))))
            self.scale_mid.set_value(self.curve_mid)
            self.scale_scurve.set_value(self.curve_s)
            self.lbl_mid.set_text(f"Midpoint: {int(round(self.curve_mid * 100))}%")
            self.lbl_scurve.set_text(f"S-Curve: {self.curve_s:+.2f}")
            self._rebuild_curve_lut()

            # Detail Upscale, Deconvolution & Split Wipe
            if ENHANCE_LIB is not None:
                self.enh_scale = max(1, min(4, int(st.get("enh_scale", self.enh_scale))))
                self.enh_denoise = max(0.0, min(1.0, float(st.get("enh_denoise", self.enh_denoise))))
                self.enh_spatial = max(0.0, min(1.0, float(st.get("enh_spatial", self.enh_spatial))))
                self.enh_deconv_iters = max(0, min(8, int(st.get("enh_deconv_iters", self.enh_deconv_iters))))
                self.enh_psf_sigma = max(0.40, min(1.40, float(st.get("enh_psf_sigma", self.enh_psf_sigma))))
                self.enh_dde_gain = max(0.0, min(2.5, float(st.get("enh_dde_gain", self.enh_dde_gain))))
                self.enh_split_mode = int(st.get("enh_split_mode", self.enh_split_mode))
                if self.enh_split_mode not in (0, 1, 2):
                    self.enh_split_mode = 0
                self.enh_split_pos = max(0.05, min(0.95, float(st.get("enh_split_pos", self.enh_split_pos))))
                self.enh_scale_combo.set_active_id(str(self.enh_scale))
                self.scale_enh_dn.set_value(self.enh_denoise)
                self.scale_enh_sp.set_value(self.enh_spatial)
                self.scale_enh_rl.set_value(self.enh_deconv_iters)
                self.scale_enh_psf.set_value(self.enh_psf_sigma)
                self.scale_enh_dde.set_value(self.enh_dde_gain)
                self.split_combo.set_active_id(str(self.enh_split_mode))
                self._update_enh_labels()
                self._sync_enh_subpreset_label()

            # Oscilloscope settings
            tb = max(1.0, min(3600.0, float(st.get("scope_timebase_s", self.scope_timebase_s))))
            self.scope_timebase_s = tb
            self.entry_timebase.set_text(f"{tb:g}")
            self.scope_y_min_c = float(st.get("scope_y_min_c", self.scope_y_min_c))
            self.scope_y_max_c = float(st.get("scope_y_max_c", self.scope_y_max_c))
            self.spin_y_min.set_value(self.scope_y_min_c)
            self.spin_y_max.set_value(self.scope_y_max_c)
            self.scope_y_auto = bool(st.get("scope_y_auto", self.scope_y_auto))
            self.chk_y_auto.set_active(self.scope_y_auto)
            traces = st.get("scope_traces")
            if isinstance(traces, dict):
                for k in self.scope_traces:
                    if k in traces:
                        self.scope_traces[k] = bool(traces[k])
                        if k in self.scope_trace_checks:
                            self.scope_trace_checks[k].set_active(self.scope_traces[k])
        finally:
            self._enh_updating_ui = False
            self._applying_preset = False

        if self.raw_bytes:
            self._ingest_frame(self.raw_bytes, time.time(), count_fps=False, log_scope=False)
        else:
            self.canvas.queue_draw()
            self.hist_canvas.queue_draw()
            self.scope_canvas.queue_draw()

    def _sync_enh_subpreset_label(self):
        matched = "custom"
        for k, _lbl, sc, dn, sp, rl, psf, dde in ENHANCE_PRESETS:
            if sc is None:
                continue
            if (
                sc == self.enh_scale
                and abs(dn - self.enh_denoise) < 0.01
                and abs(sp - self.enh_spatial) < 0.01
                and rl == self.enh_deconv_iters
                and abs(psf - self.enh_psf_sigma) < 0.01
                and abs(dde - self.enh_dde_gain) < 0.01
            ):
                matched = k
                break
        self.enh_preset_combo.set_active_id(matched)

    def _populate_workspace_preset_combo(self, select_key=None):
        self._applying_preset = True
        try:
            self.wp_combo.remove_all()
            self.wp_combo.append("__custom__", "(Unsaved / Modified)")
            for name in sorted(self.custom_presets.keys(), key=str.lower):
                self.wp_combo.append(f"user:{name}", f"★ {name}")
            for name in BUILTIN_WORKSPACE_PRESETS.keys():
                self.wp_combo.append(f"builtin:{name}", name)
            target = select_key or self.active_preset_key or "builtin:Balanced PCB (Ironbow 3×)"
            if not self.wp_combo.set_active_id(target):
                self.wp_combo.set_active_id("__custom__")
            self._update_wp_buttons()
        finally:
            self._applying_preset = False

    def _update_wp_buttons(self):
        aid = self.wp_combo.get_active_id() or ""
        is_user = aid.startswith("user:")
        self.btn_wp_update.set_sensitive(is_user)
        self.btn_wp_del.set_sensitive(is_user)

    def _on_wp_selected(self, combo):
        if self._applying_preset:
            return
        aid = combo.get_active_id() or ""
        self._update_wp_buttons()
        if aid.startswith("user:"):
            name = aid[5:]
            st = self.custom_presets.get(name)
            if st:
                self.active_preset_key = aid
                self._apply_workspace_state(st)
                self.lbl_status.set_text(f"Loaded custom preset: {name}")
        elif aid.startswith("builtin:"):
            name = aid[8:]
            st = BUILTIN_WORKSPACE_PRESETS.get(name)
            if st:
                self.active_preset_key = aid
                self._apply_workspace_state(st)
                self.lbl_status.set_text(f"Loaded preset: {name}")

    def _on_wp_save_as(self, _btn):
        dlg = Gtk.Dialog(title="Save Workspace Preset", transient_for=self, flags=0)
        dlg.add_buttons(Gtk.STOCK_CANCEL, Gtk.ResponseType.CANCEL, "Save Preset", Gtk.ResponseType.OK)
        dlg.set_default_response(Gtk.ResponseType.OK)
        box = dlg.get_content_area()
        box.set_border_width(12)
        box.set_spacing(8)
        box.pack_start(Gtk.Label(label="Preset name (saves ALL palette, span, curve, decon, split & scope settings):"), False, False, 0)
        entry = Gtk.Entry()
        entry.set_activates_default(True)
        aid = self.wp_combo.get_active_id() or ""
        if aid.startswith("user:"):
            entry.set_text(aid[5:])
        entry.set_placeholder_text("e.g. SMD Board Debug, Motor Thermal Watch...")
        box.pack_start(entry, False, False, 0)
        dlg.show_all()
        resp = dlg.run()
        name = entry.get_text().strip()
        dlg.destroy()
        if resp != Gtk.ResponseType.OK or not name:
            return
        self.custom_presets[name] = self._collect_workspace_state()
        self._save_custom_presets()
        self.active_preset_key = f"user:{name}"
        self._populate_workspace_preset_combo(self.active_preset_key)
        self.lbl_status.set_text(f"Saved custom preset '{name}' → {PRESETS_FILE}")

    def _on_wp_update(self, _btn):
        aid = self.wp_combo.get_active_id() or ""
        if not aid.startswith("user:"):
            return
        name = aid[5:]
        self.custom_presets[name] = self._collect_workspace_state()
        self._save_custom_presets()
        self.lbl_status.set_text(f"Updated custom preset '{name}' with current settings.")

    def _on_wp_delete(self, _btn):
        aid = self.wp_combo.get_active_id() or ""
        if not aid.startswith("user:"):
            return
        name = aid[5:]
        if name in self.custom_presets:
            del self.custom_presets[name]
            self._save_custom_presets()
            self.active_preset_key = "__custom__"
            self._populate_workspace_preset_combo("__custom__")
            self.lbl_status.set_text(f"Deleted custom preset '{name}'.")

    def _save_last_state(self):
        try:
            os.makedirs(CONFIG_DIR, exist_ok=True)
            payload = {
                "active_preset_key": self.wp_combo.get_active_id() or "",
                "state": self._collect_workspace_state(),
            }
            with open(LAST_STATE_FILE, "w", encoding="utf-8") as f:
                json.dump(payload, f, indent=2)
        except Exception:
            pass

    def _restore_last_state(self):
        try:
            if os.path.exists(LAST_STATE_FILE):
                payload = json.load(open(LAST_STATE_FILE, "r", encoding="utf-8"))
                st = payload.get("state")
                if isinstance(st, dict):
                    self._apply_workspace_state(st)
                key = payload.get("active_preset_key", "")
                if key:
                    self.active_preset_key = key
                    self._populate_workspace_preset_combo(key)
        except Exception:
            pass

    # ---------------- Display, Curve & Probe Controls ----------------
    def _on_pause_toggled(self, btn):
        self.paused = btn.get_active()

    def _on_colormap_changed(self, combo):
        if self._applying_preset:
            return
        it = combo.get_active_iter()
        if it:
            self.colormap_name = self.cm_store.get_value(it, 0)
            self._rerender_current(advance_temporal=False)

    def _on_unit_changed(self, _w):
        if self._applying_preset:
            return
        self.unit = self.unit_combo.get_active_text()
        self._update_labels()
        self.canvas.queue_draw()
        self.hist_canvas.queue_draw()
        self.scope_canvas.queue_draw()

    def _on_rot_changed(self, _w):
        if self._applying_preset:
            return
        self.rotation = [0, 90, 180, 270][self.rot_combo.get_active()]
        self._temporal_valid = False
        self.spots.clear()
        self._rebuild_spot_trace_toggles()
        self.roi = None
        if self.raw_bytes:
            self._ingest_frame(self.raw_bytes, time.time(), count_fps=False, log_scope=False)

    def _on_opt_changed(self, _w):
        if self._applying_preset:
            return
        self.smooth_scale = self.chk_smooth.get_active()
        self.show_extrema = self.chk_extrema.get_active()
        self.show_center = self.chk_center.get_active()
        self._rerender_current(advance_temporal=False)

    def _on_span_mode_changed(self, _w):
        if self._applying_preset:
            return
        self.span_mode = self.span_combo.get_active_id()
        self._smooth_lo = None
        self._smooth_hi = None
        self._rerender_current(advance_temporal=False)

    def _on_manual_span_changed(self, _w):
        if self._applying_preset:
            return
        lo = self.spin_min.get_value()
        hi = self.spin_max.get_value()
        if hi <= lo + 0.1:
            hi = lo + 0.5
        self.manual_min_c = lo
        self.manual_max_c = hi
        if self.span_mode == "manual":
            self._rerender_current(advance_temporal=False)

    def _on_lock_current_span(self, _btn):
        self.spin_min.set_value(round(self.cur_span_min_c, 1))
        self.spin_max.set_value(round(self.cur_span_max_c, 1))
        self.manual_min_c = self.spin_min.get_value()
        self.manual_max_c = self.spin_max.get_value()
        self.span_combo.set_active_id("manual")
        self._rerender_current(advance_temporal=False)

    def _on_curve_changed(self, _w):
        if self._applying_preset:
            return
        self.curve_mid = self.scale_mid.get_value()
        self.curve_s = self.scale_scurve.get_value()
        self.lbl_mid.set_text(f"Midpoint: {int(round(self.curve_mid * 100))}%")
        self.lbl_scurve.set_text(f"S-Curve: {self.curve_s:+.2f}")
        self._rebuild_curve_lut()
        self._rerender_current(advance_temporal=False)

    def _on_reset_curve(self, _btn):
        self.scale_mid.set_value(0.50)
        self.scale_scurve.set_value(0.0)
        self._on_curve_changed(None)

    def _on_enh_preset_changed(self, combo):
        if self._enh_updating_ui:
            return
        pid = combo.get_active_id()
        for k, _lbl, sc, dn, sp, rl, psf, dde in ENHANCE_PRESETS:
            if k == pid and sc is not None:
                self._enh_updating_ui = True
                self.enh_scale = sc
                self.enh_denoise = dn
                self.enh_spatial = sp
                self.enh_deconv_iters = rl
                self.enh_psf_sigma = psf
                self.enh_dde_gain = dde
                self.enh_scale_combo.set_active_id(str(sc))
                self.scale_enh_dn.set_value(dn)
                self.scale_enh_sp.set_value(sp)
                self.scale_enh_rl.set_value(rl)
                self.scale_enh_psf.set_value(psf)
                self.scale_enh_dde.set_value(dde)
                self._update_enh_labels()
                self._enh_updating_ui = False
                self._rerender_current(advance_temporal=False)
                break

    def _update_enh_labels(self):
        self.lbl_enh_dn.set_text(f"3DNR Temporal: {int(round(self.enh_denoise * 100))}%")
        self.lbl_enh_sp.set_text(f"Spatial Smooth: {int(round(self.enh_spatial * 100))}%")
        self.lbl_enh_rl.set_text(f"PSF Deconv: {self.enh_deconv_iters} it")
        self.lbl_enh_psf.set_text(f"PSF Radius: {self.enh_psf_sigma:.2f}px")
        self.lbl_enh_dde.set_text(f"DDE Detail: {self.enh_dde_gain:.2f}")

    def _on_enh_slider_changed(self, _w):
        if self._enh_updating_ui:
            return
        self._enh_updating_ui = True
        sc_id = self.enh_scale_combo.get_active_id()
        self.enh_scale = int(sc_id) if sc_id else 1
        self.enh_denoise = self.scale_enh_dn.get_value()
        self.enh_spatial = self.scale_enh_sp.get_value()
        self.enh_deconv_iters = int(round(self.scale_enh_rl.get_value()))
        self.enh_psf_sigma = self.scale_enh_psf.get_value()
        self.enh_dde_gain = self.scale_enh_dde.get_value()
        self._update_enh_labels()
        self.enh_preset_combo.set_active_id("custom")
        self._enh_updating_ui = False
        self._rerender_current(advance_temporal=False)

    def _on_enh_split_changed(self, combo):
        if self._enh_updating_ui:
            return
        sid = combo.get_active_id()
        self.enh_split_mode = int(sid) if sid else 0
        self._rerender_current(advance_temporal=False)

    def _on_flip_split(self, _btn):
        if self.enh_split_mode == 1:
            self.enh_split_mode = 2
        elif self.enh_split_mode == 2:
            self.enh_split_mode = 1
        else:
            self.enh_split_mode = 1
        self._enh_updating_ui = True
        self.split_combo.set_active_id(str(self.enh_split_mode))
        self._enh_updating_ui = False
        self._rerender_current(advance_temporal=False)

    def _is_split_active(self):
        return (
            self.enh_split_mode in (1, 2)
            and ENHANCE_LIB is not None
            and (
                self.enh_scale > 1
                or self.enh_denoise > 0.01
                or self.enh_spatial > 0.01
                or self.enh_deconv_iters > 0
                or self.enh_dde_gain > 0.01
            )
        )

    def _is_near_split(self, cx, cy):
        if not self._is_split_active():
            return False
        ix, iy, iw, ih = self.img_rect
        if not (ix - 8 <= cx <= ix + iw + 8 and iy - 8 <= cy <= iy + ih + 8):
            return False
        if self.enh_split_mode == 1:
            sx = ix + self.enh_split_pos * iw
            return abs(cx - sx) <= 12.0
        sy = iy + self.enh_split_pos * ih
        return abs(cy - sy) <= 12.0

    def _set_canvas_cursor(self, name):
        win = self.canvas.get_window()
        if not win:
            return
        if name:
            cur = Gdk.Cursor.new_from_name(self.canvas.get_display(), name)
        else:
            cur = None
        win.set_cursor(cur)

    def _on_clear_spots(self, _btn):
        self.spots.clear()
        self._rebuild_spot_trace_toggles()
        self.canvas.queue_draw()
        self.scope_canvas.queue_draw()

    def _on_clear_roi(self, _btn):
        self.roi = None
        self.dragging_roi = False
        self.press_canvas_xy = None
        self.press_img_xy = None
        self._update_labels()
        self.canvas.queue_draw()

    def _rebuild_spot_trace_toggles(self):
        for child in self.spot_trace_box.get_children():
            self.spot_trace_box.remove(child)
        for sp in self.spots:
            cb = Gtk.CheckButton(label=f"S{sp['id']}")
            cb.set_active(sp["graph"])
            cb.connect("toggled", self._on_spot_graph_toggled, sp["id"])
            self.spot_trace_box.pack_start(cb, False, False, 0)
        self.spot_trace_box.show_all()

    def _on_spot_graph_toggled(self, cb, sid):
        for sp in self.spots:
            if sp["id"] == sid:
                sp["graph"] = cb.get_active()
                break
        self.scope_canvas.queue_draw()

    def _on_key_press(self, _win, ev):
        # Don't steal Space when typing inside an Entry or SpinButton
        focus = self.get_focus()
        if isinstance(focus, (Gtk.Entry, Gtk.SpinButton)):
            return False
        if ev.keyval == Gdk.KEY_space:
            self.btn_pause.set_active(not self.btn_pause.get_active())
            return True
        return False

    # ---------------- Scope Controls ----------------
    def _on_scope_pause_toggled(self, btn):
        self.scope_paused = btn.get_active()
        if self.scope_paused and self.scope_hist:
            self.scope_follow = False
            self.scope_view_end_t = self.scope_hist[-1][0]
            self._init_cursors_in_view()
        self.scope_canvas.queue_draw()

    def _on_scope_live_edge(self, _btn):
        self.scope_follow = True
        self.btn_scope_pause.set_active(False)
        self.scope_canvas.queue_draw()

    def _on_scope_clear(self, _btn):
        self.scope_hist.clear()
        self.scope_t0 = None
        self.scope_follow = True
        self.scope_view_end_t = 0.0
        self.scope_canvas.queue_draw()

    def _on_timebase_apply(self, entry):
        try:
            v = float(entry.get_text().strip())
            v = max(1.0, min(3600.0, v))
            self.scope_timebase_s = v
            entry.set_text(f"{v:g}")
            self.scope_canvas.queue_draw()
        except ValueError:
            entry.set_text(f"{self.scope_timebase_s:g}")
        return False

    def _zoom_timebase(self, factor, anchor_frac=0.5):
        t_lo, t_hi = self._get_scope_t_window()
        anchor_t = t_lo + anchor_frac * (t_hi - t_lo)
        new_span = max(1.0, min(3600.0, self.scope_timebase_s * factor))
        self.scope_timebase_s = new_span
        self.entry_timebase.set_text(f"{new_span:.1f}".rstrip("0").rstrip("."))
        if not self.scope_follow:
            new_lo = anchor_t - anchor_frac * new_span
            max_t = self.scope_hist[-1][0] if self.scope_hist else 0.0
            self.scope_view_end_t = max(0.0, min(max_t, new_lo + new_span))
        self.scope_canvas.queue_draw()

    def _on_scope_y_auto_toggled(self, cb):
        if self._applying_preset:
            return
        self.scope_y_auto = cb.get_active()
        if not self.scope_y_auto:
            self.spin_y_min.set_value(round(self.scope_cur_y_lo, 1))
            self.spin_y_max.set_value(round(self.scope_cur_y_hi, 1))
        self.scope_canvas.queue_draw()

    def _on_scope_y_manual_changed(self, _w):
        if self._applying_preset:
            return
        lo = self.spin_min_val = self.spin_y_min.get_value()
        hi = self.spin_y_max.get_value()
        if hi <= lo + 0.2:
            hi = lo + 0.5
        self.scope_y_min_c = lo
        self.scope_y_max_c = hi
        if self.scope_y_auto:
            self.chk_y_auto.set_active(False)
        self.scope_canvas.queue_draw()

    def _init_cursors_in_view(self):
        t_lo, t_hi = self._get_scope_t_window()
        if not (t_lo <= self.cx1_t <= t_hi):
            self.cx1_t = t_lo + 0.25 * (t_hi - t_lo)
        if not (t_lo <= self.cx2_t <= t_hi):
            self.cx2_t = t_lo + 0.75 * (t_hi - t_lo)
        y_lo, y_hi = self.scope_cur_y_lo, self.scope_cur_y_hi
        if not (y_lo <= self.cy1_c <= y_hi):
            self.cy1_c = y_lo + 0.30 * (y_hi - y_lo)
        if not (y_lo <= self.cy2_c <= y_hi):
            self.cy2_c = y_lo + 0.70 * (y_hi - y_lo)

    def _on_x_cursors_toggled(self, btn):
        self.show_x_cursors = btn.get_active()
        if self.show_x_cursors:
            self._init_cursors_in_view()
        self.scope_canvas.queue_draw()

    def _on_y_cursors_toggled(self, btn):
        self.show_y_cursors = btn.get_active()
        if self.show_y_cursors:
            self._init_cursors_in_view()
        self.scope_canvas.queue_draw()

    def _on_scope_trace_toggled(self, cb, key):
        if self._applying_preset:
            return
        self.scope_traces[key] = cb.get_active()
        self.scope_canvas.queue_draw()

    # ---------------- Frame Ingestion & Rendering ----------------
    def _on_live_frame(self, raw_bytes, ts):
        if not self.connected:
            return False
        if self.recording and self.rec_file is not None:
            self._write_rec_frame(raw_bytes, ts)
        if not self.paused:
            self._ingest_frame(raw_bytes, ts, count_fps=True, log_scope=not self.scope_paused)
        return False

    def _rotate_vals(self, native_vals):
        if self.rotation == 0:
            return native_vals, NATIVE_W, NATIVE_H
        out = array.array("H", [0]) * (NATIVE_W * NATIVE_H)
        if self.rotation == 90:
            nw, nh = NATIVE_H, NATIVE_W
            for y in range(NATIVE_H):
                row_off = y * NATIVE_W
                nx = NATIVE_H - 1 - y
                for x in range(NATIVE_W):
                    out[x * nw + nx] = native_vals[row_off + x]
            return out, nw, nh
        if self.rotation == 180:
            return array.array("H", native_vals[::-1]), NATIVE_W, NATIVE_H
        nw, nh = NATIVE_H, NATIVE_W
        for y in range(NATIVE_H):
            row_off = y * NATIVE_W
            for x in range(NATIVE_W):
                out[(NATIVE_W - 1 - x) * nw + y] = native_vals[row_off + x]
        return out, nw, nh

    def _ingest_frame(self, raw_bytes, ts, count_fps=True, log_scope=True):
        self.raw_bytes = raw_bytes
        native = array.array("H")
        native.frombytes(raw_bytes)
        if sys.byteorder != "little":
            native.byteswap()

        vals, w, h = self._rotate_vals(native)
        self.frame_vals = vals
        self.disp_w = w
        self.disp_h = h

        mn = min(vals)
        mx = max(vals)
        avg = sum(vals) / len(vals)
        mn_idx = vals.index(mn)
        mx_idx = vals.index(mx)
        self.min_xy = (mn_idx % w, mn_idx // w)
        self.max_xy = (mx_idx % w, mx_idx // w)

        self.cur_min_c = raw_to_c(mn)
        self.cur_max_c = raw_to_c(mx)
        self.cur_avg_c = raw_to_c(avg)
        center_c = raw_to_c(vals[(h // 2) * w + (w // 2)])

        if count_fps:
            self.fps_times.append(ts)
            if len(self.fps_times) >= 2:
                dt = self.fps_times[-1] - self.fps_times[0]
                fps = (len(self.fps_times) - 1) / dt if dt > 0 else 0.0
                self.lbl_fps.set_text(f"{fps:.1f} FPS")

        if log_scope:
            if self.scope_t0 is None:
                self.scope_t0 = ts
            t_rel = ts - self.scope_t0
            rs = self._get_roi_stats()
            roi_max = rs[2] if rs else None
            spot_map = {}
            for sp in self.spots:
                sx, sy = sp["x"], sp["y"]
                if 0 <= sx < w and 0 <= sy < h:
                    spot_map[sp["id"]] = raw_to_c(vals[sy * w + sx])
            self.scope_hist.append((t_rel, self.cur_max_c, self.cur_avg_c, self.cur_min_c, center_c, roi_max, spot_map))
            if self.scope_follow:
                self.scope_view_end_t = t_rel

        self._rerender_current(advance_temporal=count_fps)

    def _compute_span_u16(self, advance_smooth=False):
        vals = self.frame_vals
        if not vals:
            return 4700.0, 4900.0
        if self.span_mode == "manual":
            t_lo = (self.manual_min_c + 273.15) * 16.0
            t_hi = (self.manual_max_c + 273.15) * 16.0
            self._smooth_lo = t_lo
            self._smooth_hi = t_hi
        else:
            if self.span_mode == "auto_pct":
                sample = sorted(vals[::8])
                n = len(sample)
                p_lo = (n - 1) * 0.02
                p_hi = (n - 1) * 0.98
                i0 = int(p_lo)
                i1 = min(n - 1, i0 + 1)
                t_lo = sample[i0] + (p_lo - i0) * (sample[i1] - sample[i0])
                j0 = int(p_hi)
                j1 = min(n - 1, j0 + 1)
                t_hi = sample[j0] + (p_hi - j0) * (sample[j1] - sample[j0])
            else:
                t_lo = float(min(vals))
                t_hi = float(max(vals))

            if self._smooth_lo is None or self._smooth_hi is None:
                self._smooth_lo = t_lo
                self._smooth_hi = t_hi
            elif advance_smooth:
                cur_span = max(16.0, self._smooth_hi - self._smooth_lo)
                # Adaptive EMA: ultra-smooth against tiny 1-2 count sensor/ambient jitter,
                # fast response when panning to a much hotter/cooler object!
                err_lo = abs(t_lo - self._smooth_lo) / cur_span
                err_hi = abs(t_hi - self._smooth_hi) / cur_span
                a_lo = 0.07 if err_lo < 0.06 else min(0.45, 0.07 + err_lo * 1.4)
                a_hi = 0.07 if err_hi < 0.06 else min(0.45, 0.07 + err_hi * 1.4)
                self._smooth_lo += a_lo * (t_lo - self._smooth_lo)
                self._smooth_hi += a_hi * (t_hi - self._smooth_hi)

        lo, hi = self._smooth_lo, self._smooth_hi
        if hi <= lo + 1.0:
            hi = lo + 1.0
        self.cur_span_min_c = raw_to_c(lo)
        self.cur_span_max_c = raw_to_c(hi)
        return lo, hi

    def _rerender_current(self, advance_temporal=False):
        if not self.frame_vals:
            return
        lo, hi = self._compute_span_u16(advance_smooth=advance_temporal)
        span = hi - lo
        scale = 255.0 / span
        curve = self.curve_lut256

        # Anti-aliased 64-bin histogram (linear bin splatting + 3-tap smooth removes
        # integer 1/16 C picket-fence comb beating & height jumping!)
        raw_bins = [0.0] * 64
        h_scale = 63.0 / span
        for v in self.frame_vals[::4]:
            f = (v - lo) * h_scale
            if f <= 0.0:
                raw_bins[0] += 1.0
            elif f >= 63.0:
                raw_bins[63] += 1.0
            else:
                b0 = int(f)
                frac = f - b0
                raw_bins[b0] += 1.0 - frac
                raw_bins[b0 + 1] += frac
        bins = [0.0] * 64
        for i in range(64):
            l_v = raw_bins[i - 1] if i > 0 else raw_bins[i]
            r_v = raw_bins[i + 1] if i < 63 else raw_bins[i]
            bins[i] = 0.20 * l_v + 0.60 * raw_bins[i] + 0.20 * r_v
        self.hist_bins = bins
        peak = max(1.0, max(bins))
        if advance_temporal:
            # Smooth Y-axis normalization so histogram never pumps up/down on 1-LSB ticks
            self._hist_max_smooth += 0.14 * (peak - self._hist_max_smooth)
        else:
            self._hist_max_smooth = peak
        self.hist_lo_u16 = lo
        self.hist_hi_u16 = hi

        _, pal_flat = COLORMAPS[self.colormap_name]
        use_enh = (
            ENHANCE_LIB is not None
            and (
                self.enh_scale > 1
                or self.enh_denoise > 0.01
                or self.enh_spatial > 0.01
                or self.enh_deconv_iters > 0
                or self.enh_dde_gain > 0.01
            )
        )

        if use_enh:
            sw, sh = self.disp_w, self.disp_h
            sc = max(1, min(4, self.enh_scale))
            dw, dh = sw * sc, sh * sc
            raw_bytes_rot = self.frame_vals.tobytes()
            raw_c = (ctypes.c_uint16 * (sw * sh)).from_buffer_copy(raw_bytes_rot)
            out_buf = (ctypes.c_uint8 * (dw * dh * 3))()

            if advance_temporal:
                ctypes.memmove(self._temporal_prev, self._temporal_buf, ctypes.sizeof(self._temporal_buf))
                tbuf = self._temporal_buf
                tvalid = 1 if self._temporal_valid else 0
                self._temporal_valid = True
            else:
                # Slider tweak on static/paused frame: never double-blend temporal state
                tbuf = (ctypes.c_float * (sw * sh))()
                if self._temporal_valid:
                    ctypes.memmove(tbuf, self._temporal_prev, ctypes.sizeof(tbuf))
                    tvalid = 1
                else:
                    tvalid = 0

            ENHANCE_LIB.enhance_thermal_frame(
                raw_c,
                sw,
                sh,
                tbuf,
                tvalid,
                float(self.enh_denoise),
                float(self.enh_spatial),
                int(self.enh_deconv_iters),
                float(self.enh_psf_sigma),
                float(self.enh_dde_gain),
                sc,
                float(lo),
                float(hi),
                curve,
                pal_flat,
                int(self.enh_split_mode),
                float(self.enh_split_pos),
                out_buf,
            )
            data = bytes(out_buf)
            self.pixbuf_w = dw
            self.pixbuf_h = dh
            self.pixbuf = GdkPixbuf.Pixbuf.new_from_data(
                data, GdkPixbuf.Colorspace.RGB, False, 8, dw, dh, dw * 3
            )
            self._pixbuf_bytes = data
        else:
            if advance_temporal:
                self._temporal_valid = False
            min_v = min(self.frame_vals)
            max_v = max(self.frame_vals)
            if max_v - min_v < 8192:
                lut = bytearray(max_v - min_v + 1)
                for v in range(min_v, max_v + 1):
                    if v <= lo:
                        lut[v - min_v] = curve[0]
                    elif v >= hi:
                        lut[v - min_v] = curve[255]
                    else:
                        lut[v - min_v] = curve[int((v - lo) * scale)]
                idx_bytes = bytes(lut[v - min_v] for v in self.frame_vals)
            else:
                idx_bytes = bytes(
                    curve[0] if v <= lo else (curve[255] if v >= hi else curve[int((v - lo) * scale)])
                    for v in self.frame_vals
                )

            im = Image.frombytes("P", (self.disp_w, self.disp_h), idx_bytes)
            im.putpalette(pal_flat)
            rgb = im.convert("RGB")
            data = rgb.tobytes()
            self.pixbuf_w = self.disp_w
            self.pixbuf_h = self.disp_h
            self.pixbuf = GdkPixbuf.Pixbuf.new_from_data(
                data, GdkPixbuf.Colorspace.RGB, False, 8, self.disp_w, self.disp_h, self.disp_w * 3
            )
            self._pixbuf_bytes = data
        self._update_labels()
        self.canvas.queue_draw()
        self.hist_canvas.queue_draw()
        self.scope_canvas.queue_draw()

    def _get_roi_stats(self):
        if not self.roi or not self.frame_vals:
            return None
        x0, y0, x1, y1 = self.roi
        x0, x1 = max(0, min(x0, x1)), min(self.disp_w - 1, max(x0, x1))
        y0, y1 = max(0, min(y0, y1)), min(self.disp_h - 1, max(y0, y1))
        if x1 <= x0 or y1 <= y0:
            return None
        mn = 65535
        mx = 0
        total = 0
        cnt = 0
        w = self.disp_w
        vals = self.frame_vals
        for y in range(y0, y1 + 1):
            row = vals[y * w + x0 : y * w + x1 + 1]
            rmin = min(row)
            rmax = max(row)
            if rmin < mn:
                mn = rmin
            if rmax > mx:
                mx = rmax
            total += sum(row)
            cnt += len(row)
        if cnt == 0:
            return None
        return raw_to_c(mn), raw_to_c(total / cnt), raw_to_c(mx)

    def _update_labels(self):
        if not self.frame_vals:
            return
        self.lbl_max.set_text(f"{fmt_temp(self.cur_max_c, self.unit)}  ({self.max_xy[0]}, {self.max_xy[1]})")
        self.lbl_avg.set_text(fmt_temp(self.cur_avg_c, self.unit))
        self.lbl_min.set_text(f"{fmt_temp(self.cur_min_c, self.unit)}  ({self.min_xy[0]}, {self.min_xy[1]})")

        if self.hover_xy:
            hx, hy = self.hover_xy
            tc = raw_to_c(self.frame_vals[hy * self.disp_w + hx])
            self.lbl_cursor.set_text(f"{fmt_temp(tc, self.unit)}  ({hx}, {hy})")
        else:
            self.lbl_cursor.set_text("—")

        rs = self._get_roi_stats()
        if rs:
            self.lbl_roi.set_text(
                f"Min {fmt_temp(rs[0], self.unit)} | Avg {fmt_temp(rs[1], self.unit)} | Max {fmt_temp(rs[2], self.unit)}"
            )
        else:
            self.lbl_roi.set_text("None (click+drag on image)")

    # ---------------- Thermal Canvas Mouse Interaction ----------------
    def _canvas_to_img(self, cx, cy):
        ix, iy, iw, ih = self.img_rect
        if iw <= 0 or ih <= 0:
            return None
        if cx < ix or cy < iy or cx >= ix + iw or cy >= iy + ih:
            return None
        x = int((cx - ix) * self.disp_w / iw)
        y = int((cy - iy) * self.disp_h / ih)
        return max(0, min(self.disp_w - 1, x)), max(0, min(self.disp_h - 1, y))

    def _img_to_canvas(self, x, y):
        ix, iy, iw, ih = self.img_rect
        return ix + (x + 0.5) * iw / self.disp_w, iy + (y + 0.5) * ih / self.disp_h

    def _on_mouse_press(self, _w, ev):
        if ev.button == 3:
            # Right-click: remove nearest spot within 18 px; else if inside ROI, remove ROI
            best_i = None
            best_d = 18.0
            for i, sp in enumerate(self.spots):
                px, py = self._img_to_canvas(sp["x"], sp["y"])
                d = math.hypot(ev.x - px, ev.y - py)
                if d < best_d:
                    best_d = d
                    best_i = i
            if best_i is not None:
                self.spots.pop(best_i)
                self._rebuild_spot_trace_toggles()
                self._update_labels()
                self.canvas.queue_draw()
                self.scope_canvas.queue_draw()
                return True
            if self.roi:
                pt = self._canvas_to_img(ev.x, ev.y)
                if pt:
                    x0, y0, x1, y1 = self.roi
                    if min(x0, x1) <= pt[0] <= max(x0, x1) and min(y0, y1) <= pt[1] <= max(y0, y1):
                        self.roi = None
                        self._update_labels()
                        self.canvas.queue_draw()
                        return True
            return False

        if ev.button == 1:
            if self._is_near_split(ev.x, ev.y):
                self.dragging_split = True
                return True
            pt = self._canvas_to_img(ev.x, ev.y)
            if not pt:
                return False
            self.press_canvas_xy = (ev.x, ev.y)
            self.press_img_xy = pt
            self.dragging_roi = False
            return True
        return False

    def _on_mouse_move(self, _w, ev):
        if self.dragging_split:
            ix, iy, iw, ih = self.img_rect
            if self.enh_split_mode == 1 and iw > 0:
                self.enh_split_pos = max(0.05, min(0.95, (ev.x - ix) / iw))
            elif self.enh_split_mode == 2 and ih > 0:
                self.enh_split_pos = max(0.05, min(0.95, (ev.y - iy) / ih))
            self._rerender_current(advance_temporal=False)
            return True

        if self._is_near_split(ev.x, ev.y):
            self._set_canvas_cursor("ew-resize" if self.enh_split_mode == 1 else "ns-resize")
        else:
            self._set_canvas_cursor(None)

        pt = self._canvas_to_img(ev.x, ev.y)
        self.hover_xy = pt
        if self.press_canvas_xy and self.press_img_xy:
            dist = math.hypot(ev.x - self.press_canvas_xy[0], ev.y - self.press_canvas_xy[1])
            if dist >= 6.0:
                self.dragging_roi = True
            if self.dragging_roi:
                # Clamp drag inside image bounds
                ix, iy, iw, ih = self.img_rect
                cx = max(ix, min(ix + iw - 1, ev.x))
                cy = max(iy, min(iy + ih - 1, ev.y))
                cpt = self._canvas_to_img(cx, cy)
                if cpt:
                    self.roi = (self.press_img_xy[0], self.press_img_xy[1], cpt[0], cpt[1])
        self._update_labels()
        self.canvas.queue_draw()

    def _on_mouse_release(self, _w, ev):
        if ev.button == 1 and self.dragging_split:
            self.dragging_split = False
            return True
        if ev.button == 1 and self.press_img_xy is not None:
            if self.dragging_roi:
                # Finish ROI box (discard degenerate tiny box)
                if self.roi:
                    x0, y0, x1, y1 = self.roi
                    if abs(x1 - x0) < 2 or abs(y1 - y0) < 2:
                        self.roi = None
            else:
                # Single click -> place a new spot probe!
                if len(self.spots) >= 8:
                    self.spots.pop(0)
                sid = self.next_spot_id
                self.next_spot_id += 1
                col = SPOT_COLORS[(sid - 1) % len(SPOT_COLORS)]
                self.spots.append({
                    "id": sid,
                    "x": self.press_img_xy[0],
                    "y": self.press_img_xy[1],
                    "color": col,
                    "graph": True,
                })
                self._rebuild_spot_trace_toggles()
            self.dragging_roi = False
            self.press_canvas_xy = None
            self.press_img_xy = None
            self._update_labels()
            self.canvas.queue_draw()
            self.scope_canvas.queue_draw()

    def _on_mouse_leave(self, _w, _ev):
        self.hover_xy = None
        if not self.dragging_split:
            self._set_canvas_cursor(None)
        self._update_labels()
        self.canvas.queue_draw()

    # ---------------- Thermal Canvas Drawing ----------------
    def _draw_tag(self, cr, x, y, text, bg=(0, 0, 0, 0.72), fg=(1, 1, 1)):
        cr.select_font_face("monospace", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD)
        cr.set_font_size(12)
        ext = cr.text_extents(text)
        pad = 4
        bw, bh = ext.width + pad * 2, ext.height + pad * 2
        alloc = self.canvas.get_allocation()
        tx = min(max(4, x), alloc.width - bw - 4)
        ty = min(max(4, y), alloc.height - bh - 4)
        cr.set_source_rgba(*bg)
        cr.rectangle(tx, ty, bw, bh)
        cr.fill()
        cr.set_source_rgb(*fg)
        cr.move_to(tx + pad, ty + pad + ext.height)
        cr.show_text(text)

    def _on_draw_canvas(self, widget, cr):
        alloc = widget.get_allocation()
        cw, ch = alloc.width, alloc.height
        cr.set_source_rgb(0.06, 0.07, 0.09)
        cr.paint()

        if not self.pixbuf or not self.frame_vals:
            cr.set_source_rgb(0.6, 0.65, 0.72)
            cr.select_font_face("sans-serif", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_NORMAL)
            cr.set_font_size(15)
            cr.move_to(24, ch / 2)
            cr.show_text("No thermal frame yet — connect camera in USB Disk mode and click Connect Live.")
            return

        bar_w = 22
        bar_pad = 78
        avail_w = max(60, cw - bar_w - bar_pad - 20)
        avail_h = max(60, ch - 16)
        scale = min(avail_w / self.disp_w, avail_h / self.disp_h)
        iw = int(self.disp_w * scale)
        ih = int(self.disp_h * scale)
        ix = 10 + (avail_w - iw) // 2
        iy = (ch - ih) // 2
        self.img_rect = (ix, iy, iw, ih)

        interp = GdkPixbuf.InterpType.BILINEAR if self.smooth_scale else GdkPixbuf.InterpType.NEAREST
        scaled = self.pixbuf.scale_simple(iw, ih, interp)
        Gdk.cairo_set_source_pixbuf(cr, scaled, ix, iy)
        cr.paint()

        cr.set_source_rgb(0.28, 0.32, 0.40)
        cr.set_line_width(1.0)
        cr.rectangle(ix - 0.5, iy - 0.5, iw + 1, ih + 1)
        cr.stroke()

        if self._is_split_active():
            if self.enh_split_mode == 1:
                sx = ix + self.enh_split_pos * iw
                cr.set_source_rgba(1.0, 1.0, 1.0, 0.90)
                cr.set_line_width(1.6)
                cr.set_dash([5, 3])
                cr.move_to(sx, iy)
                cr.line_to(sx, iy + ih)
                cr.stroke()
                cr.set_dash([])
                # Glowing center drag handle pill
                hy = iy + ih * 0.5
                cr.set_source_rgba(0.08, 0.12, 0.18, 0.90)
                cr.rectangle(sx - 12, hy - 14, 24, 28)
                cr.fill()
                cr.set_source_rgb(0.35, 0.95, 0.70)
                cr.set_line_width(1.6)
                cr.rectangle(sx - 12, hy - 14, 24, 28)
                cr.stroke()
                cr.select_font_face("sans-serif", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD)
                cr.set_font_size(11)
                cr.move_to(sx - 9, hy + 4)
                cr.show_text("◄►")
                self._draw_tag(cr, ix + 8, iy + ih - 26, "RAW 192×256", (0.08, 0.10, 0.14, 0.85), (0.85, 0.90, 0.95))
                self._draw_tag(cr, min(ix + iw - 120, sx + 8), iy + ih - 26, f"DECONV+DDE {self.enh_scale}×", (0.05, 0.32, 0.18, 0.88), (0.55, 1.0, 0.72))
            else:
                sy = iy + self.enh_split_pos * ih
                cr.set_source_rgba(1.0, 1.0, 1.0, 0.90)
                cr.set_line_width(1.6)
                cr.set_dash([5, 3])
                cr.move_to(ix, sy)
                cr.line_to(ix + iw, sy)
                cr.stroke()
                cr.set_dash([])
                # Glowing center drag handle pill
                hx = ix + iw * 0.5
                cr.set_source_rgba(0.08, 0.12, 0.18, 0.90)
                cr.rectangle(hx - 14, sy - 11, 28, 22)
                cr.fill()
                cr.set_source_rgb(0.35, 0.95, 0.70)
                cr.set_line_width(1.6)
                cr.rectangle(hx - 14, sy - 11, 28, 22)
                cr.stroke()
                cr.select_font_face("sans-serif", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD)
                cr.set_font_size(10)
                cr.move_to(hx - 10, sy + 4)
                cr.show_text("▲▼")
                self._draw_tag(cr, ix + 8, iy + 8, "RAW 192×256", (0.08, 0.10, 0.14, 0.85), (0.85, 0.90, 0.95))
                self._draw_tag(cr, ix + 8, min(iy + ih - 26, sy + 8), f"DECONV+DDE {self.enh_scale}×", (0.05, 0.32, 0.18, 0.88), (0.55, 1.0, 0.72))

        # Colorbar reflecting active midpoint + S-curve stretch!
        bx = ix + iw + 14
        lut, _ = COLORMAPS[self.colormap_name]
        curve = self.curve_lut256
        for py in range(ih):
            u_idx = int(round((1.0 - py / max(1, ih - 1)) * 255))
            r, g, b = lut[curve[u_idx]]
            cr.set_source_rgb(r / 255.0, g / 255.0, b / 255.0)
            cr.rectangle(bx, iy + py, bar_w, 1.2)
            cr.fill()
        cr.set_source_rgb(0.35, 0.40, 0.48)
        cr.rectangle(bx - 0.5, iy - 0.5, bar_w + 1, ih + 1)
        cr.stroke()

        # Midpoint tick on colorbar
        mid_y = iy + (1.0 - self.curve_mid) * ih
        cr.set_source_rgb(1.0, 0.95, 0.3)
        cr.set_line_width(1.5)
        cr.move_to(bx - 3, mid_y)
        cr.line_to(bx + bar_w + 3, mid_y)
        cr.stroke()

        cr.select_font_face("monospace", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD)
        cr.set_font_size(11)
        for k in range(5):
            frac = k / 4.0
            tc = self.cur_span_max_c - frac * (self.cur_span_max_c - self.cur_span_min_c)
            ty = iy + frac * ih
            cr.set_source_rgb(0.85, 0.90, 0.95)
            cr.move_to(bx + bar_w + 6, ty + 4)
            cr.show_text(fmt_temp(tc, self.unit))

        if self.show_center:
            cx, cy = self.disp_w // 2, self.disp_h // 2
            px, py = self._img_to_canvas(cx, cy)
            tc = raw_to_c(self.frame_vals[cy * self.disp_w + cx])
            cr.set_source_rgba(1, 1, 1, 0.85)
            cr.set_line_width(1.5)
            cr.move_to(px - 8, py); cr.line_to(px + 8, py)
            cr.move_to(px, py - 8); cr.line_to(px, py + 8)
            cr.stroke()
            self._draw_tag(cr, px + 10, py - 22, f"C: {fmt_temp(tc, self.unit)}")

        if self.show_extrema:
            mx, my = self._img_to_canvas(*self.max_xy)
            cr.set_source_rgb(1.0, 0.28, 0.22)
            cr.set_line_width(2.0)
            cr.arc(mx, my, 6, 0, 2 * math.pi)
            cr.stroke()
            self._draw_tag(cr, mx + 9, my - 10, f"MAX {fmt_temp(self.cur_max_c, self.unit)}", (0.55, 0.08, 0.05, 0.82))

            nx, ny = self._img_to_canvas(*self.min_xy)
            cr.set_source_rgb(0.25, 0.65, 1.0)
            cr.set_line_width(2.0)
            cr.arc(nx, ny, 6, 0, 2 * math.pi)
            cr.stroke()
            self._draw_tag(cr, nx + 9, ny - 10, f"MIN {fmt_temp(self.cur_min_c, self.unit)}", (0.05, 0.25, 0.55, 0.82))

        for sp in self.spots:
            sx, sy = sp["x"], sp["y"]
            if not (0 <= sx < self.disp_w and 0 <= sy < self.disp_h):
                continue
            px, py = self._img_to_canvas(sx, sy)
            tc = raw_to_c(self.frame_vals[sy * self.disp_w + sx])
            r, g, b = sp["color"]
            cr.set_source_rgb(r, g, b)
            cr.set_line_width(2.0)
            cr.move_to(px - 7, py); cr.line_to(px + 7, py)
            cr.move_to(px, py - 7); cr.line_to(px, py + 7)
            cr.stroke()
            self._draw_tag(
                cr, px + 9, py - 10,
                f"S{sp['id']}: {fmt_temp(tc, self.unit)}",
                (r * 0.28, g * 0.28, b * 0.28, 0.88),
                (min(1.0, r + 0.25), min(1.0, g + 0.25), min(1.0, b + 0.25)),
            )

        if self.roi:
            x0, y0, x1, y1 = self.roi
            p0 = self._img_to_canvas(min(x0, x1), min(y0, y1))
            p1 = self._img_to_canvas(max(x0, x1), max(y0, y1))
            cr.set_source_rgb(1.0, 0.85, 0.15)
            cr.set_line_width(2.0)
            cr.rectangle(p0[0], p0[1], p1[0] - p0[0], p1[1] - p0[1])
            cr.stroke()
            rs = self._get_roi_stats()
            if rs:
                self._draw_tag(
                    cr, p0[0], p0[1] - 24,
                    f"ROI {fmt_temp(rs[0], self.unit)} / {fmt_temp(rs[1], self.unit)} / {fmt_temp(rs[2], self.unit)}",
                    (0.45, 0.35, 0.0, 0.85),
                )

        if self.hover_xy and not self.dragging_roi:
            hx, hy = self.hover_xy
            px, py = self._img_to_canvas(hx, hy)
            tc = raw_to_c(self.frame_vals[hy * self.disp_w + hx])
            cr.set_source_rgba(1.0, 1.0, 0.3, 0.9)
            cr.set_line_width(1.2)
            cr.move_to(px - 10, py); cr.line_to(px + 10, py)
            cr.move_to(px, py - 10); cr.line_to(px, py + 10)
            cr.stroke()
            self._draw_tag(cr, px + 12, py + 12, f"{fmt_temp(tc, self.unit)} ({hx},{hy})", (0.12, 0.12, 0.16, 0.88), (1.0, 1.0, 0.45))

        if self.recording:
            self._draw_tag(cr, ix + 8, iy + 8, f"● REC  {self.rec_count} frames", (0.75, 0.05, 0.05, 0.9))

    # ---------------- Histogram + S-Curve Overlay Drawing ----------------
    def _on_draw_histogram(self, widget, cr):
        alloc = widget.get_allocation()
        w, h = alloc.width, alloc.height
        cr.set_source_rgb(0.08, 0.09, 0.12)
        cr.paint()

        pad_l, pad_r, pad_t, pad_b = 6, 6, 8, 16
        pw = max(10, w - pad_l - pad_r)
        ph = max(10, h - pad_t - pad_b)

        # Draw histogram bars tinted by mapped palette color
        bins = self.hist_bins
        mx_bin = max(1.0, self._hist_max_smooth, max(bins) * 0.85)
        lut, _ = COLORMAPS[self.colormap_name]
        curve = self.curve_lut256
        nb = len(bins)
        bw = pw / nb
        for i, c in enumerate(bins):
            bh = min(ph, (c / mx_bin) * ph)
            u_idx = int(round((i + 0.5) / nb * 255))
            r, g, b = lut[curve[u_idx]]
            cr.set_source_rgba(r / 255.0, g / 255.0, b / 255.0, 0.72)
            cr.rectangle(pad_l + i * bw, pad_t + ph - bh, max(1.0, bw - 0.5), bh)
            cr.fill()

        # Vertical midpoint line
        mid_x = pad_l + self.curve_mid * pw
        cr.set_source_rgba(1.0, 0.92, 0.25, 0.65)
        cr.set_dash([3, 3])
        cr.set_line_width(1.0)
        cr.move_to(mid_x, pad_t)
        cr.line_to(mid_x, pad_t + ph)
        cr.stroke()
        cr.set_dash([])

        # Tone-mapping S-curve overlay
        cr.set_source_rgba(1.0, 1.0, 1.0, 0.92)
        cr.set_line_width(2.0)
        for i in range(65):
            u = i / 64.0
            y_norm = eval_tone_curve(u, self.curve_mid, self.curve_s)
            x = pad_l + u * pw
            y = pad_t + (1.0 - y_norm) * ph
            if i == 0:
                cr.move_to(x, y)
            else:
                cr.line_to(x, y)
        cr.stroke()

        # Midpoint dot on curve
        cr.set_source_rgb(1.0, 0.92, 0.25)
        cr.arc(mid_x, pad_t + 0.5 * ph, 3.5, 0, 2 * math.pi)
        cr.fill()

        # Border & bottom span labels
        cr.set_source_rgb(0.25, 0.28, 0.36)
        cr.set_line_width(1.0)
        cr.rectangle(0.5, 0.5, w - 1, h - 1)
        cr.stroke()

        cr.select_font_face("monospace", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_NORMAL)
        cr.set_font_size(9.5)
        cr.set_source_rgb(0.75, 0.80, 0.88)
        cr.move_to(pad_l, h - 3)
        cr.show_text(fmt_temp(self.cur_span_min_c, self.unit))
        mid_c = self.cur_span_min_c + self.curve_mid * (self.cur_span_max_c - self.cur_span_min_c)
        mt = fmt_temp(mid_c, self.unit)
        me = cr.text_extents(mt)
        cr.set_source_rgb(1.0, 0.92, 0.35)
        cr.move_to(max(pad_l + 48, min(w - pad_r - me.width - 48, mid_x - me.width / 2)), h - 3)
        cr.show_text(mt)
        rt = fmt_temp(self.cur_span_max_c, self.unit)
        re_ext = cr.text_extents(rt)
        cr.set_source_rgb(0.75, 0.80, 0.88)
        cr.move_to(w - pad_r - re_ext.width, h - 3)
        cr.show_text(rt)

    # ---------------- Thermal Oscilloscope Math & Mouse Interaction ----------------
    def _get_scope_t_window(self):
        span = max(1.0, self.scope_timebase_s)
        if self.scope_follow:
            # True oscilloscope Roll Mode: live edge is ALWAYS pinned to the RIGHT edge,
            # scrolling consistently right-to-left even immediately after Clear!
            t_hi = self.scope_hist[-1][0] if self.scope_hist else 0.0
        else:
            t_hi = self.scope_view_end_t
        return t_hi - span, t_hi

    def _scope_t_to_x(self, t, t_lo, t_hi):
        px, _py, pw, _ph = self.scope_plot_rect
        return px + (t - t_lo) / max(1e-6, t_hi - t_lo) * pw

    def _scope_x_to_t(self, x, t_lo, t_hi):
        px, _py, pw, _ph = self.scope_plot_rect
        return t_lo + (x - px) / max(1.0, pw) * (t_hi - t_lo)

    def _scope_c_to_y(self, c, y_lo, y_hi):
        _px, py, _pw, ph = self.scope_plot_rect
        return py + (1.0 - (c - y_lo) / max(1e-6, y_hi - y_lo)) * ph

    def _scope_y_to_c(self, y, y_lo, y_hi):
        _px, py, _pw, ph = self.scope_plot_rect
        return y_lo + (1.0 - (y - py) / max(1.0, ph)) * (y_hi - y_lo)

    def _on_scope_press(self, _w, ev):
        if ev.button != 1:
            return False
        t_lo, t_hi = self._get_scope_t_window()
        y_lo, y_hi = self.scope_cur_y_lo, self.scope_cur_y_hi
        px, py, pw, ph = self.scope_plot_rect

        # Check cursor grab handles first (generous 12 px hit zone)
        if self.show_x_cursors:
            x1 = self._scope_t_to_x(self.cx1_t, t_lo, t_hi)
            x2 = self._scope_t_to_x(self.cx2_t, t_lo, t_hi)
            if abs(ev.x - x1) <= 12:
                self.scope_drag_mode = "x1"
                return True
            if abs(ev.x - x2) <= 12:
                self.scope_drag_mode = "x2"
                return True

        if self.show_y_cursors:
            y1 = self._scope_c_to_y(self.cy1_c, y_lo, y_hi)
            y2 = self._scope_c_to_y(self.cy2_c, y_lo, y_hi)
            if abs(ev.y - y1) <= 12:
                self.scope_drag_mode = "y1"
                return True
            if abs(ev.y - y2) <= 12:
                self.scope_drag_mode = "y2"
                return True

        # Otherwise pan horizontally through history
        if px <= ev.x <= px + pw and py <= ev.y <= py + ph:
            self.scope_drag_mode = "pan"
            self.scope_follow = False
            self.scope_pan_anchor_x = ev.x
            self.scope_pan_anchor_end_t = t_hi
            return True
        return False

    def _on_scope_motion(self, _w, ev):
        self.scope_hover_xy = (ev.x, ev.y)
        if not self.scope_drag_mode:
            return False
        t_lo, t_hi = self._get_scope_t_window()
        y_lo, y_hi = self.scope_cur_y_lo, self.scope_cur_y_hi
        px, py, pw, ph = self.scope_plot_rect

        if self.scope_drag_mode == "x1":
            self.cx1_t = max(t_lo, min(t_hi, self._scope_x_to_t(ev.x, t_lo, t_hi)))
        elif self.scope_drag_mode == "x2":
            self.cx2_t = max(t_lo, min(t_hi, self._scope_x_to_t(ev.x, t_lo, t_hi)))
        elif self.scope_drag_mode == "y1":
            self.cy1_c = max(y_lo, min(y_hi, self._scope_y_to_c(ev.y, y_lo, y_hi)))
        elif self.scope_drag_mode == "y2":
            self.cy2_c = max(y_lo, min(y_hi, self._scope_y_to_c(ev.y, y_lo, y_hi)))
        elif self.scope_drag_mode == "pan":
            dx = ev.x - self.scope_pan_anchor_x
            dt = -dx / max(1.0, pw) * self.scope_timebase_s
            max_t = self.scope_hist[-1][0] if self.scope_hist else 0.0
            new_end = self.scope_pan_anchor_end_t + dt
            new_end = max(0.0, min(max_t, new_end))
            self.scope_view_end_t = new_end
        self.scope_canvas.queue_draw()
        return True

    def _on_scope_release(self, _w, _ev):
        self.scope_drag_mode = None

    def _on_scope_leave(self, _w, _ev):
        self.scope_hover_xy = None
        self.scope_canvas.queue_draw()

    def _on_scope_scroll(self, _w, ev):
        px, py, pw, ph = self.scope_plot_rect
        if ev.direction == Gdk.ScrollDirection.UP:
            zoom_in = True
        elif ev.direction == Gdk.ScrollDirection.DOWN:
            zoom_in = False
        else:
            return False

        if ev.state & Gdk.ModifierType.CONTROL_MASK:
            # Vertical Y-scale zoom
            if self.scope_y_auto:
                self.scope_y_min_c = self.scope_cur_y_lo
                self.scope_y_max_c = self.scope_cur_y_hi
                self.chk_y_auto.set_active(False)
            mid = 0.5 * (self.scope_y_min_c + self.scope_y_max_c)
            half = 0.5 * (self.scope_y_max_c - self.scope_y_min_c)
            half = max(0.5, min(250.0, half * (0.75 if zoom_in else 1.33)))
            self.spin_y_min.set_value(round(mid - half, 1))
            self.spin_y_max.set_value(round(mid + half, 1))
        else:
            # Horizontal timebase zoom anchored at mouse X
            frac = max(0.0, min(1.0, (ev.x - px) / max(1.0, pw)))
            self._zoom_timebase(0.75 if zoom_in else 1.33, frac)
        return True

    def _on_draw_scope(self, widget, cr):
        alloc = widget.get_allocation()
        w, h = alloc.width, alloc.height
        cr.set_source_rgb(0.05, 0.06, 0.08)
        cr.paint()

        pad_l, pad_r, pad_t, pad_b = 64, 54, 22, 24
        pw = max(40, w - pad_l - pad_r)
        ph = max(40, h - pad_t - pad_b)
        self.scope_plot_rect = (pad_l, pad_t, pw, ph)

        t_lo, t_hi = self._get_scope_t_window()
        t_div = (t_hi - t_lo) / 10.0

        # Filter visible samples
        visible = [row for row in self.scope_hist if t_lo - 1.0 <= row[0] <= t_hi + 1.0]

        # Determine Y range
        if self.scope_y_auto:
            ys = []
            for row in visible:
                if self.scope_traces["max"]: ys.append(row[1])
                if self.scope_traces["avg"]: ys.append(row[2])
                if self.scope_traces["min"]: ys.append(row[3])
                if self.scope_traces["center"]: ys.append(row[4])
                if self.scope_traces["roi_max"] and row[5] is not None: ys.append(row[5])
                for sp in self.spots:
                    if sp["graph"] and sp["id"] in row[6]:
                        ys.append(row[6][sp["id"]])
            if ys:
                ylo, yhi = min(ys), max(ys)
                margin = max(0.5, (yhi - ylo) * 0.12)
                y_lo, y_hi = ylo - margin, yhi + margin
            else:
                y_lo, y_hi = 18.0, 38.0
        else:
            y_lo, y_hi = self.scope_y_min_c, self.scope_y_max_c
        if y_hi <= y_lo + 0.1:
            y_hi = y_lo + 1.0
        self.scope_cur_y_lo = y_lo
        self.scope_cur_y_hi = y_hi
        y_div = (y_hi - y_lo) / 6.0

        # Plot background
        cr.set_source_rgb(0.07, 0.09, 0.12)
        cr.rectangle(pad_l, pad_t, pw, ph)
        cr.fill()

        # Vertical division grid (10 divisions)
        cr.select_font_face("monospace", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_NORMAL)
        cr.set_font_size(10)
        for i in range(11):
            x = pad_l + (i / 10.0) * pw
            cr.set_source_rgba(0.24, 0.30, 0.38, 0.65 if i % 2 == 0 else 0.35)
            cr.set_line_width(1.0)
            cr.move_to(x + 0.5, pad_t)
            cr.line_to(x + 0.5, pad_t + ph)
            cr.stroke()
            if i % 2 == 0:
                tv = t_lo + i * t_div
                if tv >= -0.05:
                    tv_show = max(0.0, tv)
                    lbl = f"{tv_show:.1f}s" if t_div < 10 else f"{tv_show:.0f}s"
                    ext = cr.text_extents(lbl)
                    cr.set_source_rgb(0.68, 0.74, 0.82)
                    cr.move_to(x - ext.width / 2, pad_t + ph + 14)
                    cr.show_text(lbl)

        # Horizontal division grid (6 divisions)
        for j in range(7):
            y = pad_t + (j / 6.0) * ph
            cr.set_source_rgba(0.24, 0.30, 0.38, 0.55)
            cr.set_line_width(1.0)
            cr.move_to(pad_l, y + 0.5)
            cr.line_to(pad_l + pw, y + 0.5)
            cr.stroke()
            cv = y_hi - j * y_div
            lbl = f"{temp_val(cv, self.unit):.1f}{unit_suffix(self.unit)}"
            cr.set_source_rgb(0.68, 0.74, 0.82)
            cr.move_to(4, y + 3.5)
            cr.show_text(lbl)

        # Clip traces to plot rect
        cr.save()
        cr.rectangle(pad_l, pad_t, pw, ph)
        cr.clip()

        def draw_trace(points, rgb, width=1.6):
            if len(points) < 2:
                return
            cr.set_source_rgb(*rgb)
            cr.set_line_width(width)
            started = False
            for t, c in points:
                if c is None:
                    started = False
                    continue
                x = self._scope_t_to_x(t, t_lo, t_hi)
                y = self._scope_c_to_y(c, y_lo, y_hi)
                if not started:
                    cr.move_to(x, y)
                    started = True
                else:
                    cr.line_to(x, y)
            cr.stroke()

        # Built-in traces
        if self.scope_traces["max"]:
            draw_trace([(r[0], r[1]) for r in visible], (1.0, 0.32, 0.24), 1.7)
        if self.scope_traces["avg"]:
            draw_trace([(r[0], r[2]) for r in visible], (0.95, 0.86, 0.32), 1.5)
        if self.scope_traces["min"]:
            draw_trace([(r[0], r[3]) for r in visible], (0.28, 0.68, 1.0), 1.6)
        if self.scope_traces["center"]:
            draw_trace([(r[0], r[4]) for r in visible], (0.92, 0.92, 0.96), 1.5)
        if self.scope_traces["roi_max"]:
            draw_trace([(r[0], r[5]) for r in visible], (1.0, 0.62, 0.12), 1.7)

        # Custom spot probe traces (color-matched to spots on thermal image!)
        for sp in self.spots:
            if sp["graph"]:
                sid = sp["id"]
                pts = [(r[0], r[6].get(sid)) for r in visible]
                draw_trace(pts, sp["color"], 2.0)

        cr.restore()

        # Plot border
        cr.set_source_rgb(0.32, 0.38, 0.46)
        cr.set_line_width(1.0)
        cr.rectangle(pad_l + 0.5, pad_t + 0.5, pw, ph)
        cr.stroke()

        # Draw X Cursors (Vertical) + top grab handles
        readout_parts = [f"{t_div:.2g} s/div", f"{delta_val(y_div, self.unit):.2g} {unit_suffix(self.unit)}/div"]
        if self.show_x_cursors:
            for tag, tv, col in [("X1", self.cx1_t, (0.20, 0.92, 1.0)), ("X2", self.cx2_t, (1.0, 0.42, 0.92))]:
                x = max(pad_l, min(pad_l + pw, self._scope_t_to_x(tv, t_lo, t_hi)))
                cr.set_source_rgba(col[0], col[1], col[2], 0.9)
                cr.set_dash([5, 3])
                cr.set_line_width(1.6)
                cr.move_to(x, pad_t)
                cr.line_to(x, pad_t + ph)
                cr.stroke()
                cr.set_dash([])
                # Top grab handle tab
                cr.set_source_rgb(*col)
                cr.rectangle(x - 13, pad_t - 16, 26, 15)
                cr.fill()
                cr.set_source_rgb(0.05, 0.06, 0.08)
                cr.select_font_face("monospace", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD)
                cr.set_font_size(10)
                cr.move_to(x - 7, pad_t - 5)
                cr.show_text(tag)
            dt = abs(self.cx2_t - self.cx1_t)
            freq_txt = f" ({1.0/dt:.2f} Hz)" if dt > 1e-3 else ""
            readout_parts.append(f"Δt={dt:.2f}s{freq_txt}")

        # Draw Y Cursors (Horizontal) + right grab handles
        if self.show_y_cursors:
            for tag, cv, col in [("Y1", self.cy1_c, (1.0, 0.80, 0.20)), ("Y2", self.cy2_c, (0.45, 1.0, 0.35))]:
                y = max(pad_t, min(pad_t + ph, self._scope_c_to_y(cv, y_lo, y_hi)))
                cr.set_source_rgba(col[0], col[1], col[2], 0.9)
                cr.set_dash([5, 3])
                cr.set_line_width(1.6)
                cr.move_to(pad_l, y)
                cr.line_to(pad_l + pw, y)
                cr.stroke()
                cr.set_dash([])
                # Right grab handle tab
                cr.set_source_rgb(*col)
                cr.rectangle(pad_l + pw + 2, y - 8, 48, 16)
                cr.fill()
                cr.set_source_rgb(0.05, 0.06, 0.08)
                cr.select_font_face("monospace", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD)
                cr.set_font_size(9.5)
                cr.move_to(pad_l + pw + 5, y + 3.5)
                cr.show_text(f"{tag} {temp_val(cv, self.unit):.1f}")
            dtemp = abs(self.cy2_c - self.cy1_c)
            readout_parts.append(f"ΔT={fmt_delta(dtemp, self.unit, 2)}")

        # Status badge if paused or panned
        if self.scope_paused:
            readout_parts.append("[HOLD]")
        elif not self.scope_follow:
            readout_parts.append("[PANNED]")

        readout_txt = "  |  ".join(readout_parts)
        if readout_txt != self._last_scope_readout:
            self._last_scope_readout = readout_txt
            self.lbl_scope_readout.set_text(readout_txt)

    # ---------------- Snapshot, Recording & Playback ----------------
    def _on_snapshot(self, _btn):
        if not self.raw_bytes or not self.frame_vals:
            self.lbl_status.set_text("No frame to save yet.")
            return
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        base = os.path.join(DEFAULT_OUT_DIR, f"UTi690B_{ts}")
        im = Image.frombytes("RGB", (self.pixbuf_w, self.pixbuf_h), self._pixbuf_bytes)
        if self.pixbuf_w < self.disp_w * 3:
            im_big = im.resize(
                (self.disp_w * 3, self.disp_h * 3),
                Image.Resampling.BILINEAR if self.smooth_scale else Image.Resampling.NEAREST,
            )
        else:
            im_big = im
        png_path = base + ".png"
        csv_path = base + ".csv"
        raw_path = base + ".iray"
        im_big.save(png_path)
        with open(raw_path, "wb") as f:
            f.write(self.raw_bytes)
        with open(csv_path, "w", newline="") as f:
            w = csv.writer(f)
            for y in range(self.disp_h):
                row = [f"{raw_to_c(v):.2f}" for v in self.frame_vals[y * self.disp_w : (y + 1) * self.disp_w]]
                w.writerow(row)
        self.lbl_status.set_text(f"Saved snapshot: {os.path.basename(png_path)}, .csv (192x256 °C), & .iray")

    def _on_toggle_record(self, btn):
        if btn.get_active():
            if not self.connected:
                btn.set_active(False)
                self.lbl_status.set_text("Connect Live before starting a radiometric recording.")
                return
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.rec_path = os.path.join(DEFAULT_OUT_DIR, f"UTi690B_rec_{ts}.irayrec.gz")
            csv_path = os.path.join(DEFAULT_OUT_DIR, f"UTi690B_rec_{ts}_telemetry.csv")
            self.rec_file = gzip.open(self.rec_path, "wb", compresslevel=1)
            self.rec_file.write(REC_MAGIC + struct.pack("<HH", NATIVE_W, NATIVE_H))
            self.rec_csv_file = open(csv_path, "w", newline="")
            self.rec_csv_writer = csv.writer(self.rec_csv_file)
            self.rec_csv_writer.writerow(["frame", "elapsed_s", "min_C", "avg_C", "max_C", "center_C"])
            self.rec_count = 0
            self.rec_t0 = time.time()
            self.recording = True
            btn.set_label("■ Stop Recording")
            self.lbl_status.set_text(f"Recording radiometric stream → {os.path.basename(self.rec_path)}")
        else:
            self.recording = False
            if self.rec_file:
                self.rec_file.close()
                self.rec_file = None
            if self.rec_csv_file:
                self.rec_csv_file.close()
                self.rec_csv_file = None
            btn.set_label("● Record Radiometric")
            if self.rec_path:
                self.lbl_status.set_text(f"Saved {self.rec_count} radiometric frames → {os.path.basename(self.rec_path)}")

    def _write_rec_frame(self, raw_bytes, ts):
        dt = ts - self.rec_t0
        self.rec_file.write(struct.pack("<d", dt) + raw_bytes)
        vals = array.array("H")
        vals.frombytes(raw_bytes)
        mn_c = raw_to_c(min(vals))
        mx_c = raw_to_c(max(vals))
        av_c = raw_to_c(sum(vals) / len(vals))
        ct_c = raw_to_c(vals[128 * NATIVE_W + 96])
        self.rec_csv_writer.writerow([self.rec_count, f"{dt:.3f}", f"{mn_c:.2f}", f"{av_c:.2f}", f"{mx_c:.2f}", f"{ct_c:.2f}"])
        self.rec_count += 1

    def _on_open_recording(self, _btn):
        dlg = Gtk.FileChooserDialog(
            title="Open Radiometric Recording (.irayrec.gz or .iray)",
            parent=self,
            action=Gtk.FileChooserAction.OPEN,
        )
        dlg.add_buttons(Gtk.STOCK_CANCEL, Gtk.ResponseType.CANCEL, Gtk.STOCK_OPEN, Gtk.ResponseType.OK)
        dlg.set_current_folder(DEFAULT_OUT_DIR)
        resp = dlg.run()
        path = dlg.get_filename()
        dlg.destroy()
        if resp != Gtk.ResponseType.OK or not path:
            return
        if self.connected:
            self._disconnect()
        self._stop_playback()
        try:
            frames = []
            if path.endswith(".iray") and os.path.getsize(path) == RAW_BYTES:
                frames.append((0.0, open(path, "rb").read()))
            else:
                with gzip.open(path, "rb") as f:
                    hdr = f.read(12)
                    if hdr[:8] != REC_MAGIC:
                        raise ValueError("Invalid .irayrec.gz header")
                    while True:
                        ts_b = f.read(8)
                        if len(ts_b) < 8:
                            break
                        rb = f.read(RAW_BYTES)
                        if len(rb) < RAW_BYTES:
                            break
                        frames.append((struct.unpack("<d", ts_b)[0], rb))
            if not frames:
                raise ValueError("No frames in file")
            self.playback_frames = frames
            self.playback_idx = 0
            self.pb_scale.set_range(0, max(1, len(frames) - 1))
            self.pb_scale.set_value(0)
            self.pb_box.show()
            self._show_pb_frame(0)
            self.lbl_status.set_text(f"Loaded {len(frames)} radiometric frames from {os.path.basename(path)}")
        except Exception as e:
            self.lbl_status.set_text(f"Failed to load recording: {e}")

    def _show_pb_frame(self, idx):
        if not self.playback_frames:
            return
        idx = max(0, min(len(self.playback_frames) - 1, idx))
        self.playback_idx = idx
        ts, rb = self.playback_frames[idx]
        self.lbl_pb.set_text(f"{idx + 1} / {len(self.playback_frames)} ({ts:.1f}s)")
        self._ingest_frame(rb, ts, count_fps=False, log_scope=False)

    def _on_pb_scrub(self, scale):
        if self.playback_frames:
            self._show_pb_frame(int(scale.get_value()))

    def _on_pb_play(self, btn):
        self.playback_playing = btn.get_active()
        if self.playback_playing:
            btn.set_label("⏸ Pause")
            if self.playback_timer_id is None:
                self.playback_timer_id = GLib.timeout_add(50, self._pb_tick)
        else:
            btn.set_label("▶ Play")
            self._stop_playback()

    def _pb_tick(self):
        if not self.playback_playing or not self.playback_frames:
            self.playback_timer_id = None
            return False
        nxt = (self.playback_idx + 1) % len(self.playback_frames)
        self.pb_scale.set_value(nxt)
        return True

    def _stop_playback(self):
        self.playback_playing = False
        if self.playback_timer_id is not None:
            GLib.source_remove(self.playback_timer_id)
            self.playback_timer_id = None
        if hasattr(self, "btn_pb_play"):
            self.btn_pb_play.set_active(False)

    def _on_close(self, *_args):
        self._save_last_state()
        self._stop_playback()
        self._disconnect()
        Gtk.main_quit()
        return False


def main():
    GLib.set_prgname("uti690b-studio")
    GLib.set_application_name("UTi690B Thermal Studio")
    Gtk.Window.set_default_icon_name("uti690b-studio")
    app = ThermalStudioApp()
    Gtk.main()


if __name__ == "__main__":
    main()
