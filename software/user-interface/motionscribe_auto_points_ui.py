#!/usr/bin/env python3
"""MotionScribe automatic touchscreen UI and STM32 preset selection and handwriting upload.

- Autostart under Raspberry Pi OS labwc with install_autostart.sh.
- Content: tap a preset to preview it; START clears the preview and sends
  its flash preset ID through SELECT_FLASH.
- Handwriting: draw immediately and press START to upload the visible strokes.
- Every coordinate record: int16 X + int16 Y + uint8 stroke ID. STM32's
  mandated 64-byte I2C frame headers, CRC, command and status handshakes
  are still necessary; these are not additional drawing content.
- STM32 PWM/arm motion is independent. UI PAUSE affects only UI animation.
- No JSON, labels, CSV, SVG, or 1000-point interpolation sent over the bus.
"""

import argparse
import csv
import json
import math
import re
import select
import sys
import queue
import threading
import time
import tempfile
from collections import OrderedDict
from pathlib import Path

TARGET_POINTS = 1000
BG = (247, 249, 255)
WHITE = (255, 255, 255)
INK = (27, 36, 60)
MUTED = (99, 111, 135)
OUTLINE = (222, 229, 243)
BLUE = (57, 85, 198)
BLUE_SOFT = (226, 233, 255)
PURPLE = (109, 83, 189)
PURPLE_SOFT = (238, 231, 255)
TEAL = (0, 121, 107)
TEAL_SOFT = (219, 246, 240)
RED = (184, 50, 56)
RED_SOFT = (255, 231, 229)
AMBER = (164, 103, 0)
AMBER_SOFT = (255, 243, 213)
DEEP_BLUE = (0, 53, 107)
SILVER = (139, 148, 161)

OPTIONS = OrderedDict([
    ("emoji", [("Happy", "happy", AMBER), ("Angry", "angry", RED),
               ("Thinking", "thinking", PURPLE)]),
    ("courses", [("Nanotechnology", "ESE 5360", PURPLE),
                 ("Hardware", "ESE 5190", BLUE),
                 ("Robot", "MEAM 6200", TEAL)]),
    ("university", [("Blue & Red", "UPenn", BLUE),
                    ("Dark Blue", "Yale", DEEP_BLUE),
                    ("Red & Silver", "MIT", RED)]),
])


# Pattern IDs from previous testing. Frames now use a configurable 64-byte protocol.
# ID 0x06 is intentionally unused. Receiver must implement the same mapping.
I2C_PATTERN_CODES = {
    ("emoji", "happy"): 0b0001,
    ("emoji", "angry"): 0b0010,
    ("emoji", "thinking"): 0b0011,
    ("courses", "ESE 5360"): 0b0100,
    ("courses", "ESE 5190"): 0b0101,
    ("courses", "MEAM 6200"): 0b0111,
    ("university", "UPenn"): 0b1000,
    ("university", "Yale"): 0b1001,
    ("university", "MIT"): 0b1010,
}


class I2CPatternSender:
    """STM32 protocol v1.0: send SELECT_FLASH; verify full 64-byte response."""

    def __init__(self, enabled=False, initial_sequence=0, bus_id=1, address=0x42):
        self.enabled = enabled
        self.sender = None
        if enabled:
            from motionscribe_i2c import I2CFrameSender
            self.sender = I2CFrameSender(bus_id=bus_id, address=address,
                                         sequence=initial_sequence)
            print(f"[I2C] STM32 v1.0 ready: bus={bus_id}, address=0x{address:02X}, "
                  f"initial_sequence={initial_sequence}", flush=True)

    def send(self, category, value):
        code = I2C_PATTERN_CODES[(category, value)]
        if not self.enabled:
            return False, "I2C disabled; local animation only"
        try:
            result = self.sender.send_code(code)
        except (OSError, ValueError) as exc:
            # ProtocolError also handled below because it is a separate Exception.
            print(f"[I2C ERROR] {exc}", flush=True)
            return False, f"STM32 unconfirmed: {exc}"
        except Exception as exc:
            from motionscribe_i2c import ProtocolError
            if not isinstance(exc, ProtocolError):
                raise
            print(f"[I2C ERROR] {exc}", flush=True)
            return False, f"STM32 rejected/no valid reply: {exc}"
        return True, (f"STM32 confirmed preset 0x{code:02X} (Status=0); "
                      "robot drawing not yet confirmed")

    def close(self):
        pass


# ---- Path generation and 1000-point arc-length resampling; no third-party math libs ----

def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def lerp(a, b, t):
    return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)


def distinct_neighbors(points):
    out = []
    for pt in points:
        if not out or dist(out[-1], pt) > 1e-9:
            out.append(pt)
    return out


def catmull_segment(p0, p1, p2, p3, steps=24):
    verts = [p0, p1, p2, p3]
    ts = [0.0]
    for a, b in zip(verts, verts[1:]):
        ts.append(ts[-1] + max(dist(a, b), 1e-7) ** 0.5)
    def interp(a, b, ta, tb, t):
        return lerp(a, b, (t - ta) / (tb - ta))
    out = []
    for i in range(steps + 1):
        t = ts[1] + (ts[2] - ts[1]) * i / steps
        a = interp(p0, p1, ts[0], ts[1], t)
        b = interp(p1, p2, ts[1], ts[2], t)
        c = interp(p2, p3, ts[2], ts[3], t)
        d = interp(a, b, ts[0], ts[2], t)
        e = interp(b, c, ts[1], ts[3], t)
        out.append(interp(d, e, ts[1], ts[2], t))
    return out


def densify(points):
    points = distinct_neighbors(points)
    if len(points) <= 2:
        return points
    result = []
    for i in range(len(points) - 1):
        segment = catmull_segment(
            points[max(i - 1, 0)], points[i], points[i + 1],
            points[min(i + 2, len(points) - 1)])
        result.extend(segment if i == 0 else segment[1:])
    return result


def path_length(points):
    return sum(dist(a, b) for a, b in zip(points, points[1:]))


def resample_arclength(points, count):
    if count == 0:
        return []
    if len(points) == 1 or count == 1:
        return [points[0]] * count
    cumulative = [0.0]
    for a, b in zip(points, points[1:]):
        cumulative.append(cumulative[-1] + dist(a, b))
    total = cumulative[-1]
    if total < 1e-10:
        return [points[0]] * count
    out = []
    k = 0
    for i in range(count):
        pos = total * i / (count - 1)
        while k < len(cumulative) - 2 and cumulative[k + 1] < pos:
            k += 1
        size = cumulative[k + 1] - cumulative[k]
        frac = 0 if size == 0 else (pos - cumulative[k]) / size
        out.append(lerp(points[k], points[k + 1], frac))
    return out


def resample_strokes(strokes, target=TARGET_POINTS, clamp_size=None):
    """Return exactly target points, retaining pen-up boundaries and stroke colors.

    strokes: [(list_of_xy, rgb), ...]. Distinct input points are never discarded
    by a separate RDP stage; spline/arc-length interpolation is separate data.
    """
    clean = [(distinct_neighbors(p), color) for p, color in strokes if p]
    if not clean:
        raise ValueError("Nothing to save: draw or select a pattern first")
    minimum = [2 if len(p) > 1 else 1 for p, _ in clean]
    if sum(minimum) > target:
        raise ValueError("Too many strokes for 1000 points; reduce stroke count")
    dense = [densify(p) for p, _ in clean]
    lengths = [path_length(p) for p in dense]
    remainder = target - sum(minimum)
    total = sum(lengths)
    weights = [v / total if total else 1 / len(clean) for v in lengths]
    shares = [w * remainder for w in weights]
    extras = [int(math.floor(v)) for v in shares]
    missing = remainder - sum(extras)
    order = sorted(range(len(clean)), key=lambda i: (-(shares[i] - extras[i]), i))
    for i in order[:missing]:
        extras[i] += 1
    out = []
    for i, ((_, color), poly) in enumerate(zip(clean, dense)):
        pts = resample_arclength(poly, minimum[i] + extras[i])
        if clamp_size:
            w, h = clamp_size
            pts = [(max(0.0, min(w - 1, x)), max(0.0, min(h - 1, y))) for x, y in pts]
        out.append((pts, color))
    assert sum(len(p) for p, _ in out) == target
    return out


def ellipse(cx, cy, rx, ry, start=0.0, stop=2 * math.pi, n=51):
    return [(cx + rx * math.cos(start + (stop - start) * i / (n - 1)),
             cy + ry * math.sin(start + (stop - start) * i / (n - 1)))
            for i in range(n)]


def emoji_paths(mood):
    """Simple pen-plotter-friendly line-art emojis in 0..1 local coordinates."""
    strokes = [(ellipse(.5, .5, .44, .44, n=65), INK),
               (ellipse(.34, .40, .028, .035, n=15), INK),
               (ellipse(.66, .40, .028, .035, n=15), INK)]
    if mood == "happy":
        strokes.append((ellipse(.5, .49, .24, .20, 0.12 * math.pi, .88 * math.pi, 21), INK))
    elif mood == "angry":
        strokes.extend([
            ([(.25, .28), (.40, .35)], INK),
            ([(.60, .35), (.75, .28)], INK),
            (ellipse(.5, .82, .24, .18, 1.15 * math.pi, 1.85 * math.pi, 23), INK),
        ])
    elif mood == "thinking":
        strokes.extend([
            ([(.59, .26), (.77, .22)], INK),
            (ellipse(.54, .73, .075, .08, n=19), INK),
        ])
    else:
        raise ValueError(f"Unknown emoji {mood}")
    return strokes


# Minimal single-line stroke font. All paths are drawn as geometry (not text
# preview), and therefore can be exported as trajectory coordinates for STM32.
# Each glyph is normalized to x=[0,1], y=[0,1].
GLYPHS = {
    "A": [[(0, 1), (.5, 0), (1, 1)], [(.2, .62), (.8, .62)]],
    "B": [[(0, 1), (0, 0), (.68, 0), (1, .22), (.72, .5), (0, .5)],
          [(.72, .5), (1, .77), (.72, 1), (0, 1)]],
    "E": [[(1, 0), (0, 0), (0, 1), (1, 1)], [(0, .5), (.83, .5)]],
    "I": [[(0, 0), (1, 0)], [(.5, 0), (.5, 1)], [(0, 1), (1, 1)]],
    "L": [[(0, 0), (0, 1), (1, 1)]],
    "M": [[(0, 1), (0, 0), (.5, .58), (1, 0), (1, 1)]],
    "N": [[(0, 1), (0, 0), (1, 1), (1, 0)]],
    "P": [[(0, 1), (0, 0), (.73, 0), (1, .18), (.78, .50), (0, .50)]],
    "R": [[(0, 1), (0, 0), (.72, 0), (1, .2), (.75, .51), (0, .51)],
          [(.48, .51), (1, 1)]],
    "S": [[(.95, .10), (.73, 0), (.20, 0), (0, .24), (.25, .48),
           (.76, .54), (1, .76), (.80, 1), (.22, 1), (0, .90)]],
    "T": [[(0, 0), (1, 0)], [(.5, 0), (.5, 1)]],
    "U": [[(0, 0), (0, .78), (.18, 1), (.8, 1), (1, .78), (1, 0)]],
    "Y": [[(0, 0), (.5, .52), (1, 0)], [(.5, .52), (.5, 1)]],
    "0": [[(.5, 0), (.15, .06), (0, .28), (0, .75), (.2, 1),
           (.8, 1), (1, .75), (1, .28), (.8, 0), (.5, 0)]],
    "1": [[(.15, .23), (.5, 0), (.5, 1)], [(.1, 1), (.9, 1)]],
    "2": [[(0, .25), (.2, 0), (.8, 0), (1, .24), (.83, .51), (0, 1), (1, 1)]],
    "3": [[(0, .1), (.27, 0), (.77, 0), (1, .2), (.6, .50), (.15, .5)],
          [(.6, .50), (1, .8), (.78, 1), (.25, 1), (0, .90)]],
    "5": [[(1, 0), (0, 0), (0, .5), (.7, .5), (1, .73), (.78, 1), (.20, 1), (0, .9)]],
    "6": [[(.9, .08), (.6, 0), (.2, .25), (0, .62), (.1, .9),
           (.40, 1), (.83, .98), (1, .72), (.84, .52), (.35, .52), (0, .62)]],
    "9": [[(1, .44), (.7, .54), (.18, .50), (0, .28), (.22, 0),
           (.78, 0), (1, .25), (1, .65), (.7, .92), (.25, 1)]],
}


def text_paths(label, variant=None):
    """Single-stroke toolpaths for course IDs/university names (all caps)."""
    characters = label.upper()
    advance = 1.35
    space_width = .78
    span = sum(space_width if ch == " " else advance for ch in characters)
    stroke_list = []
    cursor = 0.0
    for j, char in enumerate(characters):
        if char == " ":
            cursor += space_width
            continue
        if char not in GLYPHS:
            raise ValueError(f"Missing vector glyph for {char!r}")
        if variant == "UPenn":
            color = BLUE if j < 2 else RED
        elif variant == "Yale":
            color = DEEP_BLUE
        elif variant == "MIT":
            color = RED if j == 0 else SILVER
        else:
            color = INK
        for p in GLYPHS[char]:
            stroke_list.append(([(cursor + x, y) for x, y in p], color))
        cursor += advance
    return stroke_list, span


def fit_paths(paths, area_w, area_h, padding=17.0, proportions=None):
    """Fit local vector toolpaths into output canvas coordinates."""
    pts = [point for poly, _ in paths for point in poly]
    if not pts:
        return []
    xmin, xmax = min(p[0] for p in pts), max(p[0] for p in pts)
    ymin, ymax = min(p[1] for p in pts), max(p[1] for p in pts)
    dx, dy = max(1e-8, xmax - xmin), max(1e-8, ymax - ymin)
    scale = min((area_w - 2 * padding) / dx, (area_h - 2 * padding) / dy)
    ox = (area_w - dx * scale) / 2
    oy = (area_h - dy * scale) / 2
    return [([(ox + (x - xmin) * scale, oy + (y - ymin) * scale)
              for x, y in points], color) for points, color in paths]


def generate_preset(category, value, canvas_size):
    if category == "emoji":
        paths = emoji_paths(value)
    else:
        paths, _ = text_paths(value, value if category == "university" else None)
    return fit_paths(paths, *canvas_size)


# ---- Export utilities ----

def next_index(folder, prefix):
    folder.mkdir(parents=True, exist_ok=True)
    number = 1
    while any(folder.glob(f"{prefix}_{number:03d}*")):
        number += 1
    return number


def write_interpolated(path_prefix, strokes, width, height):
    """Save .c/.csv/.svg from 1000-point trajectories; no invented raw data."""
    output = resample_strokes(strokes, TARGET_POINTS, (width, height))
    base = Path(path_prefix)
    base.parent.mkdir(parents=True, exist_ok=True)
    csv_path, c_path, svg_path = [base.with_suffix(s) for s in (".csv", ".c", ".svg")]
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["x_px", "y_px", "stroke_id"])
        for sid, (path, _) in enumerate(output):
            for x, y in path:
                writer.writerow([f"{x:.6f}", f"{y:.6f}", sid])
    with c_path.open("w", encoding="utf-8") as f:
        f.write("#include <stddef.h>\n\n")
        f.write("/* INTERPOLATED trajectory: not 1000 hardware touch samples. */\n")
        f.write(f"#define CAPTURE_CANVAS_WIDTH {width}\n")
        f.write(f"#define CAPTURE_CANVAS_HEIGHT {height}\n\n")
        f.write("typedef struct { float x; float y; unsigned int stroke_id; } InterpolatedPoint;\n")
        f.write("const InterpolatedPoint drawing_points_1000[] = {\n")
        for sid, (path, _) in enumerate(output):
            for x, y in path:
                f.write(f"    {{{x:.4f}f, {y:.4f}f, {sid}u}},\n")
        f.write("};\n")
        f.write("const size_t drawing_points_1000_count = sizeof(drawing_points_1000) / sizeof(drawing_points_1000[0]);\n")
        f.write(f"const size_t drawing_stroke_count = {len(output)};\n")
    with svg_path.open("w", encoding="utf-8") as f:
        f.write(f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">\n')
        f.write('<rect width="100%" height="100%" fill="white"/>\n')
        for points, color in output:
            r, g, b = color
            coords = " ".join((("M" if i == 0 else "L") + f"{x:.3f},{y:.3f}")
                              for i, (x, y) in enumerate(points))
            f.write(f'<path d="{coords}" fill="none" stroke="#{r:02x}{g:02x}{b:02x}" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"/>\n')
        f.write("</svg>\n")
    return output, (c_path, csv_path, svg_path)


def write_raw_capture(folder, raw_strokes, dimensions, axis_info):
    """Export actual evdev samples, preserving original raw data and timestamps.

    raw_strokes: list of list of (t_us, raw_x, raw_y, canvas_x, canvas_y).
    """
    valid = [stroke for stroke in raw_strokes if stroke]
    if not valid:
        raise ValueError("Draw on the canvas first")
    folder = Path(folder)
    idx = next_index(folder, "raw_drawing")
    prefix = folder / f"raw_drawing_{idx:03d}"
    c_path = prefix.with_suffix(".c")
    csv_path = prefix.with_suffix(".csv")
    w, h = dimensions
    xmin, xmax, ymin, ymax = axis_info
    first_t = valid[0][0][0]
    rows = []
    for sid, path in enumerate(valid):
        for t_us, rx, ry, x, y in path:
            rows.append((int(x), int(y), sid, rx, ry, t_us - first_t))
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["x_px", "y_px", "stroke_id", "raw_x", "raw_y", "time_us"])
        writer.writerows(rows)
    lines = [
        "#include <stdint.h>", "#include <stddef.h>", "",
        "/* Unfiltered primary-contact evdev coordinate reports; no RDP. */",
        f"#define CAPTURE_CANVAS_WIDTH {w}",
        f"#define CAPTURE_CANVAS_HEIGHT {h}",
        f"#define RAW_TOUCH_X_MIN {xmin}", f"#define RAW_TOUCH_X_MAX {xmax}",
        f"#define RAW_TOUCH_Y_MIN {ymin}", f"#define RAW_TOUCH_Y_MAX {ymax}", "",
        "typedef struct { uint16_t x; uint16_t y; uint16_t stroke_id; } TouchPoint;",
        "typedef struct { int32_t raw_x; int32_t raw_y; uint64_t time_us; uint16_t stroke_id; } RawTouchSample;", "",
        "const TouchPoint drawing_points[] = {",
    ]
    lines.extend(f"    {{{x}, {y}, {sid}}}," for x, y, sid, _, _, _ in rows)
    lines += ["};", "", "const RawTouchSample raw_touch_samples[] = {"]
    lines.extend(f"    {{{rx}, {ry}, {t}ULL, {sid}}}," for _, _, sid, rx, ry, t in rows)
    lines += [
        "};", "",
        "const size_t drawing_point_count = sizeof(drawing_points) / sizeof(drawing_points[0]);",
        "const size_t raw_touch_sample_count = sizeof(raw_touch_samples) / sizeof(raw_touch_samples[0]);",
        f"const size_t drawing_stroke_count = {len(valid)};", "",
    ]
    c_path.write_text("\n".join(lines), encoding="utf-8")
    resampled = [([(x, y) for _, _, _, x, y in stroke], BLUE) for stroke in valid]
    smooth_prefix = folder / f"drawing_{idx:03d}_1000"
    interp, (ic, icsv, isvg) = write_interpolated(smooth_prefix, resampled, w, h)
    return len(rows), len(valid), (c_path, csv_path, ic, icsv, isvg)


def write_preset_capture(folder, category, label, strokes, dimensions):
    slug = re.sub(r"[^a-z0-9]+", "_", label.lower()).strip("_")
    prefix = f"preset_{category}_{slug}"
    idx = next_index(Path(folder), prefix)
    path = Path(folder) / f"{prefix}_{idx:03d}_1000"
    interp, files = write_interpolated(path, strokes, *dimensions)
    return len(strokes), files


# ---- Linux kernel touch events ----

class TouchReader:
    def __init__(self, device):
        from evdev import ecodes
        self.codes = ecodes
        self.device = device
        supported = device.capabilities().get(ecodes.EV_ABS, [])
        supported = {v if isinstance(v, int) else v[0] for v in supported}
        self.mt = ecodes.ABS_MT_POSITION_X in supported
        self.xcode = ecodes.ABS_MT_POSITION_X if self.mt else ecodes.ABS_X
        self.ycode = ecodes.ABS_MT_POSITION_Y if self.mt else ecodes.ABS_Y
        self.xinfo = device.absinfo(self.xcode)
        self.yinfo = device.absinfo(self.ycode)
        self.xmin, self.xmax = self.xinfo.min, self.xinfo.max
        self.ymin, self.ymax = self.yinfo.min, self.yinfo.max
        self.current_slot = 0
        self.x = None
        self.y = None
        self.touching = False
        self.new_contact = False
        self.end_contact = False
        self.dirty = False
        self.has_tracking = ecodes.ABS_MT_TRACKING_ID in supported
        self.corrupted = False
        self.contact_serial = 0

    def feed(self, event):
        """Return (timestamp_us, raw_x, raw_y, contact_serial) at each XY report."""
        ecodes = self.codes
        if event.type == ecodes.EV_SYN and event.code == ecodes.SYN_DROPPED:
            self.corrupted = True
            self.touching = False
            self.new_contact = self.end_contact = self.dirty = False
            print("[EVDEV] WARNING: SYN_DROPPED; redraw affected stroke", flush=True)
            return None
        if self.corrupted:
            if event.type == ecodes.EV_SYN and event.code == ecodes.SYN_REPORT:
                self.corrupted = False
            return None
        if event.type == ecodes.EV_ABS:
            if self.mt and event.code == ecodes.ABS_MT_SLOT:
                self.current_slot = event.value
            elif self.mt and self.current_slot != 0:
                return None
            elif self.mt and event.code == ecodes.ABS_MT_TRACKING_ID:
                if event.value < 0:
                    self.touching = False
                    self.end_contact = True
                else:
                    self.touching = True
                    self.new_contact = True
                    self.x = self.y = None
            elif event.code == self.xcode:
                self.x = event.value
                self.dirty = True
            elif event.code == self.ycode:
                self.y = event.value
                self.dirty = True
        elif event.type == ecodes.EV_KEY and event.code == ecodes.BTN_TOUCH:
            if not self.mt or not self.has_tracking:
                if event.value:
                    self.touching = True
                    self.new_contact = True
                else:
                    self.touching = False
                    self.end_contact = True
        elif event.type == ecodes.EV_SYN and event.code == ecodes.SYN_REPORT:
            if self.new_contact:
                self.contact_serial += 1
            value = None
            if self.touching and self.dirty and self.x is not None and self.y is not None:
                t = event.sec * 1000000 + event.usec
                value = (t, self.x, self.y, self.contact_serial)
            self.new_contact = self.end_contact = self.dirty = False
            return value
        return None

    def as_screen(self, raw_x, raw_y, width, height):
        if self.xmax == self.xmin or self.ymax == self.ymin:
            raise ValueError("Invalid raw axis ranges")
        sx = round((raw_x - self.xmin) * (width - 1) / (self.xmax - self.xmin))
        sy = round((raw_y - self.ymin) * (height - 1) / (self.ymax - self.ymin))
        return max(0, min(width - 1, sx)), max(0, min(height - 1, sy))


def list_devices():
    from evdev import InputDevice, list_devices as evdev_list, ecodes
    print("Candidate touchscreen devices:")
    found = 0
    for devname in evdev_list():
        try:
            dev = InputDevice(devname)
            codes = dev.capabilities().get(ecodes.EV_ABS, [])
            codes = {v if isinstance(v, int) else v[0] for v in codes}
            if (ecodes.ABS_MT_POSITION_X in codes and ecodes.ABS_MT_POSITION_Y in codes) or (ecodes.ABS_X in codes and ecodes.ABS_Y in codes):
                print(f"  {dev.path}: {dev.name}")
                found += 1
            dev.close()
        except PermissionError:
            print(f"  {devname}: permission denied")
    if not found:
        print("  No touchscreen found")


def pick_device(name):
    from evdev import InputDevice, list_devices as evdev_list, ecodes
    if name:
        return InputDevice(name)
    matches = []
    for devname in evdev_list():
        dev = InputDevice(devname)
        caps = dev.capabilities().get(ecodes.EV_ABS, [])
        codes = {v if isinstance(v, int) else v[0] for v in caps}
        if (ecodes.ABS_MT_POSITION_X in codes and ecodes.ABS_MT_POSITION_Y in codes) or (ecodes.ABS_X in codes and ecodes.ABS_Y in codes):
            matches.append(dev)
        else:
            dev.close()
    if len(matches) != 1:
        for dev in matches:
            dev.close()
        raise SystemExit("Specify --device /dev/input/eventN (use --list-devices)")
    return matches[0]


class SerialLink:
    """Optional best-effort command link. NOT a verified robot controller.

    Only starts transmitting full drawing paths with --send-path. The proposed
    newline-delimited JSON protocol MUST be implemented/approved on STM32:
      {"cmd":"BEGIN_PATH","mode":"preset","strokes":N,"points":1000}
      {"cmd":"PATH_POINTS","stroke_id":0,"points":[[x,y],...]}
      ...
      {"cmd":"END_PATH"}
      {"cmd":"START_DRAW"}
    While drawing: {"cmd":"PAUSE"}, {"cmd":"RESUME"}, {"cmd":"CANCEL"}
    No hardware motion/safety guarantee until STM32 ACK and bench validation.
    """
    def __init__(self, port, baud, send_path=False):
        self.port = port
        self.baud = baud
        self.send_path = send_path
        self.ser = None
        self.note = "LOCAL PREVIEW; STM32 NOT CONNECTED"
        self.queue = []
        self.last_attempt = -5000
        self.pending_pause = None
        self.pending_time = 0
        self.rx = bytearray()
        self.robot_ack = None

    def connect(self, ticks):
        if not self.port or self.ser or ticks - self.last_attempt < 3500:
            return
        self.last_attempt = ticks
        try:
            import serial
            self.ser = serial.Serial(self.port, self.baud, timeout=0, write_timeout=0.01)
            self.note = "STM32 SERIAL OPEN (NOT VERIFIED)"
            print(f"[SERIAL] Connected: {self.port}", flush=True)
        except Exception as exc:
            self.note = "STM32 NOT CONNECTED"
            print(f"[SERIAL] Connect failed: {exc}", flush=True)

    def transmit(self, command, **kwargs):
        if not self.ser:
            return False
        payload = (json.dumps({"cmd": command, **kwargs}, separators=(",", ":")) + "\n").encode("utf-8")
        try:
            n = self.ser.write(payload)
            if n != len(payload):
                self.note = "SERIAL SEND INCOMPLETE"
                return False
            print("[TX]", payload.decode().strip(), flush=True)
            if command in ("PAUSE", "RESUME"):
                self.pending_pause = command
            return True
        except Exception as exc:
            print(f"[SERIAL] Write error: {exc}", flush=True)
            self.disconnect()
            return False

    def enqueue_path(self, mode, trajectory):
        if not self.send_path or not self.ser:
            return False
        messages = [("BEGIN_PATH", {"mode": mode, "strokes": len(trajectory),
                                    "points": sum(len(p) for p, _ in trajectory)})]
        for sid, (points, _) in enumerate(trajectory):
            for i in range(0, len(points), 10):
                pack = [[round(x, 2), round(y, 2)] for x, y in points[i:i+10]]
                messages.append(("PATH_POINTS", {"stroke_id": sid, "points": pack}))
        messages += [("END_PATH", {}), ("START_DRAW", {})]
        self.queue = messages
        print(f"[SERIAL] Queued {len(messages)} JSON packets (STM32 protocol required)", flush=True)
        return True

    def service(self, ticks, paused=False):
        self.connect(ticks)
        if not self.ser:
            return
        try:
            available = self.ser.in_waiting
            if available:
                self.rx.extend(self.ser.read(min(available, 2048)))
            if len(self.rx) > 8192:
                self.rx.clear()
            while b"\n" in self.rx:
                raw, _, rest = self.rx.partition(b"\n")
                self.rx = bytearray(rest)
                msg = raw.decode("utf-8", "replace")
                print("[RX]", msg, flush=True)
                try:
                    parsed = json.loads(msg)
                except json.JSONDecodeError:
                    continue
                if not isinstance(parsed, dict):
                    continue
                ack = str(parsed.get("ack", "")).upper()
                state = str(parsed.get("status", "")).upper()
                if (ack == "PAUSE" or state == "PAUSED"):
                    self.robot_ack = "PAUSED"
                    self.note = "STM32 PAUSE ACK RECEIVED"
                elif (ack == "RESUME" or state == "RUNNING"):
                    self.robot_ack = "RUNNING"
                    self.note = "STM32 RESUME ACK RECEIVED"
        except Exception as exc:
            print(f"[SERIAL] Read error: {exc}", flush=True)
            self.disconnect()
            return
        if self.queue and not paused:
            cmd, extra = self.queue.pop(0)
            if not self.transmit(cmd, **extra):
                self.queue.clear()

    def disconnect(self):
        self.queue.clear()
        self.ser_obj = self.ser
        self.ser = None
        if self.ser_obj:
            try:
                self.ser_obj.close()
            except Exception:
                pass
        self.robot_ack = None
        self.note = "STM32 NOT CONNECTED"


# ---- UI ----

class App:
    def __init__(self, device, port, baud, send_path, i2c_enabled=False,
                 i2c_sequence=0, i2c_bus=1, i2c_address=0x42):
        import pygame
        self.pg = pygame
        pygame.init()
        self.screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
        pygame.display.set_caption("MotionScribe")
        self.w, self.h = self.screen.get_size()
        self.sx, self.sy = self.w / 1000.0, self.h / 600.0
        self.sf = min(self.sx, self.sy)
        self.clock = pygame.time.Clock()
        self.fonts = {}
        self.hitboxes = []
        self.device = device
        self.reader = TouchReader(device)
        # Disable both legacy SELECT_FLASH and the experimental serial/JSON path.
        # Only the dedicated point transport can contact STM32 in this version.
        self.link = SerialLink(None, baud, False)
        self.i2c = I2CPatternSender(enabled=False)
        self.points_i2c_enabled = bool(i2c_enabled)
        self.points_i2c_bus = i2c_bus
        self.points_i2c_address = i2c_address
        self.point_busy = False
        self.point_result_queue = queue.Queue()
        self.folder = Path.home() / "raspberry_test" / "captures"
        self.page = "home"  # home, handwriting, categories, patterns
        self.category = "emoji"
        self.selected = None
        self.running = True
        self.paused = False
        self.handwriting = []  # [(t, raw_x, raw_y, canvas_x, canvas_y), ...] per stroke
        self.prev_contact = None
        self.last_hand_pt = None
        self.pattern_strokes = []
        self.pattern_1000 = []
        self.flat_pattern = []
        self.play_cursor = 0.0
        self.playing = False
        self.drawn_cursor = 0
        self.drawn_last_sid = None
        self.drawn_last_xy = None
        self.play_rate = 260.0  # points/s, local animation speed only
        self.status = "Ready. Choose a mode."
        self.hand_canvas = self.rect(30, 184, 940, 379)
        self.pattern_canvas = self.rect(30, 334, 940, 229)
        self.hand_layer = pygame.Surface(self.hand_canvas.size)
        self.hand_layer.fill(WHITE)
        self.pattern_layer = pygame.Surface(self.pattern_canvas.size)
        self.pattern_layer.fill(WHITE)
        self.current_canvas = None
        print(f"[EVDEV] {device.name} {device.path}", flush=True)
        print(f"[EVDEV] Raw X {self.reader.xmin}..{self.reader.xmax}; Y {self.reader.ymin}..{self.reader.ymax}", flush=True)
        print("[EVDEV] Raw reports captured independently from the 60 FPS UI; no decimation", flush=True)

    def ix(self, x): return round(x * self.sx)
    def iy(self, y): return round(y * self.sy)
    def iz(self, r): return max(1, round(r * self.sf))
    def rect(self, x, y, w, h):
        return self.pg.Rect(self.ix(x), self.iy(y), self.ix(w), self.iy(h))

    def font(self, n, bold=False):
        key = (self.iz(n), bold)
        if key not in self.fonts:
            self.fonts[key] = self.pg.font.SysFont("dejavusans", key[0], bold=bold)
        return self.fonts[key]

    def text(self, val, x, y, n=20, color=INK, bold=False, center=False, maxw=None):
        f = self.font(n, bold)
        if maxw:
            while f.size(str(val))[0] > self.ix(maxw) and n > 11:
                n -= 1
                f = self.font(n, bold)
        surf = f.render(str(val), True, color)
        target = surf.get_rect()
        if center:
            target.center = (self.ix(x), self.iy(y))
        else:
            target.topleft = (self.ix(x), self.iy(y))
        self.screen.blit(surf, target)

    def card(self, area, color=WHITE, border=OUTLINE):
        r = self.rect(*area)
        self.pg.draw.rect(self.screen, (232, 236, 247), r.move(0, self.iz(3)), border_radius=self.iz(18))
        self.pg.draw.rect(self.screen, color, r, border_radius=self.iz(18))
        if border:
            self.pg.draw.rect(self.screen, border, r, self.iz(1), border_radius=self.iz(18))
        return r

    def button(self, label, area, action, color=BLUE, fg=WHITE, enabled=True):
        r = self.rect(*area)
        fill = color if enabled else (223, 227, 235)
        font_color = fg if enabled else MUTED
        self.pg.draw.rect(self.screen, fill, r, border_radius=self.iz(12))
        self.text(label, area[0] + area[2] / 2, area[1] + area[3] / 2,
                  18, font_color, True, center=True, maxw=area[2] - 12)
        if enabled:
            self.hitboxes.append((r, action))

    def logo(self):
        pg = self.pg
        pg.draw.circle(self.screen, BLUE, (self.ix(55), self.iy(45)), self.iz(25))
        pg.draw.line(self.screen, WHITE, (self.ix(44), self.iy(55)), (self.ix(65), self.iy(34)), self.iz(4))
        self.text("MotionScribe", 96, 15, 29, INK, True)
        self.text("INTERACTIVE ROBOTIC DRAWING", 98, 57, 12, MUTED, True)

    def header(self):
        pg = self.pg
        pg.draw.rect(self.screen, WHITE, self.rect(0, 0, 1000, 90))
        pg.draw.line(self.screen, OUTLINE, (0, self.iy(89)), (self.w, self.iy(89)), self.iz(1))
        self.logo()
        if self.page != "home":
            self.button("HOME", (713, 20, 104, 49), "home", BLUE_SOFT, BLUE)
            self.button("BACK", (829, 20, 89, 49), "back", BLUE_SOFT, BLUE)
        self.button("EXIT", (929, 20, 58, 49), "exit", RED_SOFT, RED)

    def drawing_controls(self):
        if self.page == "handwriting":
            self.button("START", (713, 105, 132, 46), "start", TEAL, WHITE,
                        enabled=bool(self.handwriting) and not self.point_busy)
            self.button("RESET", (855, 105, 132, 46), "reset", PURPLE_SOFT, PURPLE,
                        enabled=bool(self.handwriting))
        elif self.page == "patterns":
            self.button("START", (713, 105, 274, 46), "start", TEAL, WHITE,
                        enabled=self.selected is not None and not self.point_busy)

    def footer(self):
        if self.page == "home":
            return
        footer_status = self.status
        if self.link.port:
            footer_status += " | " + self.link.note
        self.text(footer_status, 33, 578, 13, MUTED, maxw=925)

    def home(self):
        self.text("What should we create today?", 36, 129, 38, INK, True)
        self.text("Choose a mode to begin.", 39, 185, 19, MUTED)
        self.card((33, 238, 452, 271), BLUE_SOFT, None)
        self.text("Handwriting Mode", 65, 313, 32, INK, True)
        self.text("Draw with your finger", 66, 370, 19, MUTED)
        self.button("OPEN", (339, 445, 115, 47), "goto_hand")
        self.hitboxes.append((self.rect(33, 238, 452, 194), "goto_hand"))
        self.card((515, 238, 452, 271), PURPLE_SOFT, None)
        self.text("Content Selection", 546, 313, 32, INK, True)
        self.text("Emoji, Courses, and University", 546, 370, 19, MUTED)
        self.button("OPEN", (820, 445, 115, 47), "goto_categories", PURPLE)
        self.hitboxes.append((self.rect(515, 238, 452, 194), "goto_categories"))

    def handwriting_page(self):
        self.text("Handwriting Mode", 34, 109, 29, INK, True)
        self.text("Draw here, then tap START to send your handwriting to the STM32.",
                  35, 151, 17, MUTED, maxw=924)
        self.card((30, 184, 940, 379), WHITE, OUTLINE)
        self.screen.blit(self.hand_layer, self.hand_canvas.topleft)
        self.pg.draw.rect(self.screen, OUTLINE, self.hand_canvas, self.iz(2), border_radius=self.iz(12))
        if not self.handwriting:
            self.text("Write here", 500, 373, 26, MUTED, True, center=True)

    def categories_page(self):
        self.text("Content Selection", 34, 115, 34, INK, True)
        self.text("Choose a category, then a drawing", 35, 167, 19, MUTED)
        categories = [("Emoji", "emoji", AMBER_SOFT), ("Courses", "courses", PURPLE_SOFT),
                      ("University", "university", TEAL_SOFT)]
        for idx, (label, category, fill) in enumerate(categories):
            x = 30 + idx * 320
            self.card((x, 229, 300, 254), fill, None)
            self.text(label, x + 28, 294, 32, INK, True)
            self.button("SELECT", (x + 151, 423, 122, 45), "category:" + category,
                        PURPLE if category == "courses" else BLUE)
            self.hitboxes.append((self.rect(x, 229, 300, 183), "category:" + category))

    def pattern_page(self):
        self.text({"emoji":"Emoji", "courses":"Courses", "university":"University"}[self.category],
                  34, 109, 32, INK, True)
        self.text("Tap an option to preview it. START clears and redraws it step by step.",
                  35, 154, 17, MUTED, maxw=924)
        for i, (label, value, col) in enumerate(OPTIONS[self.category]):
            x = 30 + 320 * i
            active = i == self.selected
            self.card((x, 214, 300, 100), BLUE_SOFT if active else WHITE,
                      BLUE if active else OUTLINE)
            self.pg.draw.circle(self.screen, col, (self.ix(x + 43), self.iy(264)), self.iz(15))
            self.text(label, x + 72, 247, 22, INK, True, maxw=212)
            self.hitboxes.append((self.rect(x, 214, 300, 100), "choose:" + str(i)))
        self.card((30, 334, 940, 229), WHITE, OUTLINE)
        self.screen.blit(self.pattern_layer, self.pattern_canvas.topleft)
        self.pg.draw.rect(self.screen, OUTLINE, self.pattern_canvas, self.iz(2), border_radius=self.iz(12))
        if self.selected is None:
            self.text("Select an option above", 500, 448, 24, MUTED, True, center=True)
        elif self.paused:
            self.text("PAUSED", 500, 448, 32, RED, True, center=True)

    def render(self):
        self.hitboxes.clear()
        self.screen.fill(BG)
        self.header()
        if self.page == "home":
            self.home()
        elif self.page == "handwriting":
            self.handwriting_page()
        elif self.page == "categories":
            self.categories_page()
        else:
            self.pattern_page()
        self.drawing_controls()
        self.footer()
        self.pg.display.flip()

    def reset_handwriting(self):
        self.handwriting = []
        self.prev_contact = None
        self.last_hand_pt = None
        self.hand_layer.fill(WHITE)
        self.paused = False
        self.status = "Canvas cleared. Ready to draw."

    def reset_pattern(self):
        self.play_cursor = 0.0
        self.drawn_cursor = 0
        self.drawn_last_sid = None
        self.drawn_last_xy = None
        self.pattern_layer.fill(WHITE)
        self.playing = False
        self.paused = False
        self.status = "Canvas cleared. Tap START to draw again."

    def show_pattern_preview(self):
        """Render the complete selected path without transmitting anything over I2C."""
        self.pattern_layer.fill(WHITE)
        prev_sid = None
        prev_xy = None
        for sid, (x, y), color in self.flat_pattern:
            pos = (round(x), round(y))
            if sid == prev_sid and prev_xy is not None:
                self.pg.draw.line(self.pattern_layer, color, prev_xy, pos,
                                  max(2, self.iz(3)))
            else:
                self.pg.draw.circle(self.pattern_layer, color, pos, max(2, self.iz(2)))
            prev_sid, prev_xy = sid, pos

    def choose(self, idx):
        self.selected = idx
        _, value, _ = OPTIONS[self.category][idx]
        self.pattern_strokes = generate_preset(self.category, value, self.pattern_canvas.size)
        self.pattern_1000 = resample_strokes(self.pattern_strokes, TARGET_POINTS,
                                             self.pattern_canvas.size)
        self.flat_pattern = [(sid, xy, color)
                             for sid, (pts, color) in enumerate(self.pattern_1000)
                             for xy in pts]
        self.reset_pattern()
        self.show_pattern_preview()
        self.status = "Preview ready. START sends the preset ID and replays locally."
        print(f"[PATTERN] PREVIEW {self.category}: {value} | strokes={len(self.pattern_strokes)}; no I2C sent", flush=True)

    def _queue_point_transfer(self, label, strokes, size):
        """Prepares <=384 (x,y,stroke_id) records, then works off the UI thread."""
        if self.point_busy:
            self.status = "STM32 transfer in progress; please finish it before starting another."
            return False
        if not self.points_i2c_enabled:
            self.status = "I2C disabled; preview/capture remains local."
            return False
        try:
            from motionscribe_point_transport import MAX_POINTS, MAX_STROKES, point_bytes, transfer_points
            clean = [(list(points), color) for points, color in strokes if points]
            if not clean:
                self.status = "No drawing points to send."
                return False
            if len(clean) > MAX_STROKES:
                raise ValueError(f"STM32 accepts up to {MAX_STROKES} strokes.")
            raw_count = sum(len(path) for path, _ in clean)
            if raw_count <= MAX_POINTS:
                paths = clean  # Preserve real evdev samples when they fit STM32 memory.
            else:
                # STM32 RX_POINTS=384, so NEVER send legacy 1000-point paths.
                paths = resample_strokes(clean, MAX_POINTS, clamp_size=size)
            flat = [(x, y, sid) for sid, (path, _) in enumerate(paths) for x, y in path]
            point_bytes(flat)  # Ensure all point coordinates are legal int16 values.
        except (ValueError, OSError, ImportError) as exc:
            self.status = f"POINT PREPARATION FAILED: {exc}"
            print("[POINT ERROR]", exc, flush=True)
            return False
        self.status = f"Sending {len(flat)} XY/stroke points to STM32..."
        print(f"[POINT QUEUED] {label}: {len(flat)} points from {raw_count} samples; "
              f"strokes={len(paths)}; no preset ID sent", flush=True)
        self._start_transfer(transfer_points, flat, label)
        return True

    def _start_transfer(self, transfer, data, label):
        self.point_busy = True

        def job():
            try:
                result = transfer(data, source=label, bus=self.points_i2c_bus,
                                  address=self.points_i2c_address, interval=1.5, timeout=600)
                self.point_result_queue.put((True, result))
            except Exception as exc:
                self.point_result_queue.put((False, str(exc)))
        threading.Thread(target=job, daemon=True, name='MotionScribePointI2C').start()

    def _drain_point_result(self):
        try:
            while True:
                success, result = self.point_result_queue.get_nowait()
                self.point_busy = False
                if success:
                    if result.get('preset_id') is not None:
                        message = result["status"]
                        if message == "PASS":
                            message = "Plan accepted. Replay may still be active."
                        self.status = f"Preset 0x{result['preset_id']:02X}: {message}"
                        print('[PRESET RESULT]', result, flush=True)
                        continue
                    self.status = (f"Plan accepted ({result['points']} points). "
                                   "Replay may still be active.")
                    print('[POINT COMPLETE]', result, flush=True)
                else:
                    self.status = f"STM32 POINT TRANSFER FAILED: {result}"
                    print('[POINT FAILED]', result, flush=True)
        except queue.Empty:
            pass

    def start(self):
        if self.point_busy:
            self.status = "STM32 still handling the previous drawing."
            return
        if self.page == "handwriting":
            strokes = [([(x, y) for _, _, _, x, y in stroke], BLUE)
                       for stroke in self.handwriting if stroke]
            self._queue_point_transfer("handwriting", strokes, self.hand_canvas.size)
        elif self.page == "patterns" and self.selected is not None:
            _, value, _ = OPTIONS[self.category][self.selected]
            if not self.points_i2c_enabled:
                self.reset_pattern()
                self.playing = True
                self.status = "Local animation; use --i2c to send preset IDs."
                return
            from motionscribe_point_transport import transfer_preset
            preset_id = I2C_PATTERN_CODES[(self.category, value)]
            self._start_transfer(transfer_preset, preset_id, f'preset_{self.category}_{value}')
            self.reset_pattern()  # Preview cleared before stroke animation.
            self.playing = True
            self.status = "Sending preset ID; local drawing animation running."
            print(f"[PATTERN] START {self.category}/{value}: preset ID 0x{preset_id:02X} queued", flush=True)

    def toggle_pause(self):
        if self.page != "patterns":
            return
        if self.page == "patterns" and not (self.playing or self.paused):
            return
        self.paused = not self.paused
        self.prev_contact = None
        self.last_hand_pt = None
        command = "PAUSE" if self.paused else "RESUME"
        sent = self.link.transmit(command)
        self.status = ("Local PAUSED" if self.paused else "Local RESUMED") + (
            "; STM32 movement PAUSE is NOT implemented" if self.points_i2c_enabled else
            ("; serial ACK not confirmed" if sent else "; no robot pause connection"))
        print(f"[UI] {command}; STM32 sent={sent}", flush=True)

    def save(self):
        try:
            if self.page == "handwriting":
                count, stroke_count, files = write_raw_capture(
                    self.folder, self.handwriting, self.hand_canvas.size,
                    (self.reader.xmin, self.reader.xmax, self.reader.ymin, self.reader.ymax))
                self.status = f"Saved {count} RAW + 1000 interpolated points ({stroke_count} strokes)."
                print("[CAPTURE]", self.status, flush=True)
            else:
                return
            for f in files:
                print(f"[FILE] {f}", flush=True)
        except (OSError, ValueError) as exc:
            self.status = f"SAVE FAILED: {exc}"
            print("[SAVE ERROR]", exc, flush=True)

    def cancel_robot_path(self):
        """Cancel any queued path packets when leaving/resetting a pattern."""
        queued = bool(self.link.queue)
        self.link.queue.clear()
        if self.link.ser and self.link.send_path:
            self.link.transmit("CANCEL")
        elif queued:
            print("[SERIAL] Discarded pending unsent path packets", flush=True)

    def action(self, action):
        if action == "exit":
            self.cancel_robot_path()
            if self.link.ser:
                self.link.transmit("PAUSE")
            self.running = False
        elif action == "home":
            self.cancel_robot_path()
            self.playing = False
            self.prev_contact = None
            self.page = "home"
            self.status = "Ready. Choose a mode."
        elif action == "back":
            self.cancel_robot_path()
            self.playing = False
            self.prev_contact = None
            if self.page == "patterns":
                self.page = "categories"
            else:
                self.page = "home"
        elif action == "goto_hand":
            self.page = "handwriting"
            self.paused = False
            self.status = "Ready to draw."
        elif action == "goto_categories":
            self.page = "categories"
            self.paused = False
            self.status = "Choose Emoji, Courses, or University."
        elif action.startswith("category:"):
            self.cancel_robot_path()
            self.category = action.split(":", 1)[1]
            self.page = "patterns"
            self.selected = None
            self.pattern_layer.fill(WHITE)
            self.paused = False
            self.playing = False
            self.status = "Choose one item to draw."
        elif action.startswith("choose:"):
            self.cancel_robot_path()
            self.choose(int(action.split(":", 1)[1]))
        elif action == "start":
            self.start()
        elif action == "pause":
            self.toggle_pause()
        elif action == "reset" and self.page == "handwriting":
            self.reset_handwriting()

    def capture_raw(self, event):
        sample = self.reader.feed(event)
        if sample is None or self.page != "handwriting":
            return
        t, raw_x, raw_y, contact_id = sample
        sx, sy = self.reader.as_screen(raw_x, raw_y, self.w, self.h)
        if not self.hand_canvas.collidepoint(sx, sy):
            self.prev_contact = None
            self.last_hand_pt = None
            return
        x = sx - self.hand_canvas.x
        y = sy - self.hand_canvas.y
        if contact_id != self.prev_contact:
            self.handwriting.append([])
            self.prev_contact = contact_id
            self.last_hand_pt = None
        self.handwriting[-1].append((t, raw_x, raw_y, x, y))
        if self.last_hand_pt is not None:
            self.pg.draw.line(self.hand_layer, BLUE, self.last_hand_pt,
                              (x, y), max(2, self.iz(3)))
        else:
            self.pg.draw.circle(self.hand_layer, BLUE, (x, y), max(2, self.iz(2)))
        self.last_hand_pt = (x, y)

    def animate(self, dt):
        if self.page != "patterns" or not self.playing or self.paused:
            return
        self.play_cursor += dt * self.play_rate
        limit = min(TARGET_POINTS, int(self.play_cursor))
        # Incrementally draw only points not drawn in earlier frames.
        for i in range(self.drawn_cursor, limit):
            sid, (x, y), color = self.flat_pattern[i]
            pos = (round(x), round(y))
            if self.drawn_last_sid == sid and self.drawn_last_xy is not None:
                self.pg.draw.line(self.pattern_layer, color, self.drawn_last_xy,
                                  pos, max(2, self.iz(3)))
            else:
                self.pg.draw.circle(self.pattern_layer, color, pos, max(2, self.iz(2)))
            self.drawn_last_sid, self.drawn_last_xy = sid, pos
        self.drawn_cursor = limit
        if limit >= TARGET_POINTS:
            self.playing = False
            self.status = "Drawing complete on touchscreen (robot completion unverified)."
            print("[PATTERN] Local drawing complete", flush=True)

    def run(self):
        try:
            while self.running:
                dt = min(.1, self.clock.tick(60) / 1000.0)
                self.link.service(self.pg.time.get_ticks(), self.paused)
                for event in self.pg.event.get():
                    if event.type == self.pg.QUIT or (event.type == self.pg.KEYDOWN and event.key == self.pg.K_ESCAPE):
                        self.running = False
                    elif event.type == self.pg.MOUSEBUTTONDOWN and event.button == 1:
                        for bounds, act in reversed(self.hitboxes):
                            if bounds.collidepoint(event.pos):
                                self.action(act)
                                break
                # Drain ALL evdev events: UI frame rate does not throttle capture.
                while True:
                    ready, _, _ = select.select([self.reader.device], [], [], 0)
                    if not ready:
                        break
                    try:
                        events = self.reader.device.read()
                    except BlockingIOError:
                        break
                    for event in events:
                        self.capture_raw(event)
                self._drain_point_result()
                self.animate(dt)
                self.render()
        finally:
            self.link.disconnect()
            self.i2c.close()
            self.reader.device.close()
            self.pg.quit()


def self_test():
    print("[TEST] Validating all 9 preset path generators and 1000-point exports")
    with tempfile.TemporaryDirectory() as temp:
        folder = Path(temp)
        for category, entries in OPTIONS.items():
            for label, value, _ in entries:
                original = generate_preset(category, value, (750, 130))
                smooth = resample_strokes(original, 1000, (750, 130))
                assert sum(len(p) for p, _ in smooth) == 1000
                assert all(len(p) >= 1 for p, _ in smooth)
                count, files = write_preset_capture(folder, category, label, original, (750, 130))
                assert len(files) == 3 and all(p.stat().st_size > 0 for p in files)
                with files[1].open(newline="") as f:
                    assert sum(1 for _ in f) == 1001
                preset_id = I2C_PATTERN_CODES[category, value]
                print(f"[OK] {label}: local preview, flash ID 0x{preset_id:02X}")
        fake_raw = [
            [(1000000, 44, 58, 30, 35), (1024000, 47, 60, 33, 37), (1048000, 50, 63, 36, 40)],
            [(1500000, 60, 70, 49, 52), (1524000, 63, 75, 52, 57)],
        ]
        n, stroke_count, files = write_raw_capture(folder, fake_raw, (780, 375), (0, 799, 0, 479))
        assert (n, stroke_count) == (5, 2)
        assert len(files) == 5 and all(p.is_file() for p in files)
        with files[3].open(newline="") as f:
            assert sum(1 for _ in f) == 1001
        print("[OK] Handwriting raw + interpolated exports")
    print("[TEST] ALL PASS")


def main():
    parser = argparse.ArgumentParser(description="MotionScribe integrated Pygame touchscreen")
    parser.add_argument("--device", default="/dev/input/event4",
                        help="Touchscreen raw evdev device (previously /dev/input/event4)")
    parser.add_argument("--list-devices", action="store_true")
    parser.add_argument("--port", help="Optional STM32 serial device (do not use if not connected)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--i2c", action="store_true", help="Send preset IDs or handwriting points via I2C")
    parser.add_argument("--handwriting-idle", type=float, default=3.0, help=argparse.SUPPRESS)
    parser.add_argument("--initial-sequence", type=int, default=0,
                        help="Legacy unused option; new point transport syncs with PING")
    parser.add_argument("--i2c-bus", type=int, default=1)
    parser.add_argument("--i2c-address", type=lambda s: int(s, 0), default=0x42)
    parser.add_argument("--send-path", action="store_true",
                        help="EXPERIMENTAL: send proposed JSON path packets to STM32; needs matching firmware")
    parser.add_argument("--self-test", action="store_true",
                        help="Test exporters without a touchscreen or Pygame")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return
    if args.list_devices:
        list_devices()
        return
    if args.send_path or args.port:
        parser.error("Serial/JSON transfers are disabled: this UI uses I2C")
    if not 0 <= args.initial_sequence <= 65535:
        parser.error("--initial-sequence must be between 0 and 65535")
    try:
        from evdev import InputDevice
        import pygame  # noqa: F401
    except ImportError as exc:
        raise SystemExit("Requires pygame and python3-evdev: sudo apt install python3-pygame python3-evdev") from exc
    app = App(InputDevice(args.device), args.port, args.baud, args.send_path, args.i2c,
              args.initial_sequence, args.i2c_bus, args.i2c_address)
    app.render()  # Register initial button hit boxes before handling input.
    app.run()


if __name__ == "__main__":
    main()
