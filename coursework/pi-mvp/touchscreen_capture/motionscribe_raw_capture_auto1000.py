#!/usr/bin/env python3
"""MotionScribe: record unsimplified Linux evdev touch reports and export C/CSV.

Input comes from the kernel's touchscreen event device, not Pygame's
frame-limited mouse-motion stream. UI refresh is independent of capture.
Only the primary contact (multitouch slot 0) is recorded. No RDP,
interpolation, smoothing, or artificial point decimation is performed.
"""
import argparse
import csv
import subprocess
import sys
import select
from pathlib import Path

try:
    from evdev import InputDevice, list_devices, ecodes
except ImportError as exc:
    raise SystemExit('Install evdev: sudo apt install python3-evdev') from exc


def touch_capabilities(dev):
    codes = dev.capabilities().get(ecodes.EV_ABS, [])
    return {c if isinstance(c, int) else c[0] for c in codes}


def list_touch_devices():
    print('Candidate touchscreen devices:')
    found = 0
    for path in list_devices():
        dev = InputDevice(path)
        codes = touch_capabilities(dev)
        if (ecodes.ABS_MT_POSITION_X in codes and ecodes.ABS_MT_POSITION_Y in codes) or (
                ecodes.ABS_X in codes and ecodes.ABS_Y in codes):
            mode = 'MT' if ecodes.ABS_MT_POSITION_X in codes else 'ST'
            print(f'  {dev.path}: {dev.name} [{mode}]')
            found += 1
        dev.close()
    if not found:
        print('  None found. Check touch input and /dev/input/event* permissions.')


def pick_device(explicit):
    if explicit:
        dev = InputDevice(explicit)
        return dev
    candidates = []
    for path in list_devices():
        dev = InputDevice(path)
        codes = touch_capabilities(dev)
        if (ecodes.ABS_MT_POSITION_X in codes and ecodes.ABS_MT_POSITION_Y in codes) or (
                ecodes.ABS_X in codes and ecodes.ABS_Y in codes):
            candidates.append(dev)
        else:
            dev.close()
    if len(candidates) != 1:
        for dev in candidates:
            dev.close()
        raise SystemExit('Select a device explicitly with --device /dev/input/eventN. Use --list-devices.')
    return candidates[0]


class RawTouchReader:
    """Commit one primary-contact position per SYN_REPORT containing XY changes."""
    def __init__(self, device):
        self.device = device
        codes = touch_capabilities(device)
        self.mt = ecodes.ABS_MT_POSITION_X in codes
        self.xcode = ecodes.ABS_MT_POSITION_X if self.mt else ecodes.ABS_X
        self.ycode = ecodes.ABS_MT_POSITION_Y if self.mt else ecodes.ABS_Y
        xi = device.absinfo(self.xcode)
        yi = device.absinfo(self.ycode)
        self.xmin, self.xmax = xi.min, xi.max
        self.ymin, self.ymax = yi.min, yi.max
        self.slot = 0
        self.touching = False
        self.x = self.y = None
        self.dirty = False
        self.start = False
        self.end = False
        self.strokes = []
        self.active = None
        self.has_tracking = ecodes.ABS_MT_TRACKING_ID in codes
        self.syn_dropped = False

    def reset(self):
        self.strokes.clear()
        self.active = None
        self.touching = False
        self.x = self.y = None
        self.dirty = self.start = self.end = False

    def feed(self, event):
        """Return committed (timestamp_us, raw_x, raw_y, stroke_index), or None."""
        if event.type == ecodes.EV_SYN and event.code == ecodes.SYN_DROPPED:
            # Coordinates after input-ring overflow are no longer reliable.
            self.syn_dropped = True
            self.active = None
            self.touching = False
            self.dirty = self.start = self.end = False
            print('[WARNING] SYN_DROPPED: kernel event overflow, incomplete capture. Redraw.')
            return None
        if self.syn_dropped:
            if event.type == ecodes.EV_SYN and event.code == ecodes.SYN_REPORT:
                self.syn_dropped = False
            return None
        if event.type == ecodes.EV_ABS:
            if self.mt and event.code == ecodes.ABS_MT_SLOT:
                self.slot = event.value
            elif self.mt and self.slot != 0:
                return None
            elif self.mt and event.code == ecodes.ABS_MT_TRACKING_ID:
                if event.value < 0:
                    self.end = True
                    self.touching = False
                else:
                    self.start = True
                    self.touching = True
                    self.x = self.y = None
            elif event.code == self.xcode:
                self.x = event.value
                self.dirty = True
            elif event.code == self.ycode:
                self.y = event.value
                self.dirty = True
        elif event.type == ecodes.EV_KEY and event.code == ecodes.BTN_TOUCH:
            if not self.mt or not self.has_tracking:
                if event.value == 1:
                    self.start = True
                    self.touching = True
                elif event.value == 0:
                    self.end = True
                    self.touching = False
        elif event.type == ecodes.EV_SYN and event.code == ecodes.SYN_REPORT:
            # SYN_REPORT timestamps belong to the kernel input event stream.
            t_us = event.sec * 1000000 + event.usec
            point = None
            if self.start:
                self.active = []
                self.strokes.append(self.active)
            if self.touching and self.dirty and self.x is not None and self.y is not None:
                if self.active is None:
                    self.active = []
                    self.strokes.append(self.active)
                stroke_index = len(self.strokes) - 1
                point = (t_us, self.x, self.y, stroke_index)
                self.active.append(point)
            if self.end:
                self.active = None
            self.dirty = self.start = self.end = False
            return point
        return None

    def as_pixels(self, x, y, width, height):
        if self.xmax == self.xmin or self.ymax == self.ymin:
            raise RuntimeError('Invalid ABS axis range')
        px = round((x - self.xmin) * (width - 1) / (self.xmax - self.xmin))
        py = round((y - self.ymin) * (height - 1) / (self.ymax - self.ymin))
        return max(0, min(width - 1, px)), max(0, min(height - 1, py))


def write_capture(reader, canvas, folder, screen_size):
    # Convert full-screen raw coordinates to the canvas, dropping header/button touches.
    valid = []
    for stroke in reader.strokes:
        inside = []
        for t_us, raw_x, raw_y, orig_sid in stroke:
            sx, sy = reader.as_pixels(raw_x, raw_y, *screen_size)
            if canvas.collidepoint(sx, sy):
                inside.append((t_us, raw_x, raw_y, orig_sid))
            elif inside:
                valid.append(inside)
                inside = []
        if inside:
            valid.append(inside)
    if not valid:
        print('[CAPTURE] No points. Draw on the screen first.')
        return 'Nothing to save.'
    folder.mkdir(parents=True, exist_ok=True)
    index = 1
    while (folder / f'raw_drawing_{index:03d}.c').exists() or (folder / f'raw_drawing_{index:03d}.csv').exists():
        index += 1
    c_path = folder / f'raw_drawing_{index:03d}.c'
    csv_path = folder / f'raw_drawing_{index:03d}.csv'
    all_rows = []
    first_t = valid[0][0][0]
    for stroke_id, stroke in enumerate(valid):
        for timestamp_us, raw_x, raw_y, _ in stroke:
            sx, sy = reader.as_pixels(raw_x, raw_y, *screen_size)
            px, py = sx - canvas.x, sy - canvas.y
            all_rows.append((px, py, stroke_id, raw_x, raw_y, timestamp_us - first_t))
    # CSV is lossless with respect to observed primary-contact samples (integer raw axes, microsecond timestamps).
    with csv_path.open('w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(['x_px', 'y_px', 'stroke_id', 'raw_x', 'raw_y', 'time_us'])
        writer.writerows(all_rows)
    lines = [
        '#include <stdint.h>', '#include <stddef.h>', '',
        '/* Unfiltered evdev touch reports (primary contact only). */',
        '/* x/y are mapped to the white canvas in pixels; raw_x/raw_y are controller axis values. */',
        '/* time_us is elapsed kernel event time since the first retained sample. */',
        f'#define CAPTURE_CANVAS_WIDTH {canvas.width}',
        f'#define CAPTURE_CANVAS_HEIGHT {canvas.height}',
        f'#define RAW_TOUCH_X_MIN {reader.xmin}',
        f'#define RAW_TOUCH_X_MAX {reader.xmax}',
        f'#define RAW_TOUCH_Y_MIN {reader.ymin}',
        f'#define RAW_TOUCH_Y_MAX {reader.ymax}',
        '',
        'typedef struct { uint16_t x; uint16_t y; uint16_t stroke_id; } TouchPoint;',
        'typedef struct { int32_t raw_x; int32_t raw_y; uint64_t time_us; uint16_t stroke_id; } RawTouchSample;',
        '',
        '/* Compatibility with earlier MotionScribe C-file visualizer / RDP input */',
        'const TouchPoint drawing_points[] = {',
    ]
    for px, py, sid, raw_x, raw_y, t_us in all_rows:
        lines.append(f'    {{{px}, {py}, {sid}}},')
    lines += ['};', '', 'const RawTouchSample raw_touch_samples[] = {']
    for px, py, sid, raw_x, raw_y, t_us in all_rows:
        lines.append(f'    {{{raw_x}, {raw_y}, {t_us}ULL, {sid}}},')
    lines += [
        '};', '',
        'const size_t drawing_point_count = sizeof(drawing_points) / sizeof(drawing_points[0]);',
        'const size_t raw_touch_sample_count = sizeof(raw_touch_samples) / sizeof(raw_touch_samples[0]);',
        f'const size_t drawing_stroke_count = {len(valid)};', '',
    ]
    c_path.write_text('\n'.join(lines), encoding='utf-8')
    duration = (all_rows[-1][-1] - all_rows[0][-1]) / 1000000
    n = len(all_rows)
    print(f'[CAPTURE] {c_path.name} | {n} observed points, {len(valid)} strokes | {duration:.3f}s span')
    print(f'[CAPTURE] CSV: {csv_path}', flush=True)

    # Automatically create exactly 1000 interpolated points for each saved drawing.
    # The original raw C/CSV files remain unchanged.
    resampler = Path(__file__).resolve().with_name('resample_1000.py')
    if not resampler.is_file():
        msg = f'RAW SAVED; resample_1000.py not found in {resampler.parent}'
        print(f'[RESAMPLE] {msg}', flush=True)
        return msg
    command = [
        sys.executable, str(resampler), str(csv_path),
        '--points', '1000',
        '--canvas-width', str(canvas.width),
        '--canvas-height', str(canvas.height),
    ]
    try:
        result = subprocess.run(command, capture_output=True, text=True, check=True)
    except subprocess.CalledProcessError as exc:
        msg = f'RAW SAVED; resampling failed (exit {exc.returncode})'
        print(f'[RESAMPLE] {msg}', flush=True)
        if exc.stdout:
            print(exc.stdout, end='', flush=True)
        if exc.stderr:
            print(exc.stderr, end='', flush=True)
        return msg
    except OSError as exc:
        msg = 'RAW SAVED; unable to launch resampling'
        print(f'[RESAMPLE] {msg}: {exc}', flush=True)
        return msg
    if result.stdout:
        print(result.stdout, end='', flush=True)
    if result.stderr:
        print(result.stderr, end='', flush=True)
    msg = f'Saved {n} raw + 1000 interpolated points ({len(valid)} strokes)'
    print(f'[RESAMPLE] {msg}', flush=True)
    return msg


def main():
    parser = argparse.ArgumentParser(description='Raw Linux evdev touchscreen capture with Pygame UI')
    parser.add_argument('--list-devices', action='store_true')
    parser.add_argument('--device', help='Touchscreen evdev path, e.g. /dev/input/event4')
    
    args = parser.parse_args()
    if args.list_devices:
        list_touch_devices()
        return
    reader = RawTouchReader(pick_device(args.device))
    import pygame
    pygame.init()
    screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
    pygame.display.set_caption('MotionScribe Raw Touch Capture')
    w, h = screen.get_size()
    header = max(85, h // 7)
    margin = max(10, w // 90)
    canvas = pygame.Rect(margin, header + margin, w - 2 * margin, h - header - 2 * margin)
    page = pygame.Surface(canvas.size)
    page.fill((255, 255, 255))
    font = pygame.font.Font(None, max(26, h // 21))
    title_font = pygame.font.Font(None, max(34, h // 15))
    buttons = {}
    bx = w - margin
    btn_w = max(105, min(150, w // 7))
    btn_h = max(48, header - 2 * margin)
    for name in ('EXIT', 'RESET', 'SAVE C'):
        bx -= btn_w
        buttons[name] = pygame.Rect(bx, (header - btn_h) // 2, btn_w, btn_h)
        bx -= margin
    folder = Path.home() / 'raspberry_test' / 'captures'
    status = f'RAW EVDEV: {reader.device.path} | draw, then SAVE C'
    active_point = None
    running = True
    clock = pygame.time.Clock()

    def ui():
        screen.fill((243, 246, 251))
        pygame.draw.rect(screen, (28, 47, 81), (0, 0, w, header))
        screen.blit(title_font.render('Raw Touch Capture', True, (255, 255, 255)), (margin + 3, header // 3))
        for name, col in [('SAVE C', (21, 133, 102)), ('RESET', (45, 105, 210)), ('EXIT', (194, 58, 65))]:
            pygame.draw.rect(screen, col, buttons[name], border_radius=10)
            txt = font.render(name, True, (255, 255, 255))
            screen.blit(txt, txt.get_rect(center=buttons[name].center))
        screen.blit(page, canvas.topleft)
        pygame.draw.rect(screen, (183, 198, 215), canvas, 2)
        msg = font.render(status[:95], True, (33, 53, 77))
        screen.blit(msg, (canvas.x + 8, canvas.y + 10))
        pygame.display.flip()

    print(f'[EVDEV] Device: {reader.device.name} ({reader.device.path})', flush=True)
    print(f'[EVDEV] Axis ranges: X={reader.xmin}..{reader.xmax}; Y={reader.ymin}..{reader.ymax}', flush=True)
    print('[EVDEV] Sampling: every primary-contact coordinate report, no decimation.', flush=True)
    while running:
        # Mouse events are used ONLY for UI buttons; capture uses kernel evdev below.
        for event in pygame.event.get():
            if event.type == pygame.QUIT or (event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE):
                running = False
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                if buttons['EXIT'].collidepoint(event.pos):
                    running = False
                elif buttons['RESET'].collidepoint(event.pos):
                    reader.reset()
                    active_point = None
                    page.fill((255, 255, 255))
                    status = 'Canvas cleared. All prior samples discarded.'
                elif buttons['SAVE C'].collidepoint(event.pos):
                    status = write_capture(reader, canvas, folder, (w, h))
        # Drain ALL pending device events before drawing a frame.
        while True:
            ready, _, _ = select.select([reader.device], [], [], 0)
            if not ready:
                break
            try:
                events = reader.device.read()
            except BlockingIOError:
                break
            for event in events:
                point = reader.feed(event)
                if point is None:
                    continue
                timestamp_us, raw_x, raw_y, sid = point
                sx, sy = reader.as_pixels(raw_x, raw_y, w, h)
                px, py = sx - canvas.x, sy - canvas.y
                # Only render points that are inside canvas; raw samples are retained unmodified.
                if 0 <= px < canvas.width and 0 <= py < canvas.height:
                    if active_point is not None and active_point[0] == sid:
                        pygame.draw.line(page, (45, 105, 210), active_point[1], (px, py), 3)
                    else:
                        pygame.draw.circle(page, (45, 105, 210), (px, py), 3)
                    active_point = (sid, (px, py))
        ui()
        clock.tick(60)  # Display refresh only; NOT the input sampling rate.
    reader.device.close()
    pygame.quit()


if __name__ == '__main__':
    main()
