"""MotionScribe touchscreen UI v2 — Raspberry Pi 4 / Pygame.

Material-inspired layout with handwriting and content-selection modes.
PAUSE/RESUME pauses UI input and sends newline-delimited JSON to the STM32:
    {"cmd":"PAUSE"}\n    {"cmd":"RESUME"}\n
IMPORTANT: Real arm stopping requires matching STM32 firmware and a working
serial connection. Only an STM32 acknowledgement confirms robot-side pause.
Expected acknowledgements (one JSON object per line):
    {"ack":"PAUSE"}  or  {"status":"PAUSED"}
    {"ack":"RESUME"} or  {"status":"RUNNING"}

The content buttons preview shapes/names only; they do not start arm motion.
Launch on the Raspberry Pi desktop:
    python3 touch_test.py
    python3 touch_test.py --port /dev/ttyACM0 --baud 115200
"""

import argparse
import json
import math
import pygame

try:
    import serial
except ImportError:
    serial = None

parser = argparse.ArgumentParser(description="MotionScribe Touchscreen")
parser.add_argument("--port", default="/dev/ttyACM0",
                    help="STM32 USB serial port (default: /dev/ttyACM0)")
parser.add_argument("--baud", type=int, default=115200,
                    help="STM32 serial baud rate (default: 115200)")
args, _ = parser.parse_known_args()

pygame.init()
screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
pygame.display.set_caption("MotionScribe")
W, H = screen.get_size()
SX, SY = W / 1000.0, H / 600.0
S = min(SX, SY)
clock = pygame.time.Clock()

# Material Design-inspired colors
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

FONT_CACHE = {}
hitboxes = []


def px(value):
    return round(value * SX)


def py(value):
    return round(value * SY)


def size(value):
    return max(1, round(value * S))


def box(x, y, width, height):
    return pygame.Rect(px(x), py(y), px(width), py(height))


def font(point_size, bold=False):
    key = (size(point_size), bold)
    if key not in FONT_CACHE:
        FONT_CACHE[key] = pygame.font.SysFont("dejavusans", key[0], bold=bold)
    return FONT_CACHE[key]


def text(message, x, y, point_size=20, color=INK, bold=False,
         max_width=None, center=False):
    face = font(point_size, bold)
    if max_width is not None:
        while face.size(str(message))[0] > px(max_width) and point_size > 11:
            point_size -= 1
            face = font(point_size, bold)
    rendered = face.render(str(message), True, color)
    area = rendered.get_rect()
    if center:
        area.center = (px(x), py(y))
    else:
        area.topleft = (px(x), py(y))
    screen.blit(rendered, area)
    return area


def multicolor_text(word, center_x, center_y, point_size, parts):
    """Show only the requested name, using university colors."""
    face = font(point_size, True)
    surfaces = [face.render(part, True, color) for part, color in parts]
    width = sum(surface.get_width() for surface in surfaces)
    x = px(center_x) - width // 2
    y = py(center_y) - max(surface.get_height() for surface in surfaces) // 2
    for surface in surfaces:
        screen.blit(surface, (x, y))
        x += surface.get_width()


def card(bounds, fill=WHITE, border=OUTLINE, radius=22, shadow=True):
    area = box(*bounds)
    corner = size(radius)
    if shadow:
        pygame.draw.rect(screen, (232, 236, 247), area.move(0, size(3)),
                         border_radius=corner)
    pygame.draw.rect(screen, fill, area, border_radius=corner)
    if border is not None:
        pygame.draw.rect(screen, border, area, max(1, size(1)),
                         border_radius=corner)
    return area


def button(label, bounds, action, fill=BLUE, fg=WHITE):
    area = card(bounds, fill, None, radius=14, shadow=False)
    text(label, bounds[0] + bounds[2] / 2,
         bounds[1] + bounds[3] / 2, 18, fg, True,
         max_width=bounds[2] - 14, center=True)
    hitboxes.append((area, action))


class ArmLink:
    """Nonblocking, best-effort serial interface; requires STM32-side support."""

    def __init__(self, port, baud):
        self.port = port
        self.baud = baud
        self.connection = None
        self.last_attempt = -5000
        self.rx_buffer = bytearray()
        self.pending = None
        self.pending_at = 0
        self.confirmed = None
        self.note = "NO STM32 LINK"
        if serial is None:
            self.note = "PYSERIAL NOT INSTALLED"

    def connect(self):
        now = pygame.time.get_ticks()
        if self.connection is not None or serial is None:
            return
        if now - self.last_attempt < 3000:
            return
        self.last_attempt = now
        try:
            self.connection = serial.Serial(self.port, self.baud,
                                            timeout=0, write_timeout=0.15)
            self.rx_buffer.clear()
            self.confirmed = None
            self.note = "STM32 SERIAL OPEN"
        except (OSError, serial.SerialException) as exc:
            self.note = "NO STM32 LINK"
            print("STM32 serial unavailable:", exc)

    def disconnect(self):
        if self.connection is not None:
            try:
                self.connection.close()
            except OSError:
                pass
        self.connection = None
        self.confirmed = None
        self.pending = None
        self.note = "NO STM32 LINK"

    def send(self, command):
        if self.connection is None:
            self.note = "OFFLINE: ARM NOT CONTROLLED"
            return False
        payload = (json.dumps({"cmd": command}, separators=(",", ":")) + "\n").encode()
        try:
            count = self.connection.write(payload)
            if count != len(payload):
                self.note = "SERIAL SEND INCOMPLETE"
                return False
            self.pending = command
            self.pending_at = pygame.time.get_ticks()
            self.confirmed = None
            self.note = command + " SENT - WAITING FOR ACK"
            return True
        except (OSError, serial.SerialException) as exc:
            print("STM32 serial send error:", exc)
            self.disconnect()
            return False

    def update(self):
        self.connect()
        if self.connection is None:
            return
        try:
            available = self.connection.in_waiting
            if available:
                self.rx_buffer.extend(self.connection.read(min(available, 2048)))
            if len(self.rx_buffer) > 8192:
                self.rx_buffer.clear()
            while b"\n" in self.rx_buffer:
                raw, _, rest = self.rx_buffer.partition(b"\n")
                self.rx_buffer = bytearray(rest)
                try:
                    message = json.loads(raw.decode("utf-8"))
                except (UnicodeDecodeError, json.JSONDecodeError):
                    continue
                if not isinstance(message, dict):
                    continue
                ack = str(message.get("ack", "")).upper()
                status = str(message.get("status", "")).upper()
                if self.pending == "PAUSE" and (ack == "PAUSE" or status == "PAUSED"):
                    self.confirmed = "PAUSED"
                    self.pending = None
                    self.note = "STM32 PAUSE CONFIRMED"
                elif self.pending == "RESUME" and (ack == "RESUME" or status == "RUNNING"):
                    self.confirmed = "RUNNING"
                    self.pending = None
                    self.note = "STM32 RESUME CONFIRMED"
        except (OSError, serial.SerialException) as exc:
            print("STM32 serial read error:", exc)
            self.disconnect()
            return
        if self.pending and pygame.time.get_ticks() - self.pending_at > 2500:
            self.note = self.pending + " UNCONFIRMED - CHECK STM32"


link = ArmLink(args.port, args.baud)


def logo():
    pygame.draw.circle(screen, BLUE, (px(60), py(46)), size(27))
    pygame.draw.line(screen, WHITE, (px(49), py(55)),
                     (px(70), py(34)), size(5))
    pygame.draw.circle(screen, WHITE, (px(47), py(57)), size(4))
    text("MotionScribe", 101, 19, 30, INK, True)
    text("INTERACTIVE ROBOTIC ART", 103, 59, 12, MUTED, True)


def header():
    pygame.draw.rect(screen, WHITE, box(0, 0, 1000, 91))
    pygame.draw.line(screen, OUTLINE, (0, py(90)), (W, py(90)), size(1))
    logo()
    if page != "home":
        button("RESUME" if paused else "PAUSE", (559, 22, 129, 48), "pause",
               TEAL if paused else AMBER_SOFT, WHITE if paused else AMBER)
        button("HOME", (700, 22, 91, 48), "home", BLUE_SOFT, BLUE)
        button("BACK", (802, 22, 91, 48), "back", BLUE_SOFT, BLUE)
    button("EXIT", (904, 22, 75, 48), "exit", RED_SOFT, RED)


def status_line():
    if page == "home":
        return
    label = link.note
    color = TEAL if link.confirmed in ("PAUSED", "RUNNING") else MUTED
    if paused and link.confirmed != "PAUSED":
        color = RED
    text(label, 31, 578, 12, color, True, max_width=940)


def icon_pencil(cx, cy, color=BLUE):
    pygame.draw.line(screen, color, (px(cx - 25), py(cy + 26)),
                     (px(cx + 21), py(cy - 20)), size(9))
    pygame.draw.circle(screen, color, (px(cx + 23), py(cy - 23)), size(5))
    pygame.draw.line(screen, color, (px(cx - 31), py(cy + 33)),
                     (px(cx - 22), py(cy + 24)), size(4))


def icon_grid(cx, cy, color=PURPLE):
    for dx in (-21, 10):
        for dy in (-21, 10):
            pygame.draw.rect(screen, color, box(cx + dx, cy + dy, 23, 23),
                             width=size(4), border_radius=size(5))


def icon_face(cx, cy):
    pygame.draw.circle(screen, AMBER, (px(cx), py(cy)), size(31), size(4))
    pygame.draw.circle(screen, AMBER, (px(cx - 11), py(cy - 6)), size(3))
    pygame.draw.circle(screen, AMBER, (px(cx + 11), py(cy - 6)), size(3))
    pygame.draw.arc(screen, AMBER, box(cx - 14, cy - 2, 28, 19),
                    math.pi, 2 * math.pi, size(3))


def icon_university(cx, cy, color=TEAL):
    pygame.draw.polygon(screen, color, [(px(cx - 33), py(cy - 12)),
                                       (px(cx), py(cy - 33)),
                                       (px(cx + 33), py(cy - 12))])
    for dx in (-20, 0, 20):
        pygame.draw.rect(screen, color, box(cx + dx - 5, cy - 5, 10, 32))
    pygame.draw.rect(screen, color, box(cx - 38, cy + 27, 76, 6))


def draw_simple_emoji(cx, cy, mood):
    """One clean, pen-friendly facial expression; no label or description."""
    pygame.draw.circle(screen, INK, (px(cx), py(cy)), size(83), size(5))
    left_eye = (px(cx - 29), py(cy - 17))
    right_eye = (px(cx + 29), py(cy - 17))
    pygame.draw.circle(screen, INK, left_eye, size(5))
    pygame.draw.circle(screen, INK, right_eye, size(5))
    if mood == "happy":
        points = [(px(cx + 42 * math.cos(t)),
                   py(cy + 7 + 29 * math.sin(t)))
                  for t in (i * math.pi / 32 for i in range(33))]
        pygame.draw.lines(screen, INK, False, points, size(5))
    elif mood == "angry":
        pygame.draw.line(screen, INK, (px(cx - 48), py(cy - 41)),
                         (px(cx - 15), py(cy - 26)), size(5))
        pygame.draw.line(screen, INK, (px(cx + 15), py(cy - 26)),
                         (px(cx + 48), py(cy - 41)), size(5))
        points = [(px(cx + 40 * math.cos(t)),
                   py(cy + 60 - 27 * math.sin(t)))
                  for t in (i * math.pi / 32 for i in range(33))]
        pygame.draw.lines(screen, INK, False, points, size(5))
    else:  # thinking: raised eyebrow and small circular mouth; no hand/text
        pygame.draw.line(screen, INK, (px(cx + 16), py(cy - 47)),
                         (px(cx + 48), py(cy - 57)), size(4))
        pygame.draw.circle(screen, INK, (px(cx + 9), py(cy + 35)),
                           size(13), size(4))


page = "home"  # home / draw / categories / options
category = "emoji"
selected = None
strokes = []
is_drawing = False
paused = False
running = True

DATA = {
    "emoji": {
        "title": "Emoji",
        "options": [
            ("Happy", "happy", AMBER),
            ("Angry", "angry", RED),
            ("Thinking", "thinking", PURPLE),
        ],
    },
    "courses": {
        "title": "Courses",
        "options": [
            ("Nanotechnology", "ESE 5360", PURPLE),
            ("Hardware", "ESE 5190", BLUE),
            ("Robot", "MEAM 6200", TEAL),
        ],
    },
    "university": {
        "title": "University",
        "options": [
            ("Blue & Red", "UPenn", BLUE),
            ("Dark Blue", "Yale", DEEP_BLUE),
            ("Red & Silver", "MIT", RED),
        ],
    },
}


def home_screen():
    text("What should we create today?", 34, 126, 40, INK, True)
    text("Choose a mode to begin.", 36, 188, 19, MUTED)
    card((31, 249, 455, 289), BLUE_SOFT, None)
    pygame.draw.circle(screen, WHITE, (px(100), py(316)), size(49))
    icon_pencil(100, 316)
    text("Handwriting Mode", 64, 386, 32, INK, True, max_width=390)
    text("Write directly on the touchscreen", 66, 438, 18, MUTED)
    button("OPEN", (353, 474, 106, 48), "goto:draw")
    hitboxes.append((box(31, 249, 455, 214), "goto:draw"))

    card((514, 249, 455, 289), PURPLE_SOFT, None)
    pygame.draw.circle(screen, WHITE, (px(583), py(316)), size(49))
    icon_grid(583, 316)
    text("Content Selection", 550, 386, 31, INK, True, max_width=390)
    text("Emoji, Courses, and University", 551, 438, 18, MUTED)
    button("OPEN", (836, 474, 106, 48), "goto:categories", PURPLE)
    hitboxes.append((box(514, 249, 455, 214), "goto:categories"))


def handwriting_screen():
    text("Handwriting Mode", 32, 114, 30, INK, True)
    text("Draw with your finger", 34, 154, 17, MUTED)
    button("RESET CANVAS", (753, 111, 215, 53), "reset")
    canvas = card((26, 186, 948, 374), WHITE, OUTLINE, 18)
    old_clip = screen.get_clip()
    screen.set_clip(canvas)
    for stroke in strokes:
        if len(stroke) == 1:
            pygame.draw.circle(screen, BLUE, stroke[0], size(3))
        elif len(stroke) > 1:
            pygame.draw.lines(screen, BLUE, False, stroke, size(5))
    screen.set_clip(old_clip)
    if not strokes:
        text("Touch to draw", 500, 371, 30, MUTED, True, center=True)
    if paused:
        overlay = pygame.Surface((canvas.width, canvas.height), pygame.SRCALPHA)
        overlay.fill((255, 255, 255, 175))
        screen.blit(overlay, canvas.topleft)
        text("PAUSED", 500, 378, 42, RED, True, center=True)
    return canvas


def categories_screen():
    text("Content Selection", 33, 120, 38, INK, True)
    text("Choose a category", 35, 177, 19, MUTED)
    cards = [
        ("Emoji", "emoji", (30, 241, 300, 263), AMBER_SOFT),
        ("Courses", "courses", (350, 241, 300, 263), PURPLE_SOFT),
        ("University", "university", (670, 241, 300, 263), TEAL_SOFT),
    ]
    for title, kind, bounds, fill in cards:
        card(bounds, fill, None)
        center_x = bounds[0] + 73
        pygame.draw.circle(screen, WHITE, (px(center_x), py(314)), size(48))
        if kind == "emoji":
            icon_face(center_x, 314)
        elif kind == "courses":
            icon_grid(center_x, 314)
        else:
            icon_university(center_x, 314)
        text(title, bounds[0] + 28, 390, 29, INK, True,
             max_width=bounds[2] - 40)
        button("SELECT", (bounds[0] + 163, 455, 112, 43),
               "category:" + kind)
        hitboxes.append((box(bounds[0], bounds[1], 300, 200),
                         "category:" + kind))


def options_screen():
    data = DATA[category]
    text(data["title"], 32, 112, 37, INK, True)
    text("Choose one option", 34, 167, 18, MUTED)

    for i, (label, result, color) in enumerate(data["options"]):
        x = 30 + i * 320
        active = selected == i
        card((x, 222, 300, 97), BLUE_SOFT if active else WHITE,
             BLUE if active else OUTLINE, radius=17)
        pygame.draw.circle(screen, color, (px(x + 46), py(271)), size(19))
        if category == "university" and i in (0, 2):
            pygame.draw.circle(screen, RED if i == 0 else SILVER,
                               (px(x + 57), py(282)), size(11))
        text(label, x + 82, 250, 24, INK, True, max_width=200)
        hitboxes.append((box(x, 222, 300, 97), "pick:" + str(i)))

    card((30, 341, 940, 219), WHITE, OUTLINE, radius=22)
    if selected is None:
        return
    _, result, color = data["options"][selected]
    # Result area deliberately contains ONLY the face, course number, or name.
    if category == "emoji":
        draw_simple_emoji(500, 452, result)
    elif category == "courses":
        text(result, 500, 452, 63, INK, True, max_width=810, center=True)
    elif selected == 0:
        multicolor_text(result, 500, 452, 73,
                        [("UP", BLUE), ("enn", RED)])
    elif selected == 1:
        text(result, 500, 452, 73, DEEP_BLUE, True, center=True)
    else:
        multicolor_text(result, 500, 452, 73,
                        [("M", RED), ("IT", SILVER)])


def action(name):
    global page, category, selected, running, strokes, is_drawing, paused
    is_drawing = False
    if name == "pause":
        paused = not paused
        command = "PAUSE" if paused else "RESUME"
        ok = link.send(command)
        if not ok:
            print("Local UI state changed, but STM32 did NOT receive", command)
    elif name == "exit":
        # Best-effort pause request before closing; not an emergency stop.
        if not paused:
            link.send("PAUSE")
        running = False
    elif name == "home":
        page = "home"
    elif name == "back":
        page = "categories" if page == "options" else "home"
        selected = None
    elif name == "reset":
        strokes = []
    elif name.startswith("goto:"):
        page = name.split(":", 1)[1]
    elif name.startswith("category:"):
        category = name.split(":", 1)[1]
        page = "options"
        selected = None
    elif name.startswith("pick:"):
        if paused:
            return
        selected = int(name.split(":", 1)[1])
        label, result, _ = DATA[category]["options"][selected]
        print("MotionScribe preview:", category, label, "->", result,
              flush=True)


try:
    while running:
        link.update()
        hitboxes.clear()
        screen.fill(BG)
        header()
        drawing_canvas = None
        if page == "home":
            home_screen()
        elif page == "draw":
            drawing_canvas = handwriting_screen()
        elif page == "categories":
            categories_screen()
        elif page == "options":
            options_screen()
        status_line()
        pygame.display.flip()

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                running = False
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                for area, name in reversed(hitboxes):
                    if area.collidepoint(event.pos):
                        action(name)
                        break
                else:
                    if (page == "draw" and not paused and
                            drawing_canvas is not None and
                            drawing_canvas.collidepoint(event.pos)):
                        strokes.append([event.pos])
                        is_drawing = True
            elif event.type == pygame.MOUSEMOTION and is_drawing and page == "draw":
                if paused:
                    is_drawing = False
                elif (drawing_canvas is not None and
                      drawing_canvas.collidepoint(event.pos)):
                    last = strokes[-1][-1]
                    if ((event.pos[0] - last[0]) ** 2 +
                            (event.pos[1] - last[1]) ** 2 >= 9):
                        strokes[-1].append(event.pos)
                else:
                    is_drawing = False
            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                is_drawing = False
        clock.tick(30)
finally:
    link.disconnect()
    pygame.quit()
