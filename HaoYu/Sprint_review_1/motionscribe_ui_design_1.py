"""MotionScribe touchscreen prototype — Material-inspired Pygame UI.

Modes:
  Handwriting: freehand finger drawing, Reset, Home/Back, Exit.
  Content Selection: Emoji, Courses, Schools, with interactive previews.
"""

import math
import pygame

pygame.init()
screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
pygame.display.set_caption("MotionScribe")
W, H = screen.get_size()
SX, SY = W / 1000.0, H / 600.0
S = min(SX, SY)
clock = pygame.time.Clock()

# Material Design-inspired color palette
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

FONT_CACHE = {}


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
    """Draw one line, automatically reducing font size if needed."""
    point_size = max(10, point_size)
    face = font(point_size, bold)
    if max_width is not None:
        while face.size(str(message))[0] > px(max_width) and point_size > 10:
            point_size -= 1
            face = font(point_size, bold)
    rendered = face.render(str(message), True, color)
    rect = rendered.get_rect()
    if center:
        rect.center = (px(x), py(y))
    else:
        rect.topleft = (px(x), py(y))
    screen.blit(rendered, rect)
    return rect


def card(bounds, fill=WHITE, border=OUTLINE, radius=22, shadow=True):
    r = box(*bounds)
    rounding = size(radius)
    if shadow:
        shadow_rect = r.move(0, size(3))
        pygame.draw.rect(screen, (232, 236, 247), shadow_rect,
                         border_radius=rounding)
    pygame.draw.rect(screen, fill, r, border_radius=rounding)
    if border is not None:
        pygame.draw.rect(screen, border, r, width=max(1, size(1)),
                         border_radius=rounding)
    return r


# Any clickable element is registered during each redraw.
hitboxes = []


def button(label, bounds, action, fill=BLUE, fg=WHITE, border=None):
    area = card(bounds, fill, border, radius=14, shadow=False)
    text(label, bounds[0] + bounds[2] / 2,
         bounds[1] + bounds[3] / 2,
         18, fg, True, max_width=bounds[2] - 16, center=True)
    hitboxes.append((area, action))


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
        button("HOME", (700, 22, 91, 48), "home", BLUE_SOFT, BLUE)
        button("BACK", (802, 22, 91, 48), "back", BLUE_SOFT, BLUE)
    button("EXIT", (904, 22, 75, 48), "exit", RED_SOFT, RED)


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


def icon_face(cx, cy, color=AMBER):
    c = (px(cx), py(cy))
    pygame.draw.circle(screen, color, c, size(31), size(4))
    for dx in (-11, 11):
        pygame.draw.circle(screen, color, (px(cx + dx), py(cy - 6)), size(3))
    pygame.draw.arc(screen, color, box(cx - 14, cy - 2, 28, 19),
                    math.pi, 2 * math.pi, size(3))


def icon_school(cx, cy, color=TEAL):
    pygame.draw.polygon(screen, color, [(px(cx - 33), py(cy - 12)),
                                       (px(cx), py(cy - 33)),
                                       (px(cx + 33), py(cy - 12))])
    for dx in (-20, 0, 20):
        pygame.draw.rect(screen, color, box(cx + dx - 5, cy - 5, 10, 32))
    pygame.draw.rect(screen, color, box(cx - 38, cy + 27, 76, 6))


def draw_face(cx, cy, mood):
    pygame.draw.circle(screen, (255, 225, 142),
                       (px(cx), py(cy)), size(79))
    pygame.draw.circle(screen, AMBER, (px(cx), py(cy)), size(79), size(3))
    if mood == "Thinking":
        pygame.draw.line(screen, INK, (px(cx - 46), py(cy - 30)),
                         (px(cx - 17), py(cy - 32)), size(5))
        pygame.draw.line(screen, INK, (px(cx + 18), py(cy - 40)),
                         (px(cx + 46), py(cy - 47)), size(5))
    elif mood == "Angry":
        pygame.draw.line(screen, INK, (px(cx - 50), py(cy - 40)),
                         (px(cx - 15), py(cy - 22)), size(5))
        pygame.draw.line(screen, INK, (px(cx + 15), py(cy - 22)),
                         (px(cx + 50), py(cy - 40)), size(5))
    for dx in (-29, 29):
        pygame.draw.circle(screen, INK, (px(cx + dx), py(cy - 13)), size(6))
    if mood == "Happy":
        points = [
            (px(cx + 39 * math.cos(t)), py(cy + 11 + 27 * math.sin(t)))
            for t in [i * math.pi / 24 for i in range(25)]
        ]
        pygame.draw.lines(screen, INK, False, points, size(5))
    elif mood == "Angry":
        pygame.draw.lines(screen, INK, False,
                          [(px(cx - 38), py(cy + 40)),
                           (px(cx), py(cy + 18)),
                           (px(cx + 38), py(cy + 40))], size(5))
    else:
        pygame.draw.ellipse(screen, INK, box(cx - 11, cy + 11, 22, 26), size(4))
        pygame.draw.circle(screen, (255, 202, 105),
                           (px(cx + 61), py(cy + 55)), size(18))
        pygame.draw.circle(screen, INK, (px(cx + 61), py(cy + 55)), size(18), size(3))


page = "home"  # home, draw, categories, options
category = "emoji"
selected = None
strokes = []  # separate strokes; each stroke is a list of pixel positions
is_drawing = False
running = True

DATA = {
    "emoji": {
        "title": "Choose an emoji", "subtitle": "Tap a feeling to generate a face.",
        "options": [("Happy", "Happy", AMBER),
                    ("Angry", "Angry", RED),
                    ("Thinking", "Thinking", PURPLE)],
    },
    "courses": {
        "title": "Choose a course", "subtitle": "Select a school to reveal its course number.",
        "options": [("Wharton", "1111", BLUE),
                    ("GSE", "2222", PURPLE),
                    ("EE", "5190", TEAL)],
    },
    "schools": {
        "title": "Choose a color", "subtitle": "Each color reveals a university name.",
        "options": [("Red", "UPENN", RED),
                    ("Yellow", "YALE", AMBER),
                    ("Blue", "MIT", BLUE)],
    },
}


def home_screen():
    text("What should we create today?", 34, 126, 40, INK, True)
    text("Choose one of the two ways to make something yours.",
         36, 188, 19, MUTED)

    card((31, 249, 455, 289), BLUE_SOFT, None)
    pygame.draw.circle(screen, WHITE, (px(100), py(316)), size(49))
    icon_pencil(100, 316)
    text("Handwriting Mode", 64, 386, 32, INK, True, max_width=390)
    text("Draw freely on the touchscreen.", 66, 436, 19, MUTED)
    text("Finger drawing  •  Reset  •  Exit", 66, 477, 16, BLUE)
    button("OPEN", (353, 474, 106, 48), "goto:draw")
    hitboxes.append((box(31, 249, 455, 214), "goto:draw"))

    card((514, 249, 455, 289), PURPLE_SOFT, None)
    pygame.draw.circle(screen, WHITE, (px(583), py(316)), size(49))
    icon_grid(583, 316)
    text("Content Selection", 550, 386, 31, INK, True, max_width=390)
    text("Make faces, courses, or school names.", 551, 436, 18, MUTED,
         max_width=395)
    text("Emoji  •  Courses  •  Schools", 551, 477, 16, PURPLE)
    button("OPEN", (836, 474, 106, 48), "goto:categories", PURPLE)
    hitboxes.append((box(514, 249, 455, 214), "goto:categories"))

    text("MOTIONSCRIBE  /  TOUCHSCREEN PROTOTYPE", 33, 561, 12, MUTED, True)


def handwriting_screen():
    text("Handwriting Mode", 32, 114, 30, INK, True)
    text("Use your finger to write or draw.", 34, 151, 16, MUTED)
    button("RESET CANVAS", (753, 111, 215, 53), "reset", BLUE)
    canvas = card((26, 186, 948, 381), WHITE, OUTLINE, 18)
    old_clip = screen.get_clip()
    screen.set_clip(canvas)
    for stroke in strokes:
        if len(stroke) == 1:
            pygame.draw.circle(screen, BLUE, stroke[0], size(3))
        elif len(stroke) > 1:
            pygame.draw.lines(screen, BLUE, False, stroke, size(5))
    screen.set_clip(old_clip)
    if not strokes:
        text("Your canvas is ready", 500, 362, 30, MUTED, True, center=True)
        text("Touch anywhere in this area to begin", 500, 406, 17,
             MUTED, center=True)
    return canvas


def categories_screen():
    text("Content Selection", 33, 120, 38, INK, True)
    text("Pick a category to create a simple drawing or label.",
         35, 177, 19, MUTED)
    cards = [
        ("Emoji", "Facial expressions", "emoji", (30, 241, 300, 263), AMBER_SOFT),
        ("Courses", "Academic course numbers", "courses", (350, 241, 300, 263), PURPLE_SOFT),
        ("Schools", "University names", "schools", (670, 241, 300, 263), TEAL_SOFT),
    ]
    for title, subtitle, kind, bounds, fill in cards:
        card(bounds, fill, None)
        center_x = bounds[0] + 73
        pygame.draw.circle(screen, WHITE, (px(center_x), py(314)), size(48))
        if kind == "emoji":
            icon_face(center_x, 314)
        elif kind == "courses":
            icon_grid(center_x, 314, PURPLE)
        else:
            icon_school(center_x, 314)
        text(title, bounds[0] + 28, 385, 29, INK, True)
        text(subtitle, bounds[0] + 28, 433, 15, MUTED,
             max_width=bounds[2] - 30)
        button("SELECT", (bounds[0] + 163, 455, 112, 43),
               "category:" + kind, BLUE)
        hitboxes.append((box(bounds[0], bounds[1], 300, 200), "category:" + kind))


def options_screen():
    data = DATA[category]
    text(data["title"], 32, 112, 37, INK, True)
    text(data["subtitle"], 34, 167, 18, MUTED)

    for i, (label, result, color) in enumerate(data["options"]):
        x = 30 + i * 320
        active = selected == i
        card((x, 222, 300, 97), BLUE_SOFT if active else WHITE,
             BLUE if active else OUTLINE, radius=17)
        pygame.draw.circle(screen, color, (px(x + 49), py(271)), size(21))
        text(label, x + 85, 252, 24, INK, True, max_width=180)
        hitboxes.append((box(x, 222, 300, 97), "pick:" + str(i)))

    card((30, 341, 940, 226), WHITE, OUTLINE, radius=22)
    if selected is None:
        text("PREVIEW", 65, 366, 13, MUTED, True)
        text("Select one of the options above", 500, 454, 25,
             MUTED, center=True)
        return

    label, result, color = data["options"][selected]
    text("LIVE PREVIEW", 345, 376, 14, MUTED, True)
    if category == "emoji":
        draw_face(198, 458, result)
        text(result, 345, 416, 43, INK, True)
        text("Expression generated on screen", 345, 488, 18, MUTED)
    elif category == "courses":
        pygame.draw.circle(screen, PURPLE_SOFT, (px(202), py(455)), size(80))
        text(result, 202, 455, 39, PURPLE, True, center=True)
        text(label, 345, 414, 39, INK, True)
        text("Course number: " + result, 345, 483, 19, MUTED)
    else:
        pygame.draw.circle(screen, (241, 245, 254),
                           (px(202), py(457)), size(79))
        icon_school(202, 455, color)
        text(result, 345, 416, 47, color, True)
        text(label + " selection → " + result, 345, 490, 18, MUTED)


def action(name):
    global page, category, selected, running, strokes, is_drawing
    is_drawing = False
    if name == "exit":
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
        selected = int(name.split(":", 1)[1])
        label, result, _ = DATA[category]["options"][selected]
        print("MotionScribe selection:", category, label, "->", result,
              flush=True)


while running:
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
                if drawing_canvas is not None and drawing_canvas.collidepoint(event.pos):
                    strokes.append([event.pos])
                    is_drawing = True
        elif event.type == pygame.MOUSEMOTION and is_drawing and page == "draw":
            if drawing_canvas is not None and drawing_canvas.collidepoint(event.pos):
                last = strokes[-1][-1]
                if (event.pos[0] - last[0]) ** 2 + (event.pos[1] - last[1]) ** 2 >= 9:
                    strokes[-1].append(event.pos)
            else:
                is_drawing = False
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            is_drawing = False
    clock.tick(30)

pygame.quit()
