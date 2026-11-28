"""Purpose: Prepare circle-replay test data and expected results for the firmware bench.
Core Logic: Generate a closed 17-knot path, timed replay frames, CRC packet, and preview.
Hardware Interface: None; the companion serial uploader transfers data but never flashes.
Run/Verify: Run with an output directory; see --help for circle size and center options.
"""

import argparse
import csv
import json
import math
from pathlib import Path
import struct
import zlib


SEGMENTS = 16
EDGE_STEPS = 15
MOVE_STEPS = 10
FRAME_MS = 20
UNITS_PER_MM = 100


def make_circle(center_x_mm, diameter_mm):
    center = (round(center_x_mm * UNITS_PER_MM), 0)
    radius = round(diameter_mm * UNITS_PER_MM / 2)
    draw_z, lift_z = 110 * UNITS_PER_MM, 115 * UNITS_PER_MM
    knots = [
        (
            round(center[0] + radius * math.cos(math.tau * i / SEGMENTS)),
            round(center[1] + radius * math.sin(math.tau * i / SEGMENTS)),
            draw_z,
        )
        for i in range(SEGMENTS)
    ]
    knots.append(knots[0])
    return center, radius, lift_z, knots


def interpolate(start, end, steps):
    # int() 向零截断，与 C 语言有符号整数除法保持一致。
    for step in range(1, steps + 1):
        yield tuple(a + int((b - a) * step / steps) for a, b in zip(start, end))


def make_replay(knots, lift_z):
    start = knots[0]
    opposite = knots[SEGMENTS // 2]
    above = (*start[:2], lift_z)
    park = (*(int((a + b) / 2) for a, b in zip(start[:2], opposite[:2])), lift_z)
    replay = [("park", park)]

    def add_move(phase, begin, end, steps=MOVE_STEPS):
        replay.extend((phase, point) for point in interpolate(begin, end, steps))

    add_move("approach", park, above)
    add_move("lower", above, start)
    for begin, end in zip(knots, knots[1:]):
        add_move("trace", begin, end, EDGE_STEPS)
    add_move("lift", knots[-1], above)
    add_move("return", above, park)
    return replay


def render(path, center, radius, knots, traced):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle

    def xy(points):
        return zip(*((x / UNITS_PER_MM, y / UNITS_PER_MM) for x, y, _ in points))

    fig, ax = plt.subplots(figsize=(6.4, 6), layout="constrained")
    ax.add_patch(Circle(tuple(v / UNITS_PER_MM for v in center), radius / UNITS_PER_MM,
                        fill=False, linestyle="--", color="#87919d", label="Target circle"))
    x, y = xy(traced)
    ax.plot(x, y, color="#146a8a", linewidth=2.2, label="Replayed pen-down path")
    x, y = xy(knots[:-1])
    ax.scatter(x, y, color="#146a8a", s=21, zorder=3, label="16 input points")
    ax.scatter(knots[0][0] / UNITS_PER_MM, knots[0][1] / UNITS_PER_MM,
               color="#c65329", s=55, zorder=4, label="Start and end")
    x_mid, y_mid = (coordinate / UNITS_PER_MM for coordinate in center)
    span = 1.3 * radius / UNITS_PER_MM
    ax.set(xlim=(x_mid - span, x_mid + span), ylim=(y_mid - span, y_mid + span),
           xlabel="X (mm)", ylabel="Y (mm)",
           title="MotionScribe circle dry run", aspect="equal")
    ax.grid(alpha=0.23)
    ax.legend(loc="upper right", fontsize=8)
    fig.savefig(path, dpi=170)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="坐标包、回放记录和预览图的输出目录")
    parser.add_argument("--diameter-mm", type=float, default=20)
    parser.add_argument("--center-x-mm", type=float, default=130)
    args = parser.parse_args()
    output = args.output
    if (not math.isfinite(args.diameter_mm) or not 0.02 <= args.diameter_mm <= 655.32
            or not math.isfinite(args.center_x_mm) or abs(args.center_x_mm) > 327.67):
        parser.error("diameter and center must fit the 0.01 mm signed-coordinate packet")
    center, radius, lift_z, knots = make_circle(args.center_x_mm, args.diameter_mm)
    if any(not -32768 <= axis <= 32767 for point in knots for axis in point):
        parser.error("circle coordinates exceed the signed-coordinate packet")
    output.mkdir(parents=True, exist_ok=True)

    replay = make_replay(knots, lift_z)
    trace = [knots[0], *(point for phase, point in replay if phase == "trace")]
    if trace[0] != trace[-1] or replay[0][1] != replay[-1][1]:
        raise RuntimeError("circle or return-to-park failed to close")

    draw_z = knots[0][2]
    payload = struct.pack("<hh", draw_z, lift_z)
    payload += b"".join(struct.pack("<hh", x, y) for x, y, _ in knots)
    (output / "circle.cdr").write_bytes(b"CDR1" + payload + struct.pack("<I", zlib.crc32(payload)))

    digest = 2166136261
    with (output / "circle_frames.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("frame", "time_ms", "phase", "x_mm", "y_mm", "z_mm"))
        for frame, (phase, point) in enumerate(replay):
            for axis in point:
                digest = ((digest ^ (axis & 0xFFFFFFFF)) * 16777619) & 0xFFFFFFFF
            writer.writerow((frame, frame * FRAME_MS, phase,
                             *(f"{axis / UNITS_PER_MM:.2f}" for axis in point)))

    report = {
        "center_mm": [axis / UNITS_PER_MM for axis in center],
        "diameter_mm": 2 * radius / UNITS_PER_MM,
        "frames": len(replay),
        "draw_frames": len(trace),
        "duration_ms": (len(replay) - 1) * FRAME_MS,
        "frame_ms": FRAME_MS,
        "checksum": f"{digest:08X}",
        "max_radial_error_mm": max(
            abs(math.hypot(x - center[0], y - center[1]) - radius) / UNITS_PER_MM
            for x, y, _ in trace
        ),
    }
    (output / "expected.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    render(output / "circle.png", center, radius, knots, trace)
    print(json.dumps(report))


if __name__ == "__main__":
    main()
