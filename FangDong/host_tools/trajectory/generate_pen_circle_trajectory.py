"""Purpose: Validate measured calibration and generate five-servo pen-circle trajectory frames.
Core Logic: Check IK reachability and pulse/velocity limits before serializing trajectory data.
Hardware Interface: None; this host tool writes data and an optional C header only.
Run/Verify: Run with a calibration JSON and optional --header output; --help lists arguments.
"""

import argparse
import json
import math
from pathlib import Path


FRAME_MS = 20
DEFAULT_DIAMETER_MM = 100
DEMO_MAX_DIAMETER_MM = 6
MAX_MM_PER_S = 20
MAX_US_PER_FRAME = 2
MAX_FRAMES = 5000

TEMPLATE = {
    "shoulder_height_mm": 96,
    "upper_arm_mm": 65,
    "elbow_to_tip_mm": 100,
    "elbow_branch": -1,
    "paper_z_mm": 100,
    "circle_center_mm": [90, 0],
    "start_tip_mm": [None, None, 110],
    "start_pulses_us": [1472, 1492, 1162, 1472],
    "signed_us_per_degree": [None, None, None],
    "measured_limits_us": [[None, None], [None, None], [None, None]],
}


def numbers(values, length, name):
    if not isinstance(values, list) or len(values) != length or any(
        type(value) not in (int, float) or not math.isfinite(value) for value in values
    ):
        raise ValueError(f"{name} requires {length} measured numbers")
    return tuple(values)


class Arm:
    def __init__(self, config, bench_demo=False):
        self.height, self.upper, elbow_to_tip = numbers(
            [config["shoulder_height_mm"], config["upper_arm_mm"], config["elbow_to_tip_mm"]],
            3, "arm dimensions",
        )
        if self.height <= 0 or self.upper <= 0 or elbow_to_tip <= 0:
            raise ValueError("arm dimensions must be positive")
        self.start = numbers(config["start_tip_mm"], 3, "start_tip_mm")
        self.side = self.start[1]
        if abs(self.side) >= elbow_to_tip:
            raise ValueError("lateral offset exceeds the elbow-to-tip length")
        self.lower = math.sqrt(elbow_to_tip**2 - self.side**2)
        (self.branch,) = numbers([config["elbow_branch"]], 1, "elbow_branch")
        if self.branch not in (-1, 1):
            raise ValueError("set elbow_branch to -1 for elbow above the shoulder-to-tip line or +1 below")
        # 以实测姿态下的 S1 方向定义前向 X；保持 S4 不动，将肘部到笔尖视为虚拟刚性连杆。
        self.reference = self.inverse_angles(self.start)
        self.park = numbers(config["start_pulses_us"], 4, "start_pulses_us")
        if any(type(value) is not int for value in self.park) or (
            self.park[0] != 1472 or self.park[3] != 1472 or
            not 1432 <= self.park[1] <= 1552 or (self.park[1] - 1492) % 10 or
            not 1122 <= self.park[2] <= 1202 or (self.park[2] - 1162) % 10
        ):
            raise ValueError("start pulses must be attainable using the q/j held pose")
        self.gains = numbers(config["signed_us_per_degree"], 3, "signed_us_per_degree")
        if any(gain == 0 for gain in self.gains):
            raise ValueError("joint pulse slopes must be signed and nonzero")
        limit_field = "bench_limits_us" if bench_demo else "measured_limits_us"
        self.limits = [numbers(pair, 2, f"S{i + 1} PWM limits")
                       for i, pair in enumerate(config[limit_field])]
        if len(self.limits) != 3 or any(
            not all(type(value) is int for value in pair) or
            not 544 <= pair[0] < pair[1] <= 2400 or
            not pair[0] <= start <= pair[1]
            for pair, start in zip(self.limits, self.park)
        ):
            raise ValueError("three PWM ranges must contain the start pulses")

    def forward(self, angles):
        yaw, shoulder, bend = angles
        pitch = shoulder + bend
        r = self.upper * math.cos(shoulder) + self.lower * math.cos(pitch)
        return (r * math.cos(yaw) - self.side * math.sin(yaw),
                r * math.sin(yaw) + self.side * math.cos(yaw),
                self.height + self.upper * math.sin(shoulder) + self.lower * math.sin(pitch))

    def inverse_angles(self, target):
        x, y, z = target
        radial_squared = x * x + y * y - self.side * self.side
        if x <= 1 or radial_squared <= 1:
            raise ValueError(f"{target}: too close to or behind the base")
        r = math.sqrt(radial_squared)
        h = z - self.height
        c = (r * r + h * h - self.upper**2 - self.lower**2) / (2 * self.upper * self.lower)
        if abs(c) >= 0.995:
            where = tuple(round(value, 2) for value in target)
            raise ValueError(f"{where}: outside the model workspace or near an elbow singularity")
        yaw = math.atan2(y, x) - math.atan2(self.side, r)
        bend = self.branch * math.acos(c)
        shoulder = math.atan2(h, r) - math.atan2(
            self.lower * math.sin(bend), self.upper + self.lower * math.cos(bend)
        )
        return yaw, shoulder, bend

    def solve(self, target):
        angles = tuple(base + math.remainder(ang - base, math.tau)
                       for ang, base in zip(self.inverse_angles(target), self.reference))
        if math.dist(self.forward(angles), target) > 0.001:
            raise ValueError("inverse kinematics did not reproduce the target")
        pulses = tuple(round(start + gain * math.degrees(angle - base))
                       for start, gain, angle, base in zip(self.park, self.gains, angles, self.reference))
        for i, (pulse, (low, high)) in enumerate(zip(pulses, self.limits), 1):
            if not low <= pulse <= high:
                raise ValueError(f"S{i}: {pulse} us outside configured range {low}..{high}")
        rounded = tuple(base + math.radians((pulse - start) / gain)
                        for base, pulse, start, gain in zip(self.reference, pulses, self.park, self.gains))
        if math.dist(self.forward(rounded), target) > 0.5:
            raise ValueError("pulse resolution exceeds 0.5 mm model error")
        return pulses


def eased(t):
    return t**3 * (10 + t * (-15 + 6 * t))


def plan(arm, center, paper_z, draw, diameter_mm=DEFAULT_DIAMETER_MM):
    radius = diameter_mm / 2
    hover_z = arm.start[2]
    if hover_z - paper_z < 5:
        raise ValueError("record a start tip position at least 5 mm above the paper")
    cx, cy = center
    angle = math.atan2(arm.start[1] - cy, arm.start[0] - cx)
    height = paper_z if draw else hover_z
    above = (cx + radius * math.cos(angle), cy + radius * math.sin(angle), hover_z)
    first = (*above[:2], height)
    frames = [arm.solve(arm.start)]
    if frames[0] != arm.park[:3]:
        raise ValueError("IK branch does not reproduce the recorded start pulses")

    def add_segment(point, length):
        if not length:
            return
        def append_sample(a, b, target):
            if len(frames) >= MAX_FRAMES:
                raise ValueError("trajectory exceeds the frame budget at the configured PWM rate")
            if max(abs(x - y) for x, y in zip(frames[-1], target)) <= MAX_US_PER_FRAME:
                frames.append(target)
                return
            mid = (a + b) / 2
            if mid == a or mid == b:
                raise ValueError("cannot subdivide an abrupt pulse transition")
            append_sample(a, mid, arm.solve(point(eased(mid))))
            append_sample(mid, b, target)

        # 五次平滑曲线的峰值速度是平均速度的 1.875 倍。
        count = math.ceil(1.875 * length * 1000 / (MAX_MM_PER_S * FRAME_MS))
        for i in range(1, count + 1):
            t = i / count
            append_sample((i - 1) / count, t, arm.solve(point(eased(t))))

    def line(a, b):
        add_segment(lambda t: tuple(x + (y - x) * t for x, y in zip(a, b)), math.dist(a, b))

    # 提前检查圆周的四个极值点，确保靠近底座的一侧也在可达范围内。
    for dx, dy in ((-radius, 0), (radius, 0), (0, -radius), (0, radius)):
        arm.solve((cx + dx, cy + dy, height))

    line(arm.start, above)
    line(above, first)
    add_segment(lambda t: first if t == 1.0 else (
        cx + radius * math.cos(angle + math.tau * t),
        cy + radius * math.sin(angle + math.tau * t), height,
    ), math.tau * radius)
    line(first, above)
    line(above, arm.start)
    if frames[-1] != frames[0]:
        raise ValueError("circle does not park at the recorded start pose")
    return frames


def header_text(hover, draw, wrist_us, bench_demo=False):
    source = "constrained bench demo with nominal PWM conversion" if bench_demo else "measured calibration"
    lines = [
        "/*",
        " * Purpose: Provide generated hover and draw-circle pulse frames for the five-servo bench.",
        f" * Core Logic: Store validated 20 ms trajectory frames based on {source}.",
        " * Hardware Interface: Consumed by the five-servo bench; no direct hardware access.",
        " * Run/Verify: Generate with generate_pen_circle_trajectory.py and a calibration JSON.",
        " */",
        "#define HAVE_PEN_CIRCLE_PLAN",
        f"enum {{ PEN_CIRCLE_FRAME_MS = {FRAME_MS}, PEN_CIRCLE_WRIST_US = {wrist_us} }};",
    ]
    for name, frames in (("hover", hover), ("draw", draw)):
        lines.append(f"static const uint16_t pen_circle_{name}_frames[][3] = {{")
        lines.extend("    {" + ", ".join(map(str, frame)) + "}," for frame in frames)
        lines.append("};")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("calibration", type=Path, metavar="标定文件",
                        help="包含实测机械参数和舵机标定数据的 JSON 文件")
    parser.add_argument("--write-template", action="store_true", help="写出标定数据模板")
    parser.add_argument("--header", type=Path, help="可选：输出通过检查的 C 轨迹头文件")
    parser.add_argument("--diameter-mm", type=float, default=DEFAULT_DIAMETER_MM)
    parser.add_argument("--bench-demo", action="store_true",
                        help="使用受限的台架范围和名义 PWM 模型；直径最大 6 mm")
    args = parser.parse_args()
    if args.write_template:
        with args.calibration.open("x", encoding="utf-8") as file:
            json.dump(TEMPLATE, file, indent=2)
            file.write("\n")
        return
    if not math.isfinite(args.diameter_mm) or args.diameter_mm <= 0:
        parser.error("diameter must be a positive, finite value")
    if args.bench_demo and args.diameter_mm > DEMO_MAX_DIAMETER_MM:
        parser.error(f"bench demo diameter must be no more than {DEMO_MAX_DIAMETER_MM} mm")
    try:
        config = json.loads(args.calibration.read_text(encoding="utf-8-sig"))
        arm = Arm(config, bench_demo=args.bench_demo)
        center = numbers(config["circle_center_mm"], 2, "circle_center_mm")
        (paper_z,) = numbers([config["paper_z_mm"]], 1, "paper_z_mm")
        if paper_z < 0:
            raise ValueError("paper height must be measured upward from the tabletop")
        hover = plan(arm, center, paper_z, draw=False, diameter_mm=args.diameter_mm)
        draw = plan(arm, center, paper_z, draw=True, diameter_mm=args.diameter_mm)
    except (ValueError, KeyError, TypeError) as error:
        parser.error(str(error))
    if args.header:
        args.header.write_text(header_text(hover, draw, arm.park[3], args.bench_demo), encoding="utf-8")
    print(f"{args.diameter_mm:g} mm pen-tip circle at {center} mm, paper Z {paper_z:g} mm")
    for name, frames in (("hover", hover), ("draw", draw)):
        limits = [(min(axis), max(axis)) for axis in zip(*frames)]
        print(f"{name}: {(len(frames) - 1) * FRAME_MS / 1000:.2f} s; S1–S3 {limits} us")


if __name__ == "__main__":
    main()
