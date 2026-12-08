#!/usr/bin/env python3
"""MotionScribe: resample captured canvas paths to exactly N points.

Uses centripetal Catmull-Rom interpolation (for >=3 distinct points) and
arc-length resampling independently for each stroke. No external packages.
Original raw input remains unchanged; generated points are interpolated.
"""
import argparse
import csv
import math
from pathlib import Path
from collections import OrderedDict


def lerp(a, b, t):
    return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def unique_neighbors(points):
    out = []
    for p in points:
        if not out or distance(out[-1], p) > 1e-9:
            out.append(p)
    return out


def catmull_rom_segment(p0, p1, p2, p3, steps=24, alpha=0.5):
    # Parameterize by chord length. Endpoints are duplicated if needed,
    # and then nudged implicitly via nonzero epsilon chord intervals.
    points = [p0, p1, p2, p3]
    t = [0.0]
    for a, b in zip(points, points[1:]):
        t.append(t[-1] + max(distance(a, b), 1e-7) ** alpha)

    def interp(a, b, ta, tb, u):
        k = (u - ta) / (tb - ta)
        return lerp(a, b, k)

    result = []
    for j in range(steps + 1):
        u = t[1] + (t[2] - t[1]) * j / steps
        a1 = interp(p0, p1, t[0], t[1], u)
        a2 = interp(p1, p2, t[1], t[2], u)
        a3 = interp(p2, p3, t[2], t[3], u)
        b1 = interp(a1, a2, t[0], t[2], u)
        b2 = interp(a2, a3, t[1], t[3], u)
        result.append(interp(b1, b2, t[1], t[2], u))
    return result


def densify(points):
    points = unique_neighbors(points)
    if len(points) < 3:
        return points
    dense = []
    for i in range(len(points) - 1):
        p0 = points[max(0, i - 1)]
        p1 = points[i]
        p2 = points[i + 1]
        p3 = points[min(len(points) - 1, i + 2)]
        segment = catmull_rom_segment(p0, p1, p2, p3)
        dense.extend(segment if i == 0 else segment[1:])
    return dense


def path_length(points):
    return sum(distance(a, b) for a, b in zip(points, points[1:]))


def by_arclength(points, count):
    if count <= 0:
        return []
    if not points:
        raise ValueError('Empty stroke')
    if count == 1 or len(points) == 1:
        return [points[0]] * count
    cum = [0.0]
    for a, b in zip(points, points[1:]):
        cum.append(cum[-1] + distance(a, b))
    total = cum[-1]
    if total < 1e-9:
        return [points[0]] * count
    result = []
    k = 0
    for i in range(count):
        d = total * i / (count - 1)
        while k < len(cum) - 2 and cum[k + 1] < d:
            k += 1
        seg = cum[k + 1] - cum[k]
        result.append(lerp(points[k], points[k + 1], 0 if seg < 1e-12 else (d - cum[k]) / seg))
    return result


def allocate(lengths, minimums, target):
    if target < sum(minimums):
        raise ValueError(f'{target} points cannot preserve {len(lengths)} strokes with required minimums')
    remaining = target - sum(minimums)
    total = sum(lengths)
    weights = [x / total if total else 1 / len(lengths) for x in lengths]
    shares = [w * remaining for w in weights]
    extras = [math.floor(x) for x in shares]
    leftover = remaining - sum(extras)
    order = sorted(range(len(lengths)), key=lambda i: (-(shares[i] - extras[i]), i))
    for i in order[:leftover]:
        extras[i] += 1
    return [m + e for m, e in zip(minimums, extras)]


def main():
    parser = argparse.ArgumentParser(description='Convert MotionScribe raw CSV into exactly N interpolated points.')
    parser.add_argument('input_csv', type=Path, help='raw_drawing_001.csv file')
    parser.add_argument('--points', type=int, default=1000, help='Total interpolated output points (default 1000)')
    parser.add_argument('--output-prefix', type=Path, default=None, help='Output filename prefix without extension')
    parser.add_argument('--canvas-width', type=int, default=780)
    parser.add_argument('--canvas-height', type=int, default=375)
    args = parser.parse_args()
    if args.points <= 0:
        parser.error('--points must be positive')
    if not args.input_csv.exists():
        parser.error(f'Input not found: {args.input_csv}')

    strokes = OrderedDict()
    with args.input_csv.open(newline='', encoding='utf-8-sig') as f:
        reader = csv.DictReader(f)
        required = {'x_px', 'y_px', 'stroke_id'}
        if not reader.fieldnames or not required.issubset(reader.fieldnames):
            parser.error('CSV must have x_px, y_px, stroke_id columns')
        for row in reader:
            sid = int(row['stroke_id'])
            strokes.setdefault(sid, []).append((float(row['x_px']), float(row['y_px'])))
    if not strokes:
        parser.error('No points found in CSV')

    ids = list(strokes)
    paths = [densify(strokes[s]) for s in ids]
    minimums = [2 if len(unique_neighbors(strokes[s])) > 1 else 1 for s in ids]
    allocations = allocate([path_length(p) for p in paths], minimums, args.points)
    output = [(sid, by_arclength(path, n)) for sid, path, n in zip(ids, paths, allocations)]

    prefix = args.output_prefix or args.input_csv.with_name(args.input_csv.stem.replace('raw_drawing_', 'drawing_') + '_1000')
    prefix.parent.mkdir(parents=True, exist_ok=True)
    csv_path = prefix.with_suffix('.csv')
    c_path = prefix.with_suffix('.c')
    svg_path = prefix.with_suffix('.svg')

    # Floating-point output retains subpixel geometry; do not round to uint16_t here.
    with csv_path.open('w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['x_px', 'y_px', 'stroke_id'])
        for sid, points in output:
            for x, y in points:
                w.writerow([f'{x:.6f}', f'{y:.6f}', sid])

    with c_path.open('w', encoding='utf-8') as f:
        f.write('#include <stddef.h>\n\n')
        f.write('/* Interpolated trajectory, NOT 1000 raw hardware samples. */\n')
        f.write('/* Coordinates are in source canvas pixels (float). */\n')
        f.write(f'#define CAPTURE_CANVAS_WIDTH {args.canvas_width}\n')
        f.write(f'#define CAPTURE_CANVAS_HEIGHT {args.canvas_height}\n\n')
        f.write('typedef struct { float x; float y; unsigned int stroke_id; } InterpolatedPoint;\n\n')
        f.write('const InterpolatedPoint drawing_points_1000[] = {\n')
        for sid, points in output:
            for x, y in points:
                f.write(f'    {{{x:.4f}f, {y:.4f}f, {sid}u}},\n')
        f.write('};\n\n')
        f.write('const size_t drawing_points_1000_count = sizeof(drawing_points_1000) / sizeof(drawing_points_1000[0]);\n')
        f.write(f'const size_t drawing_stroke_count = {len(output)};\n')

    def path_d(points):
        return ' '.join((('M' if i == 0 else 'L') + f'{x:.3f},{y:.3f}') for i, (x, y) in enumerate(points))

    with svg_path.open('w', encoding='utf-8') as f:
        f.write(f'<svg xmlns="http://www.w3.org/2000/svg" width="{args.canvas_width}" height="{args.canvas_height}" viewBox="0 0 {args.canvas_width} {args.canvas_height}">\n')
        f.write('<rect width="100%" height="100%" fill="white"/>\n')
        for _, path in output:
            f.write(f'<path d="{path_d(path)}" fill="none" stroke="#2667ba" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>\n')
        f.write('</svg>\n')

    print(f'Original points: {sum(len(s) for s in strokes.values())}')
    print(f'Strokes: {len(ids)}')
    print(f'Interpolated points: {sum(len(p) for _, p in output)}')
    print('Points per stroke:', ', '.join(f'{sid}: {n}' for sid, n in zip(ids, allocations)))
    print(f'C output:   {c_path}')
    print(f'CSV output: {csv_path}')
    print(f'SVG output: {svg_path}')


if __name__ == '__main__':
    main()
