"""Plot DRAW-only traces emitted by trajectory_test --fidelity."""
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def load(path):
    cases = {}
    with Path(path).open(newline="", encoding="utf-8-sig") as source:
        for row in csv.DictReader(source):
            stages = cases.setdefault(row["case"], {key: {} for key in "ABC"})
            stages[row["stage"]].setdefault(int(row["stroke"]), []).append(row)
    return cases


def xyz(rows):
    return np.array([[float(row[axis]) for axis in "xyz"] for row in rows])


def point_to_polyline(samples, path):
    if len(path) == 1:
        return np.linalg.norm(samples - path[0], axis=1)
    start, delta = path[:-1], np.diff(path, axis=0)
    offset = samples[:, None, :] - start
    square_length = (delta * delta).sum(axis=1)
    t = np.clip((offset * delta).sum(axis=2) / np.maximum(square_length, 1e-20), 0, 1)
    return np.linalg.norm(offset - t[..., None] * delta, axis=2).min(axis=1)


def summarize(stages):
    source_error, source_to_target, command_error, end_error = [], [], [], []
    original_command_error, xy_error, z_error = [], [], []
    longest = {0.1: (0, 0.0), 0.2: (0, 0.0)}
    for stroke, rows in stages["A"].items():
        a, b, c = [xyz(stages[key][stroke]) for key in "ABC"]
        if [row["frame"] for row in stages["B"][stroke]] != [
            row["frame"] for row in stages["C"][stroke]
        ]:
            raise ValueError("DRAW target and command frame counts differ")
        source_error.extend(point_to_polyline(b[:, :2], a[:, :2]))
        source_to_target.extend(point_to_polyline(a[:, :2], b[:, :2]))
        command_error.extend(np.linalg.norm(c - b, axis=1))
        xy_error.extend(np.linalg.norm(c[:, :2] - b[:, :2], axis=1))
        dz = c[:, 2] - b[:, 2]
        z_error.extend(dz)
        distance = np.linalg.norm(np.diff(b[:, :2], axis=0), axis=1)
        for threshold in longest:
            high = dz > threshold
            edges = np.flatnonzero(np.diff(np.r_[False, high, False]))
            for first, end in zip(edges[::2], edges[1::2]):
                frames, length = longest[threshold]
                longest[threshold] = (max(frames, end - first),
                                      max(length, distance[first:end - 1].sum()))
        original_command_error.extend(point_to_polyline(c[:, :2], a[:, :2]))
        end_error.extend(np.linalg.norm(c[[0, -1]] - a[[0, -1]], axis=1))
    z = np.array(z_error)
    rms = lambda values: np.sqrt(np.mean(np.square(values)))
    print(f"  XY max/RMS={max(xy_error):.4f}/{rms(xy_error):.4f}, "
          f"Z min/max/mean/RMS={z.min():.4f}/{z.max():.4f}/{z.mean():.4f}/{rms(z):.4f}, "
          f"Z >0/.1/.2mm (%): {[round(100 * np.mean(z > h), 2) for h in (0, .1, .2)]}, "
          f"longest .1/.2mm runs (frames/mm): {longest}")
    command = [row for stroke in stages["C"].values() for row in stroke]
    p = np.array([[float(row[f"s{i}"]) for i in range(1, 5)] for row in command])
    steps = [
        np.diff(np.array([[float(row[f"s{i}"]) for i in range(1, 5)] for row in rows]), axis=0)
        for rows in stages["C"].values()
    ]
    travel = sum(np.abs(delta).sum(axis=0) for delta in steps)
    reversals = np.zeros(4, dtype=int)
    for delta in steps:
        for axis, values in enumerate(delta.T):
            active = values[values != 0]
            reversals[axis] += np.count_nonzero(active[1:] * active[:-1] < 0)
    all_points = np.concatenate([xyz(rows) for rows in stages["C"].values()])
    sensitivity = np.array([[float(row[f"j{i}"]) for i in range(1, 5)] for row in command])
    print(f"strokes={len(stages['A'])}/{len(stages['C'])}, DRAW samples={len(command)}, "
          f"size={np.ptp(all_points[:,1]):.3f} x {np.ptp(all_points[:,0]):.3f} mm, "
          f"B->A max/RMS={max(source_error):.3f}/{rms(source_error):.3f}, "
          f"A knots->B max={max(source_to_target):.3f}, "
          f"B->C max/RMS={max(command_error):.3f}/{rms(command_error):.3f}, "
          f"C->A max/RMS={max(original_command_error):.3f}/{rms(original_command_error):.3f}, "
          f"endpoint max={max(end_error):.3f}, Z={all_points[:,2].min():.3f}..{all_points[:,2].max():.3f}, "
          f"tilt max={max(float(row['tilt']) for row in command):.2f}")
    print("  TCP mm/us max:", np.round(sensitivity.max(axis=0), 3),
          "DRAW bounds us:", p.min(axis=0), p.max(axis=0),
          "within-stroke S1/S4 travel us:", travel[[0, 3]],
          "reversals:", reversals[[0, 3]])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    fig, axes = plt.subplots(len(args.csv), 4, figsize=(13, 3.5 * len(args.csv)), squeeze=False)
    for axis_row, path in zip(axes, args.csv):
        for i, (name, stages) in enumerate(load(path).items()):
            print(path.name, name)
            summarize(stages)
            if i >= len(axis_row):
                continue
            axis = axis_row[i]
            for stage, color, label in (
                ("A", "#404750", "A  Input polyline"),
                ("B", "#e39121", "B  Sampled target"),
                ("C", "#007680", "C  PWM / FK"),
            ):
                for i, rows in enumerate(stages[stage].values()):
                    points = xyz(rows)
                    axis.plot(points[:, 1], points[:, 0], color=color,
                              linewidth=1.5, linestyle="--" if stage == "A" else "-",
                              marker="." if stage == "C" else None, markersize=1.1,
                              label=label if i == 0 else None)
            axis.set(title=f"{name} · {path.stem}", xlabel="Right +Y (mm)", ylabel="Up +X (mm)")
            axis.set_aspect("equal")
            axis.grid(alpha=0.18)
    handles, labels = axes[0][0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=3, frameon=False)
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(args.output, dpi=180)


if __name__ == "__main__":
    main()
