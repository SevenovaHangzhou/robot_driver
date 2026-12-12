"""Compare the compiled module with a user-supplied TimeOpt export and SciPy.

Run outside the controller. NumPy/SciPy and the case's trajectory_function.py
are needed only here; the installed C++ library has no Python dependency.
"""

import argparse
import csv
import importlib.util
import json
from pathlib import Path
import subprocess

import numpy as np
from scipy.interpolate import BPoly


def write_values(stream, values):
    stream.write(" ".join(format(float(x), ".17g") for x in np.asarray(values).ravel()) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True, type=Path)
    parser.add_argument("--executable", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    spec = importlib.util.spec_from_file_location(
        "case_function", args.case / "trajectory_function.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    curve = module.TrajectoryFunction(args.case / "trajectory.json", mode="continuous")
    doc = curve.document
    # Explicit axis-name mapping excludes the linear axis in the supplied test case.
    selected = [i for i, unit in enumerate(doc["position_units"]) if unit == "rad"]
    if not selected:
        raise ValueError("No rotational axes identified by position_units")
    joints = len(selected)
    sampled = curve.samples_at_hz(100)
    times = np.rint(sampled["times"] * 1e9) / 1e9
    q, v, a = [sampled[k][:, selected] for k in ("position", "velocity", "acceleration")]
    expected_quintic = BPoly.from_derivatives(times, np.stack([q, v, a], axis=1))
    # Common continuous 1 ms-window metric: split at all curve breaks and shifted breaks.
    progress = np.unique(np.r_[0, 1, curve.path.t, curve.speed_squared.t])
    progress = progress[(progress >= 0) & (progress <= 1)]
    cells = np.clip(
        np.searchsorted(curve.progress_grid, progress, side="right") - 1,
        0,
        len(curve.progress_grid) - 2,
    )
    left = curve.progress_grid[cells]
    integral = (progress - left) * np.sum(
        curve.weights
        / np.sqrt(curve.speed_squared(left[:, None] + (progress - left)[:, None] * curve.nodes)),
        axis=1,
    )
    source_times = curve.time_grid[cells] + integral
    dt, duration = 0.001, curve.duration
    breaks = np.unique(np.r_[times, source_times, 0, duration])
    edges = np.unique(np.clip(np.r_[-dt, duration, breaks, breaks - dt], -dt, duration))
    nodes, weights = np.polynomial.legendre.leggauss(16)
    window_t = (edges[:-1, None] + np.diff(edges)[:, None] * (nodes + 1) / 2).ravel()
    window_w = (
        np.diff(edges)[:, None] * np.broadcast_to(weights / 2, (len(edges) - 1, 16))
    ).ravel()
    query = np.unique(
        np.r_[
            np.linspace(0, duration, 4001),
            np.clip(window_t, 0, duration),
            np.clip(window_t + dt, 0, duration),
        ]
    )
    fractions = query / duration
    path_coefs = np.asarray(doc["path"]["coefficients"])[:, selected]
    speed_coefs = doc["squared_path_speed"]["coefficients"]
    grid = doc["time_inverse"]["s_grid"]
    fixture = args.output / "fixture.txt"
    with fixture.open("w") as stream:
        write_values(
            stream,
            [
                joints,
                len(times),
                max(len(path_coefs), len(speed_coefs)),
                len(grid) + len(doc["squared_path_speed"]["knots"]),
            ],
        )
        write_values(stream, [joints, len(times)])
        for values in [times, q, v, a]:
            write_values(stream, values)
        for dims, spline, coefs in [
            (joints, doc["path"], path_coefs),
            (1, doc["squared_path_speed"], speed_coefs),
        ]:
            write_values(stream, [dims, len(spline["knots"]), np.size(coefs)])
            write_values(stream, spline["knots"])
            write_values(stream, coefs)
        write_values(stream, [len(grid), 1e-10])
        write_values(stream, grid)
        write_values(stream, [len(fractions)])
        write_values(stream, fractions)
    process = subprocess.run(
        [str(args.executable.resolve()), str(fixture), str(args.output / "evaluated.csv")],
        text=True,
        capture_output=True,
        check=True,
    )
    (args.output / "benchmark.log").write_text(process.stderr)
    data = {name: [] for name in ("quintic", "timeopt")}
    with (args.output / "evaluated.csv").open() as stream:
        for row in csv.DictReader(stream):
            data[row["method"]].append([float(row[k]) for k in ("t", "q", "v", "a")])
    reference = curve.evaluate(np.clip(query, 0, duration))

    def roughness(acc):
        first = acc[np.searchsorted(query, np.clip(window_t, 0, duration))].copy()
        second = acc[np.searchsorted(query, np.clip(window_t + dt, 0, duration))].copy()
        first[window_t < 0] = 0
        second[window_t + dt > duration] = 0
        return float(
            np.sqrt(
                np.sum(window_w[:, None] * ((second - first) / dt) ** 2)
                / (joints * (duration + dt))
            )
        )

    reference_rms = roughness(reference["acceleration"][:, selected])
    report = {
        "joint_names": [curve.joint_names[i] for i in selected],
        "query_count": len(query),
        "benchmark": process.stderr,
        "roughness_reference": reference_rms,
        "methods": {},
    }
    for name, rows in data.items():
        values = np.asarray(rows).reshape(len(query), joints, 4)
        actual_t = values[:, 0, 0]
        if name == "quintic":
            expected = np.stack([expected_quintic(actual_t, order) for order in range(3)], axis=-1)
        else:
            state = curve.evaluate(np.clip(actual_t, 0, duration))
            expected = np.stack(
                [state[k][:, selected] for k in ("position", "velocity", "acceleration")], axis=-1
            )
        error = np.max(np.abs(values[:, :, 1:] - expected), axis=(0, 1))
        np.testing.assert_array_less(error, [1e-10, 1e-8, 1e-6])
        ratio = roughness(values[:, :, 3]) / reference_rms
        if name == "timeopt":
            np.testing.assert_allclose(ratio, 1, atol=1e-7, rtol=0)
        report["methods"][name] = {
            "max_q_v_a_error": error.tolist(),
            "roughness_R1ms": ratio,
            "max_velocity_sampled": np.max(np.abs(values[:, :, 2]), axis=0).tolist(),
            "max_acceleration_sampled": np.max(np.abs(values[:, :, 3]), axis=0).tolist(),
        }
    report["scope"] = (
        "Offline numerical equivalence and roughness; sampled peaks are not continuous limit certification."
    )
    (args.output / "validation.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
