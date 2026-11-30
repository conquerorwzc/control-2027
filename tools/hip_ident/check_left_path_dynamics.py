"""Audit the frozen left-leg model using measured motion/torque, independently of the PD law."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from validate_left_path import DT, Leg, wheel


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def windows(rows, seconds):
    """Disjoint windows inside one gap-free block and phase; never bridge a missing frame."""
    time = rows["t_s"]
    cuts = np.r_[
        0,
        1
        + np.flatnonzero(
            (np.diff(rows["fragment"]) != 0)
            | (np.diff(rows["pass"]) != 0)
            | (np.diff(rows["moving"]) != 0)
            | (np.diff(time) <= 0)
            | (np.diff(time) > 0.003)
            | (np.diff(rows["clipped"]) != 0)
        ),
        len(rows),
    ]
    for start, stop in zip(cuts[:-1], cuts[1:]):
        if rows["clipped"][start]:
            continue
        moving = bool(rows["moving"][start])
        i = (
            start
            if moving
            else start + np.searchsorted(time[start:stop], time[start] + 0.5)
        )
        while i < stop:
            j = i + np.searchsorted(time[i:stop], time[i] + seconds - 0.0001)
            if j >= stop:
                break
            yield i, j, moving
            i = j


def inverse(leg, table, rows):
    time = rows["t_s"]
    q, vel, tau = measured(rows)
    delta = (q[:, 0] - q[:, 1] + np.pi) % (2 * np.pi) - np.pi
    if delta.min() < table[0, 0] or delta.max() > table[-1, 0]:
        raise ValueError("Measured pose outside the frozen CAD table")
    tab = np.stack([np.interp(delta, table[:, 0], col) for col in table.T], axis=1)
    angle = q[:, 1] + 0.5 * delta - np.pi / 2
    gravity = (
        np.cos(angle[:, None]) * tab[:, 4:6] + np.sin(angle[:, None]) * tab[:, 6:8]
    )
    spring = tab[:, 9:11] * (leg.f0 + leg.slope * tab[:, 8, None])
    a, b, c = tab[:, 1:4].T
    v0, v1 = vel.T
    momentum = np.column_stack([a * v0 + b * v1, b * v0 + c * v1])
    a, b, c = tab[:, 11:14].T
    geom = (
        -0.5
        * (a * v0 * v0 + 2 * b * v0 * v1 + c * v1 * v1)[:, None]
        * np.array([1.0, -1.0])
    )
    sliding = abs(vel) >= 0.08
    friction = leg.b * vel + np.where(sliding, leg.fc * np.sign(vel), 0.0)
    radial = np.linalg.norm(wheel(q), axis=1)
    slide_weight = sliding.astype(float)
    result = []
    for lo, hi, moving in windows(rows, 0.12):
        w = slice(lo, hi + 1)
        t = time[w] - time[lo]
        T = t[-1]
        z = 0.5 * (1 - np.cos(2 * np.pi * t / T))
        dz = (np.pi / T) * np.sin(2 * np.pi * t / T)

        def integral(x):
            return np.trapezoid(x, t, axis=0) / np.trapezoid(z, t)

        def avg(x):
            return integral(z[:, None] * x[w])

        # M*qdd+C = d(M*qd)/dt - (qd^T dM/ddelta qd)/2 * [1,-1].
        inertia = avg(geom) - integral(dz[:, None] * momentum[w])
        measured_tau = avg(tau)
        nominal = avg(gravity + spring)
        pred = inertia + nominal + avg(friction)
        speed = (radial[hi] - radial[lo]) / T
        for j in range(2):
            ratio = float(avg(slide_weight)[j])
            consistent_slide = ratio >= 0.9 and abs(avg(np.sign(vel))[j]) >= 0.9
            still = (
                not moving
                and np.max(abs(vel[w])) < 0.08
                and np.ptp(q[w], axis=0).max() <= 0.003
            )
            if not (moving and consistent_slide or still):
                continue
            result.append(
                dict(
                    block=int(rows["pass"][lo]),
                    start_s=time[lo],
                    axis=["front", "rear"][j],
                    phase="sliding" if moving else "settled",
                    radial_speed_m_s=speed,
                    gravity_nm=avg(gravity)[j],
                    spring_nm=avg(spring)[j],
                    inertia_nm=inertia[j],
                    friction_nm=avg(friction)[j],
                    prediction_nm=pred[j],
                    measured_nm=measured_tau[j],
                    residual_nm=measured_tau[j] - pred[j],
                )
            )
    return result


def measured(rows):
    return [
        np.column_stack([rows[f"observed_{axis}_{unit}"] for axis in ("front", "rear")])
        for unit in ("rad", "rad_s", "nm")
    ]


def torque_replay(leg, rows):
    time = rows["t_s"]
    q, v, tau = measured(rows)
    result = []
    for lo, hi, moving in windows(rows, 0.2):
        if not moving:
            continue
        times = time[lo : hi + 1] - time[lo]
        grid = np.arange(201) * DT
        if times[-1] < grid[-1]:
            grid = grid[:-1]
        mid = (grid[:-1] + grid[1:]) / 2
        inputs = np.column_stack(
            [np.interp(mid, times, tau[lo : hi + 1, j]) for j in range(2)]
        )
        position = q[lo].copy()
        velocity = v[lo].copy()
        escaped = False
        for step, torque in enumerate(inputs, start=1):
            # Measured motor output already includes the drive lag.
            if not escaped:
                delta = (position[0] - position[1] + np.pi) % (2 * np.pi) - np.pi
                if leg.table[0, 0] <= delta < leg.table[-1, 0]:
                    position, velocity, _ = leg.advance(
                        position, velocity, torque, torque, torque
                    )
                    delta = (position[0] - position[1] + np.pi) % (2 * np.pi) - np.pi
                escaped = not leg.table[0, 0] <= delta < leg.table[-1, 0]
            if step != 50 and step != len(inputs):
                continue
            horizon = grid[step]
            observed = np.array(
                [np.interp(horizon, times, q[lo : hi + 1, j]) for j in range(2)]
            )
            xy = wheel(observed)

            def error(angles):
                return float(1000 * np.linalg.norm(wheel(angles) - xy))

            result.append(
                dict(
                    block=int(rows["pass"][lo]),
                    start_s=time[lo],
                    duration_s=horizon,
                    outside_table=escaped,
                    model_endpoint_mm=None if escaped else error(position),
                    constant_velocity_endpoint_mm=error(q[lo] + horizon * v[lo]),
                    unchanged_pose_endpoint_mm=error(q[lo]),
                )
            )
    return result


def write(path, records):
    if not records:
        raise ValueError(f"No eligible windows for {path.name}")
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=records[0])
        writer.writeheader()
        writer.writerows(records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frozen_dir", type=Path)
    parser.add_argument("capture", type=Path)
    args = parser.parse_args()
    root = args.frozen_dir
    out = root / (args.capture.stem + "_回放")
    scores = json.loads((out / "scores.json").read_text(encoding="utf8"))
    pars = json.loads((root / "frozen_model.json").read_text(encoding="utf8"))
    if (
        scores["capture_sha256"] != sha(args.capture)
        or scores["frozen_parameters_sha256"] != sha(root / "frozen_model.json")
        or pars["table_sha256"] != sha(root / "cad_table.npy")
    ):
        raise ValueError("Capture or frozen model differs from the aligned replay")
    rows = np.genfromtxt(out / "replay.csv", delimiter=",", names=True)
    table = np.load(root / "cad_table.npy")
    leg = Leg(table, pars["parameters"])
    write(out / "按实测运动核对力矩.csv", inverse(leg, table, rows))
    write(out / "按实测力矩预测下一段运动.csv", torque_replay(leg, rows))


if __name__ == "__main__":
    main()
