"""Fit one differential-load memory term on the radial run; assess a separate path recording."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from check_left_path_dynamics import measured, sha, windows
from validate_left_path import Leg, wheel


def load_run(frozen, capture):
    out = frozen / (capture.stem + "_回放")
    manifest = json.loads((frozen / "frozen_model.json").read_text(encoding="utf8"))
    scores = json.loads((out / "scores.json").read_text(encoding="utf8"))
    if (
        sha(capture) != scores["capture_sha256"]
        or sha(frozen / "frozen_model.json") != scores["frozen_parameters_sha256"]
        or sha(frozen / "cad_table.npy") != manifest["table_sha256"]
        or sha(frozen / "nominal_prediction.csv") != manifest["prediction_sha256"]
    ):
        raise ValueError("Recordings and frozen model hashes do not agree")
    rows = np.genfromtxt(out / "replay.csv", delimiter=",", names=True)
    residuals = np.genfromtxt(
        out / "按实测运动核对力矩.csv",
        delimiter=",",
        names=True,
        encoding="utf-8-sig",
        dtype=None,
    )
    return manifest, rows, residuals


def memory_trace(rows, width):
    # Determine whether the unknown initial memory still affects an observed interval.
    delta = rows["observed_front_rad"] - rows["observed_rear_rad"]
    dz = np.diff(delta, prepend=delta[0]) / width
    frag = rows["fragment"]
    value = np.empty(len(delta))
    known = np.zeros(len(delta), bool)
    for i, step in enumerate(dz):
        if i == 0 or frag[i] != frag[i - 1]:
            lower, upper = -1.0, 1.0
        else:
            lower = min(1.0, max(-1.0, lower + step))
            upper = min(1.0, max(-1.0, upper + step))
        value[i] = 0.5 * (lower + upper)
        known[i] = upper - lower < 1e-6
    return value, known


def design(rows, obs, width):
    """Use exactly the same tapered windows as the existing weak-form inverse check."""
    z, known = memory_trace(rows, width)
    averages = {}
    for lo, hi, _ in windows(rows, 0.12):
        t = rows["t_s"][lo : hi + 1]
        w = 1 - np.cos(2 * np.pi * (t - t[0]) / (t[-1] - t[0]))
        averages[float(t[0])] = (
            np.trapezoid(w * z[lo : hi + 1], t) / np.trapezoid(w, t),
            known[lo : hi + 1].all(),
        )
    return np.asarray([averages[key] for key in obs["start_s"]])


def categories(obs):
    return np.where(
        obs["phase"] == "settled",
        "hold",
        np.where(
            obs["radial_speed_m_s"] > 0.01,
            "extend",
            np.where(obs["radial_speed_m_s"] < -0.01, "retract", "other"),
        ),
    )


def target_and_weights(obs):
    axis_sign = np.where(obs["axis"] == "front", 1.0, -1.0)
    target = axis_sign * obs["residual_nm"]
    groups = categories(obs)
    return target, groups


def fit(obs, z, selection, fc):
    y, groups = target_and_weights(obs)
    z, y, groups, fc = z[selection], y[selection], groups[selection], fc[selection]
    blocks = obs["block"][selection]
    axes = obs["axis"][selection]
    cells = list(zip(groups, blocks, axes))
    # Equal influence per direction, block and axis, regardless of time spent at rest.
    from collections import Counter

    count = Counter(cells)
    weight = np.array([1 / np.sqrt(count[k]) for k in cells])

    def residual(coef):
        err = y - (coef[0] + coef[1] * z)
        # A stopped motor can carry any torque inside the original static friction interval.
        return np.where(
            groups == "hold", np.sign(err) * np.maximum(abs(err) - fc, 0), err
        )

    coeff = least_squares(
        lambda c: weight * residual(c),
        [-0.7, 1.2],
        bounds=([-np.inf, 0], [np.inf, np.inf]),
    ).x
    return coeff


def choose(obs, designs, manifest, rows, root, capture):
    # Tune reversal travel on held-out radial passes; the separate closed path is never used here.
    pars = manifest["parameters"]
    fc = np.where(obs["axis"] == "front", pars["coulomb"][0], pars["coulomb"][1])
    groups = categories(obs)
    radial = (groups != "other") & (obs["start_s"] - 30 * (obs["block"] - 1) < 21)
    candidates = []
    for width, X in designs.items():
        use = radial & X[:, 1].astype(bool)
        scores = []
        for block in range(1, 5):
            coeff = fit(obs, X[:, 0], use & (obs["block"] != block), fc)
            score = independent_replay(
                root, capture, manifest, rows, width, coeff, [block]
            )[0]
            scores.append(score["center_endpoint_rms_mm"])
        candidates.append(
            dict(
                width_rad=width,
                block_cv_center_rmse_mm=float(np.sqrt(np.mean(np.square(scores)))),
            )
        )
    width = min(candidates, key=lambda v: v["block_cv_center_rmse_mm"])["width_rad"]
    use = radial & designs[width][:, 1].astype(bool)
    return width, fit(obs, designs[width][:, 0], use, fc), candidates, int(use.sum())


class MemoryLeg(Leg):
    def __init__(self, table, pars, width, coef):
        super().__init__(table, pars)
        self.width = width
        self.bias, self.amplitude = coef
        self.last_delta = None
        self.z = 0.0

    def coefficients(self, q):
        a, load = super().coefficients(q)
        delta = q[0] - q[1]
        if self.last_delta is not None:
            self.z = min(
                1.0, max(-1.0, self.z + (delta - self.last_delta) / self.width)
            )
        self.last_delta = delta
        value = self.bias + self.amplitude * self.z
        return a, load + np.array([value, -value])


def torque_scores(obs, design, coef):
    groups = categories(obs)
    y, _ = target_and_weights(obs)
    old = y
    new = y - coef[0] - coef[1] * design[:, 0]
    result = {}
    for group in ("extend", "retract", "hold", "other"):
        result[group] = {}
        for axis in ("front", "rear"):
            k = (groups == group) & (obs["axis"] == axis) & design[:, 1].astype(bool)
            if k.any():
                result[group][axis] = dict(
                    n=int(k.sum()),
                    old_rms=float(np.sqrt(np.mean(old[k] ** 2))),
                    new_rms=float(np.sqrt(np.mean(new[k] ** 2))),
                )
    return result


def independent_replay(root, capture, manifest, rows, width, coef, blocks=range(1, 5)):
    # No re-initialization at packet gaps. Use the frozen scheduled reference and check
    # it agrees with all available logged references. One state seed per 30-second pass.
    nominal = np.loadtxt(root / "nominal_prediction.csv", delimiter=",", skiprows=1)
    table = np.load(root / "cad_table.npy")
    pars = manifest["parameters"]
    raw = np.loadtxt(capture, delimiter=",", skiprows=1)
    state = raw[:, 3].astype(int)
    active = ((state & 15) == 4) & np.isin(state >> 10 & 7, [1, 2])
    q, v, tau = measured(rows)
    obsxy = wheel(q)
    result = []
    for block in blocks:
        rmask = rows["pass"] == block
        rtime = rows["t_s"][rmask]
        start = rtime[0]
        if start - 30 * (block - 1) > 0.025:
            raise ValueError("missing start of pass")
        w = (nominal[:, 0] == block) & (nominal[:, 1] >= start - 1e-6)
        t = nominal[w, 1]
        ref = nominal[w, 3:5]
        predref = np.column_stack([np.interp(rtime, t, ref[:, i]) for i in range(2)])
        actualref = np.column_stack(
            [rows[k][rmask] for k in ["ref_front_rad", "ref_rear_rad"]]
        )
        if abs(predref - actualref).max() > 0.002:
            raise ValueError("schedule differs from measurement")
        bias = raw[active & (raw[:, 4].astype(int) >> 8 == block), 25:27]
        if np.ptp(bias, axis=0).max() > 1e-5:
            raise ValueError("expected fixed bias")
        local = rtime - 30 * (block - 1)
        initial = np.flatnonzero(rmask)[0]
        model = MemoryLeg(table, pars, width, coef)
        prediction = model.simulate(
            t,
            ref,
            np.broadcast_to(bias[0], ref.shape),
            nominal[w, 0],
            q[initial].copy(),
            v[initial].copy(),
            tau[initial].copy(),
            manifest["gains"],
        )
        xy = wheel(prediction[:, :2])
        sampled = np.column_stack([np.interp(rtime, t, xy[:, i]) for i in range(2)])
        lengths = np.linalg.norm(sampled, axis=1) * 1000
        truth = 1000 * np.linalg.norm(obsxy[rmask], axis=1)
        gap = np.diff(np.r_[rtime, rtime[-1] + 0.002])
        good = gap < 0.004
        moving = (rows["moving"][rmask] == 1) & (local > 1) & good

        def hold(lo, hi):
            kept = (
                good
                & (local >= lo)
                & (local < hi)
                & (np.max(abs(v[rmask]), axis=1) < 0.08)
            )
            if sum(kept) < 30:
                raise ValueError("insufficient settled return data")
            return [float(np.mean(arr[kept])) for arr in (lengths, truth)]

        if manifest.get("protocol") == "radial":
            a, am = hold(14.85, 15.5)
            b, bm = hold(20.85, 21.5)
        else:
            a, am = hold(8.15, 9)
            b, bm = hold(15.15, 16)
        result.append(
            dict(
                block=block,
                dynamic_path_rmse_mm=float(
                    1000
                    * np.sqrt(
                        np.mean(
                            np.sum(
                                (sampled[moving] - obsxy[rmask][moving]) ** 2, axis=1
                            )
                        )
                    )
                ),
                predicted_center_split_mm=a - b,
                measured_center_split_mm=am - bm,
                center_endpoint_rms_mm=float(
                    np.sqrt(((a - am) ** 2 + (b - bm) ** 2) / 2)
                ),
            )
        )
    return result


def torque_input_check(table, pars, rows, width, coef):
    # Only use pre-window encoder history to initialize the correction. No measured
    # positions enter the ensuing rollout. Compare both variants on identical windows.
    q, v, torque = measured(rows)
    history, known = memory_trace(rows, width)
    scores = {
        f"{horizon}ms": dict(
            windows=0,
            old_outside=0,
            new_outside=0,
            old=[],
            new=[],
            constant_velocity=[],
        )
        for horizon in (50, 200)
    }
    for lo, hi, moving in windows(rows, 0.2):
        if not moving or not known[lo]:
            continue
        t = rows["t_s"][lo : hi + 1] - rows["t_s"][lo]
        steps = np.arange(1, int(np.floor(t[-1] / 0.001 + 1e-5)) + 1)
        inputs = np.column_stack(
            [
                np.interp((steps - 0.5) * 0.001, t, torque[lo : hi + 1, j])
                for j in range(2)
            ]
        )
        endpoints = {}
        for label, c in [("old", [0, 0]), ("new", coef)]:
            model = MemoryLeg(table, pars, width, c)
            model.z = history[lo]
            pos = q[lo].copy()
            vel = v[lo].copy()
            for step, tau in zip(steps, inputs):
                delta = (pos[0] - pos[1] + np.pi) % (2 * np.pi) - np.pi
                if not table[0, 0] <= delta < table[-1, 0]:
                    break
                pos, vel, _ = model.advance(pos, vel, tau, tau, tau)
                delta = (pos[0] - pos[1] + np.pi) % (2 * np.pi) - np.pi
                if not table[0, 0] <= delta < table[-1, 0]:
                    break
                if step in (50, steps[-1]):
                    endpoints[label, step] = wheel(pos)
        for step, horizon in [(50, 50), (steps[-1], 200)]:
            out = scores[f"{horizon}ms"]
            out["windows"] += 1
            for label in ("old", "new"):
                out[label + "_outside"] += int((label, step) not in endpoints)
            if not all((label, step) in endpoints for label in ("old", "new")):
                continue
            truth = wheel(
                np.array(
                    [np.interp(0.001 * step, t, q[lo : hi + 1, j]) for j in range(2)]
                )
            )
            for label in ("old", "new"):
                out[label].append(1000 * np.linalg.norm(endpoints[label, step] - truth))
            out["constant_velocity"].append(
                1000 * np.linalg.norm(wheel(q[lo] + 0.001 * step * v[lo]) - truth)
            )
    for out in scores.values():
        out["common_windows"] = len(out["old"])
        for label in ("old", "new", "constant_velocity"):
            out[label + "_rmse_mm"] = float(np.sqrt(np.mean(np.square(out.pop(label)))))
    return scores


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("radial_dir", type=Path)
    ap.add_argument("radial_capture", type=Path)
    ap.add_argument("path_dir", type=Path)
    ap.add_argument("path_capture", type=Path)
    ap.add_argument("result", type=Path)
    args = ap.parse_args()
    manifest, train, obs = load_run(args.radial_dir, args.radial_capture)
    if manifest.get("protocol") != "radial":
        raise ValueError("fit requires radial protocol")
    widths = [0.005, 0.01, 0.02, 0.04, 0.08, 0.12]
    designs = {width: design(train, obs, width) for width in widths}
    width, coef, losses, n = choose(
        obs, designs, manifest, train, args.radial_dir, args.radial_capture
    )
    target, held, obs2 = load_run(args.path_dir, args.path_capture)
    if (
        target.get("protocol", "path") != "path"
        or manifest["parameters"] != target["parameters"]
        or manifest["table_sha256"] != target["table_sha256"]
    ):
        raise ValueError("need distinct protocols and identical baseline")
    result = dict(
        fit_capture_sha256=sha(args.radial_capture),
        validation_capture_sha256=sha(args.path_capture),
        width_rad=width,
        bias_nm=coef[0],
        amplitude_nm=coef[1],
        training_windows=n,
        width_cv=losses,
        validation_torque=torque_scores(obs2, design(held, obs2, width), coef),
    )
    for name, c in [("original", [0, 0]), ("corrected", coef)]:
        result[name] = independent_replay(
            args.path_dir, args.path_capture, target, held, width, c
        )
    result["torque_input_replay"] = torque_input_check(
        np.load(args.path_dir / "cad_table.npy"),
        target["parameters"],
        held,
        width,
        coef,
    )
    args.result.parent.mkdir(parents=True, exist_ok=True)
    args.result.write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf8"
    )
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
