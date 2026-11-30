"""Use all right-leg bench captures; retain pose 6 as an entire dynamic holdout."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from fit_left_spring_pd import (
    collect,
    damping,
    dump_rows,
    no_spring_friction,
    pd_candidates,
    records,
    spring_fit,
    torque_envelope,
)
from bench_reference_replay import fit_drive
from bench_inertia_crosscheck import projections, fit
from replay_spring_off_1128 import read_segments

GAS_RUNS = [
    "右腿_带气弹簧_测试1_基线与工作点1",
    "右腿_带气弹簧_测试2_工作点2和3",
    "right3",
    "right31",
    "right",
    "right3_new",
    "right_3new2",
    "right_3new3",
]
COLD_RUN = "右腿_无气弹簧_静态网格与多姿态动态"


def fingerprint(path):
    with path.open("rb") as file:
        return hashlib.file_digest(file, "sha256").hexdigest()


def static_checks(out):
    rows = records(out / "spring_matches.csv")

    def column(name):
        return np.array([float(r[name]) for r in rows])

    x = column("extension_mm") / 1000
    y = column("force_n")
    sg = column("approach")
    group = column("row")
    matrix = np.column_stack([np.ones(len(x)), x, sg])
    tests = {}
    for key, A in [
        ("constant", matrix[:, :1]),
        ("center_only", matrix[:, :2]),
        ("directional", matrix),
    ]:
        errors = []
        for val in np.unique(group):
            k = group != val
            p = least_squares(
                lambda p: A[k] @ p - y[k],
                np.zeros(A.shape[1]),
                loss="soft_l1",
                f_scale=12,
            ).x
            errors.extend(A[~k] @ p - y[~k])
        tests[key] = float(np.sqrt(np.mean(np.square(errors))))
    return dict(
        held_entire_length_row_rmse_N=tests,
        length_rows=len(np.unique(group)),
        approach_counts={str(s): int(sum(sg == s)) for s in (-1, 1)},
        median_abs_one_hip_moment_arm_m=float(np.median(abs(column("jf")))),
    )


def heldout_steps(folder, out, result, table, pars):
    """Replay unseen pose-6 steps from their initial state, with recorded feedforward only."""
    from fit_left_spring_pd import Q, V, TAU, REF
    from validate_left_path import wheel
    from fit_left_load_memory import MemoryLeg

    d = np.loadtxt(folder / "right.csv", delimiter=",", skiprows=1)
    v = d[:, :6].astype(int)
    s = v[:, 3]
    f = v[:, 5]
    t = (v[:, 1] * 65536 + v[:, 2]) * 1e-6
    direction = result["direction_check"]
    g = result["pd_candidate"]
    scores = []
    for axis in (0, 1):
        for neg in (0, 1):
            k = (
                ((s & 15) == 4)
                & (v[:, 4] == 1539)
                & ((s >> 8 & 3) == axis)
                & ((s >> 13 & 1) == neg)
            )
            e = np.flatnonzero(k & ((s >> 10 & 7) == 2))
            if not len(e):
                continue
            start = t[e[0]]
            w = np.flatnonzero(k & (t >= start - 0.2) & (t < start + 3.8))
            x = d[w]
            if (
                np.any((f[w] & 0xC0CC) != 0xC0CC)
                or np.any(f[w] & 256)
                or np.any((f[w] >> 18) != 12)
                or np.max(np.diff(t[w])) > 0.003
                or np.min(np.diff(t[w])) <= 0
            ):
                continue
            issue = t[w] + x[:, 6] * 1e-6
            rx = t[w, None] + x[:, [15, 24]] * 1e-6
            win = (issue >= rx[0].max()) & (issue <= rx[-1].min())
            issue = issue[win]
            obs = np.column_stack(
                [
                    np.interp(issue, rx[:, j], sig[:, j])
                    for sig in (np.unwrap(x[:, Q], axis=0), x[:, V], x[:, TAU])
                    for j in range(2)
                ]
            )
            fb = x[win]
            ref = fb[:, REF]
            err = (ref - fb[:, Q] + np.pi) % (2 * np.pi) - np.pi
            ff = fb[:, [10, 19]] - 40 * err + 2 * fb[:, V]
            for kp, kd in [(40, 2), (g["kp"], g["kd"])]:
                leg = MemoryLeg(
                    table,
                    pars,
                    direction["width_rad"],
                    [direction["bias_nm"], direction["amplitude_nm"]],
                )
                pred = leg.simulate(
                    issue,
                    ref,
                    ff,
                    np.ones(len(issue)),
                    obs[0, :2],
                    obs[0, 2:4],
                    obs[0, 4:],
                    [(kp, kd)],
                )
                xy = wheel(pred[:, :2])
                tar = wheel(ref)
                actual = wheel(obs[:, :2])

                def rmse(displacement):
                    return 1000 * np.sqrt(
                        np.mean(np.sum(displacement[issue >= start] ** 2, axis=1))
                    )

                scores.append(
                    dict(
                        axis=axis,
                        direction=1 - 2 * neg,
                        kp=kp,
                        kd=kd,
                        observed_tracking_mm_40_2=rmse(actual - tar),
                        model_tracking_mm=rmse(xy - tar),
                        model_vs_measured_mm_at_40_2=rmse(xy - actual)
                        if kp == 40 and kd == 2
                        else None,
                    )
                )
    if scores:
        dump_rows(out / "heldout_steps.csv", scores)
    return scores


def right_direction_check(folder, cad, out, result):
    """Secondary dynamic test: identify effective differential load on poses 0--5, score pose 6."""
    from collections import Counter
    from validate_left_path import cad_table, Leg
    from check_left_path_dynamics import inverse
    from fit_left_load_memory import design

    table = cad_table(cad, side="right")
    keys = ["right_front", "right_rear"]
    pars = dict(
        coulomb=[result["friction"][j]["coulomb_nm"] for j in keys],
        viscous=[result["friction"][j]["viscous_nm_s_rad"] for j in keys],
        spring=[
            result["spring"]["intercept_extension0_n"],
            result["spring"]["slope_n_per_m"],
        ],
        delay_s=[result["drive"][j]["delay_us"] * 1e-6 for j in keys],
        lag_s=[result["drive"][j]["time_constant_us"] * 1e-6 for j in keys],
    )
    model = Leg(table, pars)
    stats = []
    signals = [
        "observed_" + axis + "_" + unit
        for unit in ["rad", "rad_s", "nm"]
        for axis in ["front", "rear"]
    ]
    dtype = [
        (n, float) for n in ["pass", "moving", "fragment", "clipped", "t_s"] + signals
    ]
    for name in GAS_RUNS:
        d = np.loadtxt(folder / (name + ".csv"), delimiter=",", skiprows=1)
        v = d[:, :6].astype(int)
        s = v[:, 3]
        flag = v[:, 5]
        t = (v[:, 1] * 65536 + v[:, 2]) * 1e-6
        rx = t[:, None] + d[:, [15, 24]] * 1e-6
        phase = s >> 10 & 7
        pose = v[:, 4] >> 8
        mode = v[:, 4] & 255
        # Different experiments, reversals and acquisition gaps never share a slot.
        mask = (
            ((s & 15) == 4)
            & ((s >> 14 & 1) == 1)
            & ((s >> 15 & 3) == 1)
            & (phase == 2)
            & np.isin(mode, [1, 3, 9, 10, 11])
        )
        mask &= ((flag & 0xC0CC) == 0xC0CC) & ((flag >> 18) == 12) & ((flag & 256) == 0)
        delta = (d[:, 8] - d[:, 17] + np.pi) % (2 * np.pi) - np.pi
        mask &= (delta >= table[0, 0] + 0.001) & (delta <= table[-1, 0] - 0.001)
        splits = (
            (np.diff(mask) != 0)
            | (np.diff(s) != 0)
            | (np.diff(v[:, 4]) != 0)
            | (np.diff(v[:, 0]) % 65536 != 1)
        )
        splits |= (
            (np.diff(t) > 0.003)
            | (np.diff(t) <= 0)
            | np.any(np.diff(rx, axis=0) <= 0, axis=1)
        )
        edges = np.r_[0, np.flatnonzero(splits) + 1, len(d)]
        for lo, hi in zip(edges[:-1], edges[1:]):
            if not mask[lo] or hi - lo < 63:
                continue
            g = np.arange(lo, hi)
            w = g[(t[g] >= rx[lo].max()) & (t[g] <= rx[hi - 1].min())]
            if len(w) < 62:
                continue
            rows = np.zeros(len(w), dtype=dtype)
            rows["t_s"] = t[w]
            rows["pass"] = pose[lo]
            rows["moving"] = 1
            for sig, idx in zip(signals, [8, 17, 9, 18, 12, 21]):
                axis = 0 if "front" in sig else 1
                rows[sig] = np.interp(t[w], rx[g, axis], d[g, idx])
            obs = inverse(model, table, rows)
            if not obs:
                continue
            width = 0.005  # preregistered from the left protocol, not estimated on the right holdout
            values = design(rows, {"start_s": [r["start_s"] for r in obs]}, width)
            for r, (z, known) in zip(obs, values):
                if not known:
                    continue
                r.update(
                    file=name,
                    trial_mode=int(mode[lo]),
                    pattern=int(s[lo] >> 8 & 3),
                    z=z,
                )
                stats.append(r)

    def cats(r):
        return (
            "extend"
            if r["radial_speed_m_s"] > 0.01
            else "retract"
            if r["radial_speed_m_s"] < -0.01
            else "other"
        )

    train = [r for r in stats if r["block"] < 6 and cats(r) != "other"]
    # Repeats contribute within their bin and cannot give extra total weight to the same pose/axis/direction.
    cell = [(r["block"], r["axis"], cats(r)) for r in train]
    cnt = Counter(cell)
    w = np.array([cnt[g] ** -0.5 for g in cell])
    A = np.array([[1, r["z"]] for r in train])
    y = np.array(
        [r["residual_nm"] * (1 if r["axis"] == "front" else -1) for r in train]
    )
    b = least_squares(
        lambda b: w * (A @ b - y), [0, 1], bounds=([-np.inf, 0], [np.inf, np.inf])
    ).x
    hold = [r for r in stats if r["block"] == 6]
    scores = {}
    for r in stats:
        r["corrected_residual_nm"] = r["residual_nm"] - (b[0] + b[1] * r["z"]) * (
            1 if r["axis"] == "front" else -1
        )
    for direction in ["extend", "retract", "other", "all"]:
        scores[direction] = {}
        for joint in ("front", "rear"):
            z = [
                r
                for r in hold
                if r["axis"] == joint and (direction == "all" or cats(r) == direction)
            ]
            if z:
                scores[direction][joint] = dict(
                    n=len(z),
                    baseline=np.sqrt(np.mean([r["residual_nm"] ** 2 for r in z])),
                    corrected=np.sqrt(
                        np.mean([r["corrected_residual_nm"] ** 2 for r in z])
                    ),
                )
    dump_rows(out / "dynamic_residual_windows.csv", stats)
    direction = dict(
        bias_nm=b[0],
        amplitude_nm=b[1],
        width_rad=0.005,
        width_source="fixed from left; right-specific amplitudes",
        fit_windows=len(train),
        holdout_scores=scores,
    )
    result["direction_check"] = direction
    result["holdout_step_replay"] = heldout_steps(folder, out, result, table, pars)
    return direction


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("folder", "cad", "out"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    folder, cad, out = args.folder, args.cad, args.out
    out.mkdir(exist_ok=True, parents=True)
    holds = []
    sweeps = []
    sliding = []
    ramps = []
    sources = []
    for name in GAS_RUNS:
        old = [len(x) for x in [holds, sweeps, sliding, ramps]]
        collect(name, folder, holds, sweeps, sliding, ramps, side="right")
        count = np.array([len(x) for x in [holds, sweeps, sliding, ramps]]) - old
        sources.append(
            dict(
                source=name,
                sha256=fingerprint(folder / (name + ".csv")),
                static=int(count[0]),
                freq_windows=int(count[1]),
                steady_dynamic=int(count[2]),
                breakaway=int(count[3]),
            )
        )
    dump_rows(out / "capture_inventory.csv", sources)
    dump_rows(out / "breakaway.csv", ramps)
    friction = no_spring_friction(folder, out, side="right")
    spring, table, no_wheel = spring_fit(folder, cad, holds, out, side="right")
    spring.update(static_checks(out))
    params = {
        j: dict(
            moving_coulomb_nm=z["coulomb_nm"], viscous_nm_s_rad=z["viscous_nm_s_rad"]
        )
        for j, z in friction.items()
    }
    visc = damping(sliding, table, spring, params, side="right")
    # Sweep identification uses total logged command as plant input. Filter against unused excitation patterns.
    grid = pd_candidates(sweeps, out)
    train = [r for r in grid if r["split"] == "train"]
    base = next(r for r in train if (r["kp"], r["kd"]) == (40, 2))
    # Select on training poses only. Limit growth in worst-case incremental torque
    # to 25 percent of baseline; allow at most unit peak gain within the observed band.
    eligible = [
        r
        for r in train
        if r["dynamic_nm_012"] <= 1.25 * base["dynamic_nm_012"]
        and r["peak"] <= max(1, base["peak"])
    ]
    pick = min(eligible, key=lambda r: r["error"])
    kp, kd = pick["kp"], pick["kd"]
    pd_check = [r for r in grid if (r["kp"], r["kd"]) in [(40, 2), (kp, kd), (52, 2.5)]]
    envelope = torque_envelope(folder, kp, kd, GAS_RUNS, 12)
    drive = fit_drive(read_segments(folder, "right", trials=(3,)))
    obs = list(projections(folder, no_wheel, "right"))
    inertia = {}
    for j, fr in friction.items():
        band = [
            r
            for r in obs
            if r["joint"] == j
            and r["time_s"] in (16, 19, 21)
            and r["angle_amplitude_rad"] >= 0.005
        ]
        inertia[j] = {
            str(ms): fit(
                band, "n", ms, [fr["viscous_nm_s_rad"], fr["coulomb_nm"]], False
            )
            for ms in (-0.006, 0.0, 0.006)
        }
    result = dict(
        friction=friction,
        spring=spring,
        damper=visc,
        no_wheel_armature=inertia,
        drive=dict(zip(friction, drive)),
        pd_candidate=dict(
            kp=kp,
            kd=kd,
            fit_set="poses 0–5; pose 6 solely for reporting",
            selection="least training error under 1.25x baseline incremental torque; observed-band peak <= max(1,baseline)",
        ),
        pd_comparison=pd_check,
        pd_fixed_trace=envelope,
        source_no_spring=dict(
            file=COLD_RUN, sha256=fingerprint(folder / (COLD_RUN + ".csv"))
        ),
    )
    result["direction_check"] = right_direction_check(folder, cad, out, result)
    (out / "identification.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf8"
    )
    print(
        json.dumps(
            dict(
                friction=friction,
                spring=spring,
                damper=visc,
                pd=pd_check,
                envelope=envelope,
            ),
            ensure_ascii=False,
        )
    )


if __name__ == "__main__":
    main()
