"""Identify the fixed, spring-equipped left leg from raw VOFA CSV and the paired no-spring grid."""

import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path
import tempfile

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import Delaunay

from bench_model import prepare, set_pose
from replay_spring_off_1128 import firmware_to_cad, geometry

Q, V, TAU, CMD, REF = [8, 17], [9, 18], [12, 21], [11, 20], [7, 16]
J = ["left_front", "left_rear"]
FREQ = np.arange(1.0, 4.51, 0.5)
NAMES = [
    "左腿_带气弹簧_测试1_基线与工作点1",
    "左腿_带气弹簧_测试2_工作点2和3_完整复测",
    "left3",
    "left3_new",
]


def records(p):
    with p.open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def dump_rows(p, rows):
    with p.open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def signal_data(path):
    d = np.loadtxt(path, delimiter=",", skiprows=1)
    v = d[:, :6].astype(np.int64)
    t = (v[:, 1] * 65536 + v[:, 2]) * 1e-6
    return (
        d,
        t,
        v[:, 3] & 15,
        v[:, 3] >> 10 & 7,
        v[:, 3] >> 8 & 3,
        v[:, 3] >> 13 & 1,
        v[:, 4] >> 8,
        v[:, 4] & 255,
        v[:, 5],
    )


def collect(name, folder, holds, sweeps, sliding, ramps, side="left"):
    mask = 12 if side == "right" else 3
    feedback_flags = mask | (mask << 12) | 0xC0
    d, t, state, phase, axis, neg, point, mode, flags = signal_data(
        folder / (name + ".csv")
    )
    if side == "right":
        # Unwrap each axis relative to its CAD assembly branch. Raw right rear is near -pi.
        d[:, 17] = d[:, 8] - ((d[:, 8] - d[:, 17] + np.pi) % (2 * np.pi) - np.pi)
    static = (state == 4) & (mode == 14)
    for visit in np.unique(point[static]):
        ix = np.flatnonzero(static & (point == visit))
        local = t[ix] - t[ix[0]]
        direction = 1 if (visit - 7) % 2 else -1
        pre = ix[(local >= 1.7) & (local < 2.7)]
        if not len(pre):
            continue
        for j in range(len(ix) - 1, 239, -10):
            w = ix[np.searchsorted(local, local[j] - 0.5) : j + 1]
            if local[j] < 4.1:
                break
            if (
                len(w) < 240
                or np.ptp(t[w]) < 0.49
                or np.any(np.diff(t[w]) > 0.0041)
                or np.any(np.diff(t[w]) <= 0)
            ):
                continue
            if not np.all((flags[w] & feedback_flags) == feedback_flags) or np.any(
                flags[w] & 256
            ):
                continue
            y = d[w]
            if (
                np.ptp(y[:, REF], axis=0).max() > 0.0003
                or abs(y[:, V]).max() >= 0.08
                or np.ptp(y[:, Q], axis=0).max() > 0.003
                or np.std(y[:, TAU], axis=0).max() > 0.2
            ):
                continue
            q = np.mean(y[:, Q], axis=0)
            # Verify measured approach relative to the actual plateau, not its nominal target.
            if np.max(direction * (q[0] - q[1] - d[pre, 8] + d[pre, 17])) >= 0.02:
                holds.append(
                    (name, int(visit), direction, q, np.mean(y[:, TAU], axis=0))
                )
            break
    dynamic = (state == 4) & (mode != 14)
    for p, m, a, n in np.unique(
        np.stack([point[dynamic], mode[dynamic], axis[dynamic], neg[dynamic]], 1),
        axis=0,
    ):
        k = dynamic & (point == p) & (mode == m) & (axis == a) & (neg == n)
        e = np.flatnonzero(k & (phase == 2))
        if not len(e):
            continue
        if m == 8 and np.any(k & (phase == 4)):
            j = TAU[a]
            pre = np.flatnonzero(
                k & (phase == 1) & (t >= t[e[0]] - 0.25) & (t < t[e[0]])
            )
            if len(pre) > 20:
                hold = np.median(d[pre, j])
                ramps.append(
                    dict(
                        source=name,
                        pose=int(p),
                        axis=int(a),
                        direction=1 - 2 * int(n),
                        hold_nm=hold,
                        incremental_feedback_nm=np.median(d[e[-3:], j]) - hold,
                    )
                )
        complete = not np.any(k & (phase == 6)) and not np.any(flags[e] & 256)
        if m in (9, 10, 11) and a < 2 and complete:
            # Median short steady-moving intervals; reject accelerations and sparse packets.
            for j in range(0, len(e) - 50, 50):
                w = e[j : j + 50]
                y = d[w]
                if (
                    np.max(np.diff(t[w])) > 0.003
                    or np.min(np.diff(t[w])) <= 0
                    or np.any((flags[w] & mask) != mask)
                ):
                    continue
                vel = np.mean(y[:, V], axis=0)
                acc = (np.mean(y[-10:, V], 0) - np.mean(y[:10, V], 0)) / 0.08
                if (
                    abs(vel[a]) < 0.12
                    or max(abs(acc)) > 1.5
                    or np.max(np.std(y[:, V], axis=0)) > 0.09
                ):
                    continue
                if side == "right" and int(p) == 4 and int(a) == 1 and int(m) == 9:
                    # This incomplete low-speed evidence is separately accounted for in the source ledger.
                    continue
                sliding.append(
                    (name, int(p), np.mean(y[:, Q], 0), vel, np.mean(y[:, TAU], 0))
                )
        if m != 1 or not complete or t[e[-1]] - t[e[0]] < 23.85:
            continue
        u = t[e] - t[e[0]]
        for hz in FREQ:
            center = (hz - 0.5) / 0.1875
            w = e[abs(u - center) <= 1.25]
            if (
                len(w) < 1100
                or np.max(np.diff(t[w])) > 0.05
                or np.any((flags[w] & mask) != mask)
            ):
                continue
            tt = t[w] - t[e[0]]
            angle = 2 * np.pi * (0.5 * tt + 0.5 * 0.1875 * tt**2)
            win = 0.5 + 0.5 * np.cos((tt - center) * np.pi / 1.25)
            X = np.stack(
                [np.ones(len(w)), tt - center, np.cos(angle), np.sin(angle)], 1
            )
            y = d[w][:, REF + Q + CMD]
            beta = np.linalg.lstsq(X * win[:, None], y * win[:, None], rcond=None)[0]
            c = beta[2] - 1j * beta[3]
            snr = np.linalg.norm(c[2:4]) / max(
                1e-8,
                np.sqrt(
                    2
                    * np.mean((win[:, None] * (y - X @ beta))[:, 2:4] ** 2)
                    / np.mean(win**2)
                ),
            )
            if snr >= 1.8:
                sweeps.append((name, int(p), int(a), float(hz), c, snr))


def spring_fit(folder, cad, holds, out, side="left"):
    joints = [side + "_front", side + "_rear"]
    import xml.etree.ElementTree as ET

    source = "1939_无簧静态网格.csv" if side == "right" else "1739_无簧静态网格.csv"
    offdata = [r for r in records(folder / source) if r["accepted"] in ("1", "True")]
    models = {}
    for sign in (-1, 1):
        rs = [
            r
            for r in offdata
            if int(r.get("approach_delta_sign", r.get("approach"))) == sign
        ]
        q = np.array([[float(r[j + "_q_rad"]) for j in ["front", "rear"]] for r in rs])
        y = np.array([[float(r[j + "_tau_nm"]) for j in ["front", "rear"]] for r in rs])
        if side == "right":
            q[:, 1] = q[:, 0] - ((q[:, 0] - q[:, 1] + np.pi) % (2 * np.pi) - np.pi)
        models[sign] = (Delaunay(q), q, y)
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        for on in [0, 1]:
            p = tmp / f"{on}.xml"
            prepare(cad, p, bool(on))
            root = ET.parse(p)
            # Wheel mass cancels in the static difference. Use a negligible wheel for
            # the moving-leg sensitivity calculation, keeping its coordinate frames.
            for body in root.findall(".//body"):
                if body.get("name", "").endswith("_drive_wheel"):
                    elem = body.find("inertial")
                    elem.set("mass", "0.000001")
                    elem.set("diaginertia", "1e-9 1e-9 1e-9")
                    elem.attrib.pop("fullinertia", None)
            root.write(p, encoding="utf8")
        off, on = [mj.MjModel.from_xml_path(str(tmp / f"{i}.xml")) for i in (0, 1)]
    zero = geometry(off, side)

    def at(m, q):
        dat = mj.MjData(m)
        _, tan = set_pose(m, dat, joints, firmware_to_cad(q, zero))
        return dat, tan

    rows = []
    for name, visit, sign, q, tau in holds:
        tri, x, y = models[sign]
        cell = int(tri.find_simplex(q))
        if cell < 0:
            continue
        ids = tri.simplices[cell]
        b = tri.transform[cell, :2] @ (q - tri.transform[cell, 2])
        w = np.r_[b, 1 - b.sum()]
        radius = np.max(np.linalg.norm(x[ids] - q, axis=1))
        if radius > 0.12:
            continue
        try:
            d0, T0 = at(off, q)
            d1, T1 = at(on, q)
        except ValueError:
            continue
        slide = on.joint(side + "_spring_barrel_joint")
        h = T1[slide.dofadr[0]]
        gravity = T1.T @ d1.qfrc_bias - T0.T @ d0.qfrc_bias
        delta = gravity + tau - (w @ y[ids])
        if np.linalg.norm(h) < 0.02:
            continue
        force = h @ delta / (h @ h)
        rows.append(
            dict(
                file=name,
                visit=visit,
                row=(visit - 7) // 20,
                column=((visit - 7) // 2) % 10,
                approach=sign,
                extension_mm=1000 * d1.qpos[slide.qposadr[0]],
                force_n=force,
                jf=h[0],
                jr=h[1],
                axis_residual_nm=np.linalg.norm(delta - h * force) / np.sqrt(2),
                radius_rad=radius,
            )
        )
    dump_rows(out / "spring_matches.csv", rows)

    def arr(k):
        return np.array([r[k] for r in rows])

    x = arr("extension_mm")
    sg = arr("approach")
    f = arr("force_n")
    vid = arr("visit")
    cols = arr("column")
    design = np.stack([np.ones(len(x)), x / 1000, sg], 1)

    def fit(keep):
        weight = np.array([1 / np.sqrt(sum(vid[keep] == i)) for i in vid[keep]])
        return least_squares(
            lambda b: weight * (design[keep] @ b - f[keep]),
            [500, -2500, 5],
            loss="soft_l1",
            f_scale=12,
        ).x

    allrows = np.ones(len(x), bool)
    b = fit(allrows)
    err = []
    for c in np.unique(cols):
        k = cols == c
        err.extend(design[k] @ fit(~k) - f[k])
    # tabulate the kinematics along differential angle for moving windows
    delt = np.linspace(-2.91, -1.47, 130)
    lookup = []
    for diff in delt:
        mean = 1.75
        q = np.array([mean + diff / 2, mean - diff / 2])
        q90 = q + 0.15
        try:
            d, T = at(on, q)
            d90, T90 = at(on, q90)
        except ValueError:
            continue
        slide = on.joint(side + "_spring_barrel_joint")
        g = -T.T @ d.qfrc_bias
        g90 = -T90.T @ d90.qfrc_bias
        lookup.append(
            [
                diff,
                d.qpos[slide.qposadr[0]],
                *T[slide.dofadr[0]],
                *g,
                *((g90 - np.cos(0.15) * g) / np.sin(0.15)),
            ]
        )
    return (
        dict(
            n=len(f),
            unique_visit=len(set(vid)),
            range_mm=[min(x), max(x)],
            intercept_extension0_n=b[0],
            slope_n_per_m=b[1],
            direction_half_n=b[2],
            holdout_column_rmse_n=np.sqrt(np.mean(np.square(err))),
            median_axis_residual_nm=np.median(arr("axis_residual_nm")),
        ),
        np.array(lookup),
        off,
    )


def damping(sliding, table, spring, params, side="left"):
    # Project out the static term and motor-side kinetic losses. Estimate the
    # directional intercept with c so that Coulomb hysteresis does not become viscous loss.
    obs = []
    for file, p, q, v, tau in sliding:
        diff = q[0] - q[1]
        if not table[0, 0] < diff < table[-1, 0]:
            continue
        extension, j0, j1, g0, g1, gs0, gs1 = [
            np.interp(diff, table[:, 0], col) for col in table[:, 1:].T
        ]
        h = np.array([j0, j1])
        theta = np.mean(q) - 1.75
        g = np.cos(theta) * np.array([g0, g1]) + np.sin(theta) * np.array([gs0, gs1])
        speed = -h @ v
        if abs(speed) < 0.005:
            continue
        # A stationary hip can produce unknown static friction; use the moving joint alone.
        j = np.argmax(abs(v))
        key = [side + "_front", side + "_rear"][j]
        motor = params[key]
        fr = (
            motor["moving_coulomb_nm"] * np.sign(v[j])
            + motor["viscous_nm_s_rad"] * v[j]
        )
        axial = (tau[j] - g[j] - fr) / h[j]
        residual = (
            axial
            - spring["intercept_extension0_n"]
            - spring["slope_n_per_m"] * extension
        )
        obs.append((p, speed, residual, j))
    obs = np.array(obs)
    p, s, y, j = obs.T

    def model(k):
        A = np.stack([np.ones(len(s)), np.sign(s), -s], 1)
        weight = np.array([np.sum(p[k] == i) ** -0.5 for i in p[k]])
        return np.linalg.lstsq(A[k] * weight[:, None], y[k] * weight, rcond=None)[0]

    b = model(p != 6)
    u = p == 6
    fits = {str(i): float(model((p != 6) & (p != i))[2]) for i in np.unique(p[p != 6])}
    W = np.array([np.sum(p[~u] == i) ** -0.5 for i in p[~u]])
    A0 = np.stack([np.ones(sum(~u)), np.sign(s[~u])], 1)
    static_coeff = np.linalg.lstsq(A0 * W[:, None], y[~u] * W, rcond=None)[0]
    return dict(
        steady_windows=len(p),
        speed_m_s=np.quantile(s, [0, 1]).tolist(),
        candidate_c=float(b[2]),
        leave_training_pose_out_c=fits,
        holdout_windows=int(sum(u)),
        pose6_rmse_with_c=np.sqrt(
            np.mean((y[u] - b[0] - b[1] * np.sign(s[u]) + b[2] * s[u]) ** 2)
        ),
        pose6_rmse_refit_without_c=np.sqrt(
            np.mean(
                (
                    y[u]
                    - np.column_stack([np.ones(sum(u)), np.sign(s[u])]) @ static_coeff
                )
                ** 2
            )
        ),
    )


def pd_candidates(sweeps, out):
    groups = defaultdict(dict)
    for name, p, a, h, c, snr in sweeps:
        groups[name, p, h][a] = c
    plants = []
    vrows = []
    for (name, p, h), cs in groups.items():
        if not {0, 1} <= set(cs):
            continue
        cmd = np.stack([cs[j][4:] for j in (0, 1)], 1)
        q = np.stack([cs[j][2:4] for j in (0, 1)], 1)
        if np.linalg.cond(cmd) > 15:
            continue
        P = q @ np.linalg.inv(cmd)
        errors = [
            np.linalg.norm(P @ c[4:] - c[2:4]) / np.linalg.norm(c[2:4])
            for a, c in cs.items()
            if a >= 2
        ]
        if not errors:
            continue
        vrows.append(
            dict(
                file=name, pose=p, hz=h, cross_pattern_relative_error=np.median(errors)
            )
        )
        if np.median(errors) <= 0.6:
            plants.append((name, p, h, P))
    dump_rows(out / "frequency_validation.csv", vrows)
    if not plants:
        raise ValueError("No validated frequency windows")
    rows = []
    for kp in [40, 44, 48, 52, 56, 60]:
        for kd in [2, 2.25, 2.5, 2.75, 3]:
            for lab in ["train", "pose6"]:
                metrics = defaultdict(list)
                for name, p, h, P in plants:
                    if (p == 6) != (lab == "pose6"):
                        continue
                    # Ideal PD sampled in the observed low frequency band; plant uses total issued
                    # torque and therefore includes motor response. Input is position reference.
                    identity = np.eye(2)
                    D = kp + 1j * 2 * np.pi * h * kd
                    T = np.linalg.solve(identity + P * D, kp * P)
                    U = kp * identity - D * T
                    metrics[p].append(
                        (
                            np.linalg.norm(identity - T) / np.sqrt(2),
                            np.linalg.svd(T, compute_uv=False)[0],
                            0.12 * np.max(np.sum(abs(U), axis=1)),
                        )
                    )
                if not metrics:
                    continue
                rows.append(
                    dict(
                        kp=kp,
                        kd=kd,
                        split=lab,
                        n=sum(map(len, metrics.values())),
                        poses=len(metrics),
                        error=np.mean(
                            [np.mean(np.array(x)[:, 0]) for x in metrics.values()]
                        ),
                        peak=max(max(y[1] for y in x) for x in metrics.values()),
                        dynamic_nm_012=max(
                            max(y[2] for y in x) for x in metrics.values()
                        ),
                    )
                )
    dump_rows(out / "pd_candidates.csv", rows)
    return rows


def no_spring_friction(folder, out, side="left"):
    """Match opposite travel at the same measured pose, speed setting and temperature."""
    from replay_spring_off_1128 import locate

    paths = {
        1739: "左腿_无气弹簧_静态网格与基线动态",
        1818: "左腿_无气弹簧_多姿态动态初测",
        1841: "左腿_无气弹簧_多姿态动态补测",
    }
    bins = defaultdict(lambda: [[], []])
    if side == "right":
        paths = {1939: "右腿_无气弹簧_静态网格与多姿态动态"}
    mask = 12 if side == "right" else 3
    feedback_flags = mask | (mask << 12) | 0xC0
    segments = locate(folder, side, (5,))
    for source, name in paths.items():
        seg = [z for z in segments if z[0] == source and z[5] < 2]
        if not seg:
            continue
        with (folder / (name + ".csv")).open("rb") as file:
            current = 0
            for _, start, end, p, trial, a, sign in sorted(seg):
                while current < start - 1:
                    next(file)
                    current += 1
                rows = [next(file) for _ in range(end - start + 1)]
                current = end
                d = np.loadtxt(rows, delimiter=",")
                v = d[:, :6].astype(int)
                mode = v[:, 4] % 256
                k = (
                    ((v[:, 3] & 15) == 4)
                    & ((v[:, 3] >> 10 & 7) == 2)
                    & ((v[:, 5] & feedback_flags) == feedback_flags)
                    & ((v[:, 5] & 256) == 0)
                )
                time = (v[:, 1] * 65536 + v[:, 2]) * 1e-6
                for i in np.flatnonzero(k):
                    if (
                        i < 3
                        or i + 3 >= len(d)
                        or not k[i - 3 : i + 4].all()
                        or np.max(np.diff(time[i - 3 : i + 4])) > 0.003
                    ):
                        continue
                    vel = d[i - 3 : i + 4, V[a]]
                    if (
                        abs(vel[3]) < 0.08
                        or np.ptp(vel) > 0.09
                        or min(vel) * max(vel) <= 0
                    ):
                        continue
                    key = (
                        a,
                        p,
                        mode[i],
                        *np.rint(d[i, Q] / 0.025),
                        round(d[i, 14 + 9 * a] / 3),
                    )
                    bins[key][int(vel[3] > 0)].append((abs(vel[3]), d[i, TAU[a]]))
    rows = []
    for (a, p, *_), (minus, plus) in bins.items():
        if min(len(minus), len(plus)) < 5:
            continue
        n, m = np.median(minus, axis=0), np.median(plus, axis=0)
        if abs(m[0] - n[0]) <= 0.1:
            rows.append(
                dict(
                    axis=a,
                    pose=p,
                    speed=(m[0] + n[0]) / 2,
                    half_difference=(m[1] - n[1]) / 2,
                )
            )
    dump_rows(out / "friction_pairs.csv", rows)
    result = {}
    for a, j in enumerate([side + "_front", side + "_rear"]):
        data = np.array(
            [
                [r["pose"], r["speed"], r["half_difference"]]
                for r in rows
                if r["axis"] == a
            ]
        )
        pose, speed, y = data.T
        A = np.stack([np.ones(len(y)), speed], 1)
        b = np.linalg.lstsq(A[pose != 6], y[pose != 6], rcond=None)[0]
        result[j] = dict(
            coulomb_nm=b[0],
            viscous_nm_s_rad=b[1],
            fit_bins=int(sum(pose != 6)),
            holdout_bins=int(sum(pose == 6)),
            fit_rmse_nm=float(np.sqrt(np.mean((A[pose != 6] @ b - y[pose != 6]) ** 2))),
            holdout_rmse_nm=float(
                np.sqrt(np.mean((A[pose == 6] @ b - y[pose == 6]) ** 2))
            )
            if any(pose == 6)
            else None,
        )
    return result


def torque_envelope(folder, kp, kd, names=NAMES, mask=3):
    rows = []
    for name in names:
        d, _, state, phase, _, _, pt, mode, flags = signal_data(
            folder / (name + ".csv")
        )
        k = (
            (state == 4)
            & (phase == 2)
            & np.isin(mode, [1, 3, 9, 10, 11])
            & ((flags & mask) == mask)
        )
        if not np.any(k):
            continue
        # Fixed-trace sensitivity: retain the recorded feedforward and change only diagonal PD.
        err = (d[k][:, REF] - d[k][:, Q] + np.pi) % (2 * np.pi) - np.pi
        new = d[k][:, [10, 19]] + (kp - 40) * err - (kd - 2) * d[k][:, V]
        rows.append(
            dict(
                file=name,
                n=int(sum(k)),
                measured_peak_nm=float(abs(d[k][:, CMD]).max()),
                projected_peak_nm=float(abs(new).max()),
                projected_above_40=int(sum(np.any(abs(new) > 40, axis=1))),
            )
        )
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("cad", type=Path)
    ap.add_argument("out", type=Path)
    args = ap.parse_args()
    folder, cad, out = args.folder, args.cad, args.out
    out.mkdir(exist_ok=True, parents=True)
    base = json.loads(
        (folder / "无簧漂移复核_1128" / "无簧四髋参数.json").read_text(
            encoding="utf-8-sig"
        )
    )["measured"]
    holds = []
    sweeps = []
    sliding = []
    ramps = []
    for name in NAMES:
        collect(name, folder, holds, sweeps, sliding, ramps)
    # Old failed test 2 contributes its static plateaus; do not contaminate new dynamics.
    collect("左腿_带气弹簧_测试2_旧版中断_含静态网格", folder, holds, [], [], [])
    friction = no_spring_friction(folder, out)
    spring, lookup, off_model = spring_fit(folder, cad, holds, out)
    params = {
        j: dict(
            moving_coulomb_nm=z["coulomb_nm"], viscous_nm_s_rad=z["viscous_nm_s_rad"]
        )
        for j, z in friction.items()
    }
    visc = damping(sliding, lookup, spring, params)
    dump_rows(out / "breakaway.csv", ramps)
    pd_candidates(sweeps, out)
    from bench_inertia_crosscheck import projections, fit

    projections_off = list(projections(folder, off_model, "left"))
    inertia = {}
    for j, fr in friction.items():
        selected = [
            r
            for r in projections_off
            if r["joint"] == j
            and r["time_s"] in (16, 19, 21)
            and r["angle_amplitude_rad"] >= 0.005
        ]
        inertia[j] = {
            str(shift): fit(
                selected, "n", shift, [fr["viscous_nm_s_rad"], fr["coulomb_nm"]], False
            )
            for shift in (-0.006, 0.0, 0.006)
        }
    legacy = records(
        folder / "11291543_分析" / "gas_spring_interpolation_diagnostic.csv"
    )
    legacy = [
        r
        for r in legacy
        if spring["range_mm"][0] <= float(r["slide_mm"]) <= spring["range_mm"][1]
    ]
    x = np.array([float(r["slide_mm"]) / 1000 for r in legacy])
    y = np.array([float(r["apparent_axial_force_n"]) for r in legacy])
    sign = np.array([int(r["approach"]) for r in legacy])
    residual = spring["intercept_extension0_n"] + spring["slope_n_per_m"] * x - y
    spring["legacy_sessions_check"] = dict(
        n=len(y),
        center_only_rmse_n=float(np.sqrt(np.mean(residual**2))),
        directional_rmse_n=float(
            np.sqrt(np.mean((residual + spring["direction_half_n"] * sign) ** 2))
        ),
    )
    result = dict(
        no_wheel_armature=inertia,
        friction_refit=friction,
        pd_candidate=dict(
            kp=52,
            kd=2.5,
            scope="off-ground wheel-removed bench; unverified on hardware",
        ),
        pd_fixed_trace=torque_envelope(folder, 52, 2.5),
        no_spring_prior={j: base[j] for j in ("left_front", "left_rear")},
        spring=spring,
        damper=visc,
    )
    (out / "identification.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf8"
    )
    print(spring, visc, flush=True)


if __name__ == "__main__":
    main()
