"""Frozen left-leg validation. 'predict' precedes the experiment; 'score' never refits the model."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from bench_model import prepare, set_pose
from replay_spring_off_1128 import firmware_to_cad, geometry

JOINTS = ["left_front", "left_rear"]
HEADER = (
    Path(__file__).resolve().parents[2] / "UserApp/robot/motor_sysid/validation_path.h"
)
GAINS = [(40, 2), (52, 2.5), (52, 2.5), (40, 2)]
DT = 0.001
PERIOD = 0.002
SIGN = np.array([1.0, -1.0])
COLUMNS = "pass,t_s,moving,ref_front_rad,ref_rear_rad,pred_front_rad,pred_rear_rad,pred_front_rad_s,pred_rear_rad_s,pred_front_nm,pred_rear_nm,pred_x_m,pred_down_m"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def firmware_reference(compiler, protocol="path", block=1):
    # Evaluate the exact firmware path rather than maintaining a second set of waypoints.
    with tempfile.TemporaryDirectory() as tmp:
        c = Path(tmp) / "reference.c"
        exe = c.with_suffix(".exe")
        header = (
            "radial_validation_path.h" if protocol == "radial" else "validation_path.h"
        )
        evaluate = (
            f"RadialValidationPath(us*1e-6f, {block}u)"
            if protocol == "radial"
            else "ValidationPath(us*1e-6f)"
        )
        c.write_text(
            r"""#include <stdio.h>
#include "PATH_HEADER"
int main(void) {
    for (unsigned us=0; us<kPathBlockUs; us+=2000u) {
        ValidationPose p=EVALUATE_PATH;
        printf("%.6f,%.9f,%.9f,%u\n", us*1e-6, kPathCenterM+p.length_offset_m, kPathSwingRad+p.swing_offset_rad, (unsigned)p.moving);
    }
    return 0;
}""".replace("PATH_HEADER", header).replace("EVALUATE_PATH", evaluate),
            encoding="ascii",
        )
        subprocess.run(
            [
                compiler,
                "-std=c11",
                "-O2",
                "-I",
                str(HEADER.parent),
                str(c),
                "-o",
                str(exe),
            ],
            check=True,
        )
        values = np.loadtxt(
            subprocess.check_output([str(exe)]).splitlines(), delimiter=","
        )
    t, length, swing, moving = values.T
    half = -np.arccos((length**2 + 0.210**2 - 0.248**2) / (2 * 0.210 * length))
    mean = np.pi / 2 + swing
    return t, np.column_stack([mean + half, mean - half]), moving


def cad_table(cad, side="left"):
    with tempfile.TemporaryDirectory() as tmp:
        p = Path(tmp) / "on.xml"
        prepare(cad, p, installed=True)
        tree = ET.parse(p)
        for wheel_side in ["left", "right"]:
            it = tree.find(f".//body[@name='{wheel_side}_drive_wheel']/inertial")
            it.set("mass", "1e-6")
            it.set("diaginertia", "1e-9 1e-9 1e-9")
            it.attrib.pop("fullinertia", None)
        tree.write(p, encoding="utf-8")
        model = mj.MjModel.from_xml_path(str(p))
    joints = [side + "_front", side + "_rear"]
    zero = geometry(model, side)
    slide = model.joint(side + "_spring_barrel_joint")
    rows = []
    for delta in np.linspace(-2.91, -1.42, 250):
        state = []
        for mean in [np.pi / 2, np.pi / 2 + 0.15]:
            data = mj.MjData(model)
            try:
                _, T = set_pose(
                    model, data, joints, firmware_to_cad(mean + SIGN * delta / 2, zero)
                )
            except ValueError:
                break
            mass = np.zeros((model.nv, model.nv))
            mj.mj_fullM(model, data, mass)
            state.append(
                (
                    T.T @ mass @ T,
                    -T.T @ data.qfrc_bias,
                    data.qpos[slide.qposadr[0]],
                    T[slide.dofadr[0]],
                )
            )
        if len(state) != 2:
            continue
        mass, g, extension, h = state[0]
        gs = (state[1][1] - np.cos(0.15) * g) / np.sin(0.15)
        rows.append([delta, mass[0, 0], mass[0, 1], mass[1, 1], *g, *gs, extension, *h])
    table = np.asarray(rows)
    if len(table) < 50 or np.max(np.diff(table[:, 0])) > 0.0061:
        raise ValueError("CAD assembly gap")
    return np.column_stack([table, np.gradient(table[:, 1:4], table[:, 0], axis=0)])


def wheel(q):
    delta = (q[..., 0] - q[..., 1] + np.pi) % (2 * np.pi) - np.pi
    length = 0.210 * np.cos(delta / 2) + np.sqrt(
        0.248**2 - (0.210 * np.sin(delta / 2)) ** 2
    )
    swing = q[..., 1] + delta / 2 - np.pi / 2
    return np.stack([length * np.sin(swing), length * np.cos(swing)], axis=-1)


class Leg:
    def __init__(self, table, pars):
        self.table = table
        self.dx = table[1, 0] - table[0, 0]
        self.fc = np.array(pars["coulomb"])
        self.b = np.array(pars["viscous"])
        self.f0, self.slope = pars["spring"]
        self.lag = np.array(pars["lag_s"])
        self.delay = np.array(pars["delay_s"])
        # Exact delayed drive impulse within a 1 ms step, assuming delay < dt.
        if np.any(self.delay >= DT):
            raise ValueError("capture drive delay exceeds internal step")
        self.exp0 = np.exp(-self.delay / self.lag)
        self.exp1 = np.exp(-(DT - self.delay) / self.lag)

    def coefficients(self, q):
        delta = (q[0] - q[1] + np.pi) % (2 * np.pi) - np.pi
        u = (delta - self.table[0, 0]) / self.dx
        if not 0 <= u < len(self.table) - 1:
            raise ValueError(f"pose outside CAD table: delta={delta:.4f}")
        i = int(u)
        a = self.table[i] + (u - i) * (self.table[i + 1] - self.table[i])
        angle = q[1] + delta / 2 - np.pi / 2
        load = (
            math.cos(angle) * a[4:6]
            + math.sin(angle) * a[6:8]
            + a[9:11] * (self.f0 + self.slope * a[8])
        )
        return a, load

    def advance(self, q, v, motor, previous_cmd, cmd):
        a, load = self.coefficients(q)
        mid = previous_cmd + (motor - previous_cmd) * self.exp0
        end = cmd + (mid - cmd) * self.exp1
        tau = (
            previous_cmd * self.delay
            + cmd * (DT - self.delay)
            + self.lag * (motor - end)
        ) / DT
        da, db, dc = a[11:14]
        v0, v1 = v
        dv = np.array([da * v0 + db * v1, db * v0 + dc * v1])
        coriolis = (v0 - v1) * dv - 0.5 * (v @ dv) * SIGN
        m00, m01, m11 = a[1:4] / DT
        rhs = (
            np.array([m00 * v0 + m01 * v1, m01 * v0 + m11 * v1]) + tau - load - coriolis
        )
        # Implicit 2-axis Coulomb friction. Enumerate sticking/sliding cases.
        A = m00 + self.b[0]
        B = m11 + self.b[1]
        f0, f1 = self.fc
        r0, r1 = rhs
        if abs(r0) <= f0 and abs(r1) <= f1:
            vnew = np.zeros(2)
        else:
            x = np.sign(r0) * max(abs(r0) - f0, 0) / A
            y = np.sign(r1) * max(abs(r1) - f1, 0) / B
            if abs(r1 - m01 * x) <= f1:
                vnew = np.array([x, 0.0])
            elif abs(r0 - m01 * y) <= f0:
                vnew = np.array([0.0, y])
            else:
                det = A * B - m01 * m01
                for sx, sy in [(1, 1), (1, -1), (-1, 1), (-1, -1)]:
                    x = (B * (r0 - sx * f0) - m01 * (r1 - sy * f1)) / det
                    y = (A * (r1 - sy * f1) - m01 * (r0 - sx * f0)) / det
                    if sx * x >= 0 and sy * y >= 0:
                        break
                else:
                    raise ArithmeticError("no consistent friction state")
                vnew = np.array([x, y])
        return q + DT * vnew, vnew, end

    def simulate(self, t, ref, bias, gain, q, v, motor, gains=GAINS):
        # Recompute PD from predicted state. q,v,tau are initialized only once per fragment.
        output = np.empty((len(t), 6))
        cmd = motor.copy()
        previous = motor.copy()
        sim_t = t[0]
        for i, when in enumerate(t):
            if when - sim_t > 0.0042:
                raise ValueError("fragment not contiguous")
            while sim_t + DT <= when + 1e-7:
                q, v, motor = self.advance(q, v, motor, previous, cmd)
                previous = cmd
                sim_t += DT
            output[i] = np.r_[q, v, motor]
            kp, kd = gains[int(gain[i]) - 1]
            error = (ref[i] - q + np.pi) % (2 * np.pi) - np.pi
            cmd = np.clip(bias[i] + kp * error - kd * v, -40, 40)
        return output


def predict(args):
    out = args.out
    out.mkdir(parents=True, exist_ok=False)
    fit = json.loads(args.fit.read_text(encoding="utf-8"))
    f = fit["friction_refit"]
    drive = fit["no_spring_prior"]
    pars = dict(
        coulomb=[f[j]["coulomb_nm"] for j in JOINTS],
        viscous=[f[j]["viscous_nm_s_rad"] for j in JOINTS],
        spring=[
            fit["spring"]["intercept_extension0_n"],
            fit["spring"]["slope_n_per_m"],
        ],
        lag_s=[drive[j]["effective_drive"]["time_constant_us"] * 1e-6 for j in JOINTS],
        delay_s=[drive[j]["effective_drive"]["delay_us"] * 1e-6 for j in JOINTS],
    )
    table = cad_table(args.cad)
    np.save(out / "cad_table.npy", table)
    leg = Leg(table, pars)
    protocol = args.protocol
    gains = [(52, 2.5)] * 4 if protocol == "radial" else GAINS
    passes = [firmware_reference(args.cc, protocol, b) for b in range(1, 5)]
    t = np.concatenate([time + 30 * i for i, (time, _, _) in enumerate(passes)])
    ref = np.concatenate([q for _, q, _ in passes])
    move = np.concatenate([moving for _, _, moving in passes])
    gain = np.repeat(np.arange(1, 5), len(passes[0][0]))
    _, bias = leg.coefficients(ref[0])
    bias = np.broadcast_to(bias, ref.shape)
    traj = leg.simulate(t, ref, bias, gain, ref[0], np.zeros(2), bias[0], gains)
    xy = wheel(traj[:, :2])
    mat = np.column_stack([gain, t, move, ref, traj, xy])
    np.savetxt(
        out / "nominal_prediction.csv",
        mat,
        fmt="%.7f",
        delimiter=",",
        header=COLUMNS,
        comments="",
    )
    manifest = dict(
        parameters=pars,
        gains=gains,
        protocol=protocol,
        trial=12 if protocol == "radial" else 11,
        hip_limit_nm=40,
        nominal_bias_nm=bias[0].tolist(),
        fit_sha256=sha(args.fit),
        cad_sha256=sha(args.cad / "wheel_leg_1127_battery.xml"),
        firmware_path_sha256=sha(HEADER),
        table_sha256=sha(out / "cad_table.npy"),
        prediction_sha256=sha(out / "nominal_prediction.csv"),
        assumptions=[
            "fixed base, wheel assembly removed, spring installed",
            "gas-spring hysteresis and damping set to zero as unidentified",
            "no additional shaft inertia; proximal Coulomb friction",
            "nominal starts balanced at commanded center",
        ],
    )
    if protocol == "radial":
        manifest["firmware_radial_sha256"] = sha(
            HEADER.with_name("radial_validation_path.h")
        )
    (out / "frozen_model.json").write_text(
        json.dumps(manifest, indent=2), encoding="utf8"
    )
    print(
        "nominal length range m",
        np.linalg.norm(xy, axis=1).min(),
        np.linalg.norm(xy, axis=1).max(),
        "static bias Nm",
        bias[0],
        "peak motor Nm",
        abs(traj[:, 4:]).max(),
    )


def score(args):
    out = args.out
    manifest = json.loads((out / "frozen_model.json").read_text(encoding="utf8"))
    if (
        sha(out / "cad_table.npy") != manifest["table_sha256"]
        or sha(out / "nominal_prediction.csv") != manifest["prediction_sha256"]
    ):
        raise ValueError("frozen prediction or CAD table was modified")
    leg = Leg(np.load(out / "cad_table.npy"), manifest["parameters"])
    d = np.genfromtxt(
        args.csv, delimiter=",", skip_header=1, invalid_raise=True, ndmin=2
    )
    if d.shape[1] != 27:
        raise ValueError("export I0..I26")
    finite = np.isfinite(d).all(axis=1)
    d = d[finite]
    v = d[:, :6].astype(np.int64)
    state = v[:, 3]
    tag = (
        (state >> 17 == 3)
        & ((state >> 4 & 15) == manifest.get("trial", 11))
        & ((state >> 14 & 1) == 0)
        & ((state >> 15 & 3) == 1)
    )
    running = tag & ((state & 15) == 4)
    phase = state >> 10 & 7
    block = v[:, 4] >> 8
    flags = v[:, 5]
    selected = (
        running
        & np.isin(phase, [1, 2])
        & np.isin(block, [1, 2, 3, 4])
        & ((v[:, 4] & 255) == 1)
    )
    if not np.any(selected):
        raise ValueError("no running left-leg validation samples")
    # Separate sessions if re-armed, even when VOFA captured both in one file.
    runs = np.cumsum(running & ~np.r_[False, running[:-1]])
    tick = (v[:, 1] << 16) + v[:, 2]
    unwrapped = (
        np.r_[0, np.cumsum((np.diff(tick) + 2**31) % 2**32 - 2**31)].astype(float)
        * 1e-6
    )
    issue = unwrapped + d[:, 6] * 1e-6
    rx = unwrapped[:, None] + d[:, [15, 24]] * 1e-6
    fresh = (
        ((flags & 3) == 3)
        & ((flags >> 12 & 3) == 3)
        & ((flags >> 18) == 3)
        & ((flags & 64) != 0)
    )
    valid = (
        selected
        & fresh
        & (d[:, 6] > -16000000)
        & np.all(d[:, [15, 24]] > -16000000, axis=1)
    )
    seqdiff = np.diff(v[:, 0]) % 65536
    edges = np.r_[
        0,
        1
        + np.flatnonzero(
            (seqdiff != 1)
            | (np.diff(issue) <= 0)
            | (np.diff(issue) > 0.003)
            | np.any(np.diff(rx, axis=0) <= 0, axis=1)
            | (np.diff(valid) != 0)
            | (np.diff(runs) != 0)
        ),
        len(d),
    ]
    buffer = []
    segment = 0
    run_start = {}
    for session in np.unique(runs[selected]):
        run_start[session] = issue[np.flatnonzero(selected & (runs == session))[0]]
    for lo, hi in zip(edges[:-1], edges[1:]):
        if not valid[lo] or hi - lo < 30:
            continue
        # Align CAN observations to publication times before initializing and comparing.
        idx = np.arange(lo, hi)
        q = d[idx][:, [8, 17]]
        vel = d[idx][:, [9, 18]]
        tau = d[idx][:, [12, 21]]
        w = idx[(issue[idx] >= rx[lo].max()) & (issue[idx] <= rx[hi - 1].min())]
        if len(w) < 20:
            continue
        observed = np.column_stack(
            [
                np.interp(issue[w], rx[idx, j], sig[:, j])
                for sig in (np.unwrap(q, axis=0), vel, tau)
                for j in range(2)
            ]
        )
        ref = d[w][:, [7, 16]]
        bias = d[w, 25:27]
        gain = block[w]
        pr = leg.simulate(
            issue[w],
            ref,
            bias,
            gain,
            observed[0, :2],
            observed[0, 2:4],
            observed[0, 4:],
            manifest["gains"],
        )
        segment += 1
        # Mark the first 50 ms following each reinitialization.
        buffer.append(
            np.column_stack(
                [
                    runs[w],
                    np.full(len(w), segment),
                    issue[w] - issue[w[0]],
                    gain,
                    issue[w] - run_start[runs[w[0]]],
                    phase[w] == 2,
                    ref,
                    pr,
                    wheel(pr[:, :2]),
                    observed,
                    wheel(observed[:, :2]),
                    (flags[w] & 256) != 0,
                ]
            )
        )
    if not buffer:
        raise ValueError("no gap-free windows with aligned command and CAN feedback")
    a = np.concatenate(buffer)
    dest = out / (args.csv.stem + "_回放")
    dest.mkdir(exist_ok=True)
    np.savetxt(
        dest / "replay.csv",
        a,
        delimiter=",",
        fmt="%.7f",
        header="session,fragment,fragment_s,"
        + COLUMNS
        + ",observed_front_rad,observed_rear_rad,observed_front_rad_s,observed_rear_rad_s,observed_front_nm,observed_rear_nm,observed_x_m,observed_down_m,clipped",
        comments="",
    )
    report = dict(
        capture_sha256=sha(args.csv),
        frozen_parameters_sha256=sha(out / "frozen_model.json"),
        omitted_nonfinite=int(sum(~finite)),
        fresh_selected_rows=int(valid.sum()),
        selected_rows=int(selected.sum()),
        fragments=segment,
        actual_finished_sessions=list(
            map(int, np.unique(runs[tag & ((state & 15) == 5) & (block == 4)]))
        ),
        fault_sessions=list(map(int, np.unique(runs[tag & ((state & 15) == 6)]))),
        scores=[],
    )
    nominal = np.loadtxt(out / "nominal_prediction.csv", delimiter=",", skiprows=1)
    # Absolute-time comparison against the archived blind forecast, without CAN-state resets.
    # Only align sessions where the positioning-to-baseline boundary was actually recorded.
    report["blind_prediction"] = []
    aligned_sessions = set()
    for session in np.unique(runs[selected]):
        first = np.flatnonzero(selected & (runs == session))[0]
        if (
            first == 0
            or not running[first - 1]
            or phase[first - 1] != 5
            or seqdiff[first - 1] != 1
        ):
            continue
        aligned_sessions.add(session)
        for b in range(1, 5):
            w = (
                (a[:, 0] == session)
                & (a[:, 3] == b)
                & (a[:, 4] >= 0)
                & (a[:, 4] <= nominal[-1, 1])
            )
            if not w.any():
                continue
            time = a[w, 4]
            predicted = np.column_stack(
                [
                    np.interp(time, nominal[:, 1], nominal[:, j])
                    for j in (5, 6, 9, 10, 11, 12)
                ]
            )
            expected = np.column_stack(
                [np.interp(time, nominal[:, 1], nominal[:, j]) for j in (3, 4)]
            )

            def wrap(angle):
                return (angle + np.pi) % (2 * np.pi) - np.pi

            report["blind_prediction"].append(
                dict(
                    session=int(session),
                    block=b,
                    seconds=len(time) * PERIOD,
                    reference_max_difference_rad=float(
                        np.max(np.abs(wrap(expected - a[w, 6:8])))
                    ),
                    angle_rmse_rad=np.sqrt(
                        np.mean(wrap(predicted[:, :2] - a[w, 16:18]) ** 2, axis=0)
                    ).tolist(),
                    torque_rmse_nm=np.sqrt(
                        np.mean((predicted[:, 2:4] - a[w, 20:22]) ** 2, axis=0)
                    ).tolist(),
                    path_rmse_mm=1000
                    * float(
                        np.sqrt(
                            np.mean(
                                np.sum((predicted[:, 4:6] - a[w, 22:24]) ** 2, axis=1)
                            )
                        )
                    ),
                )
            )
    for sess, b in np.unique(a[:, [0, 3]], axis=0):
        w = (a[:, 0] == sess) & (a[:, 3] == b)
        moving = a[:, 5] == 1
        ref = a[:, 6:8]
        pred = a[:, 8:14]
        obs = a[:, 16:22]
        xy_err = 1000 * np.linalg.norm(a[:, 14:16] - a[:, 22:24], axis=1)
        local_s = a[:, 4] - 30 * (b - 1)
        groups = [("dynamic", moving), ("static", ~moving)]
        if sess in aligned_sessions:
            intervals = [
                ("long_forward_hold", 4, 5.5, True),
                ("center_from_long", 7.5, 9, True),
                ("short_back_hold", 10.5, 13, True),
                ("center_from_short", 14.5, 16, True),
                ("slow_closed_path", 16, 23, False),
                ("fast_reverse_path", 24, 28, False),
            ]
            if manifest.get("protocol") == "radial":
                intervals = [
                    ("shortening", 3.5, 7.5, False),
                    ("lengthening", 8, 12, False),
                    ("center_from_long", 14.5, 15.5, True),
                    ("center_from_short", 20, 21.5, True),
                    ("swing_control", 21.5, 29, False),
                ]
            for label, lo, hi, is_hold in intervals:
                groups.append(
                    (
                        label,
                        (local_s >= lo)
                        & (local_s < hi)
                        & (~moving if is_hold else moving),
                    )
                )
        for label, mask in groups:
            sel = w & mask & (a[:, 2] >= 0.05)
            if label in {
                "static",
                "long_forward_hold",
                "short_back_hold",
                "center_from_long",
                "center_from_short",
            }:
                # Score only settled static samples after 0.5 s of continuous hold.
                hold = ~moving
                reset = np.r_[
                    True,
                    (hold[1:] != hold[:-1])
                    | (a[1:, 1] != a[:-1, 1])
                    | (a[1:, 3] != a[:-1, 3]),
                ]
                elapsed = (
                    a[:, 4]
                    - a[np.maximum.accumulate(np.where(reset, np.arange(len(a)), 0)), 4]
                )
                sel &= (elapsed >= 0.5) & (np.max(np.abs(obs[:, 2:4]), axis=1) < 0.08)
            if not sel.any():
                continue

            def rms(y):
                return np.sqrt(np.mean(np.square(y[sel]), axis=0)).tolist()

            report["scores"].append(
                dict(
                    session=int(sess),
                    block=int(b),
                    phase=label,
                    seconds=round(sel.sum() * PERIOD, 3),
                    hip_angle_rmse_rad=rms(
                        (pred[:, :2] - obs[:, :2] + np.pi) % (2 * np.pi) - np.pi
                    ),
                    speed_rmse_rad_s=rms(pred[:, 2:4] - obs[:, 2:4]),
                    torque_rmse_nm=rms(pred[:, 4:] - obs[:, 4:]),
                    modeled_path_rmse_mm=rms(xy_err),
                    measured_reference_path_rmse_mm=rms(
                        1000 * np.linalg.norm(wheel(ref) - a[:, 22:24], axis=1)
                    ),
                    path_abs_error_p95_mm=float(np.quantile(xy_err[sel], 0.95)),
                    clipped_percent=100 * float(np.mean(a[sel, -1])),
                )
            )
    (dest / "scores.json").write_text(json.dumps(report, indent=2), encoding="utf8")
    print(
        "Scored",
        segment,
        "continuous fragments;",
        len(report["scores"]),
        "summaries;",
        dest,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    command = parser.add_subparsers(dest="action", required=True)
    p = command.add_parser("predict")
    p.add_argument("fit", type=Path)
    p.add_argument("cad", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--cc", default="gcc")
    p.add_argument("--protocol", choices=("path", "radial"), default="path")
    p = command.add_parser("score")
    p.add_argument("out", type=Path)
    p.add_argument("csv", type=Path)
    args = parser.parse_args()
    (predict if args.action == "predict" else score)(args)
