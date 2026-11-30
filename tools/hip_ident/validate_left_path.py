"""Frozen bench path validation. 'predict' precedes the experiment; 'score' never refits the model."""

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
        header, evaluate, duration = {
            "path": ("validation_path.h", "ValidationPath(us*1e-6f)", "kPathBlockUs"),
            "wheel_pd": ("validation_path.h", "ValidationPath(us*1e-6f)", "kPathBlockUs"),
            "radial": (
                "radial_validation_path.h",
                f"RadialValidationPath(us*1e-6f, {block}u)",
                "kPathBlockUs",
            ),
            "right": (
                "right_validation_path.h",
                "RightValidationPath(us*1e-6f)",
                "kRightPathBlockUs",
            ),
        }[protocol]
        c.write_text(
            r"""#include <stdio.h>
#include "PATH_HEADER"
int main(void) {
    for (unsigned us=0; us<BLOCK_US; us+=2000u) {
        ValidationPose p=EVALUATE_PATH;
        printf("%.6f,%.9f,%.9f,%u\n", us*1e-6, kPathCenterM+p.length_offset_m, kPathSwingRad+p.swing_offset_rad, (unsigned)p.moving);
    }
    return 0;
}""".replace("BLOCK_US", duration)
            .replace("PATH_HEADER", header)
            .replace("kPathCenterM", "kWheelOnCenterM" if protocol == "wheel_pd" else "kPathCenterM")
            .replace("EVALUATE_PATH", evaluate),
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


def cad_table(cad, side="left", *, wheels_installed=False):
    with tempfile.TemporaryDirectory() as tmp:
        p = Path(tmp) / "on.xml"
        prepare(cad, p, installed=True)
        if not wheels_installed:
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
    wheel_dof = model.joint(side + "_drive_wheel_joint").dofadr[0]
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
            hip_mass = T.T @ mass @ T
            if wheels_installed:
                # The balanced wheel can spin about its unpowered axle. Eliminate its
                # free acceleration instead of locking its polar inertia to the carrier.
                coupling = mass[wheel_dof] @ T
                hip_mass -= np.outer(coupling, coupling) / mass[wheel_dof, wheel_dof]
            state.append(
                (
                    hip_mass,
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


def validation_model(table, parameters, direction):
    if direction is None:
        return Leg(table, parameters)
    return MemoryLeg(
        table,
        parameters,
        direction["width_rad"],
        [direction["bias_nm"], direction["amplitude_nm"]],
    )


def predict(args):
    out = args.out
    out.mkdir(parents=True, exist_ok=False)
    fit = json.loads(args.fit.read_text(encoding="utf-8"))
    protocol = args.protocol
    wheel_on = protocol in ("wheel_pd_left", "wheel_pd_right")
    right = protocol in ("right", "wheel_pd_right")
    side = "right" if right else "left"
    joints = [side + "_front", side + "_rear"]
    direction = None
    if right:
        f = fit["friction"]
        drive = fit["drive"]
        candidate = fit["pd_candidate"]["kp"], fit["pd_candidate"]["kd"]
        if candidate != (48, 3):
            raise ValueError("Right firmware expects candidate gains 48/3")
        direction = {
            key: fit["direction_check"][key]
            for key in ("width_rad", "bias_nm", "amplitude_nm")
        }
        gains = [(40, 2), candidate, candidate, (40, 2)]
    else:
        f = fit["friction_refit"]
        drive = {j: fit["no_spring_prior"][j]["effective_drive"] for j in joints}
        gains = [(52, 2.5)] * 4 if protocol == "radial" else GAINS
    if wheel_on:
        gains = [(48, 3)] if right else [(52, 2.5)]
        direction_fit = getattr(args, "direction_fit", None)
        if not right and direction_fit is None:
            raise ValueError("wheel_pd_left requires --direction-fit from the independent left load identification")
        if direction_fit is not None:
            fitted = json.loads(direction_fit.read_text(encoding="utf-8"))
            # Original left identification files omit the side.
            if fitted.get("side", "left") != side:
                raise ValueError(f"Direction fit does not match the {side} leg")
            direction = {key: float(fitted[key]) for key in ("width_rad", "bias_nm", "amplitude_nm")}
            if (not all(math.isfinite(v) for v in direction.values())
                    or direction["width_rad"] <= 0 or direction["amplitude_nm"] < 0):
                raise ValueError("Invalid passive load-memory coefficients")
    pars = dict(
        coulomb=[f[j]["coulomb_nm"] for j in joints],
        viscous=[f[j]["viscous_nm_s_rad"] for j in joints],
        spring=[
            fit["spring"]["intercept_extension0_n"],
            fit["spring"]["slope_n_per_m"],
        ],
        lag_s=[drive[j]["time_constant_us"] * 1e-6 for j in joints],
        delay_s=[drive[j]["delay_us"] * 1e-6 for j in joints],
    )
    table = cad_table(args.cad, side, wheels_installed=wheel_on)
    np.save(out / "cad_table.npy", table)
    leg = validation_model(table, pars, direction)
    passes = [firmware_reference(args.cc, "wheel_pd" if wheel_on else protocol, b)
              for b in range(1, len(gains) + 1)]
    block_s = len(passes[0][0]) * PERIOD
    t = np.concatenate([time + block_s * i for i, (time, _, _) in enumerate(passes)])
    ref = np.concatenate([q for _, q, _ in passes])
    move = np.concatenate([moving for _, _, moving in passes])
    gain = np.repeat(np.arange(1, len(gains) + 1), len(passes[0][0]))
    if wheel_on:
        # The natural mechanical stop is outside the CAD interpolation range. Initialize
        # the blind forecast from the long side, then settle on pure PD before scoring.
        half = -np.arccos((0.330**2 + 0.210**2 - 0.248**2) / (2 * 0.210 * 0.330))
        initial = ref[0].mean() + SIGN * half
        warm = np.repeat(ref[:1], round(2.0 / PERIOD), axis=0)
        all_ref = np.vstack([warm, ref])
        bias = np.zeros_like(ref)
        traj = leg.simulate(np.arange(len(all_ref)) * PERIOD, all_ref, np.zeros_like(all_ref),
                            np.ones(len(all_ref)), initial, np.zeros(2), np.zeros(2), gains)[len(warm):]
    else:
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
        trial=14 if wheel_on else {"path": 11, "radial": 12, "right": 13}[protocol],
        side=side,
        block_s=block_s,
        direction_load=direction,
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
    if wheel_on:
        wheel_inertia = ET.parse(args.cad / "wheel_leg_1127_battery.xml").find(
            f".//body[@name='{side}_drive_wheel']/inertial")
        manifest["wheel_mass_kg"] = float(wheel_inertia.get("mass"))
        manifest["assumptions"] = [
            "Fixed base, gas spring and full CAD wheel installed; wheel drive disabled, no ground contact.",
            "Balanced wheel, free axle; bearing and gearbox drag on wheel spin not identified.",
            "Zero motor feedforward throughout; passive direction memory and identified drive response.",
            "Blind 30 s forecast starts after a modeled two-second pure-PD settling from 330 mm, at 6 deg. "
            "The 4 s hardware approach from the hanging stop is outside the forecast.",
        ]
        if direction_fit is not None:
            manifest["direction_fit_sha256"] = sha(direction_fit)
    elif right:
        baseline = Leg(table, pars).simulate(
            t, ref, bias, gain, ref[0], np.zeros(2), bias[0], gains
        )
        np.savetxt(
            out / "centerline_prediction.csv",
            np.column_stack([gain, t, move, ref, baseline, wheel(baseline[:, :2])]),
            fmt="%.7f",
            delimiter=",",
            header=COLUMNS,
            comments="",
        )
        manifest["centerline_prediction_sha256"] = sha(
            out / "centerline_prediction.csv"
        )
        manifest["firmware_right_sha256"] = sha(
            HEADER.with_name("right_validation_path.h")
        )
        manifest["assumptions"].append(
            "Effective differential load memory starts neutral; no motor compensation on hardware"
        )
    if protocol in ("radial", "right"):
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
    table = np.load(out / "cad_table.npy")
    side_bit = int(manifest.get("side", "left") == "right")
    motor_mask = 12 if side_bit else 3
    block_s = manifest.get("block_s", 30)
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
        & ((state >> 14 & 1) == side_bit)
        & ((state >> 15 & 3) == 1)
    )
    running = tag & ((state & 15) == 4)
    phase = state >> 10 & 7
    block = v[:, 4] >> 8
    flags = v[:, 5]
    wheel_on = manifest["trial"] == 14
    last_block = len(manifest["gains"])
    selected = (
        running
        & np.isin(phase, [1, 2])
        & (block >= 1) & (block <= last_block)
        & ((v[:, 4] & 255) == 1)
    )
    if not np.any(selected):
        raise ValueError("no running frames matching frozen trial and side")
    if wheel_on and np.any(np.abs(d[running, 25:27]) > 1e-5):
        raise ValueError("wheel-on pure-PD recording contains nonzero holding feedforward")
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
        ((flags & motor_mask) == motor_mask)
        & ((flags >> 12 & motor_mask) == motor_mask)
        & ((flags >> 18) == motor_mask)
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
        bias = np.zeros_like(ref) if wheel_on else d[w, 25:27]
        gain = block[w]
        # Gaps invalidate reversal history. Each conditional fragment starts with neutral memory.
        leg = validation_model(
            table, manifest["parameters"], manifest.get("direction_load")
        )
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
            map(int, np.unique(runs[tag & ((state & 15) == 5) & (block == last_block)]))
        ),
        fault_sessions=list(map(int, np.unique(runs[tag & ((state & 15) == 6)]))),
        scores=[],
    )
    if wheel_on:
        evaluated = valid & ((flags >> 18) == motor_mask)
        kp, kd = manifest["gains"][0]
        angle_error = (d[evaluated][:, [7, 16]] - d[evaluated][:, [8, 17]] + np.pi) % (2 * np.pi) - np.pi
        computed = kp * angle_error - kd * d[evaluated][:, [9, 18]]
        pd_error = np.abs(computed - d[evaluated][:, [10, 19]])
        report["pure_pd_command_max_difference_nm"] = pd_error.max(axis=0).tolist()
        if np.any(pd_error > 0.02):  # VOFA decimal export quantizes both angles before comparison.
            raise ValueError("Recorded preclip torque disagrees with the specified pure PD gains")
    nominal = np.loadtxt(out / "nominal_prediction.csv", delimiter=",", skiprows=1)
    if manifest.get("centerline_prediction_sha256"):
        baseline_path = out / "centerline_prediction.csv"
        if sha(baseline_path) != manifest["centerline_prediction_sha256"]:
            raise ValueError("Frozen centerline forecast was modified")
        baseline = np.loadtxt(baseline_path, delimiter=",", skiprows=1)
        report["direction_load_comparison"] = []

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
        for b in range(1, last_block + 1):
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
            if wheel_on:
                # Compare the frozen forecast with a continuous replay initialized once.
                # Missing observations never reset either simulated trajectory.
                first_obs = a[w][0]
                initial_t = first_obs[4]
                following = nominal[:, 1] > initial_t + 1e-7
                replay_t = np.r_[initial_t, nominal[following, 1]]
                replay_ref = np.vstack([expected[0], nominal[following, 3:5]])
                leg = validation_model(table, manifest["parameters"], manifest["direction_load"])
                # Reconstruct memory from the observed setup only; after the first
                # scored state, the model evolves without measured poses or torques.
                setup = (runs == session) & running & (phase == 5) & fresh
                setup_idx = np.flatnonzero(setup)
                if len(setup_idx):
                    delta = (d[setup_idx, 8] - d[setup_idx, 17] + np.pi) % (2 * np.pi) - np.pi
                    for i in range(1, len(delta)):
                        prev = setup_idx[i - 1]
                        if setup_idx[i] != prev + 1 or seqdiff[prev] != 1 or issue[prev + 1] - issue[prev] > 0.003:
                            leg.z = 0.0
                        else:
                            leg.z = float(np.clip(leg.z + (delta[i] - delta[i - 1]) / leg.width, -1, 1))
                seeded = leg.simulate(replay_t, replay_ref, np.zeros_like(replay_ref), np.ones(len(replay_t)),
                                      first_obs[16:18], first_obs[18:20], first_obs[20:22], manifest["gains"])
                seeded_xy = wheel(seeded[:, :2])
                aligned_xy = np.column_stack([np.interp(time, replay_t, axis) for axis in seeded_xy.T])
                report.setdefault("wheel_on_continuous", []).append({
                    "session": int(session), "seed_time_s": float(initial_t),
                    "reference_max_difference_rad": float(np.max(np.abs(wrap(expected - a[w, 6:8])))),
                    "blind": wheel_errors(predicted[:, 4:6], a[w, 22:24], a[w, 5]),
                    "single_initial_state": wheel_errors(aligned_xy, a[w, 22:24], a[w, 5]),
                })
            if "direction_load_comparison" in report:
                dynamic = a[w, 5] == 1
                if dynamic.any():
                    base_xy = np.column_stack(
                        [
                            np.interp(time, baseline[:, 1], baseline[:, j])
                            for j in (11, 12)
                        ]
                    )
                    observed_xy = a[w, 22:24][dynamic]

                    def path_rmse(xy):
                        return float(
                            1000
                            * np.sqrt(
                                np.mean(
                                    np.sum((xy[dynamic] - observed_xy) ** 2, axis=1)
                                )
                            )
                        )

                    report["direction_load_comparison"].append(
                        dict(
                            session=int(session),
                            block=b,
                            with_memory_mm=path_rmse(predicted[:, 4:6]),
                            centerline_only_mm=path_rmse(base_xy),
                        )
                    )
    for sess, b in np.unique(a[:, [0, 3]], axis=0):
        w = (a[:, 0] == sess) & (a[:, 3] == b)
        moving = a[:, 5] == 1
        ref = a[:, 6:8]
        pred = a[:, 8:14]
        obs = a[:, 16:22]
        xy_err = 1000 * np.linalg.norm(a[:, 14:16] - a[:, 22:24], axis=1)
        local_s = a[:, 4] - block_s * (b - 1)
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
            if manifest.get("protocol") == "right":
                intervals.extend(
                    [
                        ("swing_medium", 31.7, 33.34, False),
                        ("swing_fast", 33.8, 35.2, False),
                    ]
                )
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
    if manifest.get("protocol") == "right":
        # At fixed length both hips must move together. Require a fresh contiguous
        # 50 ms at the requested speed on both shafts for a friction-window candidate.
        report["swing_speed_coverage"] = []
        for session in aligned_sessions:
            for b in range(1, 5):
                local = a[:, 4] - (b - 1) * block_s
                for lo, hi, speed in [
                    (31.7, 32.34, 0.625),
                    (32.7, 33.34, -0.625),
                    (33.8, 34.2, 1.0),
                    (34.8, 35.2, -1.0),
                ]:
                    k = (
                        (a[:, 0] == session)
                        & (a[:, 3] == b)
                        & (local >= lo)
                        & (local < hi)
                        & (a[:, 5] == 1)
                        & (a[:, -1] == 0)
                    )
                    v = a[k, 18:20]
                    if len(v) < 2:
                        continue
                    ok = np.max(np.abs(v - speed), axis=1) <= abs(speed) * 0.25
                    dt = np.diff(local[k])
                    links = np.flatnonzero(
                        ok[:-1]
                        & ok[1:]
                        & (dt > 0)
                        & (dt <= 0.003)
                        & (np.diff(a[k, 1]) == 0)
                    )
                    groups = np.split(links, 1 + np.flatnonzero(np.diff(links) != 1))
                    lengths = [float(dt[g].sum()) for g in groups if g.size]
                    report["swing_speed_coverage"].append(
                        dict(
                            session=int(session),
                            block=b,
                            reference_rad_s=speed,
                            good_seconds=sum(t for t in lengths if t >= 0.0499),
                            longest_seconds=max(lengths, default=0),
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


def wheel_errors(predicted, observed, moving):
    gap = 1000 * np.linalg.norm(predicted - observed, axis=1)
    length = 1000 * (np.linalg.norm(predicted, axis=1) - np.linalg.norm(observed, axis=1))
    angle = np.arctan2(*predicted.T) - np.arctan2(*observed.T)
    angle = np.rad2deg((angle + np.pi) % (2 * np.pi) - np.pi)
    result = {}
    for phase, mask in (("dynamic", moving == 1), ("static", moving == 0)):
        if mask.any():
            result[phase] = dict(samples=int(mask.sum()), wheel_rmse_mm=float(np.mean(gap[mask]**2)**0.5),
                                 wheel_p95_mm=float(np.quantile(gap[mask], .95)),
                                 signed_length_mean_mm=float(np.mean(length[mask])),
                                 length_rmse_mm=float(np.mean(length[mask]**2)**0.5),
                                 swing_rmse_deg=float(np.mean(angle[mask]**2)**0.5))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    command = parser.add_subparsers(dest="action", required=True)
    p = command.add_parser("predict")
    p.add_argument("fit", type=Path)
    p.add_argument("cad", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--cc", default="gcc")
    p.add_argument("--protocol", choices=("path", "radial", "right", "wheel_pd_left", "wheel_pd_right"), default="path")
    p.add_argument("--direction-fit", type=Path, help="Passive load-memory fit for the selected wheel-on leg")
    p = command.add_parser("score")
    p.add_argument("out", type=Path)
    p.add_argument("csv", type=Path)
    args = parser.parse_args()
    (predict if args.action == "predict" else score)(args)
