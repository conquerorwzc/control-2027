"""Fit wheel-side inertia/current scale and directional losses from suspended trial 15."""

import argparse
import json
from pathlib import Path

import numpy as np

STAGES_PER_DIRECTION = 28
PLATEAUS = (4, 5, 6, 9, 15, 16, 17, 18, 21, 27)
COASTS = (10, 13, 22, 25)
PULSES = (12, 24)
CHIRPS = (8, 20)


def wheel_fit(d, ticks, channel, kt):
    seq, state, code, flags = d[:, [0, 3, 4, 5]].astype(np.int64).T
    point = code >> 8
    stage = (point - 1) % STAGES_PER_DIRECTION + 1
    running = ((state & 15) == 4) & ((state >> 4 & 15) == 15)
    bit = 16 if channel == 7 else 32
    issue = ticks + d[:, 6] * 1e-6
    rx = ticks + d[:, channel + 7] * 1e-6
    current = d[:, channel + 4]
    speed = d[:, channel + 2]
    direct = d[:, channel + 8] == 1
    direct_stages = np.isin(stage, (2, *COASTS, *PULSES))
    if np.any(running & (direct != direct_stages)):
        raise ValueError("telemetry current/speed mode disagrees with schedule")
    if np.any(running & np.isin(stage, COASTS) & (abs(current) > .002)):
        raise ValueError("nonzero current command during coast")
    valid = (running & ((flags & bit) != 0) & (((flags >> 12) & bit) != 0)
             & (((flags >> 18) & 48) == 48) & ((flags & 256) == 0)
             & (d[:, 6] > -16000000) & (d[:, channel + 7] > -16000000))
    # No integration across lost commands, stale CAN samples or mode changes.
    breaks = ((np.diff(seq) % 65536 != 1) | (np.diff(point) != 0) | (np.diff(valid) != 0)
              | (np.diff(issue) <= 0) | (np.diff(issue) > .003)
              | (np.diff(rx) <= 0) | (np.diff(rx) > .0035))
    edges = np.r_[0, np.flatnonzero(breaks) + 1, len(d)]
    design, target, labels = [], [], []
    starts, coast_raw, pulse_response, plateaus = {}, {}, {}, {}
    for lo, hi in zip(edges[:-1], edges[1:]):
        if not valid[lo] or hi - lo < 2:
            continue
        seg = int(stage[lo])
        direction = -1 if state[lo] & 8192 else 1
        if seg == 2:
            # The first published zero after a rising command marks the independently
            # confirmed motion. Report current at motion onset and at confirmation.
            ramp = current[lo:hi] * direction
            for k in np.flatnonzero((ramp[:-1] > 0) & (ramp[1:] == 0)):
                last = lo + int(k)
                onset = last
                while onset > lo and speed[onset - 1] * direction >= .25:
                    onset -= 1
                if speed[onset] * direction >= .25 and rx[last] - rx[onset] >= .050:
                    starts[str(direction)] = dict(onset_command_a=float(current[onset]),
                                                  confirmation_command_a=float(current[last]))
        if (seg in PULSES and lo >= 12 and not direct[lo-12:lo].any()
                and np.all(d[lo-12:lo, channel] == 0) and valid[lo-12:lo].all()
                and np.all(np.diff(seq[lo-12:lo+1]) % 65536 == 1)
                and issue[hi-1] - issue[lo] >= .075):
            # The logged command issue and the CAN reception are distinct timestamps.
            # Relative thresholds need no conversion of raw current feedback to amperes.
            baseline = np.median(d[lo-12:lo, channel+5])
            response = direction * (d[lo:hi, channel+5] - baseline)
            elapsed = rx[lo:hi] - issue[lo]
            late = elapsed >= .055
            span = float(np.median(response[late]))
            noise = float(np.ptp(d[lo-12:lo, channel+5]))
            if span > max(1., 3 * noise):
                entry = {"late_current_change_raw": span}
                for frac in (.1, .5, .9):
                    reached = np.flatnonzero((elapsed[:-1] >= 0) & (response[:-1] >= frac * span)
                                             & (response[1:] >= frac * span))
                    if len(reached):
                        entry[f"command_to_feedback_t{int(100*frac)}_ms"] = float(elapsed[reached[0]] * 1e3)
                pulse_response[str(point[lo])] = entry
        if seg in COASTS:
            # Report actual torque-current feedback counts once drive transients decay.
            moving = (rx[lo:hi] > issue[lo] + .020) & (abs(speed[lo:hi]) > .4)
            coast_raw.setdefault(int(point[lo]), []).extend(d[lo:hi, channel + 5][moving])
        if seg not in (*PLATEAUS, *CHIRPS, *COASTS, *PULSES):
            continue
        # Current is the post-quantization command; integrate its ZOH at feedback times.
        ic = issue[lo:hi]
        cmd = current[lo:hi]
        cum = np.r_[0., np.cumsum(cmd[:-1] * np.diff(ic))]
        after = np.clip(np.searchsorted(ic, rx[lo:hi], side="right") - 1, 0, len(ic) - 1)
        impulse = cum[after] + (rx[lo:hi] - ic[after]) * cmd[after]
        settle = .5 if seg in PLATEAUS else .012
        if seg in PLATEAUS:
            usable = rx[lo:hi] >= issue[lo] + settle
            if usable.any():
                plateaus.setdefault(int(point[lo]), []).append(np.column_stack(
                    (speed[lo:hi][usable], current[lo:hi][usable], d[lo:hi, channel+5][usable])))
        i = lo + np.searchsorted(rx[lo:hi], issue[lo] + settle)
        window = .040 if seg in PULSES else .080
        while i < hi:
            j = i + np.searchsorted(rx[i:hi], rx[i] + window - .00025)
            if j >= hi or rx[j] > ic[-1]:
                break
            v = speed[i:j+1]
            dt = rx[j] - rx[i]
            if np.all(v * direction > .4):
                average_v = np.trapezoid(v, rx[i:j+1]) / dt
                design.append([(v[-1]-v[0])/dt, float(direction > 0), -float(direction < 0), average_v])
                target.append((impulse[j-lo] - impulse[i-lo]) / dt)
                labels.append(int(point[lo]))
            i = j
    x, y, labels = np.asarray(design), np.asarray(target), np.asarray(labels)
    seg = (labels - 1) % STAGES_PER_DIRECTION + 1
    fit = ~np.isin(seg, (*CHIRPS, 24))  # Hold out both chirps and the stronger acceleration.
    result = dict(breakaway=starts, current_pulse_response=pulse_response,
                  windows_by_point={str(p): int(sum(labels == p)) for p in np.unique(labels)},
                  moving_coast_feedback_raw={str(p): {"median": float(np.median(v)),
                                                     "abs_p95": float(np.quantile(np.abs(v), .95))}
                                             for p,v in coast_raw.items() if len(v)})
    result["plateaus"] = {}
    for p, samples in plateaus.items():
        v, amp, raw = np.concatenate(samples).T
        result["plateaus"][str(p)] = dict(mean_rad_s=float(v.mean()), speed_std_rad_s=float(v.std()),
                                          mean_cmd_a=float(amp.mean()), mean_feedback_raw=float(raw.mean()))
    if not all(np.any(labels == s + offset) for s in (8, 10, 12, 20, 24) for offset in (0, STAGES_PER_DIRECTION)):
        return {**result, "status": "insufficient fresh moving pulse/coast or validation windows"}
    _, groups, counts = np.unique(labels[fit], return_inverse=True, return_counts=True)
    weight = 1 / np.sqrt(counts[groups])
    coeff, _, rank, _ = np.linalg.lstsq(weight[:, None] * x[fit], weight * y[fit], rcond=None)
    if rank < 4 or np.any(coeff < 0) or coeff[0] <= 0:
        return {**result, "status": "joint inertia/loss fit not physically supported"}
    residual = x @ coeff - y
    result.update(status="estimated from command current", J_over_K_A_s2_per_rad=float(coeff[0]),
                  coulomb_current_pos_neg_a=coeff[1:3].tolist(), viscous_over_K_A_s_per_rad=float(coeff[3]),
                  heldout_equivalent_current_rms_a_by_stage={
                      str(p): float(np.mean(residual[labels == p]**2)**.5) for p in np.unique(labels[~fit])},
                  assumed_wheel_K_Nm_per_A=kt, estimated_total_wheel_side_inertia_kg_m2=float(kt * coeff[0]),
                  estimated_coulomb_pos_neg_nm=(kt * coeff[1:3]).tolist(),
                  estimated_viscous_nm_s_per_rad=float(kt * coeff[3]))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--wheel-kt", type=float, default=.3 * (268/17) / (3591/187),
                        help="Assumed effective wheel Nm/A; default rescales the M3508 manual value by gear ratio")
    args = parser.parse_args()
    if not np.isfinite(args.wheel_kt) or args.wheel_kt <= 0:
        parser.error("--wheel-kt must be positive")
    d = np.loadtxt(args.csv, delimiter=",", skiprows=1, ndmin=2, encoding="utf-8-sig")
    if d.shape[1] != 25 or not np.isfinite(d).all():
        parser.error("expected finite I0..I24 wheel telemetry")
    state = d[:, 3].astype(np.int64)
    code = d[:, 4].astype(int)
    trial = (state >> 4 & 15) == 15
    running = trial & ((state & 15) == 4)
    if (not running.any() or not np.all(((state[running] >> 15) & 3) == 2)
            or len(np.flatnonzero(running & ~np.r_[False, running[:-1]])) != 1
            or set(code[running] >> 8) != set(range(1, 2*STAGES_PER_DIRECTION + 1))
            or not np.any(trial & ((state & 15) == 5) & ((code >> 8) == 2*STAGES_PER_DIRECTION))):
        parser.error("expected one complete dual-wheel identification run (trial 15, stages 1..56)")
    clock = (d[:, 1].astype(np.int64) << 16) + d[:, 2].astype(np.int64)
    ticks = np.r_[0, np.cumsum(np.diff(clock) % 2**32)] * 1e-6
    print(json.dumps({side: wheel_fit(d, ticks, col, args.wheel_kt) for side,col in (("left",7),("right",16))},
                     indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
