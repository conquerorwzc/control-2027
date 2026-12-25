"""Fit wheel-side inertia/current scale and directional losses from suspended trial 15."""

import argparse
import json
from pathlib import Path

import numpy as np

STAGES_PER_DIRECTION = 28
PURE_SPIN_YAW_DEMANDS = (13., 4.5 * np.pi, 18.)
PURE_SPIN_WHEEL_DEMANDS = tuple(.226 * yaw / .060 for yaw in PURE_SPIN_YAW_DEMANDS)
PLATEAUS = (4, 5, 6, 9, 15, 16, 17, 18, 21, 27)
COASTS = (10, 13, 22, 25)
PULSES = (12, 24)
CHIRPS = (8, 20)
LEGACY_LAST_POINT = 2 * STAGES_PER_DIRECTION
RELEASE_SPEEDS = (32, 32, 52, 52, 52, 52, 32, 32, 32, 32, 52, 52)
RELEASE_POINTS = tuple(range(58, 81, 2))
REPEAT_STAGES = (1, 2, 3, 12, 13, 14)
LAST_POINT = 80 + 2 * len(REPEAT_STAGES)
COOLING_POINTS = (93, 94, 95)
COAST_THRESHOLDS = (20, 10, 5)


def coast_validation(point, state, running, seq, issue, rx, valid, speed, command_valid):
    releases = {}
    seq_step = np.diff(seq) % 65536 == 1
    issue_step = (np.diff(issue) > 0) & (np.diff(issue) <= .003)
    adjacent = (seq_step & issue_step & valid[:-1] & valid[1:]
                & (np.diff(rx) > 0) & (np.diff(rx) <= .0035))
    for p, nominal in zip(RELEASE_POINTS, RELEASE_SPEEDS):
        rows = np.flatnonzero(running & (point == p))
        entry = releases[str(p)] = dict(nominal_speed_rad_s=nominal, direction=None,
                                         release_speed_rad_s=None, measured_crossings={})
        if not len(rows):
            entry["status"] = "missing coast"
            continue
        lo, last = rows[0], rows[-1]
        direction = entry["direction"] = -1 if state[lo] & 8192 else 1
        if (lo == 0 or not running[lo - 1] or point[lo - 1] != p - 1
                or not command_valid[lo - 1:lo + 1].all()
                or not seq_step[lo - 1] or not issue_step[lo - 1]):
            entry["status"] = "missing start command"
            continue
        start = issue[lo]
        entry["zero_command_time_s_from_capture_start"] = float(start)
        indices = np.arange(lo - 1, last + 1)
        before = indices[valid[indices] & (rx[indices] <= start)]
        after = indices[valid[indices] & (rx[indices] >= start)]
        if not len(before) or not len(after):
            entry["status"] = "missing feedback at start"
            continue
        a, b = before[-1], after[0]
        if not (a == b or (b == a + 1 and adjacent[a])):
            entry["status"] = "feedback gap at start"
            continue
        gaps = np.flatnonzero(~adjacent[b:last])
        end = b + gaps[0] if len(gaps) else last
        end_reason = "feedback gap" if len(gaps) else "end of capture"
        if not len(gaps) and last + 1 < len(point):
            expected_next = {64: (65, 94), 72: (73, 95)}.get(p, (p + 1,))
            if (seq_step[last] and issue_step[last] and running[last + 1]
                    and point[last + 1] in expected_next):
                end_reason = "end of coast"
            else:
                end_reason = "missing coast end"
        initial = float(np.interp(start, rx[[a, b]], speed[[a, b]]))
        entry.update(status="observed start", release_speed_rad_s=initial,
                     contiguous_feedback_s=float(rx[end] - start), end_reason=end_reason)
        elapsed = np.r_[0., rx[b:end + 1] - start]
        velocity = direction * np.r_[initial, speed[b:end + 1]]
        for threshold in COAST_THRESHOLDS:
            hits = np.flatnonzero(velocity <= threshold)
            crossing = dict(time_s=None, status="right censored",
                            observed_until_s=float(elapsed[-1]))
            if len(hits):
                j = hits[0]
                if j == 0:
                    crossing = dict(time_s=0., status="already at or below threshold")
                else:
                    fraction = (velocity[j - 1] - threshold) / (velocity[j - 1] - velocity[j])
                    crossing = dict(time_s=float(elapsed[j - 1] + fraction * (elapsed[j] - elapsed[j - 1])),
                                    status="crossed")
            entry["measured_crossings"][str(threshold)] = crossing
    return releases


def describe(values):
    result = {"n": len(values)}
    if values:
        result.update(mean=float(np.mean(values)), min=float(min(values)), max=float(max(values)),
                      sample_std=float(np.std(values, ddof=1)) if len(values) > 1 else None)
    return result


def summarize_releases(releases, coeff=None):
    if coeff is not None:
        inertia, _, _, viscous = coeff
        for entry in releases.values():
            if entry["release_speed_rad_s"] is None:
                continue
            direction = entry["direction"]
            initial = direction * entry["release_speed_rad_s"]
            coulomb = coeff[1 if direction > 0 else 2]
            predicted = entry["model_threshold_times_s"] = {}
            for threshold in COAST_THRESHOLDS:
                if initial <= threshold:
                    model = 0.
                elif viscous > 0:
                    model = inertia * np.log1p(viscous * (initial - threshold)
                                               / (coulomb + viscous * threshold)) / viscous
                else:
                    model = inertia * (initial - threshold) / coulomb if coulomb > 0 else None
                predicted[str(threshold)] = model
    result = {}
    for direction in (1, -1):
        for nominal in (32, 52):
            entries = [entry for entry in releases.values()
                       if entry["nominal_speed_rad_s"] == nominal and entry["direction"] == direction]
            group = result[f"{direction * nominal:+d}"] = dict(
                n_expected=3, n_recorded=len(entries),
                release_speed_along_direction_rad_s=describe([direction * entry["release_speed_rad_s"]
                                                 for entry in entries if entry["release_speed_rad_s"] is not None]),
                thresholds={})
            for threshold in map(str, COAST_THRESHOLDS):
                crossings = [entry["measured_crossings"].get(threshold, {}) for entry in entries]
                times = [crossing["time_s"] for crossing in crossings if crossing.get("status") == "crossed"]
                summary = group["thresholds"][threshold] = dict(
                    measured_crossing_time_s=describe(times),
                    n_right_censored=sum(crossing.get("status") == "right censored" for crossing in crossings),
                    n_already_below=sum(crossing.get("status") == "already at or below threshold"
                                        for crossing in crossings))
                if coeff is not None:
                    predictions = [entry.get("model_threshold_times_s", {}).get(threshold) for entry in entries]
                    summary["measured_minus_model_s"] = describe([
                        crossing["time_s"] - prediction
                        for crossing, prediction in zip(crossings, predictions)
                        if crossing.get("status") == "crossed" and prediction is not None
                    ])
    return result


def speed_coverage(d, ticks, channel, running):
    """Report recorded speed, including clipped commands, without bridging telemetry gaps."""
    active = running & ((d[:, 5].astype(int) >> 18 & 48) == 48)
    bit = 16 if channel == 7 else 32
    flags = d[:, 5].astype(int)
    fresh = active & ((flags & bit) != 0) & (((flags >> 12) & bit) != 0) & (d[:, channel+7] > -16000000)
    velocity = d[:, channel+2]
    reference = d[:, channel]
    reference_mode = active & (d[:, channel+8] == 0)
    if not np.any(fresh) or not np.any(reference_mode):
        return {}
    rx = ticks + d[:, channel+7] * 1e-6
    dt = np.diff(rx)
    adjacent = (fresh[:-1] & fresh[1:] & (np.diff(d[:, 0].astype(int)) % 65536 == 1)
                & (dt > 0) & (dt <= .0035))
    out = {"target_range_rad_s": [float(reference[reference_mode].min()), float(reference[reference_mode].max())],
           "measured_range_rad_s": [float(velocity[fresh].min()), float(velocity[fresh].max())]}
    out["pure_spin_demand_thresholds"] = [
        dict(requested_yaw_rad_s=yaw, required_wheel_rad_s=wheel)
        for yaw, wheel in zip(PURE_SPIN_YAW_DEMANDS, PURE_SPIN_WHEEL_DEMANDS)]
    for sign, name in [(1, "positive"), (-1, "negative")]:
        by_speed = {}
        # No-slip wheel speeds corresponding to the nominal CAD and the P1 command corners.
        for threshold in (45., 50., (2.7 + .226 * 4) / .060,
                          (3. + .226 * 2*np.pi) / .060, (2. + .226 * 13.) / .060, *PURE_SPIN_WHEEL_DEMANDS):
            above = sign * velocity >= threshold
            links = adjacent & above[:-1] & above[1:]
            edges = np.flatnonzero(np.diff(np.r_[False, links, False]))
            durations = rx[edges[1::2]] - rx[edges[::2]]
            by_speed[f"{threshold:.2f}"] = {"total_present_s": float(durations.sum()),
                                             "longest_continuous_s": float(durations.max(initial=0.))}
        out[name] = by_speed
    return out


def wheel_fit(d, ticks, channel, kt):
    seq, state, code, flags = d[:, [0, 3, 4, 5]].astype(np.int64).T
    point = code >> 8
    running = ((state & 15) == 4) & ((state >> 4 & 15) == 15)
    stage = (point - 1) % STAGES_PER_DIRECTION + 1
    legacy = (point >= 1) & (point <= LEGACY_LAST_POINT)
    release = np.isin(point, RELEASE_POINTS)
    cooling = np.isin(point, COOLING_POINTS)
    repeat = (point > RELEASE_POINTS[-1]) & (point <= LAST_POINT)
    stage[~legacy] = 0
    stage[repeat] = np.asarray(REPEAT_STAGES)[(point[repeat] - 81) % len(REPEAT_STAGES)]
    bit = 16 if channel == 7 else 32
    issue = ticks + d[:, 6] * 1e-6
    rx = ticks + d[:, channel + 7] * 1e-6
    current = d[:, channel + 4]
    speed = d[:, channel + 2]
    direct = d[:, channel + 8] == 1
    direct_stages = release | cooling | np.isin(stage, (2, *COASTS, *PULSES))
    if np.any(running & (direct != direct_stages)):
        raise ValueError("telemetry current/speed mode disagrees with schedule")
    if np.any(running & (release | cooling | np.isin(stage, COASTS)) & (abs(current) > .002)):
        raise ValueError("nonzero current command during coast or cooling")
    command_valid = running & (((flags >> 18) & 48) == 48) & (d[:, 6] > -16000000)
    feedback_valid = (command_valid & ((flags & bit) != 0) & (((flags >> 12) & bit) != 0)
                      & (d[:, channel + 7] > -16000000))
    valid = feedback_valid & ((flags & 256) == 0)
    # No integration across lost commands, stale CAN samples or mode changes.
    high_step_change = (stage[1:] == 21) & (np.diff(d[:, channel]) != 0)
    breaks = ((np.diff(seq) % 65536 != 1) | (np.diff(point) != 0) | (np.diff(valid) != 0) | high_step_change
              | (np.diff(issue) <= 0) | (np.diff(issue) > .003)
              | (np.diff(rx) <= 0) | (np.diff(rx) > .0035))
    edges = np.r_[0, np.flatnonzero(breaks) + 1, len(d)]
    design, target, labels = [], [], []
    starts, coast_raw, pulse_response, plateaus = {}, {}, {}, {}
    repeated_breakaway, repeated_pulses = {}, {}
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
                    entry = dict(onset_command_a=float(current[onset]),
                                 confirmation_command_a=float(current[last]))
                    if legacy[lo]:
                        starts[str(direction)] = entry
                    else:
                        repeated_breakaway[int(point[lo])] = entry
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
                if legacy[lo]:
                    pulse_response[str(point[lo])] = entry
                else:
                    repeated_pulses[int(point[lo])] = entry
        if legacy[lo] and seg in COASTS:
            # Report actual torque-current feedback counts once drive transients decay.
            moving = (rx[lo:hi] > issue[lo] + .020) & (abs(speed[lo:hi]) > .4)
            coast_raw.setdefault(int(point[lo]), []).extend(d[lo:hi, channel + 5][moving])
        # A repeated 2.5 A pulse can replace a primary pulse lost in transport.
        # Keep the original split when the primary has any accepted window.
        if not legacy[lo] and point[lo] not in (84, 90):
            continue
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
                key = str(point[lo]) if seg != 21 else f"{point[lo]}@{d[lo, channel]:+g}"
                plateaus.setdefault(key, []).append(np.column_stack(
                    (speed[lo:hi][usable], current[lo:hi][usable], d[lo:hi, channel+5][usable])))
        if seg == 21 and abs(d[lo, channel]) > 52:
            # Probe high demand separately: voltage saturation can decouple command current from torque.
            continue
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
    used_repeats = {}
    keep = np.ones(len(labels), dtype=bool)
    for primary, duplicate in ((12, 84), (40, 90)):
        repeated = labels == duplicate
        if not np.any(labels == primary) and repeated.any():
            used_repeats[str(primary)] = duplicate
            labels[repeated] = primary
        else:
            keep &= ~repeated
    x, y, labels = x[keep], y[keep], labels[keep]
    seg = (labels - 1) % STAGES_PER_DIRECTION + 1
    fit = ~np.isin(seg, (*CHIRPS, 24))  # Hold out both chirps and the stronger acceleration.
    result = dict(speed_coverage=speed_coverage(d, ticks, channel, running),
                  substitute_pulse_points=used_repeats,
                  breakaway=starts, current_pulse_response=pulse_response,
                  windows_by_point={str(p): int(sum(labels == p)) for p in np.unique(labels)},
                  moving_coast_feedback_raw={str(p): {"median": float(np.median(v)),
                                                     "abs_p95": float(np.quantile(np.abs(v), .95))}
                                             for p,v in coast_raw.items() if len(v)})
    if np.any(running & (point > LEGACY_LAST_POINT)):
        releases = coast_validation(point, state, running, seq, issue, rx, feedback_valid, speed, command_valid)
        result["validation"] = dict(coast_releases_by_point=releases,
                                    coast_repeatability_by_signed_target=summarize_releases(releases),
                                    breakaway_repeats_by_point={}, pulse_repeats_by_point={})
        if np.any(running & cooling):
            result["validation"]["cooling_by_point"] = {}
            for p in COOLING_POINTS:
                samples = np.flatnonzero(feedback_valid & (point == p))
                entry = {"n_fresh_samples": len(samples)}
                if len(samples):
                    first, last = samples[0], samples[-1]
                    entry.update(first_observed_temperature_c=float(d[first, channel + 6]),
                                 last_observed_temperature_c=float(d[last, channel + 6]),
                                 observed_span_s=float(rx[last] - rx[first]))
                result["validation"]["cooling_by_point"][str(p)] = entry
        for p in (82, 84, 88, 90):
            rows = np.flatnonzero(running & (point == p))
            direction = (-1 if state[rows[0]] & 8192 else 1) if len(rows) else None
            original_offset = STAGES_PER_DIRECTION if direction == -1 else 0
            original = int(stage[rows[0]]) + original_offset if len(rows) else None
            if p in (82, 88):
                entries = result["validation"]["breakaway_repeats_by_point"]
                repeated, baseline = repeated_breakaway.get(p), starts.get(str(direction))
            else:
                entries = result["validation"]["pulse_repeats_by_point"]
                repeated, baseline = repeated_pulses.get(p), pulse_response.get(str(original))
            entries[str(p)] = dict(direction=direction, original_point=original, original=baseline,
                                   repeat=repeated, status=("measured" if repeated is not None else
                                                           "insufficient data" if len(rows) else "missing"))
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
    if "validation" in result:
        result["validation"]["coast_repeatability_by_signed_target"] = summarize_releases(releases, coeff)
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
    if d.shape[1] not in (25, 39) or not np.isfinite(d).all():
        parser.error("expected finite I0..I24 or I0..I38 wheel telemetry")
    state = d[:, 3].astype(np.int64)
    code = d[:, 4].astype(int)
    trial = (state >> 4 & 15) == 15
    running = trial & ((state & 15) == 4)
    if (not running.any() or not np.all(((state[running] >> 15) & 3) == 2)
            or len(np.flatnonzero(running & ~np.r_[False, running[:-1]])) != 1):
        parser.error("expected a single dual-wheel identification run (trial 15)")
    clock = (d[:, 1].astype(np.int64) << 16) + d[:, 2].astype(np.int64)
    ticks = np.r_[0, np.cumsum(np.diff(clock) % 2**32)] * 1e-6
    points = set(code[running] >> 8)
    finished = trial & ((state & 15) == 5)
    legacy_reached = (set(range(1, LEGACY_LAST_POINT + 1)) <= points
                      or max(points) > LEGACY_LAST_POINT
                      or np.any(finished & ((code >> 8) >= LEGACY_LAST_POINT)))
    result = {}
    for side, col in (("left", 7), ("right", 16)):
        if legacy_reached:
            result[side] = wheel_fit(d, ticks, col, args.wheel_kt)
        else:
            result[side] = dict(status="incomplete run; measured speed coverage only",
                                speed_coverage=speed_coverage(d, ticks, col, running))
    coverage = [wheel["speed_coverage"] for wheel in result.values() if wheel["speed_coverage"]]
    if coverage:
        result["observed_peak_abs_rad_s"] = max(abs(v) for wheel in coverage for v in wheel["measured_range_rad_s"])
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
