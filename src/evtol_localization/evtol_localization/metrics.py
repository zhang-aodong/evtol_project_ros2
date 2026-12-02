"""Trajectory scores at common truth epochs. Distances are in metres."""
import numpy as np


def supported(query, samples, max_gap):
    hi = np.searchsorted(samples, query)
    left = np.clip(hi - 1, 0, len(samples) - 1)
    right = np.clip(hi, 0, len(samples) - 1)
    return ((query >= samples[0]) & (query <= samples[-1]) &
            ((query == samples[right]) | (samples[right] - samples[left] <= max_gap)))


def relative_rmse(times, errors, matched, blocks, horizon):
    # Interpolate the error at the earlier endpoint on its own uninterrupted segment.
    earlier = times - horizon
    valid = matched & supported(earlier, times[matched], 0.25)
    start_indices = np.clip(np.searchsorted(times, earlier), 0, len(times) - 1)
    valid &= (blocks == blocks[start_indices])
    if not valid.any():
        return None
    previous = np.column_stack([np.interp(earlier[valid], times[matched], axis[matched])
                                for axis in errors.T])
    return float(np.sqrt(np.mean(np.sum((errors[valid] - previous)**2, axis=1))))


def signed_error_statistics(values):
    count = len(values)
    std = float(np.std(values, ddof=1)) if count > 1 else None
    return {
        "signed_mean_m": float(np.mean(values)) if count else None,
        "sample_std_m": std,
        "two_sigma_m": 2 * std if std is not None else None,
        "rmse_m": float(np.sqrt(np.mean(values**2))) if count else None,
        "absolute_p95_m": float(np.percentile(np.abs(values), 95)) if count else None,
    }


def segment_scores(truth_ns, reference, est_ns, matched, errors, window, max_truth_gap_s,
                   max_estimate_gap_s, descent=False, ground_z_m=None):
    start, end = (truth_ns[0], truth_ns[-1]) if window is None else window
    if start >= end:
        raise ValueError("Accuracy window start must precede its end")
    in_window = (truth_ns >= start) & (truth_ns <= end)
    selected = in_window & matched
    truth_stamps = truth_ns[in_window]
    values = errors[selected]
    truth_intervals = np.diff(truth_stamps) * 1e-9
    estimate_intervals = np.diff(est_ns[(est_ns >= start) & (est_ns <= end)]) * 1e-9
    truth_gaps = int(np.sum(truth_intervals > max_truth_gap_s))
    estimate_gaps = int(np.sum(estimate_intervals > max_estimate_gap_s))
    boundary_gaps = ((max(0, int(truth_stamps[0]) - start) * 1e-9,
                      max(0, end - int(truth_stamps[-1])) * 1e-9)
                     if len(truth_stamps) else (None, None))
    has_boundary_truth = bool(len(truth_stamps) and truth_ns[0] <= start and end <= truth_ns[-1]
                              and max(boundary_gaps) <= max_truth_gap_s)
    phases = {name: signed_error_statistics(values[:, axis])
              for axis, name in enumerate(("east", "north", "up"))}
    distance = np.linalg.norm(values, axis=1)
    position_2sigma = (float(2 * np.sqrt(np.sum(np.var(values, axis=0, ddof=1))))
                       if len(values) > 1 else None)
    statistic = phases["up"]["two_sigma_m"] if descent else position_2sigma
    threshold = .5 if descent else 1.
    expected = len(truth_stamps)
    coverage = len(values) / expected if expected else 0.
    eligible = (window is not None and has_boundary_truth and len(values) > 1
                and coverage == 1. and truth_gaps == 0 and estimate_gaps == 0)
    within_limit = statistic < threshold if statistic is not None else None
    result = {
        "window_start_ns": int(start), "window_end_ns": int(end),
        "window_verified": window is not None,
        "truth_covers_window_boundaries": has_boundary_truth,
        "truth_start_gap_s": boundary_gaps[0], "truth_end_gap_s": boundary_gaps[1],
        "truth_epochs": expected, "matched_epochs": len(values), "coverage": coverage,
        "truth_gaps": truth_gaps, "estimate_gaps": estimate_gaps,
        "max_truth_gap_s": float(max(truth_intervals)) if len(truth_intervals) else None,
        "max_estimate_gap_s": float(max(estimate_intervals)) if len(estimate_intervals) else None,
        "position_2sigma_m": position_2sigma,
        "position_2sigma_definition": "2 * sqrt(Var(east) + Var(north) + Var(up)); sample variances",
        "position_3d_rmse_m": float(np.sqrt(np.mean(distance**2))) if len(distance) else None,
        "position_3d_p95_m": float(np.percentile(distance, 95)) if len(distance) else None,
        "acceptance_statistic": "up.two_sigma_m" if descent else "position_2sigma_m",
        "strict_limit_m": threshold, "within_limit": within_limit, "eligible": eligible,
        "passed": bool(eligible and within_limit),
        **phases,
    }
    if descent:
        # A fixed ground Z is appropriate only for the independently surveyed
        # landing surface, in the same map_enu datum as the reference.
        result["ground_z_map_enu_m"] = ground_z_m
        truth_up = reference[in_window, 2]
        result["truth_agl_m"] = None
        if ground_z_m is not None and len(truth_up):
            agl = truth_up - ground_z_m
            result["truth_agl_m"] = dict(start_m=float(agl[0]), end_m=float(agl[-1]),
                                         min_m=float(np.min(agl)), max_m=float(np.max(agl)))
    return result


def summarize(truth, estimate, local_vio, max_gap_s=0.6, *, max_truth_gap_s=.15,
              flight_window_ns=None, descent_window_ns=None, ground_z_m=None):
    """Each input is (monotonic int64 ns, Nx3 positions, N ENU yaw angles)."""
    truth_ns, reference, truth_yaw = truth
    est_ns, position, est_yaw = estimate
    for stamps, points, yaw in (truth, estimate):
        if len(stamps) < 2 or np.any(np.diff(stamps) <= 0):
            raise ValueError("Need at least two strictly increasing samples per trajectory")
        if not np.isfinite(points).all() or not np.isfinite(yaw).all():
            raise ValueError("Non-finite trajectory")
    times = (truth_ns - truth_ns[0]) * 1e-9
    epochs = (est_ns - truth_ns[0]) * 1e-9
    matched = supported(times, epochs, max_gap_s)
    if local_vio and matched.sum() < 2:
        raise ValueError("Insufficient common time coverage")
    sample = np.column_stack([np.interp(times, epochs, axis) for axis in position.T])
    if local_vio:
        i = np.flatnonzero(matched)[0]
        angle = truth_yaw[i] - np.interp(times[i], epochs, np.unwrap(est_yaw))
        c, s = np.cos(angle), np.sin(angle)
        rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        sample = (sample - sample[i]) @ rotation.T + reference[i]
    errors = sample - reference
    distance = np.linalg.norm(errors[matched], axis=1)
    # Split on missing estimates and on gaps in either original stream.
    boundary = np.r_[True, ~matched[:-1] | (np.diff(times) > 0.25)]
    for after_gap in epochs[1:][np.diff(epochs) > max_gap_s]:
        i = np.searchsorted(times, after_gap)
        if i < len(times):
            boundary[i] = True
    blocks = np.cumsum(boundary)
    kind = "aligned" if local_vio else "absolute"
    report = {
        "alignment": "first common pose: translation and yaw; unit scale" if local_vio else "session map_enu",
        "truth_epochs": len(times), "estimate_epochs": len(epochs),
        "matched_epochs": int(matched.sum()), "coverage": float(matched.mean()),
        f"{kind}_3d_rmse_m": float(np.sqrt(np.mean(distance**2))) if len(distance) else None,
        f"{kind}_3d_p95_m": float(np.percentile(distance, 95)) if len(distance) else None,
        "rpe_1s_rmse_m": relative_rmse(times, errors, matched, blocks, 1.) if matched.sum() > 1 else None,
        "rpe_5s_rmse_m": relative_rmse(times, errors, matched, blocks, 5.) if matched.sum() > 1 else None,
    }
    if not local_vio:
        report["full_trajectory"] = segment_scores(
            truth_ns, reference, est_ns, matched, errors, flight_window_ns, max_truth_gap_s, max_gap_s)
        report["terminal_descent"] = None
        if descent_window_ns is not None:
            report["terminal_descent"] = segment_scores(
                truth_ns, reference, est_ns, matched, errors, descent_window_ns, max_truth_gap_s,
                max_gap_s, descent=True, ground_z_m=ground_z_m)
    return report
