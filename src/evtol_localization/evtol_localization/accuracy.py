"""Read-only live evaluator. Only this process subscribes to reference truth."""
import argparse
import json
import math
from pathlib import Path
import re
import time

import numpy as np
from evtol_simulation.localization_trace import clock_domain, trace_qos, trace_topic, wall_now_ns

from .latency import ENDPOINTS, LatencyAudit
from .metrics import summarize
from .settings import MODULES


def full_gateway_window(statuses):
    """The controller's landed phase follows its independent touchdown check."""
    for session, start, phase, epoch in statuses:
        if phase == "landed" and isinstance(start, int) and 0 < start < epoch:
            if any(other == session and start == takeoff and before < epoch and state == "takeoff"
                   for other, takeoff, state, before in statuses):
                return start, epoch
    return None


def write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf8")


def main(args=None):
    import sys
    argv = sys.argv if args is None else ["accuracy", *args]
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=MODULES, required=True)
    parser.add_argument("--namespace", default="drone1")
    parser.add_argument("--estimate-topic")
    parser.add_argument("--seconds", type=float, default=60.)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--flight-window", action="store_true",
                        help="Use independently logged takeoff through confirmed touchdown.")
    parser.add_argument("--flight-start-ns", type=int)
    parser.add_argument("--flight-end-ns", type=int)
    parser.add_argument("--descent-start-ns", type=int, help="Independently verified descent start in ROS epoch ns.")
    parser.add_argument("--descent-end-ns", type=int,
                        help="Independently verified touchdown in ROS epoch ns. Defaults to gateway touchdown.")
    parser.add_argument("--ground-z-m", type=float, help="Surveyed flat landing surface elevation in session map_enu.")
    parser.add_argument("--max-truth-gap-s", type=float, default=.15)
    parser.add_argument("--max-estimate-gap-s", type=float)
    parser.add_argument("--latency-run", help="Unique live run ID set in EVTOL_LOCALIZATION_ACCEPTANCE_RUN.")
    latency_options = parser.add_mutually_exclusive_group()
    latency_options.add_argument("--latency-metric", choices=["publish_to_solution"],
                                 help="Time from IMU publish return to fused odometry publish return.")
    latency_options.add_argument("--latency-endpoint", choices=ENDPOINTS,
                                 help="Select the endpoint for UE source-sample latency.")
    parser.add_argument("--latency-events", type=Path, help="Save raw, accepted trace messages as NDJSON.")
    evidence = parser.add_mutually_exclusive_group()
    evidence.add_argument("--evidence-output", type=Path, help="Save captured trajectories, phase and latency evidence.")
    evidence.add_argument("--evidence-input", type=Path, help="Recalculate from a saved live capture.")
    parser.add_argument("--require-pass", action="store_true", help="Exit with code 2 if any acceptance check fails.")
    if "--ros-args" in argv:
        from rclpy.utilities import remove_ros_args

        application_args = remove_ros_args(argv)
    else:
        application_args = argv
    opts = parser.parse_args(application_args[1:])
    if not math.isfinite(opts.seconds) or opts.seconds <= 0:
        parser.error("--seconds must be positive and finite")
    local = opts.mode == "camera_imu"
    max_estimate_gap = opts.max_estimate_gap_s
    if max_estimate_gap is None:
        max_estimate_gap = .15 if opts.mode.startswith("dgnss_") else .6
    if not all(math.isfinite(value) and value > 0 for value in (opts.max_truth_gap_s, max_estimate_gap)):
        parser.error("Gap limits must be positive and finite")
    if opts.ground_z_m is not None and not math.isfinite(opts.ground_z_m):
        parser.error("--ground-z-m must be finite")
    manual_flight = (opts.flight_start_ns, opts.flight_end_ns)
    if any(value is not None for value in manual_flight):
        if not all(isinstance(value, int) and value > 0 for value in manual_flight) or manual_flight[0] >= manual_flight[1]:
            parser.error("Supply positive --flight-start-ns and --flight-end-ns in increasing order")
        if opts.flight_window:
            parser.error("Choose --flight-window or manual flight endpoints")
    else:
        manual_flight = None
    if (opts.descent_end_ns is not None and opts.descent_start_ns is None
            or any(value is not None and value <= 0 for value in (opts.descent_start_ns, opts.descent_end_ns))):
        parser.error("Supply a positive --descent-start-ns and optionally --descent-end-ns")
    if opts.latency_events and not opts.latency_run and opts.evidence_input is None:
        parser.error("--latency-events requires --latency-run")
    root = "/" + opts.namespace.strip("/")
    suffix = "/localization/vio/odometry" if local else "/localization/odometry"
    topics = [root + "/ground_truth/local_odometry", opts.estimate_topic or root + suffix]
    if topics[0] == topics[1]:
        parser.error("Estimate and reference must be different topics")
    frames = ["map_enu", "vio_odom" if local else "map_enu"]
    tracks = [[], []]
    statuses = []
    origin_sessions = set()
    failures = set()
    latency = LatencyAudit(opts.latency_run, clock_domain()) if opts.latency_run else None

    def flight_status(message):
        try:
            value = json.loads(message.data)
            session, epoch, phase = value["session_id"], value["stamp_ns"], value["phase"]
            if isinstance(session, str) and session and isinstance(epoch, int):
                statuses.append((session, value.get("takeoff_stamp_ns"), phase, epoch))
        except (TypeError, ValueError, KeyError):
            pass

    def record_trace(message):
        try:
            event = json.loads(message.data)
        except ValueError:
            latency.invalid_events += 1
        else:
            latency.add(event)

    def record(index, msg):
        received = wall_now_ns() if index == 1 and latency is not None else None
        if index == 1 and local and not tracks[1]:
            if re.fullmatch(r"vio_odom(?:_epoch_[1-9][0-9]*)?", msg.header.frame_id):
                frames[1] = msg.header.frame_id
        if msg.header.frame_id != frames[index] or msg.child_frame_id != root[1:] + "/base_link":
            failures.add(f"Frame changed or unexpected on {topics[index]}: {msg.header.frame_id}, "
                         f"{msg.child_frame_id}. Evaluate each local VIO epoch separately.")
            return
        t = int(msg.header.stamp.sec)*1_000_000_000 + msg.header.stamp.nanosec
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        if not all(math.isfinite(component) for component in (p.x, p.y, p.z, yaw)):
            failures.add(f"Non-finite trajectory on {topics[index]}")
            return
        if tracks[index]:
            if t == tracks[index][-1][0]:
                return
            if t < tracks[index][-1][0]:
                failures.add("Time moved backwards; evaluate one session at a time")
                return
        tracks[index].append((t, (p.x, p.y, p.z), yaw))
        if received is not None:
            latency.add(dict(stage="downstream_receive", stamp_ns=t, wall_ns=received,
                             run_id=latency.run_id, clock_domain=latency.clock_domain))

    if opts.evidence_input is not None:
        try:
            saved = json.loads(opts.evidence_input.read_text(encoding="utf8"))
            if saved["version"] != 1 or saved["mode"] != opts.mode or saved["topics"] != topics:
                raise ValueError("Evidence version, mode or topics do not match command options")
            tracks, frames, statuses = saved["tracks"], saved["frames"], saved["statuses"]
            origin_sessions = set(saved["origin_sessions"])
            failures.update(saved["errors"])
            saved_trace = saved["trace"]
            if saved_trace:
                if opts.latency_run and opts.latency_run != saved_trace["run_id"]:
                    raise ValueError("Evidence contains a different latency run ID")
                latency = LatencyAudit(saved_trace["run_id"], saved_trace["clock_domain"])
                for event in saved_trace["events"]:
                    latency.add(event)
                latency.rejected_clock_events = saved_trace["rejected_clock_events"]
                latency.invalid_events = saved_trace["invalid_events"]
                latency.conflicts = saved_trace["conflicts"]
            else:
                latency = None
        except (KeyError, OSError, TypeError, ValueError) as exc:
            parser.error(f"Invalid saved evidence: {exc}")
    else:
        import rclpy
        from evtol_perception_interfaces.msg import ReferenceOrigin
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from std_msgs.msg import String

        latched = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        rclpy.init(args=argv[1:])
        node = Node("ego_localization_accuracy")
        try:
            for idx, topic in enumerate(topics):
                node.create_subscription(Odometry, topic, lambda m, i=idx: record(i, m), qos_profile_sensor_data)
            if not local:
                node.create_subscription(ReferenceOrigin, "/simulation/reference_origin",
                                         lambda msg: origin_sessions.add(msg.session_id) if msg.session_id else None,
                                         latched)
                node.create_subscription(String, root + "/control/flight_status", flight_status, latched)
            if latency is not None:
                node.create_subscription(String, trace_topic(root), record_trace, trace_qos())
            until = time.monotonic() + opts.seconds
            while rclpy.ok() and time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=min(0.2, max(0., until - time.monotonic())))
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    trace_events = [event for stage in latency.events.values() for event in stage.values()] if latency else []
    if opts.evidence_output:
        trace = None
        if latency is not None:
            trace = dict(run_id=latency.run_id, clock_domain=latency.clock_domain, events=trace_events,
                         rejected_clock_events=latency.rejected_clock_events, invalid_events=latency.invalid_events,
                         conflicts=latency.conflicts)
        write_json(opts.evidence_output, dict(version=1, mode=opts.mode, topics=topics, frames=frames, tracks=tracks,
                                              origin_sessions=sorted(origin_sessions), statuses=statuses,
                                              errors=sorted(failures), trace=trace))
    gateway_window = full_gateway_window(statuses)
    flight_window = manual_flight or (gateway_window if opts.flight_window else None)
    descent_window = None
    if opts.flight_window and flight_window is None:
        failures.add("Complete takeoff through touchdown phases were not observed")
    if opts.descent_start_ns is not None:
        descent_end = opts.descent_end_ns or (gateway_window[1] if gateway_window else None)
        if descent_end is None or opts.descent_start_ns >= descent_end:
            failures.add("Terminal descent lacks a valid independently verified touchdown endpoint")
        else:
            descent_window = opts.descent_start_ns, descent_end
            if flight_window and not (flight_window[0] <= descent_window[0] < descent_window[1] <= flight_window[1]):
                failures.add("Terminal descent is outside the specified flight window")
                descent_window = None
    session_ids = origin_sessions | {item[0] for item in statuses}
    if len(session_ids) > 1:
        failures.add("Multiple session IDs observed; evaluate one session at a time")
    if any(len(track) < 2 for track in tracks):
        failures.add(f"Insufficient trajectory samples: {[len(t) for t in tracks]}")
    scores = {}
    if all(len(track) >= 2 for track in tracks):
        arrays = [tuple(np.asarray(values) for values in zip(*track)) for track in tracks]
        try:
            scores = summarize(*arrays, local, max_gap_s=max_estimate_gap, max_truth_gap_s=opts.max_truth_gap_s,
                               flight_window_ns=flight_window, descent_window_ns=descent_window,
                               ground_z_m=opts.ground_z_m)
        except ValueError as exc:
            failures.add(str(exc))
    latency_scores = None
    if latency is not None:
        start, end = flight_window or (None, None)
        observed_flight = scores.get("full_trajectory", {})
        publish_to_solution = (opts.latency_metric == "publish_to_solution" or
                               (opts.latency_endpoint is None and opts.mode in ("dgnss_imu", "dgnss_imu_5g")))
        endpoint = "estimator_publish" if publish_to_solution else (opts.latency_endpoint or "downstream_receive")
        latency_scores = latency.summarize(
            endpoint, start, end,
            window_verified=observed_flight.get("truth_covers_window_boundaries", False)
            and bool(flight_window) and not failures,
            max_output_gap_s=max_estimate_gap,
            start_stage="imu_publish" if publish_to_solution else "source_sample",
            observed_epochs=(row[0] for row in tracks[1]) if publish_to_solution else (),
        )
        if opts.latency_events:
            opts.latency_events.parent.mkdir(parents=True, exist_ok=True)
            with opts.latency_events.open("w", encoding="utf8") as stream:
                for event in trace_events:
                    stream.write(json.dumps(event, separators=(",", ":")) + "\n")
    passed = (not failures and (scores.get("full_trajectory") or {}).get("passed", False)
              and (scores.get("terminal_descent") or {}).get("passed", False)
              and (latency_scores or {}).get("passed", False))
    report = dict(mode=opts.mode, topics=topics, frames=frames, sessions=sorted(session_ids),
                  flight_window_source=("operator_verified" if manual_flight else "gateway" if flight_window else None),
                  errors=sorted(failures), latency=latency_scores, acceptance_passed=passed, **scores)
    print(json.dumps(report, indent=2, allow_nan=False))
    if opts.output:
        write_json(opts.output, report)
    if opts.require_pass and not passed:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
