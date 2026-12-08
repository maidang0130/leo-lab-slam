#!/usr/bin/env python3
"""Exercise the navigation source selector using a motion bag and recorded SQA poses."""

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter
import json
from pathlib import Path
import re

import numpy as np
from rosbags.highlevel import AnyReader

from leo_localization_gate import LocalizationGate, amcl_covariance_ok
from leo_pose_math import planar_difference, planar_pose, pose, rotation, rotation_yaw
from leo_pose_wire import decode


NS = 10**9
STEP = 50_000_000
STREAM = "a" * 32
SCENARIOS = ("nominal", "delay", "dropout", "tracking_lost", "pose_jump",
             "amcl_disagrees", "both_unavailable", "stream_restart", "odometry_dropout")


def stamp(message):
    t = message.header.stamp
    return t.sec * NS + t.nanosec


def rigid(position, q):
    return pose(rotation([q.x, q.y, q.z, q.w]), [position.x, position.y, position.z])


def telemetry(path, amcl_topic):
    events = []
    transforms = {}
    with AnyReader([path]) as reader:
        wanted = [c for c in reader.connections if c.topic in (amcl_topic, "/odom", "/tf")]
        for conn, arrival, raw in reader.messages(connections=wanted):
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic == "/odom":
                twist = msg.twist.twist
                events.append((arrival, "wheel", (stamp(msg), twist.linear.x, twist.angular.z)))
            elif conn.topic == amcl_topic:
                if msg.header.frame_id.lstrip("/") != "map":
                    raise ValueError("AMCL pose frame must be map")
                p = msg.pose.pose
                matrix = rigid(p.position, p.orientation) if amcl_covariance_ok(msg.pose.covariance) else None
                events.append((arrival, "amcl", (stamp(msg), matrix)))
            else:
                for tf in msg.transforms:
                    parent = tf.header.frame_id.lstrip("/")
                    if (parent, tf.child_frame_id.lstrip("/")) == ("odom_combined", "base_footprint"):
                        value = tf.transform
                        yaw = rotation_yaw(rotation(
                            [value.rotation.x, value.rotation.y, value.rotation.z, value.rotation.w]))
                        transforms.setdefault(stamp(tf), (arrival, value.translation.x, value.translation.y, yaw))
    times = sorted(transforms)
    if len(times) < 2 or not any(event[1] == "amcl" for event in events):
        raise ValueError("Need AMCL poses and recorded odom_combined to base_footprint TF")
    received = [transforms[t][0] for t in times]
    if any(a > b for a, b in zip(received, received[1:])):
        raise ValueError("Recorded navigation TF receipts must be ordered")
    positions = np.asarray([transforms[t][1:] for t in times])
    positions[:, 2] = np.unwrap(positions[:, 2])
    return events, (times, received, positions)


def load_visual(observed, clock_log):
    data = json.loads(observed.read_text(encoding="utf-8"))
    if len(data["states"]) != len(data["poses"]) or not set(data["states"]) <= {2, 5}:
        raise ValueError("Use a nominal SQA recording with one healthy state per pose")
    ages = dict((int(stamp), round(float(age) * 1e6)) for stamp, age in re.findall(
        r"^POSE_AGE ([0-9]+) ([0-9.-]+) ms$", clock_log.read_text(encoding="utf-8"), re.M))
    events = []
    for row in data["poses"]:
        t, frame = row[:2]
        if t not in ages or ages[t] < 0 or frame.lstrip("/") != "slam_world":
            raise ValueError("Each visual pose needs a nonnegative recorded age and the expected frame")
        packet = decode(json.dumps(dict(kind="pose", stream=STREAM, healthy=True, diagnostic="POSE_OK",
                                        stamp_ns=t, xyz=row[2:5], xyzw=row[5:9])))
        events.append((t + ages[t], "visual", packet))
    if not events:
        raise ValueError("The visual log has no poses")
    return events


def replay_events(events, scenario, start, stop):
    fault_time = start + 350_000_000
    resume_time = stop + 600_000_000
    injected = False
    result = []
    for receipt, kind, value in events:
        window = fault_time <= receipt < resume_time
        if kind == "visual":
            if scenario in ("dropout", "amcl_disagrees", "both_unavailable") and window:
                continue
            if scenario == "delay" and window:
                receipt += NS
            if scenario == "tracking_lost" and window:
                value = dict(value, healthy=False, diagnostic="TRACKING_NOT_OK")
            if scenario == "pose_jump" and window and not injected:
                value = dict(value, xyz=[value["xyz"][0] + .5, *value["xyz"][1:]])
                injected = True
            if scenario == "stream_restart" and receipt >= fault_time:
                value = dict(value, stream="b"*32)
        elif kind == "wheel" and scenario == "odometry_dropout" and window:
            continue
        elif kind == "amcl" and (window or scenario == "amcl_disagrees" and receipt >= fault_time):
            if scenario == "both_unavailable":
                value = (value[0], None)
            if scenario == "amcl_disagrees" and value[1] is not None:
                value = (value[0], planar_pose(.6, 0, 0).dot(value[1]))
        result.append((receipt, kind, value))
    return sorted(result, key=lambda event: event[0])


def simulate(events, odometry, start, stop, scenario):
    events = replay_events(events, scenario, start, stop)
    t, receipts, rows = odometry
    gate = LocalizationGate()
    event_index = 0
    pending_amcl = pending_visual = None
    previous_source = None
    transitions, holds = [], []
    failures, active_counts = Counter(), Counter()
    first_sync_error = None
    begin, end = start - 5*NS, stop + 9*NS

    def odom_at(stamp_ns, now):
        right = bisect_left(t, stamp_ns)
        if right >= len(t) or receipts[right] > now:
            return None
        if t[right] == stamp_ns:
            return planar_pose(*rows[right])
        if right == 0:
            return None
        left = right - 1
        fraction = (stamp_ns - t[left]) / (t[right] - t[left])
        return planar_pose(*(rows[left] + fraction*(rows[right]-rows[left])))

    for now in range(begin, end + 1, STEP):
        while event_index < len(events) and events[event_index][0] <= now:
            receipt, kind, value = events[event_index]
            event_index += 1
            if receipt < begin - 2*NS:
                continue
            if kind == "wheel":
                gate.observe_wheel(*value)
            elif kind == "amcl":
                pending_amcl = value
            else:
                gate.observe_health(value["stream"], value["healthy"], value["diagnostic"])
                if pending_visual is None or value["stamp_ns"] > pending_visual["stamp_ns"]:
                    pending_visual = value

        if pending_amcl is not None:
            amcl_stamp, matrix = pending_amcl
            captured = odom_at(amcl_stamp, now)
            if captured is not None or matrix is None or now - amcl_stamp > gate.amcl_age:
                gate.observe_amcl(amcl_stamp, matrix, captured)
                pending_amcl = None
        if pending_visual is not None:
            captured = odom_at(pending_visual["stamp_ns"], now)
            if captured is not None or now - pending_visual["stamp_ns"] > gate.visual_age:
                reason = gate.observe_visual(pending_visual, captured, now)
                if reason != "sqa_valid":
                    failures[reason] += 1
                pending_visual = None

        i = bisect_right(receipts, now) - 1
        current = planar_pose(*rows[i]) if i >= 0 else None
        decision = gate.decide(now, t[i] if i >= 0 else 0, current)
        offsets = (now - start) / NS
        if decision.source != previous_source:
            transitions.append(dict(seconds_from_motion=round(offsets, 3), source=decision.source,
                                    reason=decision.reason, stationary=gate.stationary(now)))
            previous_source = decision.source
        if start <= now <= stop:
            active_counts[decision.source] += 1
        if decision.source == "HOLD" and now >= start + 350_000_000:
            holds.append((now, decision.reason))
        if decision.source == "SQA" and first_sync_error is None:
            first_sync_error = planar_difference(
                decision.fix.transform.dot(current), gate.amcl_at(now).transform.dot(current))

    fallbacks = [row for row in transitions if row["source"] == "AMCL" and row["seconds_from_motion"] > 0]
    held_during_motion = [event for event in holds if event[0] < stop]
    aligned_before_motion = any(row["source"] == "SQA" and row["seconds_from_motion"] < 0 for row in transitions)
    all_switches_at_rest = all(row["stationary"] for row in transitions if row["source"] != "HOLD")
    if scenario == "nominal":
        passed = aligned_before_motion and active_counts["HOLD"] == active_counts["AMCL"] == 0
    elif scenario == "amcl_disagrees":
        passed = bool(held_during_motion and not fallbacks and gate.mode == "HOLD"
                      and any(reason == "source_disagreement" for _, reason in holds))
    elif scenario == "stream_restart":
        passed = bool(held_during_motion and fallbacks and gate.reset_required and gate.mode == "AMCL")
    elif scenario == "both_unavailable":
        passed = bool(held_during_motion and fallbacks and gate.mode == "SQA"
                      and fallbacks[0]["seconds_from_motion"] >= (stop-start)/NS + .6)
    else:
        passed = bool(held_during_motion and fallbacks and gate.mode == "SQA")
    return dict(passed=bool(passed and all_switches_at_rest), first_motion_tick_states=dict(active_counts),
                switches_only_at_rest=all_switches_at_rest, states=transitions,
                visual_rejections=dict(failures), hold_reasons=dict(Counter(reason for _, reason in holds)),
                first_held_seconds=round((holds[0][0]-start)/NS, 3) if holds else None,
                first_held_reason=holds[0][1] if holds else None, final_source=gate.mode,
                requires_reanchor=gate.reset_required, first_sqa_agreement=first_sync_error)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry", type=Path)
    parser.add_argument("observed", type=Path)
    parser.add_argument("clock_log", type=Path)
    parser.add_argument("--amcl-topic", default="/amcl_pose")
    args = parser.parse_args()
    recorded, odom_tf = telemetry(args.telemetry, args.amcl_topic)
    visual = load_visual(args.observed, args.clock_log)
    forward = [value[0] for _, kind, value in recorded if kind == "wheel" and abs(value[1]) >= .035]
    if not forward:
        raise SystemExit("Need an actual forward movement in the telemetry")
    start = forward[0]
    stop = start
    for t in forward[1:]:
        if t - stop > 350_000_000:
            break
        stop = t
    if stop - start < NS:
        raise SystemExit("Use a recording with a sustained first forward movement")
    results = {scenario: simulate(recorded + visual, odom_tf, start, stop, scenario) for scenario in SCENARIOS}
    print(json.dumps(dict(start_stamp_ns=start, stop_stamp_ns=stop, scenarios=results), indent=2, allow_nan=False))
    raise SystemExit(0 if all(case["passed"] for case in results.values()) else 1)
