#!/usr/bin/env python3
"""Summarize one LEO ROS 1 navigation bag without starting a ROS graph."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path

from rosbags.highlevel import AnyReader


VELOCITY_TOPICS = ("/smoother_cmd_vel", "/leo_teb_verify/cmd_vel")
PLAN_TOPIC = "/move_base/TebLocalPlannerROS/local_plan"
GOAL_TOPICS = ("/move_base/goal", "/move_base_simple/goal")
RESULT_TOPIC = "/move_base/result"
CANCEL_TOPIC = "/move_base/cancel"
ODOM_TOPIC = "/odom"
COSTMAP_TOPICS = (
    "/move_base/local_costmap/costmap",
    "/move_base/local_costmap/costmap_updates",
)
ROSOUT_TOPICS = ("/rosout", "/rosout_agg")
STOP_OBSERVATION_NS = 5_000_000_000
STOP_HOLD_NS = 500_000_000
RELEVANT = set(VELOCITY_TOPICS + GOAL_TOPICS + COSTMAP_TOPICS + ROSOUT_TOPICS +
               (PLAN_TOPIC, RESULT_TOPIC, CANCEL_TOPIC, ODOM_TOPIC))


def read_events(path):
    events = []
    with AnyReader([path]) as reader:
        counts = Counter()
        for connection in reader.connections:
            counts[connection.topic] += connection.msgcount
        connections = [connection for connection in reader.connections
                       if connection.topic in RELEVANT]
        if not connections:
            return counts, events
        for connection, stamp, raw in reader.messages(connections=connections):
            topic = connection.topic
            if topic in GOAL_TOPICS or topic in COSTMAP_TOPICS or topic == CANCEL_TOPIC:
                events.append((stamp, topic, None))
                continue
            message = reader.deserialize(raw, connection.msgtype)
            if topic in VELOCITY_TOPICS:
                data = (float(message.linear.x), float(message.angular.z))
            elif topic == ODOM_TOPIC:
                p = message.pose.pose.position
                twist = message.twist.twist
                data = (float(p.x), float(p.y), float(twist.linear.x), float(twist.angular.z))
            elif topic == RESULT_TOPIC:
                status = message.status
                data = {"status": int(status.status), "text": status.text}
            elif topic == PLAN_TOPIC:
                data = len(message.poses)
            else:
                text = message.msg.lower()
                if not any(word in text for word in ("oscillat", "not feasible", "could not find a valid plan")):
                    continue
                data = message.msg
            events.append((stamp, topic, data))
    return counts, events


def summarize(path, window):
    counts, events = read_events(path)
    results = [(stamp, data) for stamp, topic, data in events if topic == RESULT_TOPIC]
    report = {
        "bag": str(path),
        "topics": dict(sorted(counts.items())),
        "move_base_results": dict(Counter(result["status"] for _, result in results)),
        "latest_result": results[-1][1] if results else None,
    }
    if not events:
        return report
    end = results[-1][0] if results else events[-1][0]
    starts = [stamp for stamp, topic, _ in events if topic in GOAL_TOPICS and stamp <= end]
    begin = max(end - int(window * 1e9), starts[-1] if starts else events[0][0])
    observed = [(stamp, topic, data) for stamp, topic, data in events if begin <= stamp <= end]
    odom = [data for _, topic, data in observed if topic == ODOM_TOPIC]
    commands = {}
    for topic in VELOCITY_TOPICS:
        values = [data for _, name, data in observed if name == topic]
        if values:
            turns = [angular for _, angular in values if abs(angular) > 0.02]
            commands[topic] = {
                "samples": len(values),
                "peak_linear_abs_mps": max(abs(x) for x, _ in values),
                "peak_angular_abs_radps": max(abs(z) for _, z in values),
                "turn_sign_changes": sum(a * b < 0 for a, b in zip(turns, turns[1:])),
                "last_sample_before_result": values[-1],
            }
    seen_messages = set()
    log_events = []
    for stamp, topic, data in events:
        if not begin <= stamp <= end + 2_000_000_000:
            continue
        if topic in ROSOUT_TOPICS and data not in seen_messages:
            log_events.append({"seconds_before_result": (end - stamp) / 1e9, "message": data})
            seen_messages.add(data)
    report.update({
        "window_s": (end - begin) / 1e9,
        "local_plan_samples": sum(topic == PLAN_TOPIC for _, topic, _ in observed),
        "costmap_samples": sum(topic in COSTMAP_TOPICS for _, topic, _ in observed),
        "cancel_samples": sum(topic == CANCEL_TOPIC for _, topic, _ in observed),
        "odom_samples": len(odom),
        "odom_net_m": math.hypot(odom[-1][0] - odom[0][0], odom[-1][1] - odom[0][1]) if len(odom) > 1 else None,
        "odom_max_distance_from_window_start_m": max(
            (math.hypot(x - odom[0][0], y - odom[0][1]) for x, y, _, _ in odom),
            default=None,
        ),
        "commands": commands,
        "matching_log_messages": log_events,
    })
    if results:
        after = [(stamp, topic, data) for stamp, topic, data in events
                 if end <= stamp <= end + STOP_OBSERVATION_NS
                 and topic in VELOCITY_TOPICS + (ODOM_TOPIC,)]
        report["first_samples_after_result"] = {
            topic: next((data for _, name, data in after if name == topic), None)
            for topic in VELOCITY_TOPICS + (ODOM_TOPIC,)
        }
        odom_after = [(stamp, data) for stamp, topic, data in after if topic == ODOM_TOPIC]
        settled_at = None
        previous_stamp = None
        for stamp, (_, _, linear, angular) in odom_after:
            if previous_stamp is not None and stamp - previous_stamp > 200_000_000:
                settled_at = None
            if math.isfinite(linear) and math.isfinite(angular) and abs(linear) <= 0.01 and abs(angular) <= 0.02:
                if settled_at is None:
                    settled_at = stamp
            else:
                settled_at = None
            previous_stamp = stamp
        report["odom_after_result"] = {
            "samples": len(odom_after),
            "observed_until_s": (previous_stamp - end) / 1e9 if previous_stamp is not None else None,
            "settled_since_s": (settled_at - end) / 1e9
            if settled_at is not None and previous_stamp - settled_at >= STOP_HOLD_NS else None,
        }
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="ROS 1 .bag file")
    parser.add_argument("--window", type=float, default=15.0, help="seconds before the latest result")
    args = parser.parse_args()
    if not math.isfinite(args.window) or args.window <= 0:
        parser.error("--window must be a finite positive number")
    print(json.dumps(summarize(args.bag, args.window), indent=2, ensure_ascii=True))


if __name__ == "__main__":
    main()
