"""Select one map correction from timestamped SQA and AMCL observations."""

from collections import deque, namedtuple

import numpy as np

from leo_pose_math import base_from_camera, flatten, planar_difference, pose, rotation


Fix = namedtuple("Fix", "stamp transform")
Decision = namedtuple("Decision", "source reason fix")


def amcl_covariance_ok(covariance):
    variances = np.asarray([covariance[0], covariance[7], covariance[35]], dtype=float)
    return bool(np.isfinite(variances).all() and (variances >= 0).all()
                and (variances <= [.25, .25, .16]).all()
                and np.any(variances > 0))


class LocalizationGate(object):
    visual_age = 750000000
    amcl_age = 1500000000
    odom_age = 350000000
    stationary_time = 500000000
    limit_distance = .18
    limit_yaw = .20
    required_visual_frames = 3

    def __init__(self, camera_xyz=(-.010, .0125, .195), camera_rpy=(-1.1, -7.7, 2.7)):
        self.camera_from_base = np.linalg.inv(base_from_camera(
            camera_xyz[0], camera_xyz[1], camera_xyz[2], camera_rpy))
        self.map_from_world = None
        self.anchor_stamp = None
        self.stream = None
        self.reset_required = False
        self.health = False
        self.amcl = deque(maxlen=32)
        self.amcl_stamp = None
        self.visual = None
        self.visual_reason = "waiting_for_sqa"
        self.vision_streak = 0
        self.last_visual_stamp = None
        self.wheel_stamp = None
        self.stationary_since = None
        self.mode = "HOLD"
        self.last_output = None
        self.active_fault = None

    def observe_wheel(self, stamp, linear, angular):
        if self.wheel_stamp is not None and stamp <= self.wheel_stamp:
            return
        continuous = self.wheel_stamp is not None and stamp - self.wheel_stamp <= self.odom_age
        self.wheel_stamp = stamp
        if not (abs(linear) <= .01 and abs(angular) <= .02):
            self.stationary_since = None
        elif not continuous or self.stationary_since is None:
            self.stationary_since = stamp

    def stationary(self, now):
        return (self.stationary_since is not None and self.wheel_stamp is not None
                and 0 <= now - self.wheel_stamp <= self.odom_age
                and now - self.stationary_since >= self.stationary_time)

    def observe_amcl(self, stamp, map_from_base, odom_from_base):
        if self.amcl_stamp is not None and stamp <= self.amcl_stamp:
            return
        self.amcl_stamp = stamp
        if map_from_base is None or odom_from_base is None:
            self.amcl.clear()
            return
        self.amcl.append(Fix(stamp, flatten(map_from_base).dot(np.linalg.inv(flatten(odom_from_base)))))

    def amcl_at(self, stamp):
        for fix in reversed(self.amcl):
            if fix.stamp <= stamp:
                if stamp - fix.stamp <= self.amcl_age:
                    return fix
                break
        return None

    def reject_visual(self, reason):
        self.vision_streak = 0
        self.visual_reason = reason
        if self.mode == "SQA":
            self.active_fault = reason
        return reason

    def match_stream(self, stream):
        if self.stream is None:
            self.stream = stream
        if self.stream == stream and not self.reset_required:
            return True
        self.reset_required = True
        self.reject_visual("visual_session_changed")
        return False

    def observe_health(self, stream, healthy, diagnostic):
        if self.match_stream(stream):
            self.health = healthy
            if not healthy:
                self.reject_visual(diagnostic)

    def close_enough(self, a, b, odom):
        distance, yaw = planar_difference(a.dot(odom), b.dot(odom))
        return distance <= self.limit_distance and yaw <= self.limit_yaw

    def observe_visual(self, packet, odom, now):
        if not self.match_stream(packet["stream"]):
            return self.visual_reason
        stamp = packet["stamp_ns"]
        if self.last_visual_stamp is not None and stamp <= self.last_visual_stamp:
            return "nonincreasing_sqa_stamp"
        self.last_visual_stamp = stamp
        if stamp > now:
            return self.reject_visual("future_sqa_stamp")
        if now - stamp > self.visual_age:
            return self.reject_visual("stale_sqa_stamp")
        if not self.health:
            return self.reject_visual("sqa_unhealthy")
        if odom is None:
            return self.reject_visual("capture_odom_missing")
        odom = flatten(odom)
        world_from_base = pose(rotation(packet["xyzw"]), packet["xyz"]).dot(self.camera_from_base)
        amcl = self.amcl_at(stamp)
        if self.map_from_world is None:
            if amcl is None or not self.stationary(now) or stamp < self.stationary_since:
                return self.reject_visual("waiting_for_stationary_anchor")
            self.map_from_world = amcl.transform.dot(odom).dot(np.linalg.inv(world_from_base))
            self.anchor_stamp = stamp
        map_from_base = flatten(self.map_from_world.dot(world_from_base))
        correction = map_from_base.dot(np.linalg.inv(odom))
        if self.visual is not None:
            if not self.close_enough(correction, self.visual.transform, odom):
                return self.reject_visual("sqa_jump")
            if stamp - self.visual.stamp > self.visual_age:
                self.vision_streak = 0
        if amcl is not None and not self.close_enough(correction, amcl.transform, odom):
            return self.reject_visual("sqa_amcl_disagreement")
        self.visual = Fix(stamp, correction)
        self.vision_streak += 1
        self.visual_reason = "sqa_valid"
        return self.visual_reason

    def hold(self, reason):
        self.mode = "HOLD"
        return Decision(self.mode, reason, None)

    def decide(self, now, odom_stamp, odom):
        if self.active_fault is not None:
            reason, self.active_fault = self.active_fault, None
            return self.hold(reason)
        if odom is None or self.wheel_stamp is None or not (
                0 <= now - odom_stamp <= self.odom_age and 0 <= now - self.wheel_stamp <= self.odom_age):
            return self.hold("navigation_odom_missing_or_stale")
        amcl = self.amcl_at(now)
        visual = self.visual
        fresh = visual is not None and 0 <= now - visual.stamp <= self.visual_age
        visual_ready = fresh and self.health and not self.reset_required and self.vision_streak >= self.required_visual_frames
        stopped = self.stationary(now)

        if self.mode == "SQA" and not visual_ready:
            reason = self.visual_reason if self.visual_reason != "sqa_valid" else "stale_sqa_stamp"
            return self.hold(reason)
        if self.mode == "AMCL" and amcl is None:
            return self.hold("amcl_missing_or_stale")
        if self.mode == "HOLD" and not stopped:
            return self.hold("waiting_for_stopped_base")

        if self.mode == "SQA" or (self.mode == "AMCL" and stopped and visual_ready):
            source, fix = "SQA", visual
        elif amcl is not None:
            source, fix = "AMCL", amcl
        else:
            return self.hold("amcl_missing_or_stale")
        if self.last_output is not None and not self.close_enough(fix.transform, self.last_output.transform, odom):
            return self.hold("source_disagreement")
        self.mode = source
        self.last_output = fix
        return Decision(source, "sqa_selected" if source == "SQA" else "amcl_selected", fix)
