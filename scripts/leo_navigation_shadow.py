#!/usr/bin/env python
"""ROS 1 shadow adapter for a single SQA/AMCL map correction."""

import json
import math
from threading import Lock

import rospy
import tf2_ros
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from leo_localization_gate import LocalizationGate, amcl_covariance_ok
from leo_pose_math import pose, rotation, rotation_yaw
from leo_pose_wire import TOPIC, decode


def ros_time(stamp):
    return rospy.Time(*divmod(stamp, 1000000000))


def rigid(position, orientation):
    return pose(rotation([orientation.x, orientation.y, orientation.z, orientation.w]),
                [position.x, position.y, position.z])


class NavigationShadow(object):
    def __init__(self):
        self.lock = Lock()
        self.buffer = tf2_ros.Buffer(cache_time=rospy.Duration(5))
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.odom_frame = rospy.get_param("~odom_frame", "odom_combined")
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")
        self.gate = LocalizationGate(
            rospy.get_param("~camera_xyz_m", [-.010, .0125, .195]),
            rospy.get_param("~camera_rpy_deg", [-1.1, -7.7, 2.7]))
        self.pending_amcl = None
        self.pending_visual = None
        self.output = rospy.Publisher("/leo/sqa_navigation/map_to_odom_candidate", TransformStamped, queue_size=2)
        self.status = rospy.Publisher("/leo/sqa_navigation/status", String, queue_size=2)
        self.inputs = [
            rospy.Subscriber(TOPIC, String, self.visual, queue_size=5),
            rospy.Subscriber(rospy.get_param("~amcl_topic", "/amcl_pose"),
                             PoseWithCovarianceStamped, self.amcl, queue_size=5),
            rospy.Subscriber(rospy.get_param("~wheel_topic", "/odom"), Odometry, self.wheel, queue_size=5),
        ]
        self.timer = rospy.Timer(rospy.Duration(.05), self.tick)

    def odom_at(self, stamp):
        try:
            transform = self.buffer.lookup_transform(self.odom_frame, self.base_frame, stamp)
            value = transform.transform
            return transform.header.stamp.to_nsec(), rigid(value.translation, value.rotation)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException, ValueError):
            return None, None

    def wheel(self, message):
        with self.lock:
            twist = message.twist.twist
            self.gate.observe_wheel(message.header.stamp.to_nsec(), twist.linear.x, twist.angular.z)

    def amcl(self, message):
        with self.lock:
            stamp = message.header.stamp.to_nsec()
            if self.pending_amcl is None or stamp > self.pending_amcl.header.stamp.to_nsec():
                self.pending_amcl = message

    def visual(self, message):
        try:
            packet = decode(message.data)
        except (ValueError, OverflowError):
            rospy.logwarn_throttle(5, "Ignoring an invalid SQA packet")
            return
        with self.lock:
            self.gate.observe_health(packet["stream"], packet["healthy"], packet["diagnostic"])
            if packet["kind"] == "pose" and (self.pending_visual is None
                    or packet["stamp_ns"] > self.pending_visual["stamp_ns"]):
                self.pending_visual = packet

    def update_amcl(self, now):
        message = self.pending_amcl
        if message is None:
            return
        stamp = message.header.stamp.to_nsec()
        if (stamp <= 0 or stamp > now or now - stamp > self.gate.amcl_age
                or message.header.frame_id.lstrip("/") != self.map_frame
                or not amcl_covariance_ok(message.pose.covariance)):
            self.pending_amcl = None
            if 0 < stamp <= now:
                self.gate.observe_amcl(stamp, None, None)
            return
        _, odom = self.odom_at(message.header.stamp)
        if odom is not None:
            p = message.pose.pose
            try:
                measured = rigid(p.position, p.orientation)
                if any(math.isnan(v) or math.isinf(v) for v in (p.position.x, p.position.y, p.position.z)):
                    measured = None
            except ValueError:
                measured = None
            self.gate.observe_amcl(stamp, measured, odom)
            self.pending_amcl = None

    def update_visual(self, now):
        packet = self.pending_visual
        if packet is None:
            return
        stamp = packet["stamp_ns"]
        if stamp > now or now - stamp > self.gate.visual_age:
            self.gate.observe_visual(packet, None, now)
            self.pending_visual = None
            return
        _, odom = self.odom_at(ros_time(stamp))
        if odom is not None:
            self.gate.observe_visual(packet, odom, now)
            self.pending_visual = None

    def tick(self, _event):
        now = rospy.Time.now()
        with self.lock:
            self.update_amcl(now.to_nsec())
            self.update_visual(now.to_nsec())
            stamp, odom = self.odom_at(rospy.Time())
            result = self.gate.decide(now.to_nsec(), stamp, odom)
            measurement_stamp = result.fix.stamp if result.fix else None
            measurement_age_ms = None
            if measurement_stamp is not None:
                measurement_age_ms = (now.to_nsec() - measurement_stamp) / 1000000.0
            self.status.publish(String(data=json.dumps(dict(
                stamp_ns=now.to_nsec(), source=result.source, reason=result.reason,
                hold_required=result.fix is None, visual_reason=self.gate.visual_reason,
                reset_required=self.gate.reset_required,
                stationary=self.gate.stationary(now.to_nsec()),
                measurement_stamp_ns=measurement_stamp, measurement_age_ms=measurement_age_ms))))
            if result.fix is None:
                return
            transform = result.fix.transform
            candidate = TransformStamped()
            candidate.header.stamp = now
            candidate.header.frame_id = self.map_frame
            candidate.child_frame_id = self.odom_frame
            candidate.transform.translation.x = transform[0, 3]
            candidate.transform.translation.y = transform[1, 3]
            yaw = rotation_yaw(transform)
            candidate.transform.rotation.z = math.sin(yaw / 2)
            candidate.transform.rotation.w = math.cos(yaw / 2)
            self.output.publish(candidate)


if __name__ == "__main__":
    rospy.init_node("leo_sqa_navigation_shadow")
    node = NavigationShadow()
    rospy.spin()
