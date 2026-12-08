#!/usr/bin/env python
"""Exercise the built TEB plugin on a private ROS 1 master without a robot."""
from __future__ import print_function

import os
import signal
import socket
import subprocess
import sys
import tempfile
import time


RESOLUTION = 0.05
WIDTH = 96
HEIGHT = 80
ORIGIN_X = -2.0
ORIGIN_Y = -2.0
FOOTPRINT = [[-0.35, -0.225], [-0.35, 0.225], [0.06, 0.225], [0.06, -0.225]]
OBSTACLE_NEAR = 0.25
OBSTACLE_FAR = 0.55
COSTMAP_INPUT = "/leo_teb_regression/local_map"
VELOCITY_TOPIC = "/leo_teb_regression/cmd_vel"
REJECTION = "trajectory is not feasible"


def wait_for(check, seconds, message):
    deadline = time.time() + seconds
    while time.time() < deadline:
        if check():
            return
        time.sleep(0.05)
    raise RuntimeError(message)


def stop_process(process):
    if process is None or process.poll() is not None:
        return
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(process.pid, signum)
        except OSError:
            if process.poll() is None:
                raise
            return
        deadline = time.time() + 2
        while process.poll() is None and time.time() < deadline:
            time.sleep(0.05)
        if process.poll() is not None:
            return
    process.wait()


def cells(blocked):
    if not blocked:
        return [0] * (WIDTH * HEIGHT)
    row = [
        100 if OBSTACLE_NEAR <= ORIGIN_X + (column + 0.5) * RESOLUTION < OBSTACLE_FAR else 0
        for column in range(WIDTH)
    ]
    return row * HEIGHT


def costmap(map_topic):
    return {
        "global_frame": "map",
        "robot_base_frame": "base_footprint",
        "update_frequency": 10.0,
        "publish_frequency": 5.0,
        "always_send_full_costmap": True,
        "rolling_window": False,
        "footprint": FOOTPRINT,
        "plugins": [{"name": "static_layer", "type": "costmap_2d::StaticLayer"}],
        "static_layer": {"map_topic": map_topic, "first_map_only": False},
    }


def navigation_parameters():
    return {
        "base_global_planner": "global_planner/GlobalPlanner",
        "base_local_planner": "teb_local_planner/TebLocalPlannerROS",
        "planner_frequency": 0.0,
        "controller_frequency": 10.0,
        "planner_patience": 2.0,
        "controller_patience": 2.0,
        "oscillation_timeout": 0.0,
        "recovery_behavior_enabled": False,
        "global_costmap": costmap("/leo_teb_regression/global_map"),
        "local_costmap": costmap(COSTMAP_INPUT),
        "TebLocalPlannerROS": {
            "odom_topic": "/leo_teb_regression/odom",
            "map_frame": "map",
            "footprint_model": {"type": "polygon", "vertices": FOOTPRINT},
            "include_costmap_obstacles": False,
            "max_global_plan_lookahead_dist": 2.0,
            "feasibility_check_no_poses": 20,
            "enable_homotopy_class_planning": False,
        },
    }


def run_cases(move_base, expected_library):
    import actionlib
    import rospy
    import tf2_ros
    from actionlib_msgs.msg import GoalStatus
    from geometry_msgs.msg import TransformStamped, Twist
    from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rosgraph_msgs.msg import Log

    def grid(blocked):
        message = OccupancyGrid()
        message.header.frame_id = "map"
        message.header.stamp = rospy.Time.now()
        message.info.resolution = RESOLUTION
        message.info.width, message.info.height = WIDTH, HEIGHT
        message.info.origin.position.x = ORIGIN_X
        message.info.origin.position.y = ORIGIN_Y
        message.info.origin.orientation.w = 1.0
        message.data = cells(blocked)
        return message

    commands = []
    rejection_events = []
    costmaps = []

    def on_command(message):
        commands.append((message.linear.x, message.linear.y, message.angular.z))

    def on_log(message):
        if message.name == "/move_base" and REJECTION in message.msg:
            rejection_events.append(message.msg)

    def has_local_obstacle():
        if not costmaps:
            return False
        message = costmaps[-1]
        column = int((0.40 - message.info.origin.position.x) / message.info.resolution)
        row = int((0.0 - message.info.origin.position.y) / message.info.resolution)
        if 0 <= column < message.info.width and 0 <= row < message.info.height:
            return message.data[row * message.info.width + column] == 100
        return False

    def nonzero(values):
        return any(abs(value) > 1e-6 for value in values)

    def send_goal():
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = 1.0
        goal.target_pose.pose.orientation.w = 1.0
        client.send_goal(goal)

    # Keep publishers, subscribers and the TF broadcaster alive for both cases.
    global_map = rospy.Publisher("/leo_teb_regression/global_map", OccupancyGrid, queue_size=1, latch=True)
    local_map = rospy.Publisher(COSTMAP_INPUT, OccupancyGrid, queue_size=1, latch=True)
    odom = rospy.Publisher("/leo_teb_regression/odom", Odometry, queue_size=1, latch=True)
    subscribers = [
        rospy.Subscriber(VELOCITY_TOPIC, Twist, on_command),
        rospy.Subscriber("/rosout", Log, on_log),
        rospy.Subscriber("/move_base/local_costmap/costmap", OccupancyGrid, costmaps.append),
    ]
    broadcaster = tf2_ros.TransformBroadcaster()
    stationary = TransformStamped()
    stationary.header.frame_id = "map"
    stationary.child_frame_id = "base_footprint"
    stationary.transform.rotation.w = 1.0

    odom_message = Odometry()
    odom_message.child_frame_id = stationary.child_frame_id
    odom_message.pose.pose.orientation.w = 1.0

    def publish_pose(_event):
        stationary.header.stamp = rospy.Time.now()
        broadcaster.sendTransform(stationary)
        odom_message.header = stationary.header
        odom.publish(odom_message)

    pose_timer = rospy.Timer(rospy.Duration(0.05), publish_pose)
    global_map.publish(grid(False))
    local_map.publish(grid(False))

    client = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
    if not client.wait_for_server(rospy.Duration(20)):
        raise RuntimeError("The isolated move_base action server did not start")
    with open("/proc/%d/maps" % move_base.pid) as mappings:
        if expected_library not in mappings.read():
            raise RuntimeError("The isolated move_base process did not load " + expected_library)
    wait_for(lambda: costmaps and costmaps[-1].info.width == WIDTH, 8, "Local costmap did not publish")
    if has_local_obstacle():
        raise RuntimeError("The clear case unexpectedly contains the test obstacle")

    start = len(commands)
    send_goal()
    wait_for(lambda: any(nonzero(v) for v in commands[start:]), 8, "Clear path did not produce a nonzero command")
    client.cancel_goal()
    if not client.wait_for_result(rospy.Duration(5)) or client.get_state() != GoalStatus.PREEMPTED:
        raise RuntimeError("The clear case did not finish after cancellation")
    print("CLEAR PASS: published a nonzero command and the goal was canceled")

    local_map.publish(grid(True))
    wait_for(has_local_obstacle, 8, "The occupied strip did not appear in the local costmap")
    start = len(commands)
    start_rejections = len(rejection_events)
    send_goal()
    if not client.wait_for_result(rospy.Duration(8)):
        client.cancel_goal()
        raise RuntimeError("The blocked case did not terminate")
    wait_for(lambda: len(rejection_events) > start_rejections, 2, "No TEB feasibility rejection was logged")
    blocked_commands = commands[start:]
    if client.get_state() != GoalStatus.ABORTED or not blocked_commands or any(
        nonzero(v) for v in blocked_commands
    ):
        raise RuntimeError("Blocked path did not abort with only zero commands: %r" % (blocked_commands,))
    print("BLOCKED PASS: TEB rejected the trajectory, sent zero commands and aborted the goal")
    pose_timer.shutdown()
    for subscriber in subscribers:
        subscriber.unregister()


def main():
    if len(sys.argv) != 2:
        sys.exit("Usage: python verify_teb_rejection.py /path/to/leo_teb_verify.XXXXXX")
    overlay = os.path.realpath(os.path.expanduser(sys.argv[1]))
    library = os.path.join(overlay, "devel", "lib", "libteb_local_planner.so")
    if not os.path.isfile(library):
        sys.exit("Missing TEB library: " + library)

    # The ROS client configuration below applies only to this process and its children.
    port_probe = socket.socket()
    try:
        port_probe.bind(("127.0.0.1", 0))
        port = port_probe.getsockname()[1]
    finally:
        port_probe.close()
    os.environ["ROS_MASTER_URI"] = "http://127.0.0.1:%d" % port
    os.environ["ROS_IP"] = "127.0.0.1"
    os.environ.pop("ROS_HOSTNAME", None)
    os.environ.pop("ROS_NAMESPACE", None)
    run_dir = tempfile.mkdtemp(prefix="leo_teb_regression.", dir=os.path.expanduser("~"))
    os.environ["ROS_LOG_DIR"] = os.path.join(run_dir, "ros-log")
    print("Isolated test output: " + run_dir)
    sys.stdout.flush()

    import rosgraph
    import rospy

    core = None
    move_base = None
    with open(os.path.join(run_dir, "processes.log"), "wb") as output:
        try:
            core = subprocess.Popen(
                ["setsid", "rosmaster", "--core", "-p", str(port)], stdout=output, stderr=subprocess.STDOUT
            )
            wait_for(rosgraph.is_master_online, 12, "The private ROS master did not start")
            master_pid = rosgraph.Master("/leo_teb_regression_check").getPid()
            if os.getpgid(master_pid) != core.pid:
                raise RuntimeError("Refusing to use a ROS master outside the test process group")
            rospy.init_node("leo_teb_regression")
            rospy.set_param("/move_base", navigation_parameters())
            move_base = subprocess.Popen(
                ["setsid", "stdbuf", "-oL", "-eL", "rosrun", "move_base", "move_base",
                 "__name:=move_base", "cmd_vel:=" + VELOCITY_TOPIC],
                stdout=output, stderr=subprocess.STDOUT
            )
            run_cases(move_base, library)
        finally:
            if rospy.core.is_initialized():
                rospy.signal_shutdown("regression complete")
            stop_process(move_base)
            stop_process(core)


if __name__ == "__main__":
    main()
