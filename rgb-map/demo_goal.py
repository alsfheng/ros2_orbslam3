#!/usr/bin/env python3
"""Send the office demo's NavigateToPose goal once localization is ready."""

import math
import argparse
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile


def wait_for(node, future, seconds):
    rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
    if not future.done():
        raise RuntimeError("Nav2 did not respond in time")
    return future.result()


def navigate(node, x, y, yaw):
    localized = False

    def pose_received(_message):
        nonlocal localized
        localized = True

    subscription = node.create_subscription(
        PoseWithCovarianceStamped,
        "/amcl_pose",
        pose_received,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    state = node.create_client(GetState, "/bt_navigator/get_state")
    action = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if localized and state.service_is_ready():
            result = wait_for(node, state.call_async(GetState.Request()), 2)
            if result.current_state.label == "active":
                break
    else:
        raise RuntimeError("Navigation did not become active with a localized pose")
    node.destroy_subscription(subscription)
    if not action.wait_for_server(timeout_sec=5):
        raise RuntimeError("NavigateToPose action is unavailable")

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    goal.pose.pose.orientation.z = math.sin(yaw / 2)
    goal.pose.pose.orientation.w = math.cos(yaw / 2)
    print(f"Sending Nav2 goal ({x:.2f}, {y:.2f}), yaw {yaw:.2f} rad.", flush=True)
    handle = wait_for(node, action.send_goal_async(goal), 5)
    if not handle.accepted:
        raise RuntimeError("Nav2 rejected the demo goal")
    try:
        result = wait_for(node, handle.get_result_async(), 90)
    except RuntimeError:
        wait_for(node, handle.cancel_goal_async(), 5)
        raise
    if result.status != GoalStatus.STATUS_SUCCEEDED:
        raise RuntimeError(f"Nav2 did not reach the goal (action status {result.status})")
    print("Nav2 reached the demo goal.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("x", nargs="?", type=float, default=5.35)
    parser.add_argument("y", nargs="?", type=float, default=-0.65)
    parser.add_argument("yaw", nargs="?", type=float, default=0.9)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node(
        "office_demo_goal", parameter_overrides=[Parameter("use_sim_time", value=True)]
    )
    try:
        navigate(node, args.x, args.y, args.yaw)
        return 0
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
