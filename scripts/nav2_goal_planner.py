#!/usr/bin/env python3
"""Click start/goal in RViz -> ask Nav2 planner_server for a path.

  RViz "2D Pose Estimate"  (/initialpose) -> sets the START (default: map origin = SLAM start)
  RViz "2D Goal Pose"      (/goal_pose)   -> sets the GOAL and requests a path

Calls the Nav2 action /compute_path_to_pose; the path is shown on /plan (published by
planner_server) and re-published on /planned_path.
"""
import math

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from nav2_msgs.action import ComputePathToPose


class GoalPlanner(Node):
    def __init__(self):
        super().__init__("nav2_goal_planner")
        self.client = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.start = PoseStamped()
        self.start.header.frame_id = "map"
        self.start.pose.orientation.w = 1.0
        self.create_subscription(PoseWithCovarianceStamped, "initialpose", self.on_start, 10)
        self.create_subscription(PoseStamped, "goal_pose", self.on_goal, 10)
        self.path_pub = self.create_publisher(Path, "planned_path", 10)
        self.get_logger().info("Ready. Use '2D Pose Estimate' for start (default 0,0) and '2D Goal Pose' for goal.")

    def on_start(self, msg):
        self.start.header = msg.header
        self.start.pose = msg.pose.pose
        p = msg.pose.pose.position
        self.get_logger().info(f"Start set to ({p.x:.2f}, {p.y:.2f})")

    def on_goal(self, msg):
        p = msg.pose.position
        self.get_logger().info(f"Goal ({p.x:.2f}, {p.y:.2f}) -> planning...")
        if not self.client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("planner_server not available (is path_planning.launch.py running?)")
            return
        goal = ComputePathToPose.Goal()
        goal.goal = msg
        goal.start = self.start
        goal.start.header.stamp = msg.header.stamp
        goal.use_start = True
        goal.planner_id = "GridBased"
        self.client.send_goal_async(goal).add_done_callback(self.on_accepted)

    def on_accepted(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error("Planning request rejected")
            return
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        result = future.result().result
        poses = result.path.poses
        if not poses:
            self.get_logger().error("No path found (goal in obstacle/unknown area, or unreachable)")
            return
        length = sum(
            math.dist((a.pose.position.x, a.pose.position.y), (b.pose.position.x, b.pose.position.y))
            for a, b in zip(poses, poses[1:])
        )
        t = result.planning_time.sec + result.planning_time.nanosec * 1e-9
        self.get_logger().info(f"Path found: {len(poses)} poses, length {length:.2f} m, {t * 1000:.1f} ms")
        self.path_pub.publish(result.path)


def main():
    rclpy.init()
    rclpy.spin(GoalPlanner())


if __name__ == "__main__":
    main()
