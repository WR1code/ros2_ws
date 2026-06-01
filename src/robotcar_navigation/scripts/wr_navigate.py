#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import re
import sys
import termios
import tty
import xml.etree.ElementTree as ET

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

GREEN = "\033[92m"
YELLOW = "\033[93m"
RESET = "\033[0m"


class NavigateWaypoints(Node):
    def __init__(self):
        super().__init__("wr_navigate_py")
        self.declare_parameter("waypoints_file", "")

        self.waypoints = []
        self.yolo_done = False
        self.last_yolo_result = {}

        waypoints_file = self.get_parameter("waypoints_file").value
        if not waypoints_file:
            self.get_logger().error("No waypoints_file parameter found")
            return

        self.load_waypoints(waypoints_file)
        self.action_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.yolo_trigger_pub = self.create_publisher(String, "/yolo_trigger", 10)
        self.wp_reached_pub = self.create_publisher(String, "/waypoint_reached", 10)
        self.yolo_result_sub = self.create_subscription(
            String, "/yolo_result", self.yolo_result_callback, 10
        )

    def load_waypoints(self, filename):
        try:
            tree = ET.parse(filename)
            root = tree.getroot()
            for wp_elem in root.findall("waypoint"):
                pose_elem = wp_elem.find("pose")
                if pose_elem is None:
                    continue

                pos_elem = pose_elem.find("position")
                ori_elem = pose_elem.find("orientation")
                action_elem = wp_elem.find("action")

                self.waypoints.append(
                    {
                        "name": wp_elem.get("name", "unnamed_wp"),
                        "pose": {
                            "position": {
                                "x": float(pos_elem.get("x", 0.0)) if pos_elem is not None else 0.0,
                                "y": float(pos_elem.get("y", 0.0)) if pos_elem is not None else 0.0,
                                "z": float(pos_elem.get("z", 0.0)) if pos_elem is not None else 0.0,
                            },
                            "orientation": {
                                "x": float(ori_elem.get("x", 0.0)) if ori_elem is not None else 0.0,
                                "y": float(ori_elem.get("y", 0.0)) if ori_elem is not None else 0.0,
                                "z": float(ori_elem.get("z", 0.0)) if ori_elem is not None else 0.0,
                                "w": float(ori_elem.get("w", 1.0)) if ori_elem is not None else 1.0,
                            },
                        },
                        "action": action_elem.text.strip()
                        if action_elem is not None and action_elem.text
                        else "none",
                    }
                )

            def natural_sort_key(wp):
                return [
                    int(text) if text.isdigit() else text.lower()
                    for text in re.split(r"(\d+)", wp["name"])
                ]

            self.waypoints.sort(key=natural_sort_key)
        except Exception as exc:
            self.get_logger().error(f"Failed to load waypoints: {exc}")

    @staticmethod
    def get_key():
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            return sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

    def yolo_result_callback(self, msg):
        try:
            self.last_yolo_result = json.loads(msg.data)
            self.get_logger().info(f"Received YOLO result: {json.dumps(self.last_yolo_result)}")
            self.yolo_done = True
        except Exception as exc:
            self.get_logger().error(f"Error processing YOLO result: {exc}")

    def send_goal(self, waypoint):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        position = waypoint["pose"]["position"]
        orientation = waypoint["pose"]["orientation"]
        goal.pose.pose.position.x = position["x"]
        goal.pose.pose.position.y = position["y"]
        goal.pose.pose.position.z = position["z"]
        goal.pose.pose.orientation.x = orientation["x"]
        goal.pose.pose.orientation.y = orientation["y"]
        goal.pose.pose.orientation.z = orientation["z"]
        goal.pose.pose.orientation.w = orientation["w"]

        self.action_client.wait_for_server()
        send_future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return result_future.result().status == GoalStatus.STATUS_SUCCEEDED

    def execute(self):
        detect_wps = [w["name"] for w in self.waypoints if w.get("action") == "detect"]
        detect_info = ", ".join(detect_wps) if detect_wps else "None"
        self.get_logger().info(
            f"{GREEN}Loaded {len(self.waypoints)} waypoints. "
            f"Vision recognition enabled at: [{detect_info}]{RESET}"
        )
        self.get_logger().info("Press Spacebar to start navigation")

        while rclpy.ok():
            key = self.get_key()
            if key == " ":
                break
            if ord(key) == 3:
                return

        for index, waypoint in enumerate(self.waypoints, start=1):
            if not rclpy.ok():
                break

            self.get_logger().info(
                f"{YELLOW}>>> Navigating to Waypoint {index} ({waypoint['name']})...{RESET}"
            )
            if self.send_goal(waypoint):
                self.get_logger().info(f"{GREEN}Target reached: {waypoint['name']}{RESET}")
                self.wp_reached_pub.publish(String(data=waypoint["name"]))

                if waypoint.get("action") == "detect":
                    self.get_logger().info(
                        f"{GREEN}[VISION] Triggering detection at {waypoint['name']}...{RESET}"
                    )
                    self.yolo_done = False
                    while not self.yolo_done and rclpy.ok():
                        self.yolo_trigger_pub.publish(String(data="start_detection"))
                        rclpy.spin_once(self, timeout_sec=1.0)
            else:
                self.get_logger().warn("Failed to reach waypoint")
                break

        self.get_logger().info("Navigation sequence finished")


def main():
    rclpy.init()
    navigator = NavigateWaypoints()
    try:
        if navigator.waypoints:
            navigator.execute()
    finally:
        navigator.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
