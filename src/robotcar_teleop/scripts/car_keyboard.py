#!/usr/bin/env python3

import math
import select
import subprocess
import sys
import termios
import threading
import time
import tty
from datetime import datetime
from pathlib import Path

import cv2
import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Quaternion, Twist
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import Image

msg = """
---------------------------
键盘遥控与图像抓拍控制面板
---------------------------
移动控制：
   w
a    d
   s

a/d : 向左 / 向右转弯
w/s : 前进 / 后退

空格键 (space) : 紧急停止
c : 抓拍当前图像
m : 保存地图 / 开始建图
n : 停止建图
r : 重置小车位置

CTRL-C 退出程序
"""

move_bindings = {
    'w': (1, 0, 0, 0),
    's': (-1, 0, 0, 0),
    'a': (0, 0, 0, 1),
    'd': (0, 0, 0, -1),
}

# 速度参数（流畅版）
MAX_LINEAR_SPEED = 0.3      # 最大前进速度
MAX_ANGULAR_SPEED = 1.6    # 最大转向速度
LINEAR_ACC = 0.15          # 线性加速度
ANGULAR_ACC = 0.4         # 角加速度


def package_share_path() -> Path:
    try:
        return Path(get_package_share_directory("robotcar_teleop"))
    except PackageNotFoundError:
        return Path(__file__).resolve().parents[1]


def default_output_root() -> Path:
    script_path = Path(__file__).resolve()

    for parent in script_path.parents:
        if parent.name == "robotcar_teleop" and (parent / "scripts").exists():
            return parent / "output"

    package_share = package_share_path()
    for parent in package_share.parents:
        source_pkg = parent / "src" / "robotcar_teleop"
        if (source_pkg / "scripts").exists():
            return source_pkg / "output"

    return package_share / "output"


def quaternion_from_yaw(yaw: float) -> Quaternion:
    quat = Quaternion()
    quat.z = math.sin(yaw * 0.5)
    quat.w = math.cos(yaw * 0.5)
    return quat


def step_towards(current: float, target: float, step: float) -> float:
    current = float(current)
    target = float(target)
    if current < target:
        return min(current + step, target)
    if current > target:
        return max(current - step, target)
    return current


def make_twist(linear_x: float = 0.0, angular_z: float = 0.0) -> Twist:
    twist = Twist()
    twist.linear.x = float(linear_x)
    twist.linear.y = 0.0
    twist.linear.z = 0.0
    twist.angular.x = 0.0
    twist.angular.y = 0.0
    twist.angular.z = float(angular_z)
    return twist


class TeleopCapture(Node):
    def __init__(self):
        super().__init__("teleop_smooth")

        output_root = default_output_root()
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self.declare_parameter("capture_dir", str(output_root / "captures"))
        self.declare_parameter("map_dir", str(output_root / "maps"))
        self.declare_parameter("world_name", "default")
        self.declare_parameter("robot_name", "robotcar")
        self.declare_parameter("reset_x", 1.7)
        self.declare_parameter("reset_y", 1.7)
        self.declare_parameter("reset_z", 0.001)
        self.declare_parameter("reset_yaw", 3.14159)
        self.declare_parameter("auto_start_set_pose_bridge", True)

        self.use_sim_time = bool(self.get_parameter("use_sim_time").value)
        self.image_dir = Path(str(self.get_parameter("capture_dir").value)).expanduser()
        self.map_dir = Path(str(self.get_parameter("map_dir").value)).expanduser()
        self.world_name = str(self.get_parameter("world_name").value)
        self.robot_name = str(self.get_parameter("robot_name").value)
        self.reset_x = float(self.get_parameter("reset_x").value)
        self.reset_y = float(self.get_parameter("reset_y").value)
        self.reset_z = float(self.get_parameter("reset_z").value)
        self.reset_yaw = float(self.get_parameter("reset_yaw").value)
        self.auto_start_set_pose_bridge = bool(
            self.get_parameter("auto_start_set_pose_bridge").value
        )

        # 创建目录
        for directory in [self.image_dir, self.map_dir]:
            directory.mkdir(parents=True, exist_ok=True)

        self.twist_pub = self.create_publisher(Twist, "/cmd_vel", 5)
        self.bridge = CvBridge()
        self.latest_image = None
        self.slam_process = None
        self.set_pose_bridge_process = None
        self.set_pose_service = f"/world/{self.world_name}/set_pose"
        self.set_pose_client = self.create_client(SetEntityPose, self.set_pose_service)

        # 流畅控制核心变量
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.running = True

        # 订阅图像
        self.image_sub = self.create_subscription(
            Image,
            "/camera/rgb/image_raw",
            self.image_callback,
            10,
        )

        # 启动独立速度发布线程（20Hz高频平滑发布）
        self.pub_thread = threading.Thread(target=self.publish_vel_loop)
        self.pub_thread.daemon = True
        self.pub_thread.start()

    def publish_vel_loop(self):
        """独立线程：持续平滑发布速度，永不停止"""
        while rclpy.ok() and self.running:
            self.current_linear = step_towards(
                self.current_linear,
                self.target_linear,
                LINEAR_ACC,
            )
            self.current_angular = step_towards(
                self.current_angular,
                self.target_angular,
                ANGULAR_ACC,
            )

            # 发布速度
            self.twist_pub.publish(make_twist(self.current_linear, self.current_angular))
            time.sleep(0.05)

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.latest_image = cv_image
        except CvBridgeError as e:
            self.get_logger().error(str(e))

    def reset_robot_position(self):
        self.get_logger().info("Reset robot position...")
        try:
            if not self.ensure_set_pose_service():
                self.get_logger().error(
                    f"Reset failed: service {self.set_pose_service} is not available."
                )
                return

            request = SetEntityPose.Request()
            request.entity.name = self.robot_name
            request.entity.type = Entity.MODEL
            request.pose.position.x = self.reset_x
            request.pose.position.y = self.reset_y
            request.pose.position.z = self.reset_z
            request.pose.orientation = quaternion_from_yaw(self.reset_yaw)

            future = self.set_pose_client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
            if not future.done():
                self.get_logger().error("Reset failed: set_pose service timed out.")
                return

            response = future.result()
            if response and response.success:
                self.get_logger().info("Reset OK!")
            else:
                self.get_logger().error("Reset failed: Gazebo rejected set_pose request.")
        except Exception as e:
            self.get_logger().error(f"Reset failed: {e}")

    def ensure_set_pose_service(self) -> bool:
        if self.set_pose_client.wait_for_service(timeout_sec=0.5):
            return True

        if not self.auto_start_set_pose_bridge:
            return False

        if self.set_pose_bridge_process is None or self.set_pose_bridge_process.poll() is not None:
            bridge_arg = f"{self.set_pose_service}@ros_gz_interfaces/srv/SetEntityPose"
            self.get_logger().info(f"Starting Gazebo set_pose bridge: {bridge_arg}")
            self.set_pose_bridge_process = subprocess.Popen(
                ["ros2", "run", "ros_gz_bridge", "parameter_bridge", bridge_arg],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )

        return self.set_pose_client.wait_for_service(timeout_sec=3.0)

    def get_key(self, settings):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.05)
        key = sys.stdin.read(1) if rlist else ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        return key

    def save_image(self):
        if self.latest_image is not None:
            ts = datetime.now().strftime("%Y-%m-%d_%H-%M-%S-%f")
            path = self.image_dir / f"cap_{ts}.png"
            cv2.imwrite(str(path), self.latest_image.copy())
            self.get_logger().info(f"Image saved: {path}")
        else:
            self.get_logger().warning("No image!")

    def handle_mapping(self):
        # 获取当前 ROS graph 状态。/map 可能只是 RViz/map_saver 的订阅创建出来的
        # 空 topic，所以保存前必须确认它真的有发布者。
        try:
            topics = [topic_name for topic_name, _ in self.get_topic_names_and_types()]
            node_names = self.get_node_names()
        except Exception as e:
            self.get_logger().error(f"Failed to inspect ROS graph: {e}")
            return

        map_publishers = self.count_publishers("/map")
        slam_running = "slam_toolbox" in node_names

        if map_publishers > 0:
            self.get_logger().info("Detected /map topic. Attempting to save...")
            ts = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
            map_prefix = str(self.map_dir / f"map_{ts}")
            use_sim_time_arg = f"use_sim_time:={str(self.use_sim_time).lower()}"

            try:
                result = subprocess.run(
                    [
                        "ros2",
                        "run",
                        "nav2_map_server",
                        "map_saver_cli",
                        "-t",
                        "/map",
                        "-f",
                        map_prefix,
                        "--ros-args",
                        "-p",
                        use_sim_time_arg,
                        "-p",
                        "save_map_timeout:=10.0",
                        "-p",
                        "map_subscribe_transient_local:=true",
                    ],
                    capture_output=True,
                    text=True,
                    timeout=15,
                )
                if result.returncode == 0:
                    self.get_logger().info(f"Map successfully saved to: {map_prefix}.yaml")
                else:
                    error_text = result.stderr.strip() or result.stdout.strip()
                    self.get_logger().error(f"map_saver_cli failed: {error_text}")
            except Exception as e:
                self.get_logger().error(f"Error during saving: {e}")
        else:
            if "/map" in topics:
                self.get_logger().warning(
                    "/map topic exists, but it has no publisher yet. "
                    "SLAM is probably still configuring or waiting for scans."
                )

            if slam_running:
                self.get_logger().warning(
                    "SLAM node is running, but /map is not being published yet. "
                    "Please wait a moment and drive the robot, then press m again."
                )
                return

            # 如果没在建图，则启动
            if self.slam_process is None or self.slam_process.poll() is not None:
                self.get_logger().info("Starting SLAM launch file...")
                self.slam_process = subprocess.Popen(
                    [
                        "ros2",
                        "launch",
                        "robotcar_navigation",
                        "mapping.launch.py",
                        f"use_sim_time:={str(self.use_sim_time).lower()}",
                        "use_rviz:=false",
                    ]
                )
            else:
                self.get_logger().warning(
                    "SLAM is already running, but /map topic not found yet. Please wait."
                )

    def stop_mapping(self):
        if self.slam_process and self.slam_process.poll() is None:
            self.slam_process.terminate()
            try:
                self.slam_process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.slam_process.kill()
                self.slam_process.wait()
            self.slam_process = None
            self.get_logger().info("SLAM stopped.")

    def publish_zero_twist(self):
        self.twist_pub.publish(make_twist())

    def run(self):
        if not sys.stdin.isatty():
            self.get_logger().error("Keyboard teleop requires a TTY terminal.")
            return

        settings = termios.tcgetattr(sys.stdin)

        self.get_logger().info("Waiting for Gazebo initialization...")
        wait_until = time.monotonic() + 3.0
        while rclpy.ok() and time.monotonic() < wait_until:
            rclpy.spin_once(self, timeout_sec=0.1)

        print("\033[2J\033[H", end="")
        print("\033[1;32m" + msg + "\033[0m")

        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.0)
                key = self.get_key(settings)

                if key == 'w':
                    self.target_linear = MAX_LINEAR_SPEED
                elif key == 's':
                    self.target_linear = -MAX_LINEAR_SPEED
                elif key == 'a':
                    self.target_angular = MAX_ANGULAR_SPEED
                elif key == 'd':
                    self.target_angular = -MAX_ANGULAR_SPEED
                elif key == ' ':
                    self.target_linear = 0.0
                    self.target_angular = 0.0
                elif key == 'c':
                    self.save_image()
                elif key == 'm':
                    self.handle_mapping()
                elif key == 'n':
                    self.stop_mapping()
                elif key == 'r':
                    self.reset_robot_position()
                elif key == '\x03':
                    break
                # 无按键 → 只减速角速度，线速度保持（更像真实车）
                else:
                    self.target_angular = 0.0

        except Exception as e:
            print(e)
        finally:
            self.running = False
            self.target_linear = 0.0
            self.target_angular = 0.0
            time.sleep(0.2)
            self.publish_zero_twist()
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

    def close(self):
        self.running = False
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.publish_zero_twist()
        if self.pub_thread.is_alive() and threading.current_thread() is not self.pub_thread:
            self.pub_thread.join(timeout=1.0)
        self.stop_mapping()
        if self.set_pose_bridge_process and self.set_pose_bridge_process.poll() is None:
            self.set_pose_bridge_process.terminate()
            try:
                self.set_pose_bridge_process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.set_pose_bridge_process.kill()
                self.set_pose_bridge_process.wait()


def main(args=None):
    rclpy.init(args=args)
    teleop = TeleopCapture()
    try:
        teleop.run()
    finally:
        teleop.close()
        teleop.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
