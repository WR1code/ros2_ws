#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# 导入 ROS 2 的 Python 核心库
import rclpy
# 导入 ROS 2 节点基类，所有的 ROS 2 程序都要继承这个类
from rclpy.node import Node

# 导入图像处理库 OpenCV
import cv2
# 导入操作系统接口库，用于处理文件路径
import os
# 导入 CSV 库，用于保存数据标签到表格文件
import csv
# 导入数学库，用于计算三角函数
import math

# 导入 ROS 2 的图像消息类型
from sensor_msgs.msg import Image
# 导入 cv_bridge，它是 ROS 图像格式和 OpenCV 图像格式之间的“翻译官”
from cv_bridge import CvBridge, CvBridgeError

# 【修改点1】导入新版 Gazebo Sim 提供的服务类型。用于在仿真环境中“瞬移”模型
from ros_gz_interfaces.srv import SetEntityPose

# ==========================================
# 工具函数：欧拉角转四元数 
# ==========================================
def quaternion_from_euler(roll, pitch, yaw):
    """
    【小白科普】
    在 3D 空间中，我们习惯用 Roll(翻滚)、Pitch(俯仰)、Yaw(偏航) 来描述物体的旋转（欧拉角）。
    但是计算机底层计算旋转时，欧拉角容易产生“万向节死锁”问题。
    因此，Gazebo 需要一种叫“四元数” (x, y, z, w) 的数学格式。
    这个函数的作用就是：把你容易理解的角度，翻译成 Gazebo 需要的四元数。
    """
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    q = [0] * 4
    q[0] = sr * cp * cy - cr * sp * sy # x
    q[1] = cr * sp * cy + sr * cp * sy # y
    q[2] = cr * cp * sy - sr * sp * cy # z
    q[3] = cr * cp * cy + sr * sp * sy # w
    return q

# ==========================================
# 工具类：Halton 序列生成器 (低差异序列采样)
# ==========================================
class HaltonSampler:
    """
    【小白科普】为什么不用普通的随机数 random？
    普通的随机数容易“扎堆”，比如连续好几次都随机在左边。
    Halton 序列是一种“聪明的随机”，它可以让生成的点在空间中分布得非常均匀。
    我们用它来改变模型的位置和姿态，能让采集到的数据集更加多样化，训练出来的 AI 效果更好。
    """
    def __init__(self, bases):
        self.bases = bases  # 质数底数，比如 [2, 3, 5, 7]
        self.index = 1      

    def get_next(self):
        sample = []
        for b in self.bases:
            f = 1.0
            r = 0.0
            i = self.index
            while i > 0:
                f = f / b
                r = r + f * (i % b)
                i = int(i / b)
            sample.append(r) # 每次都会生成一个 0 到 1 之间的小数
        self.index += 1
        return sample

# ==========================================
# 主程序节点：工业级数据采集器 (ROS 2 版本)
# ==========================================
class IndustrialAutoCollector(Node):
    def __init__(self):
        # 初始化节点，给这个节点起个名字叫 'industrial_auto_collector'
        super().__init__('industrial_auto_collector')
        
        # --- 1. ROS 2 参数声明与获取 ---
        
        # 声明参数并给个默认值
        self.declare_parameter('image_topic', '/camera/camera/color/image_raw') # 相机图像话题
        self.declare_parameter('target_model_name', 'cp')                       # 要抓拍的 Gazebo 模型名称
        self.declare_parameter('robot_model_name', 'robotcar')                  # 机器人的名称
        self.declare_parameter('num_samples', 50)                               # 需要采集多少张图片
        self.declare_parameter('object_label', 'default_target')                # 数据集里这个物体的标签名叫什么
        self.declare_parameter('save_path', os.path.join(os.path.expanduser('~'), 'gazebo_dataset')) # 保存在系统主目录下

        # 提取参数
        self.image_topic = self.get_parameter('image_topic').value
        self.model_name = self.get_parameter('target_model_name').value
        self.robot_model_name = self.get_parameter('robot_model_name').value
        self.num_samples = self.get_parameter('num_samples').value
        self.object_label = self.get_parameter('object_label').value
        self.dataset_dir = self.get_parameter('save_path').value
        
        # --- 2. 数据集保存目录配置 ---
        self.image_dir = os.path.join(self.dataset_dir, 'images') # 图片存放在 images 文件夹
        self.csv_file = os.path.join(self.dataset_dir, 'labels.csv') # 标签信息存放在 labels.csv 文件里
        self.save_counter = 0 # 记录当前已经存了多少张图片了     
        self._init_dataset_folders() # 调用下面的函数去创建文件夹

        # --- 3. 核心对象初始化 ---
        self.bridge = CvBridge()   # 初始化图像“翻译官”
        self.latest_image = None   # 用来存放相机传回来的最新一帧画面
        self.is_auto_mode = False  # 标记当前是否处于“全自动流水线”模式

        # 初始化 Halton 采样器
        self.sampler = HaltonSampler([2, 3, 5, 7, 11])

        # --- 4. ROS 2 订阅 (Subscriber) 与服务客户端 (Service Client) ---
        
        # 创建订阅者：接收图像
        self.subscription = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            10
        )
        
        self.get_logger().info("正在等待 Gazebo 模型状态服务 (/world/default/set_pose)...")
        self.get_logger().info("【注意】确保 Launch 文件中已经启动了 ros_gz_bridge 桥接该服务！")
        
        # 【修改点2】创建新版服务客户端。并修复了原代码中 self.client 命名不统一的问题。
        self.set_state_client = self.create_client(SetEntityPose, '/world/default/set_pose')
        
        # 死循环等待，直到电话能打通
        while not self.set_state_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("服务未就绪，继续等待...")
        
        self.get_logger().info(f"✅ 节点初始化完成！目标采集数量: {self.num_samples} 张, 当前目标标签: {self.object_label}。等待画面接入...")

    def _init_dataset_folders(self):
        """辅助函数：检查文件夹存不存在，不存在就新建"""
        if not os.path.exists(self.image_dir):
            os.makedirs(self.image_dir)
            
        if not os.path.exists(self.csv_file):
            with open(self.csv_file, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['filename', 'x', 'y', 'roll', 'pitch', 'yaw', 'label'])
        else:
            self.save_counter = len([name for name in os.listdir(self.image_dir) if os.path.isfile(os.path.join(self.image_dir, name))])
            
        self.get_logger().info(f"📁 数据集路径: {self.dataset_dir}")
        self.get_logger().info(f"📊 当前已有样本数: {self.save_counter}")

    def image_callback(self, msg):
        """相机画面更新回调"""
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as e:
            self.get_logger().error(f"CV Bridge 错误: {e}")

    def generate_halton_pose(self):
        """核心计算：生成下一个目标位姿包"""
        
        # 【修改点3】采用新版 Gazebo Sim 的 Request 结构
        req = SetEntityPose.Request()
        req.entity.name = self.model_name  # 指定要移动的物体

        # 获取 Halton 随机序列
        h_x, h_y, h_roll, h_pitch, h_yaw = self.sampler.get_next()

        def map_range(val, min_val, max_val):
            return min_val + val * (max_val - min_val)

        # 空间位置映射 (因为去掉了 reference_frame，这里的坐标是基于世界原点 world 的绝对方位)
        target_x = map_range(h_x, 0.55, 0.65)
        target_y = map_range(h_y, -0.05, 0.05)
        target_z = 0.0 

        # 空间姿态映射
        target_roll = map_range(h_roll, -0.02, 0.02)
        target_pitch = map_range(h_pitch, -0.05, 0.05)
        target_yaw_offset = map_range(h_yaw, -0.08, 0.08)
        
        base_yaw = -1.57 
        final_yaw = base_yaw + target_yaw_offset

        # 【修改点4】去掉 req.state 包装，直接对 req.pose 进行赋值
        req.pose.position.x = float(target_x)
        req.pose.position.y = float(target_y)
        req.pose.position.z = float(target_z)
        
        q = quaternion_from_euler(target_roll, target_pitch, final_yaw)
        req.pose.orientation.x = float(q[0])
        req.pose.orientation.y = float(q[1])
        req.pose.orientation.z = float(q[2])
        req.pose.orientation.w = float(q[3])
        
        current_params = (target_x, target_y, target_roll, target_pitch, final_yaw)
        return req, current_params

    def save_sample(self, image, params):
        """保存当前画面和位置信息"""
        self.save_counter += 1
        filename = f"{self.save_counter:06d}.jpg" 
        img_path = os.path.join(self.image_dir, filename)
        
        cv2.imwrite(img_path, image)
        
        t_x, t_y, t_r, t_p, t_y_yaw = params
        with open(self.csv_file, 'a', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([filename, f"{t_x:.4f}", f"{t_y:.4f}", f"{t_r:.4f}", f"{t_p:.4f}", f"{t_y_yaw:.4f}", self.object_label])
            
        self.get_logger().info(f"✅ 保存样本: {filename} ({self.save_counter}/{self.num_samples}) -> {self.object_label}")

    def run(self):
        """主控循环"""
        while self.latest_image is None and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info("========================================")
        self.get_logger().info("🚀 工业级数据采集程序已启动！")
        self.get_logger().info(f"🎯 目标数量: {self.num_samples} 张 | 目标标签: {self.object_label}")
        self.get_logger().info("   [ 空格键 ] : 单步模式 (移动一次模型并刷新)")
        self.get_logger().info("   [   A键  ] : 手动抓拍并保存当前画面")
        self.get_logger().info("   [   S键  ] : 开启/停止 全自动流水线 (挂机刷数据)")
        self.get_logger().info("   [  ESC键 ] : 退出程序")
        self.get_logger().info("========================================")

        last_auto_time = self.get_clock().now()
        current_params = None

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

            if self.latest_image is None:
                continue

            cv2.imshow("Industrial Data Collector", self.latest_image)
            key = cv2.waitKey(30) & 0xFF
            
            if key == 32 or key == ord(' '):
                req, current_params = self.generate_halton_pose()
                self.set_state_client.call_async(req) 
                self.get_logger().info("🔄 模型已瞬移至下一个采样点。")
                    
            elif key == ord('a') or key == ord('A'):
                if current_params is None:
                    self.get_logger().warn("⚠️ 请先按空格键移动模型，再进行抓拍！")
                else:
                    self.save_sample(self.latest_image.copy(), current_params)
            
            elif key == ord('s') or key == ord('S'):
                self.is_auto_mode = not self.is_auto_mode
                if self.is_auto_mode:
                    self.get_logger().info("⚡ 已启动全自动流水线，开始自动采集！")
                else:
                    self.get_logger().info("⏸️ 已暂停自动流水线。")
                
            elif key == 27:
                self.get_logger().info("用户取消，退出程序。")
                break

            if self.is_auto_mode:
                current_time = self.get_clock().now()
                dt = (current_time - last_auto_time).nanoseconds / 1e9
                
                if dt > 0.8:
                    req, current_params = self.generate_halton_pose()
                    self.set_state_client.call_async(req)
                    
                    wait_start = self.get_clock().now()
                    while (self.get_clock().now() - wait_start).nanoseconds / 1e9 < 0.3:
                        rclpy.spin_once(self, timeout_sec=0.05)
                    
                    self.save_sample(self.latest_image.copy(), current_params)
                    
                    if self.save_counter >= self.num_samples:
                        self.get_logger().info("🎉 任务完成！")
                        break 
                    
                    last_auto_time = self.get_clock().now()
        
        cv2.destroyAllWindows()

def main(args=None):
    rclpy.init(args=args)
    try:
        app = IndustrialAutoCollector()
        app.run()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()