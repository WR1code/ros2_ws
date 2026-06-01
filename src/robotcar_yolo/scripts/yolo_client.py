#!/usr/bin/env python3

import argparse
import json
import os
import sys
import threading
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from cv_bridge import CvBridge, CvBridgeError
from PIL import Image as PILImage
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CompressedImage, Image as RosImage
from std_msgs.msg import String


class Colors:
    OKGREEN = "\033[92m"
    WARNING = "\033[93m"
    FAIL = "\033[91m"
    ENDC = "\033[0m"


def package_share_path() -> Path:
    try:
        return Path(get_package_share_directory("robotcar_yolo"))
    except PackageNotFoundError:
        return Path(__file__).resolve().parents[1]


def default_model_path() -> Path:
    return package_share_path() / "models" / "best.pt"


def default_output_dir() -> Path:
    return package_share_path() / "output"


def deep_search_text(data):
    """
    PaddleOCR versions return slightly different nested structures. This walks
    through common containers and returns the first useful recognized string.
    """
    if isinstance(data, str):
        if len(data) > 1 and not data.startswith("/"):
            return data

    if isinstance(data, (list, tuple)):
        for item in data:
            res = deep_search_text(item)
            if res:
                return res

    if isinstance(data, dict):
        for key in ["rec_texts", "texts", "text", "res", "result"]:
            if key in data:
                res = deep_search_text(data[key])
                if res:
                    return res
        for value in data.values():
            res = deep_search_text(value)
            if res:
                return res

    if hasattr(data, "res"):
        return deep_search_text(getattr(data, "res"))
    if hasattr(data, "result"):
        return deep_search_text(getattr(data, "result"))

    return ""


class ConsoleLogger:
    def info(self, text):
        print(text)

    def warning(self, text):
        print(f"{Colors.WARNING}{text}{Colors.ENDC}")

    def error(self, text):
        print(f"{Colors.FAIL}{text}{Colors.ENDC}", file=sys.stderr)


class VisionDetector:
    def __init__(self, model_path: Path, output_dir: Path, use_gpu: bool = False, logger=None):
        self.model_path = Path(model_path).expanduser()
        self.output_dir = Path(output_dir).expanduser()
        self.use_gpu = use_gpu
        self.logger = logger or ConsoleLogger()
        self.yolo_model = None
        self.ocr_model = None

    @staticmethod
    def empty_result():
        return {"plate_number": "", "people_count": 0, "badpeople_count": 0}

    def load_models(self) -> bool:
        return self.load_yolo_model() and self.load_ocr_model()

    def load_yolo_model(self) -> bool:
        if not self.model_path.exists():
            self.logger.error(f">>> YOLO: 模型不存在: {self.model_path}")
            return False

        try:
            from ultralytics import YOLO

            self.yolo_model = YOLO(str(self.model_path))
            self.logger.info(f">>> YOLO: 已加载模型: {self.model_path}")
            return True
        except Exception as exc:
            self.logger.error(f"YOLO 加载失败: {exc}")
            return False

    def load_ocr_model(self) -> bool:
        self.logger.info(">>> OCR: 正在加载 PaddleOCR 模型...")
        try:
            import paddle
            from paddleocr import PaddleOCR

            try:
                paddle.device.set_device("gpu" if self.use_gpu else "cpu")
            except Exception:
                paddle.device.set_device("cpu")

            self.ocr_model = PaddleOCR(lang="ch", use_angle_cls=False)
            return True
        except Exception as exc:
            self.logger.error(f"OCR 加载失败: {exc}")
            return False

    def detect(self, image_to_process: PILImage.Image):
        detection_results = self.empty_result()

        if self.yolo_model is None or self.ocr_model is None:
            detection_results["error"] = "model_not_loaded"
            return detection_results

        image_np = np.array(image_to_process)

        try:
            results = self.yolo_model(image_to_process, verbose=False)
            self.output_dir.mkdir(parents=True, exist_ok=True)

            if not results or len(results[0].boxes) == 0:
                return detection_results

            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            results[0].save(filename=str(self.output_dir / f"result_{timestamp}.jpg"))

            boxes = results[0].boxes
            class_names = results[0].names

            for index in range(len(boxes)):
                cls_id = int(boxes.cls[index])
                class_name = class_names[cls_id]

                if class_name == "plate":
                    self.detect_plate_text(image_np, boxes, index, timestamp, detection_results)
                elif class_name == "people":
                    detection_results["people_count"] += 1
                elif class_name == "badPeople":
                    detection_results["badpeople_count"] += 1

            if detection_results["badpeople_count"] > 0:
                self.logger.warning(
                    f">>> YOLO: 警告！当前画面识别到异常人员 "
                    f"{detection_results['badpeople_count']} 名！"
                )

            if detection_results["people_count"] > 0:
                self.logger.info(
                    f"{Colors.OKGREEN}>>> YOLO: 识别到人员！当前画面正常人员人数: "
                    f"{detection_results['people_count']}{Colors.ENDC}"
                )

            return detection_results
        except Exception as exc:
            self.logger.error(f"YOLO 推理异常: {exc}")
            detection_results["error"] = str(exc)
            return detection_results

    def detect_plate_text(self, image_np, boxes, index: int, timestamp: str, detection_results):
        box = boxes.xyxy[index].cpu().numpy().astype(int)
        height, width = image_np.shape[:2]
        x1 = max(0, box[0])
        y1 = max(0, box[1])
        x2 = min(width, box[2])
        y2 = min(height, box[3])

        if x2 <= x1 or y2 <= y1:
            return

        plate_img = image_np[y1:y2, x1:x2]
        plate_path = self.output_dir / f"plate_{timestamp}_{index}.jpg"
        cv2.imwrite(str(plate_path), cv2.cvtColor(plate_img, cv2.COLOR_RGB2BGR))

        try:
            ocr_res = self.ocr_model.ocr(str(plate_path))
            best_text = deep_search_text(ocr_res)

            if best_text:
                detection_results["plate_number"] = best_text
                self.logger.info(f"{Colors.OKGREEN}>>> OCR: 识别成功: {best_text}{Colors.ENDC}")
            else:
                self.logger.warning(">>> OCR: 未能从结果中提取文字内容。")
        except Exception as exc:
            self.logger.error(f">>> OCR 运行报错: {exc}")


class YoloDetectionNode(Node):
    def __init__(self, cli_model_path=None, cli_output_dir=None):
        super().__init__("robotcar_yolo")

        self.declare_parameter("model_path", str(default_model_path()))
        self.declare_parameter("output_dir", str(default_output_dir()))
        self.declare_parameter("image_topic", "/camera/rgb/image_raw")
        self.declare_parameter("compressed_image_topic", "/camera/rgb/image_raw/compressed")
        self.declare_parameter("trigger_topic", "/yolo_trigger")
        self.declare_parameter("result_topic", "/yolo_result")
        self.declare_parameter("trigger_command", "start_detection")
        self.declare_parameter("use_gpu", os.environ.get("PADDLE_OCR_USE_GPU", "0") == "1")

        model_path = Path(cli_model_path or str(self.get_parameter("model_path").value))
        output_dir = Path(cli_output_dir or str(self.get_parameter("output_dir").value))
        image_topic = str(self.get_parameter("image_topic").value)
        compressed_image_topic = str(self.get_parameter("compressed_image_topic").value)
        trigger_topic = str(self.get_parameter("trigger_topic").value)
        result_topic = str(self.get_parameter("result_topic").value)
        self.trigger_command = str(self.get_parameter("trigger_command").value)
        use_gpu = bool(self.get_parameter("use_gpu").value)

        self.bridge = CvBridge()
        self.image_lock = threading.Lock()
        self.latest_camera_image = None
        self.is_detecting = False
        self.detecting_lock = threading.Lock()

        self.detector = VisionDetector(model_path, output_dir, use_gpu, self.get_logger())
        if not self.detector.load_models():
            self.get_logger().error(
                "YOLO/OCR model initialization failed. The node will stay alive and "
                "publish an error result when triggered."
            )

        self.result_pub = self.create_publisher(String, result_topic, 10)
        self.trigger_sub = self.create_subscription(
            String,
            trigger_topic,
            self.trigger_callback,
            10,
        )
        self.image_sub = self.create_subscription(
            RosImage,
            image_topic,
            self.raw_image_callback,
            10,
        )
        self.compressed_image_sub = self.create_subscription(
            CompressedImage,
            compressed_image_topic,
            self.compressed_image_callback,
            10,
        )

        self.get_logger().info(
            f"robotcar_yolo ready. image={image_topic}, compressed={compressed_image_topic}, "
            f"trigger={trigger_topic}, result={result_topic}"
        )

    def raw_image_callback(self, msg: RosImage):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
            pil_image = PILImage.fromarray(cv_image)
            with self.image_lock:
                self.latest_camera_image = pil_image
        except CvBridgeError as exc:
            self.get_logger().error(f"Failed to decode raw image: {exc}")

    def compressed_image_callback(self, msg: CompressedImage):
        try:
            data = np.frombuffer(msg.data, dtype=np.uint8)
            cv_image = cv2.imdecode(data, cv2.IMREAD_COLOR)
            if cv_image is None:
                return
            rgb_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2RGB)
            pil_image = PILImage.fromarray(rgb_image)
            with self.image_lock:
                self.latest_camera_image = pil_image
        except Exception as exc:
            self.get_logger().error(f"Failed to decode compressed image: {exc}")

    def trigger_callback(self, msg: String):
        command = msg.data.strip()
        if command != self.trigger_command:
            return

        with self.detecting_lock:
            if self.is_detecting:
                self.get_logger().warning("Detection is already running; trigger ignored.")
                return
            self.is_detecting = True

        thread = threading.Thread(target=self.do_inference, daemon=True)
        thread.start()

    def do_inference(self):
        try:
            with self.image_lock:
                image = self.latest_camera_image.copy() if self.latest_camera_image else None

            if image is None:
                result = self.detector.empty_result()
                result["error"] = "no_image"
                self.get_logger().warning("No camera image received yet.")
            else:
                result = self.detector.detect(image)

            self.result_pub.publish(String(data=json.dumps(result, ensure_ascii=False)))
            self.get_logger().info(f"Published YOLO result: {json.dumps(result, ensure_ascii=False)}")
        finally:
            with self.detecting_lock:
                self.is_detecting = False


def parse_arguments(argv):
    parser = argparse.ArgumentParser(description="ROS 2 YOLO/OCR detector for robotcar.")
    parser.add_argument("--image", type=str, default=None, help="Run once on a local image file.")
    parser.add_argument("--model-path", type=str, default=None, help="Override YOLO model path.")
    parser.add_argument("--output-dir", type=str, default=None, help="Override output directory.")
    parser.add_argument("--use-gpu", action="store_true", help="Use PaddleOCR GPU if available.")
    return parser.parse_args(remove_ros_args(args=argv)[1:])


def run_offline(args) -> int:
    image_path = Path(args.image).expanduser()
    if not image_path.exists():
        print(f"{Colors.FAIL}Image not found: {image_path}{Colors.ENDC}", file=sys.stderr)
        return 2

    detector = VisionDetector(
        Path(args.model_path).expanduser() if args.model_path else default_model_path(),
        Path(args.output_dir).expanduser() if args.output_dir else default_output_dir(),
        args.use_gpu,
    )
    if not detector.load_models():
        return 1

    result = detector.detect(PILImage.open(image_path).convert("RGB"))
    print(json.dumps(result, indent=4, ensure_ascii=False))
    return 0


def main(argv=None):
    argv = list(sys.argv if argv is None else argv)
    args = parse_arguments(argv)

    if args.image:
        return run_offline(args)

    rclpy.init(args=argv)
    node = YoloDetectionNode(args.model_path, args.output_dir)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return 0


if __name__ == "__main__":
    sys.exit(main())
