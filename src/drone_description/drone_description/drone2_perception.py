import math
import os
import threading
import time

os.environ.setdefault("QT_QPA_FONTDIR", "/usr/share/fonts/truetype/dejavu")

import cv2
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ultralytics import YOLO

from drone_description.drone_perception import (
    ACCEPTED_OBSTACLES,
    CATEGORY_MAP,
    CONFIDENCE_THRESHOLD,
    YOLO_CANDIDATE_CONFIDENCE,
    is_ego_hero_car,
    min_area_percent_for_label,
    normalize_label,
)
from drone_description.mqtt_handler import DRONE_TO_LLM, MyMQTTClient


latest_raw_frame = None
latest_detections = []
latest_direction = "UNKNOWN"
frame_lock = threading.Lock()
VANGUARD_REFRESH_SECONDS = 8.0
VANGUARD_LOG_INTERVAL_SECONDS = 10.0


class Drone2PerceptionNode(Node):
    def __init__(self):
        super().__init__("drone2_perception_node")
        self.bridge = CvBridge()

        self.create_subscription(
            Image,
            "/drone2/camera/image_raw",
            self.camera_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            "/drone2/odom",
            self.odom_callback,
            10,
        )

        self.get_logger().info("Drone2 Vanguard perception online.")

    def camera_callback(self, msg):
        global latest_raw_frame
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            with frame_lock:
                latest_raw_frame = cv_image
        except Exception as exc:
            self.get_logger().error(f"Drone2 camera conversion failed: {exc}")

    def odom_callback(self, msg):
        global latest_direction
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw_deg = (math.degrees(math.atan2(siny_cosp, cosy_cosp)) + 360.0) % 360.0

        if 45.0 <= yaw_deg < 135.0:
            heading = "NORTH"
        elif 135.0 <= yaw_deg < 225.0:
            heading = "WEST"
        elif 225.0 <= yaw_deg < 315.0:
            heading = "SOUTH"
        else:
            heading = "EAST"

        with frame_lock:
            latest_direction = heading


def build_report(direction, detections):
    if detections:
        primary = max(detections, key=lambda item: item["confidence"])
        return {
            "sender": "Drone2_Vanguard_YOLO",
            "status": "OBSTACLE_DETECTED",
            "direction": direction,
            "obstacle": primary["label"],
            "confidence": primary["confidence"],
            "area_percent": primary["area_percent"],
            "detections": detections,
            "timestamp": time.time(),
        }

    return {
        "sender": "Drone2_Vanguard_YOLO",
        "status": "NO_OBSTACLE",
        "direction": direction,
        "detections": [],
        "timestamp": time.time(),
    }


def yolo_worker(node, mqtt_client, category_map):
    global latest_raw_frame, latest_detections, latest_direction

    node.get_logger().info("Drone2 loading YOLO model newway.pt...")
    model = YOLO("newway.pt")
    node.get_logger().info(f"Drone2 YOLO class map: {model.names}")
    node.get_logger().info("Drone2 YOLO worker running.")
    last_report_time = 0.0
    last_log_time = 0.0
    last_report_signature = None

    while rclpy.ok():
        with frame_lock:
            frame_to_process = None if latest_raw_frame is None else latest_raw_frame.copy()
            current_direction = latest_direction

        if frame_to_process is None:
            time.sleep(0.01)
            continue

        frame_height, frame_width = frame_to_process.shape[:2]
        results = model.track(
            frame_to_process,
            conf=YOLO_CANDIDATE_CONFIDENCE,
            persist=True,
            tracker="bytetrack.yaml",
            verbose=False,
        )

        accepted_boxes = []
        accepted_detections = []

        if results and results[0].boxes is not None:
            for result in results[0].boxes:
                x1, y1, x2, y2 = map(int, result.xyxy[0].tolist())
                cls_id = int(result.cls[0])
                confidence = float(result.conf[0])
                label = normalize_label(model.names[cls_id], category_map)

                box_width = max(0, x2 - x1)
                box_height = max(0, y2 - y1)
                area_percent = (
                    (box_width * box_height) / float(frame_width * frame_height)
                ) * 100.0

                if label not in ACCEPTED_OBSTACLES:
                    continue
                if confidence <= CONFIDENCE_THRESHOLD:
                    continue
                if area_percent <= min_area_percent_for_label(label):
                    continue
                if is_ego_hero_car(x1, y1, x2, y2, frame_width, frame_height, label):
                    continue

                detection = {
                    "label": label,
                    "confidence": round(confidence, 3),
                    "area_percent": round(area_percent, 2),
                    "bbox": [x1, y1, x2, y2],
                }
                accepted_detections.append(detection)
                accepted_boxes.append((x1, y1, x2, y2, label, confidence, area_percent))

        now = time.time()
        detection_signature = (
            current_direction,
            tuple(
                sorted(
                    (detection["label"], round(detection["area_percent"]))
                    for detection in accepted_detections
                )
            ),
        )
        report_is_new = detection_signature != last_report_signature
        report_is_refresh = now - last_report_time >= VANGUARD_REFRESH_SECONDS

        if accepted_detections and (report_is_new or report_is_refresh):
            if now - last_log_time >= VANGUARD_LOG_INTERVAL_SECONDS:
                labels = sorted({detection["label"] for detection in accepted_detections})
                node.get_logger().info(
                    f"Drone2 early warning: {labels} toward {current_direction}."
                )
                last_log_time = now
            mqtt_client.send_data(
                DRONE_TO_LLM,
                build_report(current_direction, accepted_detections),
            )
            last_report_time = now
            last_report_signature = detection_signature

        with frame_lock:
            latest_detections = accepted_boxes


def main(args=None):
    rclpy.init(args=args)
    node = Drone2PerceptionNode()

    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    mqtt_client = MyMQTTClient()
    try:
        mqtt_client.connect_as_publisher()
        node.get_logger().info(f"Drone2 MQTT publisher connected on {DRONE_TO_LLM}.")
    except Exception as exc:
        node.get_logger().error(f"Drone2 MQTT connection failed: {exc}")

    yolo_thread = threading.Thread(
        target=yolo_worker,
        args=(node, mqtt_client, CATEGORY_MAP),
        daemon=True,
    )
    yolo_thread.start()

    while rclpy.ok():
        time.sleep(0.1)

    mqtt_client.disconnect()
    rclpy.shutdown()
    ros_thread.join(timeout=1.0)
    yolo_thread.join(timeout=1.0)


if __name__ == "__main__":
    main()
