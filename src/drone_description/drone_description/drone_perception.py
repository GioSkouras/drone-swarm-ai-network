import math
import os
import threading
import time

# Ensure Qt can find system fonts for OpenCV GUI on some systems
os.environ.setdefault("QT_QPA_FONTDIR", "/usr/share/fonts/truetype/dejavu")

import cv2
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ultralytics import YOLO

from drone_description.mqtt_handler import DRONE_TO_LLM, MyMQTTClient

CONFIDENCE_THRESHOLD = 0.60
YOLO_CANDIDATE_CONFIDENCE = 0.25
MIN_BOX_AREA_PERCENT = 1.5
PERSON_MIN_BOX_AREA_PERCENT = 0.35
REPORT_INTERVAL_SECONDS = 0.25
ACCEPTED_OBSTACLES = {"Car","Truck","Bus","Person"}

# MAP of raw YOLO labels to canonical project categories to unify different label variations that are not relevant to the project.
# For example, "people" and "pedestrian" are both mapped to "Person".
CATEGORY_MAP = {
    "pedestrian": "Person", 
    "people": "Person", 
    "car": "Car",
    "van": "Car",
    "truck": "Truck",
    "bus": "Bus",
    "tricycle": "Motorcycle",
    "motor": "Motorcycle",
    "bicycle": "Bicycle",
    "awning-tricycle": "Tricycle"
}

latest_raw_frame = None
latest_detections = []
latest_direction = "UNKNOWN"
frame_lock = threading.Lock()


# ROS2 node handling camera and odometry subscriptions and shared state
# This node is responsible for receiving camera images and odometry data, converting the images to OpenCV format
class DronePerceptionNode(Node):
    def __init__(self):
        super().__init__("drone_perception_node")
        self.bridge = CvBridge()

        self.create_subscription(
            Image,
            "/camera/image_raw",
            self.camera_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            "/drone1/odom",
            self.odom_callback,
            10,
        )

        self.get_logger().info("Drone1 perception up.")

    # Callback for incoming camera images: convert and store latest frame
    def camera_callback(self, msg):
        global latest_raw_frame
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            with frame_lock:
                latest_raw_frame = cv_image
        except Exception as exc:
            self.get_logger().error(f"Camera convert failed: {exc}")

    # Callback for odometry: extract yaw and map to coarse heading
    def odom_callback(self, msg):
        global latest_direction
        # Extract quaternion and compute yaw angle in degrees [0,360)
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


# Heuristic to detect whether a `Car` box is the ego vehicle (ignore it)
def is_ego_hero_car(x1, y1, x2, y2, frame_width, frame_height, label):
    if label != "Car":
        return False

    # compute box center, dimensions and relative area
    box_center_x = (x1 + x2) / 2.0
    box_center_y = (y1 + y2) / 2.0
    box_width = max(0, x2 - x1)
    box_height = max(0, y2 - y1)
    box_area_ratio = (box_width * box_height) / float(frame_width * frame_height)

    centered_x = 0.30 * frame_width <= box_center_x <= 0.70 * frame_width
    lower_frame = box_center_y >= 0.78 * frame_height or y2 >= 0.90 * frame_height
    large_near_bottom = box_area_ratio >= 0.08 and y2 >= 0.82 * frame_height

    # ignore our own vehicle seen in the lower center of the frame
    return centered_x and lower_frame and large_near_bottom


# Normalize raw detector labels to canonical project categories
def normalize_label(raw_label, category_map):
    cleaned_label = str(raw_label).strip().lower().replace("_", " ").replace("-", " ")
    mapped = category_map.get(cleaned_label, cleaned_label.title().replace(" ", ""))
    return mapped


# Return minimum area percent threshold depending on label
def min_area_percent_for_label(label):
    if label == "Person":
        return PERSON_MIN_BOX_AREA_PERCENT
    return MIN_BOX_AREA_PERCENT


# Build compact MQTT report from detections and direction
def build_report(direction, detections):
    if detections:
        primary = max(detections, key=lambda item: item["confidence"])
        return {
            "sender": "Drone1_YOLO",
            "status": "OBSTACLE_DETECTED",
            "direction": direction,
            "obstacle": primary["label"],
            "confidence": primary["confidence"],
            "area_percent": primary["area_percent"],
            "detections": detections,
            "timestamp": time.time(),
        }

    return {
        "sender": "Drone1_YOLO",
        "status": "NO_OBSTACLE",
        "direction": direction,
        "detections": [],
        "timestamp": time.time(),
    }


# Background worker that runs YOLO tracker, filters detections, and publishes
# periodic MQTT reports
def yolo_worker(node, mqtt_client, category_map):
    global latest_raw_frame, latest_detections, latest_direction

    # Load YOLO model weights from local file
    model = YOLO("newway.pt")
    node.get_logger().info(f"YOLO map: {model.names}")
    last_report_time = 0.0

    while rclpy.ok():
        # copy shared frame and direction under lock for thread safety
        with frame_lock:
            frame_to_process = None if latest_raw_frame is None else latest_raw_frame.copy()
            cur_dir = latest_direction

        # no frame available yet -> small sleep and retry
        if frame_to_process is None:
            time.sleep(0.01)
            continue

        # compute frame dimensions and run tracker on the frame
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

                # compute bounding box size and area as percent of frame
                box_width = max(0, x2 - x1)
                box_height = max(0, y2 - y1)
                area_percent = (
                    (box_width * box_height) / float(frame_width * frame_height)
                ) * 100.0

                # Final filters before adding detection:
                # - class acceptance, confidence, minimum area, not ego vehicle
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
        if now - last_report_time >= REPORT_INTERVAL_SECONDS:
            report = build_report(cur_dir, accepted_detections)
            mqtt_client.send_data(DRONE_TO_LLM, report)
            last_report_time = now

        with frame_lock:
            latest_detections = accepted_boxes


# Program entry: initialize ROS, start threads, run debug display loop
def main(args=None):
    rclpy.init(args=args)
    node = DronePerceptionNode()

    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    mqtt_client = MyMQTTClient()
    try:
        mqtt_client.connect_as_publisher()
        node.get_logger().info(f"MQTT pub ok on {DRONE_TO_LLM}.")
    except Exception as exc:
        node.get_logger().error(f"MQTT connect failed: {exc}")

    yolo_thread = threading.Thread(
        target=yolo_worker,
        args=(node, mqtt_client, CATEGORY_MAP),
        daemon=True,
    )
    yolo_thread.start()

    cv2.namedWindow("Drone 1 - YOLO Vision", cv2.WINDOW_NORMAL)

    while rclpy.ok():
        with frame_lock:
            display_frame = None if latest_raw_frame is None else latest_raw_frame.copy()
            boxes_to_draw = list(latest_detections)
            direction = latest_direction

        if display_frame is not None:
            for x1, y1, x2, y2, label, confidence, area_percent in boxes_to_draw:
                cv2.rectangle(display_frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                text = f"{label} {confidence:.2f} {area_percent:.1f}%"
                cv2.putText(
                    display_frame,
                    text,
                    (x1, max(20, y1 - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (0, 255, 0),
                    2,
                )

            cv2.putText(
                display_frame,
                f"Heading: {direction}",
                (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.75,
                (0, 255, 255),
                2,
            )
            cv2.imshow("Drone 1 - YOLO Vision", display_frame)

        if cv2.waitKey(33) & 0xFF == ord("q"):
            break

    cv2.destroyAllWindows()
    mqtt_client.disconnect()
    rclpy.shutdown()
    ros_thread.join(timeout=1.0)
    yolo_thread.join(timeout=1.0)


if __name__ == "__main__":
    main()
