import math # <-- ΠΡΟΣΘΗΚΗ 1: Χρειάζεται για την τριγωνομετρία της πυξίδας
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry # <-- ΠΡΟΣΘΗΚΗ 2: Το μήνυμα πλοήγησης του ROS
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO
import json
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy, qos_profile_sensor_data
import paho.mqtt.client as mqtt
import threading
import time

# --- Global shared state ---
latest_raw_frame = None
latest_detections = [] 
latest_direction = "UNKNOWN" # <-- ΠΡΟΣΘΗΚΗ 3: Αποθήκευση της live κατεύθυνσης
frame_lock = threading.Lock()

class DronePerceptionNode(Node):
    def __init__(self):
        super().__init__('drone_perception_node')
        self.bridge = CvBridge()
        
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        # 1. Subscriber για την Κάμερα
        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw', 
            self.camera_callback,
            qos_profile_sensor_data
        )

        # 2. Subscriber για την Πυξίδα (Odometry) <-- ΠΡΟΣΘΗΚΗ 4
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom', 
            self.odom_callback,
            10
        )

        self.get_logger().info('To Mati KAI h Pyxida tou Drone 1 Ksypnhsan!')

    def camera_callback(self, msg):
        global latest_raw_frame
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            with frame_lock:
                latest_raw_frame = cv_image
        except Exception as e:
            self.get_logger().error(f'Sfalma sthn eikona: {e}')

    # <-- ΠΡΟΣΘΗΚΗ 5: Η μαθηματική μετατροπή του Quaternion σε λέξη (NORTH/EAST/κτλ)
    def odom_callback(self, msg):
        global latest_direction
        try:
            q = msg.pose.pose.orientation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw_rad = math.atan2(siny_cosp, cosy_cosp)
            yaw_deg = (math.degrees(yaw_rad) + 360) % 360

            if 45 <= yaw_deg < 135:
                heading = "NORTH"
            elif 135 <= yaw_deg < 225:
                heading = "WEST"
            elif 225 <= yaw_deg < 315:
                heading = "SOUTH"
            else:
                heading = "EAST"

            with frame_lock:
                latest_direction = heading
        except Exception:
            pass

def yolo_worker(node, mqtt_client, category_map):
    global latest_raw_frame, latest_detections, latest_direction
    model = YOLO('newway.pt') 
    
    while rclpy.ok():
        frame_to_process = None
        current_dir = "UNKNOWN"
        
        with frame_lock:
            if latest_raw_frame is not None:
                frame_to_process = latest_raw_frame.copy()
            current_dir = latest_direction # <-- ΠΡΟΣΘΗΚΗ 6: Τραβάμε την πυξίδα με ασφάλεια
        
        if frame_to_process is not None:
            results = model.track(frame_to_process, conf=0.15, persist=True, tracker="bytetrack.yaml", verbose=False) 
            current_boxes = []

            if results[0].boxes is not None:
                for result in results[0].boxes:
                    x1, y1, x2, y2 = map(int, result.xyxy[0].tolist())
                    cls_id = int(result.cls[0])
                    conf = float(result.conf[0])
                    raw_label = model.names[cls_id]
                    
                    final_label = category_map.get(raw_label, raw_label).capitalize()
                    current_boxes.append((x1, y1, x2, y2, final_label, conf))
                    
                    box_width = x2 - x1
                    box_height = y2 - y1
                    box_area = box_width * box_height
                    screen_area = 640 * 480 
                    area_percentage = (box_area / screen_area) * 100
                    
                    if final_label in ["Car", "Truck", "Bus", "Pickup"] and area_percentage > 10.0 and conf > 0.45:
                        
                        # --- ΠΡΟΣΘΗΚΗ 7: Το καθαρό JSON που ζήτησες με το Direction ---
                        detection_data = {
                            "drone_id": "drone_1",
                            "obstacle": final_label,
                            "distance": "CLOSE",
                            "direction": current_dir, # <-- Μπήκε η πυξίδα!
                            "confidence": round(conf, 2)
                        }
                        
                        payload = json.dumps(detection_data)
                        node.get_logger().warn(f"🚦 Εμπόδιο στα {current_dir}! Στέλνω Alert: {payload}")
                        mqtt_client.publish("swarm/alerts", payload)
                        
                        time.sleep(2.0)
            
            with frame_lock:
                latest_detections = current_boxes 
        else:
            time.sleep(0.01)

def main(args=None):
    rclpy.init(args=args)
    node = DronePerceptionNode()
    
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    mqtt_client = mqtt.Client(client_id="Drone1_Publisher")
    try:
        # ΣΗΜΕΙΩΣΗ: Αν ο Γιάννης είναι σε άλλο laptop, άλλαξε το "127.0.0.1" σε "broker.emqx.io"
        mqtt_client.connect("127.0.0.1", 1883, 60) 
        mqtt_client.loop_start() 
        node.get_logger().info('✅ To Diktyo MQTT syndethike me epityxia!')
    except Exception as e:
        node.get_logger().error(f'❌ Apotyxia syndeshs MQTT: {e}')
        
    # <-- ΠΡΟΣΘΗΚΗ 8: Επαναφορά του σωστού VisDrone λεξικού (Ο teammate σου είχε βάλει το παλιό)
    category_map = {
        "pedestrian": "Person", "people": "Person", "car": "Car", "van": "Car",
        "truck": "Truck", "bus": "Bus", "tricycle": "Motorcycle", 
        "motor": "Motorcycle", "bicycle": "Bicycle", "awning-tricycle": "Tricycle"
    }

    yolo_thread = threading.Thread(target=yolo_worker, args=(node, mqtt_client, category_map), daemon=True)
    yolo_thread.start()

    cv2.namedWindow("Drone 1 - YOLO Vision", cv2.WINDOW_NORMAL)
    
    while rclpy.ok():
        display_frame = None
        boxes_to_draw = []
        
        with frame_lock:
            if latest_raw_frame is not None:
                display_frame = latest_raw_frame.copy() 
                boxes_to_draw = list(latest_detections) 

        if display_frame is not None:
            for (x1, y1, x2, y2, label, conf) in boxes_to_draw:
                cv2.rectangle(display_frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                text = f"{label} {conf:.2f}"
                cv2.putText(display_frame, text, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

            cv2.imshow("Drone 1 - YOLO Vision", display_frame)

        if cv2.waitKey(33) & 0xFF == ord('q'):
            break

    cv2.destroyAllWindows()
    mqtt_client.loop_stop()
    mqtt_client.disconnect()
    rclpy.shutdown()
    ros_thread.join(timeout=1.0)
    yolo_thread.join(timeout=1.0)

if __name__ == '__main__':
    main()