import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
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

        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw', 
            self.camera_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info('To Mati tou Drone 1 Ksypnhse! Perimenw eikona...')

    def camera_callback(self, msg):
        global latest_raw_frame
        try:
            # Μετατροπή της εικόνας από ROS σε OpenCV
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            with frame_lock:
                latest_raw_frame = cv_image
        except Exception as e:
            self.get_logger().error(f'Sfalma sthn eikona: {e}')

def yolo_worker(node, mqtt_client, category_map):
    global latest_raw_frame, latest_detections
    model = YOLO('newway.pt') 
    
    while rclpy.ok():
        frame_to_process = None
        
        with frame_lock:
            if latest_raw_frame is not None:
                frame_to_process = latest_raw_frame.copy()
        
        if frame_to_process is not None:
            # 🟢 CONFIDENCE 0.15: Πολύ χαμηλό για να πιάνει τα "πλαστικά" αυτοκίνητα του Gazebo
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
                    
                    # --- 🟢 ΛΟΓΙΚΗ ΑΠΟΣΤΑΣΗΣ ΓΙΑ ΔΙΑΣΤΑΥΡΩΣΕΙΣ ---
                    box_width = x2 - x1
                    box_height = y2 - y1
                    box_area = box_width * box_height
                    screen_area = 640 * 480 
                    area_percentage = (box_area / screen_area) * 100
                    
                    # Στέλνει alert ΜΟΝΟ αν το όχημα είναι κοντά (>10% της οθόνης) και με >45% σιγουριά
                    if final_label in ["Car", "Truck", "Bus", "Pickup"] and area_percentage > 10.0 and conf > 0.45:
                        detection_data = {
                            "sender": "SKOURAS_YOLO",
                            "status": "CRITICAL_INTERSECTION",
                            "obstacle": final_label,
                            "distance": "CLOSE",
                            "confidence": round(conf, 2)
                        }
                        
                        payload = json.dumps(detection_data)
                        node.get_logger().warn(f"🚦 ΦΤΑΣΑΜΕ ΣΤΗ ΔΙΑΣΤΑΥΡΩΣΗ! Στέλνω Alert: {payload}")
                        mqtt_client.publish("swarm/alerts", payload)
                        
                        # Παύση 2 δευτερολέπτων για να μην σπαμάρει το MQTT
                        time.sleep(2.0)
            
            with frame_lock:
                latest_detections = current_boxes 
        else:
            time.sleep(0.01)

def main(args=None):
    rclpy.init(args=args)
    node = DronePerceptionNode()
    
    # Το ROS τρέχει στο δικό του thread
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    # Το MQTT στήνεται στο main
    mqtt_client = mqtt.Client(client_id="Drone1_Publisher")
    try:
        mqtt_client.connect("127.0.0.1", 1883, 60) 
        mqtt_client.loop_start() 
        node.get_logger().info('✅ To Diktyo MQTT syndethike me epityxia!')
    except Exception as e:
        node.get_logger().error(f'❌ Apotyxia syndeshs MQTT: {e}')
        
    category_map = {
        "truck-s-": "Truck", "truck-m-": "Truck", "truck-l-": "Truck", "truck-xl-": "Truck",
        "small truck": "Truck", "mid truck": "Truck", "big truck": "Truck",
        "bus-s-": "Bus", "bus-l-": "Bus", "small bus": "Bus", "big bus": "Bus",
        "awning-tricycle": "Tricycle"
    }

    # Το YOLO τρέχει στο δικό του thread
    yolo_thread = threading.Thread(target=yolo_worker, args=(node, mqtt_client, category_map), daemon=True)
    yolo_thread.start()

    # ==========================================
    # 3. MAIN THREAD: STRICTLY UI RENDERING 
    # ==========================================
    cv2.namedWindow("Drone 1 - YOLO Vision", cv2.WINDOW_NORMAL)
    
    while rclpy.ok():
        display_frame = None
        boxes_to_draw = []
        
        with frame_lock:
            if latest_raw_frame is not None:
                display_frame = latest_raw_frame.copy() 
                boxes_to_draw = list(latest_detections) 

        if display_frame is not None:
            # Ζωγραφίζει τα κουτιά χειροκίνητα πάνω στο smooth stream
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