import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO
import json

from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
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
            qos)
            
        self.get_logger().info('To Mati tou Drone 1 Ksypnhse! Perimenw eikona...')

    def camera_callback(self, msg):
        global latest_raw_frame
        try:
            cv_image_rgb = self.bridge.imgmsg_to_cv2(msg, "rgb8")
            cv_image_bgr = cv2.cvtColor(cv_image_rgb, cv2.COLOR_RGB2BGR)
            
            with frame_lock:
                latest_raw_frame = cv_image_bgr
        except Exception as e:
            self.get_logger().error(f'Sfalma sthn eikona: {e}')

def yolo_worker(node, mqtt_client):
    global latest_raw_frame, latest_detections
    model = YOLO('best15kv1.pt') 
    
    # Define the cleanup map inside the worker
    category_map = {
        "pedestrian": "Person",
        "people": "Person",
        "car": "Car",
        "van": "Car",
        "truck": "Truck",
        "bus": "Truck",
        "tricycle": "Motorcycle",
        "motor": "Motorcycle",
        "bicycle": "Bicycle",
        "awning-tricycle": "Tricycle"
    }
    
    while rclpy.ok():
        frame_to_process = None
        
        with frame_lock:
            if latest_raw_frame is not None:
                frame_to_process = latest_raw_frame.copy()
        
        if frame_to_process is not None:
            results = model.track(frame_to_process, conf=0.30, persist=True, verbose=False) 
            current_boxes = []
            
            if results[0].boxes is not None:
                for result in results[0].boxes:
                    x1, y1, x2, y2 = map(int, result.xyxy[0].tolist())
                    cls_id = int(result.cls[0])
                    conf = float(result.conf[0])
                    
                    raw_label = model.names[cls_id]
                    
                    # Look up the clean name. If it's not in the map, capitalize the raw name.
                    final_label = category_map.get(raw_label, raw_label.capitalize())
                    
                    # OPTIONAL FILTER: Only alert for targets your project actually cares about
                    if final_label not in ["Person", "Car", "Truck", "Bus"]:
                        continue
                    
                    current_boxes.append((x1, y1, x2, y2, final_label, conf))
                    
                    detection_data = {
                        "drone_id": "drone_1",
                        "object": final_label,
                        "confidence": round(conf, 2)
                    }
                    
                    payload = json.dumps(detection_data)
                    node.get_logger().info(f"YOLO ENTOPISE: {payload}")
                    mqtt_client.publish("swarm/alerts", payload)
            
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
        mqtt_client.connect("127.0.0.1", 1883, 60) 
        mqtt_client.loop_start() 
        node.get_logger().info('✅ To Diktyo MQTT syndethike me epityxia!')
    except Exception as e:
        node.get_logger().error(f'❌ Apotyxia syndeshs MQTT: {e}')

    # Removed the category_map dictionary initialization completely from here

    yolo_thread = threading.Thread(target=yolo_worker, args=(node, mqtt_client), daemon=True)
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
            brightness = cv2.mean(display_frame)[0]
            
            if brightness > 5.0:  
                # Draw the boxes manually on the smooth feed
                for (x1, y1, x2, y2, label, conf) in boxes_to_draw:
                    cv2.rectangle(display_frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    text = f"{label} {conf:.2f}"
                    cv2.putText(display_frame, text, (x1, y1 - 10), 
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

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