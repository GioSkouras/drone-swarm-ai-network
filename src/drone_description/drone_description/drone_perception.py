import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO
import json
from rclpy.qos import qos_profile_sensor_data
import paho.mqtt.client as mqtt 

class DronePerceptionNode(Node):
    def __init__(self):
        super().__init__('drone_perception_node')
        
        self.bridge = CvBridge()
        
        
        # Changed weights: previously used 'best.pt', updated to 'best15kv1.pt'
        self.model = YOLO('best15kv1.pt') 
        
        self.mqtt_client = mqtt.Client(client_id="Drone1_Publisher")
        try:
            self.mqtt_client.connect("127.0.0.1", 1883, 60) 
            self.mqtt_client.loop_start() 
            self.get_logger().info('✅ To Diktyo MQTT syndethike me epityxia!')
        except Exception as e:
            self.get_logger().error(f'❌ Apotyxia syndeshs MQTT: {e}')
        
        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw', 
            self.camera_callback,
            qos_profile_sensor_data)
            
        self.get_logger().info('To Mati tou Drone 1 Ksypnhse! Perimenw eikona...')

    def camera_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            
            # Add `conf=0.40` so the model filters out low-confidence boxes
            results = self.model(cv_image, conf=0.40, verbose=False)
            
            for result in results[0].boxes:
                cls_id = int(result.cls[0])
                conf = float(result.conf[0])
                label = self.model.names[cls_id]
                
                # Previously the code checked `if conf > 0.40:` and `break`ed after the first match.
                # Now we publish every detection returned by YOLO (no early exit).
                detection_data = {
                    "drone_id": "drone_1",
                    "object": label,
                    "confidence": round(conf, 2)
                }
                
                payload = json.dumps(detection_data)
                self.get_logger().info(f"YOLO ENTOPISE: {payload}")
                
                self.mqtt_client.publish("swarm/alerts", payload)
                
               
            annotated_frame = results[0].plot()
            cv2.imshow("Drone 1 - YOLO Vision", annotated_frame)
            cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(f'Sfalma sthn eikona: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = DronePerceptionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()