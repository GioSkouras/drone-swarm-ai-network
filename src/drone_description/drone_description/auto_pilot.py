import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import paho.mqtt.client as mqtt
import json
import threading
import math
import time
import subprocess

OBSTACLE_MAP = [
    (215.0, -200.0), # East
    (200.0, 215.0),  # North
    (-215.0, 200.0), # West
    (-200.0, -215.0) # South
]

# ΟΙ ΑΠΟΛΥΤΕΣ ΣΥΝΤΕΤΑΓΜΕΝΕΣ ΕΠΑΝΑΦΟΡΑΣ 
ALIGNMENT_MAP = [
    (200.0, -200.0, 90.0),   # Στήσιμο για Βορρά
    (200.0, 200.0, 180.0),   # Στήσιμο για Δύση
    (-200.0, 200.0, -90.0),  # Στήσιμο για Νότο
    (-200.0, -200.0, 0.0)    # Στήσιμο για Ανατολή
]

class AutoPilotNode(Node):
    def __init__(self):
        super().__init__('auto_pilot_node')
        self.car_pub = self.create_publisher(Twist, '/hero_car/cmd_vel', 10)
        self.drone_pub = self.create_publisher(Twist, '/drone1/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        
        self.target_yaw = 0.0 
        self.state = "DRIVE_FORWARD"
        self.wp_index = 0 
        self.resync_start_time = 0.0
        
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info('✅ Ο AI Πιλότος (Decoupled Physics) ξεκίνησε!')

    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))

    # 🟢 Η ΝΕΑ ΣΥΝΑΡΤΗΣΗ: Διαχωρίζει τις εντολές!
    def send_velocities(self, car_lin, car_ang, drone_lin, drone_ang):
        car_twist = Twist()
        car_twist.linear.x = float(car_lin)
        car_twist.angular.z = float(car_ang)
        self.car_pub.publish(car_twist)
        
        drone_twist = Twist()
        drone_twist.linear.x = float(drone_lin)
        drone_twist.angular.z = float(drone_ang)
        self.drone_pub.publish(drone_twist)

    def normalize_angle(self, angle):
        while angle > 180: angle -= 360
        while angle < -180: angle += 360
        return angle

    def trigger_approach(self):
        if self.state == "DRIVE_FORWARD":
            self.state = "APPROACHING_OBSTACLE"

    def drive_with_heading_lock(self):
        angle_diff = self.normalize_angle(self.target_yaw - self.current_yaw)
        steer_correction = 0.05 * angle_diff 
        steer_correction = max(min(steer_correction, 0.5), -0.5)
        
        # 🟢 ΤΟ ΜΥΣΤΙΚΟ: Το αμάξι λαμβάνει τη διόρθωση τιμονιού. Το drone ΔΕΝ στρίβει (0.0).
        self.send_velocities(car_lin=3.0, car_ang=steer_correction, drone_lin=3.0, drone_ang=0.0)

    def control_loop(self):
        if self.state == "DRIVE_FORWARD":
            self.drive_with_heading_lock()

        elif self.state == "APPROACHING_OBSTACLE":
            target_obs_x, target_obs_y = OBSTACLE_MAP[self.wp_index]
            dist = math.sqrt((self.current_x - target_obs_x)**2 + (self.current_y - target_obs_y)**2)

            if dist <= 18.0:
                self.get_logger().warn(f"🚦 Απόσταση {dist:.1f}μ. Στρίβω!")
                self.target_yaw = self.normalize_angle(self.current_yaw + 90.0)
                self.state = "TURNING"
            else:
                self.drive_with_heading_lock() 

        elif self.state == "TURNING":
            angle_diff = self.normalize_angle(self.target_yaw - self.current_yaw)
            if abs(angle_diff) < 2.0: 
                self.send_velocities(0.0, 0.0, 0.0, 0.0)
                self.state = "DRONE_RESYNC"
                self.resync_start_time = time.time()
            else:
                turn_speed = 0.8 if angle_diff > 0 else -0.8
                # Στη στροφή στρίβουν και τα δύο
                self.send_velocities(car_lin=1.0, car_ang=turn_speed, drone_lin=1.0, drone_ang=turn_speed) 

        elif self.state == "DRONE_RESYNC":
            self.send_velocities(0.0, 0.0, 0.0, 0.0)
            
            if time.time() - self.resync_start_time >= 1.0:
                self.get_logger().warn("🤖 Absolute Snap: Κεντράρισμα Οχημάτων στις τέλειες συντεταγμένες!")
                
                ideal_x, ideal_y, ideal_yaw = ALIGNMENT_MAP[self.wp_index]
                
                yaw_rad = math.radians(ideal_yaw)
                qz = math.sin(yaw_rad / 2.0)
                qw = math.cos(yaw_rad / 2.0)
                
                car_cmd = (
                    f"gz topic -t '/world/drone_world/set_pose' -m gz.msgs.Pose -p '"
                    f"name: \"hero_car\", position: {{ x: {ideal_x}, y: {ideal_y}, z: 0.5 }}, "
                    f"orientation: {{ x: 0.0, y: 0.0, z: {qz}, w: {qw} }}'"
                )
                
                drone_cmd = (
                    f"gz topic -t '/world/drone_world/set_pose' -m gz.msgs.Pose -p '"
                    f"name: \"drone1\", position: {{ x: {ideal_x}, y: {ideal_y}, z: 5.0 }}, "
                    f"orientation: {{ x: 0.0, y: 0.0, z: {qz}, w: {qw} }}'"
                )
                
                subprocess.Popen(car_cmd, shell=True)
                subprocess.Popen(drone_cmd, shell=True)
                
                self.target_yaw = ideal_yaw
                self.wp_index = (self.wp_index + 1) % 4
                self.state = "DRIVE_FORWARD"

def mqtt_worker(node):
    def on_connect(client, userdata, flags, rc):
        client.subscribe("swarm/alerts")

    def on_message(client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode())
            if payload.get("status") == "OBSTACLE_DETECTED":
                node.trigger_approach()
        except Exception:
            pass

    client = mqtt.Client(client_id="Autopilot_AI")
    client.on_connect = on_connect
    client.on_message = on_message
    client.connect("127.0.0.1", 1883, 60)
    client.loop_forever()

def main(args=None):
    rclpy.init(args=args)
    node = AutoPilotNode()
    threading.Thread(target=mqtt_worker, args=(node,), daemon=True).start()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()