import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import paho.mqtt.client as mqtt
import json
import math

class SwarmBrainNode(Node):
    def __init__(self):
        super().__init__('swarm_brain_node')
        
        # Λίστα για τα waypoints του Α*
        self.waypoints = []
        self.current_wp_idx = 0
        
        # Τρέχουσα θέση (GPS)
        self.current_x = -200.0
        self.current_y = -200.0
        self.current_yaw = 0.0
        
        # Στόχος (Αρχικά None, θα έρθει από το Drone 1)
        self.target_x = None
        self.target_y = None
        
        # Κατάσταση εμποδίων
        self.obstacle_detected = False
        self.wait_timer = 0
        
        # Publishers για κίνηση (Ασθενοφόρο + Drone 2)
        self.ambulance_publisher = self.create_publisher(Twist, '/model/hero_ambulance/cmd_vel', 10)
        self.drone2_publisher = self.create_publisher(Twist, '/model/drone2/cmd_vel', 10)
        
        # Subscriber για Odometry
        self.odom_subscriber = self.create_subscription(Odometry, '/model/hero_ambulance/odometry', self.odom_callback, 10)
        
        # Σύνδεση MQTT και εγγραφή σε Topics
        self.mqtt_client = mqtt.Client(client_id="Swarm_Brain")
        self.mqtt_client.on_message = self.on_mqtt_message
        try:
            self.mqtt_client.connect("127.0.0.1", 1883, 60)
            self.mqtt_client.subscribe([("swarm/alerts", 0), ("swarm/path", 0)]) # Ακούει και εμπόδια και διαδρομές
            self.mqtt_client.loop_start()
            self.get_logger().info('✅ Swarm Brain: Έτοιμο. Αναμονή για waypoints από Drone 1...')
        except Exception as e:
            self.get_logger().error(f'❌ Αποτυχία MQTT: {e}')

        # Κεντρικός χρονιστής (10Hz)
        self.brain_timer = self.create_timer(0.1, self.think_and_drive)

    def on_mqtt_message(self, client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode('utf-8'))
            
            # Λήψη Αρχικής Διαδρομής (ΦΑΣΗ 1)
            if msg.topic == "swarm/path" and payload.get("type") == "initial_path":
                self.waypoints = payload.get("waypoints", [])
                self.current_wp_idx = 0
                if self.waypoints:
                    self.target_x, self.target_y = self.waypoints[0]
                    self.get_logger().info(f"🗺️ Λήφθηκε το Path! Φορτώθηκαν {len(self.waypoints)} waypoints. Εκκίνηση...")
            
            # Λήψη Ειδοποίησης Εμποδίου (ΦΑΣΗ 2)
            elif msg.topic == "swarm/alerts" and self.target_x is not None:
                self.get_logger().warn(f"🚨 Το Drone 2 εντόπισε {payload.get('object')}! Φρενάρισμα έκτακτης ανάγκης.")
                self.obstacle_detected = True
                self.wait_timer = 30 # 3 δευτερόλεπτα stop
                
        except Exception as e:
            self.get_logger().error(f"Σφάλμα κατά τη λήψη MQTT: {e}")

    def euler_from_quaternion(self, x, y, z, w):
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        return math.atan2(t3, t4)

    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.current_yaw = self.euler_from_quaternion(q.x, q.y, q.z, q.w)

    def think_and_drive(self):
        if self.target_x is None:
            return # Περιμένει το path από το Drone 1

        msg = Twist()
        
        # Υπολογισμός απόστασης και γωνίας προς το τρέχον waypoint
        dx = self.target_x - self.current_x
        dy = self.target_y - self.current_y
        distance = math.sqrt(dx**2 + dy**2)
        target_angle = math.atan2(dy, dx)
        
        front_yaw = self.current_yaw - (math.pi / 2)
        angle_error = target_angle - front_yaw
        
        while angle_error > math.pi: angle_error -= 2 * math.pi
        while angle_error < -math.pi: angle_error += 2 * math.pi

        # 1. Έκτακτη Ανάγκη (Emergency Brake)
        if self.obstacle_detected:
            msg.linear.x = 0.0
            msg.linear.y = 0.0
            msg.angular.z = 0.0
            self.wait_timer -= 1
            if self.wait_timer <= 0:
                self.get_logger().info("ℹ️ Ο δρόμος καθάρισε, συνεχίζουμε.")
                self.obstacle_detected = False
                
        # 2. Πλοήγηση προς το Waypoint
        elif distance > 4.0:
            msg.linear.x = 0.0  
            msg.linear.y = -2.0  # Κίνηση μπροστά στον άξονα Y του μοντέλου
            msg.angular.z = 1.8 * angle_error
            
        # 3. Φτάσαμε στο Waypoint, πάμε στο επόμενο
        else:
            if self.current_wp_idx < len(self.waypoints) - 1:
                self.current_wp_idx += 1
                self.target_x, self.target_y = self.waypoints[self.current_wp_idx]
                self.get_logger().info(f"📍 Φτάσαμε! Αλλαγή πορείας για το Waypoint {self.current_wp_idx}: ({self.target_x}, {self.target_y})")
            else:
                msg.linear.x = 0.0
                msg.linear.y = 0.0
                msg.angular.z = 0.0
                self.get_logger().info("🏥 Η ΑΠΟΣΤΟΛΗ ΟΛΟΚΛΗΡΩΘΗΚΕ! Φτάσαμε με ασφάλεια στο Νοσοκομείο.")
                self.target_x = None # Σταμάτημα

        # Ταυτόχρονη δημοσίευση για απόλυτο συγχρονισμό Drone 2 και Ασθενοφόρου
        self.ambulance_publisher.publish(msg)
        self.drone2_publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = SwarmBrainNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()