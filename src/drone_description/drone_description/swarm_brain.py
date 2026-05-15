import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry  # lhpse thesis (GPS)
import paho.mqtt.client as mqtt
import json
import math # ypologismos gwniwn

class SwarmBrainNode(Node):
    def __init__(self):
        super().__init__('swarm_brain_node')
        
        # stoxos
        self.target_x = 150.0
        self.target_y = 150.0
        
        # trexousa thesi
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0 # gwnia oxhmatos
        
        # apofygh empodiwn
        self.obstacle_detected = False
        self.wait_timer = 0
        
        self.get_logger().info(f'Stoxos: ({self.target_x}, {self.target_y})')
        
        # publisher gia kinisi
        self.ambulance_publisher = self.create_publisher(Twist, '/model/hero_ambulance/cmd_vel', 10)
        
        # subscriber gia odom
        self.odom_subscriber = self.create_subscription(Odometry, '/model/hero_ambulance/odometry', self.odom_callback, 10)
        
        # syndesi mqtt
        self.mqtt_client = mqtt.Client(client_id="Swarm_Brain")
        self.mqtt_client.on_message = self.on_mqtt_message
        try:
            self.mqtt_client.connect("127.0.0.1", 1883, 60)
            self.mqtt_client.subscribe("swarm/alerts")
            self.mqtt_client.loop_start()
        except Exception as e:
            self.get_logger().error(f'Apotyxia MQTT: {e}')

        # timer 10Hz
        self.brain_timer = self.create_timer(0.1, self.think_and_drive)

    def on_mqtt_message(self, client, userdata, msg):
        # lipsy apenanti se empodia
        try:
            payload = json.loads(msg.payload.decode('utf-8'))
            self.get_logger().warn(f"To drone entopise {payload.get('object')}. Freno.")
            
            # freno gia 3s (30 kykloi)
            self.obstacle_detected = True
            self.wait_timer = 30 
        except json.JSONDecodeError:
            pass

    def euler_from_quaternion(self, x, y, z, w):
        # metatroph quaternion se euler
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        return math.atan2(t3, t4)

    def odom_callback(self, msg):
        # ananewsh thesis
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.current_yaw = self.euler_from_quaternion(q.x, q.y, q.z, q.w)

    def think_and_drive(self):
            # logiki kinisis
            msg = Twist()
            
            dx = self.target_x - self.current_x
            dy = self.target_y - self.current_y
            distance = math.sqrt(dx**2 + dy**2)
            target_angle = math.atan2(dy, dx)
            
            # diorthwsi 90 moires gia to montelo
            front_yaw = self.current_yaw - (math.pi / 2)
            angle_error = target_angle - front_yaw
            
            while angle_error > math.pi: angle_error -= 2 * math.pi
            while angle_error < -math.pi: angle_error += 2 * math.pi

            if self.obstacle_detected:
                msg.linear.x = 0.0
                msg.linear.y = 0.0  # stop
                msg.angular.z = 0.0
                self.wait_timer -= 1
                if self.wait_timer <= 0:
                    self.get_logger().info("Dromos katharos, epanekkinisi.")
                    self.obstacle_detected = False
                    
            elif distance > 2.0:
                # ΤΟ ΜΥΣΤΙΚΟ: Το γκάζι πλέον μπαίνει στον άξονα Y!
                msg.linear.x = 0.0  
                msg.linear.y = -2.0  
                msg.angular.z = 1.5 * angle_error
                
            else:
                msg.linear.x = 0.0
                msg.linear.y = 0.0
                msg.angular.z = 0.0
                self.get_logger().info("🏥 ΦΤΑΣΑΜΕ ΣΤΟ ΝΟΣΟΚΟΜΕΙΟ! ΣΒΗΝΩ ΜΗΧΑΝΗ.")

            self.ambulance_publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = SwarmBrainNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()