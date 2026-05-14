import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import paho.mqtt.client as mqtt
import json

class SwarmBrainNode(Node):
    def __init__(self):
        super().__init__('swarm_brain_node')
        
        # stoxos nosokomeio
        self.target_x = 150.0
        self.target_y = 150.0
        self.get_logger().info(f'🏁 Stoxos sto Nosokomeio: ({self.target_x}, {self.target_y})')
        
        # epikoinwnia me asthenoforo
        self.ambulance_publisher = self.create_publisher(Twist, '/model/hero_ambulance/cmd_vel', 10)
        
        # psifiakos xartis gia empodia
        self.traffic_map = []
        
        # syndesh MQTT
        self.mqtt_client = mqtt.Client(client_id="Swarm_Brain")
        self.mqtt_client.on_message = self.on_mqtt_message
        try:
            self.mqtt_client.connect("127.0.0.1", 1883, 60)
            self.mqtt_client.subscribe("swarm/alerts")
            self.mqtt_client.loop_start()
            self.get_logger().info('🧠 O Egefalos syndethhke! Akouw ta Drones...')
        except Exception as e:
            self.get_logger().error(f'Apotyxia MQTT: {e}')

        # timer kathe 1 deuterolepto
        self.brain_timer = self.create_timer(1.0, self.think_and_drive)

    def on_mqtt_message(self, client, userdata, msg):
            # trexei otan to Drone vlepei kati
            raw_message = msg.payload.decode('utf-8')
            
            try:
                # prospathia gia JSON
                payload = json.loads(raw_message)
                self.get_logger().info(f"To Drone anefere: {payload.get('object', 'Agnwsto')}!")
                
                # edw mpainoun oi syntetagmenes
                self.traffic_map.append("empodio")
                
            except json.JSONDecodeError:
                # proeidopoihsh an den einai JSON
                self.get_logger().warn(f"Agnoisa akyro mhnyma (oxi JSON): {raw_message}")

    def think_and_drive(self):
        # o algorithmos
        msg = Twist()
        
        # -----------------------------------------------------------------
        # ALGORITHMOS DROMOLOGISIS (A* / Dijkstra)
        # -----------------------------------------------------------------
        # diavazei traffic_map, vriskei dromo, dinei entoles
        
        # proswrinos kwdikas: kanei to asthenoforo na phgainei eutheia
        msg.linear.x = 2.0 
        msg.angular.z = 0.0
        # -----------------------------------------------------------------
        
        # stelnei entolh
        self.ambulance_publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = SwarmBrainNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
