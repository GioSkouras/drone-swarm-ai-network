import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import paho.mqtt.client as mqtt
import json
import threading
import math

# Leader-follower controller tuning.
# All linear values are m/s or m/s per meter. Angular values are rad/s.
DRONE_KP_ALONG = 0.55
DRONE_KP_CROSS = 0.85
DRONE_MAX_ALONG_CORRECTION = 1.4
DRONE_MAX_CROSS_CORRECTION = 2.2
DRONE_MAX_SPEED = 5.0
DRONE_KP_YAW = 1.2
DRONE_MAX_ANG_Z = 1.2

CAR_CRUISE_SPEED = 3.8
CAR_TURN_SPEED = 1.25
CAR_TURN_RATE = 0.9
CAR_HEADING_KP = 2.8
CAR_MAX_STEER = 0.55
CAR_LANE_KP = 0.018
CAR_MAX_LANE_HEADING = math.radians(12.0)

# Σημεία "εμποδίων" για τις στροφές
OBSTACLE_MAP = [
    (215.0, -200.0),   # East
    (200.0, 215.0),    # North
    (-215.0, 200.0),   # West
    (-200.0, -215.0)   # South
]

ROUTE_YAWS = [
    0.0,
    math.radians(90.0),
    math.radians(180.0),
    math.radians(-90.0)
]

ROUTE_CENTER_POINTS = [
    (0.0, -200.0),   # East road centerline
    (200.0, 0.0),    # North road centerline
    (0.0, 200.0),    # West road centerline
    (-200.0, 0.0)    # South road centerline
]

class AutoPilotNode(Node):
    def __init__(self):
        super().__init__('auto_pilot_node')

        # Publishers
        self.car_pub = self.create_publisher(Twist, '/hero_car/cmd_vel', 10)
        self.drone_pub = self.create_publisher(Twist, '/drone1/cmd_vel', 10)

        # Subscribers
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.car_odom_callback, 10)
        self.drone_odom_sub = self.create_subscription(
            Odometry,
            '/drone1/odom',
            self.drone_odom_callback,
            10
        )

        # Κατάσταση αυτοκινήτου
        self.car_x = 0.0
        self.car_y = 0.0
        self.car_yaw = 0.0
        self.car_ready = False
        self.car_linear_x = 0.0
        self.car_linear_y = 0.0
        self.car_angular_z = 0.0
        self.last_odom_wait_log_ns = 0

        # Κατάσταση drone
        self.drone_x = 0.0
        self.drone_y = 0.0
        self.drone_yaw = 0.0
        self.drone_ready = False

        # Αυτόνομη πλοήγηση
        self.state = "DRIVE_FORWARD"
        self.wp_index = 0
        self.target_yaw = 0.0

        # Timer ελέγχου (10 Hz)
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info('✅ Ο AI Πιλότος (Decoupled Follower) ξεκίνησε!')

    # ---------- Callbacks ----------
    def car_odom_callback(self, msg):
        self.car_x = msg.pose.pose.position.x
        self.car_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.car_yaw = math.atan2(siny_cosp, cosy_cosp)

        # Πραγματική ταχύτητα αυτοκινήτου (για feedforward)
        self.car_linear_x = msg.twist.twist.linear.x
        self.car_linear_y = msg.twist.twist.linear.y
        self.car_angular_z = msg.twist.twist.angular.z
        self.car_ready = True

    def drone_odom_callback(self, msg):
        self.drone_x = msg.pose.pose.position.x
        self.drone_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.drone_yaw = math.atan2(siny_cosp, cosy_cosp)
        self.drone_ready = True

    # ---------- Βοηθητικές ----------
    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def trigger_approach(self):
        if self.state == "DRIVE_FORWARD":
            self.state = "APPROACHING_OBSTACLE"

    def clamp(self, value, low, high):
        return max(min(value, high), low)

    def clamp_vector(self, x, y, max_length):
        length = math.hypot(x, y)
        if length <= max_length or length == 0.0:
            return x, y

        scale = max_length / length
        return x * scale, y * scale

    def log_odom_wait_if_needed(self):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self.last_odom_wait_log_ns < 2_000_000_000:
            return

        missing = []
        if not self.car_ready:
            missing.append('/odom')
        if not self.drone_ready:
            missing.append('/drone1/odom')

        self.get_logger().warn(
            f"Περιμένω odometry από: {', '.join(missing)}"
        )
        self.last_odom_wait_log_ns = now_ns

    def route_yaw(self, index=None):
        if index is None:
            index = self.wp_index

        return ROUTE_YAWS[index % len(ROUTE_YAWS)]

    def compute_lane_centered_car_command(self, speed):
        if not self.car_ready:
            self.log_odom_wait_if_needed()
            return Twist()

        base_yaw = self.route_yaw()
        center_x, center_y = ROUTE_CENTER_POINTS[self.wp_index]

        offset_x = self.car_x - center_x
        offset_y = self.car_y - center_y
        cross_track_error = (
            -offset_x * math.sin(base_yaw) +
            offset_y * math.cos(base_yaw)
        )

        lane_heading = self.clamp(
            -CAR_LANE_KP * cross_track_error,
            -CAR_MAX_LANE_HEADING,
            CAR_MAX_LANE_HEADING
        )
        desired_yaw = self.normalize_angle(base_yaw + lane_heading)
        angle_diff = self.normalize_angle(desired_yaw - self.car_yaw)

        cmd = Twist()
        cmd.linear.x = speed
        cmd.angular.z = self.clamp(
            CAR_HEADING_KP * angle_diff,
            -CAR_MAX_STEER,
            CAR_MAX_STEER
        )
        return cmd

    # ---------- Ο καρδιά του Leader-Follower ----------
    def compute_drone_command(self, leader_twist=None):
        """
        Υπολογίζει το Twist για το drone ώστε να παραμένει ακριβώς
        πάνω από το αυτοκίνητο, χρησιμοποιώντας ολόνομη διόρθωση.

        Δεν στρέφουμε τη μούρη προς το αυτοκίνητο με atan2(dx, dy).
        Αυτό είναι που δημιουργεί flip 180 μοιρών όταν το drone περάσει
        ελάχιστα μπροστά. Το yaw ακολουθεί μόνο το yaw του leader, ενώ
        το lateral error διορθώνεται με strafing στο linear.y.
        """
        if not self.car_ready or not self.drone_ready:
            self.log_odom_wait_if_needed()
            return Twist()  # περιμένουμε πρώτο μήνυμα odometry

        if leader_twist is None:
            leader_linear_x = self.car_linear_x
            leader_linear_y = self.car_linear_y
            leader_angular_z = self.car_angular_z
        else:
            leader_linear_x = leader_twist.linear.x
            leader_linear_y = leader_twist.linear.y
            leader_angular_z = leader_twist.angular.z

        car_cos = math.cos(self.car_yaw)
        car_sin = math.sin(self.car_yaw)

        # Σφάλμα θέσης στο παγκόσμιο πλαίσιο
        dx = self.car_x - self.drone_x
        dy = self.car_y - self.drone_y

        # Μετασχηματισμός στο τοπικό σύστημα του αυτοκινήτου.
        # along: κατά μήκος της πορείας του αυτοκινήτου
        # cross: κάθετα (θετικό αριστερά)
        along_error = dx * car_cos + dy * car_sin
        cross_error = -dx * car_sin + dy * car_cos

        along_correction = self.clamp(
            DRONE_KP_ALONG * along_error,
            -DRONE_MAX_ALONG_CORRECTION,
            DRONE_MAX_ALONG_CORRECTION
        )
        cross_correction = self.clamp(
            DRONE_KP_CROSS * cross_error,
            -DRONE_MAX_CROSS_CORRECTION,
            DRONE_MAX_CROSS_CORRECTION
        )

        # Feedforward και P correction στο frame του αυτοκινήτου.
        desired_car_frame_x = leader_linear_x + along_correction
        desired_car_frame_y = leader_linear_y + cross_correction

        # Μετατροπή της επιθυμητής ταχύτητας σε world frame.
        desired_world_x = desired_car_frame_x * car_cos - desired_car_frame_y * car_sin
        desired_world_y = desired_car_frame_x * car_sin + desired_car_frame_y * car_cos
        desired_world_x, desired_world_y = self.clamp_vector(
            desired_world_x,
            desired_world_y,
            DRONE_MAX_SPEED
        )

        # Το VelocityControl εφαρμόζει /cmd_vel στο body frame του μοντέλου.
        # Γυρίζουμε λοιπόν το world velocity στο frame του drone.
        drone_cos = math.cos(self.drone_yaw)
        drone_sin = math.sin(self.drone_yaw)
        desired_x = desired_world_x * drone_cos + desired_world_y * drone_sin
        desired_y = -desired_world_x * drone_sin + desired_world_y * drone_cos

        # Το yaw ακολουθεί τον leader, χωρίς bearing-to-target atan2.
        yaw_error = self.normalize_angle(self.car_yaw - self.drone_yaw)
        desired_ang = leader_angular_z + DRONE_KP_YAW * yaw_error
        desired_ang = self.clamp(desired_ang, -DRONE_MAX_ANG_Z, DRONE_MAX_ANG_Z)

        # Κατασκευή μηνύματος
        cmd = Twist()
        cmd.linear.x = desired_x
        cmd.linear.y = desired_y
        cmd.linear.z = 0.0
        cmd.angular.x = 0.0
        cmd.angular.y = 0.0
        cmd.angular.z = desired_ang
        return cmd

    # ---------- Βασικός βρόχος ----------
    def control_loop(self):
        # Εντολές αυτοκινήτου (ίδια λογική πλοήγησης)
        car_twist = Twist()
        drone_twist = Twist()

        if self.state == "DRIVE_FORWARD":
            car_twist = self.compute_lane_centered_car_command(
                CAR_CRUISE_SPEED
            )

            # To drone ακολουθεί ολόνομα
            drone_twist = self.compute_drone_command(car_twist)

        elif self.state == "APPROACHING_OBSTACLE":
            target_x, target_y = OBSTACLE_MAP[self.wp_index]
            dist = math.sqrt((self.car_x - target_x)**2 + (self.car_y - target_y)**2)

            if dist <= 18.0:
                self.get_logger().warn(f"🚦 Απόσταση {dist:.1f}m. Στρίβω!")
                next_route_index = (self.wp_index + 1) % len(ROUTE_YAWS)
                self.target_yaw = self.route_yaw(next_route_index)
                self.state = "TURNING"
            else:
                car_twist = self.compute_lane_centered_car_command(
                    CAR_CRUISE_SPEED
                )

            drone_twist = self.compute_drone_command(car_twist)

        elif self.state == "TURNING":
            angle_diff = self.normalize_angle(self.target_yaw - self.car_yaw)

            if abs(angle_diff) < math.radians(2.0):
                # Στροφή ολοκληρώθηκε – προχωράμε χωρίς snap
                car_twist.linear.x = 0.0
                car_twist.angular.z = 0.0
                # Σταθεροποίηση πάνω από το σταματημένο αμάξι.
                drone_twist = self.compute_drone_command(car_twist)

                self.get_logger().info(
                    "✅ Στροφή ολοκληρώθηκε. Το drone αναλαμβάνει φυσικά."
                )
                self.wp_index = (self.wp_index + 1) % 4
                self.state = "DRIVE_FORWARD"
            else:
                turn_speed = CAR_TURN_RATE if angle_diff > 0 else -CAR_TURN_RATE
                car_twist.linear.x = CAR_TURN_SPEED
                car_twist.angular.z = turn_speed
                drone_twist = self.compute_drone_command(car_twist)

        # Δημοσίευση
        self.car_pub.publish(car_twist)
        self.drone_pub.publish(drone_twist)


# ---------- MQTT worker (αμετάβλητο) ----------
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
