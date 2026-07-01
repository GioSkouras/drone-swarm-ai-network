import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


VANGUARD_OFFSET_METERS = 15.0
KP_POSITION = 0.8
KP_YAW = 1.4
MAX_SPEED = 5.0
MAX_ANGULAR_Z = 1.2


class Drone2VanguardNode(Node):
    def __init__(self):
        super().__init__("drone2_vanguard_node")

        self.cmd_pub = self.create_publisher(Twist,"/drone2/cmd_vel", 10)
        self.create_subscription(Odometry,"/odom",self.car_odom_callback, 10)
        self.create_subscription(Odometry,"/drone2/odom",self.drone_odom_callback, 10)

        self.car_x = 0.0
        self.car_y = 0.0
        self.car_yaw = 0.0
        self.car_ready = False

        self.drone_x = 0.0
        self.drone_y = 0.0
        self.drone_yaw= 0.0
        self.drone_ready = False
        self.last_wait_log_ns = 0
        self.last_heartbeat_ns = 0

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info("Drone2 Vanguard online: scouting 15m ahead.")

    def car_odom_callback(self,msg):
        self.car_x = msg.pose.pose.position.x
        self.car_y = msg.pose.pose.position.y
        self.car_yaw = self.quaternion_to_yaw(msg.pose.pose.orientation)
        self.car_ready = True

    def drone_odom_callback(self,msg):
        self.drone_x = msg.pose.pose.position.x
        self.drone_y = msg.pose.pose.position.y
        self.drone_yaw = self.quaternion_to_yaw(msg.pose.pose.orientation)
        self.drone_ready = True

    def quaternion_to_yaw(self,q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def clamp(self, value, low, high):
        return max(min(value, high), low)

    def log_wait_if_needed(self):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self.last_wait_log_ns < 2_000_000_000:#2 secs
            return

        missing = []
        if not self.car_ready:
            missing.append("/odom")
        if not self.drone_ready:
            missing.append("/drone2/odom")
        self.get_logger().warn(f"Waiting for odometry from: {', '.join(missing)}")
        self.last_wait_log_ns = now_ns

    def control_loop(self):
        cmd = Twist()
        if not self.car_ready or not self.drone_ready:
            self.log_wait_if_needed()
            self.cmd_pub.publish(cmd)
            return

        #scout mprosta apo to amaksi,idia poreia me offset
        target_x = self.car_x + VANGUARD_OFFSET_METERS * math.cos(self.car_yaw)
        target_y = self.car_y + VANGUARD_OFFSET_METERS * math.sin(self.car_yaw)
        self.log_heartbeat_if_needed(target_x, target_y)

        world_vx = KP_POSITION * (target_x - self.drone_x)
        world_vy = KP_POSITION * (target_y - self.drone_y)
        speed = math.hypot(world_vx, world_vy)
        if speed > MAX_SPEED:
            scale = MAX_SPEED / speed
            world_vx *= scale
            world_vy *= scale

        drone_cos = math.cos(self.drone_yaw)
        drone_sin = math.sin(self.drone_yaw)
        cmd.linear.x = world_vx * drone_cos + world_vy * drone_sin
        cmd.linear.y = -world_vx * drone_sin + world_vy * drone_cos
        cmd.angular.z = self.clamp(
            KP_YAW * self.normalize_angle(self.car_yaw - self.drone_yaw),
            -MAX_ANGULAR_Z,
            MAX_ANGULAR_Z,
        )
        self.cmd_pub.publish(cmd)

    def log_heartbeat_if_needed(self, target_x, target_y):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self.last_heartbeat_ns < 20_000_000_000:#20 secs
            return

        distance = math.hypot(target_x - self.drone_x, target_y - self.drone_y)
        self.get_logger().info(
            f"Drone2 scout active: target=({target_x:.1f}, {target_y:.1f}) "
            f"distance_error={distance:.1f}m"
        )
        self.last_heartbeat_ns = now_ns


def main(args=None):
    rclpy.init(args=args)
    node = Drone2VanguardNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
