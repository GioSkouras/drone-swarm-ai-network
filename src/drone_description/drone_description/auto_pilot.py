import math
import time

import rclpy
from geometry_msgs.msg import Pose, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from drone_description.mqtt_handler import LLM_TO_SIMUL, MyMQTTClient

try:
    from ros_gz_interfaces.msg import Entity
    from ros_gz_interfaces.srv import SetEntityPose
except ImportError:
    Entity = None
    SetEntityPose = None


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

STOP_HOLD_SECONDS = 1.0
INTERSECTION_TRIGGER_DISTANCE = 18.0
SCAN_ANGULAR_SPEED = 0.75
SCAN_MIN_SECONDS = (2.0 * math.pi) / SCAN_ANGULAR_SPEED
SCAN_TIMEOUT_SECONDS = SCAN_MIN_SECONDS + 2.5
TURN_COMPLETE_TOLERANCE = math.radians(2.0)

DIRECTION_TO_ROUTE_INDEX = {
    "EAST": 0,
    "NORTH": 1,
    "WEST": 2,
    "SOUTH": 3,
}

ROUTE_DIRECTIONS = ["EAST", "NORTH", "WEST", "SOUTH"]
ROUTE_YAWS = [
    0.0,
    math.radians(90.0),
    math.radians(180.0),
    math.radians(-90.0),
]
ROUTE_CENTER_POINTS = [
    (0.0, -200.0),
    (200.0, 0.0),
    (0.0, 200.0),
    (-200.0, 0.0),
]
INTERSECTION_POINTS = [
    (215.0, -200.0),
    (200.0, 215.0),
    (-215.0, 200.0),
    (-200.0, -215.0),
]
ROUTE_CORNER_POINTS = [
    (200.0, -200.0),
    (200.0, 200.0),
    (-200.0, 200.0),
    (-200.0, -200.0),
]


class AutoPilotNode(Node):
    def __init__(self):
        super().__init__("auto_pilot_node")

        self.car_pub = self.create_publisher(Twist, "/hero_car/cmd_vel", 10)
        self.drone_pub = self.create_publisher(Twist, "/drone1/cmd_vel", 10)

        self.create_subscription(Odometry, "/odom", self.car_odom_callback, 10)
        self.create_subscription(Odometry, "/drone1/odom", self.drone_odom_callback, 10)

        self.pose_client = None
        if SetEntityPose is not None:
            self.pose_client = self.create_client(
                SetEntityPose,
                "/world/drone_world/set_pose",
            )
        else:
            self.get_logger().warn(
                "ros_gz_interfaces is unavailable; Gazebo set_pose resync is disabled."
            )

        self.car_x = 0.0
        self.car_y = 0.0
        self.car_yaw = 0.0
        self.car_ready = False
        self.car_linear_x = 0.0
        self.car_linear_y = 0.0
        self.car_angular_z = 0.0

        self.drone_x = 0.0
        self.drone_y = 0.0
        self.drone_z = 5.0
        self.drone_yaw = 0.0
        self.drone_ready = False

        self.state = "DRIVE"
        self.route_index = 0
        self.target_route_index = 0
        self.target_yaw = 0.0
        self.pending_turn_direction = None
        self.scan_corner_x = ROUTE_CORNER_POINTS[0][0]
        self.scan_corner_y = ROUTE_CORNER_POINTS[0][1]

        self.stop_started_at = None
        self.scan_started_at = None
        self.scan_start_yaw = 0.0
        self.scan_last_yaw = 0.0
        self.scan_accumulated_yaw = 0.0
        self.last_odom_wait_log_ns = 0
        self.mqtt_client = MyMQTTClient()
        self.mqtt_client.connect_and_subscribe(LLM_TO_SIMUL)

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info("Execution node ready: kinematics + Gazebo physics only.")

    def car_odom_callback(self, msg):
        self.car_x = msg.pose.pose.position.x
        self.car_y = msg.pose.pose.position.y
        self.car_yaw = self.quaternion_to_yaw(msg.pose.pose.orientation)
        self.car_linear_x = msg.twist.twist.linear.x
        self.car_linear_y = msg.twist.twist.linear.y
        self.car_angular_z = msg.twist.twist.angular.z
        self.car_ready = True

    def drone_odom_callback(self, msg):
        self.drone_x = msg.pose.pose.position.x
        self.drone_y = msg.pose.pose.position.y
        self.drone_z = msg.pose.pose.position.z
        self.drone_yaw = self.quaternion_to_yaw(msg.pose.pose.orientation)
        self.drone_ready = True

    def quaternion_to_yaw(self, q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def yaw_to_quaternion(self, yaw):
        pose = Pose()
        pose.orientation.z = math.sin(yaw / 2.0)
        pose.orientation.w = math.cos(yaw / 2.0)
        return pose.orientation

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def clamp(self, value, low, high):
        return max(min(value, high), low)

    def clamp_vector(self, x, y, max_length):
        length = math.hypot(x, y)
        if length <= max_length or length == 0.0:
            return x, y

        scale = max_length / length
        return x * scale, y * scale

    def route_yaw(self, index=None):
        if index is None:
            index = self.route_index
        return ROUTE_YAWS[index % len(ROUTE_YAWS)]

    def route_direction(self, index=None):
        if index is None:
            index = self.route_index
        return ROUTE_DIRECTIONS[index % len(ROUTE_DIRECTIONS)]

    def log_odom_wait_if_needed(self):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self.last_odom_wait_log_ns < 2_000_000_000:
            return

        missing = []
        if not self.car_ready:
            missing.append("/odom")
        if not self.drone_ready:
            missing.append("/drone1/odom")

        self.get_logger().warn(f"Waiting for odometry from: {', '.join(missing)}")
        self.last_odom_wait_log_ns = now_ns

    def compute_lane_centered_car_command(self, speed):
        if not self.car_ready:
            self.log_odom_wait_if_needed()
            return Twist()

        base_yaw = self.route_yaw()
        center_x, center_y = ROUTE_CENTER_POINTS[self.route_index]
        offset_x = self.car_x - center_x
        offset_y = self.car_y - center_y
        cross_track_error = -offset_x * math.sin(base_yaw) + offset_y * math.cos(base_yaw)

        lane_heading = self.clamp(
            -CAR_LANE_KP * cross_track_error,
            -CAR_MAX_LANE_HEADING,
            CAR_MAX_LANE_HEADING,
        )
        desired_yaw = self.normalize_angle(base_yaw + lane_heading)
        angle_diff = self.normalize_angle(desired_yaw - self.car_yaw)

        cmd = Twist()
        cmd.linear.x = speed
        cmd.angular.z = self.clamp(
            CAR_HEADING_KP * angle_diff,
            -CAR_MAX_STEER,
            CAR_MAX_STEER,
        )
        return cmd

    def compute_drone_command(self, leader_twist=None):
        if not self.car_ready or not self.drone_ready:
            self.log_odom_wait_if_needed()
            return Twist()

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

        dx = self.car_x - self.drone_x
        dy = self.car_y - self.drone_y
        along_error = dx * car_cos + dy * car_sin
        cross_error = -dx * car_sin + dy * car_cos

        along_correction = self.clamp(
            DRONE_KP_ALONG * along_error,
            -DRONE_MAX_ALONG_CORRECTION,
            DRONE_MAX_ALONG_CORRECTION,
        )
        cross_correction = self.clamp(
            DRONE_KP_CROSS * cross_error,
            -DRONE_MAX_CROSS_CORRECTION,
            DRONE_MAX_CROSS_CORRECTION,
        )

        desired_car_frame_x = leader_linear_x + along_correction
        desired_car_frame_y = leader_linear_y + cross_correction
        desired_world_x = desired_car_frame_x * car_cos - desired_car_frame_y * car_sin
        desired_world_y = desired_car_frame_x * car_sin + desired_car_frame_y * car_cos
        desired_world_x, desired_world_y = self.clamp_vector(
            desired_world_x,
            desired_world_y,
            DRONE_MAX_SPEED,
        )

        drone_cos = math.cos(self.drone_yaw)
        drone_sin = math.sin(self.drone_yaw)

        cmd = Twist()
        cmd.linear.x = desired_world_x * drone_cos + desired_world_y * drone_sin
        cmd.linear.y = -desired_world_x * drone_sin + desired_world_y * drone_cos
        cmd.angular.z = self.clamp(
            leader_angular_z + DRONE_KP_YAW * self.normalize_angle(self.car_yaw - self.drone_yaw),
            -DRONE_MAX_ANG_Z,
            DRONE_MAX_ANG_Z,
        )
        return cmd

    def compute_scan_drone_command(self):
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.linear.y = 0.0
        cmd.linear.z = 0.0
        # mono spin, katholou drift sto scan
        cmd.angular.z = SCAN_ANGULAR_SPEED
        return cmd

    def distance_to_intersection(self):
        target_x, target_y = INTERSECTION_POINTS[self.route_index]
        return math.hypot(self.car_x - target_x, self.car_y - target_y)

    def enter_stop_state(self):
        self.state = "STOP"
        self.stop_started_at = time.monotonic()
        self.scan_corner_x, self.scan_corner_y = ROUTE_CORNER_POINTS[self.route_index]
        self.get_logger().warn("Intersection reached: STATE 1 STOP.")

    def enter_scan_state(self):
        self.state = "360_SCAN"
        self.scan_started_at = time.monotonic()
        self.scan_start_yaw = self.drone_yaw
        self.scan_last_yaw = self.drone_yaw
        self.scan_accumulated_yaw = 0.0
        self.pending_turn_direction = None
        self.get_logger().warn("STATE 2 360_SCAN: drone rotating in place.")

    def update_scan_progress(self):
        delta = self.normalize_angle(self.drone_yaw - self.scan_last_yaw)
        if delta > 0.0:
            self.scan_accumulated_yaw += delta
        self.scan_last_yaw = self.drone_yaw

    def enter_turn_state(self, direction):
        self.target_route_index = DIRECTION_TO_ROUTE_INDEX[direction]
        self.target_yaw = self.route_yaw(self.target_route_index)
        self.pending_turn_direction = None
        self.state = "TURN_RESYNC"
        self.get_logger().warn(f"STATE 4 TURN & RESYNC: turning {direction}.")

    def snap_to_lane_center(self):
        if self.pose_client is None or not self.pose_client.service_is_ready():
            self.get_logger().warn("set_pose service is not ready; skipping snap resync.")
            return

        target_yaw = self.route_yaw(self.target_route_index)

        # meta th strofh to fernei sto kentro ths kainourias lanas
        if self.route_direction(self.target_route_index) in ("EAST", "WEST"):
            snap_x = self.car_x
            snap_y = self.scan_corner_y
        else:
            snap_x = self.scan_corner_x
            snap_y = self.car_y

        self.call_set_pose("hero_car", snap_x, snap_y, 0.5, target_yaw)
        self.call_set_pose("drone1", snap_x, snap_y, max(self.drone_z, 5.0), target_yaw)
        self.get_logger().info("Gazebo set_pose resync requested for car and drone.")

    def call_set_pose(self, name, x, y, z, yaw):
        request = SetEntityPose.Request()
        request.entity.name = name
        request.entity.type = Entity.MODEL
        request.pose.position.x = float(x)
        request.pose.position.y = float(y)
        request.pose.position.z = float(z)
        request.pose.orientation = self.yaw_to_quaternion(yaw)
        future = self.pose_client.call_async(request)
        future.add_done_callback(
            lambda done: self.log_set_pose_result(name, done)
        )

    def log_set_pose_result(self, name, future):
        try:
            response = future.result()
            if not response.success:
                message = getattr(response, "status_message", "no status message")
                self.get_logger().warn(f"set_pose failed for {name}: {message}")
        except Exception as exc:
            self.get_logger().warn(f"set_pose call failed for {name}: {exc}")

    def poll_decision_messages(self):
        while True:
            message = self.mqtt_client.get_next_message()
            if message is None:
                return

            action = message.get("action")
            if action == "HOLD" and self.state in ("360_SCAN", "WAIT_DECISION"):
                self.get_logger().warn(
                    "Decision HOLD received at intersection %s: %s | blocked=%s "
                    "blocked_counts=%s seen_counts=%s"
                    % (
                        message.get("intersection"),
                        message.get("reason"),
                        message.get("blocked"),
                        message.get("blocked_counts"),
                        message.get("seen_counts"),
                    )
                )
                self.enter_scan_state()
                continue

            if action != "TURN":
                continue

            decision_intersection = message.get("intersection")
            if (
                decision_intersection is not None
                and decision_intersection != self.route_index
            ):
                self.get_logger().warn(
                    f"Ignoring stale decision for intersection {decision_intersection}; "
                    f"currently at {self.route_index}."
                )
                continue

            direction = message.get("direction")
            if direction not in DIRECTION_TO_ROUTE_INDEX:
                self.get_logger().warn(f"Ignoring invalid turn direction: {direction}")
                continue

            if self.state in ("360_SCAN", "WAIT_DECISION"):
                self.pending_turn_direction = direction
                self.get_logger().info(
                    "Decision received from Koubas: TURN %s | clear=%s "
                    "sensor_clear=%s valid_roads=%s blocked=%s "
                    "blocked_counts=%s seen_counts=%s ignored=%s"
                    % (
                        direction,
                        message.get("clear"),
                        message.get("sensor_clear"),
                        message.get("valid_roads"),
                        message.get("blocked"),
                        message.get("blocked_counts"),
                        message.get("seen_counts"),
                        message.get("ignored"),
                    )
                )

    def control_loop(self):
        car_twist = Twist()
        drone_twist = Twist()
        self.poll_decision_messages()

        if not self.car_ready or not self.drone_ready:
            self.log_odom_wait_if_needed()
            self.car_pub.publish(car_twist)
            self.drone_pub.publish(drone_twist)
            return

        if self.state == "DRIVE":
            if self.distance_to_intersection() <= INTERSECTION_TRIGGER_DISTANCE:
                self.enter_stop_state()
            else:
                car_twist = self.compute_lane_centered_car_command(CAR_CRUISE_SPEED)
                drone_twist = self.compute_drone_command(car_twist)

        elif self.state == "STOP":
            if time.monotonic() - self.stop_started_at >= STOP_HOLD_SECONDS:
                self.enter_scan_state()

        elif self.state == "360_SCAN":
            self.update_scan_progress()
            drone_twist = self.compute_scan_drone_command()
            elapsed = time.monotonic() - self.scan_started_at
            completed_by_yaw = self.scan_accumulated_yaw >= (2.0 * math.pi)
            completed_by_time = elapsed >= SCAN_MIN_SECONDS
            timed_out = elapsed >= SCAN_TIMEOUT_SECONDS

            if (completed_by_yaw and completed_by_time) or timed_out:
                drone_twist = Twist()
                if self.pending_turn_direction is not None:
                    self.enter_turn_state(self.pending_turn_direction)
                else:
                    self.state = "WAIT_DECISION"
                    self.get_logger().warn("Scan complete; waiting for llm/to/simul decision.")

        elif self.state == "WAIT_DECISION":
            if self.pending_turn_direction is not None:
                self.enter_turn_state(self.pending_turn_direction)

        elif self.state == "TURN_RESYNC":
            angle_diff = self.normalize_angle(self.target_yaw - self.car_yaw)
            if abs(angle_diff) < TURN_COMPLETE_TOLERANCE:
                car_twist = Twist()
                drone_twist = self.compute_drone_command(car_twist)
                self.snap_to_lane_center()
                self.route_index = self.target_route_index
                self.state = "DRIVE"
                self.get_logger().info("Turn complete; drone heading resynced to car.")
            else:
                car_twist.linear.x = CAR_TURN_SPEED
                car_twist.angular.z = CAR_TURN_RATE if angle_diff > 0.0 else -CAR_TURN_RATE
                drone_twist = self.compute_drone_command(car_twist)

        self.car_pub.publish(car_twist)
        self.drone_pub.publish(drone_twist)


def main(args=None):
    rclpy.init(args=args)
    node = AutoPilotNode()
    try:
        rclpy.spin(node)
    finally:
        node.mqtt_client.disconnect()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
