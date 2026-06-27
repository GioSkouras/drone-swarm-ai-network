import time

from drone_description.mqtt_handler import DRONE_TO_LLM, LLM_TO_SIMUL, MyMQTTClient


DIRECTIONS = ["NORTH", "EAST", "SOUTH", "WEST"]
OPPOSITE_DIRECTION = {
    "NORTH": "SOUTH",
    "SOUTH": "NORTH",
    "EAST": "WEST",
    "WEST": "EAST",
}

DIRECTION_TO_ROUTE_INDEX = {
    "EAST": 0,
    "NORTH": 1,
    "WEST": 2,
    "SOUTH": 3,
}

INITIAL_TRAVEL_DIRECTION = "EAST"
MIN_SCAN_SECONDS = 6.0
MAX_SCAN_SECONDS = 10.5
DECISION_COOLDOWN_SECONDS = 7.0
MIN_BLOCKED_REPORTS = 1
MIN_CLEAR_REPORTS = 2


class DecisionMaker:
    def __init__(self):
        self.mqtt_client = MyMQTTClient()
        self.current_travel_direction = INITIAL_TRAVEL_DIRECTION
        self.current_intersection = 0
        self.scan_started_at = None
        self.real_scan_active = False
        self.last_decision_at = 0.0
        self.seen_directions = set()
        self.seen_counts = {direction: 0 for direction in DIRECTIONS}
        self.blocked_counts = {direction: 0 for direction in DIRECTIONS}

    def start(self):
        # edw akouei mono apo ta drone, kai meta stelnei entoli sto sim
        self.mqtt_client.connect_and_subscribe(DRONE_TO_LLM)
        print("[Decision] Koubas online: Perception -> Decision -> Execution.")

        try:
            while True:
                self.process_next_message()
                time.sleep(0.02)
        except KeyboardInterrupt:
            print("[Decision] Shutting down.")
        finally:
            self.mqtt_client.disconnect()

    def process_next_message(self):
        message = self.mqtt_client.get_next_message()
        if message is None:
            self.maybe_publish_if_timed_out()
            return

        direction = message.get("direction")
        if direction not in DIRECTIONS:
            return

        now = time.monotonic()
        if now - self.last_decision_at < DECISION_COOLDOWN_SECONDS:
            return

        if self.scan_started_at is None:
            self.scan_started_at = now
            self.seen_directions.clear()
            self.seen_counts = {direction: 0 for direction in DIRECTIONS}
            self.blocked_counts = {direction: 0 for direction in DIRECTIONS}

        previous_directions = set(self.seen_directions)
        self.seen_directions.add(direction)
        self.seen_counts[direction] += 1
        if message.get("status") == "OBSTACLE_DETECTED":
            self.blocked_counts[direction] += 1

        if (
            not self.real_scan_active
            and len(previous_directions) == 1
            and direction not in previous_directions
        ):
            self.scan_started_at = now
            self.real_scan_active = True
            print("[Decision] Real rotation detected; scan window reset.")

        elapsed = now - self.scan_started_at
        saw_full_compass = all(direction in self.seen_directions for direction in DIRECTIONS)
        if self.real_scan_active and saw_full_compass and elapsed >= MIN_SCAN_SECONDS:
            self.publish_decision()
        elif self.real_scan_active and len(self.seen_directions) >= 3 and elapsed >= MAX_SCAN_SECONDS:
            self.publish_decision()
        elif elapsed >= MAX_SCAN_SECONDS:
            self.reset_scan_window()

    def maybe_publish_if_timed_out(self):
        if self.scan_started_at is None:
            return

        now = time.monotonic()
        if now - self.last_decision_at < DECISION_COOLDOWN_SECONDS:
            return

        enough_rotation_to_be_a_scan = len(self.seen_directions) >= 3
        if enough_rotation_to_be_a_scan and now - self.scan_started_at >= MAX_SCAN_SECONDS:
            self.publish_decision()
        elif not enough_rotation_to_be_a_scan and now - self.scan_started_at >= MAX_SCAN_SECONDS:
            self.reset_scan_window()

    def reset_scan_window(self):
        self.scan_started_at = None
        self.real_scan_active = False
        self.seen_directions.clear()
        self.seen_counts = {direction: 0 for direction in DIRECTIONS}
        self.blocked_counts = {direction: 0 for direction in DIRECTIONS}

    def publish_decision(self):
        came_from = OPPOSITE_DIRECTION[self.current_travel_direction]
        blocked_directions = {
            direction for direction, count in self.blocked_counts.items()
            if count >= MIN_BLOCKED_REPORTS
        }
        sensor_clear_directions = [
            direction for direction in DIRECTIONS
            if direction not in blocked_directions
        ]
        valid_roads = [
            direction for direction in DIRECTIONS
            if direction != came_from
        ]
        # oxi u-turn sto dromo apo opou hrthe to amaksi
        valid_options = [
            direction for direction in valid_roads
            if (
                direction not in blocked_directions
                and self.seen_counts[direction] >= MIN_CLEAR_REPORTS
            )
        ]

        if not valid_options:
            payload = {
                "sender": "Decision_Maker",
                "action": "HOLD",
                "reason": "NO_SAFE_ROAD",
                "blocked": sorted(blocked_directions),
                "blocked_counts": dict(self.blocked_counts),
                "seen_counts": dict(self.seen_counts),
                "sensor_clear": sensor_clear_directions,
                "valid_roads": valid_roads,
                "ignored": came_from,
                "intersection": self.current_intersection,
                "timestamp": time.time(),
            }
            self.mqtt_client.send_data(LLM_TO_SIMUL, payload)
            print(f"[Decision] Published to {LLM_TO_SIMUL}: {payload}")
            self.reset_after_decision()
            return

        chosen_direction = valid_options[0]

        payload = {
            "sender": "Decision_Maker",
            "action": "TURN",
            "direction": chosen_direction,
            "blocked": sorted(blocked_directions),
            "blocked_counts": dict(self.blocked_counts),
            "seen_counts": dict(self.seen_counts),
            "clear": valid_options,
            "sensor_clear": sensor_clear_directions,
            "valid_roads": valid_roads,
            "ignored": came_from,
            "intersection": self.current_intersection,
            "timestamp": time.time(),
        }
        self.mqtt_client.send_data(LLM_TO_SIMUL, payload)
        print(f"[Decision] Published to {LLM_TO_SIMUL}: {payload}")

        self.current_travel_direction = chosen_direction
        self.current_intersection = DIRECTION_TO_ROUTE_INDEX[chosen_direction]
        self.reset_after_decision()

    def reset_after_decision(self):
        self.last_decision_at = time.monotonic()
        self.scan_started_at = None
        self.real_scan_active = False
        self.seen_directions.clear()
        self.seen_counts = {direction: 0 for direction in DIRECTIONS}
        self.blocked_counts = {direction: 0 for direction in DIRECTIONS}


def main():
    DecisionMaker().start()


if __name__ == "__main__":
    main()
