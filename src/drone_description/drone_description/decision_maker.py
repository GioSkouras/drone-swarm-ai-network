import time

from drone_description.mqtt_handler import DRONE_TO_LLM, LLM_TO_SIMUL, MyMQTTClient


DIRECTIONS = ["NORTH", "EAST", "SOUTH", "WEST"]
OPPOSITE_DIRECTION = {
    "NORTH": "SOUTH",
    "SOUTH": "NORTH",
    "EAST": "WEST",
    "WEST": "EAST",
}

INITIAL_TRAVEL_DIRECTION = "EAST"
MIN_SCAN_SECONDS = 6.0
MAX_SCAN_SECONDS = 10.5
DECISION_COOLDOWN_SECONDS = 7.0


class DecisionMaker:
    def __init__(self):
        self.mqtt_client = MyMQTTClient(client_id="Decision_Maker")
        self.current_travel_direction = INITIAL_TRAVEL_DIRECTION
        self.scan_started_at = None
        self.last_decision_at = 0.0
        self.seen_directions = set()
        self.blocked_directions = set()

    def start(self):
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
            self.blocked_directions.clear()
            print("[Decision] New scan window opened.")

        self.seen_directions.add(direction)
        if message.get("status") == "OBSTACLE_DETECTED":
            self.blocked_directions.add(direction)

        elapsed = now - self.scan_started_at
        saw_full_compass = all(direction in self.seen_directions for direction in DIRECTIONS)
        if saw_full_compass and elapsed >= MIN_SCAN_SECONDS:
            self.publish_decision()
        elif len(self.seen_directions) >= 3 and elapsed >= MAX_SCAN_SECONDS:
            self.publish_decision()
        elif len(self.seen_directions) < 3 and elapsed >= MAX_SCAN_SECONDS:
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
        self.seen_directions.clear()
        self.blocked_directions.clear()

    def publish_decision(self):
        came_from = OPPOSITE_DIRECTION[self.current_travel_direction]
        clear_directions = [
            direction for direction in DIRECTIONS
            if direction not in self.blocked_directions
        ]
        valid_options = [
            direction for direction in clear_directions
            if direction != came_from
        ]

        if valid_options:
            chosen_direction = valid_options[0]
        else:
            chosen_direction = self.current_travel_direction

        payload = {
            "sender": "Decision_Maker",
            "action": "TURN",
            "direction": chosen_direction,
            "blocked": sorted(self.blocked_directions),
            "clear": clear_directions,
            "ignored": came_from,
            "timestamp": time.time(),
        }
        self.mqtt_client.send_data(LLM_TO_SIMUL, payload)
        print(f"[Decision] Published to {LLM_TO_SIMUL}: {payload}")

        self.current_travel_direction = chosen_direction
        self.last_decision_at = time.monotonic()
        self.scan_started_at = None
        self.seen_directions.clear()
        self.blocked_directions.clear()


def main():
    DecisionMaker().start()


if __name__ == "__main__":
    main()
