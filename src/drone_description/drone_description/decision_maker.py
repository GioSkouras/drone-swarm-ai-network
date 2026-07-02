import time

from drone_description.mqtt_handler import DRONE_TO_LLM, LLM_TO_SIMUL, MyMQTTClient


DIRECTIONS = ["NORTH", "EAST", "SOUTH", "WEST"]

#maps each direction to its opposite, used to prevent U-turns
OPPOSITE_DIRECTION = {
    "NORTH": "SOUTH",
    "SOUTH": "NORTH",
    "EAST": "WEST",
    "WEST": "EAST",
}

#maps each direction to a route index used for intersection tracking
DIRECTION_TO_ROUTE_INDEX = {
    "EAST": 0,
    "NORTH": 1,
    "WEST": 2,
    "SOUTH": 3,
}

INITIAL_TRAVEL_DIRECTION = "EAST"

#minimum time the scan window must be open before a decision can be made
MIN_SCAN_SECONDS = 6.0

#maximum time allowed for a scan before forcing a decision or resetting
MAX_SCAN_SECONDS = 10.5

#after publishing a decision, ignore all incoming messages for this duration
# to avoid stacking commands during the turn execution
DECISION_COOLDOWN_SECONDS = 7.0

#a direction is considered BLOCKED only if it was reported as such at least this many times
# (guards against single spurious OBSTACLE_DETECTED messages)
MIN_BLOCKED_REPORTS = 1

#adirection is considered CLEAR and safe to choose only if it was seen at least this many times
#(guards against choosing a direction based on a single fleeting "no obstacle" frame)
MIN_CLEAR_REPORTS = 2


class DecisionMaker:
    def __init__(self):
        self.mqtt_client = MyMQTTClient()

        #the direction the vehicle is currently traveling
        self.current_travel_direction = INITIAL_TRAVEL_DIRECTION

        #tracks which intersection index we are at (derived from travel direction)
        self.current_intersection = 0

        #timestamp (monotonic) of when the current scan window opened
        self.scan_started_at = None

        #flag: True only after we detect actual drone rotation has started
        #prevents acting on stale messages received before the scan begins
        self.real_scan_active = False

        #timestamp of the last published decision (used for cooldown enforcement)
        self.last_decision_at = 0.0

        #set of directions seen at least once in the current scan window
        self.seen_directions = set()

        #how many times each direction was reported in the current scan window
        self.seen_counts = {direction: 0 for direction in DIRECTIONS}

        #how many times each direction was reported as OBSTACLE_DETECTED
        self.blocked_counts = {direction: 0 for direction in DIRECTIONS}

    def start(self):
        #subscribe to the topic where drones publish their sensor readings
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

        #no message available — check if we should decide based on timeout alone
        if message is None:
            self.maybe_publish_if_timed_out()
            return

        direction = message.get("direction")
        if direction not in DIRECTIONS:
            return

        now = time.monotonic()

        #enforce cooldown: ignore all messages right after a decision was published
        if now - self.last_decision_at < DECISION_COOLDOWN_SECONDS:
            return

        #open a new scan window on the first message received after cooldown
        if self.scan_started_at is None:
            self.scan_started_at = now
            self.seen_directions.clear()
            self.seen_counts = {direction: 0 for direction in DIRECTIONS}
            self.blocked_counts = {direction: 0 for direction in DIRECTIONS}

        previous_directions = set(self.seen_directions)

        #accumulate sensor data for this direction
        self.seen_directions.add(direction)
        self.seen_counts[direction] += 1
        if message.get("status") == "OBSTACLE_DETECTED":
            self.blocked_counts[direction] += 1

        #detect the start of actual drone rotation:
        #when we first see a second distinct direction, the drone has begun rotating.
        #reset the scan window timestamp to exclude pre-rotation noise.
        if (
            not self.real_scan_active
            and len(previous_directions) == 1
            and direction not in previous_directions
        ):
            self.scan_started_at = now
            self.real_scan_active = True
            print("[Decision] Real rotation detected; scan window reset.")

        elapsed = now - self.scan_started_at

        #all 4 directions seen and enough time has passed → publish with full data
        saw_full_compass = all(direction in self.seen_directions for direction in DIRECTIONS)
        if self.real_scan_active and saw_full_compass and elapsed >= MIN_SCAN_SECONDS:
            self.publish_decision()

        #at least 3 directions seen and scan has timed out → publish with partial data
        elif self.real_scan_active and len(self.seen_directions) >= 3 and elapsed >= MAX_SCAN_SECONDS:
            self.publish_decision()

        #not enough data and scan timed out → discard and wait for the next scan
        elif elapsed >= MAX_SCAN_SECONDS:
            self.reset_scan_window()

    def maybe_publish_if_timed_out(self):
        """
        Called when the message queue is empty.
        If the scan window has been open long enough and we have sufficient data,
        publish a decision even without a triggering message.
        """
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
        """Discard all accumulated scan data and wait for the next rotation."""
        self.scan_started_at = None
        self.real_scan_active = False
        self.seen_directions.clear()
        self.seen_counts = {direction: 0 for direction in DIRECTIONS}
        self.blocked_counts = {direction: 0 for direction in DIRECTIONS}

    def publish_decision(self):
        #the direction we came from is never a valid choice (no U-turns)
        came_from = OPPOSITE_DIRECTION[self.current_travel_direction]

        #a direction is blocked if it exceeded the minimum blocked report threshold
        blocked_directions = {
            direction for direction, count in self.blocked_counts.items()
            if count >= MIN_BLOCKED_REPORTS
        }

        #all directions not confirmed as blocked (includes came_from for logging purposes)
        sensor_clear_directions = [
            direction for direction in DIRECTIONS
            if direction not in blocked_directions
        ]

        #all directions except where we came from (U-turn prevention)
        valid_roads = [
            direction for direction in DIRECTIONS
            if direction != came_from
        ]

        #final candidates: not blocked, not a U-turn, and seen enough times to be trusted
        valid_options = [
            direction for direction in valid_roads
            if (
                direction not in blocked_directions
                and self.seen_counts[direction] >= MIN_CLEAR_REPORTS
            )
        ]

        #no safe direction found → publish HOLD and wait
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

        #nick the first valid option (priority follows DIRECTIONS list order)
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

        #update state to reflect the new travel direction and intersection
        self.current_travel_direction = chosen_direction
        self.current_intersection = DIRECTION_TO_ROUTE_INDEX[chosen_direction]
        self.reset_after_decision()

    def reset_after_decision(self):
        """Start the cooldown timer and clear all scan state."""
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