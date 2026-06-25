import json
import queue

import paho.mqtt.client as mqtt


DRONE_TO_LLM = "drone/to/llm"
LLM_TO_SIMUL = "llm/to/simul"


class MyMQTTClient:
    def __init__(self, broker_host="localhost", port=1883, client_id=None):
        self.broker = broker_host
        self.port = port
        self.client = mqtt.Client(client_id=client_id)
        self.msg_queue = queue.Queue()

    def connect_and_subscribe(self, topic):
        def on_connect(client, userdata, flags, rc):
            if rc == 0:
                client.subscribe(topic)
                print(f"[MQTT] Connected and subscribed to: {topic}")
            else:
                print(f"[MQTT] Connection failed with code: {rc}")

        def on_message(client, userdata, msg):
            try:
                payload = json.loads(msg.payload.decode())
                self.msg_queue.put(payload)
            except json.JSONDecodeError as exc:
                print(f"[MQTT] Ignored invalid JSON on {msg.topic}: {exc}")

        self.client.on_connect = on_connect
        self.client.on_message = on_message
        self.client.connect(self.broker, self.port, 60)
        self.client.loop_start()

    def connect_as_publisher(self):
        def on_connect(client, userdata, flags, rc):
            if rc == 0:
                print("[MQTT] Connected as publisher")
            else:
                print(f"[MQTT] Connection failed with code: {rc}")

        self.client.on_connect = on_connect
        self.client.connect(self.broker, self.port, 60)
        self.client.loop_start()

    def send_data(self, topic, data_dict):
        self.client.publish(topic, json.dumps(data_dict))

    def get_next_message(self):
        try:
            return self.msg_queue.get(block=False)
        except queue.Empty:
            return None

    def disconnect(self):
        self.client.loop_stop()
        self.client.disconnect()
