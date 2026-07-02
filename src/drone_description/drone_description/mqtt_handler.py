import json
import queue

import paho.mqtt.client as mqtt

# Ready Path gia ta TOPICS
DRONE_TO_LLM = "drone/to/llm"  # Usefull for Skouras-Koubas
LLM_TO_SIMUL = "llm/to/simul"  # Usefull for Koubas-Baios

# Kante ta Conection as fast as posible (receavers)
# Alios ekeinisei .py me sira Baios->Koubas->Skouras
# Kaneis mia fora connect. Ama kaneis prota me "subscribe"
# mporeis meta na kaneis kai "send_data" apo to idio object
class MyMQTTClient:
    def __init__(self, broker_host="localhost", port=1883):
        self.broker = broker_host
        self.port = port
        self.client = mqtt.Client()
        # Apothikeusei minimaton se ena Queue prosorina
        self.msg_queue = queue.Queue()

    # Sindesei se ena sigkekrimeno Topic kai gia Subscribe (receaver)
    def connect_and_subscribe(self, topic):
        def on_connect(client, userdata, flags, rc):
            if rc == 0:
                client.subscribe(topic)
                print(f"[MQTT] Connected on {topic}", flush=True)
            else:
                print(f"[MQTT] Connect failed code={rc}", flush=True)

        def on_message(client, userdata, msg):
            try:
                # bytes --> string --> json
                payload = json.loads(msg.payload.decode())
                self.msg_queue.put(payload)
            except json.JSONDecodeError as exc:
                print(f"[MQTT] Bad JSON on {msg.topic}: {exc}", flush=True)

        self.client.on_connect = on_connect
        self.client.on_message = on_message
        self.client.connect(self.broker, self.port, 60)
        self.client.loop_start()

    # Sindesei san Publisher (sender)
    def connect_as_publisher(self):
        def on_connect(client, userdata, flags, rc):
            if rc == 0:
                print("[MQTT] Publisher connected", flush=True)
            else:
                print(f"[MQTT] Connect failed code={rc}", flush=True)

        self.client.on_connect = on_connect
        self.client.connect(self.broker, self.port, 60)
        self.client.loop_start()

    # Kathe fora pou thes na stileis dedomena
    def send_data(self, topic, data_dict):
        # json --> string --> bytes
        self.client.publish(topic, json.dumps(data_dict))

    # Kathe fora poy thes na deis ti sou esteilan
    # (pairneis plhorofira apo to Queue)
    def get_next_message(self):
        # An to Queue einai adio, den perimenei kai kanei apethias (Empty exception)
        try:
            return self.msg_queue.get(block=False)
        except queue.Empty:
            return None

    # Otan teleiosh h prosomoisi ti kaleis
    # gia na apeleutheroseis ta resources sosta
    def disconnect(self):
        self.client.loop_stop()
        self.client.disconnect()