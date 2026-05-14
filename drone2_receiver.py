import paho.mqtt.client as mqtt

# MQTT Broker details
BROKER = 'localhost'
PORT = 1883
TOPIC = 'drones/test'

def on_connect(client, userdata, flags, rc):
    print(f"Drone 2 Connected with result code {rc}")
    client.subscribe(TOPIC)

def on_message(client, userdata, msg):
    print(f"Received Data: {msg.payload.decode()}")

# Setup MQTT Client
client = mqtt.Client()
client.on_connect = on_connect
client.on_message = on_message
client.connect(BROKER, PORT, 60)
client.loop_forever()
