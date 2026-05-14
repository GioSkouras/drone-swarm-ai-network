import paho.mqtt.client as mqtt
import time

# MQTT Broker details
BROKER = 'localhost'
PORT = 1883
TOPIC = 'swarm/alerts'

# Data to SEND
msg = "Milaei Arito. Me biase to Arito!"

def on_connect(client, userdata, flags, rc):
    print(f"Drone 1 Connected with result code {rc}")

# Setup MQTT Client
client = mqtt.Client()
client.on_connect = on_connect
client.connect(BROKER, PORT, 60)

# SEND information
client.loop_start() # Added this so it handles background network traffic properly
while True:
    client.publish(TOPIC, msg)
    print(f"SEND: {msg}")
    time.sleep(5) # Send every 5 seconds
