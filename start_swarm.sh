#!/bin/zsh
set -e

LAUNCH_PID=""
DECISION_PID=""
AUTOPILOT_PID=""
DRONE2_VANGUARD_PID=""
DRONE2_PERCEPTION_PID=""
MQTT_PID=""
CLEANED_UP=0

cleanup() {
    if [ "$CLEANED_UP" = "1" ]; then
        return
    fi
    CLEANED_UP=1

    echo "\nShutting down all nodes..."
    for pid in "$DRONE2_PERCEPTION_PID" "$DRONE2_VANGUARD_PID" "$AUTOPILOT_PID" "$DECISION_PID" "$LAUNCH_PID"; do
        if [ -n "$pid" ]; then
            kill "$pid" 2>/dev/null || true
        fi
    done

    pkill -f "ros2 run drone_description auto_pilot" 2>/dev/null || true
    pkill -f "ros2 run drone_description decision_maker" 2>/dev/null || true
    pkill -f "ros2 run drone_description drone_perception" 2>/dev/null || true
    pkill -f "ros2 run drone_description drone2_perception" 2>/dev/null || true
    pkill -f "ros2 run drone_description drone2_vanguard" 2>/dev/null || true
    pkill -f "/drone_description/auto_pilot" 2>/dev/null || true
    pkill -f "/drone_description/decision_maker" 2>/dev/null || true
    pkill -f "/drone_description/drone_perception" 2>/dev/null || true
    pkill -f "/drone_description/drone2_perception" 2>/dev/null || true
    pkill -f "/drone_description/drone2_vanguard" 2>/dev/null || true
    pkill -f "ros2 launch drone_description multi_drone.launch.py" 2>/dev/null || true

    if [ -n "$MQTT_PID" ]; then
        kill "$MQTT_PID" 2>/dev/null || true
    fi
}

trap cleanup INT TERM EXIT

echo "=========================================================="
echo " Starting Autonomous Intersection Navigation (LLM Driven) "
echo "=========================================================="

# Navigate to the workspace directory
cd ~/Documents/drone-swarm-ai-network || exit

# Load ROS 2 environment
source /opt/ros/jazzy/setup.zsh
export QT_QPA_FONTDIR=/usr/share/fonts/truetype/dejavu

echo "\nCleaning up stale local nodes..."
pkill -f "ros2 run drone_description auto_pilot" 2>/dev/null || true
pkill -f "ros2 run drone_description decision_maker" 2>/dev/null || true
pkill -f "ros2 run drone_description drone_perception" 2>/dev/null || true
pkill -f "ros2 run drone_description drone2_perception" 2>/dev/null || true
pkill -f "ros2 run drone_description drone2_vanguard" 2>/dev/null || true
pkill -f "/drone_description/auto_pilot" 2>/dev/null || true
pkill -f "/drone_description/decision_maker" 2>/dev/null || true
pkill -f "/drone_description/drone_perception" 2>/dev/null || true
pkill -f "/drone_description/drone2_perception" 2>/dev/null || true
pkill -f "/drone_description/drone2_vanguard" 2>/dev/null || true

# Build the workspace
echo "\nBuilding the workspace..."
colcon build

# Load the local workspace overlay
source install/setup.zsh

if pgrep -x mosquitto >/dev/null 2>&1; then
    echo "\nMQTT broker already running."
elif command -v mosquitto >/dev/null 2>&1; then
    echo "\nStarting local MQTT broker..."
    mosquitto -p 1883 >/tmp/drone_swarm_mosquitto.log 2>&1 &
    MQTT_PID=$!
    sleep 1
    if ! kill -0 $MQTT_PID >/dev/null 2>&1; then
        echo "⚠️  Mosquitto did not stay running. Check /tmp/drone_swarm_mosquitto.log"
        MQTT_PID=""
    fi
else
    echo "\n⚠️  mosquitto not found. Make sure an MQTT broker is running on 127.0.0.1:1883."
fi

echo "\nStarting Gazebo and the ROS 2 network..."

# Launch Gazebo (Φορτώνει τον drone_world)
ros2 launch drone_description multi_drone.launch.py &
LAUNCH_PID=$!

# Give Gazebo time to initialize properly
echo "Waiting for Gazebo to load the intersection world..."
sleep 7

# =================================================================
# 1. START DECISION MAKER ("Ο Κουβάς")
# =================================================================
echo "Starting the Decision Maker (Koubas)..."
ros2 run drone_description decision_maker &
DECISION_PID=$!
sleep 1

# =================================================================
# 2. LAUNCH PERCEPTION ("Ο Σκούρας" - YOLO)
# =================================================================
echo "Launching YOLO Vision Dashboard (Skouras)..."
gnome-terminal --title="YOLO Vision Dashboard" -- zsh -c "source /opt/ros/jazzy/setup.zsh; source ~/Documents/drone-swarm-ai-network/install/setup.zsh; export QT_QPA_FONTDIR=/usr/share/fonts/truetype/dejavu; ros2 run drone_description drone_perception; exec zsh"
sleep 3

# =================================================================
# 3. START AUTOPILOT ("Ο Εκτελεστής")
# =================================================================
echo "Starting the Autopilot (Ektelestis)..."
ros2 run drone_description auto_pilot &
AUTOPILOT_PID=$!

# =================================================================
# 4. START VANGUARD DRONE ("Scout")
# =================================================================
echo "Starting Drone2 Vanguard controller..."
ros2 run drone_description drone2_vanguard &
DRONE2_VANGUARD_PID=$!

echo "Starting Drone2 Vanguard YOLO publisher..."
ros2 run drone_description drone2_perception &
DRONE2_PERCEPTION_PID=$!

echo "\n✅ All local systems are running smoothly!"
echo "🌐 Ready for the LLM (Kouvas) to connect via MQTT."
echo "Press Ctrl+C to shut everything down safely."

# Keep script running
wait
