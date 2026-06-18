#!/bin/zsh

echo "=========================================================="
echo " Starting Autonomous Intersection Navigation (LLM Driven) "
echo "=========================================================="

# Navigate to the workspace directory
cd ~/Documents/drone-swarm-ai-network || exit

# Load ROS 2 environment
source /opt/ros/jazzy/setup.zsh

# Build the workspace
echo "\nBuilding the workspace..."
colcon build

# Load the local workspace overlay
source install/setup.zsh

echo "\nStarting Gazebo and the ROS 2 network..."

# Launch Gazebo (Φορτώνει τον drone_world)
ros2 launch drone_description multi_drone.launch.py &
LAUNCH_PID=$!

# Give Gazebo time to initialize properly
echo "Waiting for Gazebo to load the intersection world..."
sleep 7

# =================================================================
# 1. LAUNCH PERCEPTION ("Ο Σκούρας" - YOLO)
# =================================================================
echo "Launching YOLO Vision Dashboard (Skouras)..."
gnome-terminal --title="YOLO Vision Dashboard" -- zsh -c "source /opt/ros/jazzy/setup.zsh; source ~/Documents/drone-swarm-ai-network/install/setup.zsh; ros2 run drone_description drone_perception; exec zsh"
sleep 3

# =================================================================
# 2. START AUTOPILOT ("Ο Εκτελεστής")
# =================================================================
echo "Starting the Autopilot (Ektelestis)..."
ros2 run drone_description auto_pilot &
AUTOPILOT_PID=$!

echo "\n✅ All local systems are running smoothly!"
echo "🌐 Ready for the LLM (Kouvas) to connect via MQTT."
echo "Press Ctrl+C to shut everything down safely."

# Handle Ctrl+C: Κλείνει τα background PIDs
trap "echo '\nShutting down all nodes...'; kill $LAUNCH_PID $AUTOPILOT_PID; pkill -f drone_perception; exit" SIGINT

# Keep script running
wait