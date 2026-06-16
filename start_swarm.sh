#!/bin/zsh

echo "=========================================="
echo "Starting Drone Swarm AI Network"
echo "=========================================="

# Navigate to the workspace directory
cd ~/Documents/drone-swarm-ai-network || exit

# Load ROS 2 environment
source /opt/ros/jazzy/setup.zsh

# Build the workspace
echo "\nBuilding the workspace..."
colcon build

# Load the local workspace overlay
source install/setup.zsh

echo "\nStarting all systems in the background..."

# Launch Gazebo and the drone simulation
ros2 launch drone_description multi_drone.launch.py &
LAUNCH_PID=$!

# Give Gazebo time to initialize properly
echo "Waiting for Gazebo to initialize..."
sleep 5

# Start perception node (YOLO)
ros2 run drone_description drone_perception &
PERCEPTION_PID=$!

# Start traffic spawner
python3 traffic_spawner.py &
SPAWNER_PID=$!

# Start autopilot node
ros2 run drone_description auto_pilot &
AUTOPILOT_PID=$!

echo "\nAll systems are running."
echo "Press Ctrl+C to shut everything down safely."

# Handle Ctrl+C and clean up all background processes
trap "echo '\nShutting down all nodes...'; kill $LAUNCH_PID $PERCEPTION_PID $SPAWNER_PID $AUTOPILOT_PID; exit" SIGINT

# Keep script running
wait