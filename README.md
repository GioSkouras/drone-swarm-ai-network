## How to run

To run the world you need to do the following

### Terminal1

```bash
# cd into the project
cd ~/Documents/drone-swarm-ai-network/

# Build 
colcon build

# setup the env
source install/setup.bash

# Setup ros2
source /opt/ros/jazzy/setup.bash

# start the simulation
ros2 launch drone_description multi_drone.launch.py
```

### DO NOT RUN
```bash
ros2 pkg create --build-type ament_python drone_description
```