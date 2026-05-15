## How to run

To run the world you need to do the following

### Terminal 1 (Gazebo World)
```bash
# cd into the project
cd ~/Documents/drone-swarm-ai-network/

# Clean old builds and Build the project (Important for executable changes)
rm -rf build/ install/ log/
colcon build

# setup the env
source install/setup.bash

# Setup ros2
source /opt/ros/jazzy/setup.bash

# start the simulation
ros2 launch drone_description multi_drone.launch.py
```

### Terminal 2 (The Brain)

```Bash
# cd into the project
cd ~/Documents/drone-swarm-ai-network/

# Setup ros2 and env
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# Run the brain (Using Python directly to bypass ROS execution quirks)
python3 src/drone_description/drone_description/swarm_brain.py
```

### Terminal 3 (The Bridge - Required for movement)
```Bash
# Setup ros2
source /opt/ros/jazzy/setup.bash

# Start the bidirectional bridge (Sends gas/steering to Gazebo, brings GPS to ROS 2)
ros2 run ros_gz_bridge parameter_bridge \
"/model/hero_ambulance/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist" \
"/model/hero_ambulance/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry"
```
### DO NOT RUN
```Bash
ros2 pkg create --build-type ament_python drone_description
```