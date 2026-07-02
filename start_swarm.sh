#!/bin/zsh
set -e

workspace_dir="${0:A:h}" 
#to $0 einai to onoma h monopati tou script.
#tο :A to metratrepei se absolute path.
#to :h krata mono ton head fakelo pou periexei to script.
#ara h metravliti workspace_dir periexei to script.

ros_setup_file="${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-jazzy}/setup.zsh}"

LAUNCH_PID=""
DECISION_PID=""
AUTOPILOT_PID=""
DRONE2_VANGUARD_PID=""
DRONE2_PERCEPTION_PID=""
DRONE1_PERCEPTION_PID=""
MQTT_PID=""
CLEANED_UP=0

start_in_terminal() {
    local window_title="$1"
    shift
    local command_line="$1"

    # An den yparxei grafiko terminal, to trexoume se background gia na min stamataei to script.
    if command -v gnome-terminal >/dev/null 2>&1; then
        gnome-terminal --title="$window_title" -- zsh -lc "$command_line" &
    elif command -v konsole >/dev/null 2>&1; then
        konsole --new-tab -p tabtitle="$window_title" -e zsh -lc "$command_line" &
    elif command -v xterm >/dev/null 2>&1; then
        xterm -T "$window_title" -e zsh -lc "$command_line" &
    else
        echo "No graphical terminal found. Running $window_title in background."
        zsh -lc "$command_line" &
    fi

    echo $!
}

stop_old_nodes() {
    # Ksanakatharizoyme opoio palio node eixe meinei apo proigoumeno run.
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
}

cleanup() {
    if [ "$CLEANED_UP" = "1" ]; then
        return
    fi
    CLEANED_UP=1

    echo "\nShutting down all nodes..."
    for pid in "$DRONE2_PERCEPTION_PID" "$DRONE2_VANGUARD_PID" "$DRONE1_PERCEPTION_PID" "$AUTOPILOT_PID" "$DECISION_PID" "$LAUNCH_PID"; do
        if [ -n "$pid" ]; then
            kill "$pid" 2>/dev/null || true
        fi
    done

    stop_old_nodes

    if [ -n "$MQTT_PID" ]; then
        kill "$MQTT_PID" 2>/dev/null || true
    fi
}

trap cleanup INT TERM EXIT

echo "=========================================="
echo " Start drone swarm local run "
echo "=========================================="

# pame sto workspace
cd "$workspace_dir" || exit

# ros kai fonts gia opencv
if [ ! -f "$ros_setup_file" ]; then
    echo "ROS setup file not found: $ros_setup_file"
    echo "Set ROS_SETUP or ROS_DISTRO to a valid ROS 2 install."
    exit 1
fi

source "$ros_setup_file"
export QT_QPA_FONTDIR=/usr/share/fonts/truetype/dejavu

echo "\nCleaning old local nodes..."
stop_old_nodes

echo "\nBuilding workspace..."
colcon build

source "$workspace_dir/install/setup.zsh"

if pgrep -x mosquitto >/dev/null 2>&1; then
    echo "\nMQTT broker already up."
elif command -v mosquitto >/dev/null 2>&1; then
    echo "\nStarting local MQTT broker..."
    mosquitto -p 1883 >/tmp/drone_swarm_mosquitto.log 2>&1 &
    MQTT_PID=$!
    sleep 1
    if ! kill -0 $MQTT_PID >/dev/null 2>&1; then
        echo "Mosquitto exited. Check /tmp/drone_swarm_mosquitto.log"
        MQTT_PID=""
    fi
else
    echo "\nmosquitto not found. Run broker on 127.0.0.1:1883."
fi

echo "\nStarting Gazebo + ROS 2..."

# gazebo me ton kosmo mas
ros2 launch drone_description multi_drone.launch.py &
LAUNCH_PID=$!

echo "Waiting for Gazebo to load the intersection world..."
sleep 7

# koubas: pairnei detections kai vgazei turn
echo "Starting the Decision Maker (Koubas)..."
ros2 run drone_description decision_maker &
DECISION_PID=$!
sleep 1

# skouras: kamera kai yolo gia drone1
echo "Launching YOLO Vision Dashboard (Skouras)..."
DRONE1_PERCEPTION_PID="$(start_in_terminal "YOLO Vision Dashboard" "source '$ros_setup_file'; source '$workspace_dir/install/setup.zsh'; export QT_QPA_FONTDIR=/usr/share/fonts/truetype/dejavu; ros2 run drone_description drone_perception; exec zsh")"
sleep 3

# vaios: kinisi kai resync
echo "Starting the Autopilot (Ektelestis)..."
ros2 run drone_description auto_pilot &
AUTOPILOT_PID=$!

# drone2 paei mprosta gia early warning
echo "Starting Drone2 Vanguard controller..."
ros2 run drone_description drone2_vanguard &
DRONE2_VANGUARD_PID=$!

echo "Starting Drone2 Vanguard YOLO publisher..."
ros2 run drone_description drone2_perception &
DRONE2_PERCEPTION_PID=$!

echo "\nAll local systems are up."
echo "Ready for LLM (Kouvas) via MQTT."
echo "Press Ctrl+C to shut everything down safely."

wait
