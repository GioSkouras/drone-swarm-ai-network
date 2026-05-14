import os
import random
import subprocess
import time

# diathesima modela empodiwn
MODELS = [
    "https://fuel.gazebosim.org/1.0/openrobotics/models/suv",
    "https://fuel.gazebosim.org/1.0/openrobotics/models/pickup"
]

# syntetagmenes dromwn
ROADS = [-200, -100, 0, 100, 200]

def spawn_car(car_id):
    # 50-50 orizontios n kathetos dromos
    is_horizontal = random.choice([True, False])
    
    if is_horizontal:
        y = random.choice(ROADS)
        x = random.uniform(-230, 230)
        yaw = random.choice([0.0, 3.14159])
    else:
        x = random.choice(ROADS)
        y = random.uniform(-230, 230)
        yaw = random.choice([1.5708, -1.5708])

    # mhn rikseis amaxi panw sto asthenoforo (-200, -200)
    if abs(x - (-200)) < 30 and abs(y - (-200)) < 30:
        x += 40
        
    model_url = random.choice(MODELS)
    name = f"obstacle_car_{car_id}"
    z = 0.015

    print(f"🚀 Rixnw empodio: {name} (X: {x:.1f}, Y: {y:.1f})")

    sdf_string = f"<sdf version='1.8'><include><uri>{model_url}</uri></include></sdf>"
    
    cmd = [
        "ros2", "run", "ros_gz_sim", "create",
        "-world", "drone_world",
        "-name", name,
        "-x", str(x), "-y", str(y), "-z", str(z),
        "-Y", str(yaw),
        "-string", sdf_string
    ]
    
    subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

def main():
    print("==================================================")
    print(" 🚦 DRONE SWARM AI - DYNAMIC TRAFFIC SPAWNER 🚦 ")
    print("==================================================")
    
    # posa amaxia theloume;
    num_cars = 45 
    
    for i in range(1, num_cars + 1):
        spawn_car(i)
        
    print("\n✅ H polh gemise kinhsh! O lavyrinthos einai etoimos.")

if __name__ == '__main__':
    main()
