# Project Architecture: Autonomous Intersection Navigation

Το project υλοποιεί ένα πλήρως αυτόνομο σύστημα πλοήγησης οχήματος, όπου το όχημα ανιχνεύει εμπόδια μέσω κάμερας, αποφασίζει τη διαδρομή μέσω ενός τοπικού LLM και εκτελεί την κίνηση μέσω ROS 2 / Gazebo.

---

# File Structure & Responsibilities

## `drone_world.sdf`

Ο 3D κόσμος του Gazebo. Περιέχει την άσφαλτο, τις διασταυρώσεις, τα οικοδομικά τετράγωνα και τα 4 ρεαλιστικά 3D μοντέλα οχημάτων (Hatchback, Pickup, SUV) που λειτουργούν ως στατικά εμπόδια, καθώς και το δυναμικό `hero_car`.

## `multidrone.launch.py`

Το αρχείο εκκίνησης. Εκκινεί τον κόσμο του Gazebo, κάνει spawn το `hero_car` και το `drone1` (που "βλέπει" από ψηλά) και στήνει τις απαραίτητες γέφυρες (`ros_gz_bridge`) για το MQTT και τις εντολές κίνησης.

## `drone_perception.py`

Ο "Σκούρας". Node της Python που χρησιμοποιεί το YOLOv8 (`newway.pt`). Επεξεργάζεται το stream της κάμερας, εντοπίζει εμπόδια (Cars/Trucks) και στέλνει κρίσιμα JSON alerts στον τοπικό MQTT broker.

## `auto_pilot.py`

Ο "Εκτελεστής". Ακούει εντολές από τον "Κουβά" και μεταφράζει τις λέξεις `LEFT` ή `RIGHT` σε `Twist` μηνύματα ταχύτητας για το όχημα στο Gazebo.


## `start_swarm.sh`

Το κεντρικό script αυτοματοποίησης. Ρυθμίζει τα γραφικά (Wayland/X11 fix) και σηκώνει όλα τα συστήματα με τη σωστή σειρά.

---

# How to Run

H εκκίνηση γίνεται ως εξής:

## Terminal 1: Εκκίνηση Συστήματος

```bash
cd ~/Documents/drone-swarm-ai-network/
chmod +x start_swarm.sh
./start_swarm.sh
```

Αυτό εκκινεί αυτόματα το Gazebo, το YOLO Vision και τον Αυτόματο Πιλότο.

---

# Key Logic Summary


## Decision Making

Η απόφαση δεν είναι hardcoded. Το TinyLlama αναλύει το κείμενο του εμποδίου (`Truck` ή `Car`) και επιστρέφει δυναμικά `LEFT` ή `RIGHT`.

## Communication

Όλο το σύστημα επικοινωνεί μέσω τοπικού MQTT Broker (`localhost`). Δεν απαιτείται σύνδεση στο διαδίκτυο, καθιστώντας το σύστημα γρήγορο και ασφαλές.

---

# Σημείωση

Αν δείτε errors για `hatchback.png` στο τερματικό του Gazebo, αγνοήστε τα. Είναι θέμα των textures του Gazebo Fuel και δεν επηρεάζει τη λειτουργία του συστήματος.