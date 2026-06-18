import cv2
import json
from ultralytics import YOLO

# Load the YOLOv8 nano model
model = YOLO('yolov8n.pt') 

# Read the static image
image_path = 'test.jpg'
frame = cv2.imread(image_path)

if frame is None:
    print(f"Error: Could not find an image named {image_path}")
    exit()

# Run object detection
results = model(frame)

# Create a list to hold all our detected objects
all_detections = []

# Process detections
for result in results[0].boxes:
    # Get bounding box coordinates and class ID
    x1, y1, x2, y2 = map(int, result.xyxy[0])
    cls = int(result.cls[0])
    label = model.names[cls]

    # Calculate an approximate "size" (width and height in pixels)
    width = x2 - x1
    height = y2 - y1

    # Package the data into the exact dictionary structure Giannis needs
    detection_data = {
        "drone_id": "drone_giorgos",  # You can change this later
        "object": label,
        "location": [0.0, 0.0, 15.0], # Dummy GPS data for now
        "size": [width, height],
        "velocity": [0, 0, 0]         # Dummy velocity for now
    }
    
    # Add this object to our list
    all_detections.append(detection_data)

    # (Optional) Still draw the boxes so you can see it working
    cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
    cv2.putText(frame, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

# Convert our list of Python dictionaries into a formatted JSON string
json_output = json.dumps(all_detections, indent=4)

# Print the JSON to the terminal so you can see what Giannis will receive!
print("\n--- DATA READY FOR MQTT ---")
print(json_output)
print("---------------------------\n")

# Display the image
cv2.imshow("YOLOv8 Image Detection", frame)
cv2.waitKey(0)
cv2.destroyAllWindows()