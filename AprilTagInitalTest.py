""" Basic AprilTag detection that shows a general direction of the tag
   relative to the center of the webcamera frame.

"""

import cv2
import pyapriltags
# print("pyapriltags is imported successfully")
import numpy as np

# Initialize webcam
cap = cv2.VideoCapture(0)

# Initialize AprilTag detector
detector = pyapriltags.Detector(families='tag36h11')  # may change tag family

while True:
    ret, frame = cap.read()
    if not ret:
        print("Frame not received.")
        break

    singleFrame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # Detect AprilTags shown in the frame
    detections = detector.detect(singleFrame)

    # Dimensions, h - heigth w - width
    h, w = singleFrame.shape
    print(f"height, width: {h},{w}")
    # Get the center of the frame
    center_x = w // 2
    center_y = h // 2

    for detection in detections:
        # Get the center coordinates of the detected tag
        tag_x, tag_y = detection.center
        direction = "Center"

        # Determine the position of tag
        if tag_x < center_x - 50:
             # 50 pixels to the left of the center
            direction = "Left"
        elif tag_x > center_x + 50:
            # 50 pixels to the right of the center
            direction = "Right"

        if tag_y < h // 2 - 50:
            # When above the center
            direction = "Up"
        elif tag_y > h // 2 + 50:
            # Below the center
            direction = "Down"

        # Draw boundry around the tag
        cv2.rectangle(frame, (int(detection.corners[0][0]), int(detection.corners[0][1])),
                      (int(detection.corners[2][0]), int(detection.corners[2][1])), (255, 255, 255), 2)

        # Display tag position and direction
        cv2.putText(frame, f"Direction: {direction}", (center_x, center_y),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)

    cv2.imshow("AprilTag Detection", frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
