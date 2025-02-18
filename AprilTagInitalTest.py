import cv2
import pyapriltags
# print("pyapriltags is imported successfully")
import numpy as np

# Initialize webcam
cap = cv2.VideoCapture(0)  # Change to 1 if using an external webcam)

# Initialize AprilTag detector
detector = pyapriltags.Detector(families='tag36h11')  # may change tag family

while True:
    ret, frame = cap.read()
    if not ret: # Frame can't be captured
        break

    singleFrame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # detecting tags in frame and gives a list of detection objects
    detections = detector.detect(singleFrame)

    # dimensions, h - heigth w - width
    h, w = singleFrame.shape
    # get the center of the frame
    center_x = w // 2

    for detection in detections:
        # Get the center coordinates of the detected tag
        tag_x, tag_y = detection.center
        direction = "Center"

        # determine the position of tag
        if tag_x < center_x - 50:
             # 50 pixels to the left of the center
            direction = "Left"
        elif tag_x > center_x + 50:
            # 50 pixels to the right of the center
            direction = "Right"

        # draw a detection box and center point on the frame
        # to highlight the tag
        for point in detection.corners:
            pt1 = tuple(map(int, point))
            cv2.circle(frame, pt1, 5, (0, 255, 0), -1)

        # Display tag position and direction
        cv2.putText(frame, f"Direction: {direction}", (50, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)

    # Show output frame
    cv2.imshow("AprilTag Detection", frame)

    # Press 'q' to exit
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# Cleanup
cap.release()
cv2.destroyAllWindows()
