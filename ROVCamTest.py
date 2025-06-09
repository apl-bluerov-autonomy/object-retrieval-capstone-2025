""" This is a simple script to test the ROV camera feed using OpenCV and GStreamer"""

import cv2
print(cv2.getBuildInformation())

# Was able to launch the GStreamer 
gst_pipeline = (
            "udpsrc port=5600 ! application/x-rtp ! "
            "rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! "
            "queue ! appsink drop=true max-buffers=1"
        )

cap = cv2.VideoCapture(gst_pipeline)

print("Reached to get pipeline")

# Start video stream
cap = cv2.VideoCapture(gst_pipeline, cv2.CAP_GSTREAMER)
# print("got video captured")

if not cap.isOpened():
    print("Unable to open video stream!")
    exit()
else:
    print("ROV camera stream started")

while True:
    ret, frame = cap.read()
    if not ret:
        print("Frame not received.")
        break

    # Display the video
    cv2.imshow("ROV Camera Feed", frame)

    # Press q to quit
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
