import cv2
print(cv2.getBuildInformation())

# Gstreamer command, was able to open the live streamer while ran on termninal
# gst_pipeline = (
#     "udpsrc port=5600 ! application/x-rtp ! "
#     "rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! "
#     "queue ! appsink drop=true max-buffers=1"
# )

gst_pipeline = "udp://@:5600"
cap = cv2.VideoCapture(gst_pipeline)

print("reached to get pipeline")

# open video stream
cap = cv2.VideoCapture(gst_pipeline, cv2.CAP_GSTREAMER)
# print("got video captured")

if not cap.isOpened():
    print("Unable to open video stream!")
    exit()

print("ROV camera stream started.")

while True:
    ret, frame = cap.read()
    if not ret:
        print("Frame not received.")
        break

    # display the video
    cv2.imshow("ROV Camera Feed", frame)

    # press q to quit
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
