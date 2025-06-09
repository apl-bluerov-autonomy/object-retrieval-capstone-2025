""" This code works with the BlueROV2 to detect Apriltags in a live video stream,
    draws the detected tags and 3D axis, and displays the tag ID, position, and orientation.
    It uses multiprocessing to run video frame processing and Apriltag detection in parallel.

        Uses OpenCV and apriltag libraries to detect Apriltag.
        Also uses https://www.ardusub.com/developers/opencv.html to handle the video stream.

"""

#!/usr/bin/env python

import cv2
import gi
import numpy as np
import multiprocessing
import apriltag
import pickle
import time


gi.require_version('Gst', '1.0')
from gi.repository import Gst


# Load camera parameters from a pickle file
# The camera parameter used is loaded from cam_calib_charuco.py
with open('/home/engine/Documents/ROVVisionCode/ROVcamera_params_2nd.pkl', 'rb') as f:
    CAMERA_MATRIX, DIST_COEFFS = pickle.load(f)


# Define 3D points of the AprilTag corners
# AprilTag size is 4 * 4 in inches, which is around 0.1016 in meters
TAG_SIZE = 0.1016
# Define the coordinates of the AprilTag corners:
# Defined postive direction: X to the right, Y down, Z forward (away from the camera)
OBJ_POINTS = np.array([
    [-TAG_SIZE / 2, -TAG_SIZE / 2, 0],  # Bottom-left
    [TAG_SIZE / 2, -TAG_SIZE / 2, 0],  # Bottom-right
    [TAG_SIZE / 2, TAG_SIZE / 2, 0],  # Top-right
    [-TAG_SIZE / 2, TAG_SIZE / 2, 0]  # Top-left
], dtype=np.float32)


# The following class is pulled from https://www.ardusub.com/developers/opencv.html with adjustments
# Live video stream sent from the ROV via UDP port @ 5600
# Can add second port to capture video stream with this script and QGroundControl at same time
class Video():
    """BlueRov video capture class constructor

    Attributes:
        port (int): Video UDP port
        video_codec (string): Source h264 parser
        video_decode (string): Transform YUV (12bits) to BGR (24bits)
        video_pipe (object): GStreamer top-level pipeline
        video_sink (object): Gstreamer sink element
        video_sink_conf (string): Sink configuration
        video_source (string): Udp source ip and port
        latest_frame (np.ndarray): Latest retrieved video frame
    """
    def __init__(self, port=5600):
        """Summary

        Args:
            port (int, optional): UDP port
        """
        Gst.init(None)
        self.port = port
        self.latest_frame = None

        # For counting and calculating frame rate
        self.frame_count = 0
        self.start_time = time.time()

        # [Software component diagram](https://www.ardusub.com/software/components.html)
        # UDP video stream (:5600)
        self.video_source = f'udpsrc port={self.port}'
        # [Rasp raw image](http://picamera.readthedocs.io/en/release-0.7/recipes2.html#raw-image-capture-yuv-format)
        # Cam -> CSI-2 -> H264 Raw (YUV 4-4-4 (12bits) I420)
        self.video_codec = '! application/x-rtp, payload=96 ! rtph264depay ! h264parse ! avdec_h264'
        # Frame rate is set to be 5 fps here, can be adjusted
        # Python don't have nibble, convert YUV nibbles (4-4-4) to OpenCV standard BGR bytes (8-8-8)
        self.video_decode = '! decodebin ! videoconvert ! videorate ! video/x-raw,framerate=5/1,format=(string)BGR ! videoconvert'
        # Create a sink to get data
        self.video_sink_conf = '! appsink emit-signals=true sync=false max-buffers=2 drop=true'  # frame drop enabled, will drop frames if the buffer is full
 
        self.video_pipe = Gst.parse_launch(" ".join([self.video_source, self.video_codec, self.video_decode, self.video_sink_conf]))
        self.video_pipe.set_state(Gst.State.PLAYING)
        self.video_sink = self.video_pipe.get_by_name("appsink0")


    @staticmethod
    def gst_to_opencv(sample):
        """Transform byte array into np array

        Args:
            sample (TYPE): Description

        Returns:
            TYPE: Description
        """
        buf = sample.get_buffer()
        caps_structure = sample.get_caps().get_structure(0)
        array = np.ndarray(
            (caps_structure.get_value('height'), caps_structure.get_value('width'), 3),
            buffer=buf.extract_dup(0, buf.get_size()), dtype=np.uint8)
        return array


    def frame(self):
        """ Get Frame

        Returns:
            np.ndarray: latest retrieved image frame if available,
            otherwise returns None
        """
        if self.frame_available():
            foo = self.latest_frame.copy()
            self.latest_frame = None
            return foo

        return None


    def frame_available(self):
        """Check if a new frame is available

        Returns:
            bool: true if a new frame is available
        """
        return self.latest_frame is not None


    def run(self):
        """ Get frame to update latest_frame
        """
        def callback(sink):
            sample = sink.emit("pull-sample")
            self.latest_frame = self.gst_to_opencv(sample)
            
            self.frame_count += 1
            if self.frame_count % 30 == 0:
                    elapsed_time = time.time() - self.start_time
                    print(f"FPS in stream capturing via UDP: {self.frame_count / elapsed_time:.2f}")
            
            return Gst.FlowReturn.OK

        self.video_sink.connect("new-sample", self.callback)



def detect_tags(frame_queue, result_queue):
    """ Detect Apriltags in the frames from the frame queue and put results in the result queue
    Args: 
        frame_queue: stores each incoming frame in the video stream captured from the BlueROV2 via UDP port
        result_queue: stores results after the tag detection process
         
    """
    detector = apriltag.Detector()
    # for fps
    frame_count = 0
    start_time = time.time()

    while True:
        frame = frame_queue.get()
        if frame is None:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        # all tags shown up in the frame will be detected
        tags = detector.detect(gray)
        results = []

        for tag in tags:
            corners = np.array(tag.corners, dtype=np.float32) # 2D
            # Convert OBJ_POINTS in tag's coordinate system to the coordinate system of the camera
            # Get the rotation and translation vector from here
            success, rvec, tvec = cv2.solvePnP(OBJ_POINTS, corners, CAMERA_MATRIX, DIST_COEFFS)
            if success:
                 results.append((tag.tag_id, corners, rvec, tvec))

        result_queue.put(results)
        
        # Test frame rate
        frame_count += 1
        if frame_count % 30 == 0: # every 30 frames
                elapsed_time = time.time() - start_time
                fps = frame_count / elapsed_time
                
                print(f"FPS during detection: {fps:.2f}")

                # One Way to control potential latency
                # cap the frame rate to 15 FPS to reduce load
                # target_frame_time = 1 / 15 
                # if elapsed_time < target_frame_time:
                #     time.sleep(target_frame_time - elapsed_time)


def draw_axis(frame, rvec, tvec):
    """  Draw 3D axis on the detected AprilTag in the frame
    Args: 
        frame (np.ndarray): The image frame where the axis will be drawn
        rvec (np.ndarray): Rotation vector of the detected tag relative to camera
        tvec (np.ndarray): Translation vector of the detected tag relative to camera
         
    """
    axis_length = 0.05  # 5 cm half of the tag size
    # 3D points of the axis in the tag's coordinate system
    axis_points = np.float32([
        [0,           0,            0],  # center of the tag
        [axis_length, 0,            0],  # X-axis
        [0,      axis_length,       0],  # Y-axis
        [0,            0, -axis_length]])  # Z-axis

    # Project the 3D points to a 2D image plane
    img_points, _ = cv2.projectPoints(axis_points, rvec, tvec, CAMERA_MATRIX, DIST_COEFFS)
    img_points = np.int32(img_points).reshape(-1, 2)
    #print(f"img_points: {img_points}")

    cv2.line(frame, tuple(img_points[0]), tuple(img_points[1]), (0, 0, 255), 3)  # X-axis (Red)
    cv2.line(frame, tuple(img_points[0]), tuple(img_points[2]), (0, 255, 0), 3)  # Y-axis (Green)
    cv2.line(frame, tuple(img_points[0]), tuple(img_points[3]), (255, 0, 0), 3)  # Z-axis (Blue)



if __name__ == "__main__":

    """   Main function to run the video stream and Apriltag detection function
  
    """
    # maxsize is set to 1 to only process the latest frame
    frame_queue = multiprocessing.Queue(maxsize=1)
    result_queue = multiprocessing.Queue()

    # Start the tag detection in a separate process
    detection_process = multiprocessing.Process(target=detect_tags, args=(frame_queue, result_queue))
    detection_process.start()

    video = Video()
    video.run()

    print("Stream initializing...")
    while not video.frame_available():
        print("Waiting for frame...")
        cv2.waitKey(30) 
    print("\nStreaming started!")



    while True:
        frame = video.frame()
    
        if frame is not None:
            if not frame_queue.full():
                frame_queue.put(frame)
  
            if not result_queue.empty():
                detections = result_queue.get()
                # Process all detections one by one in the frame
                for tag_id, corners, rvec, tvec in detections:
                    # Draw the tag boundary
                    for i in range(4):
                        p1 = tuple(corners[i].astype(int))
                        p2 = tuple(corners[(i + 1) % 4].astype(int))
                        cv2.line(frame, p1, p2, (0, 255, 0), 3)

                    # Draw tag ID at the tag center
                    center = tuple(np.mean(corners, axis=0).astype(int))
                    cv2.putText(frame, f"ID: {tag_id}", (center[0] + 120, center[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

                    # Call the function to draw 3D axis
                    draw_axis(frame, rvec, tvec)

                    # Get translation (position)
                    x, y, z = tvec.flatten()
                    cv2.putText(frame, f"XYZ: {x:.2f}, {y:.2f}, {z:.2f}m", (center[0] + 120, center[1] + 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)

                    # Convert rotation vector to R rotation matrix
                    rmat, _ = cv2.Rodrigues(rvec)
                    

                    # Get Euler angles roll, pitch, yaw in degrees
                    # The rotation order is defined using Tait–Bryan convention with yaw being rotation around Z-axis,
                    # pitch around Y, and roll around X 
                    # Formula refers to the table from https://en.wikipedia.org/wiki/Euler_angles under Rotation matrix:
                    # with a rotation order of ZYX
                    yaw = np.arctan2(rmat[1, 0], rmat[0, 0]) * 180 / np.pi
                    pitch = np.arcsin(-rmat[2, 0]) * 180 / np.pi
                    roll = np.arctan2(rmat[2, 1], rmat[2, 2]) * 180 / np.pi
                    cv2.putText(frame, f"RPY: {roll}, {pitch}, {yaw} deg", (center[0] + 120, center[1] + 60),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)


            cv2.imshow("ROV Stream Real Time AprilTag Detection", frame)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break


    frame_queue.put(None)
    detection_process.join()
    cv2.destroyAllWindows()