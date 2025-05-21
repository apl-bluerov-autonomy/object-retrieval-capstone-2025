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


# load camera parameters
# use ROVcamera_params_old for a more accurate camera matrix, the current one seems to have some issues. 
with open('/home/engine/Documents/ROVVisionCode/ROVcamera_params_2nd.pkl', 'rb') as f:
   CAMERA_MATRIX, DIST_COEFFS = pickle.load(f)
# print("Loaded camera parameters.")


# define 3D points of the AprilTag corners in real-world space (tag size = 0.1016 m)
TAG_SIZE = 0.1016  # meters
OBJ_POINTS = np.array([
   [-TAG_SIZE / 2, -TAG_SIZE / 2, 0],  # Bottom-left
   [TAG_SIZE / 2, -TAG_SIZE / 2, 0],  # Bottom-right
   [TAG_SIZE / 2, TAG_SIZE / 2, 0],  # Top-right
   [-TAG_SIZE / 2, TAG_SIZE / 2, 0]   # Top-left
], dtype=np.float32)



# live video stream sent from the ROV via UDP port @ 5600
class Video():
   def __init__(self, port=5600):
       Gst.init(None)
       self.port = port
       self.latest_frame = None

         # for fps
       self.frame_count = 0
       self.start_time = time.time()


       self.video_source = f'udpsrc port={self.port}'
       self.video_codec = '! application/x-rtp, payload=96 ! rtph264depay ! h264parse ! avdec_h264'


    #    self.video_decode = '! decodebin ! videoconvert ! video/x-raw,format=(string)BGR ! videoconvert'
      # for a frame rate of 5 fps
       self.video_decode = '! decodebin ! videoconvert ! videorate ! video/x-raw,framerate=5/1,format=(string)BGR ! videoconvert'
       

       self.video_sink_conf = '! appsink emit-signals=true sync=false max-buffers=2 drop=true'  # frame drop enabled, will drop frames if the buffer is full
       # sync playback to the clock sets to false to avoid delay in the stream

       self.video_pipe = Gst.parse_launch(" ".join([self.video_source, self.video_codec, self.video_decode, self.video_sink_conf]))
       self.video_pipe.set_state(Gst.State.PLAYING)
       self.video_sink = self.video_pipe.get_by_name("appsink0")


   @staticmethod
   def gst_to_opencv(sample):
       buf = sample.get_buffer()
       caps_structure = sample.get_caps().get_structure(0)
       array = np.ndarray(
           (caps_structure.get_value('height'), caps_structure.get_value('width'), 3),
           buffer=buf.extract_dup(0, buf.get_size()), dtype=np.uint8
       )
       return array


   def frame(self):
        if self.frame_available():
            foo = self.latest_frame.copy()
            self.latest_frame = None
            return foo

        return None


   def frame_available(self):
       return self.latest_frame is not None


   def run(self):
       def callback(sink):
           sample = sink.emit("pull-sample")
           self.latest_frame = self.gst_to_opencv(sample)

           self.frame_count += 1
           if self.frame_count % 30 == 0:
                elapsed_time = time.time() - self.start_time
                print(f"FPS in stream capturing via UDP: {self.frame_count / elapsed_time:.2f}")
           
           return Gst.FlowReturn.OK


       self.video_sink.connect("new-sample", callback)




# detecting AprilTag
def detect_tags(frame_queue, result_queue):
   detector = apriltag.Detector()
   # for fps
   frame_count = 0
   start_time = time.time()

   while True:
       frame = frame_queue.get()
       if frame is None:
           break  # stop process

       gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
       tags = detector.detect(gray)
       results = []

       for tag in tags:
           corners = np.array(tag.corners, dtype=np.float32)
           success, rvec, tvec = cv2.solvePnP(OBJ_POINTS, corners, CAMERA_MATRIX, DIST_COEFFS)
           if success:
               results.append((tag.tag_id, corners, rvec, tvec))

       result_queue.put(results)
       
       frame_count += 1
       if frame_count % 30 == 0: # every 30 frames
            elapsed_time = time.time() - start_time
            fps = frame_count / elapsed_time
            
            print(f"FPS during detection: {fps:.2f}")

            # # or cap the frame rate to 20 FPS to reduce load)
            # target_frame_time = 1 / 20 
            # if elapsed_time < target_frame_time:
            #     time.sleep(target_frame_time - elapsed_time)




# draw 3D axis on the detected AprilTag
def draw_axis(frame, rvec, tvec):
       axis_length = 0.05  # 5 cm
       axis_points = np.float32([
           [0, 0, 0],  # Origin
           [axis_length, 0, 0],  # X-axis (red)
           [0, axis_length, 0],  # Y-axis (green)
           [0, 0, -axis_length]  # Z-axis (blue)
       ]).reshape(-1, 3)


       img_points, _ = cv2.projectPoints(axis_points, rvec, tvec, CAMERA_MATRIX, DIST_COEFFS)
       img_points = np.int32(img_points).reshape(-1, 2)


       cv2.line(frame, tuple(img_points[0]), tuple(img_points[1]), (0, 0, 255), 3)  # X-axis (red)
       cv2.line(frame, tuple(img_points[0]), tuple(img_points[2]), (0, 255, 0), 3)  # Y-axis (green)
       cv2.line(frame, tuple(img_points[0]), tuple(img_points[3]), (255, 0, 0), 3)  # Z-axis (blue)



# main function
if __name__ == "__main__":
   frame_queue = multiprocessing.Queue(maxsize=1)
   result_queue = multiprocessing.Queue()


   detection_process = multiprocessing.Process(target=detect_tags, args=(frame_queue, result_queue))
   detection_process.start()


   video = Video()
   video.run()


   print("stream initializing...")
   while not video.frame_available():
       print("Waiting for frame...")
       cv2.waitKey(30) 


   print("\nStreaming started!")


   while True:
       frame = video.frame()
    #    frame = frame.copy()

       if frame is not None:
           if not frame_queue.full():
               frame_queue.put(frame)
        #    else: // needed if we want to drop the oldest frame in the queue
        #     frame_queue.get()  # Drop the oldest frame in the queue
        #     frame_queue.put(frame)  # Add the latest frame to the queue

        # OR : non-blocking way to get the latest frame to the queue
        #    try:
        #        frame_queue.put_nowait(frame)
        #    except:
        #        try:
        #             frame_queue.get_nowait()  # Drop the oldest frame
        #        except:
        #             pass  # queue was empty, ignore
        #        try:
        #             frame_queue.put_nowait(frame)
        #        except:
        #             pass  # if it's still full, skip this frame


           if not result_queue.empty():
               detections = result_queue.get()


               for tag_id, corners, rvec, tvec in detections:
                   # draw the tag boundary
                   for i in range(4):
                       p1 = tuple(corners[i].astype(int))
                       p2 = tuple(corners[(i + 1) % 4].astype(int))
                       cv2.line(frame, p1, p2, (0, 255, 0), 2)


                   # draw detected ID
                   center = tuple(np.mean(corners, axis=0).astype(int))
                   cv2.putText(frame, f"ID: {tag_id}", (center[0] + 120, center[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)


                   # Draw 3D Axis
                   draw_axis(frame, rvec, tvec)


                   # get translation (position)
                   x, y, z = tvec.flatten()
                   cv2.putText(frame, f"XYZ: {x:.2f}, {y:.2f}, {z:.2f}m", (center[0] + 120, center[1] + 30),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)


                   # get rotation (roll, pitch, yaw)
                   rmat, _ = cv2.Rodrigues(rvec)
                   yaw = np.arctan2(rmat[1, 0], rmat[0, 0]) * 180 / np.pi
                   pitch = np.arcsin(-rmat[2, 0]) * 180 / np.pi
                   roll = np.arctan2(rmat[2, 1], rmat[2, 2]) * 180 / np.pi


                   cv2.putText(frame, f"RPY: {roll:.1f}, {pitch:.1f}, {yaw:.1f} deg", (center[0] + 120, center[1] + 60),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)


           cv2.imshow("ROV Stream Real Time AprilTag Detection", frame)


       if cv2.waitKey(1) & 0xFF == ord("q"):
           break


   frame_queue.put(None)
   detection_process.join()
   cv2.destroyAllWindows()







# cv2.putText(image, text, bottom_left_corner, font, font_scale, color, thickness, line_type)
