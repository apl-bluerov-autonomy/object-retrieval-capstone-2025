#!/usr/bin/env python
import cv2
import gi
import numpy as np
import multiprocessing
import apriltag
import pickle
import time
from vehicle import Sub
from Brain import brain
import os
import csv

gi.require_version('Gst', '1.0')
from gi.repository import Gst


# load camera parameters
# use ROVcamera_params_old for a more accurate camera matrix, the current one seems to have some issues. 
with open('/home/engine/Documents/ROVVisionCode/ROVcamera_params_2nd.pkl', 'rb') as f:
   CAMERA_MATRIX, DIST_COEFFS = pickle.load(f)
print("camera parameters successfully loaded!.")


# define 3D points of the AprilTag corners in real-world space (tag size = 0.1016 m)
TAG_SIZE = 0.1016  # meters
OBJ_POINTS = np.array([
   [-TAG_SIZE / 2, -TAG_SIZE / 2, 0], # Bottom-left
   [TAG_SIZE / 2, -TAG_SIZE / 2, 0],  # Bottom-right
   [TAG_SIZE / 2, TAG_SIZE / 2, 0],   # Top-right
   [-TAG_SIZE / 2, TAG_SIZE / 2, 0]   # Top-left
], dtype=np.float32)



# live video stream sent from the ROV via UDP port
# QGC @ 5600, this script @ 5601
class Video():
    def __init__(self, port=5601):
        Gst.init(None)
        self.port = port
        self.latest_frame = None

        # for fps
        self.frame_count = 0
        self.start_time = time.time()

        self.video_source = f'udpsrc port={self.port}'
        self.video_codec = '! application/x-rtp, payload=96 ! rtph264depay ! h264parse ! avdec_h264'
        # for a frame rate of 15 fps
        self.video_decode = '! decodebin ! videoconvert ! videorate ! video/x-raw,framerate=15/1,format=(string)BGR ! videoconvert'
        self.video_sink_conf = '! appsink emit-signals=true sync=false max-buffers=1 drop=true'  # frame drop enabled, will drop frames if the buffer is full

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
            temp_latest_frame = self.latest_frame.copy()
            self.latest_frame = None
            return temp_latest_frame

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
    # for fps
    frame_count = 0
    start_time = time.time()

    detector = apriltag.Detector()
    # can specify tag famility based on user cases
    # detector = apriltag.Detector(families='tag36h11')

    while True:
        frame = frame_queue.get()
        if frame is None:
            break  # stop process

        # print(frame.shape)

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        tags = detector.detect(gray)

        tagdetected = len(tags) > 0 # if any tags are detected, set flag to True
        if tagdetected:
            print(f"Number of tags detected: {len(tags)}")
        # else:
        #     print("No tags detected!")

        results = []

        for tag in tags:
            corners = np.array(tag.corners, dtype=np.float32)
            # solvePnP(): computes the transformation from the tag's coordinate frame to the camera's coordinate frame
            success, rvec, tvec = cv2.solvePnP(OBJ_POINTS, corners, CAMERA_MATRIX, DIST_COEFFS)
            if success:
                results.append((tag.tag_id, corners, rvec, tvec))

        result_queue.put((results, tagdetected))
        
        frame_count += 1
        if frame_count % 30 == 0: # every 30 frames
                elapsed_time = time.time() - start_time
                fps = frame_count / elapsed_time
                
                print(f"FPS during detection: {fps:.2f}")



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
        cv2.line(frame, tuple(img_points[0]), tuple(img_points[2]), (0, 255, 0), 3)  # Y-axis (    sub.arm()green)
        cv2.line(frame, tuple(img_points[0]), tuple(img_points[3]), (255, 0, 0), 3)  # Z-axis (blue)

#Control system for operating the rov alongside april tag frame calculations
import time
import numpy as np

def rov_con(brain, sub, axis_data, tagdetected,
            approach_timer, latch_attempted, start_approach):
    # brain = brain(sub) must be called before this function
    # axis_data = [x, z, y, pitch, pixel_dist]
    # x:right+, y:down+, z:out-of-camera+
    # --------------------------------------------------

    sub.ensure_armed()
    # update the brain’s internal timer
    if not (start_approach):
        brain.check_timer(tagdetected)
    else:
        brain.check_timer(True)

    current_state = brain.get_state()
    #sub.clear_motion()

    # if we’ve already attempted latch, stay in S3 until 5 s elapse
    print(start_approach)
    if start_approach:
        brain.update_state(3)
        print("keeping state 3!")
    elif latch_attempted:
        brain.update_state(0)

    # normal detection → state transitions
    elif tagdetected and not start_approach:
        z = axis_data[1]
        x = axis_data[0]
        pixel = axis_data[4]
        if (z < 0.75 and abs(x) < 0.10 and pixel < 0.10):
            brain.update_state(3)   # Approachable
        elif z > 1.3:
            #sub.depth_hold()
            brain.update_state(1)   # Tag found far
        else:
            brain.update_state(2)   # Tag close
    else:
        return latch_attempted, approach_timer, start_approach

    current_state = brain.get_state()

    # S1 or S2: centroid‐tracking PID
    if current_state in (1, 2):
        target_ranges = [0, 0, 0, 0, 0]
        pwm = brain.get_pwm(axis_data, target_ranges)
        # if nicely centered, surge; else depth/lateral/yaw adjust
        # if abs(axis_data[2]) < 0.15 and abs(axis_data[0]) < 0.15 and abs(axis_data[4]) < 0.80:
        #     sub.send_rc(forward=pwm[1], lateral=pwm[0], yaw=pwm[4])
        # else:
        #     sub.send_rc(throttle=pwm[2], lateral=pwm[0], yaw=pwm[4])
        #     print("rc targeting sent")
        sub.send_rc(forward = pwm[1], throttle=pwm[2], lateral=pwm[0], yaw=pwm[4])

    # === STATE 3: approach & latch sequence ===
    elif current_state == 3:
        # get vertical‐hold PWM just in case
        target_ranges = [0, 0, 0, 0, 0]
        pwm = brain.get_pwm(axis_data, target_ranges)

        # on *first* entry to S3, stamp timer
        if not start_approach:
            start_approach = True
            approach_timer  = time.time()

        elapsed = time.time() - approach_timer
        scalar = 10
        lift_wait = 1
        surge_time = (lift_wait - 0.5) * scalar
        final_wait = (surge_time + 1) * scalar


        if 0.2 > axis_data[2] and tagdetected:
            # 1) ascend
            print('part 1')
            up = 1500
            if abs(axis_data[0]) < 0.1 and abs(axis_data[4] < 0.80): up = 1700
            sub.send_rc(throttle = up, lateral=pwm[0], yaw=pwm[4])
            approach_timer = time.time()

        # elif elapsed < lift_wait:
        #     # 2) hold
        #     print('part 2')
        #     sub.clear_motion()

        elif elapsed < surge_time:
            # 3) surge forward
            print('part 3')
            sub.send_rc(forward=1700)

        elif elapsed < final_wait:
            sub.clear_motion()
            # 4) done → back to state 0
            print("latch deployed")
            brain.update_state(0)
            # reset flags
            start_approach  = False
            approach_timer  = 0.0
            latch_attempted = True

    return latch_attempted, approach_timer, start_approach



# main function
if __name__ == "__main__":
    # save latency stat to csv file
    os.makedirs("frame_pic", exist_ok=True)
    frame_count = 0
    file_path = "/home/engine/Documents/ROVVisionCode/vision_latency_data.csv"
    os.makedirs(os.path.dirname(file_path), exist_ok=True)
    csv_file = open(file_path, mode='w', newline='')
    writer = csv.writer(csv_file)

    frame_queue = multiprocessing.Queue(maxsize=1)
    result_queue = multiprocessing.Queue()

    detection_process = multiprocessing.Process(target=detect_tags, args=(frame_queue, result_queue))
    detection_process.start()

    sub = Sub()
    state_machine = brain(sub)
    latch_attempted = False
    approach_timer = 0
    start_approach = False

    video = Video()
    video.run()

    print("stream initializing...")
    while not video.frame_available():
        print("Waiting for frame...")
        cv2.waitKey(30) 
    print("\nStreaming started!")


    while True:
        # starting capturing the video stream
        stream_time = time.time()
        frame = video.frame()

        if frame is not None:
            # filename = f"frame_pic/frame_{frame_count:05d}.png"
            # cv2.imwrite(filename, frame)
            # frame_count += 1
            
            if not frame_queue.full():
                frame_queue.put(frame)
            
            frame_center = (frame.shape[1] // 2, frame.shape[0] // 2)

            if not result_queue.empty():
                detections, tagdetected = result_queue.get()
                
                processing_time = time.time()
                # stream delay
                stream_delay = processing_time - stream_time

                pick_tag_data = None
                smallest_pitch = None
                for tag_id, corners, rvec, tvec in detections:
                    # draw the tag boundary
                    for i in range(4):
                        p1 = tuple(corners[i].astype(int))
                        p2 = tuple(corners[(i + 1) % 4].astype(int))
                        cv2.line(frame, p1, p2, (0, 255, 0), 2)


                    # draw detected ID
                    tag_center = tuple(np.mean(corners, axis=0).astype(int)) # tag center
                    
                    cv2.putText(frame, f"ID: {tag_id}", (tag_center[0] + 120, tag_center[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

                    # Draw 3D Axis
                    draw_axis(frame, rvec, tvec)

                    # get translation (position)
                    x, y, z = tvec.flatten()
                    cv2.putText(frame, f"XYZ: {x:.2f}, {y:.2f}, {z:.2f}m", (tag_center[0] + 120, tag_center[1] + 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)

                    # get rotation (roll, pitch, yaw)
                    rmat, _ = cv2.Rodrigues(rvec)
                    yaw = np.arctan2(rmat[1, 0], rmat[0, 0]) * 180 / np.pi
                    pitch = np.arcsin(-rmat[2, 0]) * 180 / np.pi
                    roll = np.arctan2(rmat[2, 1], rmat[2, 2]) * 180 / np.pi

                    cv2.putText(frame, f"RPY: {roll:.1f}, {pitch:.1f}, {yaw:.1f} deg", (tag_center[0] + 120, tag_center[1] + 60),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)


                    # get the pixel offset from the center of the frame to tag's center
                    px_distance = frame_center[0] - tag_center[0] # x-axis, negative when tag is to the right
                    cv2.putText(frame, f"px_distance: {px_distance}", (tag_center[0], tag_center[1] + 90),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
                    
                    # get the relative angle based on the px_distance
                    # if px_distance is None:
                    #     print("px_distance is none!!!")
                    # # also get the relative angle
                    # # fx = CAMERA_MATRIX[0, 0] # x focal length 
                    # # relative_angle = np.arctan(px_distance/fx) * 180 / np.pi
                    # else:
                    #     print("px_distance:", px_distance)

                    pitch_abs = np.abs(pitch)
                    if smallest_pitch is None or pitch_abs < smallest_pitch and tag_id == 50:
                        smallest_pitch = pitch_abs
                        # pick the tag with the smallest pitch
                        pick_tag_data = [x, z, y, pitch, px_distance/100]
                    
                        
                # x, z, y, pitch, px_distance = pick_tag_data

                if pick_tag_data is not None:
                    x, z, y, pitch, px_distance = pick_tag_data
                    # print(px_distance)
                    # x is left/right, z is forward/backward, y is up/down, pitch is left/right tilt
                    axis_data = [x, z, y, pitch, px_distance]
                    atch_attempted, approach_timer, start_approach = rov_con(state_machine, sub, axis_data,
                                                                                                 tagdetected, approach_timer, 
                                                                                                 latch_attempted, start_approach)
                    # show current state on the frame
                    current_state =state_machine.get_state()
                    Throttle_pwm = round(state_machine.throttle_pid.pwm)
                    Yaw_pwm = round(state_machine.yaw_pid.pwm)
                    Lateral_pwm = round(state_machine.lateral_pid.pwm)
                    thrust_pwm = round(state_machine.surge_pid.pwm)

                    # tag processing delay
                    processing_delay = time.time() - processing_time
                    writer.writerow(["FrameCount", "StreamDelay", "ProcessingDelay", "TotalDelay", 
                                        "TagID", "x", "y", "z", "pitch", "state", 
                                        "ThrottlePWM", "YawPWM", "LateralPWM", "thrustPMW"])
                    writer.writerow([frame_count, stream_delay, processing_delay, stream_delay + processing_delay,
                                         tag_id, x, y, z, pitch, current_state, 
                                         Throttle_pwm, Yaw_pwm, Lateral_pwm, thrust_pwm])
                    
                    cv2.putText(frame, f"state: {current_state} throttle: {Throttle_pwm} ", (tag_center[0], tag_center[1] + 120),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
                    cv2.putText(frame, f"lateral: {Lateral_pwm} yaw: {Yaw_pwm} thrust: {thrust_pwm} ", (tag_center[0], tag_center[1] + 150),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
                    # print("reached control logic here")

                elif state_machine.current_state == 3: latch_attempted, approach_timer, start_approach = rov_con(state_machine, sub, [0,0,0,0,0],
                                                                                                 tagdetected, approach_timer, 
                                                                                                 latch_attempted, start_approach)

            cv2.imshow("ROV Stream Real Time AprilTag Detection", frame)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break # exit loop

    frame_queue.put(None)
    # csv_file.close()
    detection_process.join()
    cv2.destroyAllWindows()
