from vehicle import sub
from vision_full_function_classed import Video, CV #Import for cv system and video stream
from PID import PID_controller
import time
import numpy as np

'''
open video stream with the axis 
Get axis data from the detected
'''

# This is the main control system for the AUV. It will continuously take in
# directional information from the CV to determine the state and needed to direction
# to move the AUV. 
class brain:
    def __init__(self, sub):

        # Initialize pid controllers
        self.lateral_pid = PID_controller('placeholder') #Side to side PID controller
        self.surge_pid = PID_controller('placeholder') #Forward and backward PID controller
        self.throttle_pid = PID_controller('placeholder') #Up and down PID controller
        self.yaw_pid = PID_controller('placeholder') #Yaw PID controller
        self.tagdetected = False # Flag for tag detection
        self.sub = sub # curious if need to move any commands here out of the brain and into the main loop

        # States for vehicle control
        # 0: Idle, 1: TagFound, 2: TagClose, 3: Approachable
        self.states = [0, 1, 2, 3]
        self.current_state = 0 # Start in idle state

        # Timer for tag detection loss failsafe
        self.timer = time.time()
        self.tag_detection_timeout = 2  # seconds
    # Helper command for updating the state of the vehicle
    # This function will be called in the main loop to update the state of the vehicle
    def update_state(self, state):
        if state not in self.states:
            raise ValueError("Invalid state. Must be one of: {}".format(self.states))
        # Update the current state of the vehicle
        self.current_state = state
    
        print("Current state: {}".format(self.current_state))
        # Update the vehicle control based on the current state
        if self.current_state == 0:
            self.idle()
        elif self.current_state == 1:
            self.tag_found()
        elif self.current_state == 2:
            self.tag_close()
        elif self.current_state == 3:
            self.approachable()
        else:
            self.idle()
    def get_state(self):
        return self.current_state
    
    # No tag has been detected for a while
    def idle(self):
        # Allow the pilot to control the vehicle using the joystick and QGroundControl
        sub.change_mode('MANUAL')
        print("vehicle in idle state")
    
    # Tag has been detected and is in the field of view
    def tag_found(self):
        # Vehicle is in the tag found state, pilot can control the vehicle using the joystick and QGroundControl
        sub.change_mode('ALT_HOLD')
        self.lateral_pid.range = 200
        self.surge_pid.range = 200
        self.throttle_pid.range = 200
        self.yaw_pid.range = 50
        print("vehicle in tag found state")
    
    # Tag is close to the vehicle and is in the field of view
    def tag_close(self):
        # Vehicle is in the tag close state, pilot can control the vehicle using the joystick and QGroundControl
        sub.change_mode('ALT_HOLD')
        self.lateral_pid.range = 100
        self.surge_pid.range = 100
        self.throttle_pid.range = 100
        self.yaw_pid.range = 50
        print("vehicle in tag close state")
    
    # Tag is in the field of view and the vehicle is close to the tag
    # The tag is also in the center of the field of view at a zero degree pitch
    def approachable(self):
        # Vehicle is in the approachable state, pilot can control the vehicle using the joystick and QGroundControl
        sub.change_mode('ALT_HOLD')
        self.lateral_pid.range = 50
        self.surge_pid.range = 50
        self.throttle_pid.range = 100
        self.yaw_pid.range = 50
        print("vehicle in approachable state")

    def check_timer(self, tag_detected):
        # Check if the tag has been detected for a while
        if time.time() - self.timer > self.tag_detection_timeout and not tag_detected:
            # If the tag has not been detected for a while, go to idle state
            self.update_state(0)
            print("Tag detection timeout. Going to idle state.")
        elif tag_detected:
            # If the tag is detected, reset the timer
            self.timer = time.time()
            print("Tag detected. Resetting timer.")
    
    # Returns PID controlled values for lateral, surge, throttle, and yaw in that order
    # The values in a state-specified range, where 1500 is neutral
    def get_pwm(self, axis_data, target_ranges):
        # Get the PWM values for the vehicle based on the axis data
        # lateral, surge, throttle, yaw
        pwm = [1500, 1500, 1500, 1500]  # Initialize PWM values for each axis
        pwm[0] = self.lateral_pid.command(axis_data[0], target_ranges[0], time.time())
        pwm[1] = self.surge_pid.command(axis_data[1], target_ranges[1], time.time())
        pwm[2] = self.throttle_pid.command(axis_data[2], target_ranges[2], time.time())
        pwm[3] = self.yaw_pid.command(axis_data[3], target_ranges[3], time.time())
        return pwm

#Function has been moved to vision_full_function_classed.py
def rov_con(brain, sub, axis_data, tagdetected, approach_timer, latch_attempted):
    # brain = brain(sub) must be called before this function
    # ADD IN CLEAR MOTION STATEMENTS FOR LACK OF TAG DETECTION

    # axis_data = [x, z, y, pitch] - x is left/right, z is forward/backward, y is up/down, pitch is laft/right tilt
    # x: right - positive, y: downward - positive, z: positive facing outward out of the camera
    # pitch: counterclockwise (right to the center) - positive  

    # tag found target z is 1 meter
    # tag close target z is 0.5 meters
    # approachable target z is 0.5 meters and pitch is between -5 and 5 degrees

    # This will be held in the main cv loop
    approach_timer = 0 # Timer for the approach state
    latch_attempted = False # Flag for latch attempt
    brain.check_timer(tagdetected) # assume there is a usable detection flag

    # Keep in the function

    current_state = brain.get_state()
    if tagdetected and not latch_attempted:
        if current_state == 0: brain.update_state(1) # Tag found
        elif current_state == 1 and z <= 1: brain.update_state(2) # Tag close
        elif current_state == 2 and z <= 0.5 and np.abs(pitch) <= 5: brain.update_state(3) # Approachable
    elif not tagdetected and not latch_attempted: 
        sub.clear_motion() # Clear motion if no tag is detected
        print("Tag not detected. Clearing motion.")
        return last_data, latch_attempted, approach_timer # Return the last data and flags
    
    current_state = brain.get_state()

    # If the tag is detected, move towards the tag and keepthe tag in the center of the field of view
    if current_state == 1:
        target_ranges = [0, 1, 0, 0] #x, z, y, pitch - only x and z are used for tag found
        # Get the PWM values for the vehicle based on the axis data
        pwm = brain.get_pwm(axis_data, target_ranges, time.time()) # x, z, y, pitch
        if 0.25 < np.abs(axis_data[2], target_ranges[2]):
            sub.send_rc(throttle = pwm[2])
        elif 0.5 < np.abs(axis_data[0], target_ranges[0]):
            sub.send_rc(lateral = pwm[0])
        elif 1 < np.abs(axis_data[1], target_ranges[1]):
            sub.send_rc(forward = pwm[1])
    
    elif current_state == 2:
        last_data = axis_data # Save the last axis data for use in the next loop
        target_ranges = [0.5, 0.5, 0, 0] #x, z, y, pitch - x, z, and pitch are used for tag close
        # Get the PWM values for the vehicle based on the axis data
        pwm = brain.get_pwm(axis_data, target_ranges, time.time())
        if 0.25 < np.abs(axis_data[2]):
            sub.send_rc(throttle = pwm[2])
        elif 0.5 < np.abs(axis_data[0]):
            sub.send_rc(lateral = pwm[0])
        elif 5 < np.abs(axis_data[3]):
            sub.send_rc(yaw = pwm[3])
        elif target_ranges[1] < np.abs(axis_data[1]):
            sub.send_rc(forward = pwm[1])
    
    elif current_state == 3:
        last_data = axis_data # Save the last axis data for use in the next loop
        target_ranges = [0, 0, -0.5, 0]
        # Get the PWM values for the vehicle based on the axis data
        pwm = brain.get_pwm(axis_data, target_ranges, time.time())
        if tagdetected and target_ranges[2] < axis_data[2]:
            sub.send_rc(throttle = pwm[2])
            approach_timer = time.time()
            print("starting the approach timer!")

        elif time.time() - approach_timer > 1 and not latch_attempted:
            sub.send_rc(forward = 100)
            if time.time() - approach_timer > 2:
                latch_attempted = True
                sub.clear_motion()
                print("latch attempted - you have 3 seconds to cancel latch deployment")

        elif time.time() - approach_timer > 5 and latch_attempted:
            print("latch deployed")
            brain.update_state(0)
            approach_timer = 0

    return latch_attempted, approach_timer