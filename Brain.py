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
        self.lateral_pid = PID_controller(-50, 0, 0, 200, 'lateral') #Side to side PID controller
        self.surge_pid = PID_controller(-50, 0, 0, 200, 'thrust') #Forward and backward PID controller
        self.throttle_pid = PID_controller(50, 0, 0, 200, 'throttle') #Up and down PID controller
        self.yaw_pid = PID_controller(4, 0, 0, 50, 'yaw') #Yaw PID controller
        self.tagdetected = False # Flag for tag detection
        self.sub = sub # curious if need to move any commands here out of the brain and into the main loop
        self.controllers = [self.lateral_pid, self.surge_pid, self.throttle_pid, self.yaw_pid]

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
        self.sub.changemode('MANUAL')
        print("vehicle in idle state")
    
    # Tag has been detected and is in the field of view
    def tag_found(self):
        # Vehicle is in the tag found state, pilot can control the vehicle using the joystick and QGroundControl
        #self.sub.changemode('ALT_HOLD')
        self.sub.look_forward()
        self.sub.ensure_armed()
        self.lateral_pid.range = 50
        self.surge_pid.range = 50
        self.throttle_pid.range = 125
        self.yaw_pid.range = 30
        print("vehicle in tag found state")
    
    # Tag is close to the vehicle and is in the field of view
    def tag_close(self):
        # Vehicle is in the tag close state, pilot can control the vehicle using the joystick and QGroundControl
        #self.sub.changemode('ALT_HOLD')
        self.lateral_pid.range = 50
        self.surge_pid.range = 50
        self.throttle_pid.range = 125
        self.yaw_pid.range = 15
        print("vehicle in tag close state")
    
    # Tag is in the field of view and the vehicle is close to the tag
    # The tag is also in the center of the field of view at a zero degree pitch
    def approachable(self):
        # Vehicle is in the approachable state, pilot can control the vehicle using the joystick and QGroundControl
        #self.sub.changemode('ALT_HOLD')
        self.lateral_pid.range = 25
        self.surge_pid.range = 25
        self.throttle_pid.range = 125
        self.yaw_pid.range = 10

    def check_timer(self, tag_detected):
        # Check if the tag has been detected for a while
        if time.time() - self.timer > self.tag_detection_timeout and not tag_detected:
            # If the tag has not been detected for a while, go to idle state
            self.sub.clear_motion()
            self.update_state(0)
            print("Tag detection timeout. Going to idle state.")
        elif tag_detected:
            # If the tag is detected, reset the timer
            self.timer = time.time()
    
    # Returns PID controlled values for lateral, surge, throttle, and yaw in that order
    # The values in a state-specified range, where 1500 is neutral
    def get_pwm(self, axis_data, target_ranges):
        # Get the PWM values for the vehicle based on the axis data
        # lateral, surge, throttle, yaw
        pwm = [1500, 1500, 1500, 1500, 1500]  # Initialize PWM values for each axis
        pwm[0] = self.lateral_pid.command(axis_data[0], target_ranges[0], time.time())
        pwm[1] = self.surge_pid.command(axis_data[1], target_ranges[1], time.time())
        pwm[2] = self.throttle_pid.command(axis_data[2], target_ranges[2], time.time())
        pwm[3] = self.yaw_pid.command(axis_data[3], target_ranges[3], time.time())
        pwm[4] = self.yaw_pid.command(axis_data[4], target_ranges[4], time.time())
        return pwm