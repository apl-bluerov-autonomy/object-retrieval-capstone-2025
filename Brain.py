from vehicle import sub
from vision_full_function_classed import Video, CV #Import for cv system and video stream
from PID import PID_controller
import time

'''
open video stream with the axis 
Get axis data from the detected
'''

# This is the main control system for the AUV. It will continuously take in
# directional information from the CV to determine the state and needed to direction
# to move the AUV. 
class brain:
    def __init__(self, sub):
        # Initialize the Sub
        self.sub = sub

        # Initialize pid controllers
        self.lateral_pid = PID_controller('placeholder') #Side to side PID controller
        self.surge_pid = PID_controller('placeholder') #Forward and backward PID controller
        self.throttle_pid = PID_controller('placeholder') #Up and down PID controller
        self.yaw_pid = PID_controller('placeholder') #Yaw PID controller

        # States for vehicle control
        # 0: Idle, 1: TagFound, 2: TagClose, 3: Approachable
        self.states = [0, 1, 2, 3]
        self.current_state = 0 # Start in idle state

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
        self.yaw_pid.range = 200
        print("vehicle in tag found state")
    
    # Tag is close to the vehicle and is in the field of view
    def tag_close(self):
        # Vehicle is in the tag close state, pilot can control the vehicle using the joystick and QGroundControl
        sub.change_mode('ALT_HOLD')
        self.lateral_pid.range = 100
        self.surge_pid.range = 100
        self.throttle_pid.range = 100
        self.yaw_pid.range = 100
        print("vehicle in tag close state")
    
    # Tag is in the field of view and the vehicle is close to the tag
    # The tag is also in the center of the field of view at a zero degree pitch
    def approachable(self):
        # Vehicle is in the approachable state, pilot can control the vehicle using the joystick and QGroundControl
        sub.change_mode('ALT_HOLD')
        self.lateral_pid.range = 50
        self.surge_pid.range = 50
        self.throttle_pid.range = 50
        self.yaw_pid.range = 50
        print("vehicle in approachable state")
    
    # commands the vehicle to perform a latch
    def perform_latch(self):
        self.surge_pid.range = 100 # increase surge range to reach appropriate speed for approach
    
    # Returns PID controlled values for lateral, surge, throttle, and yaw in that order
    # The values in a state-specified range, where 1500 is neutral
    def get_pwm(self, axis_data):
        # Get the PWM values for the vehicle based on the axis data
        # lateral, surge, throttle, yaw
        pwm = [1500, 1500, 1500, 1500]  # Initialize PWM values for each axis
        pwm[0] = self.lateral_pid.command(axis_data[0], 0, time.time())
        pwm[1] = self.surge_pid.command(axis_data[1], 0, time.time())
        pwm[2] = self.throttle_pid.command(axis_data[2], 0, time.time())
        pwm[3] = self.yaw_pid.command(axis_data[3], 0, time.time())
        return pwm
    

    



