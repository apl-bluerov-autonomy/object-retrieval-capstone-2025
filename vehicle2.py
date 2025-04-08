from pymavlink import mavutil
import sys
from functools import wraps
import time

class Sub:
    def __init__(self, client=True):
        #172.28.240.1:14550 for sim
        #udpin:192.168.2.1:14550 for physical testing
        self.the_connection = mavutil.mavlink_connection('udpin:192.168.2.1:14550') 

        print("connection formed!")

        # send regular heartbeats, as a ground control station
        heartbeat = mavutil.periodic_event(1) # 1 Hz heartbeat
        display = mavutil.periodic_event(5) # 5 Hz output (every 0.2 seconds)

        start = time.time()
        duration = 1000 # seconds

        while time.time() - start < duration:
            print("we're so in there")
            if heartbeat.trigger():
                self.the_connection.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0,0,0)
                print("heartbeated")
            # read messages every iteration (to not fall behind)
            att = self.the_connection.recv_match(type='ATTITUDE', blocking=True)

        if display.trigger():
            print(att.roll, att.pitch, att.yaw)

        self.target = (self.the_connection.target_system, self.the_connection.target_component)

    def arm(self):
        self.the_connection.mav.command_long_send(self.the_connection.target_system, self.the_connection.target_component, 
                                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)

        print("Waiting for the vehicle to arm")
        self.the_connection.motors_armed_wait()
        print('Armed!')

    def disarm(self):

        # Disarm
        # self.the_connection.arducopter_disarm() or:
        self.the_connection.mav.command_long_send(
            self.the_connection.target_system,
            self.the_connection.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0, 0, 0, 0, 0, 0, 0)

        # wait until disarming confirmed
        self.the_connection.motors_disarmed_wait()
        print("Disarmed!")

    #Will parse into specific modes in final version
    def changemode(self):
        msg = self.the_connection.recv_match(type = 'HEARTBEAT', blocking = False)
        if msg:
            mode = mavutil.mode_string_v10(msg)
            print('Current mode ', mode)

        print('Mode options: ', list(self.the_connection.mode_mapping().keys()))
        mode = input('Change mode?').upper()

        # Check if mode is available
        if mode not in self.the_connection.mode_mapping():
            print('Unknown mode : {}'.format(mode))
            print('Try:', list(self.the_connection.mode_mapping().keys()))
            sys.exit(1)

        # Get mode ID
        mode_id = self.the_connection.mode_mapping()[mode]
        # Set new mode
        # self.the_connection.mav.command_long_send(
        #    self.the_connection.target_system, self.the_connection.target_component,
        #    mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
        #    0, mode_id, 0, 0, 0, 0, 0) or:
        # self.the_connection.set_mode(mode_id) or:
        self.the_connection.mav.set_mode_send(
            self.the_connection.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id)
        
        count = 1
        while True:
            msg = self.the_connection.recv_match(type = 'HEARTBEAT', blocking = False)
            if msg:
                mode = mavutil.mode_string_v10(msg)
                print(mode)
                count += 1
                if (count > 5): break

    #Change to depthhold mode
    def hold(self):
        msg = self.the_connection.recv_match(type = 'HEARTBEAT', blocking = False)
        if msg:
            mode = mavutil.mode_string_v10(msg)
            print('Current mode ', mode)

        print('Mode options: ', list(self.the_connection.mode_mapping().keys()))
        mode = 'ALT_HOLD'

        # Check if mode is available
        if mode not in self.the_connection.mode_mapping():
            print('Unknown mode : {}'.format(mode))
            print('Try:', list(self.the_connection.mode_mapping().keys()))
            sys.exit(1)

        # Get mode ID
        mode_id = self.the_connection.mode_mapping()[mode]
        # Set new mode
        self.the_connection.mav.set_mode_send(
            self.the_connection.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id)
    
    def set_servo_pwm(self, servo_n, microseconds):
        """ Sets AUX 'servo_n' output PWM pulse-width.

        Uses https://mavlink.io/en/messages/common.html#MAV_CMD_DO_SET_SERVO

        'servo_n' is the AUX port to set (assumes port is configured as a servo).
            Valid values are 1-3 in a normal BlueROV2 setup, but can go up to 8
            depending on Pixhawk type and firmware.
        'microseconds' is the PWM pulse-width to set the output to. Commonly
            between 1100 and 1900 microseconds.

        """
        # self.the_connection.set_servo(servo_n+8, microseconds) or:
        self.the_connection.mav.command_long_send(
            self.the_connection.target_system, self.the_connection.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
            0,            # first transmission of this command
            servo_n + 8,  # servo instance, offset by 8 MAIN outputs
            microseconds, # PWM pulse-width
            0,0,0,0,0     # unused parameters
        )
    
    def look_at(self, tilt, roll=0, pan=0):
        """
        Moves gimbal to given position
        Args:
            tilt (float): tilt angle in centidegrees (0 is forward)
            roll (float, optional): pan angle in centidegrees (0 is forward)
            pan  (float, optional): pan angle in centidegrees (0 is forward)
        """
        self.the_connection.mav.command_long_send(
        self.the_connection.target_system,
        self.the_connection.target_component,
        mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
        1,
        tilt,
        roll,
        pan,
        0, 0, 0,
        mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING)
    

    # Next 4 commands are pulled from @patrickelectric
    def look_down(self) -> None:
        self.look_at(-90)

    def look_forward(self) -> None:
        self.look_at(10)

    def open_gripper(self) -> None:
        self.set_servo_pwm(1, 2500)

    def close_gripper(self) -> None:
        self.set_servo_pwm(1, 900)

    #https://gist.github.com/ES-Alexander/ee1dd479dd728b7cef1bf936f9114e71#file-rc_override_example-py-L101-L105 
    def send_rc(self, rcin1=65535, rcin2=65535, rcin3=65535, rcin4=65535,
                rcin5=65535, rcin6=65535, rcin7=65535, rcin8=65535,
                rcin9=65535, rcin10=65535, rcin11=65535, rcin12=65535,
                rcin13=65535, rcin14=65535, rcin15=65535, rcin16=65535,
                rcin17=65535, rcin18=65535, *, # keyword-only from here
                pitch=None, roll=None, throttle=None, yaw=None, forward=None,
                lateral=None, camera_pan=None, camera_tilt=None, lights1=None,
                lights2=None, video_switch=None):
        ''' Sets all 18 rc channels as specified.
        Values should be between 1100-1900, or left as 65535 to ignore.
        Can specify values:
            positionally,
            or with rcinX (X=1-18),
            or with default RC Input channel mapping names
              -> see https://ardusub.com/developers/rc-input-and-output.html
        It's possible to mix and match specifier types (although generally
          not recommended). Default channel mapping names override positional
          or rcinX specifiers.
        '''
        rc_channel_values = (
            pitch        or rcin1,
            roll         or rcin2,
            throttle     or rcin3,
            yaw          or rcin4,
            forward      or rcin5,
            lateral      or rcin6,
            camera_pan   or rcin7,
            camera_tilt  or rcin8,
            lights1      or rcin9,
            lights2      or rcin10,
            video_switch or rcin11,
            rcin12, rcin13, rcin14, rcin15, rcin16, rcin17, rcin18
        )

        print("Sending RC")
        self.the_connection.mav.rc_channels_override_send(
            *self.target,
            *rc_channel_values
        )

    def clear_motion(self, stopped_pwm=1500):
        ''' Sets all 6 motion direction RC inputs to 'stopped_pwm'. '''
        print("Clearing motion")
        self.send_rc(*[stopped_pwm]*6)

    def disconnect(self):
        ''' End the MAVLink connection. '''
        print('disconnect -> closing MAVLink connection')
        self.the_connection.close()