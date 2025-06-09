from pymavlink import mavutil
import sys
import weakref
from functools import wraps
from functools import partial
from mavactive import mavactive, mavutil, mavlink
import time
import logging

logging.NOTE = logging.INFO - 5
logging.addLevelName(logging.NOTE, 'NOTE')
class NoteLogger(logging.getLoggerClass()):
    def note(self, msg, *args, **kwargs):
        if self.isEnabledFor(logging.NOTE):
            self._log(logging.NOTE, msg, args, **kwargs)

logging.setLoggerClass(NoteLogger)
logging.note = partial(NoteLogger.note, logging.getLogger())

# This class is used to connect to the vehicle and send commands
# It uses the pymavlink library to communicate with the vehicle
# The connection can be made to a MAVLink client or server
# The class provides methods to arm, disarm, change mode, set servo PWM,
# look at a specific angle, open/close gripper, send RC commands,
# and clear motion commands.
class Sub:
    def __init__(self, client=True):
        #localhost:14550 for sitl testing
        #udpin:192.168.2.1:14550 for physical testing
        self.the_connection = mavutil.mavlink_connection('udpin:192.168.2.1:14550') 

        if client:
            logging.debug('connecting to MAVLink client...')
            self.the_connection.wait_heartbeat()
        else:
            logging.debug('connecting to MAVLink server...')
            self._server_wait_conn()

        logging.info('MAVLink connection successful')

        # send regular heartbeats, as a ground control station
        self.heart = mavactive(self.the_connection, mavlink.MAV_TYPE_GCS)
        self._finalizer = weakref.finalize(self, self.cleanup)

        self.target = (self.the_connection.target_system, self.the_connection.target_component)

    # Wait for the server to respond to the ping command
    # This is used when connecting to a MAVLink server
    def _server_wait_conn(self):
        while 'waiting for server to respond':
            self.the_connection.mav.ping_send(int(time.time() * 1e6), 0, 0, 0)
            if self.the_connection.recv_match():
                break
            time.sleep(0.5)

    # Messaging the vehicle to arm it
    def arm(self):
        self.the_connection.mav.command_long_send(self.the_connection.target_system, self.the_connection.target_component, 
                                           mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)

        print("Waiting for the vehicle to arm")
        self.the_connection.motors_armed_wait()
        print('Armed!')

    #From @patrickelectric
    # Decorator to ensure the vehicle is armed before executing a function
    def ensure_armed(func):
        @wraps(func)
        def wrapper(self, *args, **kwargs):
            #if not self.is_vehicle_armed():
                #self.force_arm()
            return func(self, *args, **kwargs)
        return wrapper

    # Messaging the vehicle to disarm it
    def disarm(self):
        self.the_connection.mav.command_long_send(
            self.the_connection.target_system,
            self.the_connection.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0, 0, 0, 0, 0, 0, 0)

        # wait until disarming confirmed
        self.the_connection.motors_disarmed_wait()
        print("Disarmed!")

    #All mode allowed command for changing the ROV's current mode
    # mode must be a string
    def changemode(self, mode):
        # Check if mode is available
        if mode not in self.the_connection.mode_mapping():
            print('Unknown mode : {}'.format(mode))
            print('Try:', list(self.the_connection.mode_mapping().keys()))
            sys.exit(1)

        # Get mode ID
        mode_id = self.the_connection.mode_mapping()[mode]
        # Set new mode
        self.the_connection.mav.command_long_send(
           self.the_connection.target_system, self.the_connection.target_component,
           mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
           0, mode_id, 0, 0, 0, 0, 0)

    # Command for setting the ROV to depth_hold mode
    # Currently not functioning properly
    def depth_hold(self):
        mode = 'ALT_HOLD'

        # Check if mode is available
        if mode not in self.the_connection.mode_mapping():
            print('Unknown mode : {}'.format(mode))
            print('Try:', list(self.the_connection.mode_mapping().keys()))
            sys.exit(1)

        # Get mode ID
        mode_id = self.the_connection.mode_mapping()[mode]
        # Set new mode
        self.the_connection.mav.command_long_send(
           self.the_connection.target_system, self.the_connection.target_component,
           mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
           0, mode_id, 0, 0, 0, 0, 0)
    
    #@patrickelectric
    # Command for operating the servo outputs on the ROV
    # Generally used for controlling ROV lights and gripper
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
    
    # Command for moving the gimbal to a specific position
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
    

    # Commands for looking at specific angles and operating the gripper
    def look_down(self) -> None:
        self.look_at(-90)

    def look_forward(self) -> None:
        self.look_at(-20)

    def open_gripper(self) -> None:
        self.set_servo_pwm(1, 2500)

    def close_gripper(self) -> None:
        self.set_servo_pwm(1, 900)

    #https://gist.github.com/ES-Alexander/ee1dd479dd728b7cef1bf936f9114e71#file-rc_override_example-py-L101-L105 
    """ Copyright 2022 ES-Alexander

    Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:

    The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
    """
    # Sends RC channel overrides to the vehicle.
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
        # Set default values for rc channels if not specified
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
        logging.info(rc_channel_values[4])
        logging.debug(rc_channel_values)
        print(rc_channel_values[4])
        self.the_connection.mav.rc_channels_override_send(
            *self.target,
            *rc_channel_values
        )
        
    # Clears all RC inputs by sending 'stopped_pwm' to all channels.
    def clear_motion(self, stopped_pwm=1500):
        ''' Sets all 6 motion direction RC inputs to 'stopped_pwm'. '''
        logging.info('clear_motion')
        self.send_rc(*[stopped_pwm]*6)

    # Disconnects the MAVLink connection
    def disconnect(self):
        ''' End the MAVLink connection. '''
        logging.info('disconnect -> closing MAVLink connection')
        self.the_connection.close()

    # Cleans up the MAVLink connection and stops sending heartbeats
    def cleanup(self, *, disconnect=True):
        ''' Attempt to disarm, then stop sending heartbeats.
            Optionally disconnect (true by default).
        '''
        try:
            self.disarm()
        except OSError:
            pass
        self.heart.kill()
        
        if disconnect:
            self.disconnect()