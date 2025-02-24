from pymavlink import mavutil
import sys

class Sub:
    def __init__(self):
        self.the_connection = mavutil.mavlink_connection('udpin:192.168.2.1:14550') 
        self.send_heartbeat()
        self.the_connection.wait_heartbeat()

    def send_heartbeat(self):
        self.the_connection.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0,
            0,
            0
        )

    def arm(self):
        question = input('Do you want to ARM the ROV? y/n: ').lower()
        if question == 'y':
            # Wait for the first heartbeat
            #   This sets the system and component ID of remote system for the link
            self.the_connection.wait_heartbeat()
            print("Heartbeat from system (system %u component %u)" % 
                (self.the_connection.target_system, self.the_connection.target_component))

            self.the_connection.mav.command_long_send(self.the_connection.target_system, self.the_connection.target_component, 
                                                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)

            print("Waiting for the vehicle to arm")
            self.the_connection.motors_armed_wait()
            print('Armed!')
        else:
            print('Goodbye')

    def disarm(self):
        question = input('Do you want to DISARM the ROV? y/n: ').lower()
        if question == 'y':
            self.the_connection.wait_heartbeat()
            print("Heartbeat from system (system %u component %u)" % 
                (self.the_connection.target_system, self.the_connection.target_component))

            # Disarm
            # master.arducopter_disarm() or:
            self.the_connection.mav.command_long_send(
                self.the_connection.target_system,
                self.the_connection.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                0, 0, 0, 0, 0, 0, 0)

            # wait until disarming confirmed
            self.the_connection.motors_disarmed_wait()
            print("Disarmed!")
        else:
            print('Goodbye')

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
    

