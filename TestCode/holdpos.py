import sys
# Import mavutil
from pymavlink import mavutil

# Create the connection
the_connection = mavutil.mavlink_connection('172.28.240.1:14550')
# Wait a heartbeat before sending commands
the_connection.wait_heartbeat()

# Choose a mode
mode = 'STABILIZE'

# Check if mode is available
if mode not in the_connection.mode_mapping():
    print('Unknown mode : {}'.format(mode))
    print('Try:', list(the_connection.mode_mapping().keys()))
    sys.exit(1)

# Get mode ID
mode_id = the_connection.mode_mapping()[mode]
# Set new mode
# the_connection.mav.command_long_send(
#    the_connection.target_system, the_connection.target_component,
#    mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
#    0, mode_id, 0, 0, 0, 0, 0) or:
# the_connection.set_mode(mode_id) or:
the_connection.mav.set_mode_send(
    the_connection.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    mode_id)

while True:
    msg = the_connection.recv_match(type = 'HEARTBEAT', blocking = False)
    if msg:
        mode = mavutil.mode_string_v10(msg)
        print(mode)
        break