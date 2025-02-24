# Import mavutil
from pymavlink import mavutil

#AT LEAST IN SITL, MOVEMENT COMMANDS MUST BE DONE WHILE IN GUIDED MODE
#172.28.240.1:14550
#udpin:192.168.2.1:14550
the_connection = mavutil.mavlink_connection('udpin: 172.28.240.1:14550')

# Wait for the first heartbeat
#   This sets the system and component ID of remote system for the link
the_connection.wait_heartbeat()
print("Heartbeat from system (system %u component %u)" % 
      (the_connection.target_system, the_connection.target_component))

type_mask = int(0b000111111111)


the_connection.mav.send(0, mavutil.mavlink.MAVLink_set_position_target_local_ned_message(10, 
      the_connection.target_system, the_connection.target_component, 
      mavutil.mavlink.MAV_FRAME_LOCAL_NED, type_mask, 
      1, 0, 0, 
      0, 0, 0, 
      0, 0, 0, 
      0, 0))

the_connection.wait_heartbeat()

the_connection.mav.send(0, mavutil.mavlink.MAVLink_set_position_target_local_ned_message(10, 
      the_connection.target_system, the_connection.target_component, 
      mavutil.mavlink.MAV_FRAME_LOCAL_NED, type_mask, 
      -1, 0, 0, 
      0, 0, 0, 
      0, 0, 0, 
      0, 0))