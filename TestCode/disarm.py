from pymavlink import mavutil

# Start a connection listening on a UDP port
# When performing simulation with SITL, the connection should be set to the 
# output listed on the "mavproxy.py" "--out" line of the SITL startup code
# FOR Jackson's SITL: 172.28.240.1:14550
# default: udpin:localhost:14550
# ArduSub startup command: sim_vehicle.py -L RATBeach --out=udp:0.0.0.0:14550 --map --console
the_connection = mavutil.mavlink_connection('udp:192.168.2.1:14550')

# Wait for the first heartbeat
#   This sets the system and component ID of remote system for the link
the_connection.wait_heartbeat()
print("Heartbeat from system (system %u component %u)" % 
      (the_connection.target_system, the_connection.target_component))

# Disarm
# master.arducopter_disarm() or:
the_connection.mav.command_long_send(
    the_connection.target_system,
    the_connection.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0,
    0, 0, 0, 0, 0, 0, 0)

# wait until disarming confirmed
the_connection.motors_disarmed_wait()
print("Disarmed!")