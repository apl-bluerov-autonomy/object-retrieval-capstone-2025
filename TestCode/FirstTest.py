from pymavlink import mavutil

# Start a connection listening on a UDP port
# When performing simulation with SITL, the connection should be set to the output listed on the "mavproxy.py" "--out" line of the SITL startup code
the_connection = mavutil.mavlink_connection('udpin:localhost:14550')

# Wait for the first heartbeat
#   This sets the system and component ID of remote system for the link
the_connection.wait_heartbeat()
print("Heartbeat from system (system %u component %u)" % (the_connection.target_system, the_connection.target_component))

# Once connected, use 'the_connection' to get and send messages