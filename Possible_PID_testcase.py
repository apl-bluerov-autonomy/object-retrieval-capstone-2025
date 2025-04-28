from PID import PID_controller
import time
from vehicle import Sub

# Importing classes
sub = Sub()
PID_yaw = PID_controller(7, 0.1, 0.05, 30)
t = time.time()

# Example values for testcase
yaw_pos = ''' Read in the yaw position from the vehicle '''
yaw_target = 0.0
stable_count = 0


pwm_yaw = PID_yaw.command(yaw_pos, yaw_target, t)
while stable_count < 10:
    sub.send_rc(yaw=pwm_yaw)
    pwm_yaw = PID_yaw.command(yaw_pos, yaw_target, t)
    pwm_diff = abs(pwm_yaw - pwm_yaw.prev_pwm)
    if not (PID_yaw.isClamped) and (pwm_diff < 0.1):
        stable_count += 1
    else:
        stable_count = 0
    time.sleep(0.1)

    yaw_pos = ''' Read in the yaw position from the vehicle '''
