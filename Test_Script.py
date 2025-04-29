from pymavlink import mavutil
import sys
from functools import wraps
import logging
import time
import argparse
from vehicle import Sub
# flake8: noqa ~ this is to ignore flake8 errors (can be ignored)

'''
This script is designed to allow user input (in the script) for the pwm commands as required for safe
testing of the ROV, as well as time we want each movement command to run, how long we want the initial
downward movement to run, and how long we want to pause between each test.
To run script type "pythong Scripting.pi --test_type" with test_type as desired:
    --arm: test arming
    --disarm: test disarming
    --camera: test camera movement
    --gripper: test gripper
    --lights: test lights
    --movement: test movement
    --all: run all tests
    No argument: run all tests
'''

# PWM chosen according to https://www.ardusub.com/developers/rc-input-and-output.html
# Values may range from 1100-1900 with 1500 as the center point
lights_on_pwm = 1200
lights_off_pwm = 1100
neg_pwm = 1400
pos_pwm = 1550
t_down = 1.0
t_pause = 1.0
t_run_cmd = 2

def pause(t):
    time.sleep(t)

def run_tests(test_arm=True, test_disarm=True, test_camera=True, 
             test_gripper=True, test_lights=True, test_vertical=True, test_surge=True, test_yaw=True,
             test_lateral=True,  test_movement=True):
    """Run selected tests on the ROV"""
    
    # Initialize the Submarine
    print("Initializing Submarine")
    sub = Sub()
    print("Initialized")

    # Testing Sub Arming
    if test_arm:
        print("Testing Submarine Arming")
        sub.arm()
        print("Submarine Arming Successful")
        pause(t_pause)

    # Testing Sub Disarming
    if test_disarm:
        print("Testing Submarine Disarming")
        sub.disarm()
        print("Submarine Disarming Successful")
        pause(t_pause)


    # Testing Camera Control
    if test_camera:
        print("Testing Camera Control")
        sub.look_forward()
        pause(t_run_cmd)
        #sub.look_down()
        pause(t_run_cmd)
        #sub.look_forward()
        print("Camera Control Successful")
        pause(t_pause)

    # Testing Gripper Control
    if test_gripper:
        print("Testing Gripper Control")
        sub.open_gripper()
        print("opened")
        pause(t_run_cmd + 1)
        sub.close_gripper()
        print("Gripper Control Successful")
        pause(t_pause)

    # Testing Lights
    if test_lights:
        print("Testing Sub Lights")
        sub.send_rc(lights1=lights_on_pwm)
        pause(t_run_cmd)
        sub.send_rc(lights1=lights_off_pwm)
        print("Lights Control Successful")
        pause(t_pause)
    
    #Vetical Movement test
    if test_vertical:
        sub.arm()
        print("Testing Vertical Movement")
        t = time.time()
        while True:
            pause(0.1)
            sub.send_rc(throttle=neg_pwm)
            if time.time() - t > 5:
                print("Time is up")
                break
        sub.clear_motion()
        print("moving up")
        t = time.time()
        while True:
            pause(0.1)
            sub.send_rc(throttle=pos_pwm)
            if time.time() - t > 5:
                print("Time is up")
                break
        pause(t_run_cmd)
        sub.clear_motion()
        print("Vertical Movement Successful")
        pause(t_pause)
    
    if test_surge:
        print("Testing Surge Movement")
        sub.arm()
        # sub.send_rc(forward=1600)
        # pause(t_run_cmd + 5)
        # sub.clear_motion()
        # pause(t_run_cmd)
        print("moving back")
        t = time.time()
        while True:
            pause(0.1)
            sub.send_rc(forward=1600)
            #pause(0.1)
            #sub.clear_motion()
            if time.time() - t > 5:
                print("Time is up")
                break
            sub.arm()
        sub.send_rc(forward = 1400)
        pause(t_run_cmd)
        sub.clear_motion()
        print("Surge Movement Successful")
        pause(t_pause)
    
    if test_yaw:
        sub.arm()
        print("Testing Yaw Movement")
        sub.send_rc(yaw=1550)
        pause(t_run_cmd)
        #sub.clear_motion()
        #sub.send_rc(yaw=neg_pwm)
        pause(t_run_cmd)
        print("Yaw Movement Successful")
        pause(t_pause)

    if test_lateral:
        print("Testing Lateral Movement")
        sub.send_rc(lateral=pos_pwm)
        pause(t_run_cmd)
        sub.send_rc(lateral=neg_pwm)
        pause(t_run_cmd)
        sub.clear_motion()
        print("Lateral Movement Successful")
        pause(t_pause)


    # Testing Sub Movement
    # PWM chosen according to https://www.ardusub.com/developers/rc-input-and-output.html
    if test_movement:
        sub.arm()
        sub.depth_hold()

        # Vertical Movement
        print("Testing Vertical Movement")
        #sub.send_rc(throttle=neg_pwm)
        #pause(t_run_cmd)
        sub.clear_motion()
        sub.send_rc(throttle=neg_pwm)
        pause(t_run_cmd)
        sub.send_rc(throttle=pos_pwm)
        pause(t_run_cmd)
        sub.clear_motion()
        print("Vertical Movement Successful")
        pause(t_pause)

        # Forward-Backward Movement
        print("Testing Forward-Backward Movement")
        sub.send_rc(forward=pos_pwm)
        pause(t_run_cmd)
        sub.clear_motion()
        sub.send_rc(forward=neg_pwm)
        pause(t_run_cmd)
        sub.clear_motion()
        print("Forward-Backward Movement Successful")
        pause(t_pause)

        # Lateral Movement
        print("Testing Lateral Movement")
        sub.send_rc(lateral=pos_pwm)
        pause(t_run_cmd)
        sub.clear_motion()
        sub.send_rc(lateral=neg_pwm)
        pause(t_run_cmd)
        sub.clear_motion()
        print("Lateral Movement Successful")
        pause(t_pause)

        # Roll Movement
        print("Testing Roll Movement")
        sub.send_rc(roll=pos_pwm)
        pause(t_run_cmd)
        sub.clear_motion()
        sub.send_rc(roll=neg_pwm)
        pause(t_run_cmd)
        sub.clear_motion()
        print("Roll Movement Successful")
        pause(t_pause)

        # Yaw Movement
        print("Testing Yaw Movement")
        sub.send_rc(yaw=pos_pwm)
        pause(t_run_cmd)
        sub.clear_motion()
        sub.send_rc(yaw=neg_pwm)
        pause(t_run_cmd)
        sub.clear_motion()
        print("Yaw Movement Successful")
        pause(t_pause)

        sub.disarm()
        print("All Movement Tests Successful")
        pause(t_pause)

    






if __name__ == "__main__":
    parser = argparse.ArgumentParser(description='Test ROV functionality')
    parser.add_argument('--arm', action='store_true', help='Test arming')
    parser.add_argument('--disarm', action='store_true', help='Test disarming')
    parser.add_argument('--camera', action='store_true', help='Test camera movement')
    parser.add_argument('--gripper', action='store_true', help='Test gripper')
    parser.add_argument('--lights', action='store_true', help='Test lights')
    parser.add_argument('--movement', action='store_true', help='Test movement')
    parser.add_argument('--vertical', action='store_true', help='Test Vertical Movement')
    parser.add_argument('--surge', action='store_true', help='Test Surge Movement')
    parser.add_argument('--yaw', action='store_true', help='Test Yaw Movement')
    parser.add_argument('--lateral', action='store_true', help='Test Lateral Movement')
    parser.add_argument('--all', action='store_true', help='Run all tests')
    
    args = parser.parse_args()
    
    # If --all is specified or no arguments are given, run all tests
    run_all = args.all or not (args.arm or args.disarm or args.camera or 
                              args.gripper or args.lights or args.vertical or
                              args.surge or args.yaw or args.lateral
                              or args.movement)
    
    try:
        run_tests(
            test_arm=args.arm or run_all,
            test_disarm=args.disarm or run_all,
            test_camera=args.camera or run_all,
            test_gripper=args.gripper or run_all,
            test_lights=args.lights or run_all,
            test_vertical=args.vertical or run_all,
            test_surge=args.surge or run_all,
            test_yaw=args.yaw or run_all,
            test_lateral=args.lateral or run_all,
            test_movement=args.movement or run_all
        )
    except KeyboardInterrupt:
        print("\nTest interrupted. Attempting to disarm...")
        try:
            sub = Sub()
            sub.clear_motion()
            sub.disarm()
        except:
            print("Could not safely disarm. Please check ROV status.")
    except Exception as e:
        print(f"Error during test: {e}")