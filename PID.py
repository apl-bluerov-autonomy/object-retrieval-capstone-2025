# flake8: noqa
import time
import datetime
import csv
import os

class PID_controller:
    '''
    A simple PID controller. The user needs to provide the following
    parameters:
    1. kp: Proportional gain
    2. ki: Integral gain
    3. kd: Derivative gain
    4. range: The range of the PWM signal. This is used to determine
       the maximum and minimum PWM values.
    '''
    def __init__(self, kp, ki, kd, range, type):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.range = range
        self.prev_error = 0.0
        self.prev_pwm = 0.0
        self.integral = 0.0

        self.error = 0.0
        self.isSat = False
        self.t0 = time.time()
        self.isClamped = False
        self.pwm_max = range / 2
        self.pwm_min = -range / 2
        self.pwm = 0

        self.type = type
        current_time = datetime.datetime.now().strftime("%Y-%m-%d_%H_%M_%S")

        # Prepare CSV file
        data_dir = "pid_data"
        os.makedirs(data_dir, exist_ok=True)
        self.file_name = f"{data_dir}/PID_{self.type}_{current_time}.csv"

        # Define headers and write them once
        self.fieldnames = [
            'Time', 'PWM', 'Error', 'Integral', 'Derivative',
            'Saturated', 'Clamped', 'Measurement',
            'PWM_ideal', 'PWM_error', 'PWM_derivative', 'PWM_integral'
        ]
        with open(self.file_name, 'w', newline='') as csvfile:
            writer = csv.DictWriter(csvfile, fieldnames=self.fieldnames)
            writer.writeheader()


    def sign(self, val):
        '''Return the sign of val.'''
        return 0 if val == 0 else val / abs(val)

    def saturate(self, pwm):
        '''Clamp pwm to [pwm_min, pwm_max].'''
        if pwm > self.pwm_max:
            self.isSat = True
            return self.pwm_max
        if pwm < self.pwm_min:
            self.isSat = True
            return self.pwm_min
        self.isSat = False
        return pwm

    def clamp(self):
        '''
        Determine if we should freeze the integral term:
        only if saturated and error & prev_pwm share the same sign.
        '''
        return self.isSat and (self.sign(self.error) == self.sign(self.prev_pwm))

    def update_gains(self, kp, ki, kd):
        '''Update PID gains on the fly.'''
        self.kp, self.ki, self.kd = kp, ki, kd

    def command(self, meas, target, t):
        '''
        Compute the new PWM based on measurement, target, and current time,
        then log a row into CSV (opens and closes file each call).
        '''
        # -- store prior values --
        self.prev_error = self.error
        self.prev_pwm   = self.pwm

        # -- timing --
        dt = t - self.t0
        self.t0 = t

        # -- PID terms --
        self.error      = target - meas
        self.derivative = (self.error - self.prev_error) / dt
        pwm_p = self.kp * self.error
        pwm_d = self.kd * self.derivative

        if not self.isClamped:
            self.integral += self.error * dt
        pwm_i = self.ki * self.integral

        pwm_ideal = pwm_p + pwm_i + pwm_d
        pwm_send  = self.saturate(pwm_ideal)
        self.isClamped = self.clamp()
        self.pwm       = 1500 + pwm_send

        # -- prepare CSV row --
        row = {
            'Time': t,
            'PWM': pwm_send,
            'Error': self.error,
            'Integral': self.integral,
            'Derivative': self.derivative,
            'Saturated': self.isSat,
            'Clamped': self.isClamped,
            'Measurement': meas,
            'PWM_ideal': pwm_ideal,
            'PWM_error': pwm_p,
            'PWM_derivative': pwm_d,
            'PWM_integral': pwm_i
        }

        # -- write & close CSV --
        with open(self.file_name, 'a', newline='') as csvfile:
            writer = csv.DictWriter(csvfile, fieldnames=self.fieldnames)
            writer.writerow(row)

        return self.pwm
