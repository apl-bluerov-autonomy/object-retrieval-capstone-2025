# flake8: noqa
import time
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
    def __init__(self, kp, ki, kd, range):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.prev_error = 0.0
        self.prev_pwm = 0.0
        self.integral = 0.0

        self.error = 0.0
        self.isSat = False
        self.t0 = time.time()
        self.isClamped = False
        self.pwm_max = range / 2
        self.pwm_min = - range / 2
        self.pwm = 0

    def sign(self, val):
        '''
        Simple function to determine the sign of a value.
        '''
        if val == 0:
            return val
        else:
            return val / abs(val)

    def saturate(self, pwm):
        '''
        This function checks to see if the PWM is within the range of 
        usable PWM values for the controller.
        '''
        if (pwm > self.pwm_max):
            self.isSat = True
            return self.pwm_max
        elif (pwm < self.pwm_min):
            self.isSat = True
            return self.pwm_min
        else:
            self.isSat = False
            return pwm
        
    def clamp(self):
        '''
        This functions checks to see if the controller needs to be clamped.
        This is the case with the following conditions:
        1. The controller is saturated
        2. The error and the previous PWM have the same sign
        '''
        sign_error = self.sign(self.error)
        sign_pwm_prev = self.sign(self.prev_pwm)
        return ( (self.isSat) and (sign_error == sign_pwm_prev) )
    
    def update_gains(self, kp, ki, kd):
        '''
        This function updates the gains of the controller.
        '''
        self.kp = kp
        self.ki = ki
        self.kd = kd

    
    def command(self, meas, target, t):
        '''
        This function calculates the PWM value for the controller.
        The function needs:
        1. The current measurement
        2. The target value
        3. The current time
        The function returns the PWM value for the vehicle.
        '''
        # Storing Previous Values
        self.prev_error = self.error
        self.prev_pwm = self.pwm

        # Storing Time Values
        dt = t - self.t0
        self.t0 = t

        # Error + Porportiona and Derivative Control Efforts
        self.error = target - meas
        self.derivative = ((self.error - self.prev_error) / dt )
        pwm_derivative = self.kd * self.derivative
        pwm_proportional = self.kp * self.error

        # Integral Control Effort
        if not self.isClamped:
            self.integral += self.error * dt
        pwm_integral = self.ki * self.integral

        # PWM Calculation
        pwm_ideal = pwm_proportional + pwm_integral + pwm_derivative
        self.pwm = self.saturate(pwm_ideal)
        self.isClamped = self.clamp()


        return 1500 + round(self.pwm)
