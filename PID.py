# flake8: noqa
class PID_controller:
    '''
    A simple PID controller.
    '''
    def __init__(self, Kp, Ki, Kd):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.prev_error = 0
        self.prev_pwm = 0
        self.integral = 0
        self.error = 0
        self.isSat = False
        self.t0 = 0
        self.isClamped = False

    def sign(self, val):
        if val == 0:
            return val
        else:
            return val / abs(val)

    def saturate(self, val, min_val, max_val):
        if (val > max_val):
            self.isSat = True
            return max_val
        elif (val < min_val):
            self.isSat = True
            return min_val
        else:
            self.isSat = False
            return val
        
    def clamp(self):
        sign_error = self.sign(self.error)
        sign_pwm_prev = self.sign(self.prev_pwm)
        return ( (self.isSat) and (sign_error == sign_pwm_prev) )

    
    def command(self, val_meas, val_goal, t):
        # Storing Previous Values
        self.prev_error = self.error
        self.prev_pwm = self.pwm

        # Storing Time Values
        dt = t - self.t0
        self.t0 = t

        # Error + PD Control Efforts
        self.error = val_meas - val_goal
        pwm_derivative = self.Kd * ((self.error - self.prev_error) / dt )
        pwm_proportional = self.Kp * self.error

        # I Control Effort
        if not self.isClamped:
            self.integral += self.error * dt
        pwm_integral = self.Ki * self.integral

        # PWM Calculation
        pwm_ideal = pwm_proportional + pwm_integral + pwm_derivative
        self.pwm = self.saturate(self, pwm_ideal, -1500, 1500)
        self.isClamped = self.clamp()

        return 1500 + self.pwm
