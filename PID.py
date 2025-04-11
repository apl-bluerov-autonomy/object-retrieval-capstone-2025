# flake8: noqa
class PID_controller:
    '''
    A simple PID controller implementation.
    '''
    def __init__(self, Kp, Ki, Kd):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.prev_error = 0
        self.integral = 0
    
    def update(self, val_meas, val_goal, dt):
        error = val_meas - val_goal
        self.integral += error * dt
        dertivative  = (error - self.prev_error) / dt
        self.prev_error = error
        output = (self.Kp * error) + (self.Ki * self.integral) + (self.Kd * dertivative)
        return output
