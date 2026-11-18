from interface import dt




class PID:
    def __init__(self, Kp, Ki, Kd):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd

        self.integral = 0
        self.previous_error = 0

    def update(self, setpoint, measurement):

        global interface.dt

        error = setpoint - measurement

        P = self.Kp * error

        self.integral += error * interface.dt
        I = self.Ki * self.integral

        derivative = (
            error - self.previous_error
        ) / interface.dt

        D = self.Kd * derivative

        # Onthoud de fout voor de volgende stap
        self.previous_error = error

        # Bereken de totale uitvoer
        output = P + I + D

        return output
