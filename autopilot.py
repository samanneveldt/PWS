class PID:
    def __init__(self, Kp, Ki, Kd):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd

        self.integral = 0
        self.previous_error = None

    def update(self, setpoint, measurement, dt):
        error = setpoint - measurement

        P = self.Kp * error

        self.integral += error * dt
        I = self.Ki * self.integral

        # derivative is in de eerste berekening altijd 0, omdat er dan nog geen vorige fout is
        if self.previous_error is None:
            derivative = 0
        else: 
             derivative = (
            error - self.previous_error
            ) / dt

        D = self.Kd * derivative

        # Onthoud de fout voor de volgende stap
        self.previous_error = error

        # Bereken de totale uitvoer
        output = P + I + D

        return output
