import math
from autopilot import PID

time = 0.0
x = 0.0
y = 0.0
altitude = 1000.0
target_altitude = 1000.0
heading = 90.0
target_heading = 90.0
target_speed = 100.0
airspeed = 100.0
vertical_speed = 0.0
time = 0.0

altitude_pid = PID(Kp=0.5, Ki=0.1, Kd=0.05)
heading_pid = PID(Kp=0.5, Ki=0.1, Kd=0.05)

def step(dt):
    global time, x, y, altitude, target_altitude, heading, target_heading, airspeed, target_speed, vertical_speed
    time += dt
    airspeed = target_speed

    altitude_correction = altitude_pid.update(
        setpoint=target_altitude,
        measurement=altitude,
        dt=dt
    )

    adjusted_target_heading = target_heading

    if adjusted_target_heading - heading > 180 or adjusted_target_heading - heading < -180:
        if adjusted_target_heading > heading:
            adjusted_target_heading -= 360
        else:
            adjusted_target_heading += 360

    heading_correction = heading_pid.update(
        setpoint=adjusted_target_heading,
        measurement=heading,
        dt=dt
    )

    # Maximale draaisnelheid: 3 graden/seconde
    turn_rate = max(-3, min(3, heading_correction))

    # Nieuwe heading
    heading = (heading + turn_rate * dt) % 360

    # Heading omzetten naar radialen
    angle = math.radians(heading)

    # Snelheid ontbinden in x en y
    vx = airspeed * math.sin(angle)
    vy = airspeed * math.cos(angle)

    # Positie bijwerken
    x += vx * dt
    y += vy * dt

    vertical_speed = max(-10, min(10, altitude_correction))

    altitude += vertical_speed * dt

def reset():
    global x, y, altitude, target_altitude, heading, target_heading, airspeed, target_speed, vertical_speed, time

    x = 0.0
    y = 0.0
    altitude = 1000.0
    target_altitude = 1000.0
    heading = 90.0
    target_heading = 90.0
    target_speed = 100.0
    airspeed = 100.0
    vertical_speed = 0.0
    time = 0.0