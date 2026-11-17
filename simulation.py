import math

time = 0.0
x = 0.0
y = 0.0
altitude = 1000.0
heading = 90.0
airspeed = 100.0
time = 0.0

def step(dt):
    global time, x, y, altitude, heading, airspeed
    # Hier komen later de echte berekeningen
    time += dt

    if time < 10:
        dx = 100 * dt
        dy = 50 * dt
    else:
        dx = 50 * dt
        dy = 100 * dt

    x += dx
    y += dy

    if dx != 0 or dy != 0:
        heading = math.degrees(math.atan2(dy, dx))
