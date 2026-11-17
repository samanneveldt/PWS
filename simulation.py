

time = 0.0

def step(dt):
    global time
    # Hier komen later de echte berekeningen
    time += dt

    if time < 10:
        dx = 50 * dt
        dy = 50 * dt
    else:
        dx = 90 * dt
        dy = 60 * dt

    return dx, dy