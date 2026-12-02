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
cross_track_error = 0.0

route_waypoints = []
current_waypoint_index = 0
route_following = True
waypoint_radius = 200.0
route_segment_index = 0
min_lookahead_time = 5.0
max_lookahead_time = 40.0
lookahead_time = 19.1
lookahead_distance = 2000.0
lookahead_angle_correction = True

altitude_pid = PID(Kp=0.25, Ki=0.0, Kd=0.05)
heading_pid = PID(Kp=0.75, Ki=0, Kd=0.05)

def step(dt):
    global time, x, y, altitude, target_altitude, heading, target_heading, airspeed, target_speed, vertical_speed, current_waypoint_index, cross_track_error, lookahead_distance
    time += dt
    airspeed = target_speed
    lookahead_distance = calculate_lookahead(airspeed)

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

    update_route_heading()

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

    cross_track_error = calculate_cross_track_error()

def reset():
    global x, y, altitude, target_altitude, heading, target_heading, airspeed, target_speed, vertical_speed, time, current_waypoint_index, route_segment_index, route_following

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
    current_waypoint_index = 0
    route_segment_index = 0
    route_following = True

def update_route_heading():
    global target_heading, route_following

    if not route_following:
        return

    if len(route_waypoints) < 2:
        return

    # Stop de routevolging bij het eindpunt
    final_x, final_y = route_waypoints[-1]

    distance_to_end = math.hypot(
        final_x - x,
        final_y - y
    )

    if distance_to_end < 100:
        route_following = False
        return

    # Bepaal het richtpunt verderop
    target = get_lookahead_point()

    if target is None:
        return

    target_x, target_y = target

    dx = target_x - x
    dy = target_y - y

    if math.hypot(dx, dy) < 1:
        return

    # Bereken gewenste heading
    target_heading = (
        math.degrees(math.atan2(dx, dy))
        + 360
    ) % 360

def get_lookahead_point():
    global route_segment_index

    if len(route_waypoints) < 2:
        return None

    # Zoek het huidige routesegment
    while route_segment_index < len(route_waypoints) - 1:

        x1, y1 = route_waypoints[route_segment_index]
        x2, y2 = route_waypoints[route_segment_index + 1]

        dx = x2 - x1
        dy = y2 - y1

        length_squared = dx**2 + dy**2

        if length_squared == 0:
            route_segment_index += 1
            continue

        # Projecteer de vliegtuigpositie op het segment
        t = (
            (x - x1) * dx +
            (y - y1) * dy
        ) / length_squared

        # Al voorbij het einde van dit segment?
        if t >= 1:
            route_segment_index += 1
            continue

        # Projectie binnen het segment begrenzen
        t = max(0, t)

        point_x = x1 + t * dx
        point_y = y1 + t * dy

        break

    else:
        return route_waypoints[-1]

    # Loop vanaf de projectie vooruit over de route
    remaining = lookahead_distance

    for i in range(
        route_segment_index,
        len(route_waypoints) - 1
    ):
        end_x, end_y = route_waypoints[i + 1]

        dx = end_x - point_x
        dy = end_y - point_y

        distance = math.hypot(dx, dy)

        if distance >= remaining and distance > 0:
            fraction = remaining / distance

            return (
                point_x + fraction * dx,
                point_y + fraction * dy
            )

        remaining -= distance
        point_x, point_y = end_x, end_y

    return route_waypoints[-1]

def calculate_cross_track_error():
    if len(route_waypoints) < 2:
        return 0.0

    # Huidige routesegment bepalen
    index = min(
        route_segment_index,
        len(route_waypoints) - 2
    )

    x1, y1 = route_waypoints[index]
    x2, y2 = route_waypoints[index + 1]

    # Richtingsvector van het segment
    dx = x2 - x1
    dy = y2 - y1

    length_squared = dx**2 + dy**2

    if length_squared == 0:
        return math.hypot(x - x1, y - y1)

    # Projectie van vliegtuig op de route
    t = (
        (x - x1) * dx +
        (y - y1) * dy
    ) / length_squared

    # Beperk de projectie tot het segment
    t = max(0.0, min(1.0, t))

    # Dichtstbijzijnde punt op het segment
    closest_x = x1 + t * dx
    closest_y = y1 + t * dy

    # Afstand tussen vliegtuig en route
    error = math.hypot(
        x - closest_x,
        y - closest_y
    )

    return error

def initialize_heading():
    global heading, target_heading

    for waypoint_x, waypoint_y in route_waypoints:

        dx = waypoint_x - x
        dy = waypoint_y - y

        # Waypoint op de huidige positie overslaan
        if math.hypot(dx, dy) < 0.001:
            continue

        # Beginheading berekenen
        heading = math.degrees(
            math.atan2(dx, dy)
        ) % 360

        target_heading = heading

        break

def calculate_turn_angle(a, b, c):

    # Richting van het huidige routesegment
    dx1 = b[0] - a[0]
    dy1 = b[1] - a[1]

    # Richting van het volgende routesegment
    dx2 = c[0] - b[0]
    dy2 = c[1] - b[1]

    # Routesegmenten zonder lengte afvangen
    if math.hypot(dx1, dy1) == 0:
        return 0.0

    if math.hypot(dx2, dy2) == 0:
        return 0.0

    # Koers van beide routesegmenten
    heading_1 = math.degrees(math.atan2(dx1, dy1))
    heading_2 = math.degrees(math.atan2(dx2, dy2))

    # Kleinste hoek tussen de twee koersen
    turn_angle = (heading_2 - heading_1 + 180) % 360 - 180

    return abs(turn_angle)

def calculate_lookahead(speed):
    if not lookahead_angle_correction:
        return speed * lookahead_time

    i = route_segment_index

    # Standaardwaarde bij een recht of laatste segment
    effective_time = min_lookahead_time

    # Controleren of er een volgende bocht bestaat
    if 0 <= i and i + 2 < len(route_waypoints):

        a = route_waypoints[i]
        b = route_waypoints[i + 1]
        c = route_waypoints[i + 2]

        turn_angle = calculate_turn_angle(a, b, c)

        # Correctiefactor op basis van de bochthoek
        angle_factor = math.tan(
            math.radians(min(turn_angle, 179.0) / 2)
        )

        effective_time = lookahead_time * angle_factor

        # Minimale en maximale look-ahead
        effective_time = max(
            min_lookahead_time,
            min(max_lookahead_time, effective_time)
        )

    return speed * effective_time