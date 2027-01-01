"""Open each small mechanism as a new project, run it, and hold the motion against equations stated here.

The parameters come from the project file: an edited mechanism is compared with its own answer.
"""
import csv
import math
from pathlib import Path
import sys
import tempfile

from verify_simulate_vehicle_project import check_project_scene, editing_session, read_json, simulate


def integrate(calculate_rates, state, times):
    """The state at each of the times, by the classical fourth-order Runge-Kutta method in steps of 1 ms at most."""
    now = times[0]
    for time in times:
        count = math.ceil((time - now) / 1e-3)
        for _ in range(count):
            step = (time - now) / count
            first = calculate_rates(state)
            second = calculate_rates([x + step / 2 * rate for x, rate in zip(state, first)])
            third = calculate_rates([x + step / 2 * rate for x, rate in zip(state, second)])
            fourth = calculate_rates([x + step * rate for x, rate in zip(state, third)])
            state = [x + step / 6 * (a + 2 * b + 2 * c + d)
                     for x, a, b, c, d in zip(state, first, second, third, fourth)]
        now = time
        yield state


def vector(record):
    return [record[axis] for axis in "xyz"]


def named(records, key="name"):
    return {record[key]: record for record in records}


def moved(point, direction, distance=1):
    return [x + distance * d for x, d in zip(point, direction)]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def rotate(orientation, arrow):
    """An arrow fixed in a body, as it points in the world, by the body's quaternion (w, x, y, z)."""
    w, *axis = orientation
    twice = [2 * component for component in cross(axis, arrow)]
    return [a + w * b + c for a, b, c in zip(arrow, twice, cross(axis, twice))]


def motion(sample, body):
    """Position, orientation, velocity and angular velocity of the body's frame, all in the world."""
    orientation = [sample[f"{body}.orientation_{axis}"] for axis in "wxyz"]
    assert math.isclose(math.hypot(*orientation), 1, rel_tol=1e-12)
    return ([sample[f"{body}.position_{axis}_meters"] for axis in "xyz"], orientation,
            [sample[f"{body}.linear_velocity_{axis}_meters_per_second"] for axis in "xyz"],
            [sample[f"{body}.angular_velocity_{axis}_radians_per_second"] for axis in "xyz"])


def check_double_pendulum(project, samples, _reactions, _output):
    """Two rods in a vertical plane, angles from the downward vertical. And: a small difference grows large."""
    mechanics = project["model"]["vehicle_definition"]
    bodies, markers = named(mechanics["rigid_bodies"]), named(mechanics["fixed_frames"])
    start = named(project["model"]["initial_state"]["revolute_joints"], "joint_name")
    gravity = project["run"]["gravitational_acceleration_meters_per_second_squared"]
    paths = []
    for pendulum in ("first", "second"):
        rods = [f"{pendulum}_upper_rod", f"{pendulum}_lower_rod"]
        mass, lower_mass = (bodies[rod]["mass_kilograms"] for rod in rods)
        to_center, to_lower_center = (bodies[rod]["center_of_mass_in_body_frame_meters"]["z"] for rod in rods)
        inertia, lower_inertia = (
            bodies[rod]["inertia_moments_about_center_of_mass_kilogram_square_meters"]["y"] for rod in rods)
        pivot = vector(markers[f"{pendulum}_pivot"]["position_in_body_frame_meters"])
        length = markers[f"{pendulum}_upper_rod_end"]["position_in_body_frame_meters"]["z"]
        weight_moment = (mass * to_center + lower_mass * length) * gravity
        lower_weight_moment = lower_mass * to_lower_center * gravity

        def rates(state):
            angle, lower_angle, rate, lower_rate = state
            own = inertia + mass * to_center**2 + lower_mass * length**2
            lower_own = lower_inertia + lower_mass * to_lower_center**2
            shared = lower_mass * length * to_lower_center * math.cos(angle - lower_angle)
            twist = lower_mass * length * to_lower_center * math.sin(angle - lower_angle)
            moment = -twist * lower_rate**2 - weight_moment * math.sin(angle)
            lower_moment = twist * rate**2 - lower_weight_moment * math.sin(lower_angle)
            determinant = own * lower_own - shared**2
            return [rate, lower_rate, (lower_own * moment - shared * lower_moment) / determinant,
                    (own * lower_moment - shared * moment) / determinant]

        def measure(sample):
            """The two centres of mass and the elbow, and the mechanical energy."""
            centers, energy = [], 0
            for rod in rods:
                origin, orientation, velocity, spin = motion(sample, rod)
                body = bodies[rod]
                arm = rotate(orientation, vector(body["center_of_mass_in_body_frame_meters"]))
                speed = math.hypot(*moved(velocity, cross(spin, arm)))
                centers.append(moved(origin, arm))
                energy += (body["mass_kilograms"] * (speed**2 / 2 - gravity * centers[-1][2])
                           + body["inertia_moments_about_center_of_mass_kilogram_square_meters"]["y"] * spin[1]**2 / 2)
            return *centers, origin, energy

        shoulder, elbow = start[f"{pendulum}_shoulder"], start[f"{pendulum}_elbow"]
        angle, rate = shoulder["position_radians"], shoulder["angular_rate_radians_per_second"]
        initial = [angle, angle + elbow["position_radians"], rate, rate + elbow["angular_rate_radians_per_second"]]
        measured = [measure(sample) for sample in samples]
        assert all(now != then for now, then in zip(measured[1:], measured)), "the motion stops"
        # The motion magnifies every error. In 2 s that of the run, at tolerances of 1e-8, stays below 1e-6 m.
        early = [sample["time_seconds"] for sample in samples if sample["time_seconds"] <= 2]
        for (center, lower_center, elbow_position, _), (angle, lower_angle, *_) in zip(
                measured, integrate(rates, initial, early)):
            along, lower_along = ([math.sin(value), 0, math.cos(value)] for value in (angle, lower_angle))
            expected_elbow = moved(pivot, along, length)
            assert math.dist(center, moved(pivot, along, to_center)) < 1e-5
            assert math.dist(elbow_position, expected_elbow) < 1e-5
            assert math.dist(lower_center, moved(expected_elbow, lower_along, to_lower_center)) < 1e-5
        energies = [energy for *_, energy in measured]
        assert max(energies) - min(energies) < 1e-4 * weight_moment
        paths.append([moved(lower_center, pivot, -1) for _, lower_center, *_ in measured])
    apart = [math.dist(*pair) for pair in zip(*paths, strict=True)]
    assert apart[0] < 0.01 and max(apart) > 1, "the two pendulums do not part"


def check_thrown_wing_nut(project, samples, _reactions, _output):
    """Euler's equations about the centre of mass, which moves on a parabola. And: the stem turns over and back."""
    nut, = project["model"]["vehicle_definition"]["rigid_bodies"]
    start, = project["model"]["initial_state"]["free_bodies"]
    gravity = project["run"]["gravitational_acceleration_meters_per_second_squared"]
    assert vector(nut["center_of_mass_in_body_frame_meters"]) == [0, 0, 0]
    along_wings, along_stem, across = vector(nut["inertia_moments_about_center_of_mass_kilogram_square_meters"])
    origin = vector(start["position_meters"])
    velocity = vector(start["body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second"])
    spin = vector(start["body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second"])
    attitude = [start["rotation_reference_from_body"][axis] for axis in "wxyz"]
    angular_momentum = rotate(attitude, [along_wings * spin[0], along_stem * spin[1], across * spin[2]])

    def rates(state):
        p, q, r, w, x, y, z = state
        return [(along_stem - across) * q * r / along_wings, (across - along_wings) * r * p / along_stem,
                (along_wings - along_stem) * p * q / across,
                (-x * p - y * q - z * r) / 2, (w * p + y * r - z * q) / 2,
                (w * q + z * p - x * r) / 2, (w * r + x * q - y * p) / 2]

    times = [sample["time_seconds"] for sample in samples]
    heights, stem_along_angular_momentum = [], []
    for time, sample, state in zip(times, samples, integrate(rates, [*spin, *attitude], times), strict=True):
        position, orientation, velocity_now, spin_now = motion(sample, "nut")
        for axis in ([1, 0, 0], [0, 1, 0], [0, 0, 1]):  # Turning over magnifies the errors of the run to some 1e-5.
            assert math.dist(rotate(orientation, axis), rotate(state[3:], axis)) < 5e-4
        assert math.dist(spin_now, rotate(state[3:], state[:3])) < 5e-4 * math.hypot(*spin)
        assert math.dist(position, moved(moved(origin, velocity, time), [0, 0, gravity], time**2 / 2)) < 1e-6
        assert math.dist(velocity_now, moved(velocity, [0, 0, gravity], time)) < 1e-6
        heights.append(-position[2])
        stem = rotate(orientation, [0, 1, 0])
        stem_along_angular_momentum.append(
            sum(a * b for a, b in zip(stem, angular_momentum)) / math.hypot(*angular_momentum))
    assert max(heights) > heights[0] + 1 and abs(heights[-1] - heights[0]) < 0.01, "the nut is not thrown and caught"
    first, *_, last = stem_along_angular_momentum
    assert first > 0.99 and min(stem_along_angular_momentum) < -0.99 and last > 0.5, "the nut does not turn and return"


def slope(function, at, step=1e-5):
    return (function(at + step) - function(at - step)) / (2 * step)


def turned(angle, length=1):
    """An arrow along the x axis of a body in the x-z plane that has turned about y; z points down."""
    return [length * math.cos(angle), -length * math.sin(angle)]


def one_freedom(place, masses, inertias, gravity, spring):
    """The rates of (angle, rate) for bodies in the x-z plane that all follow one angle.

    place(angle) gives the centre of mass and the turn about y of every body. The spring is
    (stiffness, damping, nominal length, length(angle)). With kinetic energy inertia(angle) rate^2 / 2 and
    the potential of weights and spring, Lagrange: inertia rate' + inertia' rate^2 / 2 = -potential' - damping rate.
    """
    stiffness, damping, nominal, length = spring

    def inertia(angle):
        ahead, behind = place(angle + 1e-5), place(angle - 1e-5)
        return sum(mass * math.dist(a, b)**2 + own * math.remainder(turn_a - turn_b, math.tau)**2
                   for mass, own, (a, turn_a), (b, turn_b) in zip(masses, inertias, ahead, behind)) / 2e-5**2

    def potential(angle):
        weights = sum(mass * center[1] for mass, (center, _) in zip(masses, place(angle)))
        return stiffness / 2 * (length(angle) - nominal)**2 - gravity * weights

    def rates(state):
        angle, rate = state
        resistance = damping * slope(length, angle)**2 * rate
        driving = slope(potential, angle) + slope(inertia, angle, 1e-4) * rate**2 / 2 + resistance
        return [rate, -driving / inertia(angle)]

    return rates


def second_rate(function, angle, rate, acceleration):
    """How fast the rate of a quantity that follows the angle changes."""
    curving = slope(lambda a: slope(function, a, 1e-4), angle, 1e-4)
    return curving * rate**2 + slope(function, angle) * acceleration


def moment(arm, force):
    return arm[0] * force[1] - arm[1] * force[0]


def planar(sample, body):
    """Origin (x, z) and turn about y of a body that moves in the x-z plane, and the same of its rates."""
    position, orientation, velocity, spin = motion(sample, body)
    assert abs(position[1]) < 1e-9 and abs(orientation[1]) < 1e-9 and abs(orientation[3]) < 1e-9
    return [position[0], position[2]], 2 * math.atan2(orientation[2], orientation[0]), spin[1]


def rod_bodies(mechanics, names):
    bodies = named(mechanics["rigid_bodies"])
    return ([bodies[name]["mass_kilograms"] for name in names],
            [bodies[name]["inertia_moments_about_center_of_mass_kilogram_square_meters"]["y"] for name in names],
            [bodies[name]["center_of_mass_in_body_frame_meters"]["x"] for name in names])


def check_spring_four_bar(project, samples, reactions, _output):
    """A crank, a coupler and a rocker on the ground, closed by a pin, with a spring from the crank's bearing
    to the pin. And: the swing dies away, and the pin carries what the balance of coupler and rocker asks for."""
    mechanics = project["model"]["vehicle_definition"]
    markers = named(mechanics["fixed_frames"])
    along = {name: marker["position_in_body_frame_meters"]["x"] for name, marker in markers.items()}
    crank, coupler, rocker, ground = (
        along[name] for name in ("crank_end", "coupler_end", "rocker_end", "rocker_pivot"))
    masses, inertias, centers = rod_bodies(mechanics, ["crank", "coupler", "rocker"])
    spring, = mechanics["force_elements"]
    assert (spring["reference_frame_name"], spring["opposite_frame_name"]) == ("world", "rocker_end")
    gravity = project["run"]["gravitational_acceleration_meters_per_second_squared"]

    def close(angle):
        """The turns of coupler and rocker, with the pin above the line from the crank's end to the rocker's bearing."""
        end = turned(angle, crank)
        across = [ground - end[0], -end[1]]
        far = math.hypot(*across)
        opening = math.acos((far**2 + coupler**2 - rocker**2) / (2 * far * coupler))
        coupler_turn = math.atan2(-across[1], across[0]) + opening
        pin = moved(end, turned(coupler_turn), coupler)
        return coupler_turn, math.atan2(-pin[1], pin[0] - ground), end, pin

    def place(angle):
        coupler_turn, rocker_turn, end, _ = close(angle)
        return [(turned(angle, centers[0]), angle), (moved(end, turned(coupler_turn), centers[1]), coupler_turn),
                (moved([ground, 0], turned(rocker_turn), centers[2]), rocker_turn)]

    def length(angle):
        return math.hypot(*close(angle)[3])

    rates = one_freedom(place, masses, inertias, gravity, (
        spring["stiffness_newtons_per_meter"], spring["damping_newton_seconds_per_meter"],
        spring["nominal_length_meters"], length))
    start = named(project["model"]["initial_state"]["revolute_joints"], "joint_name")["crank_bearing"]
    times = [sample["time_seconds"] for sample in samples]
    angles = []
    states = integrate(rates, [start["position_radians"], start["angular_rate_radians_per_second"]], times)
    for sample, state, carried in zip(samples, states, reactions["coupler_pin"], strict=True):
        angle, rate = state
        acceleration = rates(state)[1]
        coupler_turn, rocker_turn, end, pin = close(angle)
        assert abs(planar(sample, "crank")[2] - rate) < 1e-5, "the crank's rate"
        origin, turn, _ = planar(sample, "coupler")
        assert math.dist(origin, end) < 1e-5 and abs(math.remainder(turn - coupler_turn, math.tau)) < 1e-5
        origin, turn, _ = planar(sample, "rocker")
        assert math.dist(moved(origin, turned(turn), rocker), pin) < 1e-5
        angles.append(angle)

        # The coupler about the crank's end and the rocker about its bearing: what the weight, the spring and
        # the motion leave for the pin to carry, across each of the two rods. The pin's force is the coupler's
        # on the rocker.
        def changing(function):
            return second_rate(function, angle, rate, acceleration)

        to_center = moved(place(angle)[1][0], end, -1)
        center_acceleration = [changing(lambda a: place(a)[1][0][axis]) for axis in (0, 1)]
        along_coupler = moved(pin, end, -1)
        left_of_weight = [-masses[1] * center_acceleration[0], masses[1] * (gravity - center_acceleration[1])]
        on_coupler = moment(to_center, left_of_weight) + inertias[1] * changing(lambda a: close(a)[0])
        tension = (spring["stiffness_newtons_per_meter"] * (length(angle) - spring["nominal_length_meters"])
                   + spring["damping_newton_seconds_per_meter"] * slope(length, angle) * rate)
        pull = [-tension * pin[0] / length(angle), -tension * pin[1] / length(angle)]
        along_rocker = [pin[0] - ground, pin[1]]
        about_bearing = inertias[2] + masses[2] * centers[2]**2
        on_rocker = (-about_bearing * changing(lambda a: close(a)[1]) - moment(along_rocker, pull)
                     - moment(turned(close(angle)[1], centers[2]), [0, masses[2] * gravity]))
        # Two moments of one force: moment(along_coupler, f) = on_coupler, moment(along_rocker, f) = on_rocker.
        determinant = moment(along_coupler, along_rocker)
        expected = [(along_rocker[0] * on_coupler - along_coupler[0] * on_rocker) / determinant,
                    (along_rocker[1] * on_coupler - along_coupler[1] * on_rocker) / determinant]
        assert math.dist([carried["force_x_newtons"], carried["force_z_newtons"]], expected) < 1e-3, "the pin's force"
    resting = slope(lambda a: stiffness_and_weight(place, masses, gravity, spring, length, a), angles[-1])
    last_second = [angle for time, angle in zip(times, angles) if time >= times[-1] - 1]
    swing, left = max(angles) - min(angles), max(last_second) - min(last_second)
    assert swing > 0.5 and left < 0.01 * swing and abs(resting) < 0.05, \
        "the linkage does not swing and come to rest where spring and weights balance"


def stiffness_and_weight(place, masses, gravity, spring, length, angle):
    """The potential of the weights and of the spring."""
    weights = sum(mass * center[1] for mass, (center, _) in zip(masses, place(angle)))
    return (spring["stiffness_newtons_per_meter"] / 2 * (length(angle) - spring["nominal_length_meters"])**2
            - gravity * weights)


def check_pantograph(project, samples, reactions, _output):
    """Lower arm, upper arm and thrust rod form one loop; the balance rod holds the head level in a second.
    A spring behind the lower arm's bearing raises them. And: the head rises far, almost straight and level."""
    mechanics = project["model"]["vehicle_definition"]
    markers = named(mechanics["fixed_frames"])

    def marker(name):
        """Along the body and across it, with the second pointing up when the body lies level."""
        position = markers[name]["position_in_body_frame_meters"]
        return position["x"], -position["z"]

    def polar(name, back=0.0):
        along, up = marker(name)
        return math.hypot(along - back, up), math.atan2(up, along - back)

    lower_arm = marker("knee")[0]
    rod_foot = [marker("thrust_rod_foot_on_base")[0], -marker("thrust_rod_foot_on_base")[1]]
    lever, lever_bend = polar("thrust_rod_top_on_upper_arm")
    upper_arm, upper_bend = polar("head_pivot")
    thrust_rod, balance_rod = marker("thrust_rod_top")[0], marker("balance_rod_top")[0]
    foot, foot_bend = polar("balance_rod_foot", lower_arm)
    horn, horn_bend = polar("balance_rod_top_on_head")
    anchor = [marker("raising_spring_anchor")[0], -marker("raising_spring_anchor")[1]]
    seat = marker("raising_spring_seat")[0]
    names = ["lower_arm", "upper_arm", "thrust_rod", "head", "balance_rod"]
    masses, inertias, centers = rod_bodies(mechanics, names)
    spring, = mechanics["force_elements"]
    assert (spring["reference_frame_name"], spring["opposite_frame_name"]) == (
        "raising_spring_anchor", "raising_spring_seat")
    gravity = project["run"]["gravitational_acceleration_meters_per_second_squared"]

    def close(angle):
        """Origin and turn of every body, in the order of names."""
        knee = turned(angle, lower_arm)
        across = [rod_foot[0] - knee[0], rod_foot[1] - knee[1]]
        far = math.hypot(*across)
        to_rod = math.atan2(-across[1], across[0]) + math.acos((far**2 + lever**2 - thrust_rod**2) / (2 * far * lever))
        upper_turn = to_rod - lever_bend
        rod_top = moved(knee, turned(to_rod), lever)
        head = moved(knee, turned(upper_turn + upper_bend), upper_arm)
        balance_foot = moved(knee, turned(angle + foot_bend), foot)
        across = [balance_foot[0] - head[0], balance_foot[1] - head[1]]
        far, bearing = math.hypot(*across), math.atan2(-across[1], across[0])
        opening = math.acos((far**2 + horn**2 - balance_rod**2) / (2 * far * horn))
        tilt = min((math.remainder(bearing + side * opening - horn_bend, math.tau) for side in (1, -1)), key=abs)
        balance_top = moved(head, turned(tilt + horn_bend), horn)
        return [([0, 0], angle), (knee, upper_turn),
                (rod_foot, math.atan2(-(rod_top[1] - rod_foot[1]), rod_top[0] - rod_foot[0])), (head, tilt),
                (balance_foot, math.atan2(-(balance_top[1] - balance_foot[1]), balance_top[0] - balance_foot[0]))]

    def place(angle):
        return [(moved(origin, turned(turn), center), turn) for (origin, turn), center in zip(close(angle), centers)]

    def length(angle):
        return math.dist(anchor, turned(angle, seat))

    rates = one_freedom(place, masses, inertias, gravity, (
        spring["stiffness_newtons_per_meter"], spring["damping_newton_seconds_per_meter"],
        spring["nominal_length_meters"], length))
    start = named(project["model"]["initial_state"]["revolute_joints"], "joint_name")["base_bearing"]
    times = [sample["time_seconds"] for sample in samples]
    heads = []
    states = integrate(rates, [start["position_radians"], start["angular_rate_radians_per_second"]], times)
    for sample, state, carried in zip(samples, states, reactions["thrust_rod_foot_pin"], strict=True):
        angle, rate = state
        assert abs(planar(sample, "lower_arm")[2] - rate) < 1e-5, "the lower arm's rate"
        for name, (origin, turn) in zip(names, close(angle)):
            measured_origin, measured_turn, _ = planar(sample, name)
            assert math.dist(measured_origin, origin) < 1e-5, name
            assert abs(math.remainder(measured_turn - turn, math.tau)) < 1e-5, name
        heads.append(planar(sample, "head")[:2])

        # The thrust rod about its upper end: what its weight and its motion leave for the pin at its foot
        # to carry across the rod. The pin's force is the ground's on the rod.
        def changing(function):
            return second_rate(function, angle, rate, rates(state)[1])

        rod_turn = close(angle)[2][1]
        to_foot = turned(rod_turn, -thrust_rod)
        to_center = turned(rod_turn, centers[2] - thrust_rod)
        center_acceleration = [changing(lambda a: place(a)[2][0][axis]) for axis in (0, 1)]
        left_of_motion = [masses[2] * center_acceleration[0], masses[2] * (center_acceleration[1] - gravity)]
        expected = moment(to_center, left_of_motion) - inertias[2] * changing(lambda a: close(a)[2][1])
        measured = moment(to_foot, [carried["force_x_newtons"], carried["force_z_newtons"]])
        assert abs(measured - expected) < 0.05, "the force of the pin at the thrust rod's foot, across the rod"
    rise = max(-origin[1] for origin, _ in heads) - min(-origin[1] for origin, _ in heads)
    sway = max(origin[0] for origin, _ in heads) - min(origin[0] for origin, _ in heads)
    assert rise > 1.5 and sway < 0.01 * rise and max(abs(tilt) for _, tilt in heads) < 0.01, \
        "the head does not rise far, straight and level"
    last_half_second = [origin[1] for time, (origin, _) in zip(times, heads) if time >= times[-1] - 0.5]
    assert max(last_half_second) - min(last_half_second) < 0.02, "the pantograph does not settle"


def check_orthogonal_sliders(project, samples, reactions, _output):
    """The angle on the circle (x, z) = L (cos, sin) stays regular past either guide."""
    model = project["model"]
    mechanics = model["vehicle_definition"]
    bodies = named(mechanics["rigid_bodies"])
    along_x, along_z = "horizontal_slider", "vertical_slider"
    mx, mz = (bodies[name]["mass_kilograms"] for name in (along_x, along_z))
    gravity = project["run"]["gravitational_acceleration_meters_per_second_squared"]
    link, = mechanics["constraints"]
    length = link["distance_meters"]
    start = named(model["initial_state"]["prismatic_joints"], "joint_name")
    horizontal, vertical = start["horizontal_guide"], start["vertical_guide"]
    x0, z0 = (guide["displacement_meters"] for guide in (horizontal, vertical))
    vx0, vz0 = (guide["linear_rate_meters_per_second"] for guide in (horizontal, vertical))
    angle = math.atan2(z0, x0)
    rate = (x0 * vz0 - z0 * vx0) / length**2
    energy = (mx * vx0**2 + mz * vz0**2) / 2 - mz * gravity * z0

    def rates(state):
        theta, omega = state
        c, s = math.cos(theta), math.sin(theta)
        return omega, (mz * gravity * c / length - (mx - mz) * s * c * omega**2) / (
            mx * s**2 + mz * c**2)

    times = [sample["time_seconds"] for sample in samples]
    states = integrate(rates, [angle, rate], times)
    on_vertical = 1 if link["second_frame_name"] == along_z else -1
    coordinates, axial_forces = [], []
    for sample, (theta, omega), force in zip(samples, states, reactions[link["name"]], strict=True):
        x, z = length * math.cos(theta), length * math.sin(theta)
        a, _, va, _ = motion(sample, along_x)
        b, _, vb, _ = motion(sample, along_z)
        coordinates.append((a[0], b[2]))
        # Over two turns phase drift affects positions, rates and forces alike. Also check the
        # distance, its rate and the force balance at the measured state without that drift.
        assert math.dist(a, [x, 0, 0]) < 5e-6 and math.dist(b, [0, 0, z]) < 5e-6
        assert math.dist(va, [-z * omega, 0, 0]) < 3e-5 and math.dist(vb, [0, 0, x * omega]) < 3e-5
        assert abs(math.dist(a, b) - length) < 1e-12 and abs(a[0] * va[0] + b[2] * vb[2]) < 1e-12
        measured = (mx * va[0]**2 + mz * vb[2]**2) / 2 - mz * gravity * b[2]
        assert abs(measured - energy) < 1e-5, "energy of both sliders"
        # Differentiate x² + z² = L² twice and balance the forces along the two guides.
        # The force on the vertical slider points along (-x, 0, z) in compression.
        axial = -length * ((length * omega)**2 + gravity * z) / (x**2 / mx + z**2 / mz)
        expected = [-x * axial / length, 0, z * axial / length]
        actual = [on_vertical * force[f"force_{axis}_newtons"] for axis in "xyz"]
        assert math.dist(actual, expected) < 5e-4
        assert all(force[f"torque_{axis}_newton_metres"] == 0 for axis in "xyz")
        measured_axial = (b[2] * actual[2] - a[0] * actual[0]) / length
        axial_forces.append(measured_axial)
        balance = (va[0]**2 + vb[2]**2 + gravity * b[2]
                   + measured_axial * (a[0]**2 / mx + b[2]**2 / mz) / length)
        assert abs(balance) < 1e-10, "force balance along both guides"
    for values in (*zip(*coordinates), axial_forces):
        assert min(values) < 0 < max(values), "pass both guides and both pull and push"


def check_geared_pendulum(project, samples, reactions, output):
    """Eliminate the wheel angle. The wheel adds inertia but no weight moment about its axle."""
    mechanics = project["model"]["vehicle_definition"]
    bodies = named(mechanics["rigid_bodies"])
    pendulum, wheel = bodies["pendulum"], bodies["wheel"]
    coupling, = mechanics["constraints"]
    terms = named(coupling["terms"], "joint_name")
    ratio = -terms["pivot"]["coefficient"] / terms["axle"]["coefficient"]
    offset = coupling["constant"] / terms["axle"]["coefficient"]
    moment = "inertia_moments_about_center_of_mass_kilogram_square_meters"
    length = pendulum["center_of_mass_in_body_frame_meters"]["z"]
    mass = pendulum["mass_kilograms"]
    gravity = project["run"]["gravitational_acceleration_meters_per_second_squared"]
    restoring = mass * gravity * length
    inertia = pendulum[moment]["y"] + mass * length**2 + ratio**2 * wheel[moment]["y"]

    def acceleration(angle):
        return -restoring * math.sin(angle) / inertia

    start = named(project["model"]["initial_state"]["revolute_joints"], "joint_name")["pivot"]
    initial = [start["position_radians"], start["angular_rate_radians_per_second"]]
    states = integrate(lambda s: [s[1], acceleration(s[0])], initial,
                       [sample["time_seconds"] for sample in samples])
    # Read the continuous coordinates too: an orientation alone cannot tell whole turns apart.
    contract = read_json(output / "metadata.json")["numerical_execution_contract"]
    layout = contract["coordinate_layout"]
    angles = {b["owner"]: "q." + str(b["coordinate_start"]) for b in layout["coordinate_blocks"]}
    with (output / "continuous_states.tsv").open() as table:
        records = csv.DictReader(table, delimiter="\t")
        combined = zip(states, samples, records, strict=True)
        for i, ((theta, omega), sample, row) in enumerate(combined):
            torque = wheel[moment]["y"] * ratio * acceleration(theta)
            for joint, body, angle, rate, load in (
                    ("pivot", "pendulum", theta, omega, -ratio * torque),
                    ("axle", "wheel", ratio * theta + offset, ratio * omega, torque)):
                assert abs(float(row[angles[joint]]) - angle) < 1e-8
                _, orientation, _, velocity = motion(sample, body)
                assert math.dist(rotate(orientation, [0, 0, 1]),
                                 [math.sin(angle), 0, math.cos(angle)]) < 1e-8
                assert math.dist(velocity, [0, rate, 0]) < 1e-8
                actual = reactions[coupling["name"], joint][i]["torque_newton_metres"]
                assert abs(actual - load) < 1e-8
                assert abs(reactions[joint][i]["torque_y_newton_metres"] - actual) < 1e-12


def check_rectangular_bricard(_project, samples, _reactions, output):
    """The rectangular linkage rotated so the benchmark's -y points down (+z)."""
    assert samples[-1]["time_nanoseconds"] == 10_000_000_000
    second = next(s for s in samples if s["time_nanoseconds"] == 1_000_000_000)
    # P2 from an independent integration with all six pins in Cartesian coordinates.
    expected = [0.274481319, -0.462330003, 0.886707939]
    assert math.dist(motion(second, "rod2")[0], expected) < 1e-8
    for sample in samples:
        start, orientation, *_ = motion(sample, "rod2")
        tip = moved(start, rotate(orientation, [0, 1, 0]))
        assert math.dist(tip, motion(sample, "rod3")[0]) < 1e-12
        assert math.dist(rotate(orientation, [0, 0, 1]),
                         rotate(motion(sample, "rod3")[1], [0, 0, 1])) < 1e-12

    with (output / "joint_reactions.tsv").open() as loads, \
            (output / "joint_reaction_uniqueness.tsv").open() as flags:
        keys = ["sample_index", "time_nanoseconds", "time_seconds", "element_name"]
        fields = [f"{q}_{axis}_unique" for q in ("force", "torque") for axis in "xyz"]
        for load, row in zip(csv.DictReader(loads, delimiter="\t"),
                             csv.DictReader(flags, delimiter="\t"), strict=True):
            assert list(row) == keys + fields and all(row[k] == load[k] for k in keys)
            assert all(row[k] in ("0", "1") for k in fields)
            bits = "".join(row[k] for k in fields)
            if row["element_name"] == "anchor":
                assert bits == "111111"
            if row["element_name"] == "P3":
                assert bits == "000001"
            if row["element_name"] == "P1" and row["time_nanoseconds"] in ("0", "1000000000"):
                assert bits == ("000010" if row["sample_index"] == "0" else "000000")


def read_coupling_loads(output, mechanics):
    """Only the terms applying each kind of load have rows in the corresponding table."""
    loads = {}
    for file, family in (("coupling_torques", "revolute_joints"),
                         ("coupling_forces", "prismatic_joints")):
        joints = named(mechanics[family])
        keys = [(c["name"], term["joint_name"]) for c in mechanics["constraints"]
                if c["kind"] == "coordinate_coupling" for term in c["terms"]
                if term["joint_name"] in joints]
        table = output / (file + ".tsv")
        assert table.exists() == bool(keys)
        if not keys:
            continue
        with table.open() as stream:
            for i, row in enumerate(csv.DictReader(stream, delimiter="\t")):
                key = row.pop("element_name"), row.pop("joint_name")
                assert key == keys[i % len(keys)] and row["is_unique"] == "1"
                loads.setdefault(key, []).append({k: float(v) for k, v in row.items()})
        assert all(key in loads for key in keys)
    return loads


CHECKS = {"double_pendulum": check_double_pendulum, "thrown_wing_nut": check_thrown_wing_nut,
          "spring_four_bar": check_spring_four_bar, "pantograph": check_pantograph,
          "orthogonal_sliders": check_orthogonal_sliders, "geared_pendulum": check_geared_pendulum,
          "rectangular_bricard": check_rectangular_bricard}


def main():
    root, command, service = map(Path, sys.argv[1:])
    library = root / "mechanism_library"
    starting_points = read_json(root / "apps/vehicle_modeling_web/project_starting_point_catalogue.json")
    mechanisms = [point["source"]["mechanism"] for point in starting_points["starting_points"]
                  if "mechanism" in point["source"]]
    offered = [m["name"] for m in mechanisms if m.get("directory", m["name"]) != "humanoid"]
    directories = [entry.name for entry in library.iterdir() if entry.is_dir() and entry.name != "humanoid"]
    assert sorted(offered) == sorted(directories) == sorted(CHECKS), "each small mechanism has a starting point and a check"
    with tempfile.TemporaryDirectory() as directory, editing_session(service, root) as request:
        scratch = Path(directory)
        for name, check in CHECKS.items():
            source = library / name
            project = read_json(source / f"{name}.vehicle_project.json")
            # As the modelling page does: a new project, and a run of its frozen copy.
            request("new_project_from_template", directory=str(source), name=name)
            frozen = request("freeze_project", directory=str(scratch / f"{name}-project"))["result"]
            assert (frozen["name"], frozen["source_directory"]) == (name, None)
            frozen_project = read_json(Path(frozen["file"]))
            assert frozen_project["run"] == project["run"]
            mechanics = project["model"]["vehicle_definition"]
            assert frozen_project["model"]["vehicle_definition"]["constraints"] == mechanics["constraints"]
            output = scratch / f"{name}-result"
            simulate(command, frozen["file"], root, output)
            permitted = any(c["may_be_redundant"] for c in mechanics["constraints"])
            assert (output / "joint_reaction_uniqueness.tsv").exists() == permitted
            check_project_scene(output, frozen_project)
            with (output / "observations.tsv").open() as table:
                samples = [{key: float(value) for key, value in row.items()}
                           for row in csv.DictReader(table, delimiter="\t")]
            settings = project["run"]["simulation"]
            period, duration = settings["sample_period_nanoseconds"], settings["duration_nanoseconds"]
            assert [sample["time_nanoseconds"] for sample in samples] == list(range(0, duration + 1, period))
            assert all(math.isfinite(value) for sample in samples for value in sample.values())
            # The forces of joints and constraints, sample by sample for each of them.
            reactions = {}
            if (output / "joint_reactions.tsv").exists():
                with (output / "joint_reactions.tsv").open() as table:
                    for row in csv.DictReader(table, delimiter="\t"):
                        reactions.setdefault(row.pop("element_name"), []).append(
                            {key: float(value) for key, value in row.items()})
            held = [record["name"] for family in ("revolute_joints", "ball_rpy_joints", "prismatic_joints",
                                                 "weld_joints") for record in mechanics[family]]
            held.extend(c["name"] for c in mechanics["constraints"]
                        if c["kind"] != "coordinate_coupling")
            assert sorted(reactions) == sorted(held), "every joint and spatial constraint"
            reactions.update(read_coupling_loads(output, mechanics))
            for rows in reactions.values():
                assert [(row["sample_index"], row["time_nanoseconds"]) for row in rows] == [
                    (sample["sample_index"], sample["time_nanoseconds"]) for sample in samples]
            check(project, samples, reactions, output)


if __name__ == "__main__":
    main()
