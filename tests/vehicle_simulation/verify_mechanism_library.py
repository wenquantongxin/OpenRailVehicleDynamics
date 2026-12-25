"""Open every mechanism of the library as a new project, run it, and hold the motion against equations stated here.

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


def check_double_pendulum(project, samples):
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


def check_thrown_wing_nut(project, samples):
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


CHECKS = {"double_pendulum": check_double_pendulum, "thrown_wing_nut": check_thrown_wing_nut}


def main():
    root, command, service = map(Path, sys.argv[1:])
    library = root / "mechanism_library"
    starting_points = read_json(root / "apps/vehicle_modeling_web/project_starting_point_catalogue.json")
    offered = [point["source"]["mechanism"]["name"] for point in starting_points["starting_points"]
               if "mechanism" in point["source"]]
    directories = [entry.name for entry in library.iterdir() if entry.is_dir()]
    assert sorted(offered) == sorted(directories) == sorted(CHECKS), "each mechanism has a starting point and a check"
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
            output = scratch / f"{name}-result"
            simulate(command, frozen["file"], root, output)
            check_project_scene(output, frozen_project)
            with (output / "observations.tsv").open() as table:
                samples = [{key: float(value) for key, value in row.items()}
                           for row in csv.DictReader(table, delimiter="\t")]
            settings = project["run"]["simulation"]
            period, duration = settings["sample_period_nanoseconds"], settings["duration_nanoseconds"]
            assert [sample["time_nanoseconds"] for sample in samples] == list(range(0, duration + 1, period))
            assert all(math.isfinite(value) for sample in samples for value in sample.values())
            check(project, samples)


if __name__ == "__main__":
    main()
