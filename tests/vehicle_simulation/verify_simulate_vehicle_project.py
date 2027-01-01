"""Run saved projects through the installed command's public file and process interfaces."""
import copy
import csv
from contextlib import contextmanager
import filecmp
import json
import math
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path, document):
    path.write_text(json.dumps(document), encoding="utf-8")


@contextmanager
def editing_session(service, root):
    with subprocess.Popen([service, "--data-root", root], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, text=True) as child:
        def request(command, *, accepted=True, **arguments):
            child.stdin.write(json.dumps(dict(id=1, command=command, **arguments)) + "\n")
            child.stdin.flush()
            reply = json.loads(child.stdout.readline())
            assert reply["ok"] is accepted, reply
            return reply
        yield request
        child.stdin.close()
        assert child.wait() == 0


@contextmanager
def result_reader(executable, directory):
    with subprocess.Popen([executable], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as child:
        def query(command, **arguments):
            child.stdin.write(json.dumps(dict(id=1, command=command, result_directory=str(directory), **arguments)) + "\n")
            child.stdin.flush()
            answer = json.loads(child.stdout.readline())
            assert answer["ok"], answer
            return answer["result"]
        yield query
        child.stdin.close()
        assert child.wait() == 0


def progress(result):
    return [json.loads(line) for line in result.stdout.splitlines()]


def simulate(command, project, root, output, *, success=True):
    result = subprocess.run([command, project, "--data-root", root, "--output", output],
                            capture_output=True, text=True)
    if success:
        assert result.returncode == 0, result.stderr
        last = progress(result)[-1]
        assert last["phase"] == "complete" and last["output_directory"] == str(output), last
    else:
        assert result.returncode != 0 and not output.exists(), result
    return result


def check_free_fall_result(result, project):
    gravity = project["run"]["gravitational_acceleration_meters_per_second_squared"]
    start_z = project["model"]["initial_state"]["free_bodies"][0]["position_meters"]["z"]
    assert not (result / "contact_patches.tsv").exists()
    assert not (result / "point_to_point_linear_spring_dampers.tsv").exists()
    assert not (result / "point_to_point_hysteretic_springs.tsv").exists()
    metadata = read_json(result / "metadata.json")
    assert metadata["core_count"] == project["run"]["simulation"]["core_count"]
    assert metadata["physical_observation_contract"]["body_names"] == ["body"]
    with (result / "observations.tsv").open() as bodies, (result / "continuous_states.tsv").open() as states:
        for ordinal, (body, state) in enumerate(zip(csv.DictReader(bodies, delimiter="\t"),
                                                  csv.DictReader(states, delimiter="\t"), strict=True)):
            assert int(body["sample_index"]) == int(state["sample_index"]) == ordinal
            assert body["time_nanoseconds"] == state["time_nanoseconds"]
            time = float(body["time_seconds"])
            height = float(body["body.position_z_meters"])
            speed = float(body["body.linear_velocity_z_meters_per_second"])
            assert height == float(state["q.6"]) and speed == float(state["v.5"])
            assert abs(height - (start_z + 0.5 * gravity * time**2)) < 2e-6
            assert abs(speed - gravity * time) < 1e-8
    assert (result / "COMPLETE").read_text() == f"{ordinal + 1} samples\n"
    assert ordinal + 1 == metadata["sample_count"]
    assert metadata["gravitational_acceleration_meters_per_second_squared"] == gravity


def verify_joint_reactions(command, reader, template, rail_project, root, scratch):
    table = "joint_reactions.tsv"
    project = read_json(template)
    unit = read_json(template)["model"]
    project["model"]["subsystems"] = [{"name": "unit", "model": unit}]
    mechanics = unit["vehicle_definition"]
    mechanics["rigid_bodies"][0].update(moves_freely_in_world=False, mass_kilograms=2)
    mechanics["weld_joints"] = [dict(name="support", parent_frame_name="world", child_frame_name="body")]
    zero = dict(x=0, y=0, z=0)
    mechanics["fixed_frames"] = [
        dict(name="lever", body_name="body", position_in_body_frame_meters=dict(x=1, y=0, z=0),
             rotation_in_body_frame={"form": "aligned_with_body"})]
    mechanics["force_elements"] = [
        dict(kind="translational_spring_damper", name="preload",
             reference_frame_name="world", opposite_frame_name="lever",
             stiffness_newtons_per_meter=zero, damping_newton_seconds_per_meter=zero)]
    unit["initial_state"]["free_bodies"] = []
    unit["initial_state"]["translational_spring_dampers"] = [
        dict(element_name="preload", force_on_reference_end_in_reference_frame_newtons=dict(x=0, y=3, z=0))]
    project["run"]["gravitational_acceleration_meters_per_second_squared"] = 10
    source = scratch / "reactions.vehicle_project.json"
    rail = read_json(rail_project)
    rail_joints = [joint["name"] for family, records in rail["model"]["vehicle_definition"].items()
                   if family.endswith("_joints") for joint in records]
    for case, document, joints in (("preloaded-weld", project, ["unit.support"]),
                                   ("rail-reactions", rail, rail_joints)):
        document["run"]["simulation"].update(duration_nanoseconds=1_000_000, sample_period_nanoseconds=500_000,
                                             frame_period_nanoseconds=500_000)
        write_json(source, document)
        output = scratch / case
        simulate(command, source, root, output)
        with result_reader(reader, output) as query:
            tables = query("open_result")["tables"]
            assert table in tables
            channels = query("list_channels", table=table)["channels"]
            assert {(c["object"], c["quantity"]) for c in channels} == {
                (joint, f"{kind}_{axis}_{suffix}") for joint in joints for axis in "xyz"
                for kind, suffix in (("force", "newtons"), ("torque", "newton_metres"))}
            for c in channels:
                assert c["reference_frame"] == "world"
                assert c["unit"] == ("N" if c["quantity"].startswith("force") else "N·m")
            values = query("read_curves", table=table, channel_indices=list(range(len(channels))),
                           start_nanoseconds=0, end_nanoseconds=1_000_000, pixel_width=3)["curves"]
            for c, curve in zip(channels, values, strict=True):
                points, = curve["segments"]
                assert [t for t, value in points] == [0, 500_000, 1_000_000]
                if case == "preloaded-weld":
                    # The preload on the child is -3 N along y at x = 1 m. Gravity is +20 N along z.
                    expected = {"force_y_newtons": 3, "force_z_newtons": -20, "torque_z_newton_metres": 3}
                    assert all(abs(value - expected.get(c["quantity"], 0)) < 1e-8 for t, value in points), (c, points)
                elif c["quantity"] == "force_z_newtons" and c["object"] in ("rev_wheel_ff_l", "rev_wheel_ff_r"):
                    assert all(math.isfinite(value) and abs(value) > 100 for t, value in points), (c, points)
    free_fall = scratch / "free-fall"
    assert not (free_fall / table).exists()
    with result_reader(reader, free_fall) as query:
        assert table not in query("open_result")["tables"]
    project["run"]["outputs"] = {"joint_reactions": ["unit/support"]}
    write_json(source, project)
    failure = simulate(command, source, root, scratch / "invalid-reactions", success=False)
    assert "$.run.outputs" in failure.stderr and "unknown key" in failure.stderr, failure


def verify_prescribed_force(command, reader, template, root, scratch):
    rail = scratch / "straight/gz18.vehicle_project.json"
    table = "prescribed_forces.tsv"
    for name, path in (("mechanical", template), ("rail", rail)):
        project = read_json(path)
        mechanics = project["model"]["vehicle_definition"]
        mechanics["force_elements"].append(dict(
            kind="prescribed_force", name="push", reference_frame_name="world",
            opposite_frame_name=mechanics["rigid_bodies"][0]["name"],
            direction_in_reference_frame=dict(x=3, y=4, z=0),
            force_newtons=dict(interpolation="smooth_step5", points=[
                dict(time_seconds=0, value=0), dict(time_seconds=.01, value=2)])))
        project["run"]["simulation"].update(duration_nanoseconds=10_000_000,
                                             sample_period_nanoseconds=5_000_000,
                                             frame_period_nanoseconds=5_000_000)
        result = scratch / ("push_" + name)
        source = result.with_suffix(".vehicle_project.json")
        write_json(source, project)
        simulate(command, source, root, result)
        with (result / table).open() as stream:
            for value, row in zip((0, 1, 2), csv.DictReader(stream, delimiter="\t"), strict=True):
                assert row["element_name"] == "push"
                assert float(row["applied_force_newtons"]) == value
                for axis, component in zip("xyz", (.6, .8, 0)):
                    assert math.isclose(float(row[f"force_on_opposite_in_world_{axis}_newtons"]),
                                        value * component)
        with result_reader(reader, result) as query:
            assert table in query("open_result")["tables"]
            channels = query("list_channels", table=table)["channels"]
            titles = {c["quantity"]: c["title"] for c in channels}
            assert len(titles) == 7 and all(c["object"] == "push" for c in channels)
            assert titles["applied_force_newtons"] == {"en": "Applied force (signed)", "zh": "定向力（有符号）"}
            for axis in "XYZ":
                assert titles[f"force_on_opposite_in_world_{axis.lower()}_newtons"] == {
                    "en": f"Force on opposite end {axis} (world)", "zh": f"对端受力 {axis} 分量（世界系）"}
                assert titles[f"application_point_in_world_{axis.lower()}_meters"] == {
                    "en": f"Application point {axis} (world)", "zh": f"作用点 {axis} 坐标（世界系）"}


def verify_point_plane_contact(command, reader, template, root, scratch):
    project = read_json(template)
    model = project["model"]
    mechanics = model["vehicle_definition"]
    mechanics["rigid_bodies"][0].update(
        mass_kilograms=10,
        inertia_moments_about_center_of_mass_kilogram_square_meters=dict(x=1, y=1, z=1))
    body = model["initial_state"]["free_bodies"][0]
    body["position_meters"]["z"] = 0.001
    body["rotation_reference_from_body"] = dict(w=math.sqrt(0.5), x=-math.sqrt(0.5), y=0, z=0)
    mechanics["force_elements"] = [{
        "kind": "point_plane_contact", "name": "ground",
        "reference_frame_name": "world", "opposite_frame_name": "body",
        "normal_stiffness_newtons_per_meter": 100000,
        "normal_damping_newton_seconds_per_meter": 5000,
        "damping_transition_depth_meters": 0.0001, "friction_coefficient": 1,
        "friction_transition_speed_meters_per_second": 0.004}]
    simulation = project["run"]["simulation"]
    simulation.update(duration_nanoseconds=5_000_000, sample_period_nanoseconds=5_000_000,
                      frame_period_nanoseconds=5_000_000)
    simulation["integration"].update(method="cvode_bdf5", relative_tolerance=1e-9,
                                     generalized_position_absolute_tolerance=1e-11,
                                     generalized_velocity_absolute_tolerance=1e-10)
    source = scratch / "point_plane.vehicle_project.json"
    write_json(source, project)
    result = scratch / "point_plane"
    simulate(command, source, root, result)
    table = "point_plane_contacts.tsv"
    with (result / table).open() as stream:
        start, end = csv.DictReader(stream, delimiter="\t")
    assert int(start["time_nanoseconds"]) == 0 and int(end["time_nanoseconds"]) == 5_000_000
    assert float(start["force_on_point_in_world_z_newtons"]) == -100
    # The point stays beyond the transition depth. Here 10 p'' + 5000 p' + 100000 p = 98.1.
    assert abs(float(end["penetration_meters"]) - 0.000998817936544) < 1e-10
    assert abs(float(end["penetration_rate_meters_per_second"]) + 0.000335750455) < 1e-8
    assert abs(float(end["normal_force_newtons"]) - 98.20304138) < 1e-4
    assert float(end["force_on_point_in_world_z_newtons"]) == -float(end["normal_force_newtons"])
    with result_reader(reader, result) as query:
        channels = query("list_channels", table=table)["channels"]
        titles = {channel["quantity"]: channel["title"] for channel in channels}
        assert len(titles) == 8
        assert titles["penetration_meters"] == {"en": "Penetration", "zh": "压入量"}
        assert titles["tangential_force_newtons"] == {
            "en": "Tangential force magnitude", "zh": "切向力大小"}
        for axis in "xyz":
            assert titles[f"force_on_point_in_world_{axis}_newtons"] == {
                "en": f"Force on point {axis.upper()} (world)",
                "zh": f"点端受力 {axis.upper()} 分量（世界系）"}


def verify_revolute_spring_damper(command, reader, template, root, scratch):
    project = read_json(template)
    model = project["model"]
    mechanics = model["vehicle_definition"]
    mechanics["rigid_bodies"][0].update(
        moves_freely_in_world=False,
        inertia_moments_about_center_of_mass_kilogram_square_meters=dict(x=.25, y=.25, z=.38))
    mechanics["revolute_joints"].append(dict(
        name="hinge", parent_frame_name="world", child_frame_name="body",
        axis_in_parent_frame=dict(x=0, y=0, z=3), damping_newton_metre_seconds_per_radian=0))
    mechanics["force_elements"].append(dict(
        kind="revolute_spring_damper", name="return", joint_name="hinge",
        stiffness_newton_meters_per_radian=2, damping_newton_meter_seconds_per_radian=.1,
        nominal_angle_radians=1.2, additional_torque_newton_meters=.3))
    initial = model["initial_state"]
    initial["free_bodies"].clear()
    simulation = project["run"]["simulation"]
    simulation.update(duration_nanoseconds=100_000_000, sample_period_nanoseconds=5_000_000)
    simulation["integration"].update(method="cvode_bdf5", relative_tolerance=1e-10,
                                     generalized_position_absolute_tolerance=1e-11,
                                     generalized_velocity_absolute_tolerance=1e-11)

    # I q'' + c q' + k(q - 1.35) = 0, released from rest.
    decay = .1 / (2 * .38)
    frequency = math.sqrt(2 / .38 - decay**2)
    commands = "revolute_spring_damper_commands.tsv"
    table = "revolute_spring_dampers.tsv"
    for turns in (0, 1):
        angle = .5 + turns * math.tau
        initial["revolute_joints"] = [dict(joint_name="hinge", position_radians=angle,
                                           angular_rate_radians_per_second=0)]
        if turns:
            mechanics["force_elements"].append(dict(
                kind="point_plane_contact", name="ground",
                reference_frame_name="world", opposite_frame_name="body",
                normal_stiffness_newtons_per_meter=1e5,
                normal_damping_newton_seconds_per_meter=5000,
                damping_transition_depth_meters=.0001, friction_coefficient=1,
                friction_transition_speed_meters_per_second=.004))
        source = scratch / f"hinge_{turns}.vehicle_project.json"
        output = scratch / f"hinge_{turns}"
        write_json(source, project)
        simulate(command, source, root, output)
        with (output / table).open() as stream:
            rows = list(csv.DictReader(stream, delimiter="\t"))
        assert not (output / commands).exists()
        assert len(rows) == 21 and list(rows[0]) == [
            "sample_index", "time_nanoseconds", "time_seconds",
            "element_name", "torque_newton_metres"]
        with (output / "continuous_states.tsv").open() as stream:
            for row, state in zip(rows, csv.DictReader(stream, delimiter="\t"), strict=True):
                t = float(row["time_seconds"])
                assert row["element_name"] == "return"
                assert row["time_seconds"] == state["time_seconds"]
                scale = (angle - 1.35) * math.exp(-decay * t)
                sine = math.sin(frequency * t)
                q = 1.35 + scale * (math.cos(frequency * t) + decay / frequency * sine)
                speed = -scale * (2 / .38) / frequency * sine
                assert abs(float(state["q.0"]) - q) < 1e-8
                assert abs(float(state["v.0"]) - speed) < 1e-8
                torque = 2 * (1.35 - q) - .1 * speed
                assert abs(float(row["torque_newton_metres"]) - torque) < 1e-8
        with result_reader(reader, output) as query:
            assert commands not in query("open_result")["tables"]
            torque, = query("list_channels", table=table)["channels"]
            assert torque["unit"] == "N·m" and "joint_name" not in torque
            assert torque["title"] == {"en": "Revolute spring-damper torque",
                                       "zh": "转动铰弹簧阻尼力矩"}
        if turns:
            with (output / "point_plane_contacts.tsv").open() as stream:
                contacts = list(csv.DictReader(stream, delimiter="\t"))
            assert [c["time_nanoseconds"] for c in contacts] == [
                r["time_nanoseconds"] for r in rows]

    spring = mechanics["force_elements"][0]
    bias = dict(spring, name="constant")
    spring.update(
        nominal_angle_radians=dict(interpolation="natural_cubic", points=[
            dict(time_seconds=-1, value=-1), dict(time_seconds=1, value=3)]),
        additional_torque_newton_meters=dict(interpolation="smooth_step5", points=[
            dict(time_seconds=0, value=0), dict(time_seconds=.1, value=1)]))
    mechanics["force_elements"] = [spring, bias]
    source = scratch / "driven.vehicle_project.json"
    output = scratch / "driven"
    write_json(source, project)
    simulate(command, source, root, output)

    def records(file):
        with (output / file).open() as stream:
            return list(csv.DictReader(stream, delimiter="\t"))

    inputs, loads = records(commands), records(table)
    assert len(inputs) == len(loads) == 42
    with result_reader(reader, output) as query:
        tables = query("open_result")["tables"]
        assert commands in tables and table in tables and "prescribed_forces.tsv" not in tables
        channels = query("list_channels", table=commands)["channels"]
        assert len(channels) == 6 and {c["object"] for c in channels} == {"return", "constant"}
        assert {c["quantity"]: c["title"] for c in channels} == {
            "nominal_angle_radians": {"en": "Nominal angle", "zh": "名义角度"},
            "nominal_angular_velocity_radians_per_second": {"en": "Nominal angular velocity", "zh": "名义角速度"},
            "additional_torque_newton_metres": {"en": "Additional torque", "zh": "附加力矩"}}
        sample = query("read_sample", table=commands, channel_indices=list(range(6)), time_nanoseconds=50_000_000)
        rows = {r["element_name"]: r for r in inputs if r["time_nanoseconds"] == "50000000"}
        assert sample["values"] == [float(rows[c["object"]][c["quantity"]]) for c in channels]
    for i, state in enumerate(records("continuous_states.tsv")):
        t = float(state["time_seconds"])
        u = t / .1
        ramp = (1 + 2*t, 2, u**3 * (10 - 15*u + 6*u*u))
        for j, (name, expected) in enumerate([("return", ramp), ("constant", (1.2, 0, .3))]):
            command_row, load = inputs[2*i+j], loads[2*i+j]
            assert command_row["time_seconds"] == load["time_seconds"] == state["time_seconds"]
            assert command_row["element_name"] == load["element_name"] == name
            for column, value in zip(("nominal_angle_radians",
                                      "nominal_angular_velocity_radians_per_second",
                                      "additional_torque_newton_metres"), expected, strict=True):
                assert abs(float(command_row[column]) - value) < 1e-12
            q, w, extra = expected
            torque = extra + 2*(q - float(state["q.0"])) - .1*(float(state["v.0"]) - w)
            assert abs(float(load["torque_newton_metres"]) - torque) < 1e-12


def verify_hanging_spring(command, reader, template, root, scratch):
    # The template has a 1 kg body with its centre of mass at its origin. World +z is down.
    linear = "point_to_point_linear_spring_dampers"
    hysteretic = "point_to_point_hysteretic_springs"
    for family, displacement, nominal_force in ((linear, 0.0, 0.0), (linear, 0.01, 0.0),
                                                (hysteretic, 0.0, 0.0), (hysteretic, 0.0, 25.0)):
        equilibrium = 1.0 + (9.81 - nominal_force) / 100.0
        observations = []
        for reference, opposite in (("world", "body"), ("body", "world")):
            project = read_json(template)
            model = project["model"]
            model["initial_state"]["free_bodies"][0]["position_meters"]["z"] = equilibrium + displacement
            parameters = ({"damping_newton_seconds_per_meter": 0.0} if family == linear else
                          {"hysteresis_ratio": 0.2, "hysteresis_transition_speed_meters_per_second": 0.001})
            model["vehicle_definition"]["force_elements"] = [
                {"kind": family.removesuffix("s"), "name": "spring",
                 "reference_frame_name": reference, "opposite_frame_name": opposite,
                 "nominal_length_meters": 1.0, "stiffness_newtons_per_meter": 100.0, **parameters}]
            if family == hysteretic:
                model["initial_state"][hysteretic] = [
                    {"element_name": "spring", "axial_force_newtons": nominal_force, "kept_by_preload": False}]
            project["run"]["simulation"]["integration"].update(
                relative_tolerance=1e-10, generalized_position_absolute_tolerance=1e-11,
                generalized_velocity_absolute_tolerance=1e-11)
            result = scratch / f"{family}-{reference}-{displacement}-{nominal_force}"
            source = scratch / (result.name + ".vehicle_project.json")
            write_json(source, project)
            simulate(command, source, root, result)
            layout = read_json(result / "metadata.json")["assembled_state_and_force_layout"]
            assert layout["vehicle_body_wrench_count"] == 1
            table = result / "observations.tsv"
            observations.append(table)
            with result_reader(reader, result) as query:
                spring_table = family + ".tsv"
                channels = query("list_channels", table=spring_table)["channels"]
                columns = [channel["column_name"] for channel in channels]
                indices = [columns.index(name) for name in ("length_meters", "spring_force_newtons", "force_newtons")]
                curves = query("read_curves", table=spring_table, channel_indices=indices, start_nanoseconds=0,
                               end_nanoseconds=1_000_000_000, pixel_width=2001)["curves"]
                (lengths,), (spring_forces,), (forces,) = [curve["segments"] for curve in curves]
            with table.open() as stream:
                samples = zip(csv.DictReader(stream, delimiter="\t"), lengths, spring_forces, forces, strict=True)
                for index, (row, (length_time, length), (_, spring), (force_time, force)) in enumerate(samples):
                    time = float(row["time_seconds"])
                    height = float(row["body.position_z_meters"])
                    speed = float(row["body.linear_velocity_z_meters_per_second"])
                    expected = equilibrium + displacement * math.cos(10 * time)
                    assert length_time == force_time == int(row["time_nanoseconds"])
                    assert abs(height - expected) < 2e-7 and abs(length - expected) < 2e-7
                    assert abs(force - nominal_force - 100 * (expected - 1.0)) < 2e-5 and abs(spring - force) < 2e-5
                    assert abs(speed + 10 * displacement * math.sin(10 * time)) < 2e-6
                    if index == 1 and displacement:
                        assert abs(speed / time + 1.0) < 1e-5
                assert index == 2000 and time == 1.0
        assert filecmp.cmp(*observations, shallow=False), "exchanging the ends changed the body motion"


def check_event(output):
    return {"phase": "check", "working_directories": [
        str(output) + ".partial", str(output) + ".failure_result.json.partial"]}


def scene_frames(directory, table, indices):
    layout = struct.Struct(f"<{table['row_value_count']}d")
    with (directory / "scene_record" / table["file"]).open("rb") as data:
        for index in indices:
            data.seek(index * layout.size)
            yield layout.unpack(data.read(layout.size))


def check_project_scene(directory, project, ends_at_accepted_endpoint=True):
    scene = read_json(directory / "scene_record/scene.json")
    assets = scene["assets"]
    assert read_json(directory / "scene_record" / assets["visual_definition_file"]) == project["model"]["visual_definition"]
    settings = project["run"]["simulation"]
    period = settings["frame_period_nanoseconds"]
    terminal = settings["duration_nanoseconds"]
    ticks = [*range(0, terminal, period), terminal]
    assert math.isclose(scene["description"]["nominal_sample_period_seconds"], period * 1e-9)
    table = scene["frame_table"]
    assert table["frame_count"] == len(ticks)
    columns = table["columns"]
    rows = list(scene_frames(directory, table, range(len(ticks))))
    for index, (tick, row) in enumerate(zip(ticks, rows, strict=True)):
        assert row[columns["time_nanoseconds"]] == tick and row[columns["sample_index"]] == index
        assert math.isclose(row[columns["time_seconds"]], tick * 1e-9, rel_tol=1e-15)
        assert row[columns["phase"]] == (
            0 if index == 0 else 2 if tick == terminal and ends_at_accepted_endpoint else 1)
    return scene, rows


def coordinate_parameters(root, method):
    configuration = root / "tools/dynamics_qualification/integration_configurations"
    parameters = read_json(configuration / (method + "_explicit_trial.json"))
    del parameters["schema_version"]
    return parameters


def verify_integration_methods(command, template, root, scratch):
    for method in ("cvode_bdf2", "cvode_bdf5", "radau5", "newmark", "zhai"):
        project = read_json(template)
        settings = project["run"]["simulation"]
        fixed_step = method in ("newmark", "zhai")
        if fixed_step:
            integration = coordinate_parameters(root, method)
            if method == "newmark":
                integration["newton"]["scales"]["series_force"] = {"correction": 0, "residual": -1, "reference": 0}
            settings["integration"] = integration
        else:
            integration = settings["integration"]
            integration["method"] = method
            if method == "radau5":
                del integration["jacobian_increment_rule"]
            else:
                integration["jacobian_increment_rule"] = "cvode" if method == "cvode_bdf2" else "tolerance_ratio"
            integration["series_force_absolute_tolerance_newtons"] = -1
        settings["duration_nanoseconds"] = 10_000_000
        settings["sample_period_nanoseconds"] = 500_000
        settings["frame_period_nanoseconds"] = 187_500
        project["model"]["visual_definition"]["parts"][0]["size_meters"][0] = 1.25
        budget = "maximum_internal_steps_per_advance"
        if fixed_step:
            steps, remainder = divmod(settings["duration_nanoseconds"], integration["step_size_nanoseconds"])
            assert remainder == 0
            integration[budget] = steps
        source = scratch / (method + ".vehicle_project.json")
        write_json(source, project)
        result = scratch / method
        events = progress(simulate(command, source, root, result))
        assert events[0] == check_event(result)
        assert [event["phase"] for event in events[-3:]] == ["observation", "publication", "complete"]
        advance = events[1:-3]
        assert all(event["phase"] == "advance" for event in advance)
        times = [event["accepted_time_seconds"] for event in advance]
        assert times[0] == 0 and all(first < second for first, second in zip(times, times[1:]))
        assert times[-1] == advance[0]["terminal_time_seconds"] == settings["duration_nanoseconds"] * 1e-9
        assert all(event["accepted_time_seconds"] == times[-1] for event in events[-3:])
        check_free_fall_result(result, project)
        scene, rows = check_project_scene(result, project)
        assert "track_drawing" not in scene["assets"]
        columns = scene["frame_table"]["columns"]
        bodies = columns["body_states"]
        height = bodies["offset"] + bodies["value_layout"].index("position_z_meters")
        start_z = project["model"]["initial_state"]["free_bodies"][0]["position_meters"]["z"]
        gravity = project["run"]["gravitational_acceleration_meters_per_second_squared"]
        for row in rows:
            time = row[columns["time_seconds"]]
            assert abs(row[height] - (start_z + 0.5 * gravity * time**2)) < 2e-6
        assert (result / "COMPLETE").read_text() == "21 samples\n"
        numerical = read_json(result / "metadata.json")["numerical_execution_contract"]
        performance = read_json(result / "performance.json")
        assert numerical["integrator_recipe_identifier"] == performance["integrator_recipe_identifier"] == method
        expected = copy.deepcopy(integration)
        if method == "newmark":
            del expected["newton"]["scales"]["series_force"]
            del expected["newton"]["scales"]["angle"]
        elif not fixed_step:
            del expected["series_force_absolute_tolerance_newtons"]
            assert "series_force_absolute_tolerance_newtons" not in numerical
        assert all(numerical[key] == value for key, value in expected.items() if key != "method")
        work = performance["integration_work"]["integration_statistics"]
        assert work["successful_internal_step_count"] > 0
        effective = performance["effective_integration_settings"]
        assert effective["method"] == method and effective[budget] == integration[budget]
        if fixed_step:
            assert work["successful_internal_step_count"] == steps
            assert numerical["step_size_seconds"] == integration["step_size_nanoseconds"] * 1e-9
            assert times[1] == numerical["step_size_seconds"] == effective["nominal_step_size_seconds"]
            if method == "newmark":
                assert effective["maximum_iterations"] == integration["newton"]["maximum_iterations"]
        else:
            assert effective["relative_tolerance"] == integration["relative_tolerance"]
            assert effective["component_absolute_tolerances"] == (
                [integration["generalized_position_absolute_tolerance"]] * 7 +
                [integration["generalized_velocity_absolute_tolerance"]] * 6)
            if method == "radau5":
                assert not effective["corrects_step_ends"]
                assert math.isclose(effective["derived"]["relative_tolerance"],
                                    0.1 * integration["relative_tolerance"] ** (2 / 3))
            else:
                assert numerical["maximum_bdf_order"] == int(method[-1]) == effective["maximum_bdf_order"]
                assert effective["jacobian_increment_rule"] == integration["jacobian_increment_rule"]
                assert effective["linear_setup_frequency"] == 30 and effective["jacobian_evaluation_frequency"] == 51
                assert effective["maximum_steps_per_cvode_call"] == 1_000_000 and effective["sundials_version"] == "7.7.0"
                assert not effective["stability_limit_detection"] and not effective["projection_enabled"]
                assert "minimum_step_seconds" not in effective and "project_error_estimate" not in effective

        # Only the endpoints are recorded, so the solver samples precisely the original table clock.
        settings["frame_period_nanoseconds"] = settings["duration_nanoseconds"] + 1
        if method == "newmark":
            del integration["newton"]["scales"]["angle"]
        write_json(source, project)
        endpoints = scratch / (method + "-endpoints")
        simulate(command, source, root, endpoints)
        check_project_scene(endpoints, project)
        for filename in ("continuous_states.tsv", "observations.tsv", "COMPLETE"):
            assert filecmp.cmp(result / filename, endpoints / filename, shallow=False), (method, filename)
        assert read_json(endpoints / "performance.json")["integration_work"]["integration_statistics"] == work

        integration[budget] = steps - 1 if fixed_step else 1
        write_json(source, project)
        refused = scratch / (method + "-over-budget")
        failure = simulate(command, source, root, refused, success=False)
        assert failure.returncode == 1 and not refused.with_suffix(".partial").exists(), failure
        record = refused.with_suffix(".failure_result.json")
        if fixed_step:
            assert "simulation_settings." + budget in failure.stderr, failure
            assert progress(failure) == [
                check_event(refused),
                {"phase": "failed", "failure_record": None, "reason": failure.stderr.strip()}]
            assert not record.exists()
        else:
            assert "could not publish failure result" not in failure.stderr, failure
            last, terminal = progress(failure)[-2:]
            assert last["phase"] == "advance" and 0 < last["accepted_time_seconds"] < times[-1]
            archive = read_json(record)
            assert terminal == {"phase": "failed", "failure_record": str(record), "reason": archive["original_message"]}
            assert archive["failure_stage"] == "advance" and not archive["completed"], archive
            assert archive["numerical_failure_reason"] == "advance_work_budget_exhausted", archive
            assert archive["effective_integration_settings"] == {**effective, budget: 1}
            recorded = archive["configuration"]
            assert recorded["sample_period_nanoseconds"] == settings["sample_period_nanoseconds"]
            assert recorded["numerical_execution_contract"]["integrator_recipe_identifier"] == method
            assert recorded["numerical_execution_contract"][budget] == 1


def verify_tyre_tolerance_and_state_columns(command, reader, template, root, scratch):
    project = read_json(template)
    settings = project["run"]["simulation"]
    settings["duration_nanoseconds"] = settings["sample_period_nanoseconds"]
    field = "tyre_lateral_force_absolute_tolerance_newtons"
    source = scratch / "wheel.vehicle_project.json"
    output = scratch / "wheel"
    model = project["model"]
    body = model["initial_state"]["free_bodies"][0]
    body["position_meters"]["z"] = -0.375
    body["body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second"]["x"] = 3.0
    body["body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second"]["y"] = -8.0
    model["vehicle_definition"]["tyre_road_contacts"] = [{
        "name": "tyre", "wheel_body_name": "body", "longitudinal_friction": 1, "lateral_friction": 1,
        "parameters": dict(free_radius_meters=0.5, vertical_stiffness_newtons_per_meter=8000,
                           vertical_damping_newton_seconds_per_meter=0, nominal_load_newtons=1000,
                           nominal_friction=1, longitudinal_slip_stiffness_newtons=6000,
                           lateral_slip_stiffness_newtons=8000, lateral_stiffness_load_slope=0,
                           sliding_slip=0.3, sliding_force_newtons=800, asymptotic_force_newtons=400,
                           inflation_pressure_kilopascals=200, nominal_width_meters=0.2,
                           relaxation_length_meters=0.75, rolling_resistance_coefficient=0,
                           effective_radius_coefficient=1, lateral_stiffness_newtons_per_meter=0)}]
    model["initial_state"]["tyre_lateral_forces"] = [{"tyre_name": "tyre", "lateral_force_newtons": 0}]
    for tolerance in (None, -1, 1e-8):
        if tolerance is not None:
            settings["integration"][field] = tolerance
        write_json(source, project)
        if tolerance is None or tolerance <= 0:
            failed = simulate(command, source, root, output, success=False)
            assert "simulation_settings." + field in failed.stderr and "positive" in failed.stderr, failed
        else:
            simulate(command, source, root, output)
            metadata = read_json(output / "metadata.json")
            assert metadata["numerical_execution_contract"][field] == tolerance
            layout = metadata["assembled_state_and_force_layout"]
            assert layout["series_force_state_count"] == 0 and layout["tyre_lateral_force_state_count"] == 1

    # The tyre follows both series forces, after seven positions and six velocities.
    model["vehicle_definition"]["force_elements"] = [
        dict(kind="series_spring_viscous_damper", name=name, axis="longitudinal",
             reference_frame_name="world", opposite_frame_name="body",
             series_stiffness_newtons_per_meter=10, series_damping_newton_seconds_per_meter=2)
        for name in ("first", "second")]
    model["initial_state"]["series_spring_viscous_dampers"] = [
        dict(element_name="first", reference_end_axial_force_newtons=7),
        dict(element_name="second", reference_end_axial_force_newtons=-3)]
    model["initial_state"]["tyre_lateral_forces"][0]["lateral_force_newtons"] = -13
    settings["integration"]["series_force_absolute_tolerance_newtons"] = 0.1
    for method in (settings["integration"]["method"], "newmark", "zhai"):
        mixed = scratch / ("mixed-" + method)
        if method in ("newmark", "zhai"):
            settings["integration"] = coordinate_parameters(root, method)
        if method == "newmark":
            write_json(source, project)
            failed = simulate(command, source, root, mixed, success=False)
            assert "simulation_settings.newton.scales.tyre_lateral_force.correction" in failed.stderr, failed
            del settings["integration"]["newton"]["scales"]["angle"]
            settings["integration"]["newton"]["scales"]["tyre_lateral_force"] = dict(
                correction=1e-8, residual=2e-8, reference=3e4)
        write_json(source, project)
        simulate(command, source, root, mixed)
        contract = read_json(mixed / "metadata.json")["numerical_execution_contract"]
        assert all(contract[k] == v for k, v in settings["integration"].items() if k != "method")
        assert [(b["owner"], b["family"], b["internal_state_start"], b["physical_state_start"])
                for b in contract["coordinate_layout"]["coordinate_blocks"] if "internal_state_start" in b] == [
            ("first", "series_force", 0, 13), ("second", "series_force", 1, 14), ("tyre", "tyre_lateral_force", 2, 15)]
        with result_reader(reader, mixed) as query:
            table = "continuous_states.tsv"
            channels = query("list_channels", table=table)["channels"]
            assert [(c["column_name"], c["object"], c["quantity"]) for c in channels[13:]] == [
                ("z.0", "first", "internal_force"), ("z.1", "second", "internal_force"),
                ("z.2", "tyre", "lateral_force_newtons")]
            assert query("read_sample", table=table, channel_indices=[13, 14, 15],
                         time_nanoseconds=0)["values"] == [7, -3, -13]


def verify_refusals(command, template, root, scratch):
    broken = scratch / "draft.vehicle_project.json"
    for reason, location in (("terminal time must be positive", "simulation_settings.duration_seconds"),
                             ("mass", "rigid_body 'body'"),
                             ("unit quaternion", "rigid_body 'body'.initial_state.rotation_reference_from_body")):
        draft = read_json(template)
        if reason == "mass":
            draft["model"]["vehicle_definition"]["rigid_bodies"][0]["mass_kilograms"] = 0
        elif reason == "unit quaternion":
            draft["model"]["initial_state"]["free_bodies"][0]["rotation_reference_from_body"]["w"] = 2
        else:
            draft["run"]["simulation"]["duration_nanoseconds"] = -1
        write_json(broken, draft)
        output = scratch / "rejected"
        failure = simulate(command, broken, root, output, success=False)
        assert failure.returncode == 1 and reason in failure.stderr and location in failure.stderr, failure
        assert progress(failure) == [
            check_event(output),
            {"phase": "failed", "failure_record": None, "reason": failure.stderr.strip()}]
        assert not output.with_suffix(".failure_result.json").exists() and not output.with_suffix(".partial").exists()

    # Even a project that cannot be opened must first be refused an occupied destination.
    absent_project = scratch / "absent.vehicle_project.json"
    for suffix in ("", ".failure_result.json"):
        destination = scratch / "occupied"
        occupied = destination.with_suffix(suffix)
        occupied.touch()
        failure = subprocess.run([command, absent_project, "--data-root", root, "--output", destination],
                                 capture_output=True, text=True)
        assert failure.returncode == 1 and "already exists" in failure.stderr and progress(failure) == [
            {"phase": "failed", "failure_record": None, "reason": failure.stderr.strip()}]
        assert occupied.is_file()
        occupied.unlink()


def verify_vertical_rack(command, reader, template, root, scratch):
    """A falling rack with z = 0.25 theta. Its weight must also accelerate the pinion."""
    mechanisms = root / "mechanism_library"
    project = read_json(mechanisms / "geared_pendulum/geared_pendulum.vehicle_project.json")
    model = project["model"]
    vehicle = model["vehicle_definition"]
    rack, pinion = vehicle["rigid_bodies"]
    rack["mass_kilograms"] = 4.0
    rack["center_of_mass_in_body_frame_meters"]["z"] = 0.0
    pinion["inertia_moments_about_center_of_mass_kilogram_square_meters"] = dict(x=.5, y=.75, z=.5)
    vehicle["revolute_joints"].pop(0)
    vehicle["prismatic_joints"].append({
        "name": "slide", "child_frame_name": rack["name"], "parent_frame_name": "world",
        "axis_in_parent_frame": dict(x=0, y=0, z=1), "damping_newton_seconds_per_meter": 0})
    vehicle["constraints"][0].update(
        name="mesh", terms=[dict(joint_name="slide", coefficient=1),
                            dict(joint_name="axle", coefficient=-.25)])
    initial = model["initial_state"]
    initial["revolute_joints"].pop(0)
    initial["revolute_joints"][0]["position_radians"] = 0
    initial["prismatic_joints"].append(
        dict(joint_name="slide", displacement_meters=0, linear_rate_meters_per_second=0))
    project["run"]["simulation"]["duration_nanoseconds"] = 100_000_000
    # Include the instance in both dotted names. The free cube has no effect on the rack.
    project["model"] = read_json(template)["model"]
    project["model"]["subsystems"] = [{"name": "unit", "model": model}]
    file, output = scratch / "rack.vehicle_project.json", scratch / "rack-result"
    write_json(file, project)
    simulate(command, file, root, output)

    # alpha = 4 g r / (0.75 + 4 r²), F = 4 (r alpha - g), torque = 0.75 alpha.
    gravity = project["run"]["gravitational_acceleration_meters_per_second_squared"]
    alpha = 4 * gravity * .25 / (.75 + 4 * .25**2)
    with (output / "observations.tsv").open() as stream:
        samples = list(csv.DictReader(stream, delimiter="\t"))
    assert len(samples) > 1
    for row in samples:
        t = float(row["time_seconds"])
        speed = float(row["unit.wheel.angular_velocity_y_radians_per_second"])
        velocity = float(row["unit.pendulum.linear_velocity_z_meters_per_second"])
        assert abs(speed - alpha * t) < 1e-10 and abs(velocity - .25 * alpha * t) < 1e-10
    for file, joint, quantity, expected in (
            ("coupling_forces.tsv", "slide", "force_newtons", 4 * (.25 * alpha - gravity)),
            ("coupling_torques.tsv", "axle", "torque_newton_metres", .75 * alpha)):
        with (output / file).open() as stream:
            for row, sample in zip(csv.DictReader(stream, delimiter="\t"), samples, strict=True):
                assert list(row) == ["sample_index", "time_nanoseconds", "time_seconds",
                                     "element_name", "joint_name", quantity, "is_unique"]
                assert all(row[k] == sample[k] for k in list(row)[:3])
                assert (row["element_name"], row["joint_name"], row["is_unique"]) == (
                    "unit.mesh", "unit." + joint, "1")
                assert abs(float(row[quantity]) - expected) < 1e-12
        with result_reader(reader, output) as query:
            load, unique = query("list_channels", table=file)["channels"]
            assert load["object"] == unique["object"] == "unit.mesh"
            assert load["joint_name"] == unique["joint_name"] == "unit." + joint
            assert load["title"]["en"] == "Coupling " + quantity.split("_")[0]
            if joint == "axle":
                assert load["unit"] == "N·m" and load["title"]["zh"] == "耦合力矩"
            assert unique["quantity"] == "is_unique"

    # Permission alone leaves the flags true. With two identical couplings only
    # their sum is determined. It is this sum that each tree joint transmits.
    mesh, = vehicle["constraints"]
    mesh["may_be_redundant"] = True
    for repeat in (False, True):
        if repeat:
            vehicle["constraints"].append(dict(mesh, name="copy"))
        project_file = scratch / "permitted.vehicle_project.json"
        write_json(project_file, project)
        output = scratch / ("double-mesh" if repeat else "one-mesh")
        simulate(command, project_file, root, output)
        with (output / "joint_reaction_uniqueness.tsv").open() as stream:
            flags = list(csv.DictReader(stream, delimiter="\t"))
        assert len(flags) == 2 * len(samples)
        assert all(row[k] == "1" for row in flags for k in row if k.endswith("_unique"))
        for table in ("coupling_torques.tsv", "coupling_forces.tsv"):
            with (output / table).open() as stream:
                terms = list(csv.DictReader(stream, delimiter="\t"))
            assert len(terms) == len(samples) * (2 if repeat else 1)
            assert all(row["is_unique"] == ("0" if repeat else "1") for row in terms)
            with result_reader(reader, output) as query:
                channels = query("list_channels", table=table)["channels"]
                for channel in channels:
                    expected = repeat and channel["quantity"] != "is_unique"
                    assert channel.get("non_unique_at_some_sample", False) == expected


def verify_constraints(command, root, scratch):
    """The four bars of the mechanism library, which a pin closes. What the stated positions leave open is closed
    where it could be rounding and refused otherwise, as are velocities that the pin does not allow and a method
    that does not keep it closed. A run stopped near a singular position reports what it reached and why."""
    library = read_json(root / "mechanism_library/spring_four_bar/spring_four_bar.vehicle_project.json")
    file, output = scratch / "linkage.vehicle_project.json", scratch / "linkage-result"

    def joint(project, name):
        return next(record for record in project["model"]["initial_state"]["revolute_joints"]
                    if record["joint_name"] == name)

    def marker(project, name):
        return next(frame["position_in_body_frame_meters"]
                    for frame in project["model"]["vehicle_definition"]["fixed_frames"] if frame["name"] == name)

    def run(edit, success=True):
        project = copy.deepcopy(library)
        edit(project)
        write_json(file, project)
        shutil.rmtree(output, ignore_errors=True)
        return simulate(command, file, root, output, success=success), project

    def turn_rocker(angle):
        return lambda project: joint(project, "rocker_bearing").update(
            position_radians=joint(project, "rocker_bearing")["position_radians"] + angle)

    def started():
        with (output / "continuous_states.tsv").open() as states:
            return {key: float(value) for key, value in next(csv.DictReader(states, delimiter="\t")).items()}

    result, project = run(turn_rocker(3e-5))
    assert "positions leave open 'coupler_pin along x' by" in result.stderr
    assert "joint 'rocker_bearing' changed by" in result.stderr
    assert 1e-5 < abs(started()["q.2"] - joint(project, "rocker_bearing")["position_radians"]) < 1e-4
    # A rate that could be rounding is fitted like a gap that could be, and told.
    result, _ = run(lambda project: joint(project, "crank_bearing").update(angular_rate_radians_per_second=1e-3))
    assert "velocities contradict 'coupler_pin along" in result.stderr and "changed by" in result.stderr
    assert 1e-4 < started()["v.0"] < 1e-3 and started()["v.1"] != 0 and started()["v.2"] != 0

    def use_method(project, method):
        settings = project["run"]["simulation"]
        if method == "radau5":
            settings["integration"]["method"] = method
            del settings["integration"]["jacobian_increment_rule"]
        else:
            settings["duration_nanoseconds"] = 50_000_000
            settings["integration"] = coordinate_parameters(root, method)
            settings["integration"]["step_size_nanoseconds"] = 1_000_000

    for method in ("radau5", "zhai", "newmark"):
        _, project = run(lambda p: use_method(p, method))
        metadata = read_json(output / "metadata.json")
        settings = project["run"]["simulation"]
        assert metadata["numerical_execution_contract"]["integrator_recipe_identifier"] == method
        assert metadata["terminal_time_nanoseconds"] == settings["duration_nanoseconds"]
        check_project_scene(output, project)

    for edit, reason in (
            (turn_rocker(5e-3), "Closing would change joint 'rocker_bearing' by"),
            (lambda project: marker(project, "rocker_end").update(x=5.0), "no closed position was found nearby"),
            (lambda project: joint(project, "crank_bearing").update(angular_rate_radians_per_second=1.0),
             "the stated velocities contradict 'coupler_pin")):
        failure, _ = run(edit, success=False)
        assert reason in failure.stderr, failure.stderr
        assert progress(failure)[-1] == {"phase": "failed", "failure_record": None, "reason": failure.stderr.strip()}

    def make_parallelogram(project):
        """Crank and rocker as long as each other, coupler as long as the ground: they pass a line once a turn."""
        marker(project, "crank_end")["x"] = marker(project, "rocker_end")["x"] = 0.3
        marker(project, "coupler_end")["x"] = marker(project, "rocker_pivot")["x"] = 0.8
        project["model"]["vehicle_definition"]["force_elements"] = []
        for name, sign in (("crank_bearing", 1), ("coupler_bearing", -1), ("rocker_bearing", 1)):
            joint(project, name).update(position_radians=sign * 0.4, angular_rate_radians_per_second=sign * 12.0)
        project["run"]["simulation"]["duration_nanoseconds"] = 1_000_000_000

    result, project = run(make_parallelogram)
    last = progress(result)[-1]
    reason = last["stopped_by_constraints"]
    assert "singular position" in reason and "'coupler_pin along" in reason and reason in result.stderr
    settings = project["run"]["simulation"]
    period, count = settings["sample_period_nanoseconds"], last["sample_count"]
    assert 2 <= count < settings["duration_nanoseconds"] // period
    reached = (count - 1) * period
    assert reached * 1e-9 <= last["accepted_time_seconds"] < (reached + period) * 1e-9
    metadata = read_json(output / "metadata.json")
    assert (metadata["completed"], metadata["sample_count"], metadata["terminal_time_nanoseconds"]) == (
        True, count, reached)
    assert metadata["stopped_by_constraints"] == {"accepted_time_seconds": last["accepted_time_seconds"],
                                                  "reason": reason}
    assert (output / "COMPLETE").read_text() == f"{count} samples\n"
    for table, rows_per_sample in (("continuous_states.tsv", 1), ("observations.tsv", 1), ("joint_reactions.tsv", 4)):
        with (output / table).open() as rows:
            times = [int(row["time_nanoseconds"]) for row in csv.DictReader(rows, delimiter="\t")]
        assert times == [index * period for index in range(count) for _ in range(rows_per_sample)], table
    # The run ended between two frames: its last one is read off the dense output like those before it.
    settings["duration_nanoseconds"] = reached
    check_project_scene(output, project, ends_at_accepted_endpoint=False)


def verify_tool_stopped_by_constraints(reference_cli, root, scratch):
    """Two rods couple the wheelsets of a bogie, with cranks opposite each other and not at right angles: as the
    wheels roll, the rods come to lie in one line. A tool that needs the whole run publishes nothing and says why."""
    assets = root / "vehicle_library/gz18"
    vehicle = read_json(assets / "vehicle_definition.json")
    pins = {"upper": -0.1, "lower": math.pi - 0.1}
    for end in ("leading", "trailing"):
        for pin, angle in pins.items():
            vehicle["fixed_frames"].append({
                "name": f"{end}_{pin}_pin", "body_name": f"front_{end}_wheelset",
                "position_in_body_frame_meters": {"x": 0.2 * math.cos(angle), "y": 0.0, "z": 0.2 * math.sin(angle)},
                "rotation_in_body_frame": {"form": "aligned_with_body"}})
    vehicle["constraints"] = [
        {"kind": "distance", "name": f"{pin}_rod", "first_frame_name": f"leading_{pin}_pin",
         "second_frame_name": f"trailing_{pin}_pin", "distance_meters": 2.5, "may_be_redundant": False}
        for pin in pins]
    definition, output = scratch / "coupled_wheelsets.json", scratch / "coupled-wheelsets"
    write_json(definition, vehicle)
    result = subprocess.run(
        [reference_cli, definition, assets / "startup_states/moving_startup_60kmh.json",
         root / "track_library/geometries/straight_level_2000m.json", root, "aar6_irregularity", output,
         "10000000", "500000"], capture_output=True, text=True)
    assert result.returncode == 1 and not output.exists(), result
    assert not Path(f"{output}.partial").exists(), result
    failure = read_json(Path(f"{output}.failure_result.json"))
    message = failure["original_message"]
    assert failure["failure_stage"] == "advance" and not failure["completed"], failure
    assert "singular position" in message and message in result.stderr, failure
    assert "'upper_rod distance'" in message and "'lower_rod distance'" in message, failure
    assert 2e-3 < failure["last_public_accepted_time_seconds"] < 3e-3, failure


def compare_metadata(expected, actual, project_file):
    for key in ("completed", "sample_count", "terminal_time_nanoseconds", "sample_period_nanoseconds",
                "vehicle_name", "mechanical_definition_identifier", "load_condition_identifier",
                "wheel_profile_identifier", "rail_profile_identifier", "contact_strategy_identifier",
                "track_irregularity_identifier",
                "initial_longitudinal_velocities_meters_per_second", "assembled_state_and_force_layout",
                "continuous_state_observation_contract", "contact_observation_contract",
                "base_track_definition_interval_meters", "boundary_use", "longest_zero_contact_run_samples"):
        assert expected[key] == actual[key], key
    expected_columns = expected["physical_observation_contract"].copy()
    del expected_columns["schema_identifier"]
    assert expected_columns == actual["physical_observation_contract"]
    numerical = expected["numerical_execution_contract"]
    # Compilation audits, the request-file version and startup environment belong to qualification.
    report_only = {"execution_conditions_at_start", "floating_point_compilation_contract",
                   "integration_configuration_schema_version"}
    assert actual["numerical_execution_contract"] == {
        key: value for key, value in numerical.items() if key not in report_only and value is not None}
    assert Path(actual["input_paths"]["vehicle_project"]) == project_file
    assert actual["input_paths"]["orvd_data_root"] == expected["input_paths"]["orvd_data_root"]


def compare_integration_work(actual, reference, core_count, numerical):
    # Each of these runs has enough wheels and Jacobian columns for the full team.
    def check_team(work):
        counts = work["integration_statistics"]
        requested = counts.pop("requested_dense_finite_difference_jacobian_worker_count")
        assert counts.pop("peak_jacobian_worker_count") == requested
        assert counts.pop("peak_wheel_rail_contact_worker_count") == requested
        return requested

    environment = numerical["execution_conditions_at_start"]
    workers = check_team(actual)
    assert 1 <= workers <= core_count
    if affinity := environment["cpu_affinity_at_start"]:
        assert workers == min(core_count, len(affinity))
    assert check_team(reference) == environment["openmp_runtime_maximum_threads"]
    assert actual == reference


def verify_contact_case(command, service, reference_cli, root, scratch, vehicle, geometry, dataset, recipe):
    scratch.mkdir()
    assets = root / "vehicle_library" / vehicle
    line = root / "track_library" / "geometries" / (geometry + ".json")
    definition = assets / "vehicle_definition.json"
    startup = assets / "startup_states/moving_startup_60kmh.json"
    reference = scratch / "qualification"
    subprocess.run([reference_cli, *recipe, definition, startup, line, root, dataset or "none",
                    reference, "1000000000", "500000", "--scene-record"], check=True)
    expected = read_json(reference / "metadata.json")
    # Give the project the method actually used by the independent reference run.
    settings = read_json(root / "apps/vehicle_modeling_web/project_templates" / (vehicle + ".simulation.json"))
    numerical = expected["numerical_execution_contract"]
    for key in settings["integration"]:
        settings["integration"][key] = numerical["integrator_recipe_identifier" if key == "method" else key]
    settings["duration_nanoseconds"] = expected["terminal_time_nanoseconds"]
    settings["sample_period_nanoseconds"] = expected["sample_period_nanoseconds"]
    settings["frame_period_nanoseconds"] = 37_750_000
    settings_file = scratch / "settings.json"
    write_json(settings_file, settings)
    contact = read_json(assets / "contact_record.json")
    source = scratch / "wheel-profile.json"
    shutil.copyfile(root / contact["wheel"]["profile"]["profile_path"], source)
    contact["wheel"]["profile"]["profile_path"] = str(source)
    write_json(scratch / "contact.json", contact)
    with editing_session(service, root) as request:
        request("open_vehicle", vehicle_definition_path=str(definition),
                startup_state_path=str(startup), contact_record_path=str(scratch / "contact.json"),
                track_geometry_path=str(line), simulation_settings_path=str(settings_file),
                track_cross_section_path=str(root / "track_library/cross_sections/standard_gauge.json"),
                visual_definition_path=str(assets / "visualization/visual_definition.json"))
        profile = read_json(source.rename(scratch / "removed-wheel-profile.json"))
        if dataset:
            request("select_track_irregularity", library_identifier=dataset)
        request("save_vehicle_project_as", directory=str(scratch), name=vehicle)
        request("open_vehicle_project", directory=str(scratch), name=vehicle)
        request("save_vehicle_project")
        properties = request("get_properties", subject={"settings": "wheel"})["result"]["properties"]
        assert [(p["name"], p["editable"], p["value"]) for p in properties if p["name"].startswith("profile.")] == [
            ("profile.profile_identifier", False, profile["profile_identifier"]),
            ("profile.point_count", False, len(profile["lateral_meters"]))]
        assert request("check")["result"]["passed"]
        preview = request("get_preview")["result"]["preview"]

    project_file = scratch / (vehicle + ".vehicle_project.json")
    project = read_json(project_file)
    assert project["run"]["wheel_rail_contact"]["parameters"]["wheel"]["profile"] == profile
    # Save As names the vehicle and definition after its file. Compare the original asset identities too.
    identity = read_json(definition)
    for key in ("vehicle_name", "mechanical_definition_identifier"):
        project["model"]["vehicle_definition"][key] = identity[key]
    write_json(project_file, project)
    actual = scratch / "project-result"
    simulate(command, project_file, root, actual)
    scene, rows = check_project_scene(actual, project)
    drawing = scene["assets"]["track_drawing"]
    assert drawing["swept_sections"] == preview["swept_sections"] and len(drawing["swept_sections"]) == 2
    assert [frame["origin_meters"] for frame in drawing["path_frames"]] == [
        frame["origin"] for frame in preview["path_frames"]]
    assert [[pose["origin_meters"] for pose in rail] for rail in drawing["section_frames"]] == [
        [pose["origin"] for pose in rail] for rail in preview["section_frames"]]
    recorded = read_json(reference / "scene_record/scene.json")
    for key in ("bodies", "wheel_placements"):
        assert scene["description"][key] == recorded["description"][key]
    columns = scene["frame_table"]["columns"]
    assert columns["wheel_spin_angles"]["count"] == (8 if vehicle == "irw" else 0)
    # At common instants every body state and every independent-wheel angle matches the reference.
    period = settings["sample_period_nanoseconds"]
    shared = [row for row in rows if int(row[columns["time_nanoseconds"]]) % period == 0]
    indices = [int(row[columns["time_nanoseconds"]]) // period for row in shared]
    body_and_wheel = slice(columns["body_states"]["offset"], columns["scalar_values"]["offset"])
    for row, reference_row in zip(shared, scene_frames(reference, recorded["frame_table"], indices), strict=True):
        assert row[columns["time_seconds"]] == reference_row[columns["time_seconds"]]
        assert row[body_and_wheel] == reference_row[body_and_wheel]
    for filename in ("continuous_states.tsv", "observations.tsv", "contact_patches.tsv", "COMPLETE"):
        assert filecmp.cmp(reference / filename, actual / filename, shallow=False), (scratch.name, filename)
    # The default contact solver tells nothing of its own beside the patch table.
    assert not (actual / "contact_solver_patches.tsv").exists()
    metadata = read_json(actual / "metadata.json")
    assert metadata["core_count"] == settings["core_count"]
    compare_metadata(expected, metadata, project_file)
    performance = read_json(actual / "performance.json")
    reference_performance = read_json(reference / "performance.json")
    compare_integration_work(performance["integration_work"],
                             reference_performance["integration_work"],
                             settings["core_count"], numerical)
    assert performance["integrator_recipe_identifier"] == reference_performance["integrator_recipe_identifier"]
    assert performance["numerical_timings"].keys() == reference_performance["numerical_timings"].keys()
    # Nor is its contact timed.
    assert "trial_context_wheel_rail_contact_wall_seconds" not in performance["numerical_timings"]
    assert all(value >= 0 for value in performance["numerical_timings"].values())


def verify_track_without_contact(command, template, root, scratch):
    project = read_json(template)
    track = read_json(scratch / "straight/gz18.vehicle_project.json")["run"]["track"]
    track["irregularity"] = None
    for key in ("curvature_profile", "vertical_profile", "superelevation_profile"):
        track["geometry"][key]["segments"][0]["length_meters"] = 1
    grade = 0.5
    track["geometry"]["vertical_profile"]["segments"][0]["centerline_upward_grade"] = grade
    project["run"]["track"] = track
    project["model"]["initial_state"]["reference_frame"] = "track"
    body = project["model"]["initial_state"]["free_bodies"][0]
    body["position_meters"]["x"] = -0.1
    body["body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second"]["x"] = 4.4
    project["run"]["simulation"].update(duration_nanoseconds=2_000_000_000, sample_period_nanoseconds=50_000_000,
                                 frame_period_nanoseconds=3_000_000_000)
    source = scratch / "short-line.vehicle_project.json"
    write_json(source, project)
    result = scratch / "short-line"
    simulate(command, source, root, result)
    scene, rows = check_project_scene(result, project)
    assert not scene["description"]["wheel_placements"]
    drawing = scene["assets"]["track_drawing"]
    assert drawing["path_frames"][-1]["origin_meters"] == [1, 0, -grade]
    # The two recorded poses lie before the uphill segment. Gravity reverses the along-track
    # velocity, so only the intervening table samples show how far to extend its other end.
    length = math.hypot(1, grade)
    with (result / "observations.tsv").open() as observations:
        positions = [(float(row["body.position_x_meters"]) - grade * float(row["body.position_z_meters"])) / length
                     for row in csv.DictReader(observations, delimiter="\t")]
    assert len(rows) == 2 and max(positions[0], positions[-1]) < 0 and max(positions) > length
    before, after = drawing["path_extension_lengths_meters"]
    assert before >= -min(positions) - 1e-8 and after >= max(positions) - length - 1e-8


def verify_project_snapshots(command, service, root, project_file, scratch):
    saved = scratch / "saved"
    saved.mkdir()
    name = read_json(project_file)["model"]["vehicle_definition"]["vehicle_name"]
    duration = {"subject": {"settings": "simulation_settings"}, "property": "duration_seconds"}
    memory_snapshot = scratch / "memory-snapshot"
    disk_snapshot = scratch / "disk-snapshot"
    with editing_session(service, root) as request:
        draft = read_json(project_file)
        draft["model"]["vehicle_definition"]["vehicle_name"] = "unnamed model"
        write_json(scratch / "draft.vehicle_project.json", draft)
        request("new_project_from_template", directory=str(scratch), name="draft")
        refused = request("freeze_project", directory=str(memory_snapshot), accepted=False)
        assert "vehicle project name" in refused["error"]["message"] and not memory_snapshot.exists()

        request("open_vehicle_project", directory=str(project_file.parent),
                name=project_file.name.removesuffix(".vehicle_project.json"))
        request("set_property", **duration, value="0.004")
        request("save_vehicle_project_as", directory=str(saved), name=name)
        request("new_project_from_template", directory=str(saved), name=name)
        request("generate_track_irregularity", spectrum="aar5")
        report = request("check")["result"]
        assert report["passed"] and report["warnings"]
        request("freeze_project", directory=str(scratch / "warning-only"))
        request("undo")

        survey = {"identifier": "survey"}
        for channel in ("lateral", "vertical"):
            survey[channel + "_file"] = {"name": channel + ".csv", "text": "s,m\n-20,0\n0,0.00001\n20,0\n"}
            survey[channel + "_station"] = "s"
            survey[channel + "_value"] = "m"
        request("import_irregularity_columns", **survey)
        request("set_property", **duration, value="-1")
        refused = request("freeze_project", directory=str(memory_snapshot), accepted=False)
        assert all(refused["error"][key] == value for key, value in duration.items())
        assert not memory_snapshot.exists()
        before = request("undo")
        frozen = request("freeze_project", directory=str(memory_snapshot))
        assert before["can_undo"] and before["can_redo"] and before["has_unsaved_changes"]
        for field in ("revision", "can_undo", "can_redo", "has_unsaved_changes"):
            assert frozen[field] == before[field]
        filename = name + ".vehicle_project.json"
        assert frozen["result"] == {"name": name, "file": str(memory_snapshot / filename),
                                    "source_directory": None}
        assert request("get_session")["result"]["vehicle_project_file"] is None
        request("freeze_project", directory=str(memory_snapshot), accepted=False)
        # Move the snapshot away before exercising history and saving the still-pending import.
        retained = memory_snapshot.rename(scratch / "retained")
        request("redo")
        assert not request("check")["result"]["passed"]
        request("undo")
        request("save_vehicle_project_as", directory=str(saved), name=name)
        disk = request("freeze_project", directory=str(disk_snapshot))
        assert disk["result"] == {"name": name, "file": str(disk_snapshot / filename),
                                  "source_directory": str(saved)}
        def contents(directory):
            return {path.relative_to(directory): path.read_bytes()
                    for path in directory.rglob("*") if path.is_file()}

        assert contents(retained) == contents(disk_snapshot)
        assert contents(saved / "imports") == contents(retained / "imports")
        contact = read_json(retained / filename)["run"]["wheel_rail_contact"]["parameters"]
        assert contact["wheel"]["profile"] == draft["run"]["wheel_rail_contact"]["parameters"]["wheel"]["profile"]
        saved_result = scratch / "saved-result"
        simulate(command, saved / filename, root, saved_result)

    # Only the data root in the run provenance changes when the snapshot supplies its inputs.
    saved.rename(scratch / "edited-source")
    retained.rename(saved)
    frozen_result = scratch / "frozen-result"
    simulate(command, saved / filename, saved, frozen_result)
    original_metadata = read_json(saved_result / "metadata.json")
    snapshot_metadata = read_json(frozen_result / "metadata.json")
    assert original_metadata["input_paths"].pop("orvd_data_root") == str(root)
    assert snapshot_metadata["input_paths"].pop("orvd_data_root") == str(saved)
    assert snapshot_metadata == original_metadata
    for filename in ("continuous_states.tsv", "observations.tsv", "contact_patches.tsv", "COMPLETE"):
        assert filecmp.cmp(saved_result / filename, frozen_result / filename, shallow=False), filename
    assert read_json(saved_result / "performance.json")["integration_work"] == read_json(
        frozen_result / "performance.json")["integration_work"]


def main():
    root, command, service, gz18, irw, reader = map(Path, sys.argv[1:])
    with tempfile.TemporaryDirectory() as directory:
        scratch = Path(directory)
        templates = root / "apps/vehicle_modeling_web/project_templates"
        template = templates / "single_body.vehicle_project.json"
        simulate(command, template, root, scratch / "free-fall")
        check_free_fall_result(scratch / "free-fall", read_json(template))
        verify_hanging_spring(command, reader, template, root, scratch)
        verify_point_plane_contact(command, reader, template, root, scratch)
        verify_revolute_spring_damper(command, reader, template, root, scratch)
        verify_integration_methods(command, template, root, scratch)
        verify_refusals(command, template, root, scratch)
        verify_constraints(command, root, scratch)
        verify_tool_stopped_by_constraints(gz18, root, scratch)
        verify_vertical_rack(command, reader, template, root, scratch)
        verify_tyre_tolerance_and_state_columns(command, reader, template, root, scratch)
        curve = "r300_centerline_superelevation_1100m"
        for name, executable, vehicle, line, dataset, recipe in (
            ("straight", gz18, "gz18", "straight_level_2000m", "aar6_irregularity", []),
            ("curve", gz18, "gz18", curve, "aar6_irregularity", []),
            ("passive", irw, "irw", curve, "aar5_irregularity", ["irw_r300_aar5_v60_passive"]),
            ("smooth", irw, "irw", curve, None, ["irw_r300_no_irregularity_v60_passive"]),
        ):
            verify_contact_case(command, service, executable, root, scratch / name, vehicle, line, dataset, recipe)
        verify_joint_reactions(command, reader, template, scratch / "smooth/irw.vehicle_project.json", root, scratch)
        verify_prescribed_force(command, reader, template, root, scratch)
        verify_track_without_contact(command, template, root, scratch)
        verify_project_snapshots(command, service, root, scratch / "smooth/irw.vehicle_project.json", scratch)


if __name__ == "__main__":
    main()
