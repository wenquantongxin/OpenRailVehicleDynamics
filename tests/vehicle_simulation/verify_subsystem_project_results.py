"""Run referenced models through the editing service, simulator and result reader."""
from contextlib import contextmanager
import filecmp
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from verify_simulate_vehicle_project import editing_session, read_json, simulate, write_json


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


def three_car(root):
    document = read_json(root / "vehicle_library/gz18/consists/three_car.json")
    document["run"] = read_json(root / "tests/vehicle_project/subsystems/rail_run.json")
    for instance in document["model"]["subsystems"]:
        instance["definition"] = {"data_file": "vehicle_library/gz18/subsystem.json"}
    return document


def verify_three_car(root, command, service, benchmark, reader, scratch, duration=1_000_000_000):
    vehicle = root / "vehicle_library/gz18"
    line = "track_library/geometries/straight_level_2000m.json"
    reference = scratch / "benchmark"
    subprocess.run([benchmark, vehicle / "vehicle_definition.json", vehicle / "startup_states/moving_startup_60kmh.json",
                    root / line, root, "aar6_irregularity", reference, str(duration), "500000",
                    "--consist", vehicle / "consists/three_car.json"], check=True)
    expected = read_json(reference / "metadata.json")
    document = three_car(root)
    run = document["run"]
    run["track"]["geometry"] = {"data_file": line}
    run["track"]["irregularity"] = {"library_identifier": "aar6_irregularity"}
    run["simulation"]["duration_nanoseconds"] = duration
    numerical = expected["numerical_execution_contract"]
    for key in run["simulation"]["integration"]:
        run["simulation"]["integration"][key] = numerical["integrator_recipe_identifier" if key == "method" else key]
    write_json(scratch / "train.vehicle_project.json", document)
    snapshot = scratch / "train-snapshot"
    with editing_session(service, root) as request:
        request("open_vehicle_project", directory=str(scratch), name="train")
        assert request("check")["result"]["passed"]
        frozen = Path(request("freeze_project", directory=str(snapshot))["result"]["file"])
    result = scratch / "train-result"
    simulate(command, frozen, snapshot, result)
    tables = {path.name for path in reference.glob("*.tsv")}
    assert tables == {"continuous_states.tsv", "observations.tsv", "contact_patches.tsv",
                      "point_to_point_hysteretic_springs.tsv"} == {path.name for path in result.glob("*.tsv")}
    for name in sorted(tables | {"COMPLETE"}):
        assert filecmp.cmp(reference / name, result / name, shallow=False), name
    assert read_json(result / "performance.json")["integration_work"] == read_json(reference / "performance.json")["integration_work"]
    actual = read_json(result / "metadata.json")
    for key in ("completed", "sample_count", "terminal_time_nanoseconds", "sample_period_nanoseconds",
                "load_condition_identifier", "wheel_profile_identifier", "rail_profile_identifier",
                "contact_strategy_identifier", "track_irregularity_identifier",
                "initial_longitudinal_velocities_meters_per_second", "assembled_state_and_force_layout",
                "continuous_state_observation_contract", "contact_observation_contract",
                "base_track_definition_interval_meters", "boundary_use", "longest_zero_contact_run_samples"):
        assert actual[key] == expected[key], key
    assert actual["physical_observation_contract"] == {
        k: v for k, v in expected["physical_observation_contract"].items() if k != "schema_identifier"}
    assert all(numerical[k] == v for k, v in actual["numerical_execution_contract"].items())
    assert actual["input_paths"]["vehicle_project"] == str(frozen)
    assert actual["input_paths"]["orvd_data_root"] == str(snapshot)
    for key in ("vehicle_name", "mechanical_definition_identifier"):
        assert actual[key] == document["model"]["vehicle_definition"][key]
    with result_reader(reader, result) as query:
        channels = query("list_channels", table="point_to_point_hysteretic_springs.tsv")["channels"]
        assert {c["object"] for c in channels} == {"coupler_12", "coupler_23"}
        scene = query("read_scene")
        bodies = {body["name"] for body in scene["description"]["bodies"]}
        wheels = scene["description"]["wheel_placements"]
        assert len(bodies) == 51 and len(wheels) == 24
        visual = scene["assets"]["visual_definition"]
        assert {p["body_name"] for p in visual["parts"]} <= bodies
        assert {p["name"].split(".")[0] for p in visual["parts"]} == {"car_1", "car_2", "car_3"}
        (section,) = visual["wheel_sections"]
        assert set(section["interfaces"]) == {w["interface_name"] for w in wheels}
        assert len(scene["assets"]["track_drawing"]["swept_sections"]) == 2


def verify_root_contact_settings(root, command, service, reader, scratch):
    project = three_car(root)
    # The two longitudinal profile-origin modes place contacts differently on a curve.
    for instance in project["model"]["subsystems"]:
        for body in instance["initial_values"]["free_bodies"]:
            body["position_meters"]["x"] += 250
    project["run"]["simulation"]["duration_nanoseconds"] = 20_000_000
    write_json(scratch / "curve.vehicle_project.json", project)
    radius, origin = "nominal_rolling_radius_meters", "profile_origin_mode"
    datum = "rail_profile_reference_vertical_offset_meters"
    child_contact = (root / "vehicle_library/gz18/contact_record.json").read_bytes()
    delta = 0.00005
    startup = read_json(root / "vehicle_library/gz18/startup_states/moving_startup_60kmh.json")
    edits = [("wheel", radius, 0.42, 0.4201),
             ("initial_conditions", datum, startup[datum], startup[datum] + delta),
             ("contact_computation", origin, "profile_coordinate", "track_station")]
    with editing_session(service, root) as request:
        def value(settings, name):
            panel = request("get_properties", subject={"settings": settings})["result"]["properties"]
            return next(prop["value"] for prop in panel if prop["name"] == name)

        request("open_vehicle_project", directory=str(scratch), name="curve")
        assert request("check")["result"]["passed"]
        original_rails = request("get_preview")["result"]["preview"]["swept_sections"]
        for settings, name, before, after in edits:
            assert value(settings, name) == before
            request("set_property", subject={"settings": settings}, property=name, value=after)
            assert value(settings, name) == after
        snapshot = scratch / "edited-contact"
        edited = Path(request("freeze_project", directory=str(snapshot))["result"]["file"])
        for settings, name, before, _ in reversed(edits):
            request("undo")
            assert value(settings, name) == before
            if name == origin:
                comparison = Path(request("freeze_project", directory=str(scratch / "other-origin"))["result"]["file"])

    frozen = read_json(edited)
    assert frozen["model"]["contact_declaration"] is None
    contact = frozen["run"]["contact"]
    assert contact["parameters"]["wheel"][radius] == 0.4201
    assert contact["parameters"]["computation"][origin] == "track_station"
    assert contact["rail_profile_vertical_datum"]["offset_meters"] == startup[datum] + delta
    assert contact["rail_profile_vertical_datum"]["rail_profile_identifier"] == startup["wheel_rail_binding"]["rail_profile_identifier"]
    (shared_contact,) = (snapshot / "resources").glob("*-contact_record.json")
    assert shared_contact.read_bytes() == child_contact
    result = scratch / "edited-contact-result"
    simulate(command, edited, snapshot, result)
    with result_reader(reader, result) as query:
        scene = query("read_scene")
        wheels = scene["description"]["wheel_placements"]
        assert len(wheels) == 24 and all(w[radius] == 0.4201 for w in wheels)
        rails = scene["assets"]["track_drawing"]["swept_sections"]
        assert len(rails) == len(original_rails) == 2
        for old_rail, new_rail in zip(original_rails, rails, strict=True):
            for (old_y, old_z), (new_y, new_z) in zip(old_rail, new_rail, strict=True):
                assert old_y == new_y and math.isclose(new_z - old_z, delta, abs_tol=1e-14)
    other = scratch / "other-origin-result"
    simulate(command, comparison, comparison.parent, other)
    assert not filecmp.cmp(result / "contact_patches.tsv", other / "contact_patches.tsv", shallow=False)


def verify_mixed_snapshot(root, command, service, reader, scratch):
    data, source, saved = [scratch / name for name in ("data", "sources", "saved")]
    source.mkdir()
    saved.mkdir()
    shutil.copytree(root / "vehicle_library/gz18", data / "vehicle_library/gz18",
                    ignore=shutil.ignore_patterns("reference_models"))
    shutil.copytree(root / "track_library", data / "track_library")
    cube = root / "tools/vehicle_modeling_service/project_templates/single_body.vehicle_project.json"
    shutil.copyfile(cube, source / "cube.json")
    # Preview and run assembly report the same declaration when a child needs a track.
    missing_track = read_json(cube)
    child = read_json(cube)
    child["model"]["initial_state"]["reference_frame"] = "track"
    write_json(source / "track-body.json", child)
    missing_track["model"]["subsystems"] = [
        {"name": "child", "definition": {"file": "track-body.json"}, "initial_values": {}}]
    write_json(source / "no-line.vehicle_project.json", missing_track)
    with editing_session(service, data) as request:
        request("open_vehicle_project", directory=str(source), name="no-line")
        refusal, = request("check")["result"]["refusals"]
        assert refusal["subject"]["element"]["name"] == "child/body"
        assert refusal["property"] == "initial_state.reference_frame"

    document = three_car(root)
    model = document["model"]
    model["vehicle_definition"]["point_to_point_hysteretic_springs"].clear()
    train = model["subsystems"][0]
    def instance(name, file):
        return dict(name=name, definition={"file": file}, initial_values={})
    boxes = [instance(name, "cube.json") for name in ("near", "far")]
    write_json(source / "pair.json", {"model": {**model, "subsystems": boxes}, "run": None})
    pair = instance("pair", "pair.json")
    model["subsystems"] = [train, pair]
    run = document["run"]
    run["track"]["geometry"] = {"data_file": "track_library/geometries/straight_level_2000m.json"}
    run["simulation"]["sample_period_nanoseconds"] = 10_000_000
    project_file = source / "mixed.vehicle_project.json"
    write_json(project_file, document)
    snapshot = scratch / "snapshot"
    with editing_session(service, data) as request:
        def open_project(directory, name):
            request("open_vehicle_project", directory=str(directory), name=name)
            assert request("check")["result"]["passed"]
            return request("get_preview")["result"]["preview"]["grid_frame"]
        normal_grid = open_project(source, "mixed")
        simulate(command, project_file, data, scratch / "near-result")
        run["simulation"]["duration_nanoseconds"] = 500_000_000
        pair["initial_values"] = {"free_bodies": [{"target": "far/body", "position_meters": {"x": 1_000_000}}]}
        write_json(project_file, document)
        assert open_project(source, "mixed") == normal_grid
        contact_record = read_json(data / "vehicle_library/gz18/contact_record.json")
        profile = data / contact_record["wheel"]["profile"]["profile_path"]
        profile.rename(scratch / profile.name)
        assert not profile.exists()
        request("save_vehicle_project_as", directory=str(saved), name="retained")
        assert open_project(saved, "retained") == normal_grid
        duration = dict(subject={"settings": "simulation_settings"}, property="duration_seconds")
        request("set_property", **duration, value="0.75")
        request("undo")
        request("save_vehicle_project")
        assert open_project(saved, "retained") == normal_grid
        request("set_property", **duration, value="1")
        survey = {"identifier": "survey"}
        for axis in ("lateral", "vertical"):
            survey[axis + "_file"] = dict(name=axis + ".csv", text="s,m\n-20,0\n0,0\n20,0\n")
            survey[axis + "_station"], survey[axis + "_value"] = "s", "m"
        request("import_irregularity_columns", **survey)
        name = Path(request("freeze_project", directory=str(snapshot))["result"]["file"]).name
    assert read_json(saved / "retained.vehicle_project.json")["run"]["simulation"]["duration_nanoseconds"] == 500_000_000
    before_move = scratch / "before-move"
    simulate(command, snapshot / name, snapshot, before_move)
    for directory in (source, saved, data):
        directory.rename(directory.with_suffix(".moved"))
    moved = snapshot.rename(scratch / "relocated")
    definitions = list((moved / "definitions").glob("*.json"))
    assert len(definitions) == 3 and all(read_json(path)["run"] is None for path in definitions)
    resources = [p for p in (moved / "resources").iterdir() if p.is_file()]
    for basename in ("vehicle_definition.json", "contact_record.json", "moving_startup_60kmh.json"):
        assert sum(p.name.endswith(basename) for p in resources) == 1, basename
    result = scratch / "mixed-result"
    simulate(command, moved / name, moved, result)
    outputs = [*before_move.glob("*.tsv"), before_move / "COMPLETE", *(
        path for path in (before_move / "scene_record").rglob("*") if path.is_file())]
    for path in outputs:
        assert filecmp.cmp(path, result / path.relative_to(before_move), shallow=False), path.name
    provenance = read_json(result / "metadata.json")["input_paths"]
    assert provenance["vehicle_project"] == str(moved / name) and provenance["orvd_data_root"] == str(moved)
    with result_reader(reader, result) as query:
        assert query("open_result")["has_scene"]
        observation = "observations.tsv"
        channels = query("list_channels", table=observation)["channels"]
        columns = [c["column_name"] for c in channels]
        indices = [columns.index(n) for n in ("car_1.front_leading_wheelset.lateral_meters", "pair.far.body.position_z_meters")]
        assert [(channels[i]["unit"], channels[i]["reference_frame"]) for i in indices] == [("m", "track_T"), ("m", "world")]
        curves = query("read_curves", table=observation, channel_indices=indices, start_nanoseconds=0,
                       end_nanoseconds=1_000_000_000, pixel_width=200)["curves"]
        lateral, height = [curve["segments"][0] for curve in curves]
        assert [p[0] for p in lateral] == [p[0] for p in height] == list(range(0, 1_000_000_001, 10_000_000))
        assert math.isclose(height[-1][1] - height[0][1], 4.905, abs_tol=2e-6)
        scene = query("read_scene")
        slot = [b["name"] for b in scene["description"]["bodies"]].index("pair.far.body")
        frame, = query("read_scene_frames", start_nanoseconds=1_000_000_000, end_nanoseconds=1_000_000_000)["frames"]
        assert frame["bodies"][slot]["position_meters"] == [1_000_000, 0, height[-1][1]]
        extension = scene["assets"]["track_drawing"]["path_extension_lengths_meters"]
    with result_reader(reader, scratch / "near-result") as query:
        assert extension == query("read_scene")["assets"]["track_drawing"]["path_extension_lengths_meters"]


if __name__ == "__main__":
    root, command, service, benchmark, reader = map(Path, sys.argv[1:])
    with tempfile.TemporaryDirectory() as directory:
        scratch = Path(directory)
        verify_three_car(root, command, service, benchmark, reader, scratch)
        verify_root_contact_settings(root, command, service, reader, scratch)
        verify_mixed_snapshot(root, command, service, reader, scratch)
