"""Run saved projects through the installed command's public file and process interfaces."""
import csv
from contextlib import contextmanager
import filecmp
import json
from pathlib import Path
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
    gravity = project["gravitational_acceleration_meters_per_second_squared"]
    start_z = project["initial_state"]["free_bodies"][0]["position_meters"]["z"]
    assert not (result / "contact_patches.tsv").exists()
    metadata = read_json(result / "metadata.json")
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


def check_event(output):
    return {"phase": "check", "working_directories": [
        str(output) + ".partial", str(output) + ".failure_result.json.partial"]}


def verify_integration_methods(command, template, root, scratch):
    for method in ("cvode_bdf2", "cvode_bdf5", "radau5", "newmark", "zhai"):
        project = read_json(template)
        settings = project["simulation"]
        fixed_step = method in ("newmark", "zhai")
        if fixed_step:
            configuration = root / "tools/dynamics_qualification/integration_configurations"
            integration = read_json(configuration / (method + "_explicit_trial.json"))
            del integration["schema_version"]
            settings["integration"] = integration
        else:
            integration = settings["integration"]
            integration["method"] = method
        settings["duration_nanoseconds"] = 10_000_000
        settings["sample_period_nanoseconds"] = 500_000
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
        assert (result / "COMPLETE").read_text() == "21 samples\n"
        numerical = read_json(result / "metadata.json")["numerical_execution_contract"]
        performance = read_json(result / "performance.json")
        assert numerical["integrator_recipe_identifier"] == performance["integrator_recipe_identifier"] == method
        assert all(numerical[key] == value for key, value in integration.items() if key != "method")
        work = performance["integration_work"]["integration_statistics"]
        assert work["successful_internal_step_count"] > 0
        if fixed_step:
            assert work["successful_internal_step_count"] == steps
            assert numerical["step_size_seconds"] == integration["step_size_nanoseconds"] * 1e-9
            assert times[1] == numerical["step_size_seconds"]
        elif method.startswith("cvode_bdf"):
            assert numerical["maximum_bdf_order"] == int(method[-1])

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
            recorded = archive["configuration"]
            assert recorded["sample_period_nanoseconds"] == settings["sample_period_nanoseconds"]
            assert recorded["numerical_execution_contract"]["integrator_recipe_identifier"] == method
            assert recorded["numerical_execution_contract"][budget] == 1


def verify_refusals(command, template, root, scratch):
    broken = scratch / "draft.vehicle_project.json"
    for reason, location in (("terminal time must be positive", "simulation_settings.duration_seconds"),
                             ("mass", "rigid_body 'body'"),
                             ("unit quaternion", "rigid_body 'body'.initial_state.rotation_reference_from_body")):
        draft = read_json(template)
        if reason == "mass":
            draft["vehicle_definition"]["rigid_bodies"][0]["mass_kilograms"] = 0
        elif reason == "unit quaternion":
            draft["initial_state"]["free_bodies"][0]["rotation_reference_from_body"]["w"] = 2
        else:
            draft["simulation"]["duration_nanoseconds"] = -1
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
    for suffix in ("", ".failure_result.json", ".partial"):
        destination = scratch / "occupied"
        occupied = destination.with_suffix(suffix)
        occupied.touch()
        failure = subprocess.run([command, absent_project, "--data-root", root, "--output", destination],
                                 capture_output=True, text=True)
        assert failure.returncode == 1 and "already exists" in failure.stderr and progress(failure) == [
            {"phase": "failed", "failure_record": None, "reason": failure.stderr.strip()}]
        assert occupied.is_file()
        occupied.unlink()


def compare_metadata(expected, actual, project_file):
    for key in ("completed", "sample_count", "terminal_time_nanoseconds", "sample_period_nanoseconds",
                "vehicle_name", "mechanical_definition_identifier", "load_condition_identifier",
                "wheel_profile_identifier", "rail_profile_identifier", "contact_strategy_identifier",
                "track_irregularity_identifier", "vehicle_layout_reference_track_station_meters",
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


def verify_contact_case(command, service, reference_cli, root, scratch, vehicle, geometry, dataset, recipe):
    scratch.mkdir()
    assets = root / "vehicle_library" / vehicle
    line = root / "track_library" / "geometries" / (geometry + ".json")
    definition = assets / "vehicle_definition.json"
    startup = assets / "startup_states/moving_startup_60kmh.json"
    reference = scratch / "qualification"
    subprocess.run([reference_cli, *recipe, definition, startup, line, root, dataset or "none",
                    reference, "1000000000", "500000"], check=True)
    expected = read_json(reference / "metadata.json")
    # Give the project the method actually used by the independent reference run.
    settings = read_json(root / "tools/vehicle_modeling_service/project_templates" / (vehicle + ".simulation.json"))
    numerical = expected["numerical_execution_contract"]
    for key in settings["integration"]:
        settings["integration"][key] = numerical["integrator_recipe_identifier" if key == "method" else key]
    settings["duration_nanoseconds"] = expected["terminal_time_nanoseconds"]
    settings["sample_period_nanoseconds"] = expected["sample_period_nanoseconds"]
    settings_file = scratch / "settings.json"
    write_json(settings_file, settings)
    requests = [dict(command="open_vehicle", vehicle_definition_path=str(definition),
                     startup_state_path=str(startup), contact_record_path=str(assets / "contact_record.json"),
                     track_geometry_path=str(line), simulation_settings_path=str(settings_file),
                     track_cross_section_path=str(root / "track_library/cross_sections/standard_gauge.json"),
                     visual_definition_path=None)]
    if dataset:
        requests.append(dict(command="select_track_irregularity", library_identifier=dataset))
    requests.append(dict(command="save_vehicle_project_as", directory=str(scratch), name=vehicle))
    with editing_session(service, root) as request:
        for arguments in requests:
            request(**arguments)

    project_file = scratch / (vehicle + ".vehicle_project.json")
    project = read_json(project_file)
    # Save As names the vehicle and definition after its file. Compare the original asset identities too.
    identity = read_json(definition)
    for key in ("vehicle_name", "mechanical_definition_identifier"):
        project["vehicle_definition"][key] = identity[key]
    write_json(project_file, project)
    actual = scratch / "project-result"
    simulate(command, project_file, root, actual)
    for filename in ("continuous_states.tsv", "observations.tsv", "contact_patches.tsv", "COMPLETE"):
        assert filecmp.cmp(reference / filename, actual / filename, shallow=False), (scratch.name, filename)
    compare_metadata(expected, read_json(actual / "metadata.json"), project_file)
    performance = read_json(actual / "performance.json")
    reference_performance = read_json(reference / "performance.json")
    assert performance["integration_work"] == reference_performance["integration_work"]
    assert performance["integrator_recipe_identifier"] == reference_performance["integrator_recipe_identifier"]
    assert performance["numerical_timings"].keys() == reference_performance["numerical_timings"].keys()
    assert all(value >= 0 for value in performance["numerical_timings"].values())


def verify_project_snapshots(command, service, root, project_file, scratch):
    saved = scratch / "saved"
    saved.mkdir()
    name = read_json(project_file)["vehicle_definition"]["vehicle_name"]
    duration = {"subject": {"settings": "simulation_settings"}, "property": "duration_seconds"}
    memory_snapshot = scratch / "memory-snapshot"
    disk_snapshot = scratch / "disk-snapshot"
    with editing_session(service, root) as request:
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
        originals = {path.relative_to(saved): path.read_bytes() for path in saved.rglob("*") if path.is_file()}
        for directory in (retained, disk_snapshot):
            assert originals == {path.relative_to(directory): path.read_bytes()
                                 for path in directory.rglob("*") if path.is_file()}
        saved_result = scratch / "saved-result"
        simulate(command, saved / filename, root, saved_result)
        manifest = Path(read_json(saved / filename)["track"]["irregularity"]["manifest_path"])
        series = manifest.parent / "series" / (read_json(saved / manifest)["lateral_series_identifier"] + ".json")
        data = read_json(saved / series)
        data["displacement_meters"][1] *= 2
        write_json(saved / series, data)
        changed = scratch / "changed-source"
        request("freeze_project", directory=str(changed))
        assert read_json(changed / series) == data and (disk_snapshot / series).read_bytes() == originals[series]
        (saved / manifest).unlink()
        request("freeze_project", directory=str(scratch / "missing-source"), accepted=False)

    # Run the frozen directory at the same absolute input location so provenance also compares byte for byte.
    saved.rename(scratch / "edited-source")
    retained.rename(saved)
    frozen_result = scratch / "frozen-result"
    simulate(command, saved / filename, root, frozen_result)
    for filename in ("continuous_states.tsv", "observations.tsv", "contact_patches.tsv", "metadata.json", "COMPLETE"):
        assert filecmp.cmp(saved_result / filename, frozen_result / filename, shallow=False), filename
    assert read_json(saved_result / "performance.json")["integration_work"] == read_json(
        frozen_result / "performance.json")["integration_work"]


def main():
    root, command, service, gz18, irw = map(Path, sys.argv[1:])
    with tempfile.TemporaryDirectory() as directory:
        scratch = Path(directory)
        templates = root / "tools/vehicle_modeling_service/project_templates"
        template = templates / "single_body.vehicle_project.json"
        simulate(command, template, root, scratch / "free-fall")
        check_free_fall_result(scratch / "free-fall", read_json(template))
        verify_integration_methods(command, template, root, scratch)
        verify_refusals(command, template, root, scratch)
        curve = "r300_centerline_superelevation_1100m"
        for name, executable, vehicle, line, dataset, recipe in (
            ("straight", gz18, "gz18", "straight_level_2000m", "aar6_irregularity", []),
            ("curve", gz18, "gz18", curve, "aar6_irregularity", []),
            ("passive", irw, "irw", curve, "aar5_irregularity", ["irw_r300_aar5_v60_passive"]),
            ("smooth", irw, "irw", curve, None, ["irw_r300_no_irregularity_v60_passive"]),
        ):
            verify_contact_case(command, service, executable, root, scratch / name, vehicle, line, dataset, recipe)
        verify_project_snapshots(command, service, root, scratch / "smooth/irw.vehicle_project.json", scratch)


if __name__ == "__main__":
    main()
