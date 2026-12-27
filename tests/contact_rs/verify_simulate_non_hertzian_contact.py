"""Run a saved GZ18 project on CONTACT-rs through the command's file and process interfaces.

The project states 60 km/h. The command starts the vehicle at another speed and archives the
run as a project's run, naming the solver and its contact point, keeping its settings,
adding the table of what the solver tells of each patch, and telling how long the advance
spent in the contact. With samples listed, it adds the fields of their patches, which sum to
the loads of the patch tables. With settings that record calls, it adds CONTACT-rs's solve
record: of the calls while the run advanced, or of the wheels at the listed samples.

The run has a 0.5 mm grid on the host, or the CONTACT-rs settings of a file given. With its
loads on the CUDA device, CVODE's Jacobian is still differenced on the host."""
import filecmp
import json
from pathlib import Path
import subprocess
import sys
import tempfile

SPEED = 25.0


def read_table(path):
    header, *rows = (line.split("\t") for line in path.read_text().splitlines())
    return [dict(zip(header, row)) for row in rows]


def patch_key(row):
    return row["sample_index"], row["interface_name"], row["patch_ordinal"]


def main():
    root, command, service, *given = map(Path, sys.argv[1:])
    assets = root / "vehicle_library/gz18"
    grid = given[0] if given else (
        root / "apps/non_hertzian_contact_simulation/contact_rs_settings/grid_0.5mm.json")
    with tempfile.TemporaryDirectory() as directory:
        scratch = Path(directory)
        settings = json.loads(
            (root / "apps/vehicle_modeling_web/project_templates/gz18.simulation.json").read_text())
        settings["duration_nanoseconds"] = 5_000_000
        (scratch / "settings.json").write_text(json.dumps(settings))
        with subprocess.Popen([service, "--data-root", root], stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE, text=True) as child:
            def request(command, **arguments):
                child.stdin.write(json.dumps(dict(id=1, command=command, **arguments)) + "\n")
                child.stdin.flush()
                reply = json.loads(child.stdout.readline())
                assert reply["ok"], reply

            request("open_vehicle", vehicle_definition_path=str(assets / "vehicle_definition.json"),
                    startup_state_path=str(assets / "startup_states/moving_startup_60kmh.json"),
                    contact_record_path=str(assets / "contact_record.json"),
                    track_geometry_path=str(root / "track_library/geometries/straight_level_2000m.json"),
                    simulation_settings_path=str(scratch / "settings.json"),
                    track_cross_section_path=str(root / "track_library/cross_sections/standard_gauge.json"),
                    visual_definition_path=str(assets / "visualization/visual_definition.json"))
            request("select_track_irregularity", library_identifier="aar6_irregularity")
            request("save_vehicle_project_as", directory=str(scratch), name="gz18")
            child.stdin.close()
            assert child.wait() == 0

        project = scratch / "gz18.vehicle_project.json"
        output = scratch / "result"
        run = subprocess.run([command, project, root, grid, str(SPEED), output],
                             capture_output=True, text=True)
        assert run.returncode == 0, run.stderr
        samples = settings["duration_nanoseconds"] // settings["sample_period_nanoseconds"] + 1
        assert (output / "COMPLETE").read_text() == f"{samples} samples\n"
        assert filecmp.cmp(grid, output / "contact_rs_settings.json", shallow=False)
        assert not (output / "contact_rs_problems.txt").exists()
        metadata = json.loads((output / "metadata.json").read_text())
        assert metadata["contact_strategy_identifier"] == "contact_rs"
        assert metadata["contact_observation_contract"]["contact_point_origin"].endswith(
            "reference point of the patch's force and moment")
        speeds = metadata["initial_longitudinal_velocities_meters_per_second"]
        assert speeds and all(speed == SPEED for speed in speeds.values()), speeds
        assert len(metadata["nominal_rail_offsets_meters"]) == 8

        # What CONTACT-rs tells of each patch lies row for row beside the patch table.
        table = metadata["contact_observation_contract"]["solver_patch_table"]
        rows = [line.split("\t") for line in (output / table["file"]).read_text().splitlines()]
        patches = [line.split("\t") for line in (output / "contact_patches.tsv").read_text().splitlines()]
        assert rows[0][5:] == [column["name"] for column in table["columns"]], rows[0]
        assert len(rows) == len(patches) == 1 + 8 * samples
        assert [row[:5] for row in rows] == [row[:5] for row in patches]
        column = {name: rows[0].index(name) for name in rows[0]}
        step = json.loads(grid.read_text())["longitudinal_step_meters"]
        for row in rows[1:]:
            assert float(row[column["grid_step_longitudinal_meters"]]) == step
            assert float(row[column["peak_normal_pressure_pascals"]]) > 0.0
            assert float(row[column["pressure_region_count"]]) == 1.0
            slipping, touching = (float(row[column[name]])
                                  for name in ("slip_element_count", "contact_element_count"))
            assert 0.0 <= slipping <= touching

        # The advance is timed: its contact on the integration's own context, and the columns
        # of the parallel Jacobian on its eight workers with the contact within them.
        timings = json.loads((output / "performance.json").read_text())["numerical_timings"]
        trial, columns, on_workers, contact_on_workers = (timings[name] for name in (
            "trial_context_wheel_rail_contact_wall_seconds", "parallel_jacobian_columns_wall_seconds",
            "parallel_jacobian_columns_worker_seconds", "parallel_jacobian_wheel_rail_contact_worker_seconds"))
        assert 0.0 < trial and 0.0 < contact_on_workers <= on_workers <= 8 * columns, timings
        # The Jacobian has a column for every state. With the loads on the device, the columns
        # are differenced from a baseline that is evaluated on the host before them and timed
        # apart, with the contact within it.
        work = json.loads((output / "performance.json").read_text())["integration_work"][
            "integration_statistics"]
        states = len((output / "continuous_states.tsv").read_text().splitlines()[0].split("\t")) - 3
        evaluations = work["linear_solver_right_hand_side_evaluation_count"]
        baseline, contact_in_baseline = (timings.get(name) for name in (
            "parallel_jacobian_baseline_wall_seconds",
            "parallel_jacobian_baseline_wheel_rail_contact_wall_seconds"))
        if json.loads(grid.read_text()).get("solves_loads_on_cuda", False):
            assert evaluations == work["jacobian_evaluation_count"] * (states + 1), work
            assert 0.0 < contact_in_baseline <= baseline, timings
            assert trial + columns + baseline <= timings["advance_wall_seconds"], timings
        else:
            assert evaluations == work["jacobian_evaluation_count"] * states, work
            assert baseline is None and contact_in_baseline is None, timings
            assert trial + columns <= timings["advance_wall_seconds"], timings

        # With samples listed in any order, the result also holds the fields of their patches,
        # and nothing else in it changes.
        listed = sorted({0, samples // 2, samples - 1})
        (scratch / "field_samples.txt").write_text(f"{listed[-1]} {listed[0]}\n{listed[1]} {listed[0]}\n")
        with_fields = scratch / "result_with_fields"
        run = subprocess.run([command, project, root, grid, str(SPEED), with_fields,
                              scratch / "field_samples.txt"], capture_output=True, text=True)
        assert run.returncode == 0, run.stderr
        fields = {"contact_rs_patch_field_grids.tsv", "contact_rs_patch_fields.tsv"}
        assert {path.name for path in with_fields.iterdir()} == {path.name for path in output.iterdir()} | fields
        for path in output.iterdir():
            assert path.name == "performance.json" or filecmp.cmp(path, with_fields / path.name, shallow=False), path

        # Every patch of the listed samples has its grid. Its elements are those the solver
        # counted, and what the rail lays on them sums to the patch's force and moment.
        loads = {patch_key(row): row for row in read_table(with_fields / "contact_patches.tsv")}
        told = {patch_key(row): row for row in read_table(with_fields / table["file"])}
        grids = read_table(with_fields / "contact_rs_patch_field_grids.tsv")
        assert [patch_key(row) for row in grids] == [key for key in loads if int(key[0]) in listed]
        elements = {}
        for row in read_table(with_fields / "contact_rs_patch_fields.tsv"):
            elements.setdefault(patch_key(row), []).append(row)
        assert list(elements) == [patch_key(row) for row in grids]
        tolerance = json.loads(grid.read_text())["tolerance"]
        friction = json.loads(project.read_text())["run"]["wheel_rail_contact"]["parameters"][
            "computation"]["friction"]["static_coefficient"]
        for patch in grids:
            key = patch_key(patch)
            area = float(patch["grid_step_longitudinal_meters"]) * float(patch["grid_step_lateral_meters"])
            x, y, p, tx, ty = ([float(row[name]) for row in elements[key]] for name in (
                "element_center_longitudinal_meters", "element_center_lateral_meters",
                "normal_pressure_pascals", "longitudinal_traction_on_wheel_pascals",
                "lateral_traction_on_wheel_pascals"))
            assert len(p) == float(told[key]["contact_element_count"])
            assert sum(row["state"] == "slip" for row in elements[key]) == float(told[key]["slip_element_count"])
            assert max(p) == float(told[key]["peak_normal_pressure_pascals"])
            for row, cx, cy in zip(elements[key], x, y):
                assert cx == float(patch["grid_first_center_longitudinal_meters"]) + int(
                    row["element_index_longitudinal"]) * float(patch["grid_step_longitudinal_meters"])
                assert cy == float(patch["grid_first_center_lateral_meters"]) + int(
                    row["element_index_lateral"]) * float(patch["grid_step_lateral_meters"])
            axes = [[float(patch[f"contact_frame_{axis}_axis_in_carrier_track_frame_{component}"])
                     for component in "xyz"] for axis in "xyz"]
            normal = area * sum(p)
            spin = area * sum(a * d - b * c for a, b, c, d in zip(x, y, tx, ty))
            # CONTACT takes a moment about the normal within its tolerance as none.
            if abs(spin) < 0.5e-3 * tolerance * friction * normal:
                spin = 0.0
            in_contact = {
                "force": (area * sum(tx), area * sum(ty), -normal),
                "moment": (-area * sum(b * c for b, c in zip(y, p)), area * sum(a * c for a, c in zip(x, p)), spin)}
            for name, source, column in (
                    ("force", loads, "force_on_wheel_in_carrier_track_frame_{}_newtons"),
                    ("moment", told, "moment_on_wheel_about_contact_point_in_carrier_track_frame_{}_newton_metres")):
                for component, letter in enumerate("xyz"):
                    summed = sum(in_contact[name][axis] * axes[axis][component] for axis in range(3))
                    assert abs(summed - float(source[key][column.format(letter)])) <= 1e-9 * normal, (key, name, letter)

        # Settings that record calls add the solve record to the result and change nothing else
        # in it. The entries of the record are returned: kind, where solved, wheels, work.
        def recorded(calls, reference, *samples_file):
            recording = scratch / "recording.json"
            recording.write_text(json.dumps(json.loads(grid.read_text()) | {"recorded_calls": calls}))
            into = scratch / f"result_recording_{calls}"
            run = subprocess.run([command, project, root, recording, str(SPEED), into, *samples_file],
                                 capture_output=True, text=True)
            assert run.returncode == 0, run.stderr
            assert {path.name for path in into.iterdir()} == (
                {path.name for path in reference.iterdir()} | {"contact_rs_problems.txt"})
            for path in reference.iterdir():
                assert path.name in ("performance.json", "contact_rs_settings.json") or filecmp.cmp(
                    path, into / path.name, shallow=False), path
            lines = [line.split() for line in (into / "contact_rs_problems.txt").read_text().splitlines()]
            names = next(words[1:] for words in lines if words[0] == "work")
            return [(words[1], words[2], int(words[3]), dict(zip(names, map(int, words[4:]))))
                    for words in lines if words[0] == "call"]

        # While the run advances, every solve call is recorded with its work: the loads, all
        # wheels of a call together where the device solves them, and wheel by wheel on the host
        # the finite differences of the Jacobian.
        entries = recorded("advance", output)
        on_device = json.loads(grid.read_text()).get("solves_loads_on_cuda", False)
        assert {kind for kind, *_ in entries} == {"loads", "differences"}
        for kind, where, wheels, _ in entries:
            if kind == "loads" and on_device:
                assert where == "device" and 1 <= wheels <= 8, (where, wheels)
            else:
                assert (where, wheels) == ("host", 1), (kind, where, wheels)
        # Among the calls for finite differences, some use normal solutions again and solve
        # the tangential problems alone, and some solve normal problems too.
        differences = [work for kind, _, _, work in entries if kind == "differences"]
        reused = [work for work in differences if work["normal_hits"] and not work["normal_solves"]]
        assert reused and all(work["tangential_solves"] for work in reused)
        assert any(work["normal_solves"] for work in differences)

        # With the field samples recorded, the record holds the inputs of every wheel at the
        # listed samples, sample after sample, and no work.
        entries = recorded("field_samples", with_fields, scratch / "field_samples.txt")
        assert [entry[:3] for entry in entries] == [
            (f"fields:{sample}:{interface}", "inputs", 1) for sample in listed for interface in range(8)]
        assert not any(any(work.values()) for *_, work in entries)

        # A parallelogram pinned to the world comes to a singular position about 3 ms
        # into the run. Only the listed samples reached before the stop can be replayed.
        stopped = json.loads(project.read_text())
        library = root / "mechanism_library/spring_four_bar/spring_four_bar.vehicle_project.json"
        bars = json.loads(library.read_text())["model"]
        linkage = bars["vehicle_definition"]
        ends = {frame["name"]: frame["position_in_body_frame_meters"] for frame in linkage["fixed_frames"]}
        ends["rocker_end"]["x"] = ends["crank_end"]["x"]
        ends["coupler_end"]["x"] = ends["rocker_pivot"]["x"]
        linkage["point_to_point_linear_spring_dampers"] = []
        for joint in bars["initial_state"]["revolute_joints"]:
            sign = -1 if joint["joint_name"] == "coupler_bearing" else 1
            joint.update(position_radians=sign * 0.04, angular_rate_radians_per_second=-sign * 12)
        stopped["model"]["subsystems"].append({"name": "linkage", "model": bars})
        short_project = scratch / "short.vehicle_project.json"
        short_project.write_text(json.dumps(stopped))
        for keep in ([0, 1], []):
            into = scratch / f"short_{len(keep)}"
            selection = scratch / "field_samples.txt"
            selection.write_text(" ".join(map(str, [*keep, samples - 1])))
            run = subprocess.run([command, short_project, root, scratch / "recording.json",
                                  str(SPEED), into, selection], capture_output=True, text=True)
            assert run.returncode == 0, run.stderr
            info = json.loads((into / "metadata.json").read_text())
            count, period = info["sample_count"], settings["sample_period_nanoseconds"]
            assert 2 <= count < samples and info["terminal_time_nanoseconds"] == (count - 1) * period
            stop = info["stopped_by_constraints"]
            assert "singular position" in stop["reason"] and "coupler_pin" in stop["reason"]
            assert (count - 1) * period * 1e-9 <= stop["accepted_time_seconds"] < count * period * 1e-9
            assert (into / "COMPLETE").read_text() == f"{count} samples\n"
            assert len(read_table(into / "continuous_states.tsv")) == count
            grids = read_table(into / "contact_rs_patch_field_grids.tsv")
            assert {int(row["sample_index"]) for row in grids} == set(keep)
            lines = (into / "contact_rs_problems.txt").read_text().splitlines()
            assert any(line.startswith("wheel ") for line in lines)
            assert [line.split()[1] for line in lines if line.startswith("call ")] == [
                f"fields:{sample}:{wheel}" for sample in keep for wheel in range(8)]

        # Recording the field samples without a list of them is refused.
        refused = subprocess.run([command, project, root, scratch / "recording.json", str(SPEED),
                                  scratch / "refused"], capture_output=True, text=True)
        assert refused.returncode == 1 and "none is listed" in refused.stderr, refused
        assert not list(scratch.glob("refused*"))

        # A sample the run does not have is refused, and nothing is left behind.
        (scratch / "field_samples.txt").write_text(str(samples))
        refused = subprocess.run([command, project, root, grid, str(SPEED), scratch / "refused",
                                  scratch / "field_samples.txt"], capture_output=True, text=True)
        assert refused.returncode == 1 and f"none is {samples}" in refused.stderr, refused
        assert not list(scratch.glob("refused*"))

        # A project that names no track is refused, and nothing is left behind.
        refused = subprocess.run([command, root / "apps/vehicle_modeling_web/project_templates"
                                  / "single_body.vehicle_project.json", root, grid, str(SPEED),
                                  scratch / "refused"], capture_output=True, text=True)
        assert refused.returncode == 1 and "no track" in refused.stderr, refused
        assert not list(scratch.glob("refused*"))


if __name__ == "__main__":
    main()
