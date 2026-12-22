"""Run a saved GZ18 project on CONTACT-rs through the command's file and process interfaces.

The project states 60 km/h. The command starts the vehicle at another speed and archives the
run as a project's run, naming the solver and its contact point, keeping its settings and
adding the table of what the solver tells of each patch."""
import filecmp
import json
from pathlib import Path
import subprocess
import sys
import tempfile

SPEED = 25.0


def main():
    root, command, service = map(Path, sys.argv[1:])
    assets = root / "vehicle_library/gz18"
    grid = root / "apps/non_hertzian_contact_simulation/contact_rs_settings/grid_0.5mm.json"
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

        output = scratch / "result"
        run = subprocess.run([command, scratch / "gz18.vehicle_project.json", root, grid, str(SPEED), output],
                             capture_output=True, text=True)
        assert run.returncode == 0, run.stderr
        samples = settings["duration_nanoseconds"] // settings["sample_period_nanoseconds"] + 1
        assert (output / "COMPLETE").read_text() == f"{samples} samples\n"
        assert filecmp.cmp(grid, output / "contact_rs_settings.json", shallow=False)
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

        # A project that names no track is refused, and nothing is left behind.
        refused = subprocess.run([command, root / "apps/vehicle_modeling_web/project_templates"
                                  / "single_body.vehicle_project.json", root, grid, str(SPEED),
                                  scratch / "refused"], capture_output=True, text=True)
        assert refused.returncode == 1 and "no track" in refused.stderr, refused
        assert not list(scratch.glob("refused*"))


if __name__ == "__main__":
    main()
