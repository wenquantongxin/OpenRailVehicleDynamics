"""Import independent station grids, save portable datasets, and locate unavailable inputs."""
import json
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory

sys.dont_write_bytecode = True
from verify_vehicle_modeling_service import Service


def exercise(service, root, folder):
    library = root / "track_library" / "irregularities"
    vehicle = root / "vehicle_library" / "gz18"
    service.accepted("open_vehicle", simulation_settings_path=str(root / "apps/vehicle_modeling_web/project_templates/gz18.simulation.json"),
                  track_geometry_path=str(root / "track_library/geometries/straight_level_2000m.json"),
                     track_cross_section_path=str(root / "track_library/cross_sections/standard_gauge.json"),
                     vehicle_definition_path=str(vehicle / "vehicle_definition.json"), contact_record_path=str(vehicle / "contact_record.json"),
                     startup_state_path=str(vehicle / "startup_states/moving_startup_60kmh.json"), visual_definition_path=None)

    def plot(page, limits=None):
        return service.accepted("get_plot", subject={"settings": page}, range=limits, samples=7)["result"]["plot"]

    def save_at(directory, name):
        location = dict(directory=str(directory), name=name)
        service.accepted("save_vehicle_project_as", **location)
        service.accepted("open_vehicle_project", **location)
        document = json.loads((directory / (name + ".vehicle_project.json")).read_text())
        return document["run"]["track"]["irregularity"]

    def check_failure(settings, fragment):
        error, = service.accepted("check")["result"]["refusals"]
        assert error["subject"] == {"settings": settings} and fragment in error["message"], error
        return error["message"]

    def upload(path):
        return dict(name=path.name, text=path.read_text())

    asset = library / "erri_low_irregularity.json"
    service.accepted("select_track_irregularity", library_identifier=asset.stem)
    assert save_at(folder, "from_library") == {"library_identifier": asset.stem}
    original = plot("alignment")
    manifest = json.loads(asset.read_text())
    uploads = [upload(library / "series" / (value + ".json")) for key, value in manifest.items() if key.endswith("_series_identifier")]
    error = service.refused("import_irregularity_manifest", manifest=upload(asset), series=uploads[1:])
    assert "missing series file" in error["message"]
    bad_manifest = {key: value for key, value in manifest.items() if key != "vertical_series_identifier"}
    error = service.refused("import_irregularity_manifest", manifest=dict(name=asset.name, text=json.dumps(bad_manifest)), series=uploads)
    assert all(part in error["message"] for part in ("vertical:", "missing required key", "$.vertical_series_identifier"))
    service.accepted("import_irregularity_manifest", manifest=upload(asset), series=uploads)
    assert plot("alignment") == original
    imported = folder / save_at(folder, "from_manifest")["manifest_path"]
    assert json.loads(imported.read_text()) == manifest
    for series in uploads:
        assert json.loads((imported.parent / "series" / series["name"]).read_text()) == json.loads(series["text"])

    data = dict(identifier="survey", lateral_file=dict(name="a.csv", text='"s,lat",offset\r\n0,-0.01\r\n1,0.02\r\n4,0\r\n'),
                lateral_station="s,lat", lateral_value="offset",
                vertical_file=dict(name="b.tsv", text="s\tz\n-2\t-0.04\n0\t0.003\n3\t0.01\n"), vertical_station="s", vertical_value="z",
                gauge_file=dict(name="g.csv", text="s,n\n1,0.005\n3,0.007\n"), gauge_station="s", gauge_value="n",
                roll_file=dict(name="r.csv", text="s,a\n-1,0.001\n2,-0.003\n"), roll_station="s", roll_value="a")
    error = service.refused("import_irregularity_columns", **{**data, "identifier": "survey 1"})
    assert "track_irregularity_identifier" in error["message"], error
    missing = {key: val for key, val in data.items() if not key.startswith("vertical_")}
    assert "vertical channel mapping is required" in service.refused("import_irregularity_columns", **missing)["message"]
    assert "absent" in service.refused("import_irregularity_columns", **{**data, "lateral_station": "absent"})["message"]
    bad_row = dict(name="b.csv", text='\r\n"station",value,"two\r\nlines"\r\n0,0,ok\r\n\r\n1,bad,ok\r\n')
    error = service.refused("import_irregularity_columns", **{**data, "vertical_file": bad_row,
                             "vertical_station": "station", "vertical_value": "value"})
    assert "vertical:" in error["message"] and "row 6" in error["message"], error
    service.accepted("import_irregularity_columns", **data)
    drawn = plot("track_cross_section", [0, 4])
    nominal, effective = drawn["curves"]
    assert dict(effective["points"])[1] == nominal["points"][0][1] - 0.005
    target = folder / "portable"
    target.mkdir()
    first = folder / save_at(folder, "survey")["manifest_path"]
    second = target / save_at(target, "moved")["manifest_path"]
    shutil.rmtree(first.parent)
    location = dict(directory=str(target), name="moved")
    service.accepted("open_vehicle_project", **location)
    assert service.accepted("check")["result"]["passed"] and plot("track_cross_section", [0, 4]) == drawn
    expected = {"lateral": ([0, 1, 4], [-0.01, 0.02, 0]), "vertical": ([-2, 0, 3], [-0.04, 0.003, 0.01]),
                "gauge": ([1, 3], [0.005, 0.007]), "roll": ([-1, 2], [0.001, -0.003])}
    for channel, (stations, values) in expected.items():
        series = json.loads((second.parent / "series" / f"survey_{channel}.json").read_text())
        assert series["track_station_meters"] == stations
        assert series["angle_radians" if channel == "roll" else "displacement_meters"] == values

    # A copied project can use an existing manifest relative to its own directory.
    shared = folder / "shared"
    shared.mkdir()
    document = json.loads((target / "moved.vehicle_project.json").read_text())
    document["run"]["track"]["irregularity"]["manifest_path"] = "../" + second.relative_to(folder).as_posix()
    (shared / "moved.vehicle_project.json").write_text(json.dumps(document))
    service.accepted("open_vehicle_project", directory=str(shared), name="moved")
    assert plot("track_cross_section", [0, 4]) == drawn
    snapshot = folder / "snapshot"
    service.accepted("freeze_project", directory=str(snapshot))
    frozen = json.loads((snapshot / "moved.vehicle_project.json").read_text())
    assert (snapshot / frozen["run"]["track"]["irregularity"]["manifest_path"]).resolve().is_relative_to(snapshot.resolve())
    service.accepted("open_vehicle_project", directory=str(snapshot), name="moved")
    assert plot("track_cross_section", [0, 4]) == drawn

    vertical = second.parent / "series/survey_vertical.json"
    item = json.loads(vertical.read_text())
    item["track_station_meters"][2] = item["track_station_meters"][1]
    vertical.write_text(json.dumps(item))
    service.accepted("open_vehicle_project", **location)
    message = check_failure("longitudinal_level", "$.track_station_meters[2]")
    assert "vertical:" in message and "repeats the station at index 1" in message, message
    copy = folder / "copy"
    copy.mkdir()
    error = service.refused("save_vehicle_project_as", directory=str(copy), name="survey")
    assert error["message"] == message and not list(copy.iterdir())
    second.unlink()
    service.accepted("open_vehicle_project", **location)
    check_failure("track_irregularity", "survey.json")
    error = service.refused("get_plot", subject={"settings": "track_cross_section"}, range=[0, 4], samples=7)
    assert "survey.json" in error["message"]
    service.accepted("select_track_irregularity", library_identifier="none:")
    assert service.accepted("check")["result"]["passed"]
    service.accepted("undo")
    check_failure("track_irregularity", "survey.json")


if __name__ == "__main__":
    root = Path(sys.argv[2])
    service = Service([sys.argv[1], "--data-root", str(root)])
    try:
        with TemporaryDirectory() as temp:
            exercise(service, root, Path(temp))
    finally:
        service.finish()
