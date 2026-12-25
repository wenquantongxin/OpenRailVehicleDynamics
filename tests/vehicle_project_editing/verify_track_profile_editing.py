"""Build the library lines through the editing protocol and compare the reopened projects."""
import json
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

sys.dont_write_bytecode = True
from verify_vehicle_modeling_service import Service, rows_of

PLAN = "curvature_profile"
VERTICAL = "vertical_profile"
CANT = "superelevation_profile"
SEGMENTS = "segments"
SEAMS = "seam_transitions"


def subject(profile, table=SEGMENTS, index=None):
    return {"sequence": {"group": profile, "table": table, "index": index}}


def edit(service, profile, table, operation, index, **options):
    return service.accepted("edit_sequence", sequence=subject(profile, table)["sequence"],
                            operation=operation, index=index, **options)["result"]["subject"]


def assign(service, row, key, value):
    service.accepted("set_property", subject=row, property=key, value=value)


def side(value):
    return "straight" if value == 0 else ("left_arc" if value < 0 else "right_arc")


def build(service, geometry):
    settings = {"settings": "track_geometry"}
    for field in service.accepted("get_properties", subject=settings)["result"]["properties"]:
        if field["editable"]:
            assign(service, settings, field["name"], geometry[field["name"]])
    for profile in (PLAN, VERTICAL, CANT):
        definition = geometry[profile]
        edit(service, profile, SEGMENTS, "remove", 0)
        for i, segment in enumerate(definition[SEGMENTS]):
            fields = dict(segment)
            shape = fields.pop("shape")
            if profile == PLAN:
                if shape == "constant":
                    curvature = fields.pop("curvature_radians_per_meter")
                    shape = side(curvature)
                    if curvature:
                        fields["radius_meters"] = abs(1 / curvature)
                else:
                    for end in ("start", "end"):
                        curvature = fields.pop(f"{end}_curvature_radians_per_meter")
                        fields[f"{end}_side"] = side(curvature)
                        if curvature:
                            fields[f"{end}_radius_meters"] = abs(1 / curvature)
            row = edit(service, profile, SEGMENTS, "insert", i, choice=shape)
            for field, value in fields.items():
                assign(service, row, field, value)
        for i, seam in enumerate(definition[SEAMS]):
            row = edit(service, profile, SEAMS, "insert", i, choice="seam_transition")
            assign(service, row, "after_segment", seam["preceding_segment_index"])
            assign(service, row, "window_length_meters", seam["window_length_meters"])


def saved_geometry(service, directory, name):
    location = {"directory": str(directory), "name": name}
    service.accepted("save_vehicle_project_as", **location)
    service.accepted("open_vehicle_project", **location)
    return json.loads((directory / (name + ".vehicle_project.json")).read_text())["run"]["track"]["geometry"]


def refusal(service, row, field, fragment):
    issue, = service.accepted("check")["result"]["refusals"]
    assert (issue["subject"], issue["property"]) == (row, field), issue
    assert fragment in issue["message"], issue


def verify_edits(service, directory):
    def seam_rows():
        data = service.accepted("get_properties", subject=subject(PLAN, SEAMS))["result"]["sequence_table"]
        return [row["cells"] for row in data["rows"]]

    # Each window has its own length so its identity and ordering are observable on undo.
    for n in range(1, 5):
        edit(service, PLAN, SEGMENTS, "insert", n, choice="straight")
        row = edit(service, PLAN, SEAMS, "insert", n-1, choice="seam_transition")
        assign(service, row, "window_length_meters", 0.1*n)
    filled = service.refused("edit_sequence", sequence=subject(PLAN, SEAMS)["sequence"],
                             operation="insert", index=0, choice="seam_transition")
    assert "no segment boundary" in filled["message"]
    original = seam_rows()
    assert [row[0] for row in original] == list(range(4)), original
    nodes = service.accepted("get_model_tree")["result"]["nodes"]
    for table, index, identity in [(SEGMENTS, 3, "3 ·"), (SEAMS, 2, "2 · 2 – 3")]:
        title = next(node["title"] for node, _ in rows_of(nodes) if node["subject"] == subject(PLAN, table, index))
        assert all(identity in caption for caption in title.values()), title
    for operation, index, options, expected in [
        ("insert", 2, {"choice": "left_arc"}, [(0, 0), (2, 3), (3, 4)]),
        ("remove", 2, {}, [(0, 0), (3, 2)]),
        ("move", 1, {"to": 3}, [(2, 1)]),
        ("move", 3, {"to": 1}, [(1, 2)]),
    ]:
        edit(service, PLAN, SEGMENTS, operation, index, **options)
        assert seam_rows() == [[a, a+1, original[i][2]] for i, a in expected], (operation, seam_rows())
        service.accepted("undo")
        assert seam_rows() == original
    edit(service, PLAN, SEAMS, "move", 1, to=3)
    assert seam_rows() == [original[i] for i in (0, 2, 3, 1)]
    service.accepted("undo")
    edit(service, PLAN, SEAMS, "remove", 2)
    assert seam_rows() == original[:2] + original[3:]
    service.accepted("undo")
    # The first vacant boundary can be a gap in an existing list.
    edit(service, PLAN, SEAMS, "remove", 1)
    edit(service, PLAN, SEAMS, "insert", 3, choice="seam_transition")
    assert seam_rows()[-1][:2] == [1, 2]
    service.accepted("undo")
    service.accepted("undo")

    # The trailing draft boundary follows the last segment; inserting before it cannot repair it.
    assign(service, subject(PLAN, SEAMS, 0), "after_segment", 4)
    trailing = seam_rows()
    for operation, index, options in [
        ("move", 4, {"to": 0}),
        ("move", 0, {"to": 4}),
        ("insert", 5, {"choice": "straight"}),
    ]:
        edit(service, PLAN, SEGMENTS, operation, index, **options)
        assert all(row[2] != trailing[0][2] for row in seam_rows()), operation
        service.accepted("undo")
        assert seam_rows() == trailing, operation
    edit(service, PLAN, SEGMENTS, "insert", 0, choice="straight")
    assert seam_rows()[0][:2] == [5, 6]
    refusal(service, subject(PLAN, SEAMS, 0), "after_segment", "no following segment")
    service.accepted("undo")
    edit(service, PLAN, SEGMENTS, "remove", 4)
    assert all(row[2] != original[0][2] for row in seam_rows())
    service.accepted("undo")
    service.accepted("undo")
    assign(service, subject(PLAN, SEAMS, 0), "after_segment", 9)
    for operation, options, shifted in [("insert", {"choice": "straight"}, 10), ("remove", {}, 8)]:
        edit(service, PLAN, SEGMENTS, operation, 0, **options)
        refusal(service, subject(PLAN, SEAMS, 0), "after_segment",
                f"names segment {shifted}, which has no following segment")
        service.accepted("undo")
    service.accepted("undo")
    assign(service, subject(PLAN, SEGMENTS, 1), "length_meters", -1)
    refusal(service, subject(PLAN, SEGMENTS, 1), "length_meters", "positive")
    service.accepted("undo")
    draft = saved_geometry(service, directory, "unequal_lengths")
    assert sum(r["length_meters"] for r in draft[PLAN][SEGMENTS]) != draft[VERTICAL][SEGMENTS][0]["length_meters"]
    refusal(service, subject(CANT), None, "one station domain")


def verify_trailing_seam(service):
    edit(service, PLAN, SEGMENTS, "insert", 1, choice="straight")
    seam = edit(service, PLAN, SEAMS, "insert", 0, choice="seam_transition")
    assign(service, seam, "after_segment", 1)
    edit(service, PLAN, SEGMENTS, "remove", 0)
    refusal(service, seam, "after_segment", "names segment 0, which has no following segment")
    edit(service, PLAN, SEGMENTS, "insert", 0, choice="straight")
    refusal(service, seam, "after_segment", "names segment 1, which has no following segment")


def verify_vertical_insertion(service):
    row = subject(VERTICAL, SEGMENTS, 0)
    assign(service, row, "centerline_upward_grade", 0.01)
    following = edit(service, VERTICAL, SEGMENTS, "insert", 1, choice="constant_grade")
    assign(service, following, "centerline_upward_grade", -0.02)
    for shape in ("parabolic_vertical_curve", "circular_vertical_curve"):
        inserted = edit(service, VERTICAL, SEGMENTS, "insert", 1, choice=shape)
        values = service.accepted("get_properties", subject=inserted)["result"]["properties"]
        ends = {v["name"]: v["value"] for v in values}
        assert [ends["start_centerline_upward_grade"], ends["end_centerline_upward_grade"]] == [0.01, -0.02]
        service.accepted("undo")
    assign(service, following, "centerline_upward_grade", 0.01)
    inserted = edit(service, VERTICAL, SEGMENTS, "insert", 1, choice="circular_vertical_curve")
    refusal(service, inserted, "end_centerline_upward_grade", "equal endpoint grades")


def verify_refused_requests(service):
    settings = {"settings": "track_geometry"}
    station = "start_track_station_meters"
    fields = service.accepted("get_properties", subject=settings)["result"]["properties"]
    assert station not in [field["name"] for field in fields]
    error = service.refused("set_property", subject=settings, property=station, value=-300)
    assert f"no property named '{station}'" in error["message"], error

    table = subject(PLAN)["sequence"]
    original = service.accepted("get_properties", subject=subject(PLAN))
    for position, operation in [(2, {"operation": "remove"}), (0, {"operation": "move", "to": 1}),
                                (0, {"operation": "insert", "choice": "unknown"}), (0, {"operation": "unknown"})]:
        error = service.refused("edit_sequence", sequence=table, index=position, **operation)
        assert error["subject"] == subject(PLAN), error
    after = service.accepted("get_properties", subject=subject(PLAN))
    assert after["revision"] == original["revision"] and after["result"] == original["result"]
    for limits, samples, reason in [(None, -1, "samples"), (None, 1, "samples"), (None, 4097, "samples"), ([2, 1], 2, "range")]:
        error = service.refused("get_plot", subject={"sequence": table}, range=limits, samples=samples)
        assert reason in error["message"], error


def verify_plots(service):
    row = subject(VERTICAL, SEGMENTS, 0)
    before = service.accepted("get_preview")["result"]
    first = service.accepted("get_plot", subject=row, range=[0, 1], samples=2)
    assert first["result"]["plot"] and service.accepted("get_preview")["result"] == before
    assign(service, row, "shape", "circular_vertical_curve")
    assign(service, row, "end_centerline_upward_grade", 0.02)
    assert service.accepted("check")["result"]["passed"]
    plot = service.accepted("get_plot", subject=row, range=[100, 200], samples=7)["result"]["plot"]
    points = plot["curves"][0]["points"]
    assert plot["range"] == [100, 200] and len(points) == 7
    radius = 2000 / math.sin(math.atan(0.02))
    for station, height in points:
        expected = station**2 / (radius + math.sqrt(radius**2 - station**2))
        assert math.isclose(height, expected, abs_tol=1e-10), (station, height, expected)
    assign(service, subject(CANT, SEGMENTS, 0), "superelevation_meters", 0.12)
    curve = service.accepted("get_plot", subject=subject(CANT), range=[9, 12], samples=4)["result"]["plot"]
    assert curve["curves"][0]["points"] == [[station, 0.12] for station in (9, 10, 11, 12)]
    for direction, sign in [("left_arc", -1), ("right_arc", 1)]:
        assign(service, subject(PLAN, SEGMENTS, 0), "shape", direction)
        assign(service, subject(PLAN, SEGMENTS, 0), "radius_meters", 300)
        plan = service.accepted("get_plot", subject=subject(PLAN), range=[0, 150], samples=2)["result"]["plot"]
        across, forward = plan["curves"][0]["points"][-1]
        assert math.isclose(across, sign * 300*(1-math.cos(0.5)), abs_tol=1e-10)
        assert math.isclose(forward, 300*math.sin(0.5), abs_tol=1e-10)
    # Two requested samples still include the segment boundary and both edges of its seam.
    assign(service, subject(CANT, SEGMENTS, 0), "length_meters", 1000)
    next_row = edit(service, CANT, SEGMENTS, "insert", 1, choice="constant")
    assign(service, next_row, "length_meters", 1000)
    seam = edit(service, CANT, SEAMS, "insert", 0, choice="seam_transition")
    assign(service, seam, "window_length_meters", 20)
    plot = service.accepted("get_plot", subject=subject(CANT), range=[975, 1025], samples=2)
    assert [x for x, _ in plot["result"]["plot"]["curves"][0]["points"]] == [975, 990, 1000, 1010, 1025]


def main():
    executable, root, comparator = sys.argv[1], Path(sys.argv[2]), sys.argv[3]
    library = root / "track_library/geometries"
    vehicle = root / "vehicle_library/gz18"
    params = dict(simulation_settings_path=str(root / "apps/vehicle_modeling_web/project_templates/gz18.simulation.json"),
                  track_cross_section_path=str(root / "track_library/cross_sections/standard_gauge.json"),
                  track_geometry_path=str(library / "straight_level_2000m.json"),
                  vehicle_definition_path=str(vehicle / "vehicle_definition.json"),
                  contact_record_path=str(vehicle / "contact_record.json"),
                  visual_definition_path=str(vehicle / "visualization/visual_definition.json"),
                  startup_state_path=str(vehicle / "startup_states/moving_startup_60kmh.json"))
    service = Service([executable, "--data-root", str(root)])
    try:
        with TemporaryDirectory() as directory:
            directory = Path(directory)
            for asset in sorted(library.glob("*.json")):
                service.accepted("open_vehicle", **params)
                geometry = json.loads(asset.read_text())
                build(service, geometry)
                assert saved_geometry(service, directory, asset.stem) == geometry, asset.name
                assert service.accepted("check")["result"]["passed"], asset.name
                subprocess.run([comparator, directory, asset.stem, asset], check=True)
            service.accepted("open_vehicle", **params)
            verify_edits(service, directory)
            service.accepted("open_vehicle", **params)
            verify_trailing_seam(service)
            service.accepted("open_vehicle", **params)
            verify_refused_requests(service)
            verify_plots(service)
            service.accepted("open_vehicle", **params)
            verify_vertical_insertion(service)
            # This particular binary64 curvature changes if sent through a reciprocal twice.
            geometry = json.loads(Path(params["track_geometry_path"]).read_text())
            curvature = 0.0077
            geometry[PLAN][SEGMENTS][0]["curvature_radians_per_meter"] = curvature
            asset = directory / "precise_curve.json"
            asset.write_text(json.dumps(geometry))
            service.accepted("replace_track_geometry", track_geometry_path=str(asset))
            row = subject(PLAN, SEGMENTS, 0)
            service.accepted("get_properties", subject=row)
            assign(service, row, "length_meters", 1900)
            encoded = saved_geometry(service, directory, "precise_curve")
            assert encoded[PLAN][SEGMENTS][0]["curvature_radians_per_meter"] == curvature
    finally:
        service.finish()


if __name__ == "__main__":
    main()
