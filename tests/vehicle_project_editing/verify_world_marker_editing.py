"""World frame references in a nested, editable project, through the modelling service."""
import json
from copy import deepcopy
from pathlib import Path
import sys
import tempfile

from verify_vehicle_modeling_service import WORLD_ORIGIN, Service, element_of, rows_of


def element(kind, name):
    return {"kind": kind, "name": name}


def verify(service, template, directory):
    path = directory / "world_joints.vehicle_project.json"
    model = template["model"]
    unit = deepcopy(model)
    unit["vehicle_definition"]["rigid_bodies"].clear()
    unit["initial_state"]["free_bodies"].clear()
    unit["visual_definition"] = None
    unit["subsystems"] = [{"name": name, "model": deepcopy(model)} for name in ("car_1", "car_2")]
    model["subsystems"] = [{"name": "train", "model": unit}]

    def open_file(document):
        path.write_text(json.dumps(document))
        return service.request("open_vehicle_project", directory=str(directory), name="world_joints")

    def reading(ref):
        return service.accepted("get_properties", subject={"element": ref})["result"]

    def fields(ref):
        return {p["name"]: p for p in reading(ref)["properties"]}

    def check():
        return service.accepted("check")["result"]

    def add_spring(owner, name, reference, opposite):
        properties = {"reference_frame_name": reference, "opposite_frame_name": opposite,
                      "nominal_length_meters": 1, "stiffness_newtons_per_meter": 100}
        return service.accepted("add_element", owner=owner, kind="point_to_point_linear_spring_damper",
                                name=name, properties=properties)["result"]["element"]

    def refusal(document, kind, name, field, message_part):
        opened = open_file(document)
        assert opened["ok"], opened
        report = check()
        assert not report["passed"], report
        assert any(r["subject"] == {"element": element(kind, name)} and r["property"] == field
                   and message_part in r["message"] for r in report["refusals"]), report

    assert open_file(template)["ok"]
    origin = WORLD_ORIGIN
    assert not reading(origin)["can_remove"]
    service.refused("remove_element", element=origin)
    service.refused("set_property", subject={"element": origin}, property="name", value="renamed")
    rows = list(rows_of(service.accepted("get_model_tree")["result"]["nodes"]))
    assert [(row["key"], row["title"]) for row, _ in rows if element_of(row) == origin] == [
        ("fixed_frame:world", origin["title"])]
    world_rows = [row for row, _ in rows if row["title"] == {"en": "World markers", "zh": "世界标记点"}]
    assert len(world_rows) == 4
    assert all(row["creates"] == [{"kind": "fixed_frame", "fixed_properties": {"body_name": "world"}}]
               for row in world_rows)

    for i, car in enumerate(("train/car_1", "train/car_2")):
        body = element("rigid_body", car + "/body")
        local = element("fixed_frame", "ceiling")
        marker = element("fixed_frame", car + "/ceiling")
        service.accepted("add_element", owner=car, **local,
                         properties={"body_name": "world", "position_in_body_frame_meters": [0, 0, -1-i]})
        assert fields(marker)["body_name"]["candidates"] == [origin, element("rigid_body", "body")]
        choices = service.accepted("describe_element_kinds", owner=car)["result"]["element_kinds"]
        new_body = next(k for k in choices if k["kind"] == "rigid_body")
        expected = [origin, local, element("rigid_body", "body")]
        assert new_body["attachment"]["frames_it_can_be_held_at"] == expected
        attachment = reading(body)["attachment"]
        assert attachment["frames_it_can_be_held_at"] == [origin, local]
        assert attachment["frames_on_body"] == [element("rigid_body", "body")]
        assert fields(element("visual_box", car + "/body_cube"))["body_name"]["candidates"] == [
            element("rigid_body", "body")]
        joint = {"kind": "revolute_joint", "name": "support",
                 "properties": {"parent_frame_name": "world", "child_frame_name": "body"}}
        service.accepted("set_attachment", body=body, attachment={"joint": joint})
        assert reading(body)["attachment"]["held_at"] == origin
        joint["properties"]["parent_frame_name"] = "ceiling"
        service.accepted("set_attachment", body=body, attachment={"joint": joint})
        assert reading(body)["attachment"]["held_at"] == marker
        assert check()["passed"]

    # Each descendant supplies its named frames. The world origin appears only once.
    train_kinds = service.accepted("describe_element_kinds", owner="train")["result"]["element_kinds"]
    spring = next(k for k in train_kinds if k["kind"] == "point_to_point_linear_spring_damper")
    for prop in spring["properties"]:
        if prop["value_kind"] == "element_reference":
            assert prop["candidates"] == [origin, element("fixed_frame", "car_1/ceiling"),
                                         element("rigid_body", "car_1/body"), element("fixed_frame", "car_2/ceiling"),
                                         element("rigid_body", "car_2/body")]
    interface = next(k for k in train_kinds if k["kind"] == "contact_interface")
    assert all(prop["candidates"] == [] for prop in interface["properties"] if prop["value_kind"] == "element_reference")

    car = "train/car_2"
    # The creation command and changing an existing attachment use the same parent choices.
    extra = element("rigid_body", car + "/independent")
    service.accepted("add_element", kind="rigid_body", owner=car, name="independent", properties={},
                     attachment={"joint": {"kind": "weld_joint", "name": "fixed",
                                           "properties": {"parent_frame_name": "world"}}})
    assert reading(extra)["attachment"]["held_at"] == origin and check()["passed"]
    service.accepted("undo")
    body = element("rigid_body", car + "/body")
    hinge = element("revolute_joint", car + "/support")
    ceiling = element("fixed_frame", car + "/ceiling")
    beam = element("fixed_frame", car + "/beam")
    for ref in (body, ceiling):
        err = service.refused("set_property", subject={"element": ref}, property="name", value="world")
        assert "world" in err["message"] and err["property"] == "name"
    service.accepted("set_property", subject={"element": body}, property="name", value="mass")
    assert fields(ceiling)["body_name"]["value"] == "world"
    removed = service.accepted("remove_element", element=element("rigid_body", car + "/mass"))["result"]
    assert ceiling not in removed["removed_elements"] and fields(ceiling)["body_name"]["value"] == "world"
    service.accepted("undo")
    service.accepted("undo")
    span = add_spring("train", "span", "car_1/ceiling", "car_2/ceiling")
    assert check()["passed"]
    service.accepted("set_property", subject={"element": hinge}, property="initial_state.position_radians", value=0.4)
    service.accepted("set_property", subject={"element": ceiling}, property="name", value="beam")
    assert reading(body)["attachment"]["held_at"] == beam
    assert fields(span)["reference_frame_name"]["value"] == "car_1/ceiling"
    assert fields(span)["opposite_frame_name"]["value"] == "car_2/beam"
    assert reading(element("rigid_body", "train/car_1/body"))["attachment"]["held_at"]["name"] == "train/car_1/ceiling"
    impact = service.accepted("get_removal_consequences", element=beam)["result"]["removed_elements"]
    assert len(impact) == 3 and all(ref in impact for ref in (beam, hinge, span))
    assert service.accepted("remove_element", element=beam)["result"]["removed_elements"] == impact
    assert reading(body)["attachment"]["joint"] is None
    assert service.accepted("undo")["result"]["subject"] == {"element": beam}
    assert fields(hinge)["parent_frame_name"]["value"] == "beam"
    assert fields(hinge)["initial_state.position_radians"]["value"] == 0.4
    assert fields(span)["opposite_frame_name"]["value"] == "car_2/beam"
    assert check()["passed"]
    service.accepted("remove_element", element=span)
    shape = element("visual_box", car + "/body_cube")
    for name in ("world", "beam"):
        error = service.refused("set_property", subject={"element": shape}, property="body_name", value=name)
        assert error["subject"] == {"element": shape} and error["property"] == "body_name" and name in error["message"]

    service.accepted("save_vehicle_project")
    saved = json.loads(path.read_text())
    def second(document):
        return document["model"]["subsystems"][0]["model"]["subsystems"][1]["model"]
    marker, = second(saved)["vehicle_definition"]["fixed_frames"]
    assert marker == {"name": "beam", "body_name": "world", "position_in_body_frame_meters": {"x": 0, "y": 0, "z": -2},
                      "rotation_in_body_frame": {"form": "aligned_with_body"}}
    assert open_file(saved)["ok"] and check()["passed"]
    add_spring(car, "local_spring", "beam", "world")
    suspended = add_spring("", "spring", "body", "train/car_2/beam")
    assert check()["passed"] and reading(element("rigid_body", "body"))["attachment"]["summary"]["en"] == "6 DOF"
    drawings = service.accepted("get_preview")["result"]["preview"]["force_elements"]
    drawing = next(d for d in drawings if d["element"] == suspended)
    assert drawing["reference_end_in_drawing_frame_meters"] == [0, 0, -0.5]
    assert drawing["opposite_end_in_drawing_frame_meters"] == [0, 0, -2]
    error = service.refused("set_property", subject={"element": beam}, property="body_name", value="beam")
    assert error["subject"] == {"element": beam} and error["property"] == "body_name"
    assert "'beam'. Use the world origin or a rigid body at this level." in error["message"]
    for key in ("rigid_bodies", "fixed_frames"):
        invalid = deepcopy(saved)
        second(invalid)["vehicle_definition"][key][0]["name"] = "world"
        error = open_file(invalid)["error"]
        assert "world" in error["message"] and ".name" in error["message"]

    # File positions span families. Removing the middle row must not move the next addition ahead of A2.
    mixed = deepcopy(saved)
    mixed["model"]["subsystems"] = []
    ends = dict(reference_frame_name="world", opposite_frame_name="body")
    spring_row = dict(kind=suspended["kind"], **ends, nominal_length_meters=1,
                      stiffness_newtons_per_meter=100, damping_newton_seconds_per_meter=0)
    roll = dict(**ends, stiffness_newton_meters_per_radian=10, damping_newton_meter_seconds_per_radian=0)
    middle = element("roll_spring_damper_couple", "B1")
    rows = [dict(spring_row, name="A1"), {**middle, **roll}, dict(spring_row, name="A2")]
    mixed["model"]["vehicle_definition"]["force_elements"] = rows
    assert open_file(mixed)["ok"]
    service.accepted("save_vehicle_project")
    assert json.loads(path.read_text())["model"]["vehicle_definition"]["force_elements"] == rows
    service.accepted("remove_element", element=middle)
    service.accepted("add_element", kind=middle["kind"], name="B2", properties=roll)
    service.accepted("save_vehicle_project")
    written = json.loads(path.read_text())["model"]["vehicle_definition"]["force_elements"]
    assert [row["name"] for row in written] == ["A1", "A2", "B2"]
    rows[2]["opposite_frame_name"] = "missing"
    refusal(mixed, suspended["kind"], "A2", "opposite_frame_name", "force_elements[2].opposite_frame_name")

    assert open_file(saved)["ok"]
    service.accepted("add_element", owner=car, kind="fixed_frame", name="mount",
                     properties={"body_name": "body", "position_in_body_frame_meters": [0, 1, 0]})
    add_spring(car, "spring", "body", "mount")
    assert check()["passed"]
    invalid_spring = add_spring(car, "invalid_spring", "world", "world")
    report = check()
    assert any(r["subject"] == {"element": invalid_spring} and "one frame as both of its ends" in r["message"]
               for r in report["refusals"]), report

    invalid = deepcopy(saved)
    invalid["model"]["vehicle_definition"]["force_elements"] = [
        {**suspended, "reference_frame_name": "body", "opposite_frame_name": "train/world",
         "nominal_length_meters": 1, "stiffness_newtons_per_meter": 100, "damping_newton_seconds_per_meter": 0}]
    refusal(invalid, suspended["kind"], suspended["name"], "opposite_frame_name", "cannot reference 'train/world'")

    invalid = deepcopy(saved)
    invalid["model"]["vehicle_definition"]["weld_joints"] = [
        {"name": "hold", "parent_frame_name": "train/car_1/ceiling", "child_frame_name": "body"}]
    refusal(invalid, "weld_joint", "hold", "parent_frame_name",
            "'train/car_1/ceiling'. Use the world origin or a frame at this level.")
    for field, value, message in (
            ("parent_frame_name", "car_1/ceiling", "refers to undeclared object 'car_1/ceiling'"),
            ("child_frame_name", "beam", "'beam'. Use a frame on a rigid body at this level.")):
        invalid = deepcopy(saved)
        second(invalid)["vehicle_definition"]["revolute_joints"][0][field] = value
        refusal(invalid, hinge["kind"], hinge["name"], field, message)
    invalid = deepcopy(saved)
    markers = second(invalid)["vehicle_definition"]["fixed_frames"]
    markers[0]["body_name"] = "beam"
    refusal(invalid, beam["kind"], beam["name"], "body_name", "beam")
    markers.append({**markers[0], "name": "ceiling", "body_name": "world"})
    markers[0]["body_name"] = "ceiling"
    refusal(invalid, beam["kind"], beam["name"], "body_name",
            "'ceiling'. Use the world origin or a rigid body at this level.")
    for owner in ("world", "beam"):
        invalid = deepcopy(saved)
        second(invalid)["visual_definition"]["parts"][0]["body_name"] = owner
        refusal(invalid, shape["kind"], shape["name"], "body_name", f"'{owner}'. Use a rigid body at this level.")
    invalid = deepcopy(saved)
    second(invalid)["initial_state"]["free_bodies"] = model["initial_state"]["free_bodies"]
    refusal(invalid, body["kind"], body["name"], "initial_state.free_bodies", body["name"])
    second(invalid)["vehicle_definition"]["rigid_bodies"][0]["moves_freely_in_world"] = True
    refusal(invalid, body["kind"], body["name"], "initial_state.free_bodies", "already reaches the world")
    invalid = deepcopy(saved)
    second(invalid)["initial_state"]["revolute_joints"].clear()
    refusal(invalid, hinge["kind"], hinge["name"], "initial_state.revolute_joints", hinge["name"])


if __name__ == "__main__":
    executable, root = map(Path, sys.argv[1:])
    service = Service([executable, "--data-root", root])
    with tempfile.TemporaryDirectory() as directory:
        verify(service, json.loads((root / "apps/vehicle_modeling_web/project_templates/single_body.vehicle_project.json").read_text()),
               Path(directory))
    service.finish()
