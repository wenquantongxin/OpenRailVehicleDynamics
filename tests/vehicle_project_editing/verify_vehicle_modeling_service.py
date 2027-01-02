"""Drive the vehicle modelling service through its standard input and output.

Opens GZ18 with its reference contact record, lists the element kinds, reads,
edits, creates, renames, removes, checks, previews, undoes, redoes and refuses,
asserting the protocol's structure and its revision behaviour rather than any
numeric result. Missing inputs keep the open session; mismatched contact
declarations open and are reported by checking. Reads the model tree of GZ18
and IRW, creates through a row's offer, and reads, sets and refuses settings
through the subject forms. Reads how GZ18's rigid bodies are attached, hangs
a free body on a joint, frees a hanging one and creates one with a joint, each
one edit, and refuses by subject and property, an IRW wheel's freedom
included. Moves individual free bodies by track station and edits the car
body like any other body. Starts a new project from the single
rigid body's template, reads it, builds on it, saves it as a project and opens
that, and refuses templates that cannot be read, the open session staying.
Then saves GZ18 as a project,
edited and left failing its check, into a directory of projects, lists it,
and opens each project again after another vehicle to find everything an
interface reads of it as it was saved; follows the session and its unsaved
changes throughout, the names Save As gives surviving undo and redo; and finds
the reference vehicles' files unchanged.
"""
from copy import deepcopy
import cmath
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

FORCE_ELEMENT_KINDS = (
    "translational_spring_damper", "roll_spring_damper_couple", "series_spring_viscous_damper",
    "point_to_point_series_spring_bilinear_damper", "saturated_piecewise_linear_damper",
    "reference_frame_linear_bushing", "point_to_point_linear_spring_damper",
    "point_to_point_hysteretic_spring", "point_plane_contact", "revolute_spring_damper",
    "prescribed_force",
)
CONTACT_ELEMENT_KINDS = ("contact_carrier", "contact_interface")
ELEMENT_KINDS = [
    "rigid_body", "fixed_frame", "angle_driven_frame",
    "revolute_joint", "ball_rpy_joint", "prismatic_joint", "weld_joint",
    *FORCE_ELEMENT_KINDS, "frame_pair_constraint", "distance_constraint",
    "coordinate_coupling_constraint", *CONTACT_ELEMENT_KINDS,
    "tyre_road_contact", "active_torque_couple",
    "visual_box", "visual_cylinder", "visual_sphere", "visual_axes",
]
WORLD_ORIGIN = {"kind": "fixed_frame", "name": "world", "builtin": True,
                "title": {"en": "World origin", "zh": "世界原点"}}
# The preview lists, each with the element kinds its drawings show.
DRAWING_LIST_KINDS = {
    "rigid_bodies": {"rigid_body"}, "fixed_frames": {"fixed_frame"},
    "revolute_joints": {"revolute_joint"}, "ball_rpy_joints": {"ball_rpy_joint"},
    "weld_joints": {"weld_joint"},
    "force_elements": {*FORCE_ELEMENT_KINDS, "frame_pair_constraint", "distance_constraint"},
    "wheels": {"contact_interface"},
}
DRAWN_ELEMENT_KINDS = set().union(*DRAWING_LIST_KINDS.values())
# The envelope fields that describe the session after a command; all null
# while nothing is open.
SESSION_FIELDS = ("revision", "can_undo", "can_redo", "has_unsaved_changes")
NOTHING_OPEN = (None, None, None, None)
CURVE = "saturated_piecewise_linear_damper_curve"
# The description fields each value kind adds to name, value_kind, editable
# and section.
DESCRIPTION_FIELDS_OF_VALUE_KIND = {
    "number": set(), "vector3": {"component_titles"}, "rotation": set(), "text": set(),
    "element_name": set(), "element_reference": {"referenced_kinds", "optional", "candidates"},
    "time_value": {"choices", "choice_titles", "constant_title", "time_title"},
    "token": {"choices", "choice_titles"}, CURVE: {"row_fields", "row_field_titles"},
    "reference_number_rows": {"row_fields", "row_field_titles", "referenced_kinds", "candidates"},
}
# The model tree's domains, in the contract's order, and whether each is
# provided.
DOMAINS = [("Globals", True), ("Bodies", True), ("World markers", True), ("Angle-driven frames", True),
           ("Joints", True), ("Force elements", True), ("Constraints", True), ("Tyre-road", True),
           ("Wheel-rail", True), ("Track", True), ("Subsystems", True)]
SETTINGS_WORDS = ["simulation_settings", "gravity", "vehicle_identity", "initial_conditions", "wheel",
                  "contact_computation", "track_geometry", "track_cross_section", "track_irregularity",
                  "alignment", "longitudinal_level", "gauge_narrowing", "track_roll"]
NODE_FIELDS = {"key", "title", "subject", "provided", "note", "creates", "attaches", "actions", "children"}
JOINT_KINDS = ["revolute_joint", "ball_rpy_joint", "prismatic_joint", "weld_joint"]
POSITION = "initial_state.position_meters"
ORIENTATION = "initial_state.rotation_reference_from_body"
VELOCITY = "initial_state.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second"
ANGULAR_VELOCITY = "initial_state.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second"
FREE_ONLY_PROPERTIES = [POSITION, ORIENTATION, VELOCITY, ANGULAR_VELOCITY]
IDENTITY_ROWS = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
ATTACHMENT_FIELDS = {"summary", "note", "joint", "held_at", "can_become_free", "can_take_joint",
                     "frames_on_body", "frames_it_can_be_held_at"}
GRAVITY = "gravitational_acceleration_meters_per_second_squared"


class Service:
    def __init__(self, service_command):
        self.process = subprocess.Popen(service_command, stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                        text=True, bufsize=1)
        self.last_id = 0

    def request(self, command, **arguments):
        self.last_id += 1
        self.process.stdin.write(json.dumps({"id": self.last_id, "command": command,
                                             **arguments}) + "\n")
        self.process.stdin.flush()
        response = json.loads(self.process.stdout.readline())
        assert response["id"] == self.last_id, response
        if response["ok"]:
            assert set(response) == {"id", "ok", *SESSION_FIELDS, "result"}, response
            if command == "check":
                # A reason without Chinese lacks its sentence in reasons_in_chinese.cc.
                for reason in (*response["result"]["refusals"], *response["result"]["warnings"]):
                    assert reason["message_zh"], reason
        else:
            assert set(response) == {"id", "ok", "error"}, response
            assert set(response["error"]) == {"subject", "property", "message", "message_zh"}, response
            assert response["error"]["message"], response
        return response

    def accepted(self, command, **arguments):
        response = self.request(command, **arguments)
        assert response["ok"], response
        return response

    def refused(self, command, **arguments):
        response = self.request(command, **arguments)
        assert not response["ok"], response
        return response["error"]

    def finish(self):
        self.process.stdin.close()
        assert self.process.stdout.read() == "", "the service wrote more than its responses"
        assert self.process.wait(timeout=60) == 0, self.process.stderr.read()


def session_of(response):
    return tuple(response[field] for field in SESSION_FIELDS)


def require_check_refusal(service, subject, message_fragment, field=None, chinese=""):
    report = service.accepted("check")["result"]
    assert not report["passed"], report
    refusal, = report["refusals"]
    assert message_fragment in refusal["message"] and chinese in refusal["message_zh"], refusal
    assert refusal == {"subject": subject, "property": field, "message": refusal["message"],
                       "message_zh": refusal["message_zh"]}, refusal


def is_vector(value):
    return isinstance(value, list) and len(value) == 3 and all(
        isinstance(component, (int, float)) for component in value)


def is_rotation(value):
    return isinstance(value, list) and len(value) == 3 and all(is_vector(row) for row in value)


def is_title(value):
    return (isinstance(value, dict) and set(value) == {"en", "zh"}
            and all(isinstance(text, str) and text for text in value.values()))


def is_property_title(title):
    return (is_title(title) and title["en"][0].isupper()
            and any("\u4e00" <= char <= "\u9fff" for char in title["zh"]))


def require_description(description, kind=None):
    """A property description has the fields its value kind gives it: a
    reference the kinds it may name and whether it may name none, a token its
    choices, a curve its row fields. Visual axes have read-only properties."""
    value_kind = description["value_kind"]
    assert value_kind in DESCRIPTION_FIELDS_OF_VALUE_KIND, description
    if value_kind == "vector3":
        titles = description["component_titles"]
        assert titles == [] or (len(titles) == 3 and all(is_title(title) for title in titles))
    expected = {"name", "title", "value_kind", "editable", "section"} | DESCRIPTION_FIELDS_OF_VALUE_KIND[value_kind]
    if value_kind == "time_value":
        assert description["choices"] == ["natural_cubic", "smooth_step5"]
        assert is_title(description["constant_title"]) and is_title(description["time_title"])
        if description["name"] == "nominal_angle_radians":
            expected.add("derivative_title")
            assert description["derivative_title"]["zh"] == "名义角速度 (rad/s)"
    if value_kind == "token" and description["name"] == "color":
        expected.add("color_swatches")
        assert description["color_swatches"] is True
        choices = description["choices"]
        assert len(set(choices)) == len(choices) == 25 and choices[-1] == "follow_style"
        assert all(re.fullmatch(r"#[0-9A-F]{6}", rgb) for rgb in choices[:-1])
    assert set(description) - {"value"} == expected, description
    assert is_property_title(description["title"]), description
    assert description["section"] is None or is_title(description["section"]), description
    assert isinstance(description["editable"], bool), description
    if kind == "visual_axes":
        assert not description["editable"], description
    elif kind is not None and not kind.startswith("visual_"):
        assert description["editable"], description
    if value_kind in ("element_reference", "reference_number_rows"):
        assert isinstance(description["candidates"], list), description
        assert description["referenced_kinds"], description
        assert all(kind in ELEMENT_KINDS for kind in description["referenced_kinds"]), description
    if value_kind == "element_reference":
        assert isinstance(description["optional"], bool), description
    if value_kind in ("token", "time_value"):
        assert description["choices"] and all(
            isinstance(choice, str) for choice in description["choices"]), description
        assert description["choice_titles"].keys() == set(description["choices"]), description
        assert all(map(is_property_title, description["choice_titles"].values())), description
    if value_kind in (CURVE, "reference_number_rows"):
        assert description["row_field_titles"].keys() == set(description["row_fields"]), description
        assert all(map(is_property_title, description["row_field_titles"].values())), description
        assert description["row_fields"] and all(
            isinstance(field, str) for field in description["row_fields"]), description


def require_drawings_name_outline_elements(preview, outline):
    """Every drawing has its shape and names an element of the outline of the
    kind its list shows, and every wheel a rigid body of the outline it turns
    with; no element is drawn twice; and the drawn elements with those not
    drawable are exactly the outline's elements of the kinds with drawings."""
    assert all(set(body) == {"element", "rotation_drawing_from_body",
                             "origin_in_drawing_frame_meters", "center_of_mass_in_drawing_frame_meters"}
               and is_rotation(body["rotation_drawing_from_body"])
               and is_vector(body["origin_in_drawing_frame_meters"])
               and is_vector(body["center_of_mass_in_drawing_frame_meters"])
               for body in preview["rigid_bodies"])
    assert all(set(frame) == {"element", "rotation_drawing_from_frame",
                              "origin_in_drawing_frame_meters"}
               and is_rotation(frame["rotation_drawing_from_frame"])
               and is_vector(frame["origin_in_drawing_frame_meters"])
               for frame in preview["fixed_frames"])
    assert all(set(joint) == {"element", "location_in_drawing_frame_meters",
                              "axis_in_drawing_frame"}
               and is_vector(joint["location_in_drawing_frame_meters"])
               and math.isclose(math.hypot(*joint["axis_in_drawing_frame"]), 1.0, rel_tol=1e-12)
               for joint in preview["revolute_joints"])
    assert all(set(joint) == {"element", "location_in_drawing_frame_meters"}
               and is_vector(joint["location_in_drawing_frame_meters"])
               for joint in preview["ball_rpy_joints"] + preview["weld_joints"])
    assert all(set(drawing) == {"element", "is_constraint", "reference_end_in_drawing_frame_meters",
                                "opposite_end_in_drawing_frame_meters"}
               and drawing["is_constraint"] is (drawing["element"]["kind"] not in FORCE_ELEMENT_KINDS)
               and is_vector(drawing["reference_end_in_drawing_frame_meters"])
               and is_vector(drawing["opposite_end_in_drawing_frame_meters"])
               for drawing in preview["force_elements"])
    assert all(set(wheel) == {"element", "wheel_body", "datum_in_drawing_frame_meters",
                              "outward_spin_axis_in_drawing_frame",
                              "nominal_rolling_radius_meters"}
               and wheel["wheel_body"]["kind"] == "rigid_body"
               and wheel["wheel_body"] in outline["elements"]
               and is_vector(wheel["datum_in_drawing_frame_meters"])
               and math.isclose(math.hypot(*wheel["outward_spin_axis_in_drawing_frame"]), 1.0,
                                rel_tol=1e-12)
               and isinstance(wheel["nominal_rolling_radius_meters"], (int, float))
               for wheel in preview["wheels"])
    outline_elements = {(element["kind"], element["name"]) for element in outline["elements"]}
    drawn = []
    for list_name, list_kinds in DRAWING_LIST_KINDS.items():
        for drawing in preview[list_name]:
            assert set(drawing["element"]) == {"kind", "name"}
            assert drawing["element"]["kind"] in list_kinds, (list_name, drawing["element"])
            drawn.append((drawing["element"]["kind"], drawing["element"]["name"]))
    assert set(drawn) <= outline_elements
    assert len(drawn) == len(set(drawn)), "an element is drawn twice"
    assert sorted(drawn) == sorted(
        element for element in outline_elements if element[0] in DRAWN_ELEMENT_KINDS)


def rows_of(nodes, above=()):
    """Every row of the tree, depth first, with the rows above it."""
    for node in nodes:
        yield node, above
        yield from rows_of(node["children"], above + (node,))


def element_of(row):
    return row["subject"]["element"] if row["subject"] and "element" in row["subject"] else None


def require_model_tree(service, vehicle_name):
    """The tree's structure: the domains in order, provided or not; every
    node's fields; unique keys; every element of the outline exactly once;
    every settings word once; rows not provided yet empty with their note.
    Returns the tree's nodes."""
    nodes = service.accepted("get_model_tree")["result"]["nodes"]
    assert [(node["title"]["en"], node["provided"]) for node in nodes] == DOMAINS, vehicle_name
    rows = list(rows_of(nodes))
    assert all(set(row) == (NODE_FIELDS | {"can_add_instance"} if row["key"] == "subsystems" else NODE_FIELDS)
               for row, _ in rows)
    assert nodes[-1]["can_add_instance"]
    actions = {row["subject"]["settings"]: [action["command"] for action in row["actions"]]
               for row, _ in rows if row["actions"] and "settings" in row["subject"]}
    assert actions == {"initial_conditions": ["solve_preload", "solve_running_start"],
                       "track_geometry": ["replace_track_geometry"],
                       "track_cross_section": ["replace_track_cross_section"],
                       "track_irregularity": ["select_track_irregularity", "generate_track_irregularity",
                                              "import_irregularity_manifest", "import_irregularity_columns"]}
    for row, _ in rows:
        for action in row["actions"]:
            assert is_title(action["title"])
            assert set(action) == ({"command", "title", "note", "fields", "keeps", "previews"}
                                   if "fields" in action else {"command", "title", "parameter", "options"}), action
            assert action.get("note") is None or is_title(action["note"]), action
            assert action.get("keeps", []) == [], action
    assert len({row["key"] for row, _ in rows}) == len(rows), vehicle_name + ": a key repeats"
    outline = service.accepted("get_outline")["result"]["elements"]
    elements = [element_of(row) for row, _ in rows if element_of(row)]
    assert sorted(map(json.dumps, elements)) == sorted(map(json.dumps, [*outline, WORLD_ORIGIN])), vehicle_name
    settings = [row["subject"]["settings"] for row, _ in rows
                if row["subject"] and "settings" in row["subject"]]
    assert sorted(settings) == sorted(SETTINGS_WORDS), vehicle_name
    for row, _ in rows:
        assert (row["title"] is None) == (element_of(row) is not None and element_of(row) != WORLD_ORIGIN), row
        assert row["title"] is None or is_title(row["title"]), row
        assert row["note"] is None or is_title(row["note"]), row
        assert all(set(offer) == {"kind", "fixed_properties"} and offer["kind"] in ELEMENT_KINDS
                   for offer in row["creates"]), row
        # Only the joints row attaches, rigid bodies, and creates nothing.
        if row["key"] == "joints":
            assert row["creates"] == [] and all(body["kind"] == "rigid_body"
                                                for body in row["attaches"]), row
        else:
            assert row["attaches"] == [], row
        if not row["provided"]:
            assert (row["subject"], row["creates"], row["children"]) == (None, [], []), row
            assert row["note"] is not None, row
    # Markers hang under the body they name, contact interfaces under the
    # carrier they name.
    for row, above in rows:
        element = element_of(row)
        if element == WORLD_ORIGIN:
            assert above[-1]["key"] == "world_markers"
            continue
        if element and element["kind"] == "fixed_frame":
            body = service.accepted("get_properties", subject={"element": element})
            body_name = next(prop["value"] for prop in body["result"]["properties"]
                             if prop["name"] == "body_name")
            assert element_of(above[-2]) == {"kind": "rigid_body", "name": body_name}, element
        if element and element["kind"] == "contact_interface":
            assert element_of(above[-1])["kind"] == "contact_carrier", element
    return nodes


def verify_simulation_settings(service_command, templates, gz18, irw, work):
    service = Service(service_command)
    subject = {"settings": "simulation_settings"}
    cores = "core_count"
    budget = "maximum_internal_steps_per_advance"
    rule = "jacobian_increment_rule"
    step = "step_size_seconds"
    duration = "duration_seconds"
    period = "sample_period_seconds"
    frame_period = "frame_period_seconds"
    tolerances = ["relative_tolerance", "generalized_position_absolute_tolerance",
                  "generalized_velocity_absolute_tolerance", "series_force_absolute_tolerance_newtons"]
    force_scales = {"newton.scales.series_force.correction": 0.01, "newton.scales.series_force.residual": 0.02,
                    "newton.scales.series_force.reference": 1e5}

    def values():
        rows = service.accepted("get_properties", subject=subject)["result"]["properties"]
        return {row["name"]: row["value"] for row in rows}

    def edit(name, value):
        return service.accepted("set_property", subject=subject, property=name, value=value)

    def select_for_run(method):
        edit("method", method)
        if method == "newmark":
            for name, value in force_scales.items():
                edit(name, value)
        elif method != "zhai":
            edit("series_force_absolute_tolerance_newtons", 0.25)

    def check(field=None):
        report = service.accepted("check")["result"]
        assert report["passed"] == (field is None), report
        assert [(item["subject"], item["property"]) for item in report["refusals"]] == (
            [] if field is None else [(subject, field)]), report

    for starting_point, expected in [(gz18, [1e-6, 1e-7, 1e-6, 0.1]), (irw, [1e-6, 1e-6, 1e-5, 1e-6])]:
        service.accepted("open_vehicle", **starting_point)
        start = values()
        assert [start[name] for name in tolerances] == expected
        assert start[rule] == "cvode" and start[cores] == "8"
        assert (start[duration], start[period], start[frame_period], start[budget], start["method"]) == (
            "1", "0.0005", "0.05", "1000000", "cvode_bdf2")
        edit("method", "newmark")
        edit("method", "cvode_bdf2")
        assert values() == start

    service.accepted("new_project_from_template", directory=str(templates), name="single_body")
    cube = values()
    assert tolerances[-1] not in cube
    assert cube[frame_period] == "0.05" and cube[cores] == "1"
    assert cube[rule] == "tolerance_ratio"
    edit(rule, "cvode")
    assert values()[rule] == "cvode"
    service.accepted("undo")
    assert values() == cube
    refusal = service.refused("set_property", subject=subject, property=rule, value="unknown")
    assert "cvode" in refusal["message_zh"] and "tolerance_ratio" in refusal["message_zh"]

    invalid = json.loads((templates / "single_body.vehicle_project.json").read_text())
    settings = invalid["run"]["simulation"]
    del settings[cores]
    for value in ("missing", 0, -1, 1.5, "3", None, True, False):
        if value != "missing":
            settings[cores] = value
        (work / "invalid_cores.vehicle_project.json").write_text(json.dumps(invalid))
        refusal = service.refused("open_vehicle_project", directory=str(work), name="invalid_cores")
        for text in (refusal["message"], refusal["message_zh"]):
            assert "run.simulation.core_count" in text, refusal
    settings[cores] = 1
    integration = settings["integration"]
    del integration[rule]

    def refuse_integration(change):
        invalid["run"]["simulation"]["integration"] = {**integration, **change}
        (work / "invalid_rule.vehicle_project.json").write_text(json.dumps(invalid))
        return service.refused("open_vehicle_project", directory=str(work), name="invalid_rule")

    for method in ("cvode_bdf3", "Radau5"):
        refusal = refuse_integration({"method": method})
        expected = f"run.simulation.integration.method: unknown integration method '{method}'"
        assert expected in refusal["message"], refusal
        assert refuse_integration({"method": method, rule: "cvode"}) == refusal

    for change in ({}, {rule: "bad"}, {"method": "radau5", rule: "cvode"}):
        refusal = refuse_integration(change)
        for text in [refusal["message"], refusal["message_zh"]]:
            assert f"run.simulation.integration.{rule}" in text, refusal
            if change.get("method") != "radau5":
                assert "cvode" in text and "tolerance_ratio" in text, refusal

    body = {"kind": "rigid_body", "name": "body"}

    def attach(kind):
        service.accepted("set_attachment", body=body, attachment={"joint": {
            "kind": kind, "name": "support", "properties": {"parent_frame_name": "world", "child_frame_name": "body"}}})

    # A free body's orientation uses a quaternion. Changing the joint changes
    # the visible fields, without populating new ones or erasing hidden ones.
    edit("method", "newmark")
    position = "newton.scales.translation.position_correction"
    rotation = "newton.scales.quaternion.position_correction"
    angle = "newton.scales.angle.position_correction"
    free = values()
    assert free[position] == free[rotation] == 1e-8 and angle not in free
    service.refused("set_property", subject=subject, property=angle, value=1)
    edit(rotation, 3e-8)
    attach("revolute_joint")
    rotor = values()
    assert rotor[angle] is None and position not in rotor and rotation not in rotor
    check(angle)
    edit(angle, 0)
    attach("weld_joint")
    assert not any(name.startswith("newton.scales.") for name in values())
    check()
    service.accepted("undo")
    assert values()[angle] == 0
    service.accepted("redo")
    location = {"directory": str(work), "name": "fixed"}
    service.accepted("save_vehicle_project_as", **location)
    service.accepted("open_vehicle_project", **location)
    edit("method", "cvode_bdf2")
    assert set(tolerances).intersection(values()) == {"relative_tolerance"}
    assert values()[rule] == "cvode"  # No earlier ODE settings in the reopened session.
    service.refused("set_property", subject=subject, property=tolerances[1], value=1)
    attach("prismatic_joint")
    slider = values()
    assert slider[tolerances[1]] is None and slider[tolerances[2]] is None
    check(tolerances[1])
    edit("method", "newmark")
    slider = values()
    assert slider[position] == 1e-8 and rotation not in slider and angle not in slider
    check()
    attach("revolute_joint")
    assert values()[angle] == 0
    check(angle)
    service.accepted("set_attachment", body=body, attachment={"free": True})
    assert values()[rotation] == 3e-8
    check()

    service.accepted("open_vehicle", **gz18)
    edit(rule, "tolerance_ratio")
    original = values()
    changed = [2e-7, 3e-8, 4e-6, 0.25]
    for key, value in zip(tolerances, changed):
        edit(key, value)
    for method in ["cvode_bdf5", "radau5", "cvode_bdf2"]:
        revision = edit("method", method)["revision"]
        current = values()
        assert set(current) == set(original) - ({rule} if method == "radau5" else set())
        assert [current[name] for name in tolerances] == changed
        assert edit("method", method)["revision"] == revision
    rows = service.accepted("get_properties", subject=subject)["result"]["properties"]
    assert not next(row for row in rows if row["name"] == period)["editable"]
    refusal = service.refused("set_property", subject=subject, property=period, value="0.00025")
    assert refusal["property"] == period and "read-only" in refusal["message"], refusal
    for invalid in ("0", "-1", "1.5", "many"):
        refusal = service.refused("set_property", subject=subject, property=cores, value=invalid)
        assert refusal["property"] == cores and "正整数" in refusal["message_zh"], refusal
    edit(cores, "9007199254740993")
    edit(frame_period, "1.000000001")
    check()  # May exceed the duration and need not be a multiple of the output interval.
    before_switch = values()
    edit("method", "newmark")
    initial = values()
    assert initial[period] == before_switch[period] == "0.0005"
    assert initial[step] == "0.0000125" and initial["newton.maximum_iterations"] == "12"
    assert not set(tolerances).intersection(initial)
    for family in ("translation", "angle", "quaternion"):
        for name, expected in zip(("position_correction", "velocity_correction", "acceleration_residual",
                                   "acceleration_reference"), (1e-8, 1e-7, 1e-6, 10)):
            assert initial[f"newton.scales.{family}.{name}"] == expected
    assert all(initial[key] is None for key in force_scales)
    check("newton.scales.series_force.correction")
    service.accepted("undo")
    assert values() == before_switch
    service.accepted("redo")
    assert values() == initial
    # A partially filled draft survives a switch, but edits undone before switching do not.
    edit("newton.scales.series_force.correction", 0)
    edit("newton.scales.series_force.residual", 0.02)
    partial = values()
    edit("method", "zhai")
    edit("method", "newmark")
    assert values() == partial
    edit("newton.scales.series_force.reference", 500)
    service.accepted("undo")
    service.accepted("undo")
    assert values()["method"] == "zhai"
    edit("method", "newmark")
    assert values() == partial
    edit("newton.scales.series_force.correction", 0.01)
    edit("newton.scales.series_force.reference", 1e5)
    edit(duration, "20")
    check(budget)
    preview = service.accepted("get_preview")
    assert preview["result"]["preview"]["project_revision"] == preview["revision"]
    edit(budget, "1600000")
    check()
    edit(step, "0.000012499")  # A shortened terminal step counts too.
    check(budget)
    edit("method", "zhai")
    zhai = values()
    assert set(zhai) == {duration, period, frame_period, cores, budget, "method", step}
    assert zhai[step] == initial[step]
    assert zhai[frame_period] == "1.000000001"
    assert zhai[cores] == "9007199254740993"
    assert zhai[period] == before_switch[period]
    assert zhai[duration] == "20" and zhai[budget] == "1600000"
    check()
    edit(step, "12")  # One full step and a final eight seconds.
    edit(budget, "2")
    check()
    edit(budget, "1")
    check(budget)
    edit(step, "0.000025")
    edit("method", "newmark")
    assert values()[step] == "0.000012499"
    assert all(values()[key] == value for key, value in force_scales.items())
    edit("method", "zhai")
    assert values()[step] == "0.000025"
    edit(step, "0.0000125")
    edit(budget, "1599999")
    check(budget)
    edit("method", "radau5")
    restored = values()
    assert restored["method"] == "radau5" and [restored[name] for name in tolerances] == changed
    assert restored[budget] == "1599999" and restored[duration] == "20"
    check()
    edit("relative_tolerance", -0.125)
    check("relative_tolerance")
    edit("method", "newmark")
    edit("newton.scales.quaternion.velocity_correction", 0.0)
    check("newton.scales.quaternion.velocity_correction")
    edit("newton.scales.quaternion.velocity_correction", 1e-7)
    edit("newton.maximum_iterations", "0")
    check("newton.maximum_iterations")
    edit("newton.maximum_iterations", "12")
    edit(step, "0")
    check(step)
    edit(step, "1.25e-5")
    edit(duration, "-0.000000001")
    check(duration)
    edit(duration, "0.000500001")
    check(duration)
    edit(duration, "9007199.254740993")
    service.refused("set_property", subject=subject, property=duration, value="0.0000000001")
    for invalid in ("1e+-5", "1e--5", "1e+", "1ee2"):
        assert "seconds" in service.refused("set_property", subject=subject, property=duration, value=invalid)["message"]
    assert "non-negative seconds" in service.refused("set_property", subject=subject, property=step, value="-1")["message"]
    assert "non-negative" in service.refused("set_property", subject=subject, property=budget, value="-1")["message"]
    draft = values()
    location = {"directory": str(work), "name": "simulation_draft"}
    service.accepted("save_vehicle_project_as", **location)
    path = work / "simulation_draft.vehicle_project.json"
    stored = json.loads(path.read_text())
    assert stored["run"]["simulation"]["duration_nanoseconds"] == 9007199254740993
    assert stored["run"]["simulation"][cores] == 9007199254740993
    assert stored["run"]["simulation"]["frame_period_nanoseconds"] == 1_000_000_001
    assert stored["run"]["simulation"]["integration"]["step_size_nanoseconds"] == 12500
    edit("method", "cvode_bdf2")
    assert values()["relative_tolerance"] == -0.125  # Save As keeps the session history.
    assert values()[rule] == "tolerance_ratio"
    service.accepted("open_vehicle_project", **location)
    assert values() == draft
    check(duration)
    edit(duration, "1")
    edit("method", "cvode_bdf2")
    assert values()[tolerances[-1]] is None  # Reopening starts a new session.
    check(tolerances[-1])
    # Round-trip the active fields of each method, including its edited numerical parameters.
    for method in ("cvode_bdf2", "cvode_bdf5", "radau5", "newmark", "zhai"):
        select_for_run(method)
        if method.startswith("cvode_"):
            edit(rule, "tolerance_ratio")
        else:
            assert rule not in values()
        if method == "newmark":
            for key in [key for key in values() if key.startswith("newton.scales.")]:
                edit(key, 2 * values()[key])
        elif method == "zhai":
            edit(step, "0.000025")
        else:
            edit("relative_tolerance", 2e-6)
        expected = values()
        service.accepted("save_vehicle_project")
        service.accepted("open_vehicle_project", **location)
        assert values() == expected
        check()
    for method, field, invalid in (
        ("cvode_bdf2", frame_period, "-0.001"),
        ("cvode_bdf2", frame_period, "0"),
        ("cvode_bdf2", "relative_tolerance", -0.1),
        ("radau5", "relative_tolerance", 1e-16),
        ("newmark", "newton.scales.series_force.reference", 0),
        ("zhai", step, "0"),
        ("zhai", budget, "0"),
    ):
        select_for_run(method)
        previous = values()[field]
        edit(field, invalid)
        check(field)
        service.accepted("save_vehicle_project")
        service.accepted("open_vehicle_project", **location)
        assert values()[field] == invalid
        check(field)
        edit(field, previous)
    for method in ("cvode_bdf2", "cvode_bdf5"):
        select_for_run(method)
        edit("relative_tolerance", 0)
        check()
    edit("method", "radau5")
    for relative in (0, 1e-16, 1e-15):
        edit("relative_tolerance", relative)
        check("relative_tolerance")
    edit("relative_tolerance", 2e-15)
    edit("generalized_velocity_absolute_tolerance", 1e308)
    check("generalized_velocity_absolute_tolerance")
    service.finish()


def verify_model_tree_and_settings(service_command, gz18, irw):
    """The model tree of both vehicles, creating through a row's offer, and
    settings read, set and refused through the subject forms."""
    service = Service(service_command)
    service.accepted("open_vehicle", **irw)
    require_model_tree(service, "IRW")

    service.accepted("open_vehicle", **gz18)
    nodes = require_model_tree(service, "GZ18")
    carbody = {"kind": "rigid_body", "name": "carbody"}
    markers = next(child for row, _ in rows_of(nodes) if element_of(row) == carbody
                   for child in row["children"] if child["creates"])
    assert markers["creates"] == [{"kind": "fixed_frame",
                                   "fixed_properties": {"body_name": "carbody"}}]
    offer = markers["creates"][0]
    created = service.accepted("add_element", kind=offer["kind"], name="offered_marker",
                               properties=offer["fixed_properties"])
    assert created["result"] == {"element": {"kind": "fixed_frame", "name": "offered_marker"}}
    nodes = require_model_tree(service, "GZ18 with a marker created through an offer")
    markers = next(child for row, _ in rows_of(nodes) if element_of(row) == carbody
                   for child in row["children"] if child["creates"])
    assert created["result"]["element"] in [element_of(row) for row in markers["children"]]
    service.accepted("undo")

    # Settings through the subject forms.
    gravity = {"settings": "gravity"}
    readings = service.accepted("get_properties", subject=gravity)["result"]["properties"]
    assert [(prop["name"], prop["value_kind"], prop["editable"]) for prop in readings] == [
        (GRAVITY, "number", True)]
    stated = readings[0]["value"]
    before = service.accepted("get_outline")
    edited = service.accepted("set_property", subject=gravity, property=GRAVITY, value=9.8)
    assert edited["result"] == {"subject": gravity}
    assert (edited["revision"], edited["can_undo"], edited["has_unsaved_changes"]) == (
        before["revision"] + 1, True, True)
    assert service.accepted("get_properties", subject=gravity)["result"]["properties"][0][
        "value"] == 9.8
    service.accepted("undo")
    assert service.accepted("get_properties", subject=gravity)["result"]["properties"][0][
        "value"] == stated
    service.accepted("set_property", subject=gravity, property=GRAVITY, value=0)
    require_check_refusal(service, None, "magnitude must be finite and positive",
                          chinese="重力加速度必须是有限的正数，现在是 0.000000 m/s²。")
    service.accepted("undo")

    wheel = {"settings": "wheel"}
    radius = "nominal_rolling_radius_meters"
    service.accepted("set_property", subject=wheel, property=radius, value=0.45)
    # With their centres where they were, the larger wheels reach 30 mm into the rails, more than
    # SIMPACK's 2 mm of rail shift can carry: a run is refused, and the preview draws them.
    refusals = service.accepted("check")["result"]["refusals"]
    assert refusals and all("do not reach the target" in refusal["message"] for refusal in refusals)
    preview = service.accepted("get_preview")["result"]["preview"]
    assert preview["wheels"] and all(drawn["nominal_rolling_radius_meters"] == 0.45
                                     for drawn in preview["wheels"])

    identity = {"settings": "vehicle_identity"}
    refusal = service.refused("set_property", subject=identity, property="vehicle_name",
                              value="renamed")
    assert refusal["subject"] == identity and refusal["property"] == "vehicle_name"
    names = service.accepted("get_properties", subject=identity)["result"]["properties"]
    assert [(prop["name"], prop["value_kind"], prop["editable"]) for prop in names] == [
        ("vehicle_name", "text", False), ("mechanical_definition_identifier", "text", False)]
    refusal = service.refused("set_property", subject={"settings": "contact_computation"},
                              property="profile_origin_mode", value="sideways")
    assert refusal["subject"] == {"settings": "contact_computation"}
    assert refusal["property"] == "profile_origin_mode"
    refusal = service.refused("get_properties", subject={"settings": "colour"})
    assert refusal["subject"] is None
    service.finish()


def verify_preload_and_running_start(service_command, gz18):
    """Both solves overwrite the stated values as one edit each, or say what was not reached."""
    service = Service(service_command)
    service.accepted("open_vehicle", **gz18)

    def value_of(subject, name):
        readings = service.accepted("get_properties", subject=subject)["result"]["properties"]
        return next(prop["value"] for prop in readings if prop["name"] == name)

    spring = {"element": {"kind": "translational_spring_damper", "name": "front_left_air_spring"}}
    preload = "initial_state.force_on_reference_end_in_reference_frame_newtons"
    stated = value_of(spring, preload)
    service.accepted("set_property", subject=spring, property=preload, value=[0.0, 0.0, 0.0])
    solved = service.accepted("solve_preload")
    def left_over(result):
        linear, angular = result["report"]
        assert (linear["title"]["zh"], angular["title"]["zh"]) == ("最大剩余平动加速度", "最大剩余转动加速度")
        return [re.fullmatch(rf"(\S+) {unit}, (\S+)", line["text"]).groups()
                for line, unit in ((linear, "m/s²"), (angular, "rad/s²"))]

    assert solved["revision"] == 2 and all(float(amount) < 1e-9 for amount, _ in left_over(solved["result"]))
    assert math.dist(value_of(spring, preload), stated) < 1e-6
    solved = service.accepted("solve_running_start", speed_meters_per_second=16.6666667)
    assert (solved["result"], solved["revision"]) == ({}, 3)
    assert service.accepted("check")["result"]["passed"]

    assert "positive speed" in service.refused("solve_running_start",
                                               speed_meters_per_second=0)["message"]
    service.refused("solve_running_start")
    carbody = {"element": {"kind": "rigid_body", "name": "carbody"}}
    service.accepted("set_property", subject=carbody, value=[0.0, 2.0, 0.0],
                     property="center_of_mass_in_body_frame_meters")
    refusal = service.refused("solve_preload")
    assert refusal["message"].endswith("本次求得的车轮支承力未全部满足受压要求。工程未修改。")
    assert (refusal["subject"], refusal["property"]) == (None, None)
    assert service.accepted("get_outline")["revision"] == 4

    # Without vertical springs in front, the car body starts to turn about the rear ones, 15.7 m
    # behind. All else is solved all the same.
    service.accepted("undo")
    for name in ("front_left", "front_right"):
        unsprung = {"element": {"kind": "translational_spring_damper", "name": name + "_air_spring"}}
        service.accepted("set_property", subject=unsprung, property="stiffness_newtons_per_meter", value=[1e5, 1e5, 0])
        service.accepted("set_property", subject=unsprung, property=preload, value=[0.0, 0.0, 0.0])
    (fall, falling), (turn, turning) = left_over(service.accepted("solve_preload")["result"])
    assert falling == "front_carbody_interface_body" and "carbody" in turning
    assert float(fall) > 1 and math.isclose(float(fall), 15.7 * float(turn), rel_tol=0.01)

    # The components an element keeps are named where the preloads are calculated.
    for axes in ("x", "y", "z", "xy", "xz", "yz", "xyz", "none"):
        service.accepted("set_property", subject=spring, value=axes,
                         property="initial_state.components_kept_by_preload")
        keeps = {action["command"]: action["keeps"]
                 for row, _ in rows_of(service.accepted("get_model_tree")["result"]["nodes"])
                 if row["key"] == "initial_conditions" for action in row["actions"]}
        named = [f"front_left_air_spring ({', '.join(axes.upper())})"] if axes != "none" else []
        assert keeps == {"solve_preload": named, "solve_running_start": []}, keeps

    # A definition states no run, so that nothing is solved for the vehicle it describes.
    definition = Path(gz18["vehicle_definition_path"]).parent / "subsystem.json"
    service.accepted("open_vehicle_project", file=str(definition))
    for solve in ({"command": "solve_preload"},
                  {"command": "solve_running_start", "speed_meters_per_second": 20}):
        assert "gravitational acceleration" in service.refused(**solve)["message"]
    service.finish()


def verify_attachments(service_command, gz18, irw):
    """How rigid bodies are attached, through commands alone: the attachment
    described with the rigid body kind and read with a body's properties, the
    joints row's bodies to attach, a free body hung on a joint, a hanging one
    made free and a body created with a joint, each one edit passing the
    check, and refusals naming the body or the joint and its property."""
    service = Service(service_command)
    service.accepted("open_vehicle", **gz18)
    kinds = service.accepted("describe_element_kinds")["result"]["element_kinds"]
    described = {kind["kind"]: [prop["name"] for prop in kind["properties"]] for kind in kinds}
    attachment_kinds = [kind["kind"] for kind in kinds if kind["attachment"] is not None]
    assert attachment_kinds == ["rigid_body"], attachment_kinds
    description = kinds[0]["attachment"]
    assert WORLD_ORIGIN in description["frames_it_can_be_held_at"]
    assert description == {
        "frames_it_can_be_held_at": description["frames_it_can_be_held_at"],
        "title": {"en": "Attachment", "zh": "挂接"},
        "free_title": {"en": "6 DOF", "zh": "六自由度"},
        "joint_title": {"en": "Joint", "zh": "铰"},
        "held_at_title": {"en": "Held at", "zh": "挂接在"},
        "joint_kinds": JOINT_KINDS, "body_end_property": "child_frame_name",
        "other_end_property": "parent_frame_name",
        "free_only_properties": FREE_ONLY_PROPERTIES}, description
    assert all(name in described["rigid_body"] for name in description["free_only_properties"])
    assert all({description["body_end_property"], description["other_end_property"]} <=
               set(described[kind]) for kind in JOINT_KINDS)

    def body(name):
        return {"kind": "rigid_body", "name": name}

    def reading_of(subject):
        result = service.accepted("get_properties", subject=subject)["result"]
        assert set(result) == {"properties", "attachment", "can_remove"}, result
        assert result["can_remove"] == ("element" in subject)
        return result

    def attachment_of(name):
        attachment = reading_of({"element": body(name)})["attachment"]
        assert set(attachment) == ATTACHMENT_FIELDS, attachment
        assert is_title(attachment["summary"]), attachment
        assert attachment["note"] is None or is_title(attachment["note"]), attachment
        assert attachment["frames_on_body"][0] == body(name), attachment
        assert all(frame["kind"] in ("rigid_body", "fixed_frame", "angle_driven_frame")
                   for frame in attachment["frames_on_body"] +
                   attachment["frames_it_can_be_held_at"]), attachment
        return attachment

    def values_of(name):
        return {prop["name"]: prop["value"]
                for prop in reading_of({"element": body(name)})["properties"]}

    def outline_elements():
        return service.accepted("get_outline")["result"]["elements"]

    # As GZ18's file has it: the car body moves freely and can take a joint;
    # an axlebox carrier hangs on its pivot, held at the pivot's parent end,
    # which the summary does not name. Only a rigid body has an attachment.
    car_body = attachment_of("carbody")
    assert (car_body["summary"], car_body["note"], car_body["joint"], car_body["held_at"],
            car_body["can_become_free"], car_body["can_take_joint"]) == (
        {"en": "6 DOF", "zh": "六自由度"}, None, None, None, False,
        True), car_body
    carrier = "front_leading_right_axlebox_carrier"
    pivot = {"kind": "revolute_joint", "name": carrier + "_pivot"}
    held_at = carrier + "_pivot_wheelset_side_attachment"
    carrier_attachment = attachment_of(carrier)
    assert (carrier_attachment["summary"], carrier_attachment["joint"],
            carrier_attachment["held_at"], carrier_attachment["note"],
            carrier_attachment["can_become_free"], carrier_attachment["can_take_joint"]) == (
        {"en": "Hangs on a joint", "zh": "由铰挂接"}, pivot,
        {"kind": "fixed_frame", "name": held_at}, None, True, True), carrier_attachment
    assert body("carbody") in carrier_attachment["frames_it_can_be_held_at"]
    assert body(carrier) not in carrier_attachment["frames_it_can_be_held_at"]
    assert reading_of({"element": pivot})["attachment"] is None
    assert reading_of({"settings": "gravity"})["attachment"] is None

    # The joints row attaches every body the file states free.
    nodes = require_model_tree(service, "GZ18")
    vehicle_file = json.loads(Path(gz18["vehicle_definition_path"]).read_text())
    attaches = next(row["attaches"] for row in nodes if row["key"] == "joints")
    assert attaches == [body(stated["name"]) for stated in vehicle_file["rigid_bodies"]
                        if stated["moves_freely_in_world"]], attaches

    # The front bogie frame hung on the car body by a weld: one edit, after
    # which its joint determines its pose and the check passes.
    bogie = "front_bogie_frame"
    weld = {"kind": "weld_joint", "name": "front_bogie_frame_weld"}
    before = service.accepted("get_outline")
    hung = service.accepted("set_attachment", body=body(bogie), attachment={"joint": {
        "kind": weld["kind"], "name": weld["name"],
        "properties": {"parent_frame_name": "carbody", "child_frame_name": bogie}}})
    assert hung["result"] == {"joint": weld}, hung
    assert (hung["revision"], hung["can_undo"]) == (before["revision"] + 1, True), hung
    hung_attachment = attachment_of(bogie)
    assert (hung_attachment["joint"], hung_attachment["held_at"]) == (weld, body("carbody"))
    assert all(name not in values_of(bogie) for name in FREE_ONLY_PROPERTIES)
    assert service.accepted("check")["result"]["passed"]
    service.accepted("undo")
    assert attachment_of(bogie)["joint"] is None and weld not in outline_elements()

    # The axlebox carrier made free: its pivot is gone, its initial position is zero, and the check passes.
    freed = service.accepted("set_attachment", body=body(carrier), attachment={"free": True})
    assert freed["result"] == {"joint": None}, freed
    assert pivot not in outline_elements()
    assert values_of(carrier)[POSITION] == [0.0, 0.0, 0.0]
    assert values_of(carrier)[ORIENTATION] == {"matrix_rows": IDENTITY_ROWS,
                                                      "roll_pitch_yaw_radians": [0.0, 0.0, 0.0]}
    assert service.accepted("check")["result"]["passed"]
    service.accepted("undo")
    assert attachment_of(carrier)["joint"] == pivot

    # A rigid body created hanging on a revolute joint on the car body, the
    # joint's end on the body left out: one edit, which one undo takes back.
    box = body("hung_box")
    hinge = {"kind": "revolute_joint", "name": "hung_box_hinge"}
    before = service.accepted("get_outline")
    created = service.accepted("add_element", kind="rigid_body", name=box["name"], properties={
        "mass_kilograms": 10.0,
        "inertia_moments_about_center_of_mass_kilogram_square_meters": [1.0, 1.0, 1.0]},
                               attachment={"joint": {"kind": hinge["kind"], "name": hinge["name"],
                                                     "properties": {"parent_frame_name": "carbody"}}})
    assert created["result"] == {"element": box}, created
    assert created["revision"] == before["revision"] + 1, created
    box_attachment = attachment_of(box["name"])
    assert (box_attachment["joint"], box_attachment["held_at"]) == (hinge, body("carbody"))
    hinge_values = {prop["name"]: prop["value"]
                    for prop in reading_of({"element": hinge})["properties"]}
    assert (hinge_values["parent_frame_name"], hinge_values["child_frame_name"]) == (
        "carbody", box["name"])
    assert service.accepted("check")["result"]["passed"]
    service.accepted("undo")
    assert box not in outline_elements() and hinge not in outline_elements()

    # Refusals, each changing nothing: a joint name already taken names the
    # joint and its name; a body created without an attachment names the body;
    # an attachment on another kind and a joint created through add_element
    # name that element.
    before = service.accepted("get_outline")
    clashing_joint = {"joint": {"kind": pivot["kind"], "name": pivot["name"],
                                "properties": {"parent_frame_name": "carbody"}}}
    refusal = service.refused("add_element", kind="rigid_body", name="clashing_box",
                              properties={}, attachment=clashing_joint)
    assert (refusal["subject"], refusal["property"]) == ({"element": pivot}, "name"), refusal
    refusal = service.refused("set_attachment", body=body(bogie), attachment={"joint": {
        "kind": pivot["kind"], "name": pivot["name"],
        "properties": {"parent_frame_name": "carbody", "child_frame_name": bogie}}})
    assert (refusal["subject"], refusal["property"]) == ({"element": pivot}, "name"), refusal
    refusal = service.refused("add_element", kind="rigid_body", name="unattached_box",
                              properties={})
    assert (refusal["subject"], refusal["property"]) == ({"element": body("unattached_box")},
                                                         None), refusal
    marker = {"kind": "fixed_frame", "name": "attached_marker"}
    refusal = service.refused("add_element", kind=marker["kind"], name=marker["name"],
                              properties={"body_name": "carbody"}, attachment={"free": True})
    assert (refusal["subject"], refusal["property"]) == ({"element": marker}, None), refusal
    lone_weld = {"kind": "weld_joint", "name": "lone_weld"}
    refusal = service.refused("add_element", kind=lone_weld["kind"], name=lone_weld["name"],
                              properties={"parent_frame_name": "carbody",
                                          "child_frame_name": bogie})
    assert (refusal["subject"], refusal["property"]) == ({"element": lone_weld}, None), refusal
    after = service.accepted("get_outline")
    assert (after["revision"], after["result"]) == (before["revision"], before["result"])

    # An IRW wheel's pivot is named by its contact interface: the wheel is
    # refused becoming free, the refusal naming the interface.
    service.accepted("open_vehicle", **irw)
    contact_record = json.loads(Path(irw["contact_record_path"]).read_text())
    interface = next(declared for declared in contact_record["declaration"]["interfaces"]
                     if declared["independent_wheel_revolute_joint_name"])
    wheel = body(interface["wheel_body_name"])
    refusal = service.refused("set_attachment", body=wheel, attachment={"free": True})
    assert (refusal["subject"], refusal["property"]) == ({"element": wheel}, None), refusal
    assert f"contact interface '{interface['interface_name']}'" in refusal["message"], refusal
    service.finish()


def verify_project_track(service_command, vehicle, work_directory):
    service = Service(service_command)
    service.accepted("open_vehicle", **vehicle)
    def line_length():
        fields = service.accepted("get_properties", subject={"settings": "track_geometry"})["result"]["properties"]
        length = fields[0]
        assert length["name"] == "length_meters" and not length["editable"]
        return length["value"]
    def preview():
        return service.accepted("get_preview")["result"]["preview"]
    def checked():
        assert service.accepted("check")["result"]["passed"]
        return preview()
    def body_subject(name):
        return {"element": {"kind": "rigid_body", "name": name}}
    def position_of(name):
        fields = service.accepted("get_properties", subject=body_subject(name))["result"]["properties"]
        return next(field["value"] for field in fields if field["name"] == POSITION)
    def set_station(name, station):
        service.accepted("set_property", subject=body_subject(name), property=POSITION,
                         value=[station, *position_of(name)[1:]])
    def drawn(scene, name):
        return next(body for body in scene["rigid_bodies"] if body["element"]["name"] == name)
    original = checked()
    original_length = line_length()
    set_station("carbody", 300)
    moved = checked()
    assert drawn(moved, "carbody") != drawn(original, "carbody")
    assert drawn(moved, "front_bogie_frame") == drawn(original, "front_bogie_frame")
    set_station("front_bogie_frame", 307.85)
    straight = checked()
    assert drawn(straight, "front_bogie_frame") != drawn(moved, "front_bogie_frame")
    assert drawn(straight, "carbody") == drawn(moved, "carbody")
    assert straight["grid_frame"] != moved["grid_frame"]
    service.accepted("undo")
    assert checked()["rigid_bodies"] == moved["rigid_bodies"]
    service.accepted("redo")
    curve = Path(vehicle["track_geometry_path"]).with_name("r300_centerline_superelevation_1100m.json")
    service.accepted("replace_track_geometry", track_geometry_path=str(curve))
    curved = checked()
    assert line_length() == sum(segment["length_meters"] for segment in
                                json.loads(curve.read_text())["curvature_profile"]["segments"])
    assert curved["rigid_bodies"] != straight["rigid_bodies"]
    assert curved["path_frames"] != straight["path_frames"]
    service.accepted("undo")
    restored = checked()
    assert line_length() == original_length
    assert restored["rigid_bodies"] == straight["rigid_bodies"]
    assert restored["path_frames"] == straight["path_frames"]
    service.accepted("redo")
    good = checked()

    invalid = json.loads(curve.read_text())
    invalid["station_node_spacing_meters"] = -1.0
    invalid_file = work_directory / "invalid_geometry.json"
    invalid_file.write_text(json.dumps(invalid))
    service.accepted("replace_track_geometry", track_geometry_path=str(invalid_file))
    report = service.accepted("check")
    assert not report["result"]["passed"] and "spacing" in report["result"]["refusals"][0]["message"]
    assert preview() == good and good["project_revision"] < report["revision"]

    location = {"directory": str(work_directory), "name": "unfinished_line"}
    service.accepted("save_vehicle_project_as", **location)
    saved = json.loads((work_directory / "unfinished_line.vehicle_project.json").read_text())
    assert saved["run"]["track"]["geometry"] == invalid
    library_section = Path(vehicle["track_cross_section_path"])
    section = json.loads(library_section.read_text())
    profile_file = library_section.parent / section.pop("rail_profile_path")
    section["rail_profile"] = json.loads(profile_file.read_text())
    assert saved["run"]["track"]["cross_section"] == section
    saved_stations = {body["body_name"]: body["position_meters"]["x"]
                      for body in saved["model"]["initial_state"]["free_bodies"]}
    assert (saved_stations["carbody"], saved_stations["front_bogie_frame"]) == (300, 307.85)
    assert saved["model"]["initial_state"]["reference_frame"] == "track"
    service.accepted("open_vehicle_project", **location)
    assert (position_of("carbody")[0], position_of("front_bogie_frame")[0]) == (300, 307.85)
    assert service.accepted("check")["result"]["refusals"] == report["result"]["refusals"]
    assert preview() is None
    # A hand edit changes the line summary even on an unfinished draft and survives reopening.
    length = line_length()
    first_segment = {"sequence": {"group": "curvature_profile", "table": "segments", "index": 0}}
    service.accepted("set_property", subject=first_segment, property="length_meters",
                     value=invalid["curvature_profile"]["segments"][0]["length_meters"] + 7.5)
    assert line_length() == length + 7.5
    service.accepted("save_vehicle_project")
    service.accepted("open_vehicle_project", **location)
    assert line_length() == length + 7.5

    # Rails of another name: a run shifts them for the loads all the same, and the project
    # records no rail offset of its own.
    assert list(saved["run"]["wheel_rail_contact"]) == ["parameters"]
    saved["run"]["track"]["geometry"] = json.loads(curve.read_text())
    saved["run"]["track"]["cross_section"]["rail_profile"]["profile_identifier"] = "another_rail"
    (work_directory / "unfinished_line.vehicle_project.json").write_text(json.dumps(saved))
    service.accepted("open_vehicle_project", **location)
    assert service.accepted("check")["result"]["passed"]
    service.accepted("save_vehicle_project")
    reopened = json.loads((work_directory / "unfinished_line.vehicle_project.json").read_text())
    assert list(reopened["run"]["wheel_rail_contact"]) == ["parameters"]
    service.finish()


def verify_free_body_properties(service_command, gz18, work_directory):
    """A free body's position, attachments and mechanical references."""
    service = Service(service_command)
    service.accepted("open_vehicle", **gz18)
    car_body = {"kind": "rigid_body", "name": "carbody"}

    # Track station is a position. The velocity component along the track is longitudinal.
    kinds = service.accepted("describe_element_kinds")["result"]["element_kinds"]
    body_fields = {prop["name"]: prop for prop in kinds[0]["properties"]}
    assert [axis["zh"] for axis in body_fields[POSITION]["component_titles"]] == ["里程", "横向", "竖向"]
    assert [axis["zh"] for axis in body_fields[VELOCITY]["component_titles"]] == ["纵向", "横向", "竖向"]
    assert [axis["zh"] for axis in body_fields[ANGULAR_VELOCITY]["component_titles"]] == ["X 轴", "Y 轴", "Z 轴"]

    # The car body takes a joint like any free body: hung on the front bogie
    # frame by a weld, then undone.
    attachment = service.accepted("get_properties", subject={"element": car_body})["result"][
        "attachment"]
    assert (attachment["note"], attachment["can_take_joint"]) == (None, True), attachment
    weld = {"kind": "weld_joint", "name": "carbody_weld"}
    hung = service.accepted("set_attachment", body=car_body, attachment={"joint": {
        "kind": weld["kind"], "name": weld["name"],
        "properties": {"parent_frame_name": "front_bogie_frame", "child_frame_name": "carbody"}}})
    assert hung["result"] == {"joint": weld}, hung
    service.accepted("undo")

    # The car body is removed with what goes with it, as asked beforehand, and
    # one undo brings everything back.
    opened_outline = service.accepted("get_outline")["result"]["elements"]
    consequences = service.accepted("get_removal_consequences", element=car_body)["result"]
    assert car_body in consequences["removed_elements"], consequences
    removed = service.accepted("remove_element", element=car_body)
    assert removed["result"] == consequences, removed
    remaining = service.accepted("get_outline")["result"]["elements"]
    assert remaining == [element for element in opened_outline
                         if element not in consequences["removed_elements"]]
    service.accepted("undo")
    assert service.accepted("get_outline")["result"]["elements"] == opened_outline

    # Renamed, it leaves a project that passes its check.
    renamed = service.accepted("set_property", subject={"element": car_body}, property="name",
                               value="carbody_renamed")
    assert renamed["result"] == {"subject": {"element": {"kind": "rigid_body",
                                                         "name": "carbody_renamed"}}}
    assert service.accepted("check")["result"]["passed"]
    service.accepted("undo")

    # A project file whose station layout still names a reference body is
    # refused on opening, naming the key, and the open session stays.
    projects = work_directory / "vehicle_projects_with_a_layout_reference_body"
    projects.mkdir()
    service.accepted("save_vehicle_project_as", directory=str(projects), name="layout_reference_body")
    project_path = projects / "layout_reference_body.vehicle_project.json"
    document = json.loads(project_path.read_text())
    document["model"]["vehicle_definition"]["mechanical_track_station_layout"]["reference_body_name"] = (
        "carbody")
    project_path.write_text(json.dumps(document, indent=2) + "\n")
    before = service.accepted("get_outline")
    refusal = service.refused("open_vehicle_project", directory=str(projects),
                              name="layout_reference_body")
    assert ("$.model.vehicle_definition.mechanical_track_station_layout.reference_body_name"
            in refusal["message"]), refusal
    after = service.accepted("get_outline")
    assert (after["revision"], after["result"]) == (before["revision"], before["result"])
    service.finish()


def verify_new_project_from_template(service_command, templates, work_directory):
    """A new project started from the single rigid body's template: a session
    without a project file over one free cube of 1 m and 1 kg resting on the
    ground plane, which passes its check, has no contact record, refuses Save
    and is saved as a project that opens equal; a template that is no project
    name, is not there or is no project file refused, the open session
    staying; and a marker and a second body hung on a revolute joint added to
    it, the check still passing. The template itself is never written."""
    template_path = templates / "single_body.vehicle_project.json"
    template_bytes = template_path.read_bytes()
    service = Service(service_command)
    single_body = {"directory": str(templates), "name": "single_body"}
    started = service.accepted("new_project_from_template", **single_body)
    assert started["result"] == {} and session_of(started) == (0, False, False, False), started
    assert service.accepted("get_session")["result"] == {"open": True,
                                                         "vehicle_project_file": None}

    outline = service.accepted("get_outline")["result"]
    body = {"kind": "rigid_body", "name": "body"}
    assert outline == {"vehicle_name": "single_body", "elements": [body, {"kind": "visual_box", "name": "body_cube"}],
                       "element_groups": [],
                       "contact_record_present": False}, outline
    reading = service.accepted("get_properties", subject={"element": body})["result"]
    values = {prop["name"]: prop["value"] for prop in reading["properties"]}
    assert (reading["attachment"]["summary"], reading["attachment"]["joint"]) == (
        {"en": "6 DOF", "zh": "六自由度"}, None), reading["attachment"]
    assert values == {
        "name": "body", "mass_kilograms": 1.0,
        "center_of_mass_in_body_frame_meters": [0.0, 0.0, 0.0],
        "inertia_moments_about_center_of_mass_kilogram_square_meters": [1.0 / 6.0] * 3,
        "inertia_products_about_center_of_mass_kilogram_square_meters": [0.0, 0.0, 0.0],
        POSITION: [0.0, 0.0, -0.5],
        ORIENTATION: {"matrix_rows": IDENTITY_ROWS,
                      "roll_pitch_yaw_radians": [0.0, 0.0, 0.0]},
        VELOCITY: [0.0, 0.0, 0.0], ANGULAR_VELOCITY: [0.0, 0.0, 0.0]}, values
    velocity = next(prop for prop in reading["properties"] if prop["name"] == VELOCITY)
    assert [axis["zh"] for axis in velocity["component_titles"]] == ["X 轴", "Y 轴", "Z 轴"]
    initial = {"settings": "initial_conditions"}
    fields = service.accepted("get_properties", subject=initial)["result"]["properties"]
    assert [(prop["name"], prop["editable"]) for prop in fields] == [
        ("reference_frame", False), ("load_condition_identifier", True)]
    assert fields[0]["value"] == "world"
    service.refused("set_property", subject=initial, property="load_condition_identifier",
                    value="not an identifier")
    gravity = service.accepted("get_properties", subject={"settings": "gravity"})["result"]
    assert gravity["properties"][0]["value"] == 9.81, gravity
    check = service.accepted("check")["result"]
    assert check["passed"], check
    assert service.accepted("get_preview")["result"]["preview"]["grid_frame"] is None
    nodes = service.accepted("get_model_tree")["result"]["nodes"]
    wheel_rail = next(node for node in nodes
                      if node["title"]["en"] == "Wheel-rail")
    assert wheel_rail["children"] == [] and wheel_rail["note"] == {"en": "Not configured", "zh": "未配置"}, wheel_rail
    track = next(node for node in nodes if node["key"] == "track")
    assert track["children"] == [] and track["note"] == wheel_rail["note"]
    geometry = service.accepted("get_visual_geometry")["result"]
    assert [part["body"] for part in geometry["parts"]] == [body], geometry
    assert geometry["wheel_sections"] == [] and not geometry["problems"], geometry
    consequence = service.accepted("get_removal_consequences", element=geometry["parts"][0]["element"])
    assert is_title(consequence["result"]["note"])

    # Save needs a project file; Save As names the project, which then opens
    # as it was saved, under the name given.
    refusal = service.refused("save_vehicle_project")
    assert (refusal["subject"], refusal["property"]) == (None, None), refusal
    projects = work_directory / "projects_started_from_a_template"
    projects.mkdir()
    saved = {"directory": str(projects), "name": "my_cube"}
    service.accepted("save_vehicle_project_as", **saved)
    as_saved = everything_read_of(service)
    assert as_saved["outline"]["vehicle_name"] == "my_cube", as_saved["outline"]
    service.accepted("new_project_from_template", **single_body)
    service.accepted("open_vehicle_project", **saved)
    assert service.accepted("get_session")["result"] == {"open": True,
                                                         "vehicle_project_file": saved}
    assert everything_read_of(service) == as_saved

    # A template that cannot be read is refused, and the open session stays.
    not_a_project = work_directory / "templates_that_are_no_project_files"
    not_a_project.mkdir()
    (not_a_project / "single_body.vehicle_project.json").write_text('{"parts": []}\n')
    def open_session():
        outline = service.accepted("get_outline")
        return (service.accepted("get_session")["result"], session_of(outline), outline["result"])

    before = open_session()
    for arguments, named in (({**single_body, "name": "single body"}, "'single body'"),
                             ({**single_body, "directory": str(work_directory)},
                              str(work_directory / "single_body.vehicle_project.json")),
                             ({**single_body, "directory": str(not_a_project)}, "$.parts")):
        refusal = service.refused("new_project_from_template", **arguments)
        assert (refusal["subject"], refusal["property"]) == (None, None), refusal
        assert named in refusal["message"], refusal
        assert open_session() == before, arguments

    # Built on: a marker on the body, and a second body hung on it there by a
    # revolute joint; the check still passes.
    service.accepted("new_project_from_template", **single_body)
    service.accepted("add_element", kind="fixed_frame", name="body_top", properties={
        "body_name": "body", "position_in_body_frame_meters": [0.0, 0.0, -0.5]})
    service.accepted("add_element", kind="rigid_body", name="second_body", properties={
        "mass_kilograms": 1.0,
        "inertia_moments_about_center_of_mass_kilogram_square_meters": [0.1, 0.1, 0.1]},
                     attachment={"joint": {"kind": "revolute_joint", "name": "hinge",
                                           "properties": {"parent_frame_name": "body_top"}}})
    assert service.accepted("check")["result"]["passed"]
    service.finish()
    assert template_path.read_bytes() == template_bytes, "the template was written"


def verify_prescribed_force(service_command, templates, directory):
    service = Service(service_command)
    project = json.loads((templates / "single_body.vehicle_project.json").read_text())
    points = [dict(time_seconds=-1, value=2), dict(time_seconds=.1000000003, value=-3)]
    curve = dict(interpolation="smooth_step5", points=points)
    push = dict(kind="prescribed_force", name="push", reference_frame_name="world",
                opposite_frame_name="body", direction_in_reference_frame=dict(x=1, y=0, z=0),
                force_newtons=curve)
    bias = dict(push, name="bias", force_newtons=1)
    project["model"]["vehicle_definition"]["force_elements"] = [push, bias]
    location = dict(directory=str(directory), name="loads")
    path = directory / "loads.vehicle_project.json"
    path.write_text(json.dumps(project))
    subject = dict(element=dict(kind=push["kind"], name="push"))

    def check_curve():
        service.accepted("open_vehicle_project", **location)
        fields = service.accepted("get_properties", subject=subject)["result"]["properties"]
        field = next(p for p in fields if p["name"] == "force_newtons")
        require_description(field)
        assert field["editable"] and field["value_kind"] == "time_value" and field["value"] == curve
        assert service.accepted("check")["result"]["passed"]

    check_curve()
    before = service.accepted("get_properties", subject=subject)
    fields = {field["name"]: field for field in before["result"]["properties"]}
    assert fields["reference_frame_name"]["title"] == dict(en="Direction frame", zh="方向坐标系")
    assert fields["opposite_frame_name"]["title"] == dict(en="Application frame", zh="作用点坐标系")
    assert fields["direction_in_reference_frame"]["title"] == dict(
        en="Vector in direction frame", zh="方向坐标系中的向量")

    # One pixel still includes the original nodes and both narrow transitions.
    pulse = dict(interpolation="smooth_step5", points=[
        dict(time_seconds=t, value=f) for t, f in [(0, 0), (.1, 30), (.3, 30), (.4, 0)]])
    preview = dict(**subject["element"], property="force_newtons", value=pulse, pixel_width=1, range=None)
    plot = service.accepted("preview_time_value", **preview)["result"]
    assert near(plot["values"], [[0, 0], [.05, 15], [.1, 30], [.2, 30], [.3, 30], [.35, 15], [.4, 0]])
    assert plot["nodes"] == [[0, 0], [.1, 30], [.3, 30], [.4, 0]]
    assert not plot["derivative_segments"] and not plot["derivative_endpoints"]
    service.accepted("preview_time_value", **dict(preview, pixel_width=4096))
    for change in (dict(property="reference_frame_name"), dict(range=[.4, .4]), dict(pixel_width=0),
                   dict(pixel_width=4097), dict(value={"constant_value": 2}),
                   dict(value=dict(curve, points=points[::-1]))):
        reason = service.refused("preview_time_value", **dict(preview, **change))
        assert reason["message_zh"] and reason["subject"] == subject, reason
    after = service.accepted("get_properties", subject=subject)
    assert session_of(after) == session_of(before) and after["result"] == before["result"]

    service.accepted("add_element", kind="fixed_frame", name="offset", properties={
        "body_name": "body", "position_in_body_frame_meters": [.3, 0, -.2]})
    service.accepted("add_element", kind="rigid_body", name="carrier", properties={
        "mass_kilograms": 1, "inertia_moments_about_center_of_mass_kilogram_square_meters": [1, 1, 1]},
                     attachment={"free": True})
    service.accepted("set_property", subject=subject, property="opposite_frame_name", value="offset")
    for reference in ("world", "carrier"):
        if reference != "world":
            service.accepted("set_property", subject=subject, property="reference_frame_name", value=reference)
        assert service.accepted("check")["result"]["passed"]
        drawing, = (d for d in service.accepted("get_preview")["result"]["preview"]["force_elements"]
                    if d["element"]["name"] == "push")
        for end in ("reference", "opposite"):
            assert near(drawing[end + "_end_in_drawing_frame_meters"], [.3, 0, -.7])
    check_curve()
    error = service.refused("set_property", subject=subject, property="force_newtons", value=2)
    assert all(word in error["message_zh"] for word in ("定向力“push”", "力（force_newtons）", "确认")), error
    error = service.refused("set_property", subject=subject, property="force_newtons",
                            value=dict(curve, constant_value=2))
    assert "constant_value" in error["message"] and "单独" in error["message_zh"], error
    service.accepted("set_property", subject=subject, property="force_newtons", value={"constant_value": 2})
    service.accepted("undo")
    restored = service.accepted("get_properties", subject=subject)
    assert next(p["value"] for p in restored["result"]["properties"] if p["name"] == "force_newtons") == curve
    assert restored["can_redo"]
    service.accepted("set_property", subject=dict(element=dict(kind=push["kind"], name="bias")),
                     property="force_newtons", value=4)
    service.accepted("save_vehicle_project")
    assert json.loads(path.read_text())["model"]["vehicle_definition"]["force_elements"] == [
        push, dict(bias, force_newtons=4)]
    check_curve()
    before = service.accepted("get_properties", subject=subject)
    error = service.refused("add_element", kind=push["kind"], name="another",
                            properties=dict(force_newtons={"constant_value": 2}))
    assert "constant_value" in error["message_zh"] and "another" in error["message_zh"]
    for invalid, field, chinese in [
        (dict(curve, interpolation="other"), "interpolation", "插值"),
        (dict(points=points), "interpolation", "缺少"),
        (dict(curve, extra=1), "extra", "未知字段"),
        (dict(curve, points=[points[0], {}]), "row 2", "第 2 行"),
        (dict(curve, points=[dict(points[0], extra=1)]), "row 1", "第 1 行"),
        (dict(curve, points=[dict(points[0], value=None)]), "row 1.value", "第 1 行"),
        *((value, "a finite number or a time curve", "有限数或") for value in ("bad", [], None)),
    ]:
        error = service.refused("set_property", subject=subject, property="force_newtons", value=invalid)
        assert all(k in error["message"] for k in ("push", "force_newtons", field)), error
        assert all(k in error["message_zh"] for k in ("定向力“push”", "力（force_newtons）", chinese)), error
        after = service.accepted("get_properties", subject=subject)
        assert all(after[k] == before[k] for k in (*SESSION_FIELDS, "result"))
        push["force_newtons"] = invalid
        path.write_text(json.dumps(project))
        error = service.refused("open_vehicle_project", **location)
        assert all(k in error["message"] for k in ("push", "force_newtons", field)), error
        assert all(k in error["message_zh"] for k in
                   ("定向力“push”", "力（force_newtons）", chinese)), error
    push["force_newtons"] = curve
    for change, field, chinese in [
        (dict(direction_in_reference_frame=dict(x=0, y=0, z=0)), "direction", "方向"),
        (dict(reference_frame_name="body"), "both of its ends", "两端"),
        (dict(force_newtons=dict(curve, points=[])), "points", "至少要填两行"),
        (dict(force_newtons=dict(curve, points=points[::-1])), "row 2", "第 2 行"),
        (dict(force_newtons=dict(curve, points=points + [points[-1]])), "row 3", "第 3 行"),
        (dict(force_newtons=dict(curve, points=[dict(time_seconds=100, value=0),
                                               dict(time_seconds=100 + .8e-9, value=1)])),
         "row 2: interval from 100 to 100.0000000008 s", "100 至 100.0000000008 秒"),
    ]:
        if "force_newtons" in change:
            error = service.refused("set_property", subject=subject, property="force_newtons",
                                    value=change["force_newtons"])
            assert field in error["message"] and chinese in error["message_zh"], error
        project["model"]["vehicle_definition"]["force_elements"][0] = dict(push, **change)
        path.write_text(json.dumps(project))
        service.accepted("open_vehicle_project", **location)
        reason, = service.accepted("check")["result"]["refusals"]
        assert "push" in reason["message"] and field in reason["message"], reason
        assert "定向力“push”" in reason["message_zh"] and chinese in reason["message_zh"], reason
        if "force_newtons" in change:
            assert "力（force_newtons）" in reason["message_zh"], reason
            service.accepted("set_property", subject=subject, property="force_newtons", value=curve)
            assert service.accepted("check")["result"]["passed"]
    service.finish()


def verify_point_plane_contact(service_command, templates):
    service = Service(service_command)
    service.accepted("new_project_from_template", directory=str(templates), name="single_body")
    body = {"element": {"kind": "rigid_body", "name": "body"}}
    service.accepted("set_property", subject=body, property=POSITION, value=[1, 2, 0.001])
    contact = {"kind": "point_plane_contact", "name": "ground"}
    subject = {"element": contact}
    service.accepted("add_element", **contact, properties={
        "reference_frame_name": "world", "opposite_frame_name": "body",
        "normal_stiffness_newtons_per_meter": 100000,
        "normal_damping_newton_seconds_per_meter": 5000,
        "damping_transition_depth_meters": 0.0001, "friction_coefficient": 1,
        "friction_transition_speed_meters_per_second": 0.004})

    def properties():
        reading = service.accepted("get_properties", subject=subject)["result"]
        return {prop["name"]: prop for prop in reading["properties"]}

    fields = properties()
    assert "+z 指向实体" in fields["reference_frame_name"]["title"]["zh"]
    assert "取原点" in fields["opposite_frame_name"]["title"]["zh"]
    assert "零速时无静摩擦" in fields["friction_transition_speed_meters_per_second"]["title"]["zh"]
    assert service.accepted("check")["result"]["passed"]
    drawing, = service.accepted("get_preview")["result"]["preview"]["force_elements"]
    assert near(drawing["reference_end_in_drawing_frame_meters"], [1, 2, 0])
    assert near(drawing["opposite_end_in_drawing_frame_meters"], [1, 2, 0.001])
    service.accepted("set_property", subject=body, property="name", value="foot")
    assert properties()["opposite_frame_name"]["value"] == "foot"
    service.accepted("undo")
    assert properties()["opposite_frame_name"]["value"] == "body"
    for field, value, english, chinese in (
            ("normal_stiffness_newtons_per_meter", 0, "normal stiffness", "法向刚度"),
            ("normal_damping_newton_seconds_per_meter", -1, "normal damping", "法向阻尼"),
            ("damping_transition_depth_meters", 0, "damping transition depth", "阻尼过渡深度"),
            ("friction_coefficient", -1, "finite non-negative friction coefficient", "摩擦系数"),
            ("friction_transition_speed_meters_per_second", 0,
             "friction transition speed", "摩擦过渡速度")):
        service.accepted("set_property", subject=subject, property=field, value=value)
        require_check_refusal(service, subject, english, chinese=chinese)
        service.accepted("undo")
    service.finish()


def verify_revolute_spring_damper(service_command, mechanisms, directory):
    service = Service(service_command)
    source = mechanisms / "geared_pendulum/geared_pendulum.vehicle_project.json"
    project = json.loads(source.read_text())
    model = project["model"]
    model["vehicle_definition"]["constraints"].clear()
    child = deepcopy(model)
    mechanics = child["vehicle_definition"]
    mechanics["fixed_frames"][0]["position_in_body_frame_meters"]["x"] = .8
    slide = mechanics["revolute_joints"].pop(0)
    del slide["damping_newton_metre_seconds_per_radian"]
    mechanics["prismatic_joints"] = [dict(slide, name="slide", damping_newton_seconds_per_meter=0)]
    child["initial_state"]["revolute_joints"].pop(0)
    child["initial_state"]["prismatic_joints"] = [
        dict(joint_name="slide", displacement_meters=0, linear_rate_meters_per_second=0)]
    model["subsystems"] = [dict(name="copy", model=child)]
    (directory / "springs.vehicle_project.json").write_text(json.dumps(project))
    service.accepted("open_vehicle_project", directory=str(directory), name="springs")
    axle = dict(kind="revolute_joint", name="axle")
    spring = dict(kind="revolute_spring_damper", name="return")
    subject = dict(element=spring)
    parameters = dict(stiffness_newton_meters_per_radian=2,
                      damping_newton_meter_seconds_per_radian=.1, nominal_angle_radians=1.2,
                      additional_torque_newton_meters=-.3)
    choices = [dict(axle, name="pivot"), axle, dict(axle, name="copy/axle")]
    kinds = service.accepted("describe_element_kinds")["result"]["element_kinds"]
    wheels = next(k["properties"] for k in kinds if k["kind"] == "contact_interface")
    assert next(p["candidates"] for p in wheels
                if p["name"] == "independent_wheel_revolute_joint_name") == choices[:2]
    fields = next(k["properties"] for k in kinds if k["kind"] == spring["kind"])
    assert next(p["candidates"] for p in fields if p["name"] == "joint_name") == choices
    torque = next(p for p in fields if p["name"] == "additional_torque_newton_meters")
    assert torque["title"] == {"en": "Additional torque (N·m)", "zh": "附加力矩 (N·m)"}
    # The motor does not exist yet. Only its angle has a derivative plot.
    before = service.accepted("get_outline")
    def preview(points, window, field="nominal_angle_radians"):
        value = dict(interpolation="natural_cubic", points=[
            dict(time_seconds=t, value=x) for t, x in points])
        answer = service.accepted("preview_time_value", kind=spring["kind"], property=field,
                                  value=value, range=window, pixel_width=4)
        assert session_of(answer) == session_of(before)
        return answer["result"]

    line = [(0, 1), (2, 5)]
    plot = preview(line, [-1, 3])
    assert plot["values"] == [[-1, 1], [0, 1], [1, 3], [2, 5], [3, 5]]
    assert plot["derivative_segments"] == [[[-1, 0], [0, 0]], [[0, 2], [1, 2], [2, 2]], [[2, 0], [3, 0]]]
    assert plot["derivative_endpoints"] == [[0, 2], [2, 2]]
    assert not preview(line, None, torque["name"])["derivative_segments"]
    plot = preview([(0, 0), (1, 1), (2, 0)], [.5, 1.5])
    assert plot["nodes"] == [[1, 1]] and not plot["derivative_endpoints"]
    rates, = plot["derivative_segments"]
    assert near(rates[::2], [[.5, 1.125], [1, 0], [1.5, -1.125]])
    assert preview([(0, 0), (.10000000025, 1)], None)["nodes"][-1] == [.10000000025, 1]
    assert service.accepted("preview_time_value", **spring, property="nominal_angle_radians",
                            value=2, range=None, pixel_width=4)["result"] == dict(constant=2, derivative=0)
    assert service.accepted("get_outline")["result"] == before["result"]
    service.accepted("add_element", **spring, properties=dict(joint_name="copy/axle", **parameters))

    def reference():
        fields = service.accepted("get_properties", subject=subject)["result"]["properties"]
        return next(field for field in fields if field["name"] == "joint_name")

    assert reference()["candidates"] == choices
    assert reference()["title"] == {"en": "Revolute joint", "zh": "转动铰"}
    assert service.accepted("check")["result"]["passed"]
    drawing, = service.accepted("get_preview")["result"]["preview"]["force_elements"]
    for end in ("reference", "opposite"):
        assert near(drawing[end + "_end_in_drawing_frame_meters"], [.8, 0, 0])

    for name in ("copy/missing", "copy/slide", "copy.axle", "wheel"):
        error = service.refused("set_property", subject=subject, property="joint_name", value=name)
        assert error["subject"] == subject and error["property"] == "joint_name"
        assert name in error["message"] and "转动铰" in error["message_zh"]
    for key in ("stiffness_newton_meters_per_radian", "damping_newton_meter_seconds_per_radian"):
        service.accepted("set_property", subject=subject, property=key, value=-1)
        require_check_refusal(service, subject, "non-negative stiffness and damping",
                              chinese="转动铰弹簧阻尼")
        service.accepted("undo")

    service.accepted("set_property", subject=dict(element=axle), property="name", value="shaft")
    assert reference()["value"] == "copy/axle"
    service.accepted("set_property", subject={"instance": "copy"}, property="name", value="arm")
    assert reference()["value"] == "arm/axle"
    service.accepted("set_property", subject=dict(element=dict(axle, name="arm/axle")),
                     property="name", value="pin")
    assert reference()["value"] == "arm/pin"
    service.accepted("undo")
    service.accepted("undo")
    assert reference()["value"] == "copy/axle"
    service.accepted("redo")
    service.accepted("redo")
    saved = dict(directory=str(directory), name="springs_saved")
    service.accepted("save_vehicle_project_as", **saved)
    service.accepted("open_vehicle_project", **saved)
    assert reference()["value"] == "arm/pin"
    assert service.accepted("check")["result"]["passed"]

    def attachment(kind):
        return dict(joint=dict(kind=kind, name="mount", properties=dict(
            parent_frame_name="wheel_center", child_frame_name="wheel")))

    wheel = dict(kind="rigid_body", name="arm/wheel")
    service.accepted("set_attachment", body=wheel, attachment=attachment("revolute_joint"))
    assert reference()["value"] == "arm/mount"
    for replacement in (dict(free=True), attachment("prismatic_joint"),
                        attachment("ball_rpy_joint"), attachment("weld_joint")):
        error = service.refused("set_attachment", body=wheel, attachment=replacement)
        assert "return" in error["message"] and "arm/mount" in error["message"]
    mount = dict(axle, name="arm/mount")
    for target in (dict(element=mount), dict(subject={"instance": "arm"})):
        removal = service.accepted("get_removal_consequences", **target)["result"]
        assert spring in removal["removed_elements"]
        assert service.accepted("remove_element", **target)["result"] == removal
        service.accepted("undo")
        assert reference()["value"] == "arm/mount"
    service.accepted("undo")
    assert reference()["value"] == "arm/pin"
    service.accepted("set_property", subject=subject, property="joint_name", value="shaft")
    service.accepted("set_property", subject=dict(element=dict(axle, name="shaft")),
                     property="name", value="axle")
    assert reference()["value"] == "axle"

    bad = dict(directory=str(directory), name="bad_joint")
    record = dict(**spring, **parameters)
    model["vehicle_definition"]["force_elements"].append(record)

    def write_bad(address):
        record["joint_name"] = address
        (directory / "bad_joint.vehicle_project.json").write_text(json.dumps(project))

    for address in ("copy/missing", "copy/slide", "copy.axle"):
        write_bad(address)
        service.accepted("open_vehicle_project", **bad)
        require_check_refusal(service, subject, address, "joint_name", "return")
    for address in ("/copy/axle", "copy/axle/", "copy//axle"):
        write_bad(address)
        error = service.refused("open_vehicle_project", **bad)
        assert address in error["message"] and "return" in error["message_zh"], error
    commands = {"nominal_angle_radians": ("名义角度", "natural_cubic", -.1),
                "additional_torque_newton_meters": ("附加力矩", "smooth_step5", -.2)}
    for key, (_, interpolation, start) in commands.items():
        record[key] = dict(interpolation=interpolation, points=[
            dict(time_seconds=start, value=1), dict(time_seconds=.1000000003, value=3)])
    write_bad("copy/axle")
    service.accepted("open_vehicle_project", **bad)
    fields = service.accepted("get_properties", subject=subject)["result"]["properties"]
    for key, (name, _, _) in commands.items():
        field = next(p for p in fields if p["name"] == key)
        require_description(field)
        assert field["editable"] and field["value"] == record[key], field
        error = service.refused("set_property", subject=subject, property=key, value=0)
        assert f"{name}（{key}）" in error["message_zh"], error
    key = "nominal_angle_radians"
    record[key] = dict(interpolation="smooth_step5", points=[
        dict(time_seconds=-1, value=3), dict(time_seconds=6.5, value=3)])
    service.accepted("set_property", subject=subject, property=key, value=record[key])
    service.accepted("set_property", subject=subject,
                     property="stiffness_newton_meters_per_radian", value=4)
    service.accepted("save_vehicle_project")
    record["stiffness_newton_meters_per_radian"] = 4
    assert json.loads((directory / "bad_joint.vehicle_project.json").read_text()) == project
    service.accepted("open_vehicle_project", **bad)
    assert service.accepted("check")["result"]["passed"]
    for key, (name, _, _) in commands.items():
        record[key]["points"].reverse()
        write_bad("copy/axle")
        service.accepted("open_vehicle_project", **bad)
        reason, = service.accepted("check")["result"]["refusals"]
        assert all(word in reason["message_zh"] for word in
                   ("转动铰弹簧阻尼“return”", f"{name}（{key}）", "第 2 行")), reason
        record[key] = parameters[key]

    record["constant_torque_newton_meters"] = record.pop("additional_torque_newton_meters")
    write_bad("axle")
    error = service.refused("open_vehicle_project", **bad)
    assert "constant_torque_newton_meters is an unknown key" in error["message"]
    service.finish()


def verify_couplings(service_command, mechanisms, directory):
    """Coupling terms follow the joint or its instance and constrain attachment changes."""
    service = Service(service_command)
    source = mechanisms / "geared_pendulum"
    service.accepted("new_project_from_template", directory=str(source), name=source.name)
    kind = "coordinate_coupling_constraint"
    gears = dict(kind=kind, name="gears")
    pivot = dict(kind="revolute_joint", name="pivot")

    def properties(element):
        result = service.accepted("get_properties", subject={"element": element})["result"]
        return {prop["name"]: prop for prop in result["properties"]}

    def edit(element, name, value):
        service.accepted("set_property", subject={"element": element}, property=name, value=value)

    terms = properties(gears)["terms"]
    require_description(terms, kind)
    assert terms["value_kind"] == "reference_number_rows" and terms["editable"]
    assert terms["referenced_kinds"] == ["revolute_joint", "prismatic_joint"]
    assert terms["candidates"] == [pivot, dict(kind="revolute_joint", name="axle")]
    assert terms["row_fields"] == ["joint_name", "coefficient"]
    assert terms["value"] == [dict(joint_name="pivot", coefficient=3),
                              dict(joint_name="axle", coefficient=1)]
    row = next(node for node in service.accepted("get_model_tree")["result"]["nodes"]
               if node["key"] == "constraints")
    assert [element_of(child) for child in row["children"]] == [gears]
    assert dict(kind=kind, fixed_properties={}) in row["creates"]
    extra = dict(kind=kind, name="extra")
    refusal = service.refused("add_element", **extra, properties={})
    assert refusal["property"] == "terms" and "must be given" in refusal["message"]
    first, second = terms["value"]
    swapped = [dict(first, joint_name="axle"), dict(second, joint_name="pivot")]
    service.accepted("add_element", **extra, properties=dict(terms=[first], constant=1.25))
    assert properties(extra)["terms"]["value"] == [first]
    assert properties(extra)["constant"]["value"] == 1.25
    assert properties(extra)["may_be_redundant"]["value"] == "no"
    service.accepted("undo")
    service.refused("get_properties", subject={"element": extra})
    service.accepted("redo")
    assert properties(extra)["terms"]["value"] == [first]
    service.accepted("undo")

    # Neither cell of this exchange can be accepted separately.
    edit(gears, "terms", swapped)
    before = session_of(service.accepted("get_model_tree"))
    for bad, location, reason in (
            ([], "no rows", "nonzero"),
            ([first, first], "row 2", "repeats"),
            ([dict(first, joint_name="wheel"), second], "row 1", "prismatic"),
            ([first, dict(second, coefficient=None)], "row 2", "numeric"),
            ([dict(first, coefficient=0), dict(second, coefficient=0)], "rows 1 to 2", "nonzero")):
        for error, element in (
                (service.refused("set_property", subject=dict(element=gears),
                                 property="terms", value=bad), gears),
                (service.refused("add_element", **extra, properties=dict(terms=bad)), extra)):
            assert error["subject"] == dict(element=element) and error["property"] == "terms"
            assert location in error["message"] and reason in error["message"], error
        assert properties(gears)["terms"]["value"] == swapped
        assert session_of(service.accepted("get_model_tree")) == before
    service.accepted("undo")
    assert properties(gears)["terms"]["value"] == terms["value"]
    service.accepted("redo")
    assert properties(gears)["terms"]["value"] == swapped
    # Restore the ratio, reversing declaration order for the file round trip.
    edit(gears, "terms", [second, first])
    service.refused("set_property", subject={"element": gears}, property="name", value="pivot")
    assert service.accepted("check")["result"]["passed"]
    assert not service.accepted("get_preview")["result"]["preview"]["force_elements"]
    edit(gears, "constant", .25)
    service.accepted("close_start_on_constraints", held_joints=["pivot"], held_free_bodies=[],
                     preview=False)
    assert properties(pivot)["initial_state.position_radians"]["value"] == 1.25
    axle = dict(kind="revolute_joint", name="axle")
    assert math.isclose(properties(axle)["initial_state.position_radians"]["value"], -3.5)
    edit(gears, "name", "drive")
    edit(axle, "name", "shaft")
    saved = dict(directory=str(directory), name="driven")
    service.accepted("save_vehicle_project_as", **saved)
    service.accepted("open_vehicle_project", **saved)
    drive = properties(dict(kind=kind, name="drive"))
    assert drive["constant"]["value"] == .25
    assert drive["terms"]["value"] == [dict(second, joint_name="shaft"), first]
    assert service.accepted("check")["result"]["passed"]

    # Only the root names this joint, two levels down. Each level also has a local axle.
    project = json.loads((source / "geared_pendulum.vehicle_project.json").read_text())
    part = deepcopy(project)
    part["run"] = None
    part["model"]["vehicle_definition"]["constraints"] = []
    (directory / "inner.json").write_text(json.dumps(part))
    part["model"]["subsystems"] = [
        dict(name="input", definition={"file": "inner.json"}, initial_values={})]
    (directory / "outer.json").write_text(json.dumps(part))
    project["model"]["subsystems"] = [
        dict(name="pack", definition={"file": "outer.json"}, initial_values={})]
    link, = project["model"]["vehicle_definition"]["constraints"]
    link["terms"][1]["joint_name"] = "pack/input/axle"
    (directory / "nested.vehicle_project.json").write_text(json.dumps(project))
    service.accepted("open_vehicle_project", directory=str(directory), name="nested")
    assert service.accepted("check")["result"]["passed"]

    def choices(owner):
        result = service.accepted("describe_element_kinds", owner=owner)["result"]
        fields = next(k["properties"] for k in result["element_kinds"] if k["kind"] == kind)
        return next(field["candidates"] for field in fields if field["name"] == "terms")

    local = [pivot, axle]
    root = [dict(joint, name=prefix + joint["name"])
            for prefix in ("", "pack/", "pack/input/") for joint in local]
    below = local + [dict(joint, name="input/" + joint["name"]) for joint in local]
    assert choices("") == properties(gears)["terms"]["candidates"] == root
    cylinder = properties(dict(kind="visual_cylinder", name="pendulum_axle"))
    bodies = cylinder["body_name"]["candidates"]
    assert bodies and all("/" not in body["name"] for body in bodies), bodies
    assert choices("pack") == below and choices("pack/input") == local
    relative = [first, dict(second, joint_name="input/axle")]
    service.accepted("add_element", owner="pack", **extra, properties=dict(terms=relative))
    nested = dict(extra, name="pack/extra")
    assert properties(nested)["terms"]["candidates"] == below
    assert properties(nested)["terms"]["value"] == relative
    error = service.refused("set_property", subject=dict(element=nested), property="terms",
                            value=link["terms"])
    assert error["subject"] == dict(element=nested) and error["property"] == "terms"
    assert "row 2" in error["message"]
    edit(nested, "terms", relative[::-1])
    assert properties(nested)["terms"]["value"] == relative[::-1]
    service.accepted("undo")
    service.accepted("undo")

    def expect_reference(name):
        assert properties(gears)["terms"]["value"] == [
            dict(joint_name="pivot", coefficient=3), dict(joint_name=name, coefficient=1)]

    edit(axle, "name", "unrelated")
    expect_reference("pack/input/axle")
    service.accepted("set_property", subject={"instance": "pack/input"},
                     property="name", value="output")
    edit(dict(kind="revolute_joint", name="pack/output/axle"), "name", "shaft")
    shaft = dict(kind="revolute_joint", name="pack/output/shaft")
    expect_reference(shaft["name"])
    assert service.accepted("check")["result"]["passed"]
    wheel = dict(kind="rigid_body", name="pack/output/wheel")

    def hang(kind):
        return {"joint": dict(kind=kind, name="slide",
                              properties=dict(parent_frame_name="wheel_center",
                                              child_frame_name="wheel"))}

    # The middle wheel is independent of this coupling. A named joint there
    # still cannot be chosen unless it has exactly one coordinate.
    for replacement in ("ball_rpy_joint", "weld_joint"):
        service.accepted("set_attachment", body=dict(wheel, name="pack/wheel"),
                         attachment=hang(replacement))
        assert "pack/slide" not in {item["name"] for item in choices("")}
        error = service.refused("set_property", subject=dict(element=gears), property="terms",
                                value=[first, dict(second, joint_name="pack/slide")])
        assert error["property"] == "terms" and "row 2" in error["message"]
        service.accepted("undo")

    for attachment in ({"free": True}, hang("ball_rpy_joint"), hang("weld_joint")):
        error = service.refused("set_attachment", body=wheel, attachment=attachment)
        assert error["subject"] == {"element": wheel}
        assert "gears" in error["message"] and shaft["name"] in error["message"], error
    edit(gears, "constant", 2.5)
    result = service.accepted("set_attachment", body=wheel,
                              attachment=hang("prismatic_joint"))["result"]
    assert is_title(result["note"]) and "units" in result["note"]["en"]
    expect_reference("pack/output/slide")
    assert dict(kind="prismatic_joint", name="output/slide") in choices("pack")
    assert properties(gears)["constant"]["value"] == 2.5
    mixed = [first, dict(second, joint_name="pack/output/slide"),
             dict(joint_name="pack/pivot", coefficient=-.25)]
    edit(gears, "terms", mixed)
    assert properties(gears)["terms"]["value"] == mixed
    service.accepted("undo")
    expect_reference("pack/output/slide")
    service.accepted("undo")
    expect_reference(shaft["name"])
    service.accepted("redo")
    expect_reference("pack/output/slide")
    restored = hang("revolute_joint")
    restored["joint"]["name"] = "shaft"
    result = service.accepted("set_attachment", body=wheel, attachment=restored)["result"]
    assert "units" in result["note"]["en"]
    expect_reference(shaft["name"])
    assert properties(gears)["constant"]["value"] == 2.5

    removal = service.accepted("get_removal_consequences", element=shaft)["result"]
    assert gears in removal["removed_elements"]
    assert service.accepted("remove_element", element=shaft)["result"] == removal
    service.refused("get_properties", subject={"element": gears})
    service.accepted("undo")
    expect_reference(shaft["name"])
    service.finish()


def verify_constraints(service_command, mechanisms, work_directory):
    """The four bars of the mechanism library, which a constraint closes: the constraint in the tree, its
    properties and its drawing; a second one created, renamed and removed, undone and redone; its name kept
    apart from those of the joints; a frame taking the constraint with it, by name and by removal; and what
    the check refuses: empty and repeated constraints. Check the methods and close a start opened
    by lengthening the coupler, with the crank held."""
    service = Service(service_command)
    service.accepted("new_project_from_template", directory=str(mechanisms / "spring_four_bar"),
                     name="spring_four_bar")
    pin = {"kind": "frame_pair_constraint", "name": "coupler_pin"}

    def properties_of(element):
        reading = service.accepted("get_properties", subject={"element": element})["result"]
        return {prop["name"]: prop["value"] for prop in reading["properties"]}

    def set_property(element, name, value):
        return service.accepted("set_property", subject={"element": element}, property=name, value=value)

    def constraints_row():
        return next(node for node in service.accepted("get_model_tree")["result"]["nodes"]
                    if node["key"] == "constraints")

    row = constraints_row()
    link = {"kind": "distance_constraint", "name": "link"}
    assert row["provided"] and row["creates"] == [
        {"kind": kind, "fixed_properties": {}}
        for kind in (pin["kind"], link["kind"], "coordinate_coupling_constraint")]
    assert [element_of(child) for child in row["children"]] == [pin]
    assert properties_of(pin) == {"name": "coupler_pin", "first_frame_name": "coupler_end",
                                  "second_frame_name": "rocker_end", "origins_held_along": "xz",
                                  "held_rotation": "nothing", "may_be_redundant": "no"}
    assert service.accepted("check")["result"]["passed"]
    drawing, = (drawing for drawing in service.accepted("get_preview")["result"]["preview"]["force_elements"]
                if drawing["element"] == pin)
    assert near(drawing["reference_end_in_drawing_frame_meters"], drawing["opposite_end_in_drawing_frame_meters"])

    # A second one between the same two bodies says nothing new.
    second = {"kind": pin["kind"], "name": "second_pin"}
    refusal = service.refused("add_element", **second, properties={"first_frame_name": "coupler_end"})
    assert refusal["property"] == "second_frame_name"
    ends = {"first_frame_name": "coupler", "second_frame_name": "rocker_end", "origins_held_along": "x"}
    assert service.accepted("add_element", **second, properties=ends)["result"] == {"element": second}
    assert properties_of(second) == {
        "name": "second_pin", **ends, "held_rotation": "nothing", "may_be_redundant": "no"}
    # That is told as it is, and not as a start that leaves the constraints open.
    require_check_refusal(service, None, "'second_pin along x' says no more than other equations", None)
    refusal = service.refused("set_property", subject={"element": second}, property="name",
                              value="crank_bearing")
    assert refusal["property"] == "name" and "revolute joint 'crank_bearing'" in refusal["message"]
    # Names head the rows of result tables, which tabs and line breaks divide.
    for name in ("pin\t123", "pin\n"):
        refusal = service.refused("set_property", subject={"element": second}, property="name", value=name)
        assert refusal["property"] == "name" and "control character" in refusal["message"]
    renamed = {"kind": pin["kind"], "name": "spare_pin"}
    assert set_property(second, "name", renamed["name"])["result"] == {"subject": {"element": renamed}}
    assert [element_of(child) for child in constraints_row()["children"]] == [pin, renamed]
    assert service.accepted("remove_element", element=renamed)["result"] == {"removed_elements": [renamed]}
    assert service.accepted("check")["result"]["passed"]
    service.accepted("undo")
    assert [element_of(child) for child in constraints_row()["children"]] == [pin, renamed]
    service.accepted("redo")
    assert [element_of(child) for child in constraints_row()["children"]] == [pin]

    # What it holds, and the frame it holds.
    refusal = service.refused("set_property", subject={"element": pin}, property="held_rotation", value="some")
    assert refusal["property"] == "held_rotation"
    set_property(pin, "origins_held_along", "none")
    require_check_refusal(service, {"element": pin}, "holds nothing", "origins_held_along")
    service.accepted("undo")
    end = {"kind": "fixed_frame", "name": "rocker_end"}
    spring = {"kind": "point_to_point_linear_spring_damper", "name": "diagonal_spring"}
    set_property(end, "name", "rocker_tip")
    assert properties_of(pin)["second_frame_name"] == "rocker_tip"
    service.accepted("undo")
    assert service.accepted("get_removal_consequences", element=end)["result"] == {
        "removed_elements": [end, spring, pin]}

    settings = {"settings": "simulation_settings"}
    for method in ("radau5", "zhai", "newmark"):
        service.accepted("set_property", subject=settings, property="method", value=method)
        assert service.accepted("check")["result"]["passed"]
        service.accepted("undo")

    # A coupler made longer opens the loop. Closing it again is offered with the initial conditions: what is
    # held stays as stated and the others follow, in a preview first. The rods are 0.3 m, the coupler and
    # 0.7 m long, their pivots 0.8 m apart; the ends of the coupler and of the rocker are told apart from the
    # stated angles alone.
    crank, elbow, rocker = ({"kind": "revolute_joint", "name": name}
                            for name in ("crank_bearing", "coupler_bearing", "rocker_bearing"))

    def stated(joint, quantity="position_radians"):
        return properties_of(joint)[f"initial_state.{quantity}"]

    def gap(coupler, rate=False):
        distance = 0
        for length, joints in ((0.3, (crank,)), (coupler, (crank, elbow)), (-0.7, (rocker,))):
            rod = length * cmath.exp(1j * sum(map(stated, joints)))
            turning = sum(stated(joint, "angular_rate_radians_per_second") for joint in joints)
            distance += 1j * turning * rod if rate else rod
        return abs(distance if rate else distance - 0.8)

    def close(preview, *held):
        return service.accepted("close_start_on_constraints", held_joints=list(held), held_free_bodies=[],
                                preview=preview)["result"]["report"]

    assert gap(0.9) < 1e-11
    set_property({"kind": "fixed_frame", "name": "coupler_end"}, "position_in_body_frame_meters", [1.1, 0.0, 0.0])
    # The check points to the initial conditions, where closing is offered.
    require_check_refusal(service, {"settings": "initial_conditions"},
                          "Closing would change joint 'rocker_bearing'", None)
    nodes = service.accepted("get_model_tree")["result"]["nodes"]
    preload, action = (action for node in nodes if node["key"] == "globals"
                       for row in node["children"] for action in row["actions"])
    assert preload["command"] == "solve_preload"
    assert "rocker_bearing" in service.refused("solve_preload")["message"]
    assert action["command"] == "close_start_on_constraints" and action["previews"]
    assert [[option["value"] for option in field["options"]] for field in action["fields"]] == [
        ["crank_bearing", "coupler_bearing", "rocker_bearing"], []]

    angle = stated(crank)
    previewed = close(True, "crank_bearing")
    assert [line["title"]["en"] for line in previewed] == ["Joint coupler_bearing", "Joint rocker_bearing"]
    assert gap(1.1) > 0.1 and not service.accepted("check")["result"]["passed"]
    assert close(False, "crank_bearing") == previewed
    assert stated(crank) == angle and gap(1.1) < 1e-12
    report = service.accepted("check")["result"]
    assert report["passed"] and not report["warnings"], report
    # Closed, there is nothing to change and nothing more to undo.
    assert close(False)[0]["text"].startswith("already meet the constraints")
    # What a check tells of is closed, though it takes less of a change than the gap is wide.
    set_property(elbow, "initial_state.position_radians", stated(elbow) + 9.5e-10)
    assert len(service.accepted("check")["result"]["warnings"]) == 1
    assert not close(False)[0]["text"].startswith("already meet") and gap(1.1) < 1e-12
    assert not service.accepted("check")["result"]["warnings"]
    service.accepted("undo")
    service.accepted("undo")
    service.accepted("undo")
    assert gap(1.1) > 0.1
    service.accepted("redo")
    assert gap(1.1) < 1e-12

    # Velocities follow as well. What is held has to fit together.
    rate = "initial_state.angular_rate_radians_per_second"
    set_property(crank, rate, 1.0)
    require_check_refusal(service, {"settings": "initial_conditions"}, "velocities contradict", None)
    assert [line["title"]["en"] for line in close(False, "crank_bearing")] == [
        "Joint coupler_bearing", "Joint rocker_bearing"]
    assert stated(crank, rate.split(".")[1]) == 1.0 and stated(rocker, rate.split(".")[1]) != 0.0
    assert gap(1.1, rate=True) < 1e-12 and service.accepted("check")["result"]["passed"]
    set_property(rocker, rate, 0.0)
    held = {"held_joints": ["crank_bearing", "rocker_bearing"], "held_free_bodies": [], "preview": False}
    assert "let other velocities follow" in service.refused("close_start_on_constraints", **held)["message"]
    # A joint named like a reason of its own: the refusal has no Chinese, which could only be a guess.
    odd = "a' about x repeats joint 'b"
    set_property(crank, "name", odd)
    refusal = service.refused("close_start_on_constraints", **{**held, "held_joints": [odd, "rocker_bearing"]})
    assert odd in refusal["message"] and refusal["message_zh"] is None, refusal
    service.accepted("undo")
    assert "'coupler' is no joint that moves" in service.refused(
        "close_start_on_constraints", **{**held, "held_joints": ["coupler"]})["message"]
    assert "'crank' is no body that moves freely" in service.refused(
        "close_start_on_constraints", **{**held, "held_free_bodies": ["crank"]})["message"]
    service.accepted("undo")
    assert service.accepted("check")["result"]["passed"]
    # The followers go in short steps, which keeps a joint from being wound a turn further on the way.
    set_property({"kind": "fixed_frame", "name": "coupler_end"}, "position_in_body_frame_meters", [1.2, 0.0, 0.0])
    set_property(crank, "initial_state.position_radians", 0.5)
    before = stated(elbow)
    close(False, "crank_bearing")
    assert gap(1.2) < 1e-12 and abs(stated(elbow) - before) < math.pi, stated(elbow)

    # A definition is written with its constraints, and with their empty list once the last one is gone.
    def saved_definition(name):
        service.accepted("save_vehicle_project_as", name=name, directory=str(work_directory))
        saved = json.loads((work_directory / f"{name}.vehicle_project.json").read_text(encoding="utf-8"))
        return saved["model"]["vehicle_definition"]

    library = json.loads((mechanisms / "spring_four_bar/spring_four_bar.vehicle_project.json").read_text())
    assert saved_definition("closed_bars")["constraints"] == library["model"]["vehicle_definition"]["constraints"]
    service.accepted("remove_element", element=pin)
    assert saved_definition("open_bars")["constraints"] == []
    service.accepted("open_vehicle_project", directory=str(work_directory), name="open_bars")
    assert constraints_row()["children"] == [] and service.accepted("check")["result"]["passed"]

    # A link followed by a pin, in that order on disk and in the tree. Each goes with its frame.
    ends = {"first_frame_name": "coupler_end", "second_frame_name": "rocker_pivot"}
    service.accepted("add_element", **link, properties={**ends, "distance_meters": 0.7})
    assert properties_of(link) == {
        "name": "link", **ends, "distance_meters": 0.7, "may_be_redundant": "no"}
    assert service.accepted("check")["result"]["passed"]
    service.accepted("solve_preload")
    drawings = service.accepted("get_preview")["result"]["preview"]["force_elements"]
    drawing, = (item for item in drawings if item["element"] == link)
    assert near(math.dist(drawing["reference_end_in_drawing_frame_meters"],
                          drawing["opposite_end_in_drawing_frame_meters"]), 0.7)
    set_property(link, "distance_meters", -1.0)
    require_check_refusal(service, {"element": link}, "positive", "distance_meters")
    service.accepted("undo")
    set_property(link, "name", "bar")
    link["name"] = "bar"
    service.accepted("add_element", **pin, properties={
        "first_frame_name": "coupler_end", "second_frame_name": "rocker_end",
        "origins_held_along": "xz"})
    assert service.refused("set_property", subject={"element": link}, property="name",
                           value=pin["name"])["property"] == "name"
    saved = saved_definition("mixed")["constraints"]
    assert saved[0] == {"kind": "distance", "name": "bar", **ends,
                        "distance_meters": 0.7, "may_be_redundant": False}
    assert saved[1]["name"] == pin["name"]
    service.accepted("open_vehicle_project", directory=str(work_directory), name="mixed")
    assert [element_of(child) for child in constraints_row()["children"]] == [link, pin]
    # The distance to the pivot is already fixed by the rocker once the pin is closed.
    set_property(link, "may_be_redundant", "yes")
    require_check_refusal(service, None, "already enforce 'coupler_pin")
    set_property(pin, "may_be_redundant", "yes")
    assert service.accepted("check")["result"]["passed"]
    tip = {"kind": "fixed_frame", "name": "coupler_end"}
    set_property(tip, "name", "tip")
    assert properties_of(link)["first_frame_name"] == "tip"
    service.accepted("remove_element", element={**tip, "name": "tip"})
    assert constraints_row()["children"] == []
    service.accepted("undo")
    assert [element_of(child) for child in constraints_row()["children"]] == [link, pin]

    # A body that moves freely. Its spin stays as it is stated, about its own axes, however far the body is
    # turned to close; and held altogether it is turned back from beyond a quarter turn, where the equations
    # are met the wrong way round half a turn further on.
    service.accepted("new_project_from_template", directory=str(mechanisms / "thrown_wing_nut"),
                     name="thrown_wing_nut")
    nut, hold = {"kind": "rigid_body", "name": "nut"}, {"kind": pin["kind"], "name": "hold"}
    turn = "initial_state.rotation_reference_from_body"
    spin = "initial_state.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second"

    def yaw():
        return properties_of(nut)[turn]["roll_pitch_yaw_radians"][2]

    set_property(nut, turn, {"roll_pitch_yaw_radians": [0.0, 0.0, 1.0]})
    set_property(nut, spin, [0.0, 20.0, 0.0])
    service.accepted("add_element", **hold, properties={
        "first_frame_name": "world", "second_frame_name": "nut", "origins_held_along": "none",
        "held_rotation": "first_x_perpendicular_to_second_y"})
    assert close(False) == [{"title": {"en": "Body nut, orientation", "zh": "刚体姿态"},
                             "text": "|Δq| 1 rad, |Δv| 0 rad/s"}]
    assert abs(yaw()) < 1e-12 and properties_of(nut)[spin] == [0.0, 20.0, 0.0]
    set_property(hold, "held_rotation", "everything")
    set_property(nut, spin, [0.0, 0.0, 0.0])
    set_property(nut, turn, {"roll_pitch_yaw_radians": [0.0, 0.0, 2.0]})
    require_check_refusal(service, {"settings": "initial_conditions"}, "leave open 'hold about z' by 2.00e+00", None)
    refusal = service.refused("close_start_on_constraints", held_joints=[], held_free_bodies=["nut"], preview=False)
    assert "leave open 'hold about z' by 2.00e+00" in refusal["message"] and "say no more" not in refusal["message"]
    close(False)
    assert abs(yaw()) < 1e-12 and service.accepted("check")["result"]["passed"]
    # A quarter turn off, or nearly half a turn, it is left open and no equation that says nothing.
    for angle, open_by in ((math.pi / 2, "1.57e+00"), (math.radians(176.0), "3.07e+00")):
        set_property(nut, turn, {"roll_pitch_yaw_radians": [0.0, 0.0, angle]})
        require_check_refusal(service, {"settings": "initial_conditions"},
                              f"leave open 'hold about z' by {open_by}", None)
    # A check takes a spin as closing does: as it is stated, where the body points once it is closed. And
    # what is rounding goes by the length of a change, whichever way the body's axes point.
    set_property(hold, "held_rotation", "z_axes_parallel")
    set_property(nut, turn, {"roll_pitch_yaw_radians": [9e-5, 0.0, 0.0]})
    set_property(nut, spin, [0.0, 0.0, 20.0])
    report = service.accepted("check")["result"]
    assert report["passed"] and ["positions leave open" in warning["message"]
                                 for warning in report["warnings"]] == [True], report
    for angle in (0.0, math.pi / 4):
        set_property(nut, turn, {"roll_pitch_yaw_radians": [0.0, 0.0, angle]})
        set_property(nut, spin, [0.0012, 0.0, 0.0])
        require_check_refusal(service, {"settings": "initial_conditions"},
                              "the turning of body 'nut' would have to change by 1.20e-03", None)
    # This spatial six-bar needs four independent equations from the five at P3.
    service.accepted("new_project_from_template", directory=str(mechanisms / "rectangular_bricard"),
                     name="rectangular_bricard")
    pin = {"kind": "frame_pair_constraint", "name": "P3"}
    assert service.accepted("check")["result"]["passed"]
    set_property(pin, "may_be_redundant", "no")
    require_check_refusal(service, None, "say no more than other equations")
    service.accepted("undo")
    assert properties_of(pin)["may_be_redundant"] == "yes"
    service.accepted("redo")
    assert properties_of(pin)["may_be_redundant"] == "no"
    set_property(pin, "may_be_redundant", "yes")
    set_property({"kind": "revolute_joint", "name": "P0"}, "initial_state.position_radians", 0.01)
    assert not service.accepted("check")["result"]["passed"]
    assert close(False) and service.accepted("check")["result"]["passed"]
    assert saved_definition("six_bars")["constraints"][0]["may_be_redundant"] is True
    service.accepted("open_vehicle_project", directory=str(work_directory), name="six_bars")
    assert properties_of(pin)["may_be_redundant"] == "yes"
    assert service.accepted("check")["result"]["passed"]
    service.finish()


def product_of_rows(first, second):
    """The product of two 3x3 matrices given as rows."""
    return [[sum(first[row][k] * second[k][column] for k in range(3)) for column in range(3)]
            for row in range(3)]


def rotation_rows_of(roll, pitch, yaw):
    """Rz(yaw) Ry(pitch) Rx(roll), each factor written out."""
    about_z = [[math.cos(yaw), -math.sin(yaw), 0.0], [math.sin(yaw), math.cos(yaw), 0.0],
               [0.0, 0.0, 1.0]]
    about_y = [[math.cos(pitch), 0.0, math.sin(pitch)], [0.0, 1.0, 0.0],
               [-math.sin(pitch), 0.0, math.cos(pitch)]]
    about_x = [[1.0, 0.0, 0.0], [0.0, math.cos(roll), -math.sin(roll)],
               [0.0, math.sin(roll), math.cos(roll)]]
    return product_of_rows(product_of_rows(about_z, about_y), about_x)


def near(first, second, tolerance=1.0e-12):
    """Two numbers, vectors or rows of rows within the tolerance."""
    if isinstance(first, list):
        return len(first) == len(second) and all(map(near, first, second,
                                                     [tolerance] * len(first)))
    return abs(first - second) <= tolerance


def verify_orientations(service_command, irw, templates):
    """Orientations through commands alone: a rotation read as its matrix and
    the radians that give it, on IRW's carriers and a turned marker; a
    initial orientation edited and a marker created turned on the single rigid body,
    read back and drawn so; and the other forms of a rotation refused."""
    service = Service(service_command)
    service.accepted("open_vehicle", **irw)

    def orientation_of(element, property_name):
        properties = service.accepted("get_properties", subject={"element": element})["result"][
            "properties"]
        reading = next(prop for prop in properties if prop["name"] == property_name)
        assert reading["value_kind"] == "rotation" and reading["editable"], reading
        value = reading["value"]
        assert set(value) == {"matrix_rows", "roll_pitch_yaw_radians"}, value
        return value

    # IRW's carriers hold the half turn about x that turns a wheel profile's
    # basis into the body's; one of its markers is turned about z.
    contact_record = json.loads(Path(irw["contact_record_path"]).read_text())
    carrier = contact_record["declaration"]["carriers"][0]
    stated = [[row[axis] for axis in "xyz"]
              for row in carrier["rotation_body_from_nonspinning_wheel_profile"]]
    read = orientation_of({"kind": "contact_carrier", "name": carrier["carrier_name"]},
                          "rotation_body_from_nonspinning_wheel_profile")
    assert read["matrix_rows"] == stated, read
    assert read["roll_pitch_yaw_radians"] == [math.pi, 0.0, 0.0], read
    vehicle_file = json.loads(Path(irw["vehicle_definition_path"]).read_text())
    turned = next(frame for frame in vehicle_file["fixed_frames"]
                  if frame["rotation_in_body_frame"]["form"] == "matrix_rows"
                  and frame["rotation_in_body_frame"]["rows"][0]["x"] < 0.5)
    read = orientation_of({"kind": "fixed_frame", "name": turned["name"]},
                          "rotation_in_body_frame")
    assert read["matrix_rows"] == [[row[axis] for axis in "xyz"]
                                   for row in turned["rotation_in_body_frame"]["rows"]], read
    assert near(rotation_rows_of(*read["roll_pitch_yaw_radians"]), read["matrix_rows"]), read

    # The single rigid body turned by half a radian of roll, and a marker
    # created on it a quarter turn of yaw from it; the preview draws both.
    service.accepted("new_project_from_template", directory=str(templates), name="single_body")
    body = {"kind": "rigid_body", "name": "body"}
    turned_body = service.accepted("set_property", subject={"element": body},
                                        property=ORIENTATION,
                                        value={"roll_pitch_yaw_radians": [0.5, 0.0, 0.0]})
    assert (turned_body["revision"], turned_body["can_undo"],
            turned_body["has_unsaved_changes"]) == (1, True, True), turned_body
    read = orientation_of(body, ORIENTATION)
    assert near(read["roll_pitch_yaw_radians"], [0.5, 0.0, 0.0]), read
    assert near(read["matrix_rows"], rotation_rows_of(0.5, 0.0, 0.0)), read
    marker = {"kind": "fixed_frame", "name": "turned_marker"}
    service.accepted("add_element", kind="fixed_frame", name=marker["name"], properties={
        "body_name": "body",
        "rotation_in_body_frame": {"roll_pitch_yaw_radians": [0.0, 0.0, math.pi / 2]}})
    read = orientation_of(marker, "rotation_in_body_frame")
    assert near(read["roll_pitch_yaw_radians"], [0.0, 0.0, math.pi / 2]), read
    assert service.accepted("check")["result"]["passed"]
    preview = service.accepted("get_preview")["result"]["preview"]
    drawn_body = next(drawn for drawn in preview["rigid_bodies"] if drawn["element"] == body)
    drawn_marker = next(drawn for drawn in preview["fixed_frames"] if drawn["element"] == marker)
    assert near(drawn_body["rotation_drawing_from_body"], rotation_rows_of(0.5, 0.0, 0.0))
    assert near(drawn_marker["rotation_drawing_from_frame"],
                product_of_rows(rotation_rows_of(0.5, 0.0, 0.0),
                                rotation_rows_of(0.0, 0.0, math.pi / 2))), drawn_marker

    # A rotation is given by its radians alone: rows, rows beside the
    # radians, or two angles are refused, naming the property.
    before = service.accepted("get_outline")
    for value in (IDENTITY_ROWS, {"matrix_rows": IDENTITY_ROWS},
                  {"matrix_rows": IDENTITY_ROWS, "roll_pitch_yaw_radians": [0.0, 0.0, 0.0]},
                  {"roll_pitch_yaw_radians": [0.0, 0.0]}):
        refusal = service.refused("set_property", subject={"element": marker},
                                  property="rotation_in_body_frame", value=value)
        assert (refusal["subject"], refusal["property"]) == (
            {"element": marker}, "rotation_in_body_frame"), refusal
    after = service.accepted("get_outline")
    assert (after["revision"], after["result"]) == (before["revision"], before["result"])
    service.finish()


def everything_read_of(service):
    """What an interface reads of the open project: the outline, every
    element's properties, the check, the preview without the revision it was
    computed from, and the visual definition."""
    outline = service.accepted("get_outline")["result"]
    properties = [service.accepted("get_properties",
                                   subject={"element": element})["result"]["properties"]
                  for element in outline["elements"]]
    check = service.accepted("check")["result"]
    preview = service.accepted("get_preview")["result"]["preview"]
    if preview is not None:
        preview = {key: value for key, value in preview.items() if key != "project_revision"}
    geometry = service.accepted("get_visual_geometry")["result"]
    return {"outline": outline, "properties": properties, "check": check, "preview": preview,
            "geometry": geometry}


def verify_saving_and_reopening(service_command, gz18, irw, work_directory):
    """Save As, Save and opening a project through commands alone, and what the
    session and its unsaved changes say at each step."""
    projects = work_directory / "vehicle_projects"
    projects.mkdir()
    inputs = work_directory / "inputs"
    inputs.mkdir()
    service = Service(service_command)

    # While nothing is open, only the session and the list of projects are
    # answered, with the session fields null.
    nothing_open = service.accepted("get_session")
    assert nothing_open["result"] == {"open": False} and session_of(nothing_open) == NOTHING_OPEN
    listed = service.accepted("list_vehicle_projects", directory=str(projects))
    assert listed["result"] == {"vehicle_projects": []} and session_of(listed) == NOTHING_OPEN
    for command in ("save_vehicle_project", "get_visual_geometry"):
        service.refused(command)
    service.refused("list_vehicle_projects", directory=str(projects / "missing_directory"))

    opened = service.accepted("open_vehicle", **gz18)
    assert session_of(opened) == (0, False, False, False)
    assert service.accepted("get_session")["result"] == {"open": True,
                                                         "vehicle_project_file": None}

    # Opening needs a visual definition path, which may be null, and a file
    # holding a JSON object; a refused open keeps the open session.
    not_an_object = inputs / "visual_definition_array.json"
    not_an_object.write_text("[]\n")
    without_visual_definition = {key: value for key, value in gz18.items()
                                 if key != "visual_definition_path"}
    for arguments in (without_visual_definition,
                      {**gz18, "visual_definition_path": str(not_an_object)}):
        refusal = service.refused("open_vehicle", **arguments)
        assert refusal["subject"] is None and refusal["property"] is None
        assert session_of(service.accepted("get_outline")) == (0, False, False, False)

    # A vehicle opened from its files has no project file to save to.
    service.refused("save_vehicle_project")
    suspension = {"kind": "translational_spring_damper",
                  "name": "front_leading_left_primary_suspension"}
    stiffness = next(prop["value"] for prop in service.accepted(
        "get_properties", subject={"element": suspension})["result"]["properties"]
        if prop["name"] == "stiffness_newtons_per_meter")

    def edit_stiffness(factor):
        return service.accepted("set_property", subject={"element": suspension},
                                property="stiffness_newtons_per_meter",
                                value=[component * factor for component in stiffness])

    assert session_of(edit_stiffness(1.5)) == (1, True, False, True)
    assert session_of(service.accepted("undo")) == (2, False, True, False)
    assert session_of(service.accepted("redo")) == (3, True, False, True)

    # A name that is not a project name is refused and writes nothing.
    refusal = service.refused("save_vehicle_project_as", directory=str(projects),
                              name="edited gz18")
    assert refusal["subject"] is None and refusal["property"] is None
    assert session_of(service.accepted("get_outline")) == (3, True, False, True)
    assert list(projects.iterdir()) == []

    # Save As names the vehicle after the project in one revision without an
    # undo step, and the session is then the project file's, with nothing
    # unsaved.
    saved_as = service.accepted("save_vehicle_project_as", directory=str(projects),
                                name="edited_gz18")
    assert session_of(saved_as) == (4, True, False, False) and saved_as["result"] == {}
    assert service.accepted("get_outline")["result"]["vehicle_name"] == "edited_gz18"
    project_file = {"directory": str(projects), "name": "edited_gz18"}
    assert service.accepted("get_session")["result"] == {"open": True,
                                                         "vehicle_project_file": project_file}
    assert service.accepted("list_vehicle_projects", directory=str(projects))["result"] == {
        "vehicle_projects": ["edited_gz18"]}

    # The names are the project's identity, not an edit: undoing the edit made
    # before Save As keeps them, and Save writes them again.
    assert session_of(service.accepted("undo")) == (5, False, True, True)
    assert service.accepted("get_outline")["result"]["vehicle_name"] == "edited_gz18"
    assert session_of(service.accepted("save_vehicle_project")) == (5, False, True, False)
    written = json.loads((projects / "edited_gz18.vehicle_project.json").read_text())
    assert (written["model"]["vehicle_definition"]["vehicle_name"],
            written["model"]["vehicle_definition"]["mechanical_definition_identifier"]) == (
        "edited_gz18", "edited_gz18")
    assert session_of(service.accepted("redo")) == (6, True, False, True)
    assert service.accepted("get_outline")["result"]["vehicle_name"] == "edited_gz18"
    # Under the names the vehicle has, Save As adds no revision.
    resaved = service.accepted("save_vehicle_project_as", directory=str(projects),
                               name="edited_gz18")
    assert session_of(resaved) == (6, True, False, False)

    # Save, edit, undo leaves nothing unsaved; Save changes no revision.
    assert session_of(edit_stiffness(2.0)) == (7, True, False, True)
    assert session_of(service.accepted("undo")) == (8, True, True, False)
    assert session_of(service.accepted("redo")) == (9, True, False, True)
    saved = service.accepted("save_vehicle_project")
    assert session_of(saved) == (9, True, False, False) and saved["result"] == {}
    as_saved = everything_read_of(service)
    assert as_saved["check"]["passed"] and as_saved["preview"] is not None

    # Another vehicle, opened without a visual definition, then the project
    # again: everything as it was saved, in a new session of the file.
    other = service.accepted("open_vehicle", **{**irw, "visual_definition_path": None})
    assert session_of(other) == (0, False, False, False)
    assert service.accepted("get_session")["result"] == {"open": True,
                                                         "vehicle_project_file": None}
    assert service.accepted("get_visual_geometry")["result"] == {
        "parts": [], "problems": [], "wheel_sections": []}
    service.refused("open_vehicle_project", directory=str(projects), name="absent_project")
    assert service.accepted("get_outline")["result"]["vehicle_name"] == "IRW"
    reopened = service.accepted("open_vehicle_project", **project_file)
    assert session_of(reopened) == (0, False, False, False) and reopened["result"] == {}
    assert service.accepted("get_session")["result"] == {"open": True,
                                                         "vehicle_project_file": project_file}
    assert everything_read_of(service) == as_saved

    # The same for a project left failing its check.
    service.accepted("open_vehicle", **gz18)
    service.accepted("add_element", kind="rigid_body", name="body_of_zero_mass",
                     properties={"mass_kilograms": 0},
                     attachment={"free": True})
    assert not service.accepted("check")["result"]["passed"]
    service.accepted("save_vehicle_project_as", directory=str(projects), name="unfinished_gz18")
    unfinished = everything_read_of(service)
    assert not unfinished["check"]["passed"] and unfinished["preview"] is None
    service.accepted("open_vehicle", **irw)
    service.accepted("open_vehicle_project", directory=str(projects), name="unfinished_gz18")
    assert everything_read_of(service) == unfinished

    # Every file the service wrote is a project file in the directory of
    # projects.
    assert service.accepted("list_vehicle_projects", directory=str(projects))["result"] == {
        "vehicle_projects": ["edited_gz18", "unfinished_gz18"]}
    assert sorted(path.name for path in projects.iterdir()) == [
        "edited_gz18.vehicle_project.json", "unfinished_gz18.vehicle_project.json"]
    service.finish()


def verify_instance_preview(service, root, templates, projects):
    projects.mkdir()
    library = root / "vehicle_library/gz18"
    document = json.loads((library / "consists/three_car.json").read_text())
    document["run"] = json.loads((root / "tests/vehicle_project/subsystems/rail_run.json").read_text())
    first, middle, last = document["model"]["subsystems"]
    for instance in (first, last):
        instance["definition"] = {"data_file": "vehicle_library/gz18/subsystem.json"}

    # A second definition has its own section and a nested body with a dot in its local name.
    alternate = json.loads((root / "tests/vehicle_project/subsystems/car.json").read_text())
    visual = json.loads((library / "visualization/visual_definition.json").read_text())
    visual["wheel_visual"]["width_meters"] += 0.01
    alternate["model"]["visual_definition"] = visual
    cube = json.loads((templates / "single_body.vehicle_project.json").read_text())
    cube_body, = cube["model"]["vehicle_definition"]["rigid_bodies"]
    cube_start, = cube["model"]["initial_state"]["free_bodies"]
    cube_body["name"] = cube_start["body_name"] = "box.local"
    cube_body["center_of_mass_in_body_frame_meters"]["x"] = 1.0
    cube_start["rotation_reference_from_body"] = {"w": math.sqrt(0.5), "x": 0, "y": 0, "z": math.sqrt(0.5)}
    for part in cube["model"]["visual_definition"]["parts"]:
        part["body_name"] = "box.local"
    (projects / "box.json").write_text(json.dumps(cube))
    alternate["model"]["subsystems"] = [
        {"name": "payload", "definition": {"file": "box.json"}, "initial_values": {}}]
    alternate["run"] = None
    (projects / "alternate.json").write_text(json.dumps(alternate))
    middle["definition"] = {"file": "alternate.json"}
    (projects / "three_car.vehicle_project.json").write_text(json.dumps(document))
    service.accepted("open_vehicle_project", directory=str(projects), name="three_car")

    vehicle = service.accepted("get_outline")["result"]
    tree = service.accepted("get_model_tree")["result"]["nodes"]
    rows = list(rows_of(tree))
    assert len({row["key"] for row, _ in rows}) == len(rows)
    assert {(ref["kind"], ref["name"]) for ref in vehicle["elements"]} == {
        (ref["kind"], ref["name"]) for row, _ in rows if (ref := element_of(row)) and not ref.get("builtin")}
    instances = [row for row, _ in rows if row["subject"] and "instance" in row["subject"]]
    assert [row["subject"]["instance"] for row in instances] == ["car_1", "car_2", "car_2/payload", "car_3"]
    for row in instances:
        assert [child["title"]["en"] for child in row["children"][:4]] == [
            "Bodies", "World markers", "Angle-driven frames", "Joints"]
    address = "car_2/front_leading_wheelset"
    for kind, property_name in [("rigid_body", "mass_kilograms"), ("contact_carrier", "body_name")]:
        result = service.accepted("get_properties", subject={"element": {"kind": kind, "name": address}})["result"]
        assert property_name in {field["name"] for field in result["properties"]}
        assert result["can_remove"]
        assert next(p for p in result["properties"] if p["name"] == property_name)["editable"]
        if kind == "rigid_body":
            assert result["attachment"]["summary"]["en"] == "6 DOF"
            assert not result["attachment"]["can_become_free"] and result["attachment"]["can_take_joint"]
    for row, ancestors in rows:
        if row["creates"] or row.get("can_add_instance"):
            owners = [node["subject"]["instance"] for node in ancestors
                      if node["subject"] and "instance" in node["subject"]]
            assert row.get("owner", "") == (owners[-1] if owners else "")
    assert any(row.get("owner") == "car_2/payload" and row.get("can_add_instance") and not row["children"]
               for row, _ in rows)
    def position_head(owner):
        kinds = service.accepted("describe_element_kinds", owner=owner)["result"]["element_kinds"]
        fields = next(kind["properties"] for kind in kinds if kind["kind"] == "rigid_body")
        position = next(p for p in fields if p["name"] == POSITION)
        return position["component_titles"][0]["en"]
    assert [position_head(owner) for owner in ("car_2", "car_2/payload")] == ["Station", "X axis"]
    offsets = {"car_2/front_bogie_frame": [0.2, -0.05, 0.13],
               "car_3/front_bogie_frame": [-0.17, 0.04, 0.09]}
    for body, offset in offsets.items():
        service.accepted("set_property", subject={"element": {"kind": "rigid_body", "name": body}},
                         property="center_of_mass_in_body_frame_meters", value=offset)
    assert service.accepted("check")["result"]["passed"]
    preview = service.accepted("get_preview")["result"]["preview"]
    require_drawings_name_outline_elements(preview, vehicle)
    drawn = {body["element"]["name"]: body for body in preview["rigid_bodies"]}
    for name, offset in offsets.items():
        body = drawn[name]
        expected = [origin + sum(a * b for a, b in zip(row, offset))
                    for origin, row in zip(body["origin_in_drawing_frame_meters"], body["rotation_drawing_from_body"])]
        assert near(body["center_of_mass_in_drawing_frame_meters"], expected), body
    # A quarter turn about +Z takes the cube's 1 m body +X offset to drawing +Y.
    assert near(drawn["car_2/payload/box.local"]["center_of_mass_in_drawing_frame_meters"], [0, 1, -0.5])
    standard, other = service.accepted("get_visual_geometry")["result"]["wheel_sections"]
    assert other["section"]["width_meters"] == standard["section"]["width_meters"] + 0.01
    for section, owners in ((standard, {"car_1", "car_3"}), (other, {"car_2"})):
        assert {name.split("/")[0] for name in section["interfaces"]} == owners
        assert len(section["interfaces"]) == 8 * len(owners)

    sphere = service.accepted("add_element", owner="car_2/payload", kind="visual_sphere", name="sensor",
                              properties={"body_name": "box.local", "radius_meters": 0.17})["result"]["element"]
    assert sphere == {"kind": "visual_sphere", "name": "car_2/payload/sensor"}
    drawing, = [part for part in service.accepted("get_visual_geometry")["result"]["parts"]
                if part["element"] == sphere]
    assert drawing["body"] == {"kind": "rigid_body", "name": "car_2/payload/box.local"}

    frame = {"element": {"kind": "rigid_body", "name": "car_2/front_bogie_frame"}}
    def value(subject, field):
        properties = service.accepted("get_properties", subject=subject)["result"]["properties"]
        return next(p["value"] for p in properties if p["name"] == field)

    position = value(frame, POSITION)
    assert position[0] == -15.750000000000002
    service.accepted("set_property", subject=frame, property=POSITION, value=[-15, *position[1:]])
    service.accepted("set_property", subject=frame, property="mass_kilograms", value=9000)
    def masses(names):
        return [value({"element": {"kind": "rigid_body", "name": f"{name}/front_bogie_frame"}},
                      "mass_kilograms") for name in names]
    cars = ["car_1", "car_2", "car_3"]
    assert masses(cars) == [8900, 9000, 8900]
    service.accepted("save_vehicle_project_as", directory=str(projects), name="owned")
    (projects / "alternate.json").unlink()
    (projects / "box.json").unlink()
    service.accepted("undo")
    assert masses(cars) == [8900, 8900, 8900]
    service.accepted("redo")
    assert masses(cars) == [8900, 9000, 8900]
    service.accepted("open_vehicle_project", directory=str(projects), name="owned")
    assert masses(cars) == [8900, 9000, 8900] and value(frame, POSITION) == [-15, *position[1:]]
    service.accepted("save_vehicle_project_as", directory=str(projects), name="owned_again")
    service.accepted("open_vehicle_project", file=str(projects / "owned_again.vehicle_project.json"))
    assert masses(cars) == [8900, 9000, 8900]

    # Directly editing a source manifest preserves the three links and all other inputs.
    source = projects / "source_train.vehicle_project.json"
    manifest = json.loads((library / "consists/three_car.json").read_text())
    for car in manifest["model"]["subsystems"]:
        car["definition"]["file"] = os.path.relpath(library / "subsystem.json", source.parent)
    source.write_text(json.dumps(manifest))
    service.accepted("open_vehicle_project", directory=str(projects), name="source_train")
    assert service.accepted("get_session")["result"]["source_file"] == str(source)
    assert service.accepted("get_session")["result"]["model_only"]
    station = value(frame, POSITION)
    service.accepted("set_property", subject=frame, property=POSITION, value=[-15, *station[1:]])
    service.accepted("save_vehicle_project")
    manifest["model"]["subsystems"][1]["initial_values"]["free_bodies"][1]["position_meters"]["x"] = -15
    assert json.loads(source.read_text()) == manifest

    service.accepted("set_property", subject={"instance": "car_2"}, property="name", value="middle")
    service.accepted("save_vehicle_project")
    renamed = json.loads(source.read_text())["model"]["subsystems"][1]
    assert renamed == {**manifest["model"]["subsystems"][1], "name": "middle"}
    service.accepted("undo")
    service.accepted("save_vehicle_project")
    assert json.loads(source.read_text()) == manifest

    marker = {"element": {"kind": "fixed_frame", "name": "car_2/front_coupler_mount"}}
    service.accepted("set_property", subject=marker, property="name", value="mount.front")
    service.accepted("save_vehicle_project")
    changed = json.loads(source.read_text())
    first, middle, last = changed["model"]["subsystems"]
    assert [first, last] == [manifest["model"]["subsystems"][i] for i in (0, 2)]
    assert set(middle) == {"name", "model"} and middle["name"] == "car_2"
    assert "mount.front" in {f["name"] for f in middle["model"]["vehicle_definition"]["fixed_frames"]}
    coupler = changed["model"]["vehicle_definition"]["force_elements"][0]
    assert coupler["opposite_frame_name"] == "car_2/mount.front" and changed["run"] is None
    service.accepted("undo")
    service.accepted("save_vehicle_project")
    assert json.loads(source.read_text()) == manifest

    # A new import can have the same name and identical values as a removed source row.
    replacement = projects / "replacement.json"
    first_model = json.loads((projects / "owned_again.vehicle_project.json").read_text())["model"]["subsystems"][0]["model"]
    replacement.write_text(json.dumps({"model": first_model, "run": None}))
    service.accepted("remove_element", subject={"instance": "car_1"})
    service.accepted("add_instance", name="car_1", definition={"file": str(replacement)})
    service.accepted("save_vehicle_project")
    assert json.loads(source.read_text())["model"]["subsystems"][-1] == {"name": "car_1", "model": first_model}
    service.accepted("undo")
    service.accepted("undo")
    service.accepted("save_vehicle_project")
    assert json.loads(source.read_text()) == manifest

    # A model-only document has its own editable contact declaration.
    copy = projects / "editable-car.json"
    source_car = json.loads((root / "tests/vehicle_project/subsystems/car.json").read_text())
    source_car["run"] = None
    copy.write_text(json.dumps(source_car))
    service.accepted("open_vehicle_project", file=str(copy))
    def contact_rows():
        return [element for row, _ in rows_of(service.accepted("get_model_tree")["result"]["nodes"])
                if (element := element_of(row)) and element["kind"] in ("contact_carrier", "contact_interface")]
    original = contact_rows()
    declaration = json.loads((library / "contact_record.json").read_text())["declaration"]
    assert {e["name"] for e in original if e["kind"] == "contact_interface"} == {
        item["interface_name"] for item in declaration["interfaces"]}
    carrier = next(e for e in original if e["kind"] == "contact_carrier")
    service.accepted("remove_element", element=carrier)
    assert carrier not in contact_rows()
    service.accepted("undo")
    assert contact_rows() == original

    for carrier in (element for element in original if element["kind"] == "contact_carrier"):
        service.accepted("remove_element", element=carrier)
    assert not contact_rows()
    service.accepted("save_vehicle_project")
    saved = json.loads(copy.read_text())
    assert saved["model"]["wheel_rail_contact_declaration"] == {
        **source_car["model"]["wheel_rail_contact_declaration"], "value": None}
    assert not saved["model"]["vehicle_definition"]["mechanical_track_station_layout"][
        "wheel_pair_station_reference_body_names"]
    service.accepted("open_vehicle_project", file=str(copy))
    nodes = service.accepted("get_model_tree")["result"]["nodes"]
    assert all(row["key"] != "wheel_rail" for row in nodes)
    service.accepted("save_vehicle_project")
    assert json.loads(copy.read_text()) == saved


def verify_example_model(service, templates, vehicle_directory, projects):
    """Edit both typed fields in a user's example, then start and compose runnable projects."""
    examples = projects / "examples"
    car = examples / "vehicle_library/gz18"
    shutil.copytree(vehicle_directory, car, ignore=shutil.ignore_patterns("reference_models"))
    source = car / "subsystem.json"
    profile_file = car / "wheel_profiles/gz18_reference_wheel_profile.json"
    profile = json.loads(profile_file.read_text())
    profile["vertical_meters"][0] += 0.00001
    profile_file.write_text(json.dumps(profile))
    vehicle = json.loads(source.read_text())
    service.accepted("open_vehicle_project", file=str(source))
    frame = {"element": {"kind": "rigid_body", "name": "front_bogie_frame"}}
    service.accepted("set_property", subject=frame, property=POSITION, value=[8.0, 0.0, 0.0])
    wheel = {"element": {"kind": "contact_interface", "name": "front_leading_wheelset.right"}}
    service.accepted("set_property", subject=wheel, property="interface_name", value="right.front")
    service.accepted("save_vehicle_project")
    edited = json.loads(source.read_text())
    assert edited["run"] is None
    for field, kind in (("initial_state", "from_resolved_startup"),
                        ("wheel_rail_contact_declaration", "from_contact_record")):
        assert edited["model"][field][kind] == vehicle["model"][field][kind]
    assert "right.front" in [row["interface_name"] for row in
                             edited["model"]["wheel_rail_contact_declaration"]["value"]["interfaces"]]

    template = templates / "empty_rail.vehicle_project.json"
    start = {"file": str(source), "run_template_path": str(template),
             "simulation_settings_path": str(templates / "gz18.simulation.json")}
    service.accepted("new_project_from_example", **start)
    assert service.accepted("get_session")["result"] == {"open": True, "vehicle_project_file": None}
    service.accepted("save_vehicle_project_as", directory=str(projects), name="from_example")
    new = json.loads((projects / "from_example.vehicle_project.json").read_text())

    service.accepted("new_project_from_template", directory=str(templates), name="empty_rail")
    result = service.accepted("add_instance", name="first", definition={"file": str(source)})["result"]
    assert result["note"]
    field = "series_force_absolute_tolerance_newtons"
    assert service.accepted("check")["result"]["refusals"][0]["property"] == field
    service.accepted("set_property", subject={"settings": "simulation_settings"}, property=field, value=0.1)
    assert service.accepted("check")["result"]["passed"]
    service.accepted("save_vehicle_project_as", directory=str(projects), name="with_example")
    composed = json.loads((projects / "with_example.vehicle_project.json").read_text())
    first, = composed["model"]["subsystems"]
    for model in (new["model"], first["model"]):
        frame = next(row for row in model["initial_state"]["free_bodies"]
                     if row["body_name"] == "front_bogie_frame")
        assert frame["position_meters"]["x"] == 8.0
        assert "right.front" in [row["interface_name"] for row in model["wheel_rail_contact_declaration"]["interfaces"]]
    startup = json.loads((car / "startup_states/moving_startup_60kmh.json").read_text())
    for settings in (new["run"], composed["run"]):
        assert settings["wheel_rail_contact"]["parameters"]["wheel"]["profile"] == profile
        assert settings["load_condition_identifier"] == startup["load_condition_identifier"]

    # A mechanical example gets the complete run environment even without wheel-rail settings.
    edited["model"]["wheel_rail_contact_declaration"] = None
    initial = edited["model"]["initial_state"]["value"]
    initial["contact_carriers"] = []
    edited["model"]["initial_state"] = initial
    source.write_text(json.dumps(edited))
    service.accepted("new_project_from_example", **start)
    service.accepted("save_vehicle_project_as", directory=str(projects), name="mechanical_example")
    saved = json.loads((projects / "mechanical_example.vehicle_project.json").read_text())
    expected = json.loads(template.read_text())["run"]
    expected["simulation"] = json.loads((templates / "gz18.simulation.json").read_text())
    assert saved["run"] == expected
    assert saved["model"]["wheel_rail_contact_declaration"] is None


def verify_rebuild_after_removing_root_bodies(service, templates, library, projects):
    service.accepted("new_project_from_example", file=str(library / "subsystem.json"),
                     run_template_path=str(templates / "empty_rail.vehicle_project.json"),
                     simulation_settings_path=str(templates / "gz18.simulation.json"))

    def tree_keys():
        nodes = service.accepted("get_model_tree")["result"]["nodes"]
        return {row["key"] for row, _ in rows_of(nodes)}

    name = "rebuilt_gz18"
    file = projects / f"{name}.vehicle_project.json"
    service.accepted("save_vehicle_project_as", directory=str(projects), name=name)
    original_run = json.loads(file.read_text())["run"]
    assert original_run["wheel_rail_contact"] is not None
    assert "contact_carriers" in tree_keys()
    outline = service.accepted("get_outline")["result"]
    bodies = [element for element in outline["elements"] if element["kind"] == "rigid_body"]
    assert len(bodies) == 17
    for body in bodies:
        impact = service.accepted("get_removal_consequences", element=body)
        removed = service.accepted("remove_element", element=body)
        assert removed["result"] == impact["result"] and removed["revision"] == impact["revision"] + 1

    assert not service.accepted("get_outline")["result"]["elements"]
    cleared_tree = tree_keys()
    assert {"wheel", "contact_computation"} <= cleared_tree and "contact_carriers" not in cleared_tree
    service.accepted("undo")
    assert "contact_carriers" in tree_keys()
    service.accepted("redo")
    assert tree_keys() == cleared_tree
    service.accepted("save_vehicle_project")
    cleared = json.loads(file.read_text())
    assert cleared["model"]["wheel_rail_contact_declaration"] is None
    assert cleared["run"] == original_run

    train = json.loads((library / "consists/three_car.json").read_text())["model"]
    for instance in train["subsystems"]:
        car = instance["name"]
        added = service.accepted("add_instance", name=car,
                                 definition={"file": str(library / "subsystem.json")})
        assert "note" not in added["result"]
        for placement in instance["initial_values"]["free_bodies"]:
            subject = {"element": {"kind": "rigid_body", "name": f"{car}/{placement['target']}"}}
            fields = service.accepted("get_properties", subject=subject)["result"]["properties"]
            position = next(field["value"] for field in fields if field["name"] == POSITION)
            service.accepted("set_property", subject=subject, property=POSITION,
                             value=[placement["position_meters"]["x"], *position[1:]])

    for force in train["vehicle_definition"]["force_elements"]:
        service.accepted("add_element", kind=force["kind"], name=force["name"],
                         properties={k: v for k, v in force.items() if k not in ("kind", "name")})

    expected_sections = {f"contact_carriers:{instance['name']}" for instance in train["subsystems"]}
    rebuilt_tree = tree_keys()
    assert expected_sections <= rebuilt_tree and "contact_carriers" not in rebuilt_tree
    report = service.accepted("check")["result"]
    assert report["passed"], report
    service.accepted("save_vehicle_project")
    assert json.loads(file.read_text())["run"] == original_run
    service.accepted("open_vehicle_project", directory=str(projects), name=name)
    assert tree_keys() == rebuilt_tree
    report = service.accepted("check")["result"]
    assert report["passed"], report


def verify_visual_assets(service, arguments, projects, expected_count):
    """Check drawing data, lossless storage and the scope of a visual edit."""
    source = json.loads(Path(arguments["visual_definition_path"]).read_text())
    service.accepted("open_vehicle", **arguments)
    geometry = service.accepted("get_visual_geometry")["result"]
    assert not geometry["problems"]
    assert len(geometry["parts"]) == len(source["parts"]) == expected_count
    for drawing, part in zip(geometry["parts"], source["parts"], strict=True):
        expected = {key: value for key, value in part.items()
                    if key not in ("label", "name", "body_name")}
        expected["body"] = {"kind": "rigid_body", "name": part["body_name"]}
        expected["element"] = {"kind": "visual_" + part["shape"], "name": part["name"]}
        if part["shape"] == "box":
            expected.setdefault("corner_radius_meters", 0)
        assert drawing == expected, part["name"]
    contact = json.loads(Path(arguments["contact_record_path"]).read_text())
    (section,) = geometry["wheel_sections"]
    assert section["interfaces"] == [row["interface_name"] for row in contact["declaration"]["interfaces"]]
    assert section["section"] == {
        key: value for key, value in source["wheel_visual"].items() if key.endswith("_meters")}

    name = source["vehicle_name"].lower()
    location = {"name": name, "directory": str(projects)}
    project_file = projects / (name + ".vehicle_project.json")
    service.accepted("save_vehicle_project_as", **location)
    original = json.loads(project_file.read_text())
    assert original["model"]["visual_definition"] == source
    service.accepted("open_vehicle_project", **location)
    assert service.accepted("get_visual_geometry")["result"] == geometry

    first = next(part for part in geometry["parts"] if part["shape"] == "box")
    size = [value * 2 for value in first["size_meters"]]
    service.accepted("set_property", subject={"element": first["element"]},
                     property="size_meters", value=size)
    service.accepted("save_vehicle_project")
    edited = json.loads(project_file.read_text())
    original_part = next(part for part in original["model"]["visual_definition"]["parts"]
                         if part["name"] == first["element"]["name"])
    original_part["size_meters"] = size
    assert edited == original, "a visual edit changed another part or engineering input"


def verify_visual_editing(service, templates):
    service.accepted("new_project_from_template", directory=str(templates), name="single_body")
    assert service.accepted("check")["result"]["passed"]

    def get_parts():
        return service.accepted("get_visual_geometry")["result"]["parts"]

    original = get_parts()
    box = original[0]["element"]
    properties = {"body_name": "body"}
    sphere = {"kind": "visual_sphere", "name": "body"}  # Separate from the body's namespace.
    added = service.accepted("add_element", **sphere, properties={**properties, "radius_meters": 0.17})
    assert service.accepted("get_preview")["result"]["preview"]["project_revision"] == added["revision"]
    assert get_parts()[-1]["element"] == sphere
    service.refused("add_element", kind="visual_cylinder", name=sphere["name"], properties=properties)
    service.refused("set_property", subject={"element": box}, property="name", value=sphere["name"])
    zero_ends = {"start_in_body_frame_meters": [1, 0, 0], "end_in_body_frame_meters": [1, 0, 0]}
    cylinder = {"kind": "visual_cylinder", "name": "tube"}
    service.refused("add_element", **cylinder, properties={**properties, **zero_ends})
    service.accepted("add_element", **cylinder, properties={**properties, **zero_ends,
                     "end_in_body_frame_meters": [1, 2, 0], "appearance": "accent"})
    service.accepted("set_property", subject={"element": box}, property="corner_radius_meters", value=0.5)
    before = get_parts()
    assert before[-1]["appearance"] == "accent" and before[0]["corner_radius_meters"] == 0.5
    for element, key, invalid in ((box, "size_meters", [1, 0.9, 1]), (box, "color", "#12345G"),
                                  (cylinder, "radius_meters", 0), (sphere, "appearance", "unlisted")):
        service.refused("set_property", subject={"element": element}, property=key, value=invalid)
    assert get_parts() == before
    assert "note" not in service.accepted("get_removal_consequences", element=sphere)["result"]
    assert service.accepted("remove_element", element=sphere)["result"]["removed_elements"] == [sphere]
    assert get_parts() == [p for p in before if p["element"] != sphere]
    service.accepted("undo")
    assert get_parts() == before

    # Styling an unfinished mechanical model must not certify its last good poses as current.
    good_revision = service.accepted("get_preview")["result"]["preview"]["project_revision"]
    service.accepted("set_property", subject={"element": original[0]["body"]},
                     property="mass_kilograms", value=0)
    assert not service.accepted("check")["result"]["passed"]
    service.accepted("set_property", subject={"element": sphere}, property="appearance", value="dark")
    assert service.accepted("get_preview")["result"]["preview"]["project_revision"] == good_revision


def verify_visual_references(service, gz18, projects):
    """Renaming/deleting a display reference changes that role, not its human-readable labels."""
    service.accepted("open_vehicle", **gz18)
    location = {"directory": str(projects), "name": "display_roles"}
    service.accepted("save_vehicle_project_as", **location)
    project_file = projects / "display_roles.vehicle_project.json"

    def saved_visual():
        service.accepted("save_vehicle_project")
        return json.loads(project_file.read_text())["model"]["visual_definition"]

    original = saved_visual()
    car = original["display_bindings"]["carbody"]["body_name"]
    car_element = {"kind": "rigid_body", "name": car}
    axes = next(p for p in original["parts"] if p["shape"] == "axes" and p["body_name"] == car)
    axes_element = {"kind": "visual_axes", "name": axes["name"]}
    service.refused("remove_element", element=axes_element)
    service.refused("set_property", subject={"element": axes_element}, property="length_meters", value=1)
    renamed = {**car_element, "name": "passenger_body"}
    service.accepted("set_property", subject={"element": car_element}, property="name", value=renamed["name"])
    expected = deepcopy(original)
    expected["display_bindings"]["carbody"]["body_name"] = renamed["name"]
    for part in expected["parts"]:
        if part["body_name"] == car:
            part["body_name"] = renamed["name"]
    assert saved_visual() == expected
    service.accepted("open_vehicle_project", **location)
    assert axes_element in service.accepted("remove_element", element=renamed)["result"]["removed_elements"]
    remaining = saved_visual()
    assert not remaining["display_bindings"].get("carbody")
    assert remaining["parts"] == [p for p in expected["parts"] if p["body_name"] != renamed["name"]]
    service.accepted("undo")
    assert saved_visual() == expected

    declaration = json.loads(Path(gz18["contact_record_path"]).read_text())["declaration"]
    carrier = declaration["carriers"][0]
    old = carrier["carrier_name"]
    service.accepted("add_element", kind="fixed_frame", name="ceiling", properties={"body_name": "world"})
    carrier_subject = {"element": {"kind": "contact_carrier", "name": old}}
    for owner in ("world", "ceiling"):
        error = service.refused("set_property", subject=carrier_subject, property="body_name", value=owner)
        assert error["subject"] == carrier_subject and error["property"] == "body_name" and owner in error["message"]
    service.accepted("undo")
    service.accepted("set_property", subject={"element": {"kind": "contact_carrier", "name": old}},
                     property="carrier_name", value="renamed_carrier")
    assert saved_visual() == expected  # The display binding refers to its body, not the carrier name.
    wheels = [i["interface_name"] for i in declaration["interfaces"] if i["carrier_name"] == old]
    interface = {"kind": "contact_interface", "name": wheels[0]}
    service.accepted("set_property", subject={"element": interface}, property="interface_name", value="renamed_wheel")
    for label in expected["wheel_visual"]["labels"]:
        if label["interface_name"] == interface["name"]:
            label["interface_name"] = "renamed_wheel"
    assert saved_visual() == expected
    service.accepted("remove_element", element={"kind": "contact_carrier", "name": "renamed_carrier"})
    remaining = saved_visual()
    assert remaining["display_bindings"]["carriers"] == [row for row in expected["display_bindings"]["carriers"]
                                                        if row["carrier_body_name"] != carrier["body_name"]]
    assert remaining["wheel_visual"]["labels"] == [label for label in expected["wheel_visual"]["labels"]
                                                  if label["interface_name"] not in ["renamed_wheel", *wheels]]
    service.accepted("undo")
    assert saved_visual() == expected


def main():
    vehicle_library = Path(sys.argv[2]).resolve() / "vehicle_library"
    templates = vehicle_library.parent / "apps/vehicle_modeling_web/project_templates"
    work_directory = Path(sys.argv[3]).resolve()
    service_command = [str(Path(sys.argv[1]).resolve()), "--data-root", str(vehicle_library.parent),
                       "--examples-root", str(work_directory / "examples")]
    shutil.rmtree(work_directory, ignore_errors=True)
    work_directory.mkdir(parents=True)
    gz18, irw = ({"simulation_settings_path": str(templates / (name + ".simulation.json")),
                  "track_cross_section_path": str(vehicle_library.parent / "track_library/cross_sections/standard_gauge.json"),
                  "track_geometry_path": str(vehicle_library.parent / "track_library/geometries/straight_level_2000m.json"),
                  "vehicle_definition_path": str(vehicle_library / name / "vehicle_definition.json"),
                  "startup_state_path": str(vehicle_library / name / "startup_states" /
                                            "moving_startup_60kmh.json"),
                  "contact_record_path": str(vehicle_library / name / "contact_record.json"),
                  "visual_definition_path": str(vehicle_library / name / "visualization" /
                                                "visual_definition.json")}
                 for name in ("gz18", "irw"))
    reference_files = {path: path.read_bytes() for name in ("gz18", "irw")
                       for path in sorted((vehicle_library / name).rglob("*")) if path.is_file()}
    service = Service(service_command)

    refusal = service.refused("get_outline")
    assert refusal["subject"] is None and refusal["property"] is None

    opened = service.accepted("open_vehicle", **gz18)
    assert (opened["revision"], opened["can_undo"], opened["can_redo"]) == (0, False, False)
    assert opened["result"] == {}

    kinds = service.accepted("describe_element_kinds")["result"]["element_kinds"]
    assert [kind["kind"] for kind in kinds] == ELEMENT_KINDS
    for kind in kinds:
        assert set(kind) - {"link"} == {"kind", "title", "attachment", "properties"} and is_title(kind["title"])
        if kind["kind"] in ("series_spring_viscous_damper", "point_to_point_series_spring_bilinear_damper"):
            assert is_title(kind["link"]["title"])
            assert kind["link"]["subject"] == {"settings": "simulation_settings"}
        else:
            assert "link" not in kind
    assert len({kind["title"]["en"] for kind in kinds}) == len(kinds), "two kinds share a title"
    described = {kind["kind"]: kind["properties"] for kind in kinds}
    # A rigid body's properties are shown in sections, each one run of
    # consecutive properties: mass and inertia, reference frame, then body frame.
    body_sections = [prop["section"]["en"] if prop["section"] else None
                     for prop in described["rigid_body"]]
    assert body_sections[0] is None and all(body_sections[1:]), body_sections
    runs = [section for index, section in enumerate(body_sections[1:], start=1)
            if section != body_sections[index - 1]]
    assert len(runs) == len(set(runs)) == 3, body_sections
    appearance_fields = {"visual_box": ["appearance", "color", "corner_radius_meters"],
                         "visual_cylinder": ["appearance", "color"], "visual_sphere": ["appearance", "color"]}
    for kind, properties in described.items():
        if kind != "rigid_body":
            grouped = [prop for prop in properties if prop["section"] is not None]
            assert [prop["name"] for prop in grouped] == appearance_fields.get(kind, [])
            if grouped:
                section = grouped[0]["section"]
                assert is_title(section) and all(prop["section"] == section for prop in grouped)

    for kind, properties in described.items():
        assert properties
        for description in properties:
            require_description(description, kind)
        # Exactly one property is the element's own name.
        assert [prop["value_kind"] for prop in properties].count("element_name") == 1
    for word in SETTINGS_WORDS:
        settings = service.accepted("get_properties", subject={"settings": word})["result"]
        for prop in settings["properties"]:
            require_description(prop)
    suspension_kind = {prop["name"]: prop for prop in described["translational_spring_damper"]}
    assert suspension_kind["stiffness_newtons_per_meter"]["value_kind"] == "vector3"
    assert suspension_kind["name"]["value_kind"] == "element_name"
    assert suspension_kind["reference_frame_name"]["referenced_kinds"] == [
        "rigid_body", "fixed_frame", "angle_driven_frame"]
    rigid_body_kind = {prop["name"]: prop for prop in described["rigid_body"]}
    assert rigid_body_kind[POSITION]["value_kind"] == "vector3"
    # Whether a rigid body moves freely is its attachment, not a property.
    assert "moves_freely_in_world" not in rigid_body_kind
    interface_kind = {prop["name"]: prop for prop in described["contact_interface"]}
    assert interface_kind["independent_wheel_revolute_joint_name"]["optional"] is True
    assert interface_kind["carrier_name"]["optional"] is False
    assert interface_kind["side"]["value_kind"] == "token"
    damper_kind = {prop["name"]: prop for prop in described["saturated_piecewise_linear_damper"]}
    row_fields = damper_kind["curve"]["row_fields"]

    outline = service.accepted("get_outline")["result"]
    assert set(outline) == {"vehicle_name", "elements", "element_groups",
                            "contact_record_present"}
    assert outline["vehicle_name"] == "GZ18"
    assert outline["element_groups"] == []
    assert outline["contact_record_present"] is True
    suspension = {"kind": "translational_spring_damper",
                  "name": "front_leading_left_primary_suspension"}
    assert suspension in outline["elements"]
    assert all(element["kind"] in ELEMENT_KINDS for element in outline["elements"])
    for props, field, kind in (
            (interface_kind, "carrier_name", "contact_carrier"),
            (interface_kind, "wheel_body_name", "rigid_body"),
            (interface_kind, "independent_wheel_revolute_joint_name", "revolute_joint")):
        assert props[field]["candidates"] == [e for e in outline["elements"] if e["kind"] == kind]

    def readings_of(element):
        properties = service.accepted("get_properties",
                                      subject={"element": element})["result"]["properties"]
        kind_properties = {prop["name"]: prop for prop in described[element["kind"]]}
        for reading in properties:
            static_fields = {key: value for key, value in reading.items() if key not in ("value", "candidates")}
            assert static_fields == {key: value for key, value in kind_properties[reading["name"]].items()
                                     if key != "candidates"}
        return {prop["name"]: prop for prop in properties}

    def properties_of(element):
        return {name: reading["value"] for name, reading in readings_of(element).items()}

    def outline_elements():
        return service.accepted("get_outline")["result"]["elements"]

    # The reference contact record's carriers and interfaces are listed and
    # read, each naming itself by its element_name property.
    for kind, name_property in zip(CONTACT_ELEMENT_KINDS, ("carrier_name", "interface_name")):
        contact_elements = [element for element in outline["elements"] if element["kind"] == kind]
        assert contact_elements, kind
        for element in contact_elements:
            assert properties_of(element)[name_property] == element["name"]
    first_interface = next(element for element in outline["elements"]
                           if element["kind"] == "contact_interface")
    interface_readings = readings_of(first_interface)
    assert interface_readings["side"]["value"] in interface_readings["side"]["choices"]
    joint_reading = interface_readings["independent_wheel_revolute_joint_name"]
    assert joint_reading["value"] is None and joint_reading["editable"] is True

    # A jointed body has no independent initial pose: its kind can
    # edit those properties, this body cannot, and an edit of one is refused.
    jointed_body = {"kind": "rigid_body", "name": "front_leading_left_axlebox_carrier"}
    jointed_readings = readings_of(jointed_body)
    for name in FREE_ONLY_PROPERTIES:
        assert rigid_body_kind[name]["editable"]
        assert name not in jointed_readings
    assert jointed_readings["mass_kilograms"]["editable"]
    refusal = service.refused("set_property", subject={"element": jointed_body},
                              property=POSITION, value=[1.0, 0.0, 0.0])
    assert refusal["subject"] == {"element": jointed_body} and refusal["property"] == POSITION

    stiffness = properties_of(suspension)["stiffness_newtons_per_meter"]
    assert is_vector(stiffness)
    edited_stiffness = [component * 1.25 for component in stiffness]

    edited = service.accepted("set_property", subject={"element": suspension},
                              property="stiffness_newtons_per_meter", value=edited_stiffness)
    assert (edited["revision"], edited["can_undo"], edited["can_redo"]) == (1, True, False)
    assert edited["result"] == {"subject": {"element": suspension}}
    assert properties_of(suspension)["stiffness_newtons_per_meter"] == edited_stiffness

    # Missing records and mismatched start-up bindings keep the edited session.
    without_contact = {key: value for key, value in gz18.items() if key != "contact_record_path"}
    refused_opens = (
        without_contact,
        {**gz18, "contact_record_path": str(vehicle_library / "absent_contact_record.json")},
        {**gz18, "contact_record_path": irw["contact_record_path"]},
    )
    for arguments in refused_opens:
        refusal = service.refused("open_vehicle", **arguments)
        assert refusal["subject"] is None and refusal["property"] is None
        kept = service.accepted("get_outline")
        assert kept["result"]["vehicle_name"] == "GZ18"
        assert (kept["revision"], kept["can_undo"], kept["can_redo"]) == (1, True, False)
    assert properties_of(suspension)["stiffness_newtons_per_meter"] == edited_stiffness

    checked = service.accepted("check")
    assert checked["revision"] == 1
    report = checked["result"]
    assert set(report) == {"passed", "refusals", "warnings", "coverage_statements"}
    assert report["passed"] and report["refusals"] == [] and report["warnings"] == []
    assert report["coverage_statements"] and all(report["coverage_statements"])

    preview = service.accepted("get_preview")["result"]["preview"]
    assert preview["project_revision"] == 1
    require_drawings_name_outline_elements(preview, outline)
    undone = service.accepted("undo")
    assert (undone["revision"], undone["can_undo"], undone["can_redo"]) == (2, False, True)
    assert properties_of(suspension)["stiffness_newtons_per_meter"] == stiffness
    stale = service.accepted("get_preview")
    assert stale["revision"] == 2 and stale["result"]["preview"]["project_revision"] == 1

    refusal = service.refused("set_property", subject={"element": suspension}, property="name",
                              value="")
    assert refusal["subject"] == {"element": suspension} and refusal["property"] == "name"
    refusal = service.refused("set_property", subject={"element": suspension}, property="name",
                              value="bogie/part")
    assert refusal["subject"] == {"element": suspension} and refusal["property"] == "name"
    assert "/" in refusal["message"]
    refusal = service.refused("set_property", subject={"element": suspension}, property="name",
                              value=1.0)
    assert refusal["subject"] == {"element": suspension} and refusal["property"] == "name"
    unchanged = service.accepted("get_outline")
    assert (unchanged["revision"], unchanged["can_undo"], unchanged["can_redo"]) == (2, False, True)
    assert properties_of(suspension)["name"] == suspension["name"]

    redone = service.accepted("redo")
    assert (redone["revision"], redone["can_undo"], redone["can_redo"]) == (3, True, False)
    assert properties_of(suspension)["stiffness_newtons_per_meter"] == edited_stiffness

    refusal = service.refused("rename_vehicle")
    assert refusal["subject"] is None and refusal["property"] is None

    # Structural edits: a free body is created, a frame on it and a force
    # element from that frame to an existing one; the body is renamed, and
    # its frame follows; the removal's consequences are asked, then the body
    # is removed with what refers to it; undo brings it back.
    opened_outline = outline_elements()
    body = {"kind": "rigid_body", "name": "service_box"}
    created = service.accepted("add_element", kind="rigid_body", name="service_box", properties={
        "mass_kilograms": 10.0,
        "inertia_moments_about_center_of_mass_kilogram_square_meters": [1.0, 1.0, 1.0],
        POSITION: [0.0, 0.0, -2.0]},
                               attachment={"free": True})
    assert created["result"] == {"element": body} and created["revision"] == 4
    body_readings = readings_of(body)
    assert body_readings[POSITION]["value"] == [0.0, 0.0, -2.0]
    assert body_readings[POSITION]["editable"]
    frame = {"kind": "fixed_frame", "name": "service_box_top"}
    assert service.accepted("add_element", kind="fixed_frame", name=frame["name"], properties={
        "body_name": body["name"], "position_in_body_frame_meters": [0.0, 0.0, -0.5]},
    )["result"] == {"element": frame}
    spring = {"kind": "translational_spring_damper", "name": "service_spring"}
    assert service.accepted("add_element", kind=spring["kind"], name=spring["name"], properties={
        "reference_frame_name": frame["name"],
        "opposite_frame_name": properties_of(suspension)["reference_frame_name"]},
    )["result"] == {"element": spring}

    refusal = service.refused("add_element", kind="fixed_frame", name="frame_without_body",
                              properties={})
    assert refusal["subject"] == {"element": {"kind": "fixed_frame", "name": "frame_without_body"}}
    assert refusal["property"] == "body_name"
    refusal = service.refused("add_element", kind="fixed_frame", name="frame_with_bad_body",
                              properties={"body_name": 3.0})
    assert refusal["subject"] == {"element": {"kind": "fixed_frame", "name": "frame_with_bad_body"}}
    assert refusal["property"] == "body_name"

    renamed_body = {"kind": "rigid_body", "name": "service_crate"}
    renamed = service.accepted("set_property", subject={"element": body}, property="name",
                               value=renamed_body["name"])
    assert renamed["result"] == {"subject": {"element": renamed_body}}
    assert properties_of(frame)["body_name"] == renamed_body["name"]
    assert renamed_body in outline_elements() and body not in outline_elements()

    assert service.accepted("check")["result"]["passed"]
    cube = {"kind": "visual_box", "name": "service_box_cube"}

    revision_before_query = service.accepted("get_outline")["revision"]
    consequences = service.accepted("get_removal_consequences", element=renamed_body)
    assert consequences["result"] == {"removed_elements": [renamed_body, frame, spring, cube]}
    assert consequences["revision"] == revision_before_query
    removed = service.accepted("remove_element", element=renamed_body)
    assert removed["result"] == consequences["result"]
    assert removed["revision"] == revision_before_query + 1
    assert outline_elements() == opened_outline
    service.accepted("undo")
    assert renamed_body in outline_elements() and spring in outline_elements()

    # Values are read as the property's value kind: a token, a reference
    # naming none, and a curve by its row fields.
    lateral_damper = {"kind": "series_spring_viscous_damper", "name": "front_lateral_damper"}
    refusal = service.refused("set_property", subject={"element": lateral_damper}, property="axis",
                              value="diagonal")
    assert refusal["subject"] == {"element": lateral_damper} and refusal["property"] == "axis"
    joint_name = next(element["name"] for element in outline["elements"]
                      if element["kind"] == "revolute_joint")
    for joint in (joint_name, None):
        service.accepted("set_property", subject={"element": first_interface},
                         property="independent_wheel_revolute_joint_name", value=joint)
        assert properties_of(first_interface)["independent_wheel_revolute_joint_name"] == joint
        # An argument left out is not a null: without its value the edit is
        # refused and the reference keeps what it names.
        before = service.accepted("get_outline")
        service.refused("set_property", subject={"element": first_interface},
                        property="independent_wheel_revolute_joint_name")
        assert properties_of(first_interface)["independent_wheel_revolute_joint_name"] == joint
        after = service.accepted("get_outline")
        assert (after["revision"], after["can_undo"], after["can_redo"]) == (
            before["revision"], before["can_undo"], before["can_redo"])
    # Nor is a missing properties object an empty one.
    before = service.accepted("get_outline")
    service.refused("add_element", kind="rigid_body", name="body_without_properties",
                    attachment={"free": True})
    after = service.accepted("get_outline")
    assert after["result"]["elements"] == before["result"]["elements"]
    assert after["revision"] == before["revision"]
    yaw_damper = next(element for element in outline["elements"]
                      if element["kind"] == "saturated_piecewise_linear_damper")
    curve = properties_of(yaw_damper)["curve"]
    # The vehicle file states each curve point under its record members' own
    # names, which are the row fields.
    vehicle_file = json.loads(Path(gz18["vehicle_definition_path"]).read_text())
    assert curve and curve == next(row["curve"] for row in vehicle_file["force_elements"]
                                   if row["name"] == yaw_damper["name"])
    assert all(set(row) == set(row_fields) for row in curve)
    steeper = [{field: row[field] * 2.0 for field in row_fields} for row in curve]
    service.accepted("set_property", subject={"element": yaw_damper}, property="curve",
                     value=steeper)
    assert properties_of(yaw_damper)["curve"] == steeper
    refusal = service.refused("set_property", subject={"element": yaw_damper}, property="curve",
                              value=[{row_fields[0]: 0.0}])
    assert refusal["subject"] == {"element": yaw_damper} and refusal["property"] == "curve"

    # An unfinished project opens; a mismatched contact declaration is
    # reported by check and leaves the preview absent.
    contact = json.loads(Path(irw["contact_record_path"]).read_text())
    missing_body = "missing_wheel_body"
    contact["declaration"]["interfaces"][0]["wheel_body_name"] = missing_body
    bad_contact_path = work_directory / "contact_with_missing_wheel.json"
    bad_contact_path.write_text(json.dumps(contact))
    opened = service.accepted("open_vehicle", **{**irw, "contact_record_path": str(bad_contact_path)})
    assert (opened["revision"], opened["can_undo"], opened["can_redo"]) == (0, False, False)
    interface = contact["declaration"]["interfaces"][0]
    require_check_refusal(service, {"element": {"kind": "contact_interface",
                                                "name": interface["interface_name"]}},
                          missing_body, "wheel_body_name")
    assert service.accepted("get_preview")["result"]["preview"] is None

    reopened = service.accepted("open_vehicle", **irw)
    assert (reopened["revision"], reopened["can_undo"], reopened["can_redo"]) == (0, False, False)
    irw_outline = service.accepted("get_outline")["result"]
    assert irw_outline["vehicle_name"] == "IRW" and irw_outline["contact_record_present"] is True
    assert service.accepted("check")["result"]["passed"]
    irw_preview = service.accepted("get_preview")["result"]["preview"]
    assert irw_preview["project_revision"] == 0
    require_drawings_name_outline_elements(irw_preview, irw_outline)

    for arguments, count in ((gz18, 50), (irw, 78)):
        verify_visual_assets(service, arguments, work_directory, count)
    verify_example_model(service, templates, vehicle_library / "gz18", work_directory)
    verify_rebuild_after_removing_root_bodies(service, templates, vehicle_library / "gz18", work_directory)
    verify_visual_editing(service, templates)
    verify_visual_references(service, gz18, work_directory)
    verify_instance_preview(service, vehicle_library.parent, templates, work_directory / "subsystems")
    service.finish()

    verify_simulation_settings(service_command, templates, gz18, irw, work_directory)
    verify_model_tree_and_settings(service_command, gz18, irw)
    verify_preload_and_running_start(service_command, gz18)
    verify_attachments(service_command, gz18, irw)
    verify_free_body_properties(service_command, gz18, work_directory)
    verify_project_track(service_command, gz18, work_directory)
    verify_new_project_from_template(service_command, templates, work_directory)
    verify_prescribed_force(service_command, templates, work_directory)
    verify_point_plane_contact(service_command, templates)
    verify_orientations(service_command, irw, templates)
    verify_saving_and_reopening(service_command, gz18, irw, work_directory)
    verify_constraints(service_command, vehicle_library.parent / "mechanism_library", work_directory)
    verify_revolute_spring_damper(service_command, vehicle_library.parent / "mechanism_library",
                                  work_directory)
    verify_couplings(service_command, vehicle_library.parent / "mechanism_library", work_directory)
    assert {path: path.read_bytes() for path in reference_files} == reference_files, (
        "a reference vehicle's file changed")
    print("vehicle modelling service protocol passed")


if __name__ == "__main__":
    main()
