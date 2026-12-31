#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "../vehicle_project/configuration_record_comparison.h"
#include "orvd/configuration/load_vehicle_definition.h"
#include "strict_json.h"
#include "vehicle_definition_json_reading_and_writing.h"
#include "vehicle_definition_validation.h"

namespace {

using orvd::configuration::LoadVehicleDefinitionFromJsonFile;

// Three bodies, each exercising a different path: a free body with a non-zero
// centre of mass and a frame on it, a welded placeholder, and a body reached
// through a revolute joint. Nothing here is degenerate: every value a mutation
// below changes is one this record actually distinguishes.
constexpr std::string_view kRecord = R"json({
  "vehicle_name": "assembly_fixture",
  "mechanical_definition_identifier": "assembly_fixture_reference_mechanics",
  "mechanical_track_station_layout": {
    "wheel_pair_station_reference_body_names": ["front_bogie_leading_wheelset"]
  },
  "rigid_bodies": [
    {
      "name": "carbody",
      "moves_freely_in_world": true,
      "mass_kilograms": 30000.0,
      "center_of_mass_in_body_frame_meters": {"x": 0.0, "y": 0.0, "z": -1.25},
      "inertia_moments_about_center_of_mass_kilogram_square_meters":
        {"x": 60000.0, "y": 1300000.0, "z": 1330000.0},
      "inertia_products_about_center_of_mass_kilogram_square_meters":
        {"x": 110.0, "y": -220.0, "z": 330.0}
    },
    {
      "name": "front_carbody_interface_body",
      "moves_freely_in_world": false,
      "mass_kilograms": 1.0,
      "center_of_mass_in_body_frame_meters": {"x": 0.0, "y": 0.0, "z": 0.0},
      "inertia_moments_about_center_of_mass_kilogram_square_meters":
        {"x": 1.0, "y": 1.0, "z": 1.0},
      "inertia_products_about_center_of_mass_kilogram_square_meters":
        {"x": 0.0, "y": 0.0, "z": 0.0}
    },
    {
      "name": "front_bogie_leading_left_axlebox_carrier",
      "moves_freely_in_world": false,
      "mass_kilograms": 1.0,
      "center_of_mass_in_body_frame_meters": {"x": 0.0, "y": 0.0, "z": 0.0},
      "inertia_moments_about_center_of_mass_kilogram_square_meters":
        {"x": 1.0, "y": 1.0, "z": 1.0},
      "inertia_products_about_center_of_mass_kilogram_square_meters":
        {"x": 0.0, "y": 0.0, "z": 0.0}
    },
    {
      "name": "front_bogie_leading_wheelset",
      "moves_freely_in_world": true,
      "mass_kilograms": 1800.0,
      "center_of_mass_in_body_frame_meters": {"x": 0.0, "y": 0.0, "z": 0.0},
      "inertia_moments_about_center_of_mass_kilogram_square_meters":
        {"x": 1050.0, "y": 1640.0, "z": 1070.0},
      "inertia_products_about_center_of_mass_kilogram_square_meters":
        {"x": 0.0, "y": 0.0, "z": 0.0}
    },
    {
      "name": "longibar",
      "moves_freely_in_world": false,
      "mass_kilograms": 24.0,
      "center_of_mass_in_body_frame_meters": {"x": 0.0, "y": 0.0, "z": 0.0},
      "inertia_moments_about_center_of_mass_kilogram_square_meters":
        {"x": 1.4, "y": 0.02, "z": 1.4},
      "inertia_products_about_center_of_mass_kilogram_square_meters":
        {"x": 0.0, "y": 0.0, "z": 0.0}
    }
  ],
  "fixed_frames": [
    {
      "name": "front_carbody_interface_mount",
      "body_name": "carbody",
      "position_in_body_frame_meters": {"x": 7.85, "y": 0.0, "z": -1.0},
      "rotation_in_body_frame": {"form": "aligned_with_body"}
    },
    {
      "name": "front_bogie_leading_left_axlebox_pivot",
      "body_name": "front_bogie_leading_wheelset",
      "position_in_body_frame_meters": {"x": 0.0, "y": -1.0, "z": 0.0},
      "rotation_in_body_frame": {"form": "aligned_with_body"}
    },
    {
      "name": "longibar_parent_frame",
      "body_name": "front_bogie_leading_left_axlebox_carrier",
      "position_in_body_frame_meters": {"x": 0.1, "y": -0.2, "z": 0.3},
      "rotation_in_body_frame": {
        "form": "matrix_rows",
        "rows": [
          {"x": 0.0, "y": -1.0, "z": 0.0},
          {"x": 1.0, "y": 0.0, "z": 0.0},
          {"x": 0.0, "y": 0.0, "z": 1.0}
        ]
      }
    },
    {
      "name": "longibar_child_frame",
      "body_name": "longibar",
      "position_in_body_frame_meters": {"x": 0.0, "y": -0.4, "z": 0.0},
      "rotation_in_body_frame": {"form": "aligned_with_body"}
    }
  ],
  "angle_driven_frames": [],
  "revolute_joints": [
    {
      "name": "front_bogie_leading_left_axlebox_pivot_joint",
      "parent_frame_name": "front_bogie_leading_left_axlebox_pivot",
      "child_frame_name": "front_bogie_leading_left_axlebox_carrier",
      "axis_in_parent_frame": {"x": 0.0, "y": 1.0, "z": 0.0},
      "damping_newton_metre_seconds_per_radian": 0.0
    }
  ],
  "ball_rpy_joints": [
    {
      "name": "longibar_ball",
      "parent_frame_name": "longibar_parent_frame",
      "child_frame_name": "longibar_child_frame",
      "default_roll_pitch_yaw_angles_radians":
        {"x": 0.1, "y": -0.2, "z": 0.3}
    }
  ],
  "prismatic_joints": [],
  "weld_joints": [
    {
      "name": "front_carbody_interface_body_weld",
      "parent_frame_name": "front_carbody_interface_mount",
      "child_frame_name": "front_carbody_interface_body"
    }
  ],
  "force_elements": [
    {
      "kind": "translational_spring_damper",
      "name": "front_left_air_spring",
      "reference_frame_name": "front_bogie_leading_left_axlebox_pivot",
      "opposite_frame_name": "carbody",
      "stiffness_newtons_per_meter": {"x": 185000.0, "y": 190000.0, "z": 230000.0},
      "damping_newton_seconds_per_meter": {"x": 0.0, "y": 0.0, "z": 20000.0}
    },
    {
      "kind": "roll_spring_damper_couple",
      "name": "front_anti_roll_bar",
      "reference_frame_name": "front_bogie_leading_left_axlebox_pivot",
      "opposite_frame_name": "carbody",
      "stiffness_newton_meters_per_radian": 1500000.0,
      "damping_newton_meter_seconds_per_radian": 250.0
    },
    {
      "kind": "series_spring_viscous_damper",
      "name": "front_lateral_damper",
      "reference_frame_name": "front_bogie_leading_left_axlebox_pivot",
      "opposite_frame_name": "carbody",
      "axis": "lateral",
      "series_stiffness_newtons_per_meter": 1000000000.0,
      "series_damping_newton_seconds_per_meter": 60000.0
    },
    {
      "kind": "point_to_point_series_spring_bilinear_damper",
      "name": "point_to_point_damper",
      "reference_frame_name": "longibar_child_frame",
      "opposite_frame_name": "carbody",
      "series_stiffness_newtons_per_meter": 10790000.0,
      "damping_below_knee_newton_seconds_per_meter": 776988.0,
      "knee_force_newtons": 10000.0,
      "damping_above_knee_newton_seconds_per_meter": 50000.0
    },
    {
      "kind": "saturated_piecewise_linear_damper",
      "name": "front_left_yaw_damper",
      "reference_frame_name": "front_bogie_leading_left_axlebox_pivot",
      "opposite_frame_name": "carbody",
      "axis": "longitudinal",
      "curve": [
        {"relative_velocity_meters_per_second": 0.0, "force_newtons": 0.0},
        {"relative_velocity_meters_per_second": 0.02, "force_newtons": 12000.0},
        {"relative_velocity_meters_per_second": 0.04, "force_newtons": 12000.0}
      ]
    },
    {
      "kind": "reference_frame_linear_bushing",
      "name": "longibar_bushing",
      "reference_frame_name": "longibar_child_frame",
      "opposite_frame_name": "carbody",
      "rotational_damping_newton_meter_seconds_per_radian":
        {"x": 4.0, "y": 5.0, "z": 6.0},
      "translational_stiffness_newtons_per_meter":
        {"x": 7.0, "y": 8.0, "z": 9.0},
      "translational_damping_newton_seconds_per_meter":
        {"x": 10.0, "y": 11.0, "z": 12.0}
    },
    {
      "kind": "point_to_point_linear_spring_damper",
      "name":"linear_link", "reference_frame_name":"longibar_child_frame",
      "opposite_frame_name":"carbody", "nominal_length_meters":0.8,
      "stiffness_newtons_per_meter":8000000, "damping_newton_seconds_per_meter":130000
    },
    {
      "kind": "point_to_point_hysteretic_spring",
      "name":"hysteretic_link", "reference_frame_name":"longibar_child_frame",
      "opposite_frame_name":"carbody", "nominal_length_meters":0.9,
      "stiffness_newtons_per_meter":9000000, "hysteresis_ratio":0.25,
      "hysteresis_transition_speed_meters_per_second":0.001
    }
  ],
  "constraints": [],
  "active_torque_couples": [],
  "tyre_road_contacts": []
})json";

void Require(bool condition, std::string_view description) {
    if (!condition) {
        throw std::runtime_error(std::string(description));
    }
}

void Write(const std::filesystem::path& path, std::string_view contents) {
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    output.write(contents.data(), static_cast<std::streamsize>(contents.size()));
    output.close();
    Require(static_cast<bool>(output), "test configuration was not written");
}

std::string ReplaceOnce(std::string source, std::string_view needle, std::string_view replacement) {
    const std::size_t position = source.find(needle);
    if (position == std::string::npos || source.find(needle, position + 1) != std::string::npos) {
        throw std::runtime_error("test mutation did not identify one substring: " +
                                 std::string(needle));
    }
    source.replace(position, needle.size(), replacement);
    return source;
}

void ExpectInvalid(const std::filesystem::path& path, std::string contents,
                   const std::vector<std::string>& diagnostic_fragments) {
    Write(path, contents);
    try {
        static_cast<void>(LoadVehicleDefinitionFromJsonFile(path));
    } catch (const std::invalid_argument& error) {
        for (const std::string& fragment : diagnostic_fragments) {
            Require(std::string_view(error.what()).find(fragment) != std::string_view::npos,
                    "vehicle description was rejected at the wrong diagnostic "
                    "layer: " +
                        std::string(error.what()));
        }
        return;
    }
    throw std::runtime_error("invalid vehicle description was accepted");
}

void CheckRecordIsMappedAndOwned(const std::filesystem::path& path) {
    Write(path, kRecord);
    const auto vehicle = LoadVehicleDefinitionFromJsonFile(path);
    Require(std::filesystem::remove(path), "test configuration was not deleted after loading");

    Require(vehicle.vehicle_name == "assembly_fixture", "vehicle name");
    Require(vehicle.rigid_bodies.size() == 5 && vehicle.fixed_frames.size() == 4 &&
                vehicle.revolute_joints.size() == 1 && vehicle.ball_rpy_joints.size() == 1 &&
                vehicle.weld_joints.size() == 1 &&
                vehicle.force_elements.translational_spring_dampers.size() == 1 &&
                vehicle.force_elements.roll_spring_damper_couples.size() == 1 &&
                vehicle.force_elements.series_spring_viscous_dampers.size() == 1 &&
                vehicle.force_elements.point_to_point_series_spring_bilinear_dampers.size() == 1 &&
                vehicle.force_elements.saturated_piecewise_linear_dampers.size() == 1 &&
                vehicle.force_elements.reference_frame_linear_bushings.size() == 1,
            "record does not carry the entities it declares");

    Require(vehicle.mechanical_track_station_layout.wheel_pair_station_reference_body_names ==
                std::vector<std::string>{"front_bogie_leading_wheelset"},
            "the wheel-pair station reference was not retained");

    const auto& linear = vehicle.force_elements.point_to_point_linear_spring_dampers.at(0);
    const auto& hysteretic = vehicle.force_elements.point_to_point_hysteretic_springs.at(0);
    Require(linear.name == "linear_link" && linear.reference_frame_name == "longibar_child_frame" &&
                linear.opposite_frame_name == "carbody" &&
                linear.parameters.nominal_length_meters == 0.8 &&
                linear.parameters.stiffness_newtons_per_meter == 8000000.0 &&
                linear.parameters.damping_newton_seconds_per_meter == 130000.0 &&
                hysteretic.name == "hysteretic_link" &&
                hysteretic.parameters.nominal_length_meters == 0.9 &&
                hysteretic.parameters.stiffness_newtons_per_meter == 9000000.0 &&
                hysteretic.parameters.hysteresis_ratio == 0.25 &&
                hysteretic.parameters.hysteresis_transition_speed_meters_per_second == 0.001,
            "shared point-to-point definitions lost parameters or local endpoints");

    // Each constitutive family maps its own fields, in its own order. The three
    // stiffness components differ so a transposed read fails.
    const auto& translational = vehicle.force_elements.translational_spring_dampers.front();
    Require(translational.reference_frame_name == "front_bogie_leading_left_axlebox_pivot" &&
                translational.opposite_frame_name == "carbody",
            "a force element's two ends were exchanged");
    Require(translational.parameters.stiffness_newtons_per_meter ==
                    Eigen::Vector3d(185000.0, 190000.0, 230000.0) &&
                translational.parameters.damping_newton_seconds_per_meter ==
                    Eigen::Vector3d(0.0, 0.0, 20000.0),
            "translational constants were not mapped in order");
    Require(vehicle.force_elements.roll_spring_damper_couples.front()
                        .parameters.stiffness_newton_meters_per_radian == 1500000.0 &&
                vehicle.force_elements.roll_spring_damper_couples.front()
                        .parameters.damping_newton_meter_seconds_per_radian == 250.0,
            "roll couple constants were not mapped, or were exchanged");
    const auto& series = vehicle.force_elements.series_spring_viscous_dampers.front();
    Require(series.axis == "lateral" &&
                series.parameters.series_stiffness_newtons_per_meter == 1.0e9 &&
                series.parameters.series_damping_newton_seconds_per_meter == 60000.0,
            "series constants were not mapped, or stiffness and damping were "
            "exchanged");
    const auto& point_to_point =
        vehicle.force_elements.point_to_point_series_spring_bilinear_dampers.front();
    Require(point_to_point.name == "point_to_point_damper" &&
                point_to_point.reference_frame_name == "longibar_child_frame" &&
                point_to_point.opposite_frame_name == "carbody" &&
                point_to_point.parameters.series_stiffness_newtons_per_meter == 10790000.0 &&
                point_to_point.parameters.damping_below_knee_newton_seconds_per_meter == 776988.0 &&
                point_to_point.parameters.knee_force_newtons == 10000.0 &&
                point_to_point.parameters.damping_above_knee_newton_seconds_per_meter == 50000.0,
            "point-to-point endpoints or constants were not mapped");
    const auto& clipped = vehicle.force_elements.saturated_piecewise_linear_dampers.front();
    Require(clipped.axis == "longitudinal" && clipped.parameters.curve.size() == 3 &&
                clipped.parameters.curve[1].relative_velocity_meters_per_second == 0.02 &&
                clipped.parameters.curve[1].force_newtons == 12000.0,
            "the clipped damper's curve was not mapped in order");

    const auto& carbody = vehicle.rigid_bodies.front();
    Require(carbody.name == "carbody" && carbody.moves_freely_in_world,
            "free-body flag was not mapped");
    Require(carbody.mass_kilograms == 30000.0, "mass was not mapped");
    // Each component distinct, so a transposed or reordered read fails.
    Require(carbody.center_of_mass_in_body_frame_meters == Eigen::Vector3d(0.0, 0.0, -1.25),
            "centre of mass was not mapped, or its sign was flipped");
    Require(carbody.inertia_moments_about_center_of_mass_kilogram_square_meters ==
                Eigen::Vector3d(60000.0, 1300000.0, 1330000.0),
            "inertia moments were not mapped in order");
    Require(carbody.inertia_products_about_center_of_mass_kilogram_square_meters ==
                Eigen::Vector3d(110.0, -220.0, 330.0),
            "inertia matrix off-diagonal entries were reordered or lost their signs");
    Require(!vehicle.rigid_bodies[1].moves_freely_in_world, "a welded body was read as free");

    Require(vehicle.fixed_frames.front().body_name == "carbody" &&
                vehicle.fixed_frames.front().position_in_body_frame_meters ==
                    Eigen::Vector3d(7.85, 0.0, -1.0),
            "weld mounting frame was not mapped");
    Require(vehicle.fixed_frames.front().rotation_in_body_frame == Eigen::Matrix3d::Identity(),
            "frame rotation was not mapped");
    Require(vehicle.fixed_frames[1].position_in_body_frame_meters.y() == -1.0,
            "a lateral offset lost its sign");
    Eigen::Matrix3d expected_rotation;
    expected_rotation << 0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0;
    Require(vehicle.fixed_frames[2].rotation_in_body_frame == expected_rotation,
            "matrix-row frame rotation was transposed or reordered");

    const auto& revolute = vehicle.revolute_joints.front();
    Require(revolute.parent_frame_name == "front_bogie_leading_left_axlebox_pivot" &&
                revolute.child_frame_name == "front_bogie_leading_left_axlebox_carrier",
            "revolute endpoints were not mapped, or were exchanged");
    Require(revolute.axis_in_parent_frame == Eigen::Vector3d(0.0, 1.0, 0.0),
            "revolute axis was not mapped");
    Require(revolute.damping_newton_metre_seconds_per_radian == 0.0,
            "revolute damping was not mapped");
    const auto& ball = vehicle.ball_rpy_joints.front();
    Require(ball.parent_frame_name == "longibar_parent_frame" &&
                ball.child_frame_name == "longibar_child_frame" &&
                ball.default_roll_pitch_yaw_angles_radians == Eigen::Vector3d(0.1, -0.2, 0.3),
            "Ball-RPY endpoints or default angles were not mapped");
    Require(vehicle.weld_joints.front().parent_frame_name == "front_carbody_interface_mount" &&
                vehicle.weld_joints.front().child_frame_name == "front_carbody_interface_body",
            "weld endpoints were not mapped, or were exchanged");
    const auto& bushing = vehicle.force_elements.reference_frame_linear_bushings.front();
    Require(bushing.reference_frame_name == "longibar_child_frame" &&
                bushing.opposite_frame_name == "carbody" &&
                bushing.parameters.translational_stiffness_newtons_per_meter ==
                    Eigen::Vector3d(7.0, 8.0, 9.0) &&
                bushing.parameters.rotational_damping_newton_meter_seconds_per_radian ==
                    Eigen::Vector3d(4.0, 5.0, 6.0) &&
                bushing.parameters.translational_damping_newton_seconds_per_meter ==
                    Eigen::Vector3d(10.0, 11.0, 12.0),
            "reference-frame bushing endpoints or constants were not mapped");
}

void CheckRejections(const std::filesystem::path& path) {
    const std::string valid(kRecord);

    struct RejectionCase {
        std::string contents;
        std::vector<std::string> fragments;
    };
    // One constraint between two bodies, with one of its words replaced.
    const auto with_constraint = [&](std::string_view word, std::string_view replacement) {
        const std::string row = ReplaceOnce(
            R"({"kind": "frame_pair", "name": "pin", "first_frame_name": "carbody",
                "second_frame_name": "longibar", "origins_held_along": ["x", "z"],
                "held_rotation": "nothing", "may_be_redundant": false})",
            word, replacement);
        return ReplaceOnce(valid, R"("constraints": [])", R"("constraints": [)" + row + "]");
    };
    const auto with_distance = [&](std::string_view field) {
        const std::string start = R"("constraints": [{"kind":"distance", "name":"link",
            "first_frame_name":"carbody", "second_frame_name":"longibar",
            "may_be_redundant":true)";
        return ReplaceOnce(valid, R"("constraints": [])", start + std::string(field) + "}]");
    };
    const std::string term =
        R"({"joint_name":"front_bogie_leading_left_axlebox_pivot_joint","coefficient":1})";
    const auto with_terms = [&](const std::string& terms) {
        return ReplaceOnce(valid, R"("constraints": [])",
                           R"("constraints": [{"kind":"coordinate_coupling","name":"tie",)"
                           R"("constant":0,"may_be_redundant":false,"terms":[)" + terms + "]}]");
    };
    const std::vector<RejectionCase> cases{
        {ReplaceOnce(valid, R"("force_elements": [)", R"("force_elements": [
             {"kind":"revolute_spring_damper","name":"assist","joint_name":"child/hinge",
              "stiffness_newton_meters_per_radian":1,"damping_newton_meter_seconds_per_radian":0,
              "nominal_angle_radians":0,"additional_torque_newton_meters":0},)"),
         {"$.force_elements[0].joint_name", "assist", "child/hinge", "revolute joint"}},
        {with_terms(""), {"$.constraints[0].terms", "nonzero"}},
        {with_terms(term + "," + term), {"terms[1].joint_name", "repeats"}},
        {with_terms(ReplaceOnce(term, ":1", ":0")), {"terms", "nonzero"}},
        {with_terms(R"({"joint_name":"longibar_ball","coefficient":1})"),
         {"terms[0].joint_name", "revolute or prismatic"}},
        {with_terms(R"({"joint_name":"missing","coefficient":1})"),
         {"terms[0].joint_name", "missing"}},
        {with_terms(R"({"joint_name":"x"})"), {"terms[0].coefficient", "required"}},
        {with_terms(ReplaceOnce(term, ":1", R"(:1,"extra":1)")),
         {"terms[0].extra", "unknown key"}},
        {ReplaceOnce(with_terms(term), R"("constant":0,)", ""), {"constant", "required"}},
        {ReplaceOnce(with_terms(term), R"("constant":0)", R"("constant":0,"x":0)"),
         {"constraints[0].x", "unknown key"}},
        {ReplaceOnce(valid, "  \"constraints\": [],\n", ""), {"$.constraints", "required"}},
        {with_constraint(R"(, "may_be_redundant": false)", ""),
         {"$.constraints[0].may_be_redundant", "required"}},
        {with_constraint("false", "1"), {"$.constraints[0].may_be_redundant", "boolean"}},
        {with_constraint("frame_pair", "other"), {"$.constraints[0].kind", "'distance'"}},
        {with_distance(""), {"$.constraints[0].distance_meters", "required"}},
        {with_distance(R"(,"distance_meters":0)"),
         {"$.constraints[0].distance_meters", "positive"}},
        {with_distance(R"(,"distance_meters":1,"held_rotation":"nothing")"),
         {"$.constraints[0].held_rotation", "unknown key"}},
        {with_constraint(R"(["x", "z"])", R"(["x", "x"])"),
         {"$.constraints[0].origins_held_along[1]", "each at most once"}},
        {with_constraint("\"nothing\"", "\"all\""),
         {"$.constraints[0].held_rotation", "'z_axes_parallel'"}},
        {with_constraint("\"pin\"", "\"longibar_ball\""),
         {"$.constraints[0].name", "'longibar_ball'", "a joint or another constraint"}},
        {with_constraint(R"(["x", "z"])", "[]"),
         {"$.constraints[0].origins_held_along", "holds nothing"}},
        {ReplaceOnce(valid, R"("angle_driven_frames": [])", R"("angle_driven_frames": [{
            "name":"input_frame", "parent_frame_name":"carbody", "angle_channel_name":"part/angle",
            "zero_position_in_parent_frame_meters":{"x":0,"y":0,"z":0},
            "zero_rotation_in_parent_frame":{"form":"aligned_with_body"},
            "axis_in_parent_frame":{"x":0,"y":0,"z":1}}])"),
         {"$.angle_driven_frames[0].angle_channel_name", "part/angle", "local name"}},
        {ReplaceOnce(valid, R"("active_torque_couples": [])", R"("active_torque_couples": [{
            "channel_name":"part/torque", "axis_provider_body_name":"carbody",
            "driven_body_name":"longibar", "reaction_body_name":"front_carbody_interface_body"}])"),
         {"$.active_torque_couples[0].channel_name", "part/torque", "local name"}},
        // One nested duplicate proves this loader uses the shared strict-JSON
        // boundary. Its generic syntax, number and NUL cases are already owned
        // by that boundary's track-configuration gate; repeating them here
        // would test the parser twice rather than the vehicle schema once.
        {ReplaceOnce(valid, "\"name\": \"carbody\",",
                     "\"name\": \"carbody\", \"name\": \"carbody\","),
         {"duplicate JSON object key at $.rigid_bodies[0].name"}},
        {ReplaceOnce(valid, "\"mass_kilograms\": 30000.0,",
                     "\"mass_kilograms\": 30000.0, \"colour\": \"red\","),
         {"$.rigid_bodies[0].colour", "unknown key"}},
        {ReplaceOnce(valid, "\"mechanical_track_station_layout\": {",
                     "\"mechanical_track_station_layout\": {\"reference_body_name\": \"carbody\","),
         {"$.mechanical_track_station_layout.reference_body_name", "unknown key"}},
        {ReplaceOnce(valid, ",\n      \"damping_newton_metre_seconds_per_radian\": 0.0", ""),
         {"$.revolute_joints[0].damping_newton_metre_seconds_per_radian", "required"}},
        {ReplaceOnce(valid, "\"mass_kilograms\": 30000.0", "\"mass_kilograms\": \"heavy\""),
         {"$.rigid_bodies[0].mass_kilograms", "finite JSON number"}},
        {ReplaceOnce(valid, "\"vehicle_name\": \"assembly_fixture\"", "\"vehicle_name\": \"\""),
         {"$.vehicle_name", "non-empty string"}},
        {ReplaceOnce(valid, "\"name\": \"front_left_air_spring\"", "\"name\": \"\""),
         {"$.force_elements[0].name", "non-empty force-element name"}},
        {ReplaceOnce(valid, "\"name\": \"front_anti_roll_bar\"",
                     "\"name\": \"front_left_air_spring\""),
         {"$.force_elements[1].name", "front_left_air_spring", "first declared at",
          "$.force_elements[0].name"}},
        {ReplaceOnce(valid, "\"name\": \"point_to_point_damper\"",
                     "\"name\": \"front_lateral_damper\""),
         {"$.force_elements[3].name", "first declared at",
          "$.force_elements[2].name"}},
        {ReplaceOnce(valid,
                     "\"name\": \"point_to_point_damper\",\n"
                     "      \"reference_frame_name\": \"longibar_child_frame\"",
                     "\"name\": \"point_to_point_damper\",\n"
                     "      \"reference_frame_name\": \"no_such_point_to_point_frame\""),
         {"$.force_elements[3].reference_frame_name",
          "no_such_point_to_point_frame"}},
        {ReplaceOnce(valid, "\"kind\": \"point_to_point_series_spring_bilinear_damper\"",
                     "\"kind\": \"point_to_point_damper\""),
         {"$.force_elements[3].kind", "point_to_point_damper"}},
        {ReplaceOnce(
             valid,
             "\"name\":\"hysteretic_link\", \"reference_frame_name\":\"longibar_child_frame\"",
             "\"name\":\"hysteretic_link\", \"reference_frame_name\":\"missing_mount\""),
         {"$.force_elements[7].reference_frame_name", "missing_mount"}},
        // A massless body is a legitimate frame carrier to the multibody layer,
        // but a record states inertia about the centre of mass, and dividing it
        // by zero would surface as a complaint about the unit inertia rather
        // than about the mass the author wrote.
        {ReplaceOnce(valid, "\"mass_kilograms\": 30000.0", "\"mass_kilograms\": 0.0"),
         {"$.rigid_bodies[0].mass_kilograms", "finite positive mass"}},
        {ReplaceOnce(valid, "{\"x\": 60000.0, \"y\": 1300000.0, \"z\": 1330000.0}",
                     "{\"x\": 0.0, \"y\": 0.0, \"z\": 0.0}"),
         {"$.rigid_bodies[0].inertia_moments_about_center_of_mass_kilogram_square_meters",
          "positive moments of inertia"}},  // This fixture body moves freely.
        // Reference integrity, at the JSON path that names the absent entity.
        {ReplaceOnce(valid,
                     "\"parent_frame_name\": "
                     "\"front_bogie_leading_left_axlebox_pivot\",",
                     "\"parent_frame_name\": \"no_such_frame\","),
         {"$.revolute_joints[0].parent_frame_name", "no_such_frame", "never declares"}},
        {ReplaceOnce(valid,
                     "\"child_frame_name\": "
                     "\"front_carbody_interface_body\"",
                     "\"child_frame_name\": \"no_such_body\""),
         {"$.weld_joints[0].child_frame_name", "no_such_body"}},
        {ReplaceOnce(valid, "\"child_frame_name\": \"longibar_child_frame\"",
                     "\"child_frame_name\": \"no_such_ball_frame\""),
         {"$.ball_rpy_joints[0].child_frame_name", "no_such_ball_frame"}},
        {ReplaceOnce(valid, "\"body_name\": \"carbody\",", "\"body_name\": \"no_such_body\","),
         {"$.fixed_frames[0].body_name", "no_such_body"}},
        {ReplaceOnce(valid,
                     "\"reference_frame_name\": "
                     "\"front_bogie_leading_left_axlebox_pivot\",\n      "
                     "\"opposite_frame_name\": \"carbody\",\n      "
                     "\"stiffness_newtons_per_meter\"",
                     "\"reference_frame_name\": \"no_such_frame\",\n      "
                     "\"opposite_frame_name\": \"carbody\",\n      "
                     "\"stiffness_newtons_per_meter\""),
         {"$.force_elements[0].reference_frame_name", "no_such_frame"}},
        {ReplaceOnce(valid, "\"force_newtons\": 12000.0}\n      ]",
                     "\"force_newtons\": 12000.0, \"slope\": 1.0}\n      ]"),
         {"$.force_elements[4] (saturated piecewise-linear damper "
          "'front_left_yaw_damper').curve[2].slope", "unknown key"}},
        {ReplaceOnce(valid,
                     "\"name\": \"longibar_bushing\",\n"
                     "      \"reference_frame_name\": \"longibar_child_frame\",\n"
                     "      \"opposite_frame_name\": \"carbody\"",
                     "\"name\": \"longibar_bushing\",\n"
                     "      \"reference_frame_name\": \"longibar_child_frame\",\n"
                     "      \"opposite_frame_name\": \"no_such_bushing_frame\""),
         {"$.force_elements[5].opposite_frame_name", "no_such_bushing_frame"}},
        {ReplaceOnce(valid,
                     "{\"x\": 1.0, \"y\": 0.0, \"z\": 0.0},\n"
                     "          {\"x\": 0.0, \"y\": 0.0, \"z\": 1.0}",
                     "{\"x\": 0.0, \"y\": -1.0, \"z\": 0.0},\n"
                     "          {\"x\": 0.0, \"y\": 0.0, \"z\": 1.0}"),
         {"$.fixed_frames[2].rotation_in_body_frame", "right-handed orthonormal rotation matrix"}},
        // The rotation form is a closed vocabulary, not a free string.
        {ReplaceOnce(valid,
                     "\"rotation_in_body_frame\": {\"form\": "
                     "\"aligned_with_body\"}\n    },\n    {\n      \"name\": "
                     "\"front_bogie_leading_left_axlebox_pivot\"",
                     "\"rotation_in_body_frame\": {\"form\": \"identity\"}\n"
                     "    },\n    {\n      \"name\": "
                     "\"front_bogie_leading_left_axlebox_pivot\""),
         {"$.fixed_frames[0].rotation_in_body_frame.form", "aligned_with_body"}},
    };
    for (const RejectionCase& one : cases) {
        ExpectInvalid(path, one.contents, one.fragments);
    }
}

template <typename Operation>
void RequireRefusalAt(Operation&& operation, std::string_view expected_path) {
    try {
        operation();
    } catch (const std::invalid_argument& refusal) {
        Require(std::string_view(refusal.what()).find(expected_path) != std::string_view::npos,
                "configuration refusal lost its full path: " + std::string(refusal.what()));
        return;
    }
    throw std::runtime_error("invalid configuration was accepted at " + std::string(expected_path));
}

void CheckMechanicalRecordRoundtrip() {
    using namespace orvd::configuration;
    using namespace orvd::configuration::internal;
    constexpr std::string_view path = "$.vehicle_definition";
    const auto fixture = DecodeVehicleDefinitionFromJson(
        strict_json::ParseStrictJson(std::string(kRecord)), std::string(path));
    const auto require_roundtrip = [&](const VehicleDefinition& original) {
        const auto encoded = EncodeVehicleDefinitionToJson(original, std::string(path));
        const auto decoded = DecodeVehicleDefinitionFromJson(
            strict_json::ParseStrictJson(encoded.dump()), std::string(path));
        Require(orvd::configuration_record_comparison::Same(original, decoded),
                "mechanical JSON roundtrip changed a field or element order");
    };
    require_roundtrip(fixture);
    require_roundtrip(VehicleDefinition{});
    VehicleDefinition inputs;
    inputs.force_elements.prescribed_forces = {
        {"constant", "world", "body", {{0, 1, 0}, -2.0}},
        {"empty", "world", "body", {{0, 0, 1}, orvd::forces::TimeCurve{
             orvd::forces::TimeInterpolation::kSmoothStep5, {}}}, 1}};
    require_roundtrip(inputs);

    auto aligned = fixture;
    aligned.fixed_frames.front().rotation_in_body_frame.setIdentity();
    aligned.fixed_frames.front().rotation_in_body_frame(0, 1) = -0.0;
    const auto encoded_aligned = EncodeVehicleDefinitionToJson(aligned, std::string(path));
    Require(encoded_aligned.at("fixed_frames")[0].at("rotation_in_body_frame") ==
                strict_json::Json{{"form", "aligned_with_body"}},
            "an identity rotation must use the aligned form");
    require_roundtrip(aligned);

    auto nearly_aligned = aligned;
    nearly_aligned.fixed_frames.front().rotation_in_body_frame(0, 0) +=
        std::numeric_limits<double>::epsilon();
    const auto encoded_nearly_aligned =
        EncodeVehicleDefinitionToJson(nearly_aligned, std::string(path));
    Require(encoded_nearly_aligned.at("fixed_frames")[0].at("rotation_in_body_frame").at("form") ==
                "matrix_rows",
            "a nonzero rotation-entry difference must retain the matrix form");
    require_roundtrip(nearly_aligned);

    auto unfinished = fixture;
    unfinished.vehicle_name.clear();
    unfinished.mechanical_definition_identifier.clear();
    unfinished.rigid_bodies.front().mass_kilograms = 0.0;
    unfinished.rigid_bodies.front()
        .inertia_moments_about_center_of_mass_kilogram_square_meters.setZero();
    unfinished.rigid_bodies.front()
        .inertia_products_about_center_of_mass_kilogram_square_meters.setZero();
    unfinished.fixed_frames.front().body_name = "missing_body";
    unfinished.fixed_frames.front().rotation_in_body_frame(1, 1) = 2.0;
    unfinished.mechanical_track_station_layout.wheel_pair_station_reference_body_names = {""};
    unfinished.force_elements.translational_spring_dampers.front().reference_frame_name.clear();
    unfinished.force_elements.translational_spring_dampers.front()
        .parameters.stiffness_newtons_per_meter.x() = -1.0;
    unfinished.force_elements.roll_spring_damper_couples.front()
        .parameters.stiffness_newton_meters_per_radian = -2.0;
    unfinished.force_elements.series_spring_viscous_dampers.front().axis.clear();
    unfinished.force_elements.series_spring_viscous_dampers.front()
        .parameters.series_stiffness_newtons_per_meter = 0.0;
    unfinished.force_elements.point_to_point_series_spring_bilinear_dampers.front()
        .parameters.knee_force_newtons = 0.0;
    unfinished.force_elements.saturated_piecewise_linear_dampers.front().axis = "unfinished_axis";
    unfinished.force_elements.saturated_piecewise_linear_dampers.front().parameters.curve.clear();
    unfinished.force_elements.reference_frame_linear_bushings.front()
        .parameters.translational_damping_newton_seconds_per_meter.y() = -3.0;
    unfinished.force_elements.point_to_point_linear_spring_dampers.front()
        .parameters.nominal_length_meters = 0.0;
    unfinished.force_elements.point_to_point_linear_spring_dampers.front().name.clear();
    unfinished.force_elements.point_to_point_hysteretic_springs.front()
        .parameters.nominal_length_meters = 0.0;
    unfinished.force_elements.point_to_point_hysteretic_springs.front()
        .parameters.hysteresis_ratio = 2.0;
    require_roundtrip(unfinished);

    RequireVehicleDefinitionDeclarationInvariants(fixture, std::string(path));
    auto invalid_declaration = fixture;
    invalid_declaration.mechanical_definition_identifier = "unfinished identifier";
    RequireRefusalAt(
        [&] {
            RequireVehicleDefinitionDeclarationInvariants(invalid_declaration, std::string(path));
        },
        "$.vehicle_definition.mechanical_definition_identifier");
    auto world_ends = fixture;
    auto& anchor = world_ends.fixed_frames.emplace_back();
    anchor.name = "anchor";
    anchor.body_name = "world";
    auto& spring = world_ends.force_elements.translational_spring_dampers.front();
    spring.reference_frame_name = "world";
    spring.opposite_frame_name = anchor.name;
    RequireVehicleDefinitionDeclarationInvariants(world_ends, std::string(path));
    require_roundtrip(world_ends);

    auto closed = fixture;
    closed.frame_pair_constraints.push_back(
        {"pin", "carbody", "longibar", {true, false, true},
         orvd::multibody_constraints::HeldRotation::kZAxesParallel});
    RequireVehicleDefinitionDeclarationInvariants(closed, std::string(path));
    require_roundtrip(closed);
    Require(EncodeVehicleDefinitionToJson(closed, std::string(path)).at("constraints") ==
                strict_json::Json::array({{{"kind", "frame_pair"},
                                           {"name", "pin"},
                                           {"first_frame_name", "carbody"},
                                           {"second_frame_name", "longibar"},
                                           {"origins_held_along", {"x", "z"}},
                                           {"held_rotation", "z_axes_parallel"},
                                           {"may_be_redundant", false}}}),
            "a constraint must be written by kind, with what it holds in words");
    closed.frame_pair_constraints.front().constraint_order = 1;
    closed.frame_pair_constraints.front().may_be_redundant = true;
    closed.distance_constraints = {{"first", "world", "longibar", 0.25, 0, true},
                                   {"last", "world", "carbody", 2.0, 3}};
    closed.coordinate_couplings.push_back(
        {"stop", {{fixture.revolute_joints.front().name, -2.0}}, 1.5, 2, true});
    require_roundtrip(closed);
    const auto rows = EncodeVehicleDefinitionToJson(closed, std::string(path)).at("constraints");
    Require(rows.at(0).at("kind") == "distance" && rows.at(0).at("distance_meters") == 0.25 &&
                rows.at(1).at("name") == "pin" && rows.at(2).at("kind") == "coordinate_coupling" &&
                rows.at(2).at("constant") == 1.5 && rows.at(3).at("name") == "last",
            "constraints of different kinds lost their declaration order");
    for (std::size_t i = 0; i < rows.size(); ++i)
        Require(rows.at(i).at("may_be_redundant") == (i != 3),
                "each constraint carries its own permission");

    const auto encoded_fixture = EncodeVehicleDefinitionToJson(fixture, std::string(path));
    auto missing_key = encoded_fixture;
    missing_key["rigid_bodies"][0].erase("mass_kilograms");
    RequireRefusalAt([&] { (void)DecodeVehicleDefinitionFromJson(missing_key, std::string(path)); },
                     "$.vehicle_definition.rigid_bodies[0].mass_kilograms");
    auto wrong_type = encoded_fixture;
    wrong_type["force_elements"][6]["nominal_length_meters"] = "unfinished";
    RequireRefusalAt(
        [&] { (void)DecodeVehicleDefinitionFromJson(wrong_type, std::string(path)); },
        "$.vehicle_definition.force_elements[6] (point-to-point linear spring-damper "
        "'linear_link').nominal_length_meters");
    const std::string duplicate = "{\"vehicle_definition\":" +
                                  ReplaceOnce(std::string(kRecord), "\"name\": \"carbody\",",
                                              "\"name\": \"carbody\", \"name\": \"other\",") +
                                  "}";
    RequireRefusalAt([&] { (void)strict_json::ParseStrictJson(duplicate); },
                     "$.vehicle_definition.rigid_bodies[0].name");

    auto nonfinite = fixture;
    nonfinite.fixed_frames.front().position_in_body_frame_meters.z() =
        std::numeric_limits<double>::infinity();
    RequireRefusalAt([&] { (void)EncodeVehicleDefinitionToJson(nonfinite, std::string(path)); },
                     "$.vehicle_definition.fixed_frames[0].position_in_body_frame_meters.z");
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        if (argc != 2) {
            throw std::invalid_argument("expected a scratch directory");
        }
        const std::filesystem::path scratch = argv[1];
        std::filesystem::remove_all(scratch);
        std::filesystem::create_directories(scratch);
        const std::filesystem::path configuration = scratch / "vehicle_definition.json";

        CheckRecordIsMappedAndOwned(configuration);
        CheckRejections(configuration);
        CheckMechanicalRecordRoundtrip();
        std::filesystem::remove_all(scratch);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "vehicle definition loading failed: %s\n", error.what());
        return 1;
    }
    return 0;
}
