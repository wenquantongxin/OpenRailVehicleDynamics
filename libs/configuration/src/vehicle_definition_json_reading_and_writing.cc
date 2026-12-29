#include "vehicle_definition_json_reading_and_writing.h"

#include "orvd/configuration/load_vehicle_definition.h"

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "point_to_point_spring_definitions_json.h"
#include "strict_json.h"

namespace orvd::configuration::internal {
namespace {

using strict_json::ElementPath;
using strict_json::Json;
using strict_json::RequireArray;
using strict_json::RequireBool;
using strict_json::RequireExactKeys;
using strict_json::RequireFiniteNumber;
using strict_json::RequireFiniteVector3;
using strict_json::RequireObject;
using strict_json::RequireString;
using strict_json::ThrowExpected;

Eigen::Vector3d RequireVector(const Json& value, const std::string& path) {
    return RequireFiniteVector3(value, path);
}

// The common aligned form remains compact. The matrix form carries the source
// marker orientation row by row, making the direction (body <- frame) explicit
// without converting a qualified source matrix through Euler angles.
Eigen::Matrix3d RequireRotation(const Json& value, const std::string& path) {
    RequireObject(value, path);
    if (!value.contains("form")) {
        throw std::invalid_argument(path + ".form is required");
    }
    const std::string form = RequireString(value.at("form"), path + ".form");
    if (form == "aligned_with_body") {
        RequireExactKeys(value, path, {"form"});
        return Eigen::Matrix3d::Identity();
    }
    if (form == "matrix_rows") {
        RequireExactKeys(value, path, {"form", "rows"});
        const std::string rows_path = path + ".rows";
        const Json& rows = value.at("rows");
        RequireArray(rows, rows_path);
        if (rows.size() != 3) {
            ThrowExpected(rows_path, "exactly three finite row vectors");
        }
        Eigen::Matrix3d rotation;
        for (std::size_t row = 0; row < 3; ++row) {
            rotation.row(static_cast<Eigen::Index>(row)) =
                RequireVector(rows[row], ElementPath(rows_path, row));
        }
        return rotation;
    }
    ThrowExpected(path + ".form", "'aligned_with_body' or 'matrix_rows'");
}

std::string ParseFrameName(const Json& value, const std::string& path) {
    auto name = RequireString(value.at("name"), path + ".name");
    if (const auto error = FrameNameError(name))
        throw std::invalid_argument(path + ".name: " + std::string(*error));
    return name;
}

VehicleRigidBodyDefinition ParseRigidBody(const Json& value, const std::string& path) {
    RequireExactKeys(
        value, path,
        {"name", "moves_freely_in_world", "mass_kilograms", "center_of_mass_in_body_frame_meters",
         "inertia_moments_about_center_of_mass_kilogram_square_meters",
         "inertia_products_about_center_of_mass_kilogram_square_meters"});

    VehicleRigidBodyDefinition body;
    body.name = ParseFrameName(value, path);
    body.moves_freely_in_world =
        RequireBool(value.at("moves_freely_in_world"), path + ".moves_freely_in_world");
    body.mass_kilograms = RequireFiniteNumber(value.at("mass_kilograms"), path + ".mass_kilograms");
    body.center_of_mass_in_body_frame_meters =
        RequireVector(value.at("center_of_mass_in_body_frame_meters"),
                      path + ".center_of_mass_in_body_frame_meters");
    body.inertia_moments_about_center_of_mass_kilogram_square_meters =
        RequireVector(value.at("inertia_moments_about_center_of_mass_kilogram_square_meters"),
                      path + ".inertia_moments_about_center_of_mass_kilogram_square_meters");
    body.inertia_products_about_center_of_mass_kilogram_square_meters =
        RequireVector(value.at("inertia_products_about_center_of_mass_kilogram_square_meters"),
                      path + ".inertia_products_about_center_of_mass_kilogram_square_meters");
    return body;
}

VehicleFixedFrameDefinition ParseFixedFrame(const Json& value, const std::string& path) {
    RequireExactKeys(
        value, path,
        {"name", "body_name", "position_in_body_frame_meters", "rotation_in_body_frame"});
    VehicleFixedFrameDefinition frame;
    frame.name = ParseFrameName(value, path);
    frame.body_name = RequireString(value.at("body_name"), path + ".body_name");
    frame.position_in_body_frame_meters = RequireVector(value.at("position_in_body_frame_meters"),
                                                        path + ".position_in_body_frame_meters");
    frame.rotation_in_body_frame =
        RequireRotation(value.at("rotation_in_body_frame"), path + ".rotation_in_body_frame");
    return frame;
}

VehicleAngleDrivenFrameDefinition ParseAngleDrivenFrame(const Json& value, const std::string& path) {
    RequireExactKeys(value, path,
                     {"name", "parent_frame_name", "zero_position_in_parent_frame_meters",
                      "zero_rotation_in_parent_frame", "axis_in_parent_frame", "angle_channel_name"});
    return {ParseFrameName(value, path),
            RequireString(value.at("parent_frame_name"), path + ".parent_frame_name"),
            RequireVector(value.at("zero_position_in_parent_frame_meters"),
                          path + ".zero_position_in_parent_frame_meters"),
            RequireRotation(value.at("zero_rotation_in_parent_frame"),
                            path + ".zero_rotation_in_parent_frame"),
            RequireVector(value.at("axis_in_parent_frame"), path + ".axis_in_parent_frame"),
            RequireString(value.at("angle_channel_name"), path + ".angle_channel_name")};
}

void ParseJointEnds(const Json& value, const std::string& path, auto& joint) {
    joint.name = RequireString(value.at("name"), path + ".name");
    joint.parent_frame_name = RequireString(value.at("parent_frame_name"), path + ".parent_frame_name");
    joint.child_frame_name = RequireString(value.at("child_frame_name"), path + ".child_frame_name");
}

VehicleRevoluteJointDefinition ParseRevoluteJoint(const Json& value, const std::string& path) {
    RequireExactKeys(value, path,
                     {"name", "parent_frame_name", "child_frame_name", "axis_in_parent_frame",
                      "damping_newton_metre_seconds_per_radian"});
    VehicleRevoluteJointDefinition joint;
    ParseJointEnds(value, path, joint);
    joint.axis_in_parent_frame =
        RequireVector(value.at("axis_in_parent_frame"), path + ".axis_in_parent_frame");
    joint.damping_newton_metre_seconds_per_radian =
        RequireFiniteNumber(value.at("damping_newton_metre_seconds_per_radian"),
                            path + ".damping_newton_metre_seconds_per_radian");
    return joint;
}

VehicleBallRpyJointDefinition ParseBallRpyJoint(const Json& value, const std::string& path) {
    RequireExactKeys(
        value, path,
        {"name", "parent_frame_name", "child_frame_name", "default_roll_pitch_yaw_angles_radians"});
    VehicleBallRpyJointDefinition joint;
    ParseJointEnds(value, path, joint);
    joint.default_roll_pitch_yaw_angles_radians =
        RequireVector(value.at("default_roll_pitch_yaw_angles_radians"),
                      path + ".default_roll_pitch_yaw_angles_radians");
    return joint;
}

VehiclePrismaticJointDefinition ParsePrismaticJoint(const Json& value, const std::string& path) {
    RequireExactKeys(value, path, {"name", "parent_frame_name", "child_frame_name",
                                   "axis_in_parent_frame", "damping_newton_seconds_per_meter"});
    VehiclePrismaticJointDefinition joint;
    ParseJointEnds(value, path, joint);
    joint.axis_in_parent_frame =
        RequireVector(value.at("axis_in_parent_frame"), path + ".axis_in_parent_frame");
    joint.damping_newton_seconds_per_meter = RequireFiniteNumber(
        value.at("damping_newton_seconds_per_meter"), path + ".damping_newton_seconds_per_meter");
    return joint;
}

VehicleWeldJointDefinition ParseWeldJoint(const Json& value, const std::string& path) {
    RequireExactKeys(value, path, {"name", "parent_frame_name", "child_frame_name"});
    VehicleWeldJointDefinition joint;
    ParseJointEnds(value, path, joint);
    return joint;
}

// Every force element states both ends and which one is the reference. The
// three fields are read together so a reader sees the whole endpoint contract
// at one place.
struct ForceElementEnds {
    std::string reference_frame_name;
    std::string opposite_frame_name;
};

ForceElementEnds ParseEnds(const Json& value, const std::string& path) {
    return ForceElementEnds{
        RequireString(value.at("reference_frame_name"), path + ".reference_frame_name"),
        RequireString(value.at("opposite_frame_name"), path + ".opposite_frame_name")};
}

VehicleTranslationalSpringDamperDefinition ParseTranslationalSpringDamper(const Json& value,
                                                                          const std::string& path) {
    RequireExactKeys(value, path,
                     {"name", "reference_frame_name", "opposite_frame_name",
                      "stiffness_newtons_per_meter", "damping_newton_seconds_per_meter"});
    VehicleTranslationalSpringDamperDefinition element;
    element.name = RequireString(value.at("name"), path + ".name");
    const ForceElementEnds ends = ParseEnds(value, path);
    element.reference_frame_name = ends.reference_frame_name;
    element.opposite_frame_name = ends.opposite_frame_name;
    element.parameters.stiffness_newtons_per_meter = RequireVector(
        value.at("stiffness_newtons_per_meter"), path + ".stiffness_newtons_per_meter");
    element.parameters.damping_newton_seconds_per_meter = RequireVector(
        value.at("damping_newton_seconds_per_meter"), path + ".damping_newton_seconds_per_meter");
    return element;
}

VehicleRollSpringDamperCoupleDefinition ParseRollSpringDamperCouple(const Json& value,
                                                                    const std::string& path) {
    RequireExactKeys(
        value, path,
        {"name", "reference_frame_name", "opposite_frame_name",
         "stiffness_newton_meters_per_radian", "damping_newton_meter_seconds_per_radian"});
    VehicleRollSpringDamperCoupleDefinition element;
    element.name = RequireString(value.at("name"), path + ".name");
    const ForceElementEnds ends = ParseEnds(value, path);
    element.reference_frame_name = ends.reference_frame_name;
    element.opposite_frame_name = ends.opposite_frame_name;
    element.parameters.stiffness_newton_meters_per_radian =
        RequireFiniteNumber(value.at("stiffness_newton_meters_per_radian"),
                            path + ".stiffness_newton_meters_per_radian");
    element.parameters.damping_newton_meter_seconds_per_radian =
        RequireFiniteNumber(value.at("damping_newton_meter_seconds_per_radian"),
                            path + ".damping_newton_meter_seconds_per_radian");
    return element;
}

VehicleSeriesSpringViscousDamperDefinition ParseSeriesSpringViscousDamper(const Json& value,
                                                                          const std::string& path) {
    RequireExactKeys(
        value, path,
        {"name", "reference_frame_name", "opposite_frame_name", "axis",
         "series_stiffness_newtons_per_meter", "series_damping_newton_seconds_per_meter"});
    VehicleSeriesSpringViscousDamperDefinition element;
    element.name = RequireString(value.at("name"), path + ".name");
    const ForceElementEnds ends = ParseEnds(value, path);
    element.reference_frame_name = ends.reference_frame_name;
    element.opposite_frame_name = ends.opposite_frame_name;
    element.axis = RequireString(value.at("axis"), path + ".axis");
    element.parameters.series_stiffness_newtons_per_meter =
        RequireFiniteNumber(value.at("series_stiffness_newtons_per_meter"),
                            path + ".series_stiffness_newtons_per_meter");
    element.parameters.series_damping_newton_seconds_per_meter =
        RequireFiniteNumber(value.at("series_damping_newton_seconds_per_meter"),
                            path + ".series_damping_newton_seconds_per_meter");
    return element;
}

VehiclePointToPointSeriesSpringBilinearDamperDefinition ParsePointToPointSeriesSpringBilinearDamper(
    const Json& value, const std::string& path) {
    RequireExactKeys(
        value, path,
        {"name", "reference_frame_name", "opposite_frame_name",
         "series_stiffness_newtons_per_meter", "damping_below_knee_newton_seconds_per_meter",
         "knee_force_newtons", "damping_above_knee_newton_seconds_per_meter"});
    VehiclePointToPointSeriesSpringBilinearDamperDefinition element;
    element.name = RequireString(value.at("name"), path + ".name");
    const ForceElementEnds ends = ParseEnds(value, path);
    element.reference_frame_name = ends.reference_frame_name;
    element.opposite_frame_name = ends.opposite_frame_name;
    const auto finite_constant = [&value, &path](const char* key) {
        return RequireFiniteNumber(value.at(key), path + "." + key);
    };
    element.parameters.series_stiffness_newtons_per_meter =
        finite_constant("series_stiffness_newtons_per_meter");
    element.parameters.damping_below_knee_newton_seconds_per_meter =
        finite_constant("damping_below_knee_newton_seconds_per_meter");
    element.parameters.knee_force_newtons = finite_constant("knee_force_newtons");
    element.parameters.damping_above_knee_newton_seconds_per_meter =
        finite_constant("damping_above_knee_newton_seconds_per_meter");
    return element;
}

VehicleSaturatedPiecewiseLinearDamperDefinition ParseSaturatedPiecewiseLinearDamper(
    const Json& value, const std::string& path) {
    RequireExactKeys(value, path,
                     {"name", "reference_frame_name", "opposite_frame_name", "axis", "curve"});
    VehicleSaturatedPiecewiseLinearDamperDefinition element;
    element.name = RequireString(value.at("name"), path + ".name");
    const ForceElementEnds ends = ParseEnds(value, path);
    element.reference_frame_name = ends.reference_frame_name;
    element.opposite_frame_name = ends.opposite_frame_name;
    element.axis = RequireString(value.at("axis"), path + ".axis");
    const Json& curve = value.at("curve");
    const std::string curve_path = path + ".curve";
    RequireArray(curve, curve_path);
    element.parameters.curve.reserve(curve.size());
    for (std::size_t point = 0; point < curve.size(); ++point) {
        const std::string point_path = ElementPath(curve_path, point);
        RequireExactKeys(curve[point], point_path,
                         {"relative_velocity_meters_per_second", "force_newtons"});
        element.parameters.curve.push_back(forces::SaturatedPiecewiseLinearDamperPoint{
            RequireFiniteNumber(curve[point].at("relative_velocity_meters_per_second"),
                                point_path + ".relative_velocity_meters_per_second"),
            RequireFiniteNumber(curve[point].at("force_newtons"), point_path + ".force_newtons")});
    }
    return element;
}

VehicleReferenceFrameLinearBushingDefinition ParseReferenceFrameLinearBushing(
    const Json& value, const std::string& path) {
    RequireExactKeys(value, path,
                     {"name", "reference_frame_name", "opposite_frame_name",
                      "translational_stiffness_newtons_per_meter",
                      "translational_damping_newton_seconds_per_meter",
                      "rotational_damping_newton_meter_seconds_per_radian"});
    VehicleReferenceFrameLinearBushingDefinition element;
    element.name = RequireString(value.at("name"), path + ".name");
    const ForceElementEnds ends = ParseEnds(value, path);
    element.reference_frame_name = ends.reference_frame_name;
    element.opposite_frame_name = ends.opposite_frame_name;
    const auto coefficient = [&](const char* key) {
        return RequireVector(value.at(key), path + "." + key);
    };
    element.parameters.translational_stiffness_newtons_per_meter =
        coefficient("translational_stiffness_newtons_per_meter");
    element.parameters.translational_damping_newton_seconds_per_meter =
        coefficient("translational_damping_newton_seconds_per_meter");
    element.parameters.rotational_damping_newton_meter_seconds_per_radian =
        coefficient("rotational_damping_newton_meter_seconds_per_radian");
    return element;
}

forces::ActiveTorqueCoupleDefinition ParseActiveTorqueCouple(const Json& value, const std::string& path) {
    RequireExactKeys(value, path,
                     {"channel_name", "axis_provider_body_name", "driven_body_name", "reaction_body_name"});
    return {RequireString(value.at("channel_name"), path + ".channel_name"),
            RequireString(value.at("axis_provider_body_name"), path + ".axis_provider_body_name"),
            RequireString(value.at("driven_body_name"), path + ".driven_body_name"),
            RequireString(value.at("reaction_body_name"), path + ".reaction_body_name")};
}

using tyre_road_contact::Fe253Parameters;
struct TyreParameterField {
    const char* name;
    double Fe253Parameters::*member;
};

constexpr TyreParameterField kTyreParameters[] = {
    {"free_radius_meters", &Fe253Parameters::free_radius_meters},
    {"vertical_stiffness_newtons_per_meter", &Fe253Parameters::vertical_stiffness_newtons_per_meter},
    {"vertical_damping_newton_seconds_per_meter", &Fe253Parameters::vertical_damping_newton_seconds_per_meter},
    {"nominal_load_newtons", &Fe253Parameters::nominal_load_newtons},
    {"nominal_friction", &Fe253Parameters::nominal_friction},
    {"longitudinal_slip_stiffness_newtons", &Fe253Parameters::longitudinal_slip_stiffness_newtons},
    {"lateral_slip_stiffness_newtons", &Fe253Parameters::lateral_slip_stiffness_newtons},
    {"lateral_stiffness_load_slope", &Fe253Parameters::lateral_stiffness_load_slope},
    {"sliding_slip", &Fe253Parameters::sliding_slip},
    {"sliding_force_newtons", &Fe253Parameters::sliding_force_newtons},
    {"asymptotic_force_newtons", &Fe253Parameters::asymptotic_force_newtons},
    {"inflation_pressure_kilopascals", &Fe253Parameters::inflation_pressure_kilopascals},
    {"nominal_width_meters", &Fe253Parameters::nominal_width_meters},
    {"relaxation_length_meters", &Fe253Parameters::relaxation_length_meters},
    {"rolling_resistance_coefficient", &Fe253Parameters::rolling_resistance_coefficient},
    {"effective_radius_coefficient", &Fe253Parameters::effective_radius_coefficient},
    {"lateral_stiffness_newtons_per_meter", &Fe253Parameters::lateral_stiffness_newtons_per_meter},
};

Fe253Parameters ParseFe253Parameters(const Json& value, const std::string& path) {
    std::vector<std::string_view> keys;
    for (const auto& field : kTyreParameters)
        keys.emplace_back(field.name);
    RequireExactKeys(value, path, keys);
    Fe253Parameters parameters{};
    for (const auto& [key, member] : kTyreParameters)
        parameters.*member = RequireFiniteNumber(value.at(key), path + "." + key);
    return parameters;
}

Fe253Parameters ReadFe253ParametersFile(const std::filesystem::path& file, const std::string& path) {
    const auto contents = strict_json::ReadWholeFile(file, path);
    try {
        return ParseFe253Parameters(strict_json::ParseStrictJson(contents), path);
    } catch (const std::invalid_argument& error) {
        throw std::invalid_argument(file.string() + ": " + error.what());
    }
}

Fe253Parameters ReadTyreParameters(const Json& value, const std::string& path,
                                  const std::filesystem::path& declaring_file) {
    if (!value.contains("file"))
        return ParseFe253Parameters(value, path);
    const auto file = declaring_file.parent_path() / strict_json::ReadFileReferencePath(value, path);
    return ReadFe253ParametersFile(file.lexically_normal(), path);
}

forces::TyreRoadContactDefinition ParseTyreRoadContact(
    const Json& value, const std::string& path, const std::filesystem::path& declaring_file) {
    RequireExactKeys(value, path,
                     {"name", "wheel_body_name", "parameters", "longitudinal_friction", "lateral_friction"});
    return {RequireString(value.at("name"), path + ".name"),
            RequireString(value.at("wheel_body_name"), path + ".wheel_body_name"),
            ReadTyreParameters(value.at("parameters"), path + ".parameters", declaring_file),
            RequireFiniteNumber(value.at("longitudinal_friction"), path + ".longitudinal_friction"),
            RequireFiniteNumber(value.at("lateral_friction"), path + ".lateral_friction")};
}

// The words of a file for what a constraint holds of the rotation, in the order of the enumerators.
constexpr std::array<std::string_view, 4> kHeldRotationWords{
    "nothing", "first_x_perpendicular_to_second_y", "z_axes_parallel", "everything"};
constexpr std::array<std::string_view, 3> kAxisWords{"x", "y", "z"};

// Rows of `constraints` state their kind first; the other keys follow from it.
void ParseConstraint(const Json& value, const std::string& path, std::size_t order,
                     VehicleDefinition& vehicle) {
    RequireObject(value, path);
    if (!value.contains("kind")) throw std::invalid_argument(path + ".kind is required");
    const auto kind = RequireString(value.at("kind"), path + ".kind");
    const auto read_declaration = [&](auto& constraint) {
        constraint.name = RequireString(value.at("name"), path + ".name");
        constraint.constraint_order = order;
        constraint.may_be_redundant =
            RequireBool(value.at("may_be_redundant"), path + ".may_be_redundant");
    };
    const auto read_ends = [&](auto& constraint) {
        read_declaration(constraint);
        constraint.first_frame_name =
            RequireString(value.at("first_frame_name"), path + ".first_frame_name");
        constraint.second_frame_name =
            RequireString(value.at("second_frame_name"), path + ".second_frame_name");
    };
    if (kind == "coordinate_coupling") {
        RequireExactKeys(value, path, {"kind", "name", "terms", "constant", "may_be_redundant"});
        auto& coupling = vehicle.coordinate_couplings.emplace_back();
        read_declaration(coupling);
        coupling.constant = RequireFiniteNumber(value.at("constant"), path + ".constant");
        const auto& terms = value.at("terms");
        RequireArray(terms, path + ".terms");
        for (std::size_t i = 0; i < terms.size(); ++i) {
            const auto at = ElementPath(path + ".terms", i);
            const auto& term = terms[i];
            RequireObject(term, at);
            RequireExactKeys(term, at, {"joint_name", "coefficient"});
            const auto name = RequireString(term.at("joint_name"), at + ".joint_name");
            RequireObjectAddress(name, at + ".joint_name");
            coupling.terms.push_back(
                {name, RequireFiniteNumber(term.at("coefficient"), at + ".coefficient")});
        }
        return;
    }
    if (kind == "distance") {
        RequireExactKeys(value, path, {"kind", "name", "first_frame_name", "second_frame_name",
                                       "distance_meters", "may_be_redundant"});
        auto& link = vehicle.distance_constraints.emplace_back();
        read_ends(link);
        link.distance_meters =
            RequireFiniteNumber(value.at("distance_meters"), path + ".distance_meters");
        return;
    }
    if (kind != "frame_pair")
        ThrowExpected(path + ".kind", "'frame_pair', 'distance' or 'coordinate_coupling'");
    RequireExactKeys(value, path,
                     {"kind", "name", "first_frame_name", "second_frame_name",
                      "origins_held_along", "held_rotation", "may_be_redundant"});
    auto& constraint = vehicle.frame_pair_constraints.emplace_back();
    read_ends(constraint);
    const Json& axes = value.at("origins_held_along");
    const std::string axes_path = path + ".origins_held_along";
    RequireArray(axes, axes_path);
    constraint.origins_held_along = {};
    for (std::size_t index = 0; index < axes.size(); ++index) {
        const std::string word = RequireString(axes[index], ElementPath(axes_path, index));
        const auto axis =
            static_cast<std::size_t>(std::ranges::find(kAxisWords, word) - kAxisWords.begin());
        if (axis == kAxisWords.size() || std::exchange(constraint.origins_held_along[axis], true))
            ThrowExpected(ElementPath(axes_path, index), "'x', 'y' or 'z', each at most once");
    }
    const auto rotation = static_cast<std::size_t>(
        std::ranges::find(kHeldRotationWords,
                          RequireString(value.at("held_rotation"), path + ".held_rotation")) -
        kHeldRotationWords.begin());
    if (rotation == kHeldRotationWords.size())
        ThrowExpected(path + ".held_rotation",
                      "'nothing', 'first_x_perpendicular_to_second_y', 'z_axes_parallel' or "
                      "'everything'");
    constraint.held_rotation = static_cast<multibody_constraints::HeldRotation>(rotation);
}

template <typename Element, typename Parse>
std::vector<Element> ParseArray(const Json& root, const std::string& root_path,
                                const std::string& key, Parse parse) {
    const std::string path = root_path + "." + key;
    const Json& array = root.at(key);
    RequireArray(array, path);
    std::vector<Element> elements;
    elements.reserve(array.size());
    for (std::size_t index = 0; index < array.size(); ++index) {
        elements.push_back(parse(array[index], ElementPath(path, index)));
    }
    return elements;
}

VehicleMechanicalTrackStationLayoutDefinition ParseMechanicalTrackStationLayout(
    const Json& value, const std::string& path) {
    RequireExactKeys(value, path, {"wheel_pair_station_reference_body_names"});
    VehicleMechanicalTrackStationLayoutDefinition layout;
    const std::string station_references_path = path + ".wheel_pair_station_reference_body_names";
    const Json& station_references = value.at("wheel_pair_station_reference_body_names");
    RequireArray(station_references, station_references_path);
    layout.wheel_pair_station_reference_body_names.reserve(station_references.size());
    for (std::size_t index = 0; index < station_references.size(); ++index) {
        const std::string element_path = ElementPath(station_references_path, index);
        std::string name = RequireString(station_references[index], element_path);
        layout.wheel_pair_station_reference_body_names.push_back(std::move(name));
    }
    return layout;
}

Json EncodeVector(const Eigen::Vector3d& vector) {
    return {{"x", vector.x()}, {"y", vector.y()}, {"z", vector.z()}};
}

Json EncodeRotation(const Eigen::Matrix3d& rotation) {
    if ((rotation.array() == Eigen::Matrix3d::Identity().array()).all()) {
        return {{"form", "aligned_with_body"}};
    }
    // Keep every supplied entry, including finite unfinished orientations.
    Json rows = Json::array();
    for (Eigen::Index row = 0; row < 3; ++row) {
        rows.push_back(EncodeVector(rotation.row(row).transpose()));
    }
    return {{"form", "matrix_rows"}, {"rows", std::move(rows)}};
}

template <typename Element, typename Encode>
Json EncodeArray(const std::vector<Element>& elements, Encode encode) {
    Json array = Json::array();
    for (const auto& element : elements) {
        array.push_back(encode(element));
    }
    return array;
}

template <typename Element>
Json EncodeForceEnds(const Element& element) {
    return {{"name", element.name},
            {"reference_frame_name", element.reference_frame_name},
            {"opposite_frame_name", element.opposite_frame_name}};
}

}  // namespace

std::optional<std::string_view> LocalRecordNameError(std::string_view name) {
    if (name.empty()) return "an element's name cannot be empty";
    if (name.contains('/')) return "a local name cannot contain '/': it separates subsystem instances";
    // Names head the rows and columns of result tables, which tabs and line breaks divide.
    if (std::ranges::any_of(name, [](unsigned char character) { return character < ' '; }))
        return "a name cannot contain a tab, a line break or another control character";
    return {};
}

void RequireLocalRecordName(const std::string& name, const std::string& path) {
    if (auto error = LocalRecordNameError(name))
        throw std::invalid_argument(path + " '" + name + "': " + std::string(*error));
}

void RequireObjectAddress(std::string_view address, const std::string& path) {
    if (address.empty() || address.front() == '/' || address.back() == '/' || address.contains("//"))
        throw std::invalid_argument(path + " must be a relative object address with nonempty segments: '" +
                                    std::string(address) + "'");
}

void RequireMechanicalFileNames(const Json& mechanics, const std::string& path) {
    for (const auto& [family, rows] : mechanics.items()) {
        if (!rows.is_array()) continue;
        for (std::size_t i = 0; i < rows.size(); ++i) {
            const auto at = ElementPath(path + "." + family, i);
            for (const auto& [key, value] : rows[i].items()) {
                if (key == "name" || key == "channel_name" || key == "angle_channel_name") {
                    RequireLocalRecordName(value.get_ref<const std::string&>(), at + "." + key);
                } else if (key == "body_name" || key.ends_with("_body_name") || key.ends_with("_frame_name")) {
                    const auto& address = value.get_ref<const std::string&>();
                    if (!address.empty()) RequireObjectAddress(address, at + "." + key);
                }
            }
        }
    }
}

Json EncodeFe253Parameters(const Fe253Parameters& parameters) {
    Json result = Json::object();
    for (const auto& [key, member] : kTyreParameters)
        result[key] = parameters.*member;
    return result;
}

VehicleDefinition DecodeVehicleDefinitionFromJson(const Json& root, const std::string& path,
                                                  const std::filesystem::path& declaring_file) {
    RequireExactKeys(
        root, path,
        {"vehicle_name", "mechanical_definition_identifier", "mechanical_track_station_layout",
         "rigid_bodies", "fixed_frames", "angle_driven_frames", "revolute_joints", "ball_rpy_joints",
         "prismatic_joints", "weld_joints", "constraints", "active_torque_couples",
         "tyre_road_contacts", "translational_spring_dampers", "roll_spring_damper_couples",
         "series_spring_viscous_dampers", "point_to_point_series_spring_bilinear_dampers",
         "saturated_piecewise_linear_dampers", "reference_frame_linear_bushings",
         "point_to_point_linear_spring_dampers", "point_to_point_hysteretic_springs"});

    VehicleDefinition vehicle;
    vehicle.vehicle_name = RequireString(root.at("vehicle_name"), path + ".vehicle_name");
    vehicle.mechanical_definition_identifier = RequireString(
        root.at("mechanical_definition_identifier"), path + ".mechanical_definition_identifier");
    vehicle.mechanical_track_station_layout = ParseMechanicalTrackStationLayout(
        root.at("mechanical_track_station_layout"), path + ".mechanical_track_station_layout");
    vehicle.rigid_bodies =
        ParseArray<VehicleRigidBodyDefinition>(root, path, "rigid_bodies", ParseRigidBody);
    vehicle.fixed_frames =
        ParseArray<VehicleFixedFrameDefinition>(root, path, "fixed_frames", ParseFixedFrame);
    vehicle.angle_driven_frames = ParseArray<VehicleAngleDrivenFrameDefinition>(
        root, path, "angle_driven_frames", ParseAngleDrivenFrame);
    vehicle.revolute_joints = ParseArray<VehicleRevoluteJointDefinition>(
        root, path, "revolute_joints", ParseRevoluteJoint);
    vehicle.ball_rpy_joints =
        ParseArray<VehicleBallRpyJointDefinition>(root, path, "ball_rpy_joints", ParseBallRpyJoint);
    vehicle.prismatic_joints = ParseArray<VehiclePrismaticJointDefinition>(
        root, path, "prismatic_joints", ParsePrismaticJoint);
    vehicle.weld_joints =
        ParseArray<VehicleWeldJointDefinition>(root, path, "weld_joints", ParseWeldJoint);
    vehicle.force_elements.translational_spring_dampers =
        ParseArray<VehicleTranslationalSpringDamperDefinition>(
            root, path, "translational_spring_dampers", ParseTranslationalSpringDamper);
    vehicle.force_elements.roll_spring_damper_couples =
        ParseArray<VehicleRollSpringDamperCoupleDefinition>(
            root, path, "roll_spring_damper_couples", ParseRollSpringDamperCouple);
    vehicle.force_elements.series_spring_viscous_dampers =
        ParseArray<VehicleSeriesSpringViscousDamperDefinition>(
            root, path, "series_spring_viscous_dampers", ParseSeriesSpringViscousDamper);
    vehicle.force_elements.point_to_point_series_spring_bilinear_dampers =
        ParseArray<VehiclePointToPointSeriesSpringBilinearDamperDefinition>(
            root, path, "point_to_point_series_spring_bilinear_dampers",
            ParsePointToPointSeriesSpringBilinearDamper);
    vehicle.force_elements.saturated_piecewise_linear_dampers =
        ParseArray<VehicleSaturatedPiecewiseLinearDamperDefinition>(
            root, path, "saturated_piecewise_linear_dampers", ParseSaturatedPiecewiseLinearDamper);
    vehicle.force_elements.reference_frame_linear_bushings =
        ParseArray<VehicleReferenceFrameLinearBushingDefinition>(
            root, path, "reference_frame_linear_bushings", ParseReferenceFrameLinearBushing);

    vehicle.force_elements.point_to_point_linear_spring_dampers =
        ParseArray<PointToPointLinearSpringDamperDefinition>(
            root, path, "point_to_point_linear_spring_dampers",
            internal::ParsePointToPointLinearSpringDamper);
    vehicle.force_elements.point_to_point_hysteretic_springs =
        ParseArray<PointToPointHystereticSpringDefinition>(
            root, path, "point_to_point_hysteretic_springs",
            internal::ParsePointToPointHystereticSpring);

    vehicle.active_torque_couples = ParseArray<forces::ActiveTorqueCoupleDefinition>(
        root, path, "active_torque_couples", ParseActiveTorqueCouple);
    vehicle.tyre_road_contacts = ParseArray<forces::TyreRoadContactDefinition>(
        root, path, "tyre_road_contacts", [&](const Json& value, const std::string& at) {
            return ParseTyreRoadContact(value, at, declaring_file);
        });
    const auto& constraints = root.at("constraints");
    RequireArray(constraints, path + ".constraints");
    for (std::size_t index = 0; index < constraints.size(); ++index)
        ParseConstraint(constraints[index], ElementPath(path + ".constraints", index), index,
                        vehicle);
    return vehicle;
}

Json EncodeVehicleDefinitionToJson(const VehicleDefinition& vehicle, const std::string& path) {
    Json result = Json::object();
    result["vehicle_name"] = vehicle.vehicle_name;
    result["mechanical_definition_identifier"] = vehicle.mechanical_definition_identifier;
    const auto& layout = vehicle.mechanical_track_station_layout;
    result["mechanical_track_station_layout"] = {
        {"wheel_pair_station_reference_body_names",
         layout.wheel_pair_station_reference_body_names}};
    result["rigid_bodies"] = EncodeArray(vehicle.rigid_bodies, [](const auto& body) -> Json {
        return {{"name", body.name},
                {"moves_freely_in_world", body.moves_freely_in_world},
                {"mass_kilograms", body.mass_kilograms},
                {"center_of_mass_in_body_frame_meters",
                 EncodeVector(body.center_of_mass_in_body_frame_meters)},
                {"inertia_moments_about_center_of_mass_kilogram_square_meters",
                 EncodeVector(body.inertia_moments_about_center_of_mass_kilogram_square_meters)},
                {"inertia_products_about_center_of_mass_kilogram_square_meters",
                 EncodeVector(body.inertia_products_about_center_of_mass_kilogram_square_meters)}};
    });
    result["fixed_frames"] = EncodeArray(vehicle.fixed_frames, [](const auto& frame) -> Json {
        return {
            {"name", frame.name},
            {"body_name", frame.body_name},
            {"position_in_body_frame_meters", EncodeVector(frame.position_in_body_frame_meters)},
            {"rotation_in_body_frame", EncodeRotation(frame.rotation_in_body_frame)}};
    });
    result["angle_driven_frames"] = EncodeArray(vehicle.angle_driven_frames, [](const auto& frame) -> Json {
        return {{"name", frame.name},
                {"parent_frame_name", frame.parent_frame_name},
                {"zero_position_in_parent_frame_meters", EncodeVector(frame.zero_position_in_parent_frame_meters)},
                {"zero_rotation_in_parent_frame", EncodeRotation(frame.zero_rotation_in_parent_frame)},
                {"axis_in_parent_frame", EncodeVector(frame.axis_in_parent_frame)},
                {"angle_channel_name", frame.angle_channel_name}};
    });
    result["revolute_joints"] = EncodeArray(vehicle.revolute_joints, [](const auto& joint) -> Json {
        return {{"name", joint.name},
                {"parent_frame_name", joint.parent_frame_name},
                {"child_frame_name", joint.child_frame_name},
                {"axis_in_parent_frame", EncodeVector(joint.axis_in_parent_frame)},
                {"damping_newton_metre_seconds_per_radian",
                 joint.damping_newton_metre_seconds_per_radian}};
    });
    result["ball_rpy_joints"] = EncodeArray(vehicle.ball_rpy_joints, [](const auto& joint) -> Json {
        return {{"name", joint.name},
                {"parent_frame_name", joint.parent_frame_name},
                {"child_frame_name", joint.child_frame_name},
                {"default_roll_pitch_yaw_angles_radians",
                 EncodeVector(joint.default_roll_pitch_yaw_angles_radians)}};
    });
    result["prismatic_joints"] = EncodeArray(vehicle.prismatic_joints, [](const auto& joint) -> Json {
        return {{"name", joint.name},
                {"parent_frame_name", joint.parent_frame_name},
                {"child_frame_name", joint.child_frame_name},
                {"axis_in_parent_frame", EncodeVector(joint.axis_in_parent_frame)},
                {"damping_newton_seconds_per_meter", joint.damping_newton_seconds_per_meter}};
    });
    result["weld_joints"] = EncodeArray(vehicle.weld_joints, [](const auto& joint) -> Json {
        return {{"name", joint.name},
                {"parent_frame_name", joint.parent_frame_name},
                {"child_frame_name", joint.child_frame_name}};
    });
    result["translational_spring_dampers"] =
        EncodeArray(vehicle.force_elements.translational_spring_dampers, [](const auto& element) {
            Json encoded = EncodeForceEnds(element);
            encoded["stiffness_newtons_per_meter"] =
                EncodeVector(element.parameters.stiffness_newtons_per_meter);
            encoded["damping_newton_seconds_per_meter"] =
                EncodeVector(element.parameters.damping_newton_seconds_per_meter);
            return encoded;
        });
    result["roll_spring_damper_couples"] =
        EncodeArray(vehicle.force_elements.roll_spring_damper_couples, [](const auto& element) {
            Json encoded = EncodeForceEnds(element);
            encoded["stiffness_newton_meters_per_radian"] =
                element.parameters.stiffness_newton_meters_per_radian;
            encoded["damping_newton_meter_seconds_per_radian"] =
                element.parameters.damping_newton_meter_seconds_per_radian;
            return encoded;
        });
    result["series_spring_viscous_dampers"] =
        EncodeArray(vehicle.force_elements.series_spring_viscous_dampers, [](const auto& element) {
            Json encoded = EncodeForceEnds(element);
            encoded["axis"] = element.axis;
            encoded["series_stiffness_newtons_per_meter"] =
                element.parameters.series_stiffness_newtons_per_meter;
            encoded["series_damping_newton_seconds_per_meter"] =
                element.parameters.series_damping_newton_seconds_per_meter;
            return encoded;
        });
    result["point_to_point_series_spring_bilinear_dampers"] = EncodeArray(
        vehicle.force_elements.point_to_point_series_spring_bilinear_dampers,
        [](const auto& element) {
            Json encoded = EncodeForceEnds(element);
            encoded["series_stiffness_newtons_per_meter"] =
                element.parameters.series_stiffness_newtons_per_meter;
            encoded["damping_below_knee_newton_seconds_per_meter"] =
                element.parameters.damping_below_knee_newton_seconds_per_meter;
            encoded["knee_force_newtons"] = element.parameters.knee_force_newtons;
            encoded["damping_above_knee_newton_seconds_per_meter"] =
                element.parameters.damping_above_knee_newton_seconds_per_meter;
            return encoded;
        });
    result["saturated_piecewise_linear_dampers"] = EncodeArray(
        vehicle.force_elements.saturated_piecewise_linear_dampers, [](const auto& element) {
            Json encoded = EncodeForceEnds(element);
            encoded["axis"] = element.axis;
            encoded["curve"] = EncodeArray(element.parameters.curve, [](const auto& point) -> Json {
                return {{"relative_velocity_meters_per_second",
                         point.relative_velocity_meters_per_second},
                        {"force_newtons", point.force_newtons}};
            });
            return encoded;
        });
    result["reference_frame_linear_bushings"] = EncodeArray(
        vehicle.force_elements.reference_frame_linear_bushings, [](const auto& element) {
            Json encoded = EncodeForceEnds(element);
            encoded["translational_stiffness_newtons_per_meter"] =
                EncodeVector(element.parameters.translational_stiffness_newtons_per_meter);
            encoded["translational_damping_newton_seconds_per_meter"] =
                EncodeVector(element.parameters.translational_damping_newton_seconds_per_meter);
            encoded["rotational_damping_newton_meter_seconds_per_radian"] =
                EncodeVector(element.parameters.rotational_damping_newton_meter_seconds_per_radian);
            return encoded;
        });
    result["point_to_point_linear_spring_dampers"] = EncodeArray(
        vehicle.force_elements.point_to_point_linear_spring_dampers, [](const auto& element) {
            Json encoded = EncodeForceEnds(element);
            encoded["nominal_length_meters"] = element.parameters.nominal_length_meters;
            encoded["stiffness_newtons_per_meter"] = element.parameters.stiffness_newtons_per_meter;
            encoded["damping_newton_seconds_per_meter"] =
                element.parameters.damping_newton_seconds_per_meter;
            return encoded;
        });
    result["point_to_point_hysteretic_springs"] = EncodeArray(
        vehicle.force_elements.point_to_point_hysteretic_springs, [](const auto& element) {
            Json encoded = EncodeForceEnds(element);
            encoded["nominal_length_meters"] = element.parameters.nominal_length_meters;
            encoded["stiffness_newtons_per_meter"] = element.parameters.stiffness_newtons_per_meter;
            encoded["hysteresis_ratio"] = element.parameters.hysteresis_ratio;
            encoded["hysteresis_transition_speed_meters_per_second"] =
                element.parameters.hysteresis_transition_speed_meters_per_second;
            return encoded;
        });
    result["active_torque_couples"] = EncodeArray(vehicle.active_torque_couples, [](const auto& couple) -> Json {
        return {{"channel_name", couple.channel_name},
                {"axis_provider_body_name", couple.axis_provider_body_name},
                {"driven_body_name", couple.driven_body_name},
                {"reaction_body_name", couple.reaction_body_name}};
    });
    result["tyre_road_contacts"] = EncodeArray(vehicle.tyre_road_contacts, [](const auto& tyre) -> Json {
        return {{"name", tyre.name},
                {"wheel_body_name", tyre.wheel_body_name},
                {"parameters", EncodeFe253Parameters(tyre.parameters)},
                {"longitudinal_friction", tyre.longitudinal_friction},
                {"lateral_friction", tyre.lateral_friction}};
    });
    Json constraints = Json::array();
    VisitConstraintsInOrder(vehicle, [&]<class Record>(const Record& constraint) {
        if constexpr (std::same_as<Record, VehicleCoordinateCouplingDefinition>) {
            Json terms = Json::array();
            for (const auto& term : constraint.terms)
                terms.push_back({{"joint_name", term.joint_name},
                                 {"coefficient", term.coefficient}});
            constraints.push_back({{"kind", "coordinate_coupling"},
                                   {"name", constraint.name},
                                   {"terms", std::move(terms)},
                                   {"constant", constraint.constant}});
        } else if constexpr (std::same_as<Record, VehicleDistanceConstraintDefinition>) {
            constraints.push_back({{"kind", "distance"},
                                   {"name", constraint.name},
                                   {"first_frame_name", constraint.first_frame_name},
                                   {"second_frame_name", constraint.second_frame_name},
                                   {"distance_meters", constraint.distance_meters}});
        } else {
            Json axes = Json::array();
            for (std::size_t axis = 0; axis < kAxisWords.size(); ++axis)
                if (constraint.origins_held_along[axis]) axes.push_back(kAxisWords[axis]);
            const auto rotation = static_cast<std::size_t>(constraint.held_rotation);
            constraints.push_back({{"kind", "frame_pair"},
                                   {"name", constraint.name},
                                   {"first_frame_name", constraint.first_frame_name},
                                   {"second_frame_name", constraint.second_frame_name},
                                   {"origins_held_along", std::move(axes)},
                                   {"held_rotation", kHeldRotationWords[rotation]}});
        }
        constraints.back()["may_be_redundant"] = constraint.may_be_redundant;
    });
    result["constraints"] = std::move(constraints);
    strict_json::RequireFiniteJsonNumbers(result, path);
    return result;
}

}  // namespace orvd::configuration::internal

namespace orvd::configuration {

tyre_road_contact::Fe253Parameters LoadFe253ParametersFromJsonFile(const std::filesystem::path& file) {
    return internal::ReadFe253ParametersFile(file, "$");
}

}  // namespace orvd::configuration
