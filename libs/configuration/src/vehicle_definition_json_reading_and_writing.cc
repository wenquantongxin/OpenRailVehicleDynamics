#include "vehicle_definition_json_reading_and_writing.h"

#include "orvd/configuration/load_vehicle_definition.h"

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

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

// Reading assigns the fields that writing visits on a const record.
template <class Actual, class Expected>
concept ForceFieldRecord = std::same_as<std::remove_const_t<Actual>, Expected>;

void VisitParameterFields(
    ForceFieldRecord<forces::TranslationalSpringDamperParameters> auto& parameters, auto visit) {
    visit("stiffness_newtons_per_meter", parameters.stiffness_newtons_per_meter);
    visit("damping_newton_seconds_per_meter", parameters.damping_newton_seconds_per_meter);
}

void VisitParameterFields(
    ForceFieldRecord<forces::RollSpringDamperCoupleParameters> auto& parameters, auto visit) {
    visit("stiffness_newton_meters_per_radian", parameters.stiffness_newton_meters_per_radian);
    visit("damping_newton_meter_seconds_per_radian",
          parameters.damping_newton_meter_seconds_per_radian);
}

void VisitParameterFields(
    ForceFieldRecord<forces::SeriesSpringViscousDamperParameters> auto& parameters, auto visit) {
    visit("series_stiffness_newtons_per_meter", parameters.series_stiffness_newtons_per_meter);
    visit("series_damping_newton_seconds_per_meter",
          parameters.series_damping_newton_seconds_per_meter);
}

void VisitParameterFields(
    ForceFieldRecord<forces::PointToPointSeriesSpringBilinearDamperParameters> auto& parameters,
    auto visit) {
    visit("series_stiffness_newtons_per_meter", parameters.series_stiffness_newtons_per_meter);
    visit("damping_below_knee_newton_seconds_per_meter",
          parameters.damping_below_knee_newton_seconds_per_meter);
    visit("knee_force_newtons", parameters.knee_force_newtons);
    visit("damping_above_knee_newton_seconds_per_meter",
          parameters.damping_above_knee_newton_seconds_per_meter);
}

void VisitParameterFields(
    ForceFieldRecord<forces::PointToPointLinearSpringDamperParameters> auto& parameters,
    auto visit) {
    visit("nominal_length_meters", parameters.nominal_length_meters);
    visit("stiffness_newtons_per_meter", parameters.stiffness_newtons_per_meter);
    visit("damping_newton_seconds_per_meter", parameters.damping_newton_seconds_per_meter);
}

void VisitParameterFields(
    ForceFieldRecord<forces::PointToPointHystereticSpringParameters> auto& parameters, auto visit) {
    visit("nominal_length_meters", parameters.nominal_length_meters);
    visit("stiffness_newtons_per_meter", parameters.stiffness_newtons_per_meter);
    visit("hysteresis_ratio", parameters.hysteresis_ratio);
    visit("hysteresis_transition_speed_meters_per_second",
          parameters.hysteresis_transition_speed_meters_per_second);
}

void VisitParameterFields(
    ForceFieldRecord<forces::SaturatedPiecewiseLinearDamperParameters> auto& parameters,
    auto visit) {
    visit("curve", parameters.curve);
}

void VisitParameterFields(
    ForceFieldRecord<forces::ReferenceFrameLinearBushingParameters> auto& parameters, auto visit) {
    visit("translational_stiffness_newtons_per_meter",
          parameters.translational_stiffness_newtons_per_meter);
    visit("translational_damping_newton_seconds_per_meter",
          parameters.translational_damping_newton_seconds_per_meter);
    visit("rotational_damping_newton_meter_seconds_per_radian",
          parameters.rotational_damping_newton_meter_seconds_per_radian);
}

void VisitParameterFields(
    ForceFieldRecord<forces::PointPlaneContactParameters> auto& parameters, auto visit) {
    visit("normal_stiffness_newtons_per_meter", parameters.normal_stiffness_newtons_per_meter);
    visit("normal_damping_newton_seconds_per_meter",
          parameters.normal_damping_newton_seconds_per_meter);
    visit("damping_transition_depth_meters", parameters.damping_transition_depth_meters);
    visit("friction_coefficient", parameters.friction_coefficient);
    visit("friction_transition_speed_meters_per_second",
          parameters.friction_transition_speed_meters_per_second);
}

void VisitParameterFields(
    ForceFieldRecord<forces::RevoluteSpringDamperParameters> auto& parameters, auto visit) {
    visit("stiffness_newton_meters_per_radian", parameters.stiffness_newton_meters_per_radian);
    visit("damping_newton_meter_seconds_per_radian",
          parameters.damping_newton_meter_seconds_per_radian);
    visit("nominal_angle_radians", parameters.nominal_angle_radians);
    visit("additional_torque_newton_meters", parameters.additional_torque_newton_meters);
}

void VisitParameterFields(
    ForceFieldRecord<forces::PrescribedForceParameters> auto& parameters, auto visit) {
    visit("direction_in_reference_frame", parameters.direction_in_reference_frame);
    visit("force_newtons", parameters.force_newtons);
}

void VisitForceFields(auto& element, auto visit) {
    visit("name", element.name);
    if constexpr (requires { element.joint_name; }) {
        visit("joint_name", element.joint_name);
    } else {
        visit("reference_frame_name", element.reference_frame_name);
        visit("opposite_frame_name", element.opposite_frame_name);
        if constexpr (requires { element.axis; }) {
            visit("axis", element.axis);
        }
    }
    VisitParameterFields(element.parameters, visit);
}

using CurvePoint = forces::SaturatedPiecewiseLinearDamperPoint;

void VisitForceFields(ForceFieldRecord<CurvePoint> auto& point, auto visit) {
    visit("relative_velocity_meters_per_second", point.relative_velocity_meters_per_second);
    visit("force_newtons", point.force_newtons);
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

std::string ReadKind(const Json& value, const std::string& path) {
    RequireObject(value, path);
    if (!value.contains("kind")) throw std::invalid_argument(path + ".kind is required");
    return RequireString(value.at("kind"), path + ".kind");
}

void ParseConstraint(const Json& value, const std::string& path, std::size_t order,
                     VehicleDefinition& vehicle) {
    const auto kind = ReadKind(value, path);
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

forces::TimeValue ParseTimeValue(const Json& value, const std::string& path) {
    if (value.is_number()) return RequireFiniteNumber(value, path);
    if (!value.is_object()) ThrowExpected(path, "a finite number or a time curve");
    RequireExactKeys(value, path, {"interpolation", "points"});
    const auto word = RequireString(value.at("interpolation"), path + ".interpolation");
    const auto interpolation = forces::ParseInterpolationWord(word);
    if (!interpolation)
        throw std::invalid_argument(path + ".interpolation names an unknown interpolation '" +
                                    word + "'");
    const auto& points = value.at("points");
    RequireArray(points, path + ".points");
    forces::TimeCurve curve{*interpolation, {}};
    curve.points.reserve(points.size());
    for (const auto& point : points) {
        const auto row = path + " row " + std::to_string(curve.points.size() + 1);
        RequireExactKeys(point, row, {"time_seconds", "value"});
        curve.points.push_back(
            {RequireFiniteNumber(point.at("time_seconds"), row + ".time_seconds"),
             RequireFiniteNumber(point.at("value"), row + ".value")});
    }
    return curve;
}

Json EncodeTimeValue(const forces::TimeValue& input) {
    if (const auto* number = std::get_if<double>(&input)) return *number;
    const auto& curve = std::get<forces::TimeCurve>(input);
    const auto encode = [](const forces::TimePoint& point) {
        return Json{{"time_seconds", point.time_seconds}, {"value", point.value}};
    };
    return {{"interpolation", forces::InterpolationWord(curve.interpolation)},
            {"points", EncodeArray(curve.points, encode)}};
}

template <class Record>
Record ParseForceRecord(const Json& value, const std::string& path) {
    Record record;
    std::vector<std::string_view> keys;
    if constexpr (!std::same_as<Record, CurvePoint>) keys.emplace_back("kind");
    VisitForceFields(record, [&](const char* key, const auto&) { keys.emplace_back(key); });
    RequireExactKeys(value, path, keys);
    VisitForceFields(record, [&]<class Field>(const char* key, Field& field) {
        if constexpr (std::same_as<Field, std::vector<CurvePoint>>) {
            field = ParseArray<CurvePoint>(value, path, key, ParseForceRecord<CurvePoint>);
        } else if constexpr (std::same_as<Field, forces::TimeValue>) {
            field = ParseTimeValue(value.at(key), path + "." + key);
        } else if constexpr (std::same_as<Field, Eigen::Vector3d>) {
            field = RequireVector(value.at(key), path + "." + key);
        } else if constexpr (std::same_as<Field, std::string>) {
            field = RequireString(value.at(key), path + "." + key);
        } else {
            field = RequireFiniteNumber(value.at(key), path + "." + key);
        }
    });
    return record;
}

void ParseForceElement(const Json& value, std::string path, std::size_t order,
                       VehicleDefinition& vehicle) {
    const auto kind = ReadKind(value, path);
    bool found = false;
    const auto read = [&]<class Record>(std::vector<Record>& elements) {
        const auto& family = forces::kForceFamily<Record>;
        if (kind != family.kind_word) return;
        if (auto name = value.find("name"); name != value.end() && name->is_string())
            path += " (" + std::string(family.name) + " '" + name->get<std::string>() + "')";
        auto& element = elements.emplace_back(ParseForceRecord<Record>(value, path));
        element.force_element_order = order;
        found = true;
    };
    forces::VisitForceElementFamilies(read, vehicle.force_elements);
    if (!found)
        throw std::invalid_argument(path + ".kind names an unknown force element kind '" +
                                    kind + "'");
}

template <class Record>
Json EncodeForceRecord(const Record& record) {
    Json result = Json::object();
    if constexpr (!std::same_as<Record, CurvePoint>)
        result["kind"] = forces::kForceFamily<Record>.kind_word;
    VisitForceFields(record, [&]<class Field>(const char* key, const Field& field) {
        if constexpr (std::same_as<Field, std::vector<CurvePoint>>) {
            result[key] = EncodeArray(field, EncodeForceRecord<CurvePoint>);
        } else if constexpr (std::same_as<Field, forces::TimeValue>) {
            result[key] = EncodeTimeValue(field);
        } else if constexpr (std::same_as<Field, Eigen::Vector3d>) {
            result[key] = EncodeVector(field);
        } else {
            result[key] = field;
        }
    });
    return result;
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
                } else if (family == "force_elements" && key == "joint_name") {
                    const auto& address = value.get_ref<const std::string&>();
                    if (!address.empty()) {
                        const auto& name = rows[i].at("name").get_ref<const std::string&>();
                        RequireObjectAddress(
                            address, at + ".joint_name of force element '" + name + "'");
                    }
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
    VehicleDefinition vehicle;
    RequireExactKeys(root, path,
                     {"vehicle_name", "mechanical_definition_identifier",
                      "mechanical_track_station_layout", "rigid_bodies", "fixed_frames",
                      "angle_driven_frames", "revolute_joints", "ball_rpy_joints",
                      "prismatic_joints", "weld_joints", "constraints", "active_torque_couples",
                      "tyre_road_contacts", "force_elements"});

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
    const auto& elements = root.at("force_elements");
    RequireArray(elements, path + ".force_elements");
    for (std::size_t index = 0; index < elements.size(); ++index)
        ParseForceElement(elements[index], ElementPath(path + ".force_elements", index), index,
                          vehicle);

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
    Json elements = Json::array();
    VisitForceElementsInOrder(vehicle, [&](const auto& element) {
        elements.push_back(EncodeForceRecord(element));
    });
    result["force_elements"] = std::move(elements);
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
