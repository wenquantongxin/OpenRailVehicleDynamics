#include "vehicle_project_json_reading_and_writing.h"

#include <Eigen/Geometry>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "vehicle_contact_record_json_reading_and_writing.h"
#include "vehicle_definition_json_reading_and_writing.h"
#include "visual_definition_json.h"

namespace orvd::vehicle_project::internal {
namespace {

using configuration::strict_json::ElementPath;
using configuration::strict_json::Json;
using configuration::strict_json::RequireArray;
using configuration::strict_json::RequireExactKeys;
using configuration::strict_json::RequireFiniteNumber;
using configuration::strict_json::RequireObject;
using configuration::strict_json::RequireString;

constexpr const char* kGravityKey = "gravitational_acceleration_meters_per_second_squared";

constexpr auto kFreeBodiesKey = ElementKindRecords<ElementKind::kRigidBody>::kInitialPositionsKey;
constexpr auto kRevoluteJointsKey =
    ElementKindRecords<ElementKind::kRevoluteJoint>::kInitialPositionsKey;
constexpr auto kBallRpyJointsKey =
    ElementKindRecords<ElementKind::kBallRpyJoint>::kInitialPositionsKey;

Json EncodeVector(const Eigen::Vector3d& v) {
    return {{"x", v.x()}, {"y", v.y()}, {"z", v.z()}};
}

Json EncodePose(const configuration::FreeBodyInitialPose& pose) {
    const auto& r = pose.rotation_reference_from_body;
    return {
        {"body_name", pose.body_name},
        {"position_meters", EncodeVector(pose.position_meters)},
        {"rotation_reference_from_body", {{"w", r.w()}, {"x", r.x()}, {"y", r.y()}, {"z", r.z()}}}};
}

configuration::FreeBodyInitialPose DecodePose(const Json& value, const std::string& path) {
    RequireExactKeys(value, path, {"body_name", "position_meters", "rotation_reference_from_body"});
    const auto& r = value.at("rotation_reference_from_body");
    const auto rotation_path = path + ".rotation_reference_from_body";
    RequireExactKeys(r, rotation_path, {"w", "x", "y", "z"});
    return {.body_name = RequireString(value.at("body_name"), path + ".body_name"),
            .position_meters = configuration::strict_json::RequireFiniteVector3(
                value.at("position_meters"), path + ".position_meters"),
            .rotation_reference_from_body =
                Eigen::Quaterniond(RequireFiniteNumber(r.at("w"), rotation_path + ".w"),
                                   RequireFiniteNumber(r.at("x"), rotation_path + ".x"),
                                   RequireFiniteNumber(r.at("y"), rotation_path + ".y"),
                                   RequireFiniteNumber(r.at("z"), rotation_path + ".z"))};
}

Json EncodeGroups(const std::vector<ElementGroup>& groups) {
    Json encoded = Json::array();
    for (const ElementGroup& group : groups) {
        Json members = Json::array();
        for (const ElementReference& member : group.members) {
            members.push_back(
                {{"kind", std::string(ElementKindWord(member.kind))}, {"name", member.name}});
        }
        encoded.push_back({{"name", group.name},
                           {"members", std::move(members)},
                           {"subgroups", EncodeGroups(group.subgroups)}});
    }
    return encoded;
}

ElementReference DecodeGroupMember(const Json& value, const std::string& path) {
    RequireExactKeys(value, path, {"kind", "name"});
    const std::optional<ElementKind> kind =
        FindElementKindWrittenAs(RequireString(value.at("kind"), path + ".kind"));
    if (!kind.has_value()) {
        configuration::strict_json::ThrowExpected(path + ".kind", "an element kind word");
    }
    return {*kind, RequireString(value.at("name"), path + ".name")};
}

std::vector<ElementGroup> DecodeGroups(const Json& value, const std::string& path) {
    RequireArray(value, path);
    std::vector<ElementGroup> groups;
    for (std::size_t index = 0; index < value.size(); ++index) {
        const Json& group = value[index];
        const std::string group_path = ElementPath(path, index);
        RequireExactKeys(group, group_path, {"name", "members", "subgroups"});
        const Json& members = group.at("members");
        const std::string members_path = group_path + ".members";
        RequireArray(members, members_path);
        std::vector<ElementReference> decoded_members;
        for (std::size_t member = 0; member < members.size(); ++member) {
            decoded_members.push_back(
                DecodeGroupMember(members[member], ElementPath(members_path, member)));
        }
        groups.push_back(
            {.name = RequireString(group.at("name"), group_path + ".name"),
             .members = std::move(decoded_members),
             .subgroups = DecodeGroups(group.at("subgroups"), group_path + ".subgroups")});
    }
    return groups;
}

template <typename Element, typename Encode>
Json EncodeArray(const std::vector<Element>& elements, Encode encode) {
    Json encoded = Json::array();
    for (const Element& element : elements) {
        encoded.push_back(encode(element));
    }
    return encoded;
}

template <typename Element, typename Decode>
std::vector<Element> DecodeArray(const Json& value, const std::string& path, Decode decode) {
    RequireArray(value, path);
    std::vector<Element> elements;
    elements.reserve(value.size());
    for (std::size_t index = 0; index < value.size(); ++index) {
        elements.push_back(decode(value[index], ElementPath(path, index)));
    }
    return elements;
}

Json EncodeInitialState(const ProjectInitialState& state) {
    Json positions;
    positions[kFreeBodiesKey] = EncodeArray(state.positions.free_bodies, EncodePose);
    positions[kRevoluteJointsKey] =
        EncodeArray(state.positions.revolute_joints, [](const auto& joint) -> Json {
            return {{"joint_name", joint.joint_name}, {"position_radians", joint.position_radians}};
        });
    positions[kBallRpyJointsKey] =
        EncodeArray(state.positions.ball_rpy_joints, [](const auto& joint) -> Json {
            return {{"joint_name", joint.joint_name},
                    {"roll_pitch_yaw_angles_radians",
                     EncodeVector(joint.roll_pitch_yaw_angles_radians)}};
        });
    return {{"reference_frame",
             state.reference_frame == PositionReferenceFrame::kWorld ? "world" : "track"},
            {"positions", std::move(positions)}};
}

ProjectInitialState DecodeInitialState(const Json& state) {
    const std::string path = "$.initial_state.positions";
    RequireExactKeys(state, "$.initial_state", {"reference_frame", "positions"});
    const auto& positions = state.at("positions");
    RequireExactKeys(positions, path, {kFreeBodiesKey, kRevoluteJointsKey, kBallRpyJointsKey});
    const auto frame =
        RequireString(state.at("reference_frame"), "$.initial_state.reference_frame");
    if (frame != "world" && frame != "track") {
        configuration::strict_json::ThrowExpected("$.initial_state.reference_frame",
                                                  "world or track");
    }
    ProjectInitialState decoded;
    decoded.reference_frame =
        frame == "world" ? PositionReferenceFrame::kWorld : PositionReferenceFrame::kTrack;
    decoded.positions.free_bodies = DecodeArray<configuration::FreeBodyInitialPose>(
        positions.at(kFreeBodiesKey), path + "." + kFreeBodiesKey, DecodePose);
    decoded.positions.revolute_joints = DecodeArray<configuration::RevoluteJointInitialPosition>(
        positions.at(kRevoluteJointsKey), path + "." + kRevoluteJointsKey,
        [](const Json& row, const std::string& row_path) {
            RequireExactKeys(row, row_path, {"joint_name", "position_radians"});
            return configuration::RevoluteJointInitialPosition{
                RequireString(row.at("joint_name"), row_path + ".joint_name"),
                RequireFiniteNumber(row.at("position_radians"), row_path + ".position_radians")};
        });
    decoded.positions.ball_rpy_joints = DecodeArray<configuration::BallRpyJointInitialPosition>(
        positions.at(kBallRpyJointsKey), path + "." + kBallRpyJointsKey,
        [](const Json& row, const std::string& row_path) {
            RequireExactKeys(row, row_path, {"joint_name", "roll_pitch_yaw_angles_radians"});
            return configuration::BallRpyJointInitialPosition{
                RequireString(row.at("joint_name"), row_path + ".joint_name"),
                configuration::strict_json::RequireFiniteVector3(
                    row.at("roll_pitch_yaw_angles_radians"),
                    row_path + ".roll_pitch_yaw_angles_radians")};
        });
    return decoded;
}

}  // namespace

Json EncodeVehicleProjectToJson(const VehicleProject& project) {
    const std::string gravity_path = std::string("$.") + kGravityKey;
    if (!project.gravitational_acceleration_meters_per_second_squared.has_value()) {
        throw std::invalid_argument(gravity_path +
                                    " cannot be written: the project states no gravitational "
                                    "acceleration");
    }
    Json document = {
        {"vehicle_definition", configuration::internal::EncodeVehicleDefinitionToJson(
                                   project.vehicle_definition, "$.vehicle_definition")},
        {"contact_record", project.contact_record.has_value()
                               ? configuration::internal::EncodeVehicleContactRecordToJson(
                                     *project.contact_record, "$.contact_record")
                               : Json(nullptr)},
        {kGravityKey, *project.gravitational_acceleration_meters_per_second_squared},
        {"initial_state", EncodeInitialState(project.initial_state)},
        {"element_groups", EncodeGroups(project.element_groups)},
        {"visual_definition",
         project.visual_definition
             ? EncodeVisualDefinition(*project.visual_definition, "$.visual_definition")
             : Json(nullptr)}};
    // The configuration encoders check their own records; these are the
    // numbers this document adds.
    configuration::strict_json::RequireFiniteJsonNumbers(document.at(kGravityKey), gravity_path);
    configuration::strict_json::RequireFiniteJsonNumbers(document.at("initial_state"),
                                                         "$.initial_state");
    return document;
}

VehicleProject DecodeVehicleProjectFromJson(const Json& document) {
    RequireExactKeys(document, "$",
                     {"vehicle_definition", "contact_record", kGravityKey, "initial_state",
                      "element_groups", "visual_definition"});
    VehicleProject project{.vehicle_definition =
                               configuration::internal::DecodeVehicleDefinitionFromJson(
                                   document.at("vehicle_definition"), "$.vehicle_definition")};
    if (const Json& contact_record = document.at("contact_record"); !contact_record.is_null()) {
        project.contact_record = configuration::internal::DecodeVehicleContactRecordFromJson(
            contact_record, "$.contact_record");
    }
    project.gravitational_acceleration_meters_per_second_squared =
        RequireFiniteNumber(document.at(kGravityKey), std::string("$.") + kGravityKey);
    project.initial_state = DecodeInitialState(document.at("initial_state"));
    project.element_groups = DecodeGroups(document.at("element_groups"), "$.element_groups");
    const Json& visual_definition = document.at("visual_definition");
    if (visual_definition.is_object()) {
        project.visual_definition =
            DecodeVisualDefinition(visual_definition, "$.visual_definition");
    } else if (!visual_definition.is_null()) {
        configuration::strict_json::ThrowExpected("$.visual_definition", "a JSON object or null");
    }
    return project;
}

}  // namespace orvd::vehicle_project::internal
