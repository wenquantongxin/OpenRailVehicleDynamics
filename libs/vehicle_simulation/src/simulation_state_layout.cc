#include "orvd/vehicle_simulation/simulation_result_metadata.h"

#include <string>
#include <utility>
#include <variant>

#include <nlohmann/json.hpp>

#include "orvd/configuration/assembled_vehicle_system.h"
#include "orvd/configuration/integration_state_families.h"
#include "orvd/forces/tyre_road_contact_force_plan.h"
#include "passive_simulation_metadata.h"

namespace orvd::vehicle_simulation {
namespace {

const char* CoordinateFamilyName(multibody_model::MechanicalCoordinateFamily family) {
    using enum multibody_model::MechanicalCoordinateFamily;
    switch (family) {
        case kTranslation: return "translation";
        case kAngle: return "angle";
        case kQuaternion: return "quaternion";
    }
    std::unreachable();
}

}  // namespace

nlohmann::json ContinuousStateLayout(
    const system_assembly::SystemInstance& system,
    const Eigen::Ref<const Eigen::VectorXd>& initial) {
    using Json = nlohmann::json;
    using enum multibody_model::MechanicalCoordinateKind;
    using namespace configuration::state_family_names;
    const auto& model = system.multibody_model();
    const auto qr = system.generalized_positions_state_range();
    const auto vr = system.generalized_velocities_state_range();
    const auto zr = system.internal_state_range();
    Json blocks = Json::array();
    Json norms = Json::array();
    for (const auto& block : model.coordinate_blocks()) {
        const auto* body = std::get_if<multibody_model::RigidBodyHandle>(&block.owner);
        const auto owner = body ? model.GetRigidBodyName(*body)
                                : model.GetJointName(std::get<multibody_model::JointHandle>(block.owner));
        const auto family = CoordinateFamilyName(CoordinateFamilyOf(block.kind));
        const auto quantities = [&](const char* kind, const char* unit,
                                    const char* velocity_kind, const char* frame, double scale = 1.0) {
            return Json{{"owner", owner}, {"family", family}, {"joint_kind", kind},
                        {"coordinate_start", block.positions.start()}, {"size", block.positions.size()},
                        {"physical_velocity_start", vr.start() + block.velocities.start()},
                        {"physical_velocity_size", block.velocities.size()}, {"position_unit", unit},
                        {"coordinate_velocity_unit", std::string(unit) + "/s"},
                        {"coordinate_acceleration_unit", std::string(unit) + "/s^2"},
                        {"scale_multiplier", scale}, {"physical_velocity_kind", velocity_kind},
                        {"physical_velocity_expression_frame", frame}};
        };
        Json description;
        switch (block.kind) {
            case kFreeQuaternion: {
                const double rho = initial.segment(block.positions.start(), block.positions.size()).norm();
                description = quantities("free_quaternion", "stored_quaternion",
                                         "angular_velocity", "world", rho);
                description["quaternion_order"] = "wxyz";
                description["rotation_convention"] = "R_WB";
                norms.push_back({{"body_name", owner}, {"coordinate_start", block.positions.start()},
                                 {"initial_norm", rho}});
                break;
            }
            case kFreeTranslation:
                description = quantities("free_translation", "m",
                                         "linear_velocity", "world");
                description["position_expression_frame"] = "world";
                break;
            case kRevolute:
                description = quantities("revolute", "rad",
                                         "joint_angular_rate", "joint_axis_in_parent_frame");
                description["angle_convention"] = "child_relative_to_parent_about_declared_joint_axis";
                break;
            case kBallRpy:
                description = quantities("ball_rpy", "rad",
                                         "angular_velocity", "parent_joint_frame");
                description["angle_order"] = "roll_pitch_yaw";
                description["rotation_convention"] = "R_FM=Rz(yaw)*Ry(pitch)*Rx(roll)";
                break;
            case kPrismatic:
                description = quantities("prismatic", "m",
                                         "joint_linear_rate", "joint_axis_in_parent_frame");
                description["position_expression_frame"] = "joint_axis_in_parent_frame";
                break;
        }
        blocks.push_back(std::move(description));
    }
    const auto& states = system.internal_state_layout();
    for (int i = 0; i < states.series_force.size; ++i) {
        const int start = states.series_force.start + i;
        blocks.push_back({{"owner", system.force_plan()->series_force_name(i)},
                          {"family", kSeriesForce}, {"joint_kind", "series_force"},
                          {"internal_state_start", start}, {"physical_state_start", zr.start() + start},
                          {"size", 1}, {"unit", "N"}});
    }
    for (int i = 0; i < states.tyre_lateral_force.size; ++i) {
        const int start = states.tyre_lateral_force.start + i;
        blocks.push_back({{"owner", system.tyre_road_contact_force_plan()->tyre_name(i)},
                          {"family", kTyreLateralForce}, {"internal_state_start", start},
                          {"physical_state_start", zr.start() + start}, {"size", 1}, {"unit", "N"}});
    }
    return Json{
        {"physical_positions", {{"start", qr.start()}, {"size", qr.size()}}},
        {"physical_velocities", {{"start", vr.start()}, {"size", vr.size()}}},
        {"internal_state", {{"start", zr.start()}, {"size", zr.size()}}},
        {"coordinate_blocks", std::move(blocks)},
        {"initial_quaternion_norms", std::move(norms)}};
}

std::string SerializeContinuousStateLayout(
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial) {
    return ContinuousStateLayout(assembled.system(), initial).dump();
}

}  // namespace orvd::vehicle_simulation
