#include "orvd/vehicle_simulation/simulation_result_metadata.h"

#include <string>
#include <utility>

#include <nlohmann/json.hpp>

#include "orvd/configuration/assembled_vehicle_system.h"
#include "passive_simulation_metadata.h"

namespace orvd::vehicle_simulation {

nlohmann::json ContinuousStateLayout(
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial) {
    using Json = nlohmann::json;
    const auto& system = assembled.system();
    const auto& model = assembled.model();
    const auto qr = system.generalized_positions_state_range();
    const auto vr = system.generalized_velocities_state_range();
    const auto zr = system.series_spring_damper_force_state_range();
    Json blocks = Json::array();
    const auto coordinate_block = [&](const std::string& owner, const char* family,
                                      const char* joint_kind,
                                      int start, int size,
                                      int velocity_start, int velocity_size,
                                      double multiplier, const char* unit) {
        blocks.push_back({{"owner", owner}, {"family", family}, {"joint_kind", joint_kind},
                          {"coordinate_start", start}, {"size", size},
                          {"physical_velocity_start", vr.start() + velocity_start},
                          {"physical_velocity_size", velocity_size},
                          {"position_unit", unit},
                          {"coordinate_velocity_unit", std::string(unit) + "/s"},
                          {"coordinate_acceleration_unit", std::string(unit) + "/s^2"},
                          {"scale_multiplier", multiplier}});
    };
    Json norms = Json::array();
    for (const auto& vehicle : assembled.instance_bindings()) {
        for (const auto& body_name : vehicle.binding.free_body_names) {
            const auto handle = model.GetRigidBodyByName(body_name);
            const auto range = model.GetFreeBodyPositionRange(handle);
            const auto velocity = model.GetFreeBodyVelocityRange(handle);
            const double rho = initial.segment(range.start(), 4).norm();
            coordinate_block(body_name, "quaternion", "free_quaternion", range.start(), 4,
                             velocity.start(), 3, rho, "stored_quaternion");
            blocks.back()["quaternion_order"] = "wxyz";
            blocks.back()["rotation_convention"] = "R_WB";
            blocks.back()["physical_velocity_kind"] = "angular_velocity";
            blocks.back()["physical_velocity_expression_frame"] = "world";
            coordinate_block(body_name, "translation", "free_translation", range.start() + 4, 3,
                             velocity.start() + 3, 3, 1.0, "m");
            blocks.back()["position_expression_frame"] = "world";
            blocks.back()["physical_velocity_kind"] = "linear_velocity";
            blocks.back()["physical_velocity_expression_frame"] = "world";
            norms.push_back({{"body_name", body_name},
                             {"coordinate_start", range.start()},
                             {"initial_norm", rho}});
        }
    }
    const auto angle_joint = [&](const std::string& name, const char* joint_kind) {
        const auto joint = model.GetJointByName(name);
        const auto range = model.GetJointPositionRange(joint);
        const auto velocity = model.GetJointVelocityRange(joint);
        coordinate_block(name, "angle", joint_kind, range.start(), range.size(),
                         velocity.start(), velocity.size(), 1.0, "rad");
        if (range.size() == 3) {
            blocks.back()["angle_order"] = "roll_pitch_yaw";
            blocks.back()["rotation_convention"] = "R_FM=Rz(yaw)*Ry(pitch)*Rx(roll)";
            blocks.back()["physical_velocity_kind"] = "angular_velocity";
            blocks.back()["physical_velocity_expression_frame"] = "parent_joint_frame";
        } else {
            blocks.back()["angle_convention"] = "child_relative_to_parent_about_declared_joint_axis";
            blocks.back()["physical_velocity_kind"] = "joint_angular_rate";
            blocks.back()["physical_velocity_expression_frame"] = "joint_axis_in_parent_frame";
        }
    };
    for (const auto& vehicle : assembled.instance_bindings()) {
        for (const auto& name : vehicle.binding.revolute_joint_names)
            angle_joint(name, "revolute");
        for (const auto& name : vehicle.binding.ball_rpy_joint_names)
            angle_joint(name, "ball_rpy");
    }
    const auto force_block = [&](const std::string& name,
                                 system_assembly::SystemContinuousStateRange range) {
        const int start = range.start() - zr.start();
        blocks.push_back({{"owner", name}, {"family", "force"}, {"joint_kind", "series_force"},
                          {"internal_state_start", start}, {"physical_state_start", range.start()},
                          {"size", 1}, {"unit", "N"}});
    };
    for (const auto& vehicle : assembled.instance_bindings()) {
        for (const auto& name : vehicle.binding.series_spring_viscous_damper_names) {
            force_block(name, system.series_spring_damper_force_state_range(
                                  system.GetSeriesSpringViscousDamperIndexByName(name)));
        }
        for (const auto& name :
             vehicle.binding.point_to_point_series_spring_bilinear_damper_names) {
            force_block(name,
                        system.series_spring_damper_force_state_range(
                            system.GetPointToPointSeriesSpringBilinearDamperIndexByName(name)));
        }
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
    return ContinuousStateLayout(assembled, initial).dump();
}

}  // namespace orvd::vehicle_simulation
