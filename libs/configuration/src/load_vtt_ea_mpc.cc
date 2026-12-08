#include "orvd/configuration/load_vtt_ea_mpc.h"

#include <array>
#include <limits>
#include <string>

#include "strict_json.h"
#include "vtt_binding_names_json.h"

namespace orvd::configuration {
namespace {

using namespace strict_json;

int ReadCount(const Json& value, const std::string& path) {
    const auto count = RequireIndex(value, path);
    if (count > std::numeric_limits<int>::max()) ThrowExpected(path, "a count representable as int");
    return static_cast<int>(count);
}

template<std::size_t N>
void ReadWeights(const Json& value, const std::string& path, std::array<double, N>& weights) {
    RequireArray(value, path);
    if (value.size() != N) ThrowExpected(path, std::to_string(N) + " weights");
    for (std::size_t i = 0; i < N; ++i) weights[i] = RequireFiniteNumber(value[i], ElementPath(path, i));
}

}  // namespace

VttEaMpcAsset LoadVttEaMpcFromJsonFile(const std::filesystem::path& path) {
    using namespace strict_json;
    const Json root = ParseStrictJson(ReadWholeFile(path, "EA MPC parameters"));
    RequireExactKeys(root, "$", {"binding", "model", "prediction", "speed_pi", "allocation", "actuator"});
    VttEaMpcAsset asset;
    const auto& binding = root.at("binding");
    RequireExactKeys(binding, "$.binding", {"observation_frames", "tyres", "angle_channels", "torque_channels"});
    internal::ReadBindingNames(binding, "observation_frames", asset.binding.observation_frames);
    internal::ReadBindingNames(binding, "tyres", asset.binding.tyres);
    internal::ReadBindingNames(binding, "angle_channels", asset.binding.angle_channels);
    internal::ReadBindingNames(binding, "torque_channels", asset.binding.torque_channels);

    auto& p = asset.controller;
    const auto number = [&](const char* group, const char* field) {
        return RequireFiniteNumber(root.at(group).at(field), std::string("$.") + group + "." + field);
    };

    RequireExactKeys(root.at("model"), "$.model",
                     {"section_mass_kg", "yaw_inertia_kg_m2", "hinge_distance_meters",
                      "wheelbase_meters", "track_width_meters", "wheel_radius_meters",
                      "cornering_stiffness_newtons_per_radian", "friction_coefficient", "gravity_mps2"});
    p.section_mass_kg = number("model", "section_mass_kg");
    p.yaw_inertia_kg_m2 = number("model", "yaw_inertia_kg_m2");
    p.hinge_distance_meters = number("model", "hinge_distance_meters");
    p.wheelbase_meters = number("model", "wheelbase_meters");
    p.track_width_meters = number("model", "track_width_meters");
    p.wheel_radius_meters = number("model", "wheel_radius_meters");
    p.cornering_stiffness_newtons_per_radian = number("model", "cornering_stiffness_newtons_per_radian");
    p.friction_coefficient = number("model", "friction_coefficient");
    p.gravity_mps2 = number("model", "gravity_mps2");

    RequireExactKeys(root.at("prediction"), "$.prediction",
                     {"horizon", "relaxation_length_meters", "minimum_lag_seconds", "tracking_weights",
                      "generalized_force_weight", "hinge_force_weight", "lateral_force_limit_newtons",
                      "yaw_moment_limit_newton_metres"});
    p.horizon = ReadCount(root.at("prediction").at("horizon"), "$.prediction.horizon");
    p.relaxation_length_meters = number("prediction", "relaxation_length_meters");
    p.minimum_lag_seconds = number("prediction", "minimum_lag_seconds");
    ReadWeights(root.at("prediction").at("tracking_weights"), "$.prediction.tracking_weights", p.tracking_weights);
    p.generalized_force_weight = number("prediction", "generalized_force_weight");
    p.hinge_force_weight = number("prediction", "hinge_force_weight");
    p.lateral_force_limit_newtons = number("prediction", "lateral_force_limit_newtons");
    p.yaw_moment_limit_newton_metres = number("prediction", "yaw_moment_limit_newton_metres");

    RequireExactKeys(root.at("speed_pi"), "$.speed_pi",
                     {"speed_proportional_gain", "speed_integral_gain",
                      "longitudinal_force_limit_newtons"});
    p.speed_proportional_gain = number("speed_pi", "speed_proportional_gain");
    p.speed_integral_gain = number("speed_pi", "speed_integral_gain");
    p.longitudinal_force_limit_newtons = number("speed_pi", "longitudinal_force_limit_newtons");

    RequireExactKeys(root.at("allocation"), "$.allocation",
                     {"allocation_force_weights", "sideslip_weight", "torque_change_weight",
                      "steering_limit_radians", "motor_limit_newton_metres", "friction_iterations",
                      "friction_tolerance_newton_metres"});
    ReadWeights(root.at("allocation").at("allocation_force_weights"),
                "$.allocation.allocation_force_weights", p.allocation_force_weights);
    p.sideslip_weight = number("allocation", "sideslip_weight");
    p.torque_change_weight = number("allocation", "torque_change_weight");
    p.steering_limit_radians = number("allocation", "steering_limit_radians");
    p.motor_limit_newton_metres = number("allocation", "motor_limit_newton_metres");
    p.friction_iterations = ReadCount(root.at("allocation").at("friction_iterations"),
                                      "$.allocation.friction_iterations");
    p.friction_tolerance_newton_metres = number("allocation", "friction_tolerance_newton_metres");

    RequireExactKeys(root.at("actuator"), "$.actuator",
                     {"steering_rate_radians_per_second", "torque_rate_newton_metres_per_second",
                      "load_capacity_fraction"});
    p.steering_rate_radians_per_second = number("actuator", "steering_rate_radians_per_second");
    p.torque_rate_newton_metres_per_second = number("actuator", "torque_rate_newton_metres_per_second");
    asset.actuator.torque_capacity_per_newton =
        number("actuator", "load_capacity_fraction") * p.friction_coefficient * p.wheel_radius_meters;
    asset.actuator.steering_step_radians =
        p.steering_rate_radians_per_second * actuation::kVttActuationPeriodSeconds;
    asset.actuator.torque_step_newton_metres =
        p.torque_rate_newton_metres_per_second * actuation::kVttActuationPeriodSeconds;
    return asset;
}

}  // namespace orvd::configuration
