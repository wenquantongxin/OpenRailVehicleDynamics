#include "orvd/configuration/load_vtt_straight_line_controller.h"

#include <string>

#include "strict_json.h"
#include "vtt_binding_names_json.h"

namespace orvd::configuration {

VttStraightLineControllerAsset LoadVttStraightLineControllerFromJsonFile(
    const std::filesystem::path& path) {
    using namespace strict_json;
    const Json root = ParseStrictJson(ReadWholeFile(path, "straight-line controller"));
    RequireExactKeys(root, "$", {"binding", "speed_pi", "steering"});
    const auto& binding = root.at("binding");
    RequireExactKeys(binding, "$.binding", {"observation_frame", "angle_channels", "torque_channels"});
    VttStraightLineControllerAsset asset;
    asset.binding.observation_frame = RequireString(binding.at("observation_frame"), "$.binding.observation_frame");
    internal::ReadBindingNames(binding, "angle_channels", asset.binding.angle_channels);
    internal::ReadBindingNames(binding, "torque_channels", asset.binding.torque_channels);

    const auto& pi = root.at("speed_pi");
    RequireExactKeys(pi, "$.speed_pi", {"proportional_gain", "integral_gain"});
    asset.gains.speed_proportional_gain =
        RequireFiniteNumber(pi.at("proportional_gain"), "$.speed_pi.proportional_gain");
    asset.gains.speed_integral_gain =
        RequireFiniteNumber(pi.at("integral_gain"), "$.speed_pi.integral_gain");

    const auto& steering = root.at("steering");
    RequireExactKeys(steering, "$.steering", {"lateral_gain_radians_per_meter", "heading_gain", "limit_radians"});
    const auto steer_number = [&](const std::string& key) {
        return RequireFiniteNumber(steering.at(key), "$.steering." + key);
    };
    asset.gains.lateral_gain_radians_per_meter = steer_number("lateral_gain_radians_per_meter");
    asset.gains.heading_gain = steer_number("heading_gain");
    asset.gains.steering_limit_radians = steer_number("limit_radians");
    return asset;
}

}  // namespace orvd::configuration
