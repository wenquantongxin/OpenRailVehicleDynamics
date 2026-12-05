#pragma once

#include <memory>
#include <string>

#include "orvd/configuration/resolved_startup_state.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/wheel_rail_contact/rail_gauge_datum.h"
#include "orvd/wheel_rail_contact/wheel_rail_contact_model.h"
#include "orvd/wheel_rail_contact/wheel_rail_contact_runtime_personality.h"

// Builds the two immutable side models from the resolved contact settings.

namespace orvd::configuration {
struct TrackCrossSection;
}  // namespace orvd::configuration

namespace orvd::configuration::internal {

// Everything a source-facing vehicle factory retains after resolving its
// logical identities. The point-list objects are intentionally absent: each
// side model already owns the prepared surface it built from them.
struct BoundWheelRailContact {
    StartupWheelRailBinding binding;
    wheel_rail_contact::WheelRailContactConfiguration contact_configuration;
    wheel_rail_contact::WheelProfilePreprocessingConfiguration
        wheel_profile_preprocessing_configuration;
    double track_gauge_meters;
    double gauge_measuring_depth_meters;
    double pose_rail_cant_radians;
    wheel_rail_contact::RailGaugeDatum right_rail_gauge_datum;
    wheel_rail_contact::RailGaugeDatum left_rail_gauge_datum;
    std::unique_ptr<wheel_rail_contact::WheelRailContactRuntimePersonality> runtime_personality;
};

[[nodiscard]] std::unique_ptr<BoundWheelRailContact> AssembleWheelRailContact(
    const VehicleWheelContactConfiguration& wheel,
    const VehicleContactComputationSettings& settings, const std::string& rail_profile_identifier,
    double rail_profile_reference_vertical_offset_meters, const TrackCrossSection& cross_section);

[[nodiscard]] std::unique_ptr<BoundWheelRailContact> AssembleBoundWheelRailContact(
    const StartupWheelRailBinding& startup_binding,
    double rail_profile_reference_vertical_offset_meters, const VehicleContactRecord& record,
    const TrackCrossSection& cross_section);

}  // namespace orvd::configuration::internal
