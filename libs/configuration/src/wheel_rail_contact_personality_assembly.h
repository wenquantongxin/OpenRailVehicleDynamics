#pragma once

#include <memory>
#include <string>

#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/configuration/resolved_startup_state.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/wheel_rail_contact/eec_fastsim_solver.h"
#include "orvd/wheel_rail_contact/rail_gauge_datum.h"
#include "orvd/wheel_rail_contact/wheel_rail_contact_runtime_personality.h"

// Binds the resolved contact settings to the solver they bring, or else to the
// EEC and FASTSIM solver built from them.

namespace orvd::configuration {
struct TrackCrossSection;
}  // namespace orvd::configuration

namespace orvd::configuration::internal {

// Everything a source-facing vehicle factory retains after resolving its
// logical identities. The point-list objects are intentionally absent: each
// side model already owns the prepared surface it built from them. The EEC and
// FASTSIM solver is absent where the settings bring their own.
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
    std::shared_ptr<const wheel_rail_contact::EecFastsimSolver> eec_fastsim_solver;
    std::unique_ptr<wheel_rail_contact::WheelRailContactRuntimePersonality> runtime_personality;
};

[[nodiscard]] std::unique_ptr<BoundWheelRailContact> AssembleWheelRailContact(
    const MechanicalContactSettings& contact, const TrackCrossSection& cross_section);

[[nodiscard]] std::unique_ptr<BoundWheelRailContact> AssembleBoundWheelRailContact(
    const StartupWheelRailBinding& startup_binding, const VehicleContactRecord& record,
    const TrackCrossSection& cross_section);

}  // namespace orvd::configuration::internal
