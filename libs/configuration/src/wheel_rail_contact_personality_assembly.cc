#include "wheel_rail_contact_personality_assembly.h"

#include <string>
#include <utility>

#include "configuration_identifier_validation.h"
#include "orvd/configuration/track_cross_section.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "record_validation_error.h"
#include "wheel_rail_pose_constants.h"

namespace orvd::configuration {

void VehicleContactRecord::RequireStartupBinding(const StartupWheelRailBinding& binding) const {
    internal::RequireMatchingLogicalIdentifier(
        binding.wheel_profile_identifier, wheel.profile.identifier(),
        "vehicle wheel-rail contact: wheel profile identifier", "contact record");
    internal::RequireMatchingLogicalIdentifier(
        binding.wheel_rail_contact_strategy_identifier, computation.contact_strategy_identifier,
        "vehicle wheel-rail contact: wheel-rail contact strategy identifier", "contact record");
}

namespace internal {
namespace {

using wheel_rail_contact::EecFastsimSolver;
using wheel_rail_contact::ProfileRole;
using wheel_rail_contact::RailGaugeDatum;
using wheel_rail_contact::WheelRailPoseConstants;
using wheel_rail_contact::WheelSide;

}  // namespace

WheelRailPoseConstants MakePoseConstants(const RailGaugeDatum& rail_gauge_datum, WheelSide side,
                                         const VehicleWheelContactConfiguration& wheel) {
    return WheelRailPoseConstants{
        .rail_lateral_datum_meters = rail_gauge_datum.lateral_datum_meters,
        .rail_vertical_datum_meters = 0.0,
        .rail_roll_radians = rail_gauge_datum.roll_radians,
        .wheel_lateral_datum_meters = side == WheelSide::kRight
                                          ? wheel.wheel_lateral_datum_magnitude_meters
                                          : -wheel.wheel_lateral_datum_magnitude_meters,
        .nominal_rolling_radius_meters = wheel.nominal_rolling_radius_meters,
    };
}

std::unique_ptr<BoundWheelRailContact> AssembleBoundWheelRailContact(
    const StartupWheelRailBinding& startup_binding, const VehicleContactRecord& record,
    const TrackCrossSection& cross_section) {
    record.RequireStartupBinding(startup_binding);
    return AssembleWheelRailContact(
        {record.wheel, record.computation, startup_binding.rail_profile_identifier},
        cross_section);
}

std::unique_ptr<BoundWheelRailContact> AssembleWheelRailContact(
    const MechanicalContactSettings& contact, const TrackCrossSection& cross_section) {
    const VehicleWheelContactConfiguration& wheel = contact.wheel;
    const VehicleContactComputationSettings& computation = contact.computation;
    cross_section.RequireRailProfile(contact.rail_profile_identifier);
    wheel_rail_contact::ContactGeometryConfiguration geometry(
        cross_section.geometry_rail_cant_radians);
    geometry.nominal_rolling_radius_meters = wheel.nominal_rolling_radius_meters;
    geometry.envelope_bin_width_meters = computation.geometry.envelope_bin_width_meters;
    geometry.rail_profile_rescan_step_meters = computation.geometry.rail_profile_rescan_step_meters;
    const wheel_rail_contact::WheelRailContactConfiguration contact_configuration{
        .geometry = geometry,
        .normal =
            {
                .material = computation.material,
                .penetration_equivalence_factor = computation.normal.penetration_equivalence_factor,
                .reference_damping_newton_seconds_per_meter =
                    computation.normal.reference_damping_newton_seconds_per_meter,
                .reference_stiffness_newtons_per_meter =
                    computation.normal.reference_stiffness_newtons_per_meter,
                .damping_activation_penetration_meters =
                    computation.normal.damping_activation_penetration_meters,
            },
        .creepage = computation.creepage,
        .friction = computation.friction,
        .tangential =
            {
                .longitudinal_cells = computation.tangential.longitudinal_cells,
                .lateral_strips = computation.tangential.lateral_strips,
                .refinement_width = computation.tangential.refinement_width,
                .material = computation.material,
            },
        .material = computation.material,
        .creep_coefficients_outside_table = computation.creep_coefficients_outside_table,
    };
    const auto& rail_profile = cross_section.rail_profile;
    const auto& wheel_profile = wheel.profile;
    if (wheel_profile.role() != ProfileRole::kWheel) {
        throw RecordValidationError<>(typeid(wheel_profile), {},
                                     "wheel profile '" + wheel_profile.identifier() +
                                         "' declares the rail profile role",
                                     "profile_role");
    }

    const RailGaugeDatum right_rail_gauge_datum = cross_section.LayRail(WheelSide::kRight).datum;
    const RailGaugeDatum left_rail_gauge_datum = cross_section.LayRail(WheelSide::kLeft).datum;
    const WheelRailPoseConstants right_pose_constants =
        MakePoseConstants(right_rail_gauge_datum, WheelSide::kRight, wheel);
    const WheelRailPoseConstants left_pose_constants =
        MakePoseConstants(left_rail_gauge_datum, WheelSide::kLeft, wheel);

    std::shared_ptr<const EecFastsimSolver> eec_fastsim_solver;
    if (!contact.solver)
        eec_fastsim_solver = std::make_shared<const EecFastsimSolver>(
            wheel_profile, rail_profile, computation.wheel_profile_preprocessing,
            contact_configuration);
    auto runtime_personality =
        std::make_unique<wheel_rail_contact::WheelRailContactRuntimePersonality>(
            contact.solver ? contact.solver : eec_fastsim_solver, right_pose_constants,
            left_pose_constants, computation.profile_origin_mode);

    return std::make_unique<BoundWheelRailContact>(BoundWheelRailContact{
        .binding = {wheel_profile.identifier(), contact.rail_profile_identifier,
                    computation.contact_strategy_identifier},
        .contact_configuration = contact_configuration,
        .wheel_profile_preprocessing_configuration = computation.wheel_profile_preprocessing,
        .track_gauge_meters = cross_section.track_gauge_meters,
        .gauge_measuring_depth_meters = cross_section.gauge_measuring_depth_meters,
        .pose_rail_cant_radians = cross_section.pose_rail_cant_radians,
        .right_rail_gauge_datum = right_rail_gauge_datum,
        .left_rail_gauge_datum = left_rail_gauge_datum,
        .eec_fastsim_solver = std::move(eec_fastsim_solver),
        .runtime_personality = std::move(runtime_personality),
    });
}

}  // namespace internal
}  // namespace orvd::configuration
