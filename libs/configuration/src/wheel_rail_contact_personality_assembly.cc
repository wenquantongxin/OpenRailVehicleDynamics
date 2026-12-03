#include "wheel_rail_contact_personality_assembly.h"

#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "configuration_identifier_validation.h"
#include "orvd/configuration/load_profile_points.h"
#include "orvd/configuration/track_cross_section.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "record_validation_error.h"
#include "wheel_rail_pose_constants.h"

namespace orvd::configuration {

wheel_rail_contact::ProfilePoints ContactProfileReference::ReadFrom(
    const std::filesystem::path& data_root) const {
    if (data_root.empty())
        throw std::invalid_argument(
            "vehicle wheel-rail contact: the explicitly supplied ORVD data root is empty");
    try {
        return internal::WithRecordLocation(
            typeid(*this), {},
            [&] { return LoadProfilePointsFromJsonFile(data_root / profile_path); },
            "profile_path");
    } catch (const std::runtime_error& error) {
        throw internal::RecordValidationError<std::runtime_error>(typeid(*this), {}, error.what(),
                                                                  "profile_path");
    }
}

namespace internal {
namespace {

using wheel_rail_contact::ProfilePoints;
using wheel_rail_contact::ProfileRole;
using wheel_rail_contact::RailGaugeDatum;
using wheel_rail_contact::WheelRailContactModel;
using wheel_rail_contact::WheelRailPoseConstants;
using wheel_rail_contact::WheelSide;

[[noreturn]] void Reject(std::string_view vehicle, const std::string& detail) {
    throw std::invalid_argument(std::string(vehicle) +
                                " wheel-rail contact: " + detail);
}

}  // namespace

WheelRailPoseConstants MakePoseConstants(const RailGaugeDatum& rail_gauge_datum, WheelSide side,
                                         double rail_profile_reference_vertical_offset_meters,
                                         const VehicleWheelContactConfiguration& wheel) {
    return WheelRailPoseConstants{
        .rail_lateral_datum_meters = rail_gauge_datum.lateral_datum_meters,
        .rail_vertical_datum_meters = rail_profile_reference_vertical_offset_meters,
        .rail_roll_radians = rail_gauge_datum.roll_radians,
        .wheel_lateral_datum_meters = side == WheelSide::kRight
                                          ? wheel.wheel_lateral_datum_magnitude_meters
                                          : -wheel.wheel_lateral_datum_magnitude_meters,
        .nominal_rolling_radius_meters = wheel.nominal_rolling_radius_meters,
        .apply_pitch_correction = true,
    };
}

std::unique_ptr<BoundWheelRailContact> AssembleBoundWheelRailContact(
    const WheelProfileSource& wheel_profile_source, const StartupWheelRailBinding& startup_binding,
    double rail_profile_reference_vertical_offset_meters, const VehicleContactRecord& record,
    const TrackCrossSection& cross_section) {
    constexpr std::string_view vehicle = "vehicle";
    const auto& settings = record.computation;
    wheel_rail_contact::ContactGeometryConfiguration geometry(
        cross_section.geometry_rail_cant_radians);
    geometry.nominal_rolling_radius_meters = record.wheel.nominal_rolling_radius_meters;
    geometry.envelope_bin_width_meters = settings.geometry.envelope_bin_width_meters;
    geometry.outline_sample_count = settings.geometry.outline_sample_count;
    geometry.contact_gap_epsilon_meters = settings.geometry.contact_gap_epsilon_meters;
    geometry.island_merge_gap_tolerance_meters =
        settings.geometry.island_merge_gap_tolerance_meters;
    geometry.island_quadrature_stations = settings.geometry.island_quadrature_stations;
    const wheel_rail_contact::WheelRailContactConfiguration contact_configuration{
        .geometry = geometry,
        .normal =
            {
                .material = settings.material,
                .penetration_equivalence_factor = settings.normal.penetration_equivalence_factor,
                .reference_damping_newton_seconds_per_meter =
                    settings.normal.reference_damping_newton_seconds_per_meter,
                .reference_stiffness_newtons_per_meter =
                    settings.normal.reference_stiffness_newtons_per_meter,
                .damping_activation_penetration_meters =
                    settings.normal.damping_activation_penetration_meters,
            },
        .creepage = settings.creepage,
        .friction = settings.friction,
        .tangential =
            {
                .longitudinal_cells = settings.tangential.longitudinal_cells,
                .lateral_strips = settings.tangential.lateral_strips,
                .refinement_width = settings.tangential.refinement_width,
                .material = settings.material,
            },
        .material = settings.material,
        .creep_coefficients_outside_table = settings.creep_coefficients_outside_table,
    };
    WithRecordLocation(
        typeid(startup_binding), {},
        [&] {
            RequireMatchingLogicalIdentifier(
                startup_binding.wheel_profile_identifier, record.wheel.profile.profile_identifier,
                "vehicle wheel-rail contact: wheel profile identifier", "contact record");
        },
        "wheel_profile_identifier");
    cross_section.RequireDatumProfile(startup_binding.rail_profile_identifier);
    WithRecordLocation(
        typeid(startup_binding), {},
        [&] {
            RequireMatchingLogicalIdentifier(
                startup_binding.wheel_rail_contact_strategy_identifier,
                record.computation.contact_strategy_identifier,
                "vehicle wheel-rail contact: wheel-rail contact strategy identifier",
                "contact record");
        },
        "wheel_rail_contact_strategy_identifier");
    if (!std::isfinite(rail_profile_reference_vertical_offset_meters)) {
        Reject(vehicle, "the rail profile reference vertical offset is not finite");
    }

    const auto& rail_profile = cross_section.rail_profile;
    const auto& profile = record.wheel.profile;
    const auto* root = std::get_if<std::filesystem::path>(&wheel_profile_source);
    std::optional<ProfilePoints> file_points;
    const auto& wheel_profile =
        root ? file_points.emplace(profile.ReadFrom(*root))
             : std::get<std::reference_wrapper<const ProfilePoints>>(wheel_profile_source).get();
    if (wheel_profile.identifier() != profile.profile_identifier) {
        WithRecordLocation(
            typeid(profile), {},
            [&] {
                Reject(vehicle, "wheel profile asset declares profile_identifier '" +
                                    wheel_profile.identifier() + "', but its binding names '" +
                                    profile.profile_identifier + "'");
            },
            "profile_identifier");
    }
    if (wheel_profile.role() != ProfileRole::kWheel) {
        WithRecordLocation(
            typeid(profile), {},
            [&] { Reject(vehicle, "wheel profile asset declares the other profile role"); },
            "profile_path");
    }

    const RailGaugeDatum right_rail_gauge_datum = cross_section.LayRail(WheelSide::kRight).datum;
    const RailGaugeDatum left_rail_gauge_datum = cross_section.LayRail(WheelSide::kLeft).datum;
    const WheelRailPoseConstants right_pose_constants =
        MakePoseConstants(right_rail_gauge_datum, WheelSide::kRight,
                          rail_profile_reference_vertical_offset_meters, record.wheel);
    const WheelRailPoseConstants left_pose_constants =
        MakePoseConstants(left_rail_gauge_datum, WheelSide::kLeft,
                          rail_profile_reference_vertical_offset_meters, record.wheel);

    auto right_model = std::make_unique<WheelRailContactModel>(
        wheel_profile, rail_profile, WheelSide::kRight, settings.wheel_profile_preprocessing,
        contact_configuration);
    auto left_model = std::make_unique<WheelRailContactModel>(
        wheel_profile, rail_profile, WheelSide::kLeft, settings.wheel_profile_preprocessing,
        contact_configuration);
    auto runtime_personality =
        std::make_unique<wheel_rail_contact::WheelRailContactRuntimePersonality>(
            std::move(right_model), std::move(left_model), right_pose_constants,
            left_pose_constants, settings.profile_origin_mode);

    return std::make_unique<BoundWheelRailContact>(BoundWheelRailContact{
        .binding = startup_binding,
        .contact_configuration = contact_configuration,
        .wheel_profile_preprocessing_configuration = settings.wheel_profile_preprocessing,
        .track_gauge_meters = cross_section.track_gauge_meters,
        .gauge_measuring_depth_meters = cross_section.gauge_measuring_depth_meters,
        .pose_rail_cant_radians = cross_section.pose_rail_cant_radians,
        .right_rail_gauge_datum = right_rail_gauge_datum,
        .left_rail_gauge_datum = left_rail_gauge_datum,
        .runtime_personality = std::move(runtime_personality),
    });
}

}  // namespace internal
}  // namespace orvd::configuration
