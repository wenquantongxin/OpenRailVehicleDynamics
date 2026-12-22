#pragma once

#include <cstddef>
#include <filesystem>
#include <memory>

#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/configuration/track_cross_section.h"
#include "orvd/wheel_rail_contact/wheel_rail_contact_solver.h"

// CONTACT-rs as a wheel-rail contact solver: Kalker's CONTACT in Rust, called
// through its C interface.
//
// It takes the profiles, the wheel radius, the material and the static friction
// coefficient from the vehicle's contact settings and the track's cross-section,
// as the default solver does. The grid and the iteration limits are its own.
// Its friction coefficient is constant, and its normal force has no damping.

namespace orvd::contact_rs {

// What CONTACT-rs needs beyond the vehicle and the track.
struct ContactRsSettings {
    // Steps of a patch's grid along the rail and across it.
    double longitudinal_step_meters{};
    double lateral_step_meters{};
    // Relative tolerance of the normal and tangential iterations.
    double tolerance{};
    // Iterations of one NormCG or SteadyGS run, and outer iterations of the
    // tangential problem.
    std::size_t inner_iteration_limit{};
    std::size_t outer_iteration_limit{};
    // Elements of one patch's grid from which CONTACT doubles its steps. In
    // effect from 100 on.
    std::size_t element_limit{};
};

// Reads the settings from a JSON object with a member of each name above and no other.
[[nodiscard]] ContactRsSettings ReadContactRsSettings(const std::filesystem::path& path);

// The solver takes its wheels one by one. A wheel turns at the radius at which
// the rail's moment about its axle vanishes while it rolls along the rail, and
// at the nominal rolling radius where it is clear of the rail.
//
// Evaluating throws std::runtime_error with CONTACT-rs's reason when a search
// or solve fails, an iteration stops at its limit short of the tolerance, or a
// wheel has more loaded patches than kMaxContactPatches. So does the radius
// when the rail's moment has no such zero, and so does this function when
// CONTACT-rs refuses the profiles or the settings.
[[nodiscard]] std::shared_ptr<const wheel_rail_contact::WheelRailContactSolver>
MakeContactRsSolver(const ContactRsSettings& settings,
                    const configuration::MechanicalContactSettings& contact,
                    const configuration::TrackCrossSection& cross_section);

}  // namespace orvd::contact_rs
