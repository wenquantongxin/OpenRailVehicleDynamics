#pragma once

#include <cstddef>
#include <filesystem>
#include <memory>
#include <vector>

#include <Eigen/Core>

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
    // Grids whose operators the workspace of a wheel keeps: those it used
    // last, and one where this is zero.
    std::size_t grid_capacity{};
    // Converged normal solutions kept for all workspaces together: those used
    // last, and none where this is zero. One is used again where the normal
    // problem of a patch is the same to the last bit; the tangential problem is
    // solved anew. Like the grids kept, they spare work and change no result.
    std::size_t normal_solution_capacity{};
    // Whether the loads of a run are solved on the CUDA device, all wheels of
    // an evaluation together, by CONTACT-rs's methods for the device. Finite
    // differences taken in finite-difference workspaces, as CVODE's Jacobian
    // is, are then still solved on the host, by the methods of a solver
    // without the device.
    bool solves_loads_on_cuda{false};
};

// Reads the settings from a JSON object with a member of each name above and no
// other. `solves_loads_on_cuda` may be left out for false.
[[nodiscard]] ContactRsSettings ReadContactRsSettings(const std::filesystem::path& path);

// What the rail lays on the wheel over one loaded patch, on the grid the patch
// was solved on. The contact frame has its origin at the patch's point, x along
// the rail and z into the rail. Element (ix, iy) has index
// ix + longitudinal_count * iy, and its centre lies ix and iy steps from the
// first. Over an element the rail acts on the wheel with (longitudinal traction,
// lateral traction, -normal pressure) times the element's area.
struct ContactRsPatchField {
    // The axes of the contact frame in the track frame of the solve.
    Eigen::Matrix3d rotation_track_from_contact{Eigen::Matrix3d::Identity()};
    std::size_t longitudinal_count{};
    std::size_t lateral_count{};
    double first_longitudinal_meters{};
    double first_lateral_meters{};
    double longitudinal_step_meters{};
    double lateral_step_meters{};
    std::vector<double> normal_pressure_pascals;
    std::vector<double> longitudinal_traction_pascals;
    std::vector<double> lateral_traction_pascals;
    // 0 outside the contact, 1 in adhesion, 2 in slip.
    std::vector<unsigned char> state;
};

// The detail the solver keeps of a wheel's solution: the fields of its loaded
// patches, in their order.
struct ContactRsFields final : wheel_rail_contact::WheelContactDetail {
    std::vector<ContactRsPatchField> patches;
};

// The solver takes its wheels one by one, each in a workspace of its own; the
// workspaces share the normal solutions they find. A wheel turns at the radius
// at which the rail's moment about its axle vanishes while it rolls along the
// rail, and at the nominal rolling radius where it is clear of the rail.
//
// Told to solve its loads on the CUDA device, it takes all wheels at once in a
// workspace that has a device of its own, and one by one on the host in the
// workspaces for finite differences. The two solve by different numerical
// methods, and their loads need not agree to the last bit. A workspace with a
// device is used and destroyed by the thread that made it, with the same CUDA
// device and context current to that thread throughout.
//
// Observed in a replay, it tells of each patch its grid steps, peak pressure,
// regions of pressure, elements in contact and in slip, and spin creepage, and
// keeps a wheel's ContactRsFields where the detail is wanted.
//
// Evaluating throws std::runtime_error with CONTACT-rs's reason when a search
// or solve fails, an iteration stops at its limit short of the tolerance, or a
// wheel has more loaded patches than kMaxContactPatches. So does the radius
// when the rail's moment has no such zero, making a workspace when CONTACT-rs
// has no device to give, and this function when CONTACT-rs refuses the profiles
// or the settings.
[[nodiscard]] std::shared_ptr<const wheel_rail_contact::WheelRailContactSolver>
MakeContactRsSolver(const ContactRsSettings& settings,
                    const configuration::MechanicalContactSettings& contact,
                    const configuration::TrackCrossSection& cross_section);

}  // namespace orvd::contact_rs
