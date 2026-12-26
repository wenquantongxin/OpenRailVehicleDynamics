#pragma once

#include <cstddef>
#include <cstdint>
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
// It takes the profiles, the wheel radius, the material and the friction from
// the vehicle's contact settings and the track's cross-section, as the default
// solver does. The grid and the iteration limits are its own. Its friction
// coefficient is the static one or, by its settings, falls with the sliding
// speed of each patch. Its normal force has no damping.

namespace orvd::contact_rs {

// How the friction coefficient of a patch is taken.
enum class ContactRsFrictionLaw {
    // The static coefficient of the vehicle's contact settings.
    kConstant,
    // mu0 * ((1 - A) * exp(-B * w) + A) for each solved patch. Of the vehicle's
    // contact settings, mu0 is the static coefficient, A the limiting fraction
    // and B the decay. w is the patch's reference speed times the length of its
    // longitudinal and lateral creepages, as CONTACT-rs finds them. The spin
    // creepage does not enter. The minimum reference speed in the vehicle's
    // friction settings is not applied. CONTACT-rs raises mu0, and then mu, to
    // 1e-6 where they are less.
    kPatchExponential,
};

// Which of a run's solves leave their inputs in a file of CONTACT-rs's solve
// records, to be solved again by CONTACT-rs alone.
enum class ContactRsRecordedCalls {
    kNone,
    // Every solve call while the run advances, with the work it took.
    kAdvance,
    // The wheels whose fields a replay keeps, as inputs only.
    kFieldSamples,
};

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
    ContactRsFrictionLaw friction_law{ContactRsFrictionLaw::kConstant};
    ContactRsRecordedCalls recorded_calls{ContactRsRecordedCalls::kNone};
};

// Reads the settings from a JSON object with a member of each name above and no
// other. `solves_loads_on_cuda` may be left out for false, `friction_law`,
// which is "constant" or "patch_exponential", for "constant", and
// `recorded_calls`, which is "none", "advance" or "field_samples", for "none".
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

// The detail the solver keeps of a wheel's solution: the wheel as the solver
// took it, and the fields of its loaded patches, in their order.
struct ContactRsFields final : wheel_rail_contact::WheelContactDetail {
    wheel_rail_contact::WheelSide side{wheel_rail_contact::WheelSide::kRight};
    wheel_rail_contact::WheelRailContactInput input;
    std::vector<ContactRsPatchField> patches;
};

// A file of CONTACT-rs's solve records for a run: what the model is made from,
// and entries that CONTACT-rs solves again without the vehicle. The format and
// the program that replays it are CONTACT-rs's.
class ContactRsRecord {
  public:
    virtual ~ContactRsRecord() = default;

    // From here to Finish, the solver made with this record appends each of
    // its solve calls with the work it took: as "loads", or as "differences"
    // where the call is in a finite-difference workspace. The wheels of a call
    // are those the solver is given. Finding a rolling radius is no such call.
    virtual void Start() = 0;

    // Appends the wheel of a detail that a solver of the same model kept, as
    // an entry of inputs only named fields:<sample index>:<interface ordinal>.
    virtual void AppendInputs(std::uint64_t sample_index, std::size_t interface_ordinal,
                              const wheel_rail_contact::WheelContactDetail& detail) = 0;

    // Writes what is left and closes the file. Nothing is appended after it.
    virtual void Finish() = 0;
};

// Starts the file with what MakeContactRsSolver makes its model from, given
// the same arguments. Throws std::runtime_error with CONTACT-rs's reason when
// the file cannot be made, as the members above do when it cannot be written.
[[nodiscard]] std::shared_ptr<ContactRsRecord> MakeContactRsRecord(
    const std::filesystem::path& file, const ContactRsSettings& settings,
    const configuration::MechanicalContactSettings& contact,
    const configuration::TrackCrossSection& cross_section);

// The solver takes its wheels one by one, each in a workspace of its own; the
// workspaces share the normal solutions they find. A wheel turns at the radius
// at which the rail's moment about its axle vanishes while it rolls along the
// rail with the static friction coefficient, and at the nominal rolling radius
// where it is clear of the rail. The friction law of the run does not enter:
// under one that falls with the sliding speed, the rail's moment about the axle
// of a wheel that turns at this radius need not vanish.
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
//
// Given a record, which MakeContactRsRecord made from the same arguments, the
// solver appends its solve calls to it as the record tells.
[[nodiscard]] std::shared_ptr<const wheel_rail_contact::WheelRailContactSolver>
MakeContactRsSolver(const ContactRsSettings& settings,
                    const configuration::MechanicalContactSettings& contact,
                    const configuration::TrackCrossSection& cross_section,
                    std::shared_ptr<ContactRsRecord> record = nullptr);

}  // namespace orvd::contact_rs
