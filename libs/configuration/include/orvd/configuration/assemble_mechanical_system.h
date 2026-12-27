#pragma once

#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "orvd/configuration/assemble_resolved_initial_context.h"
#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/multibody_model/multibody_model.h"

namespace orvd::configuration {

// Initial constraint errors and corrections. Only coordinates allowed to follow
// may change by more than rounding.
struct StartOnConstraints {
    multibody_constraints::StartCorrection positions;
    multibody_constraints::StartCorrection velocities;
};

// The initial context borrows its system. Only track-referenced bodies have station metadata.
struct AssembledMechanicalSystem {
    std::unique_ptr<AssembledVehicleSystem> vehicle_system;
    std::unique_ptr<system_assembly::SystemRuntimeContext> initial_context;
    std::vector<ResolvedBodyPlacement> body_placements;
    std::vector<ResolvedWheelPairPlacement> wheel_pair_placements;
    // Where the system has constraints.
    std::optional<StartOnConstraints> start_on_constraints;
};

// Checks the mechanical and contact declarations without placing bodies or loading contact assets.
[[nodiscard]] std::unique_ptr<AssembledVehicleSystem> AssembleMechanicalDeclaration(
    const MechanicalAssemblyInput& input);

// Assembles everything the input declares, its wheel-rail contact included, but
// places nothing. The contact needs the track, the contact settings and the
// stations of its carriers; rates, nominal forces and wheel loads are not read.
[[nodiscard]] std::unique_ptr<AssembledVehicleSystem> AssembleMechanicalModel(
    const MechanicalAssemblyInput& input);

// Places the specified initial coordinates in the world and appends track body stations.
// A draft can be placed before it supplies all the values needed for a runtime context.
[[nodiscard]] MechanicalInitialState PlaceMechanicalInitialState(
    const MechanicalAssemblyInput& input, const track_geometry::TrackGeometry* line,
    std::vector<ResolvedBodyPlacement>& body_placements);

// The way back from a state: writes the positions, velocities and internal forces
// that `context` holds into the initial records of the input it was assembled
// from. A body keeps the kind of coordinates it is placed in, and is sought along
// the track near its stated station. Nominal forces and wheel loads are no state
// and stay as they are.
void RecordInitialState(const AssembledVehicleSystem& assembled,
                        const system_assembly::SystemRuntimeContext& context,
                        const track_geometry::TrackGeometry* line, MechanicalAssemblyInput& input);

// The same for the velocities and internal forces alone. The positions stay as
// the records state them; a body on the track takes its velocities in the track
// frame at its stated station.
void RecordInitialMotion(const AssembledVehicleSystem& assembled,
                         const system_assembly::SystemRuntimeContext& context,
                         const track_geometry::TrackGeometry* line, MechanicalAssemblyInput& input);

// The address of the body or joint that the coordinates belong to. One of each may
// share a solver name.
[[nodiscard]] std::string CoordinateOwnerAddress(
    const MechanicalAssemblyInput& input, const multibody_model::MultibodyModel& model,
    const multibody_model::MechanicalCoordinateBlock& coordinates);

// Every translational spring-damper and every point-to-point hysteretic spring needs
// one nominal force, by its address, and nothing else may have one.
void RequireNominalForces(const MechanicalAssemblyInput& input);

// The target loads of the wheel pairs, each with the station of its carrier.
//
// Throws std::invalid_argument unless every contact carrier has one positive pair and nothing
// else has one, and std::out_of_range for a carrier that is not placed on the track.
[[nodiscard]] std::vector<ResolvedWheelPairPlacement> ResolveWheelPairPlacements(
    const MechanicalAssemblyInput& input);

// Shifts the rail of every wheel-rail interface so that, in the state of
// `context`, it carries the target load of its wheel: the left or right load of
// the wheel pair whose station reference body is the interface's carrier body.
// A system without wheel-rail contact is left as it is.
//
// Throws std::invalid_argument when an interface has no target, and
// std::runtime_error when a target cannot be carried (see
// WheelRailContactForcePlan::CalcNominalRailOffsets).
void CalibrateNominalRailOffsets(const AssembledVehicleSystem& assembled,
                                 system_assembly::SystemRuntimeContext& context,
                                 std::span<const ResolvedWheelPairPlacement> wheel_pairs);

// The bodies that move freely and the joints, by address, that stay as stated while a start is
// closed on the constraints.
struct HeldAtStart {
    std::vector<std::string> free_bodies;
    std::vector<std::string> joints;
};

// Changes in the recorded positions and velocities, in their stated frames, in metres
// or radians and these per second. Scalar changes are signed. Vectors, including
// roll, pitch and yaw at a ball joint, use the norm of the difference. A free body's
// orientation uses the angle between rotations.
struct StartChange {
    std::string address;
    multibody_model::MechanicalCoordinateKind coordinates;
    double position_change{};
    double velocity_change{};
};

struct ClosedStart {
    // The input with the start that was found in its initial records.
    MechanicalAssemblyInput input;
    // How far the stated start was from the constraints.
    StartOnConstraints stated;
    // For every initial record of a free body or a joint, in the order of the input.
    std::vector<StartChange> changes;
};

// Seeks a closed start from the one that the input states. What is held changes only within
// rounding. All others may move farther, and the start found need not be the nearest. The
// velocities are then fitted, from the stated numbers, at the closed positions.
//
// Throws std::invalid_argument for missing constraints, invalid held bodies or joints,
// or an incompatible start, and std::runtime_error if the mass factorization or
// constraint response fails.
[[nodiscard]] ClosedStart CloseStartOnConstraints(MechanicalAssemblyInput input,
                                                  const HeldAtStart& held);

// The complete model in its initial state, ready to run. Contact carriers have
// to move forward, and every nominal force and wheel load has to be stated. The
// rail of every wheel-rail interface is shifted so that its wheel carries its
// target load.
[[nodiscard]] AssembledMechanicalSystem AssembleMechanicalSystem(
    const MechanicalAssemblyInput& input);

}  // namespace orvd::configuration
