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

// How far a stated start was from meeting the constraints, and what the initial context holds
// instead. What is no rounding is refused, not corrected.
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

// The target loads of the wheel pairs, one record for each contact carrier and
// none besides, every load positive, each with the station of its carrier.
//
// Throws std::invalid_argument otherwise.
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

// What closing a start changes in the initial record of a joint, or in that of a body that moves
// freely for its place and for its orientation: by how much it moves, in metres or radians, and by
// how much its velocity changes, in these per second. Both are of the numbers the record states,
// in the frames it states them in. With its sign for one number, a length for several; of an
// orientation, the angle it turns by.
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

// Moves the start that the input states onto its constraints, however far that is. What is held
// stays as stated, but for rounding, and all others follow: in their positions first, then in
// their velocities, which are fitted from the numbers that are stated, at the closed positions
// (multibody_constraints::MultibodyConstraints::AssemblePositions and AssembleVelocities).
//
// Throws std::invalid_argument when the input has no constraints, when something held is no body
// that moves freely or no joint that moves, and, saying what is in the way, when no such start
// was found.
[[nodiscard]] ClosedStart CloseStartOnConstraints(MechanicalAssemblyInput input,
                                                  const HeldAtStart& held);

// The complete model in its initial state, ready to run. Contact carriers have
// to move forward, and every nominal force and wheel load has to be stated. The
// rail of every wheel-rail interface is shifted so that its wheel carries its
// target load.
[[nodiscard]] AssembledMechanicalSystem AssembleMechanicalSystem(
    const MechanicalAssemblyInput& input);

}  // namespace orvd::configuration
