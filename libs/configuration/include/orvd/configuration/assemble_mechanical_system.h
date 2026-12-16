#pragma once

#include <memory>
#include <string>
#include <vector>

#include "orvd/configuration/assemble_resolved_initial_context.h"
#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/multibody_model/multibody_model.h"

namespace orvd::configuration {

// The initial context borrows its system. Only track-referenced bodies have station metadata.
struct AssembledMechanicalSystem {
    std::unique_ptr<AssembledVehicleSystem> vehicle_system;
    std::unique_ptr<system_assembly::SystemRuntimeContext> initial_context;
    std::vector<ResolvedBodyPlacement> body_placements;
    std::vector<ResolvedWheelPairPlacement> wheel_pair_placements;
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

// The address of the body or joint that the coordinates belong to. One of each may
// share a solver name.
[[nodiscard]] std::string CoordinateOwnerAddress(
    const MechanicalAssemblyInput& input, const multibody_model::MultibodyModel& model,
    const multibody_model::MechanicalCoordinateBlock& coordinates);

// Every translational spring-damper and every point-to-point hysteretic spring needs
// one nominal force, by its address, and nothing else may have one.
void RequireNominalForces(const MechanicalAssemblyInput& input);

// The complete model in its initial state, ready to run. Contact carriers have
// to move forward, and every nominal force and wheel load has to be stated.
[[nodiscard]] AssembledMechanicalSystem AssembleMechanicalSystem(
    const MechanicalAssemblyInput& input);

}  // namespace orvd::configuration
