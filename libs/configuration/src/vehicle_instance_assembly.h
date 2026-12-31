#pragma once

#include <functional>
#include <span>
#include <unordered_map>

#include "orvd/configuration/assemble_resolved_initial_context.h"
#include "orvd/configuration/mechanical_assembly_input.h"

namespace orvd::configuration::internal {

using SolverName = std::function<std::string(const std::string&)>;
void AppendVehicleMultibodyModel(const VehicleDefinition& vehicle, const SolverName& qualified,
                                 multibody_model::MultibodyModel& model);
void AppendVehicleForceElements(const VehicleDefinition& vehicle, const SolverName& qualified,
                                const multibody_model::MultibodyModel& model,
                                forces::VehicleForceElementCollection& elements,
                                std::span<const MechanicalAssemblyBlock> blocks = {});
using InitialBodyStations = std::unordered_map<std::string, double>;
InitialBodyStations IndexInitialBodyStations(const ResolvedStartupState& startup_state);

class VehicleInstanceAssembler {
  public:
    static std::unique_ptr<AssembledVehicleSystem> BuildMechanicalSystem(
        const MechanicalAssemblyInput& input, std::optional<track_geometry::TrackGeometry> line,
        const std::unordered_map<std::string, const FreeBodyStartupState*>& track_bodies);

    static ResolvedInitialContext AssembleInitialContext(const AssembledVehicleSystem& system,
                                                         const ResolvedStartupState& startup_state,
                                                         const track_geometry::TrackGeometry& line,
                                                         const InitialBodyStations& placements);
};

}  // namespace orvd::configuration::internal
