#pragma once

#include <functional>
#include <span>
#include <unordered_map>

#include "orvd/configuration/assembled_vehicle_contact_scenario.h"
#include "orvd/configuration/mechanical_assembly_input.h"

namespace orvd::configuration::internal {

using SolverName = std::function<std::string(const std::string&)>;
inline SolverName VehicleInstanceNames(std::string_view instance_name) {
    return [instance_name](const std::string& name) {
        return QualifyVehicleName(instance_name, name);
    };
}

void AppendVehicleMultibodyModel(const VehicleDefinition& vehicle, const SolverName& qualified,
                                 multibody_model::MultibodyModel& model);
void AppendVehicleForceElements(const VehicleDefinition& vehicle, const SolverName& qualified,
                                const multibody_model::MultibodyModel& model,
                                forces::VehicleForceElementCollection& elements);
void AppendPointToPointLinearSpringDampers(
    std::span<const PointToPointLinearSpringDamperDefinition> definitions,
    const SolverName& qualified, const multibody_model::MultibodyModel& model,
    forces::VehicleForceElementCollection& elements);
void AppendPointToPointHystereticSprings(
    std::span<const PointToPointHystereticSpringDefinition> definitions,
    const SolverName& qualified, const multibody_model::MultibodyModel& model,
    forces::VehicleForceElementCollection& elements);
void AppendContactTopology(const VehicleContactTopology& source, const SolverName& solver_name,
                           const std::function<double(const std::string&)>& initial_station,
                           VehicleContactTopology& dest);
std::vector<VehicleInstanceBinding> CaptureVehicleInstanceBindings(
    const VehicleDefinition& vehicle, const ConsistDefinition& consist);
using InitialBodyStations = std::unordered_map<std::string, double>;
InitialBodyStations IndexInitialBodyStations(const ResolvedStartupState& startup_state);

class VehicleInstanceAssembler {
  public:
    static std::unique_ptr<AssembledVehicleSystem> BuildMechanicalSystem(
        const MechanicalAssemblyInput& input, std::optional<track_geometry::TrackGeometry> line,
        const std::filesystem::path& data_root,
        const std::unordered_map<std::string, const FreeBodyStartupState*>& track_bodies);

    static ResolvedInitialContext AssembleInitialContext(const AssembledVehicleSystem& system,
                                                         const ResolvedStartupState& startup_state,
                                                         const track_geometry::TrackGeometry& line,
                                                         const InitialBodyStations& placements);
    static std::unique_ptr<AssembledVehicleContactScenario> AssembleContactScenario(
        const VehicleDefinition& vehicle, const ResolvedStartupState& startup_state,
        const ConsistDefinition& consist, PreparedVehicleContact contact,
        track_geometry::TrackGeometry line,
        std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity);
};

}  // namespace orvd::configuration::internal
