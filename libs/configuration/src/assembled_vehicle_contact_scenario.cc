#include "orvd/configuration/assembled_vehicle_contact_scenario.h"

#include <string>
#include <utility>
#include <vector>

#include "irw_closed_topology.h"
#include "orvd/configuration/load_vehicle_contact_record.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "resolved_startup_state_invariants.h"
#include "vehicle_definition_invariants.h"
#include "vehicle_instance_assembly.h"
#include "wheel_rail_contact_personality_assembly.h"

namespace orvd::configuration {

AssembledVehicleContactScenario::AssembledVehicleContactScenario(
    std::unique_ptr<AssembledVehicleSystem> vehicle_system,
    ResolvedInitialContext initial_context)
    : vehicle_system_(std::move(vehicle_system)),
      initial_context_(std::move(initial_context)) {}

AssembledVehicleContactScenario::~AssembledVehicleContactScenario() = default;

PreparedVehicleContact PrepareVehicleContact(const VehicleDefinition& vehicle,
                                             const ResolvedStartupState& startup_state,
                                             const VehicleContactRecord& record,
                                             const std::filesystem::path& data_root,
                                             const TrackCrossSection& cross_section) {
    internal::RequireVehicleMechanicalTrackStationLayoutInvariants(vehicle, "vehicle definition");
    internal::RequireResolvedStartupStateInvariants(startup_state, "resolved start-up state");
    auto topology = BuildVehicleContactTopology(vehicle, record.declaration);
    auto contact = internal::AssembleBoundWheelRailContact(
        data_root, startup_state.wheel_rail_binding,
        startup_state.rail_profile_reference_vertical_offset_meters, record, cross_section);
    return {std::move(topology), std::move(contact->runtime_personality)};
}

std::unique_ptr<AssembledVehicleContactScenario> AssembleVehicleContactScenario(
    const VehicleDefinition& vehicle, const ResolvedStartupState& startup_state,
    const VehicleContactRecord& record, track_geometry::TrackGeometry line,
    const std::filesystem::path& data_root, const TrackCrossSection& cross_section,
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity) {
    return internal::VehicleInstanceAssembler::AssembleContactScenario(
        vehicle, startup_state,
        PrepareVehicleContact(vehicle, startup_state, record, data_root, cross_section),
        std::move(line), std::move(irregularity));
}

std::unique_ptr<AssembledVehicleContactScenario> AssembleGz18ContactScenario(
    const VehicleDefinition& vehicle, const ResolvedStartupState& startup_state,
    track_geometry::TrackGeometry line, const std::filesystem::path& orvd_data_root,
    const TrackCrossSection& cross_section,
    std::unique_ptr<wheel_rail_contact::TrackIrregularityField> track_irregularity) {
    return AssembleVehicleContactScenario(
        vehicle, startup_state,
        LoadVehicleContactRecordFromJsonFile(
            orvd_data_root / internal::kGz18ContactRecordRelativePath),
        std::move(line), orvd_data_root, cross_section, std::move(track_irregularity));
}

std::unique_ptr<AssembledVehicleContactScenario> AssembleIrwContactScenario(
    const VehicleDefinition& vehicle, const ResolvedStartupState& startup_state,
    track_geometry::TrackGeometry line, const std::filesystem::path& orvd_data_root,
    const TrackCrossSection& cross_section,
    std::unique_ptr<wheel_rail_contact::TrackIrregularityField> track_irregularity) {
    PreparedVehicleContact prepared =
        PrepareVehicleContact(vehicle, startup_state,
                              LoadVehicleContactRecordFromJsonFile(
                                  orvd_data_root / internal::kIrwContactRecordRelativePath),
                              orvd_data_root, cross_section);
    prepared.topology.active_torque_couples = IrwActiveTorqueCouples();
    return internal::VehicleInstanceAssembler::AssembleContactScenario(
        vehicle, startup_state, std::move(prepared), std::move(line),
        std::move(track_irregularity));
}

std::vector<forces::IndependentWheelActiveTorqueCoupleDefinition> IrwActiveTorqueCouples() {
    std::vector<forces::IndependentWheelActiveTorqueCoupleDefinition> torques;
    // Control and actuation keep their established channel order and reaction
    // bodies. The contact declaration itself contains no control bindings.
    for (const internal::IrwClosedInterfaceTopology& interface : internal::kIrwClosedInterfaces) {
        torques.push_back({
            .channel_name = std::string(interface.interface_name),
            .axis_provider_body_name = std::string(interface.carrier_body_name),
            .wheel_body_name = std::string(interface.wheel_body_name),
            .reaction_frame_body_name = std::string(interface.reaction_frame_body_name),
        });
    }
    return torques;
}

}  // namespace orvd::configuration
