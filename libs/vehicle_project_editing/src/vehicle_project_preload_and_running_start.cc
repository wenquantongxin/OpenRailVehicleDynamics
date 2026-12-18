#include <memory>
#include <stdexcept>
#include <utility>

#include "orvd/equilibrium/solution_not_found.h"
#include "orvd/equilibrium/solve_preload.h"
#include "orvd/equilibrium/solve_running_start.h"
#include "orvd/vehicle_project/assemble_vehicle_project.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_initial_state.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"

namespace orvd::vehicle_project_editing {
namespace {

constexpr char kWheelsWithoutSupport[] =
    "At least one calculated wheel support force does not meet the compression requirement. "
    "The project is unchanged. 本次求得的车轮支承力未全部满足受压要求。工程未修改。";
constexpr char kNoRunningStart[] =
    "No state was found in which the vehicle starts to run freely at this speed. The project is "
    "unchanged. 未能求得车辆以该车速自由行驶的起动状态。工程未修改。";

configuration::MechanicalAssemblyInput AssemblyInputOf(
    const vehicle_project::VehicleProject& project,
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity) {
    return vehicle_project::ResolveProjectAssemblyInput(
        {vehicle_project::ProjectModel(project),
         vehicle_project::ProjectRun(project, vehicle_project::RequireProjectGravity(project)),
         {}},
        std::move(irregularity));
}

}  // namespace

LargestRemainingAccelerations VehicleProjectEditingSession::SolvePreload() {
    auto edited = project_;
    LargestRemainingAccelerations largest;
    try {
        const auto [found, remaining_accelerations] =
            equilibrium::SolvePreload(AssemblyInputOf(edited, nullptr));
        const auto raise = [](auto& most, const std::string& body, double magnitude) {
            if (most.body_name.empty() || magnitude > most.magnitude) most = {body, magnitude};
        };
        for (const auto& [body, linear, angular] : remaining_accelerations) {
            raise(largest.of_mass_center_meters_per_second_squared, body, linear.norm());
            raise(largest.angular_radians_per_second_squared, body, angular.norm());
        }
        vehicle_project::RecordInitialValues(edited, found);
    } catch (const equilibrium::SolutionNotFound&) {
        throw std::runtime_error(kWheelsWithoutSupport);
    }
    AdoptEdit(std::move(edited));
    return largest;
}

void VehicleProjectEditingSession::SolveRunningStart(double speed_meters_per_second) {
    auto edited = project_;
    // The rail is met as a run meets it, irregularities included.
    auto irregularity = edited.track ? ResolveIrregularityField() : nullptr;
    try {
        vehicle_project::RecordInitialValues(
            edited, equilibrium::SolveRunningStart(AssemblyInputOf(edited, std::move(irregularity)),
                                                   speed_meters_per_second));
    } catch (const equilibrium::SolutionNotFound&) {
        throw std::runtime_error(kNoRunningStart);
    }
    AdoptEdit(std::move(edited));
}

}  // namespace orvd::vehicle_project_editing
