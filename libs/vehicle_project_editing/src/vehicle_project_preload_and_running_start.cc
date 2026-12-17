#include <stdexcept>
#include <utility>

#include "orvd/equilibrium/solution_not_found.h"
#include "orvd/equilibrium/solve_preload.h"
#include "orvd/equilibrium/solve_straight_running_start.h"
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
    "No starting state satisfying the conditions for straight-track running was found. The "
    "project is unchanged. 未能求得满足条件的直线运行起动状态。工程未修改。";

// The solvers leave out track irregularities.
configuration::MechanicalAssemblyInput AssemblyInputOf(
    const vehicle_project::VehicleProject& project) {
    return vehicle_project::ResolveProjectAssemblyInput(
        {vehicle_project::ProjectModel(project),
         vehicle_project::ProjectRun(project, vehicle_project::RequireProjectGravity(project)),
         {}},
        {});
}

}  // namespace

LargestRemainingAccelerations VehicleProjectEditingSession::SolvePreload() {
    auto edited = project_;
    LargestRemainingAccelerations largest;
    try {
        const auto solution = equilibrium::SolvePreload(AssemblyInputOf(edited));
        const auto raise = [](auto& most, const std::string& body, double magnitude) {
            if (most.body_name.empty() || magnitude > most.magnitude) most = {body, magnitude};
        };
        for (const auto& [body, linear, angular] : solution.remaining_accelerations) {
            raise(largest.of_mass_center_meters_per_second_squared, body, linear.norm());
            raise(largest.angular_radians_per_second_squared, body, angular.norm());
        }
        vehicle_project::RecordPreload(edited, solution.nominal_forces, solution.axial_nominal_forces,
                                       solution.support_forces);
    } catch (const equilibrium::SolutionNotFound&) {
        throw std::runtime_error(kWheelsWithoutSupport);
    }
    AdoptEdit(std::move(edited));
    return largest;
}

void VehicleProjectEditingSession::SolveStraightRunningStart(double speed_meters_per_second) {
    auto edited = project_;
    vehicle_project::SetRailOffsetIfPresent(edited, 0.0);
    try {
        vehicle_project::RecordRunningStart(
            edited, equilibrium::SolveStraightRunningStart(AssemblyInputOf(edited),
                                                           speed_meters_per_second));
    } catch (const equilibrium::SolutionNotFound&) {
        throw std::runtime_error(kNoRunningStart);
    }
    AdoptEdit(std::move(edited));
}

}  // namespace orvd::vehicle_project_editing
