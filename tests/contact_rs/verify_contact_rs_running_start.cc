// GZ18 starts to run on CONTACT-rs, on straight and level track, with a 0.5 mm grid or with
// the settings of a file given. The rail under every wheel is shifted until the wheel carries
// its target load in one patch, and every axle is set turning at the radius at which the rail
// does not turn its wheel declared last. The wheels of the first axle carry different loads:
// there the rail turns the other wheel. On the other axles, what it does to either wheel has
// no moment about the axle.

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "equilibrium/equilibrium_fixtures.h"
#include "orvd/contact_rs/contact_rs_solver.h"
#include "orvd/equilibrium/solve_running_start.h"

namespace {

using namespace orvd::test;

constexpr double kSpeed = 60.0 / 3.6;
constexpr double kLoadShift = 10500.0;  // N, from the left wheel of the first axle to its right

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2 && argc != 3) {
        std::printf("usage: verify_contact_rs_running_start <repository root> [settings]\n");
        return 2;
    }
    auto stated = LibraryVehicle(argv[1], "gz18");
    auto& first_axle = stated.blocks.front().wheel_pair_target_support_forces.front();
    first_axle.left_support_force_newtons -= kLoadShift;
    first_axle.right_support_force_newtons += kLoadShift;
    const auto settings = orvd::contact_rs::ReadContactRsSettings(
        argc == 3 ? std::filesystem::path(argv[2])
                  : std::filesystem::path(argv[1]) /
                        "apps/non_hertzian_contact_simulation/contact_rs_settings/grid_0.5mm.json");
    stated.contact->solver =
        orvd::contact_rs::MakeContactRsSolver(settings, *stated.contact, stated.track->cross_section);
    const auto start = orvd::equilibrium::SolveRunningStart(stated, kSpeed);

    const auto scene = cfg::AssembleMechanicalSystem(start);
    const auto& assembled = *scene.vehicle_system;
    const auto& system = assembled.system();
    const auto& model = assembled.model();
    const auto* plan = assembled.wheel_rail_contact_force_plan();
    auto& context = *scene.initial_context;
    const auto multibody = system.GetMultibodyComponentView(context, system.multibody_component());
    const auto count = static_cast<std::size_t>(plan->interface_count());
    std::vector<orvd::multibody_model::AppliedBodyWrench> wrenches(count);
    std::vector<orvd::forces::WheelRailContactInterfaceObservation> seen(count);
    plan->CalcAppliedForcesAndObservations(
        multibody.context(), *plan->CreateWorkspace(),
        context.wheel_rail_projection_station_hints_meters(),
        context.nominal_rail_offsets_meters(), wrenches, seen);

    std::map<std::string, cfg::WheelPairTargetSupportForces> stated_loads;
    for (const auto& pair : start.blocks.front().wheel_pair_target_support_forces)
        stated_loads[cfg::SolverObjectName(pair.station_reference_body_name)] = pair;
    for (std::size_t i = 0; i < count; ++i) {
        const auto& wheel = plan->interface_definition(static_cast<int>(i));
        const auto& pair = stated_loads.at(wheel.wheel_body_name);
        const double load = wheel.side == orvd::wheel_rail_contact::WheelSide::kLeft
                                ? pair.left_support_force_newtons
                                : pair.right_support_force_newtons;
        Expect(seen[i].contact_patch_count == 1, wheel.interface_name + " has one patch");
        // As closely as the rail is shifted for it.
        ExpectNear(seen[i].vertical_support_force_on_wheel_newtons, load, settings.tolerance * load,
                   "the load of " + wheel.interface_name);
        // The wrench is reduced about the wheelset's origin, which lies on the axle.
        const Eigen::Vector3d axle =
            model.CalcPoseInWorld(multibody.context(), wrenches[i].body).rotation().col(1);
        const double moment = wrenches[i].torque_about_point_newton_metres.dot(axle);
        // A longitudinal force of the size the solver's tolerance leaves undetermined.
        const double undetermined =
            10.0 * settings.tolerance * load * stated.contact->wheel.nominal_rolling_radius_meters;
        if (wheel.wheel_body_name ==
                cfg::SolverObjectName(first_axle.station_reference_body_name) &&
            wheel.side == orvd::wheel_rail_contact::WheelSide::kLeft) {
            Expect(std::abs(moment) > 10.0 * undetermined,
                   wheel.interface_name + " does not set the speed of its axle");
        } else {
            ExpectNear(moment, 0.0, undetermined,
                       "the moment about the axle on " + wheel.interface_name);
        }
        std::printf("%s: load %.3f N of %.3f N, moment about the axle %.3e N m\n",
                    wheel.interface_name.c_str(),
                    seen[i].vertical_support_force_on_wheel_newtons, load, moment);
    }
    if (failure_count == 0) std::printf("GZ18 on CONTACT-rs: all checks passed\n");
    return failure_count == 0 ? 0 : 1;
}
