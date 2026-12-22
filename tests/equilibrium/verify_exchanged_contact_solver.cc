// A vehicle on a contact solver from outside. A spring under every wheel of GZ18 stands in
// for a contact theory and takes its wheels one by one or all at once: the start and the run
// both go through it, the moment of a patch reaches the wheel body with its power kept, and
// both ways of taking the wheels give the same forces to the last bit.

#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "equilibrium/equilibrium_fixtures.h"
#include "orvd/equilibrium/solve_running_start.h"
#include "orvd/wheel_rail_contact/wheel_rail_contact_solver.h"

namespace {

using namespace orvd::test;
namespace contact = orvd::wheel_rail_contact;

constexpr double kSpeed = 60.0 / 3.6;
constexpr double kRollingRadius = 0.5;
constexpr double kStiffness = 1e8;  // N for every metre of raise lost
constexpr double kReach = 1e-3;     // the raise at which the wheel leaves the rail
constexpr double kDrag = 2e3;       // N s/m against the wheel's sliding at the point
constexpr double kTwist = 30.0;     // N m s/rad against the wheel's turning

// One patch at the rail datum.
class SpringSolver final : public contact::WheelRailContactSolver {
  public:
    explicit SpringSolver(bool takes_all_wheels_at_once)
        : takes_all_wheels_at_once_(takes_all_wheels_at_once) {}

    bool TakesAllWheelsAtOnce() const override { return takes_all_wheels_at_once_; }
    std::unique_ptr<Workspace> CreateWorkspace() const override {
        return std::make_unique<Workspace>();
    }

    void Evaluate(std::span<const contact::WheelContactTask> wheels, Workspace&) const override {
        const std::scoped_lock lock(mutex_);
        ++calls;
        powers.clear();
        for (const auto& task : wheels) {
            const auto& wheel = task.input->wheel;
            const double support =
                kStiffness * (kReach - task.input->pose.vertical_raise_meters);
            *task.load = {};
            powers.push_back(0.0);
            if (!(support > 0.0)) continue;
            auto& patch = task.load->patches[0];
            patch.point_meters = task.input->rail_frame.origin_track_meters;
            const Vector3d sliding =
                wheel.origin_velocity_track_meters_per_second +
                wheel.angular_velocity_track_radians_per_second.cross(patch.point_meters -
                                                                      wheel.origin_track_meters);
            patch.rail_on_wheel.force_newtons = {-kDrag * sliding.x(), -kDrag * sliding.y(),
                                                 -support};
            patch.rail_on_wheel.moment_newton_meters =
                -kTwist * wheel.angular_velocity_track_radians_per_second;
            patch.normal_force_newtons = support;
            task.load->patch_count = 1;
            powers.back() = patch.rail_on_wheel.force_newtons.dot(sliding) +
                            patch.rail_on_wheel.moment_newton_meters.dot(
                                wheel.angular_velocity_track_radians_per_second);
        }
    }

    double CalcEffectiveRollingRadius(contact::WheelSide, const contact::WheelRailContactInput&,
                                      Workspace&) const override {
        ++radii;
        return kRollingRadius;
    }

    // How often it was asked, and the power its loads of the last call put into their wheels.
    mutable int calls{0};
    mutable int radii{0};
    mutable std::vector<double> powers;

  private:
    bool takes_all_wheels_at_once_;
    mutable std::mutex mutex_;
};

struct ContactForces {
    std::vector<orvd::multibody_model::AppliedBodyWrench> wrenches;
    std::vector<orvd::forces::WheelRailContactInterfaceObservation> wheels;
};

bool Same(const Vector3d& a, const Vector3d& b) { return (a.array() == b.array()).all(); }

bool Same(const ContactForces& a, const ContactForces& b) {
    for (std::size_t i = 0; i < a.wrenches.size(); ++i) {
        const auto& patch = a.wheels[i].patches[0];
        const auto& other = b.wheels[i].patches[0];
        if (!(Same(a.wrenches[i].force_newtons, b.wrenches[i].force_newtons) &&
              Same(a.wrenches[i].torque_about_point_newton_metres,
                   b.wrenches[i].torque_about_point_newton_metres) &&
              a.wheels[i].contact_patch_count == b.wheels[i].contact_patch_count &&
              Same(patch.contact_point_in_carrier_track_frame_meters,
                   other.contact_point_in_carrier_track_frame_meters) &&
              Same(patch.force_on_wheel_in_carrier_track_frame_newtons,
                   other.force_on_wheel_in_carrier_track_frame_newtons) &&
              patch.normal_force_newtons == other.normal_force_newtons))
            return false;
    }
    return true;
}

// The contact forces of GZ18 on the spring solver: as it starts to run, and after its second
// wheelset alone has been pushed.
std::array<ContactForces, 2> RunOnSprings(const std::filesystem::path& root, bool all_at_once) {
    const std::string name = all_at_once ? "all wheels at once" : "wheel by wheel";
    const auto solver = std::make_shared<SpringSolver>(all_at_once);
    auto stated = LibraryVehicle(root, "gz18");
    stated.contact->solver = solver;

    const auto start = orvd::equilibrium::SolveRunningStart(stated, kSpeed);
    Expect(solver->calls > 0 && solver->radii > 0,
           name + ": the start asks the solver for loads and radii");
    for (const auto& carrier : stated.blocks.front().contact->carriers)
        ExpectNear(
            std::abs(OnTrack(start, carrier.body_name)
                         .body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second
                         .y()),
            kSpeed / kRollingRadius, 1e-9, name + ": " + carrier.body_name + " turns at the radius");

    const int calls_of_the_start = solver->calls;
    const auto scene = cfg::AssembleMechanicalSystem(start);
    const auto& assembled = *scene.vehicle_system;
    const auto& system = assembled.system();
    const auto& model = assembled.model();
    const auto* plan = assembled.wheel_rail_contact_force_plan();
    auto& context = *scene.initial_context;
    Expect(solver->calls > calls_of_the_start, name + ": the run asks the solver");
    ExpectWheelLoads(assembled, context, start, name);

    const auto count = static_cast<std::size_t>(plan->interface_count());
    const auto workspace = plan->CreateWorkspace();
    const auto observe = [&] {
        ContactForces seen{std::vector<orvd::multibody_model::AppliedBodyWrench>(count),
                           std::vector<orvd::forces::WheelRailContactInterfaceObservation>(count)};
        plan->CalcAppliedForcesAndObservations(
            system.GetMultibodyComponentView(context, system.multibody_component()).context(),
            *workspace, context.wheel_rail_projection_station_hints_meters(),
            context.nominal_rail_offsets_meters(), seen.wrenches, seen.wheels);
        return seen;
    };
    std::array<ContactForces, 2> seen;
    int calls_before = solver->calls;
    seen[0] = observe();
    if (all_at_once) {
        const bool one_call =
            solver->calls == calls_before + 1 && solver->powers.size() == count;
        Expect(one_call, name + ": one call takes every wheel");
        // In plan order.
        const auto multibody = system.GetMultibodyComponentView(context, system.multibody_component());
        for (std::size_t i = 0; one_call && i < count; ++i) {
            const auto& wrench = seen[0].wrenches[i];
            const auto velocity = model.CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(
                multibody.context(), wrench.body);
            ExpectNear(
                wrench.force_newtons.dot(
                    velocity.translational_velocity_at_frame_origin_meters_per_second()) +
                    wrench.torque_about_point_newton_metres.dot(
                        velocity.angular_velocity_radians_per_second()),
                solver->powers[i], 1e-6,
                name + ": the power of the load on " +
                    std::string(plan->interface_name(static_cast<int>(i))));
        }
    }

    Eigen::VectorXd state(system.continuous_state_size());
    system.CopyContinuousState(context, state);
    const auto second_wheelset = model.GetRigidBodyByName(plan->carrier_definition(1).body_name);
    state[system.generalized_velocities_state_range().start() +
          model.GetFreeBodyVelocityRange(second_wheelset).start()] += 0.01;
    system.SetContinuousState(context, state);
    calls_before = solver->calls;
    seen[1] = observe();
    if (all_at_once)
        Expect(solver->calls == calls_before + 1 && solver->powers.size() == 2,
               name + ": one call takes only the two wheels that moved");

    // Observed in the context itself, the contact is solved once: the forces that the joint
    // reactions need in the same state are found there.
    std::vector<orvd::forces::WheelRailContactInterfaceObservation> wheels(count);
    calls_before = solver->calls;
    system.CalcWheelRailContactObservations(context, wheels);
    const int calls_of_the_observation = solver->calls;
    (void)assembled.compiled_plan().CalcJointReactions(context);
    Expect(calls_of_the_observation > calls_before && solver->calls == calls_of_the_observation,
           name + ": the joint reactions after an observation in the context ask the solver nothing");
    return seen;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::printf("usage: verify_exchanged_contact_solver <repository root>\n");
        return 2;
    }
    const std::filesystem::path root(argv[1]);
    const auto wheel_by_wheel = RunOnSprings(root, false);
    const auto all_at_once = RunOnSprings(root, true);
    Expect(Same(wheel_by_wheel[0], all_at_once[0]),
           "wheel by wheel and all at once give the same forces at the start");
    Expect(Same(wheel_by_wheel[1], all_at_once[1]),
           "and the same after the second wheelset has been pushed");
    Expect(!Same(wheel_by_wheel[0], wheel_by_wheel[1]), "the push changes the forces");
    if (failure_count == 0) std::printf("the exchanged contact solver: all checks passed\n");
    return failure_count == 0 ? 0 : 1;
}
