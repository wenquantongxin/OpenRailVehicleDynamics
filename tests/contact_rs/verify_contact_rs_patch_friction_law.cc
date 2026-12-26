// GZ18 on CONTACT-rs with a friction coefficient that falls with the sliding speed of each
// patch, on straight and level track with a 0.5 mm grid. The settings choose the law and the
// vehicle's contact settings give its numbers. The solvers compared stand in the same state on
// the same rails.
//
// A wheel that runs at the speed U without turning slides along the rail. CONTACT-rs then takes
// U / 2 for the reference speed of its patch and 2 for the length of its creepages, so the patch
// slides at U. There:
//   - with a limiting fraction of 1, the law gives the loads of constant friction to the last bit;
//   - with a limiting fraction of 1/4 and a decay of ln 2 / U, the coefficient is 5/8 of the
//     static one, and the loads are those of constant friction with that coefficient.
// The rolling radius of a wheel is found with the static coefficient: under the law of the
// vehicle's own numbers it is that of constant friction to the last bit.

#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <numbers>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "equilibrium/equilibrium_fixtures.h"
#include "orvd/contact_rs/contact_rs_solver.h"
#include "orvd/equilibrium/solve_running_start.h"

namespace {

using namespace orvd::test;
namespace contact_rs = orvd::contact_rs;
using orvd::wheel_rail_contact::FrictionLaw;

constexpr double kSpeed = 60.0 / 3.6;

// The vehicle on a solver of its own.
using Vehicle = cfg::AssembledMechanicalSystem;

Vehicle OnSolver(cfg::MechanicalAssemblyInput start, const contact_rs::ContactRsSettings& settings,
                 const FrictionLaw& friction) {
    start.contact->computation.friction = friction;
    start.contact->solver =
        contact_rs::MakeContactRsSolver(settings, *start.contact, start.track->cross_section);
    return cfg::AssembleMechanicalSystem(start);
}

// The rails that every solver is evaluated on.
struct Rails {
    std::vector<double> projection_station_hints_meters;
    std::vector<double> nominal_rail_offsets_meters;
};

struct Loads {
    std::vector<orvd::multibody_model::AppliedBodyWrench> wrenches;
    std::vector<orvd::forces::WheelRailContactInterfaceObservation> seen;
};

const orvd::multibody_model::MultibodyEvaluationContext& Put(Vehicle& vehicle,
                                                             const Eigen::VectorXd& state) {
    const auto& system = vehicle.vehicle_system->system();
    auto& context = *vehicle.initial_context;
    system.SetContinuousState(context, state);
    return system.GetMultibodyComponentView(context, system.multibody_component()).context();
}

Loads LoadsIn(Vehicle& vehicle, const Eigen::VectorXd& state, const Rails& rails) {
    const auto* plan = vehicle.vehicle_system->wheel_rail_contact_force_plan();
    const auto count = static_cast<std::size_t>(plan->interface_count());
    Loads loads{std::vector<orvd::multibody_model::AppliedBodyWrench>(count),
                std::vector<orvd::forces::WheelRailContactInterfaceObservation>(count)};
    plan->CalcAppliedForcesAndObservations(Put(vehicle, state), *plan->CreateWorkspace(),
                                           rails.projection_station_hints_meters,
                                           rails.nominal_rail_offsets_meters, loads.wrenches,
                                           loads.seen);
    return loads;
}

std::vector<double> RadiiIn(Vehicle& vehicle, const Eigen::VectorXd& state, const Rails& rails) {
    const auto* plan = vehicle.vehicle_system->wheel_rail_contact_force_plan();
    return plan->CalcEffectiveRollingRadii(Put(vehicle, state), *plan->CreateWorkspace(),
                                           rails.projection_station_hints_meters,
                                           rails.nominal_rail_offsets_meters);
}

bool SameBits(const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
    return std::memcmp(a.data(), b.data(), 3 * sizeof(double)) == 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::printf("usage: verify_contact_rs_patch_friction_law <repository root> <scratch>\n");
        return 2;
    }
    const std::filesystem::path root = argv[1];
    const std::filesystem::path scratch = argv[2];
    const auto constant_file =
        root / "apps/non_hertzian_contact_simulation/contact_rs_settings/grid_0.5mm.json";
    // The same settings with the law chosen, as a file states it.
    std::filesystem::create_directories(scratch);
    const auto law_file = scratch / "grid_0.5mm_patch_exponential.json";
    {
        std::ifstream input(constant_file);
        std::string text{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
        text.replace(text.rfind('}'), 1, ",\n  \"friction_law\": \"patch_exponential\"\n}");
        std::ofstream(law_file) << text;
    }
    const auto constant = contact_rs::ReadContactRsSettings(constant_file);
    const auto law = contact_rs::ReadContactRsSettings(law_file);
    Expect(constant.friction_law == contact_rs::ContactRsFrictionLaw::kConstant,
           "settings without a friction law have constant friction");
    Expect(law.friction_law == contact_rs::ContactRsFrictionLaw::kPatchExponential,
           "the settings choose the law");

    auto stated = LibraryVehicle(root, "gz18");
    const FrictionLaw own = stated.contact->computation.friction;
    const double radius = stated.contact->wheel.nominal_rolling_radius_meters;
    stated.contact->solver =
        contact_rs::MakeContactRsSolver(constant, *stated.contact, stated.track->cross_section);
    const auto start = orvd::equilibrium::SolveRunningStart(stated, kSpeed);

    Vehicle on_constant = OnSolver(start, constant, own);
    const auto& system = on_constant.vehicle_system->system();
    const auto& context = *on_constant.initial_context;
    Eigen::VectorXd rolling(system.continuous_state_size());
    system.CopyContinuousState(context, rolling);
    const auto hints = context.wheel_rail_projection_station_hints_meters();
    const auto offsets = context.nominal_rail_offsets_meters();
    const Rails rails{{hints.begin(), hints.end()}, {offsets.begin(), offsets.end()}};

    // Every body runs as it does and nothing turns.
    Eigen::VectorXd sliding = rolling;
    const auto velocities = system.generalized_velocities_state_range();
    for (const auto& block : on_constant.vehicle_system->model().coordinate_blocks())
        if (block.kind != orvd::multibody_model::MechanicalCoordinateKind::kFreeTranslation)
            sliding.segment(velocities.start() + block.velocities.start(), block.velocities.size())
                .setZero();

    const Loads of_constant = LoadsIn(on_constant, sliding, rails);
    const auto count = of_constant.seen.size();
    const auto name = [&](std::size_t i) {
        return std::string(on_constant.vehicle_system->wheel_rail_contact_force_plan()
                               ->interface_name(static_cast<int>(i)));
    };
    for (std::size_t i = 0; i < count; ++i) {
        Expect(of_constant.seen[i].contact_patch_count > 0, name(i) + " is on the rail");
        for (std::size_t slot = 0; slot < of_constant.seen[i].contact_patch_count; ++slot) {
            const auto& patch = of_constant.seen[i].patches[slot];
            ExpectNear(std::hypot(patch.longitudinal_creepage, patch.lateral_creepage), 2.0, 1e-9,
                       "the length of the creepages of the sliding " + name(i));
        }
    }

    {
        FrictionLaw friction = own;
        friction.limiting_fraction = 1.0;
        Vehicle on_law = OnSolver(start, law, friction);
        const Loads of_law = LoadsIn(on_law, sliding, rails);
        for (std::size_t i = 0; i < count; ++i) {
            const auto& with_law = of_law.wrenches[i];
            const auto& without = of_constant.wrenches[i];
            Expect(SameBits(with_law.force_newtons, without.force_newtons) &&
                       SameBits(with_law.torque_about_point_newton_metres,
                                without.torque_about_point_newton_metres),
                   "a limiting fraction of 1 gives " + name(i) + " the load of constant friction");
        }
    }

    {
        FrictionLaw friction = own;
        friction.limiting_fraction = 0.25;
        friction.decay_per_meter_per_second = std::numbers::ln2 / kSpeed;
        Vehicle on_law = OnSolver(start, law, friction);
        FrictionLaw lowered = own;
        lowered.static_coefficient *= 0.625;
        Vehicle on_lowered = OnSolver(start, constant, lowered);
        const Loads of_law = LoadsIn(on_law, sliding, rails);
        const Loads of_lowered = LoadsIn(on_lowered, sliding, rails);
        for (std::size_t i = 0; i < count; ++i) {
            const double scale = constant.tolerance * of_lowered.seen[i].normal_force_newtons;
            const double force =
                (of_law.wrenches[i].force_newtons - of_lowered.wrenches[i].force_newtons).norm();
            const double moment = (of_law.wrenches[i].torque_about_point_newton_metres -
                                   of_lowered.wrenches[i].torque_about_point_newton_metres)
                                      .norm();
            ExpectNear(force, 0.0, scale, "the force on " + name(i) + " at 5/8 of the coefficient");
            ExpectNear(moment, 0.0, scale * radius,
                       "the moment on " + name(i) + " at 5/8 of the coefficient");
            // What the force would miss by if the law were not in effect.
            const double without = (of_constant.wrenches[i].force_newtons -
                                    of_lowered.wrenches[i].force_newtons)
                                       .norm();
            Expect(without > scale, "the coefficient shows in the force on " + name(i));
            std::printf("%s: force %.3e N and moment %.3e N m from constant friction at 5/8, "
                        "%.3e N from that at the static coefficient\n",
                        name(i).c_str(), force, moment, without);
        }
    }

    {
        Vehicle on_law = OnSolver(start, law, own);
        const auto of_law = RadiiIn(on_law, rolling, rails);
        const auto of_constant_radii = RadiiIn(on_constant, rolling, rails);
        for (std::size_t i = 0; i < count; ++i) {
            Expect(std::bit_cast<std::uint64_t>(of_law[i]) ==
                       std::bit_cast<std::uint64_t>(of_constant_radii[i]),
                   "the rolling radius of " + name(i) + " is that of constant friction");
            std::printf("%s: rolling radius %.9f m\n", name(i).c_str(), of_law[i]);
        }
    }

    if (failure_count == 0)
        std::printf("GZ18 on CONTACT-rs with a patch friction law: all checks passed\n");
    return failure_count == 0 ? 0 : 1;
}
