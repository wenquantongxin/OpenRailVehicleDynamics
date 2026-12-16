#include "orvd/equilibrium/solve_preload.h"

#include <Eigen/QR>
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>

#include "vehicle_at_rest.h"
#include "wheels.h"

namespace orvd::equilibrium {
namespace {

using configuration::MechanicalAssemblyInput;
using configuration::SolverObjectName;
using Eigen::Vector3d;
using Eigen::VectorXd;
using multibody_model::MultibodyModel;

// The imbalances worth reporting, of the total weight and with moments taken
// over 1 m.
constexpr double kBalanceTolerance = 1e-9;

// A unit force acts on a coordinate with its direction cosine or its lever arm
// in metres. Effects this small are rounding.
constexpr double kNegligibleEffect = 1e-10;

struct NominalForce {
    const configuration::VehicleTranslationalSpringDamperDefinition* element;
    system_assembly::TranslationalSpringDamperIndex index;
    bool kept;
    Vector3d on_reference_end_in_reference_frame;
};

std::vector<NominalForce> CollectNominalForces(const MechanicalAssemblyInput& input,
                                               const system_assembly::SystemInstance& system,
                                               std::span<const std::string> kept_elements) {
    std::vector<NominalForce> forces;
    const auto append = [&](const configuration::VehicleDefinition& mechanics) {
        for (const auto& element : mechanics.translational_spring_dampers) {
            const auto name = SolverObjectName(element.name);
            forces.push_back({&element, system.GetTranslationalSpringDamperIndexByName(name), false,
                              Vector3d::Zero()});
        }
    };
    for (const auto& block : input.blocks) append(block.mechanics);
    append(input.connections);

    for (const std::string& name : kept_elements) {
        const auto force = std::ranges::find(
            forces, name, [](const NominalForce& candidate) { return candidate.element->name; });
        if (force == forces.end())
            throw std::invalid_argument("kept element '" + name +
                                        "' is not a translational spring-damper");
        const configuration::TranslationalSpringDamperNominalForce* stated = nullptr;
        for (const auto& block : input.blocks)
            for (const auto& record : block.translational_spring_dampers)
                if (record.element_name == name) stated = &record;
        if (!stated)
            throw std::invalid_argument("kept element '" + name + "' has no stated nominal force");
        force->kept = true;
        force->on_reference_end_in_reference_frame =
            stated->force_on_reference_end_in_reference_frame_newtons;
    }
    return forces;
}

VectorXd CalcUnitSupport(const internal::WheelSupport& support, const MultibodyModel& model,
                         const multibody_model::MultibodyEvaluationContext& context) {
    const std::array unit_support{multibody_model::AppliedBodyWrench{
        model.GetRigidBodyByName(SolverObjectName(support.body_name)), support.point_in_body,
        model.world_frame(), Vector3d::Zero(), support.up_in_world}};
    VectorXd generalized_force(model.num_generalized_velocities());
    model.CalcBodyWrenchAppliedGeneralizedForces(context, unit_support, generalized_force);
    return generalized_force;
}

std::vector<GeneralizedForceImbalance> ListImbalances(const MechanicalAssemblyInput& input,
                                                      const MultibodyModel& model,
                                                      const VectorXd& residual, double tolerance) {
    std::vector<GeneralizedForceImbalance> imbalances;
    for (const auto& block : model.coordinate_blocks())
        for (int component = 0; component < block.velocities.size(); ++component) {
            const double missing = residual[block.velocities.start() + component];
            if (std::abs(missing) > tolerance)
                imbalances.push_back(
                    {configuration::CoordinateOwnerAddress(input, model, block), block.kind,
                     component, missing});
        }
    return imbalances;
}

}  // namespace

PreloadSolution SolvePreload(const MechanicalAssemblyInput& input,
                             std::span<const std::string> kept_elements) {
    internal::RequireNoTyres(input);
    // The declaration carries no contact force.
    const auto assembled = configuration::AssembleMechanicalDeclaration(input);
    const auto& model = assembled->model();
    const auto& system = assembled->system();

    std::optional<track_geometry::TrackGeometry> line;
    if (input.track) line.emplace(configuration::BuildTrackGeometry(input.track->geometry));
    const auto* track = line ? &*line : nullptr;
    std::vector<configuration::ResolvedBodyPlacement> placements;
    auto placed = configuration::PlaceMechanicalInitialState(input, track, placements);
    placed.translational_spring_dampers.clear();
    const auto context = placed.MakeRuntimeContextAtRest(*assembled);

    auto nominal_forces = CollectNominalForces(input, system, kept_elements);
    for (const NominalForce& force : nominal_forces)
        if (force.kept)
            system.SetNominalForce(*context, force.index,
                                   force.on_reference_end_in_reference_frame);
    const auto supports = internal::CollectWheelSupports(input, track);

    const VectorXd at_rest = VectorXd::Zero(model.num_generalized_velocities());
    const auto balance = [&] {
        return assembled->compiled_plan().CalcGeneralizedForceBalance(*context, at_rest);
    };
    const auto start = balance();
    const double weight = internal::TotalWeight(input);

    std::vector<std::pair<NominalForce*, int>> unknown_components;
    for (NominalForce& force : nominal_forces)
        for (int axis = 0; axis < 3; ++axis)
            if (!force.kept && force.element->stiffness_newtons_per_meter[axis] != 0.0)
                unknown_components.emplace_back(&force, axis);
    const auto component_count = static_cast<Eigen::Index>(unknown_components.size());
    const auto unknown_count = component_count + static_cast<Eigen::Index>(supports.size());

    // What a unit of each unknown applies. The force law is affine in the
    // nominal force, so an increment of any size gives it without truncation.
    Eigen::MatrixXd applied(at_rest.size(), unknown_count);
    for (Eigen::Index column = 0; column < component_count; ++column) {
        const auto [force, axis] = unknown_components[static_cast<std::size_t>(column)];
        system.SetNominalForce(*context, force->index, weight * Vector3d::Unit(axis));
        applied.col(column) = (balance().vehicle - start.vehicle) / weight;
        system.SetNominalForce(*context, force->index, Vector3d::Zero());
    }
    const auto multibody =
        system.GetMultibodyComponentView(*context, system.multibody_component());
    for (std::size_t i = 0; i < supports.size(); ++i)
        applied.col(component_count + static_cast<Eigen::Index>(i)) =
            CalcUnitSupport(supports[i], model, multibody.context());

    PreloadSolution solution;
    solution.unknown_count = static_cast<int>(unknown_count);
    VectorXd unknowns = VectorXd::Zero(unknown_count);
    const double largest_effect =
        applied.size() == 0 ? 0.0 : applied.colwise().norm().maxCoeff();
    if (largest_effect > kNegligibleEffect) {
        Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> decomposition;
        // The threshold is taken relative to the largest pivot.
        decomposition.setThreshold(kNegligibleEffect * std::max(1.0, 1.0 / largest_effect));
        decomposition.compute(applied);
        solution.rank = static_cast<int>(decomposition.rank());
        unknowns = decomposition.solve(start.Residual());
    }

    for (Eigen::Index column = 0; column < component_count; ++column) {
        const auto [force, axis] = unknown_components[static_cast<std::size_t>(column)];
        force->on_reference_end_in_reference_frame[axis] = unknowns[column];
    }
    for (const NominalForce& force : nominal_forces) {
        system.SetNominalForce(*context, force.index, force.on_reference_end_in_reference_frame);
        solution.nominal_forces.push_back(
            {force.element->name, force.on_reference_end_in_reference_frame});
    }

    const std::vector<double> loads(unknowns.begin() + component_count, unknowns.end());
    auto loaded = input;
    internal::RecordWheelLoads(loads, loaded);
    for (const auto& block : loaded.blocks)
        solution.support_forces.insert(solution.support_forces.end(),
                                       block.wheel_pair_target_support_forces.begin(),
                                       block.wheel_pair_target_support_forces.end());

    // The imbalance of the solution as it is recorded.
    const auto support_count = static_cast<Eigen::Index>(supports.size());
    const VectorXd residual = balance().Residual() - applied.rightCols(support_count) *
                                                         unknowns.tail(support_count);
    solution.imbalances = ListImbalances(input, model, residual, kBalanceTolerance * weight);
    if (solution.imbalances.empty()) internal::RequireLoadedWheels(loads, weight, input);
    return solution;
}

}  // namespace orvd::equilibrium
