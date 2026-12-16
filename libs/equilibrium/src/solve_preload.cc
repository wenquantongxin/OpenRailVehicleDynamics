#include "orvd/equilibrium/solve_preload.h"

#include <Eigen/QR>
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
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

using TranslationalForce = configuration::TranslationalSpringDamperNominalForce;
using AxialForce = configuration::PointToPointHystereticSpringNominalForce;

// What a stated record keeps, with zero for its components to be found.
std::optional<TranslationalForce> KeptPart(TranslationalForce stated) {
    const auto& kept = stated.components_kept_by_preload;
    if (std::ranges::none_of(kept, std::identity{})) return std::nullopt;
    for (int axis = 0; axis < 3; ++axis)
        if (!kept[axis]) stated.force_on_reference_end_in_reference_frame_newtons[axis] = 0.0;
    return stated;
}

std::optional<AxialForce> KeptPart(const AxialForce& stated) {
    return stated.kept_by_preload ? std::optional(stated) : std::nullopt;
}

void VisitDefinitions(const MechanicalAssemblyInput& input, auto visit) {
    for (const auto& block : input.blocks) visit(block.mechanics);
    visit(input.connections);
}

// One record for every element of a family, with what the input keeps.
template <typename Force>
std::vector<Force> CollectKeptForces(
    const MechanicalAssemblyInput& input, auto elements,
    std::vector<Force> configuration::MechanicalAssemblyBlock::* records,
    const std::string& description) {
    std::vector<Force> forces;
    VisitDefinitions(input, [&](const auto& mechanics) {
        for (const auto& element : mechanics.*elements) forces.push_back({element.name});
    });
    for (const auto& block : input.blocks)
        for (const auto& stated : block.*records) {
            auto kept = KeptPart(stated);
            if (!kept) continue;
            const auto force = std::ranges::find(forces, stated.element_name, &Force::element_name);
            if (force == forces.end())
                throw std::invalid_argument("kept element '" + stated.element_name + "' is not a " +
                                            description);
            *force = std::move(*kept);
        }
    return forces;
}

// One component of a nominal force to be found.
struct UnknownComponent {
    double* value;
    std::function<void()> write_force_to_context;

    void Set(double newtons) const {
        *value = newtons;
        write_force_to_context();
    }
};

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

PreloadSolution SolvePreload(const MechanicalAssemblyInput& input) {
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
    placed.point_to_point_hysteretic_springs.clear();
    const auto context = placed.MakeRuntimeContextAtRest(*assembled);

    using configuration::MechanicalAssemblyBlock;
    using configuration::VehicleDefinition;
    PreloadSolution solution;
    solution.nominal_forces = CollectKeptForces(
        input, &VehicleDefinition::translational_spring_dampers,
        &MechanicalAssemblyBlock::translational_spring_dampers, "translational spring-damper");
    solution.axial_nominal_forces = CollectKeptForces(
        input, &VehicleDefinition::point_to_point_hysteretic_springs,
        &MechanicalAssemblyBlock::point_to_point_hysteretic_springs,
        "point-to-point hysteretic spring");

    std::vector<UnknownComponent> unknown_components;
    auto translational = solution.nominal_forces.begin();
    auto axial = solution.axial_nominal_forces.begin();
    VisitDefinitions(input, [&](const VehicleDefinition& mechanics) {
        for (const auto& element : mechanics.translational_spring_dampers) {
            auto* const force = &*translational++;
            const auto index =
                system.GetTranslationalSpringDamperIndexByName(SolverObjectName(element.name));
            const auto write = [&, force, index] {
                system.SetNominalForce(*context, index,
                                       force->force_on_reference_end_in_reference_frame_newtons);
            };
            write();
            for (int axis = 0; axis < 3; ++axis)
                if (!force->components_kept_by_preload[axis] &&
                    element.stiffness_newtons_per_meter[axis] != 0.0)
                    unknown_components.push_back(
                        {&force->force_on_reference_end_in_reference_frame_newtons[axis], write});
        }
        for (const auto& element : mechanics.point_to_point_hysteretic_springs) {
            auto* const force = &*axial++;
            const auto index =
                system.GetPointToPointHystereticSpringIndexByName(SolverObjectName(element.name));
            const auto write = [&, force, index] {
                system.SetNominalForce(*context, index, force->axial_force_newtons);
            };
            write();
            if (!force->kept_by_preload && element.stiffness_newtons_per_meter != 0.0)
                unknown_components.push_back({&force->axial_force_newtons, write});
        }
    });
    const auto supports = internal::CollectWheelSupports(input, track);

    const VectorXd at_rest = VectorXd::Zero(model.num_generalized_velocities());
    const auto balance = [&] {
        return assembled->compiled_plan().CalcGeneralizedForceBalance(*context, at_rest);
    };
    const auto start = balance();
    const double weight = internal::TotalWeight(input);

    const auto component_count = static_cast<Eigen::Index>(unknown_components.size());
    const auto unknown_count = component_count + static_cast<Eigen::Index>(supports.size());

    // What a unit of each unknown applies. At rest a force law is affine in the
    // nominal force, so an increment of any size gives it without truncation.
    Eigen::MatrixXd applied(at_rest.size(), unknown_count);
    for (Eigen::Index column = 0; column < component_count; ++column) {
        const auto& component = unknown_components[static_cast<std::size_t>(column)];
        component.Set(weight);
        applied.col(column) = (balance().vehicle - start.vehicle) / weight;
        component.Set(0.0);
    }
    const auto multibody =
        system.GetMultibodyComponentView(*context, system.multibody_component());
    for (std::size_t i = 0; i < supports.size(); ++i)
        applied.col(component_count + static_cast<Eigen::Index>(i)) =
            CalcUnitSupport(supports[i], model, multibody.context());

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

    for (Eigen::Index column = 0; column < component_count; ++column)
        unknown_components[static_cast<std::size_t>(column)].Set(unknowns[column]);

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
