#include "orvd/equilibrium/solve_preload.h"

#include <Eigen/Cholesky>
#include <Eigen/QR>
#include <array>
#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>
#include <utility>

#include "orvd/multibody_constraints/multibody_constraints.h"
#include "vehicle_at_rest.h"
#include "wheels.h"

namespace orvd::equilibrium {
namespace {

using configuration::MechanicalAssemblyBlock;
using configuration::MechanicalAssemblyInput;
using configuration::SolverObjectName;
using configuration::VehicleDefinition;
using Eigen::Vector3d;
using Eigen::VectorXd;
using multibody_model::MultibodyModel;
using system_assembly::SystemInstance;
using system_assembly::SystemRuntimeContext;

// Ignore a unit load whose generalized force, including the response of any
// constraints, has a norm below this in metre and radian coordinates.
constexpr double kNegligibleEffect = 1e-10;

// Relative to the largest pivot after mass weighting. Loads can have dependent
// effects even when applied to different bodies joined by constraints.
constexpr double kNegligiblePivot = 1e-10;

void VisitDefinitions(const MechanicalAssemblyInput& input, auto visit) {
    for (const auto& block : input.blocks) visit(block.mechanics);
    visit(input.connections);
}

// Every element has one: RequireNominalForces.
template <typename Force>
Force& NominalForceOf(const std::string& element_name, MechanicalAssemblyInput& input,
                      std::vector<Force> MechanicalAssemblyBlock::* records) {
    for (auto& block : input.blocks)
        for (auto& force : block.*records)
            if (force.element_name == element_name) return force;
    std::unreachable();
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

// Along what an element is stiff in and the input does not mark as kept.
std::vector<UnknownComponent> CollectUnknownComponents(MechanicalAssemblyInput& input,
                                                       const SystemInstance& system,
                                                       SystemRuntimeContext& context) {
    std::vector<UnknownComponent> unknowns;
    VisitDefinitions(input, [&](const VehicleDefinition& mechanics) {
        for (const auto& element : mechanics.force_elements.translational_spring_dampers) {
            auto& stated = NominalForceOf(element.name, input,
                                          &MechanicalAssemblyBlock::translational_spring_dampers);
            auto& force = stated.force_on_reference_end_in_reference_frame_newtons;
            const auto index =
                system.GetTranslationalSpringDamperIndexByName(SolverObjectName(element.name));
            for (int axis = 0; axis < 3; ++axis)
                if (element.parameters.stiffness_newtons_per_meter[axis] != 0.0 &&
                    !stated.components_kept_by_preload[axis])
                    unknowns.push_back({&force[axis], [&system, &context, &force, index] {
                                            system.SetNominalForce(context, index, force);
                                        }});
        }
        for (const auto& element : mechanics.force_elements.point_to_point_hysteretic_springs) {
            auto& stated =
                NominalForceOf(element.name, input,
                               &MechanicalAssemblyBlock::point_to_point_hysteretic_springs);
            auto& force = stated.axial_force_newtons;
            const auto index =
                system.GetPointToPointHystereticSpringIndexByName(SolverObjectName(element.name));
            if (element.parameters.stiffness_newtons_per_meter != 0.0 && !stated.kept_by_preload)
                unknowns.push_back({&force, [&system, &context, &force, index] {
                                        system.SetNominalForce(context, index, force);
                                    }});
        }
    });
    return unknowns;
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

// At rest the acceleration bias vanishes, so the constraint response is linear
// in the load. For each unit load d, start with M^-1 d and keep M times the
// resulting constrained acceleration, in the same coordinates as the residual.
void IncludeConstraintResponse(const multibody_constraints::MultibodyConstraints& constraints,
                               const system_assembly::MultibodyComponentView& multibody,
                               const Eigen::MatrixXd& mass_matrix,
                               const Eigen::LLT<Eigen::MatrixXd>& mass, Eigen::MatrixXd& applied) {
    for (Eigen::Index column = 0; column < applied.cols(); ++column) {
        VectorXd acceleration = mass.solve(applied.col(column));
        constraints.ApplyConstraintForces(multibody.context(), *multibody.constraint_workspace(),
                                          acceleration);
        applied.col(column).noalias() = mass_matrix * acceleration;
    }
}

// Of a system at rest, whose points accelerate with their Jacobians alone.
std::vector<RemainingAcceleration> CalcBodyAccelerations(
    const MechanicalAssemblyInput& input, const MultibodyModel& model,
    const multibody_model::MultibodyEvaluationContext& context,
    const VectorXd& generalized_accelerations) {
    std::vector<RemainingAcceleration> accelerations;
    const auto columns = generalized_accelerations.size();
    Eigen::MatrixXd angular(3, columns), linear(3, columns);
    VisitDefinitions(input, [&](const auto& mechanics) {
        for (const auto& body : mechanics.rigid_bodies) {
            model.CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
                context, model.GetRigidBodyByName(SolverObjectName(body.name)),
                body.center_of_mass_in_body_frame_meters, &angular, &linear);
            accelerations.push_back({body.name, linear * generalized_accelerations,
                                     angular * generalized_accelerations});
        }
    });
    return accelerations;
}

}  // namespace

PreloadSolution SolvePreload(MechanicalAssemblyInput input) {
    if (internal::HasTyres(input))
        throw std::invalid_argument("the preload is not calculated for a vehicle on tyres");
    configuration::RequireNominalForces(input);
    // The declaration carries no contact force.
    const auto assembled = configuration::AssembleMechanicalDeclaration(input);
    const auto& model = assembled->model();
    const auto& system = assembled->system();

    std::optional<track_geometry::TrackGeometry> line;
    if (input.track) line.emplace(configuration::BuildTrackGeometry(input.track->geometry));
    const auto* track = line ? &*line : nullptr;
    std::vector<configuration::ResolvedBodyPlacement> placements;
    const auto context = configuration::PlaceMechanicalInitialState(input, track, placements)
                             .MakeRuntimeContextAtRest(*assembled);
    const auto multibody =
        system.GetMultibodyComponentView(*context, system.multibody_component());
    const auto* constraints = system.constraints();
    if (constraints)
        constraints->AssemblePositions({}, multibody.context(), *multibody.constraint_workspace());

    const auto components = CollectUnknownComponents(input, system, *context);
    for (const auto& component : components) component.Set(0.0);
    const auto supports = internal::CollectWheelSupports(input, track);

    const VectorXd at_rest = VectorXd::Zero(model.num_generalized_velocities());
    const auto balance = [&] {
        return assembled->compiled_plan().CalcGeneralizedForceBalance(*context, at_rest);
    };
    const auto start = balance();
    const double weight = internal::TotalWeight(input);

    const auto component_count = static_cast<Eigen::Index>(components.size());
    const auto unknown_count = component_count + static_cast<Eigen::Index>(supports.size());

    // What a unit of each unknown applies. At rest a force law is affine in the
    // nominal force, so an increment of any size gives it without truncation.
    Eigen::MatrixXd applied(at_rest.size(), unknown_count);
    for (Eigen::Index column = 0; column < component_count; ++column) {
        const auto& component = components[static_cast<std::size_t>(column)];
        component.Set(weight);
        applied.col(column) = (balance().vehicle - start.vehicle) / weight;
        component.Set(0.0);
    }
    for (std::size_t i = 0; i < supports.size(); ++i)
        applied.col(component_count + static_cast<Eigen::Index>(i)) =
            CalcUnitSupport(supports[i], model, multibody.context());

    Eigen::MatrixXd mass_matrix(at_rest.size(), at_rest.size());
    model.CalcGeneralizedMassMatrix(multibody.context(), mass_matrix);
    const Eigen::LLT<Eigen::MatrixXd> mass(mass_matrix);
    if (mass.info() != Eigen::Success)
        throw std::invalid_argument("the mass matrix of the system is not positive definite");
    if (constraints)
        IncludeConstraintResponse(*constraints, multibody, mass_matrix, mass, applied);

    // With M = L L^T, r^T M^-1 r is the square of L^-1 r.
    VectorXd unknowns = VectorXd::Zero(unknown_count);
    if (unknown_count > 0) {
        Eigen::MatrixXd weighted = mass.matrixL().solve(applied);
        for (Eigen::Index column = 0; column < unknown_count; ++column)
            if (applied.col(column).norm() < kNegligibleEffect) weighted.col(column).setZero();
        Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> decomposition;
        decomposition.setThreshold(kNegligiblePivot);
        decomposition.compute(weighted);
        unknowns = decomposition.solve(mass.matrixL().solve(start.Residual()));
    }

    for (Eigen::Index column = 0; column < component_count; ++column)
        components[static_cast<std::size_t>(column)].Set(unknowns[column]);

    internal::RecordWheelLoads({unknowns.data() + component_count, supports.size()}, weight, input);

    // The balance includes the springs and the response to them. Only the wheel
    // supports and their constraint response remain to be applied.
    const auto support_count = static_cast<Eigen::Index>(supports.size());
    const VectorXd missing = balance().Residual() - applied.rightCols(support_count) *
                                                        unknowns.tail(support_count);
    auto accelerations =
        CalcBodyAccelerations(input, model, multibody.context(), -mass.solve(missing));
    return {std::move(input), std::move(accelerations)};
}

}  // namespace orvd::equilibrium
