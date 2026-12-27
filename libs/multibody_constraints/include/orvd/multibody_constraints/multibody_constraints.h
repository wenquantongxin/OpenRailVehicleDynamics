#pragma once

#include <Eigen/Dense>
#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "orvd/multibody_constraints/constraint.h"
#include "orvd/multibody_constraints/constraint_failure.h"
#include "orvd/multibody_model/multibody_model.h"

namespace orvd::multibody_constraints {

class MultibodyConstraints;
namespace internal {
struct BodyMotion;
}

// The constraint equations g(q) = 0 at one state, one row each, and storage for solving them that
// is reused from one state to the next. It also keeps how the equations stood where the motion
// started. Every thread needs its own.
//
// The equations are those looked at last. Closing a state looks at others as well: to read them at
// a given state, call CalcEquations there.
class ConstraintWorkspace final {
  public:
    explicit ConstraintWorkspace(const MultibodyConstraints& constraints);

    // Same motion, separate workspaces. Shares only the geometry established at the start.
    void ShareStartFrom(const ConstraintWorkspace& source) { start_ = source.start_; }

    // g, in metres, or in radians to first order.
    [[nodiscard]] const Eigen::VectorXd& position_errors() const { return position_errors_; }
    // J, with dg/dt = J v.
    [[nodiscard]] const Eigen::MatrixXd& velocity_jacobian() const { return velocity_jacobian_; }
    // Jdot v.
    [[nodiscard]] const Eigen::VectorXd& acceleration_biases() const {
        return acceleration_biases_;
    }
    // Force in newtons or torque in newton metres. Couplings use their normalized equation.
    // Multipliers belong to the last state at which constraint forces were applied. Closing
    // a state overwrites them.
    [[nodiscard]] const Eigen::VectorXd& multipliers() const { return multipliers_; }

  private:
    friend class MultibodyConstraints;

    // What later positions are compared with to tell how close they are to a singular one, where
    // equations stop being independent. Geometry alone decides, whatever the masses are.
    struct IndependenceAtStart {
        // One over the fastest motion an equation can hold.
        Eigen::VectorXd equation_scales;
        // Of S, where v^T S v adds up the squared speeds of all bodies, one radian counted as a
        // metre.
        Eigen::LLT<Eigen::MatrixXd> squared_speeds;
        int count{};
        double weakest{};  // Of the independent combinations.
        Eigen::MatrixXd constant_directions;  // A system of coordinate couplings alone.
        [[nodiscard]] double EquationScale(Eigen::MatrixXd motion) const;
    };

    Eigen::VectorXd position_errors_, acceleration_biases_, multipliers_;
    Eigen::MatrixXd velocity_jacobian_;
    Eigen::VectorXd rounding_errors_;   // Of the position errors, larger far from the world origin.
    Eigen::VectorXd largest_row_sizes_;  // Jacobian row sizes in the most responsive direction.

    Eigen::VectorXd zero_velocity_derivatives_, equation_rates_, velocity_change_, positions_;
    std::vector<Eigen::Vector3d> lines_at_step_end_;
    Eigen::MatrixXd body_angular_accelerations_, body_origin_accelerations_;  // 3 x bodies
    // 6 x velocities, a spin above the velocity of a point: of one end, and of the second end
    // relative to the first.
    Eigen::Matrix<double, 6, Eigen::Dynamic> end_jacobian_, relative_jacobian_;
    // M = L L^T in the trees that the constraints touch, with L in place of its lower part, and
    // L^-1 J^T for their velocities.
    Eigen::MatrixXd mass_matrix_, weighted_jacobian_;
    Eigen::VectorXd weighted_change_;
    Eigen::HouseholderQR<Eigen::MatrixXd> orthogonal_;   // Of the weighted Jacobian.
    Eigen::RowVectorXd weighted_sizes_, reflection_products_;
    std::shared_ptr<const IndependenceAtStart> start_;
    bool reduced() const { return start_ && start_->count < velocity_jacobian_.rows(); }
    Eigen::JacobiSVD<Eigen::MatrixXd> directions_;
    Eigen::MatrixXd combinations_;  // S K, from independent to stated multipliers.
    Eigen::VectorXd independent_multipliers_;
};

// At the closed position queried. The row norms in the discarded space are independent of its
// choice of basis. Adding any combination of the columns of idle_multipliers to the workspace
// multipliers changes no generalized load. A coupling uses its normalized equation here too.
struct EquationIndependence {
    int independent_count;
    Eigen::VectorXd idle_shares;
    Eigen::MatrixXd idle_multipliers;
};

// What the first frame's body does to the second's, about the origin of the second frame: the
// convention of multibody_model::JointReaction.
struct ConstraintReaction {
    std::string constraint_name;
    Eigen::Vector3d force_in_world_newtons;
    Eigen::Vector3d torque_in_world_newton_metres;
};

// One term's contribution along its joint axis. A joint may appear in several couplings.
struct CouplingLoad {
    std::string constraint_name;
    std::variant<multibody_model::AppliedRevoluteJointTorque,
                 multibody_model::AppliedPrismaticJointForce> load;
};

// How a stated start missed the constraints and what was changed: the equation furthest from being
// met and the coordinate changed most, in metres or radians, or in these per second.
struct StartCorrection {
    std::string equation_name;
    double error_before{};
    std::string coordinate_name;
    double change{};
};

// A body moving freely or a joint, whose velocities belong together.
using CoordinateOwner =
    std::variant<multibody_model::RigidBodyHandle, multibody_model::JointHandle>;

// Constraints between the bodies of a finalized model, whose coordinates stay as they are. The
// forces that uphold the constraints enter the motion as
//
//     vdot = vdot_free + M^-1 J^T lambda,    J vdot + Jdot v = 0,
//
// where vdot_free comes from all other loads. Positions and velocities are brought back to where
// the constraints allow them by the change that takes the least kinetic energy. An equation can
// repeat what the joints ensure or what other equations hold only if every declaration involved
// allows it. Establish the start before using such constraints in a motion or for its loads.
class MultibodyConstraints final {
  public:
    // The model has to outlive this. Throws std::invalid_argument when nothing in the model moves
    // or, naming the constraint, when its frames belong to one body, it holds nothing or its
    // distance is not finite and positive, or a coupling has invalid terms or constant.
    MultibodyConstraints(const multibody_model::MultibodyModel& model,
                         std::vector<Constraint> constraints);

    [[nodiscard]] const multibody_model::MultibodyModel& model() const { return *model_; }
    [[nodiscard]] int equation_count() const { return static_cast<int>(equation_names_.size()); }
    [[nodiscard]] bool allows_redundancy() const { return has_permission_; }
    // Of the kinematic trees that some constraint touches, or of all where none can move.
    // Constraint forces change no others.
    [[nodiscard]] int touched_velocity_count() const { return touched_velocity_count_; }

    // --- Assembling a start ---

    // Closes the stated positions. The followers go as far as it takes, in steps of a tenth of a
    // metre or radian at most and four hundred of them. Where a mechanism closes in more than one
    // way they mostly reach the one nearest to the stated positions, but that is not ensured: what
    // they changed has to be looked at. The others stay as stated, but for what rounding leaves
    // open, which is closed without asking: no equation is then open by more than 1e-4 and none
    // of the others changes by more than 1e-4, in metres or radians. Anything wider is a mistake,
    // or a decision that is not taken here. Each change takes the least kinetic energy. The turning
    // of a body that moves freely counts by its angle whatever its axis, as its spin does in
    // AssembleVelocities: both are stated about other axes than the model's, and what is rounding
    // must not depend on them.
    //
    // Throws StartOffConstraints, whose message names what is open, and a change of the others
    // that would close it or that no closed position was found; and std::invalid_argument naming
    // the equations that say no more than others and the joints do, at the stated position or at
    // the closed one as RequireIndependentEquations finds them. The positions in `context` are
    // then of no use.
    StartCorrection AssemblePositions(std::span<const CoordinateOwner> followers,
                                      multibody_model::MultibodyEvaluationContext& context,
                                      ConstraintWorkspace& workspace) const;

    // Fits the stated velocities to the constraints at closed positions. The followers take up all
    // they can, short of running a million times as fast as the others. These stay as stated, but
    // for rounding: up to 1e-3 metres or radians per second. Each change takes the least kinetic
    // energy.
    //
    // Throws StartOffConstraints, naming the equations and the velocity that would have to change,
    // when the velocities that do not follow contradict one another.
    StartCorrection AssembleVelocities(std::span<const CoordinateOwner> followers,
                                       multibody_model::MultibodyEvaluationContext& context,
                                       ConstraintWorkspace& workspace) const;

    // Establish the number of independent equations and the geometry against which to measure
    // later positions. Probes nearby closed positions when some equations repeat others, leaving
    // the stated position and velocity intact. Throws std::invalid_argument for repetitions without
    // permission, ambiguous counts and singular starts. AssemblePositions does this on success.
    void RequireIndependentEquations(multibody_model::MultibodyEvaluationContext& context,
                                     ConstraintWorkspace& workspace) const;

    [[nodiscard]] EquationIndependence ExamineIndependence(
        const multibody_model::MultibodyEvaluationContext& context,
        ConstraintWorkspace& workspace) const;

    // --- Moving on ---

    // Fills in the errors, the Jacobian and the biases at the state in `context`. A distance
    // constraint whose two origins coincide throws ConstraintFailure here and StartOffConstraints
    // when assembling the stated positions.
    void CalcEquations(const multibody_model::MultibodyEvaluationContext& context,
                       ConstraintWorkspace& workspace) const;

    // Adds to the generalized velocity derivatives, which come from all other loads, what the
    // constraint forces change, and leaves the multipliers in the workspace. The state may be a
    // trial state that is not quite closed.
    //
    // With repetitions this uses the combinations strongest in the starting geometry and gives
    // the least norm of the multipliers divided by their equation scales. At a trial state the
    // acceleration need only meet those combinations. Throws ConstraintFailure if they cannot
    // be distinguished from the discarded ones.
    void ApplyConstraintForces(
        const multibody_model::MultibodyEvaluationContext& context, ConstraintWorkspace& workspace,
        Eigen::Ref<Eigen::VectorXd> generalized_velocity_derivatives) const;

    // Brings a state that was reached from closed positions, as in one step of an integrator, back
    // to one that the constraints allow: ClosePositions, then CloseVelocities.
    //
    // Throws ConstraintFailure also when the way from there ends next to a singular position, a
    // thousand times closer than the motion started, or may have passed one. There the mechanism
    // can go on in more than one way, and chance would decide which it takes. A shorter way shows
    // whether it only came close and turned.
    void CloseStateReachedFrom(const Eigen::Ref<const Eigen::VectorXd>& closed_positions,
                               multibody_model::MultibodyEvaluationContext& context,
                               ConstraintWorkspace& workspace) const;

    // Says which equations stop being independent when the position in `context` is next to a
    // singular one, a hundred times closer than the motion started.
    [[nodiscard]] std::optional<std::string> DescribeSingularPosition(
        const multibody_model::MultibodyEvaluationContext& context,
        ConstraintWorkspace& workspace) const;

    // Moves the positions to closed ones nearby. A quaternion keeps its length.
    //
    // Throws ConstraintFailure when they do not close, or a coordinate would move by more than half
    // a radian or half a metre at once, or the equations are not independent on the way. The
    // positions are then those of the last try.
    void ClosePositions(multibody_model::MultibodyEvaluationContext& context,
                        ConstraintWorkspace& workspace) const;

    // Takes out of the velocities what the constraints do not allow at a closed position.
    void CloseVelocities(multibody_model::MultibodyEvaluationContext& context,
                         ConstraintWorkspace& workspace) const;

    // --- Forces ---

    // Spatial reactions only, in declaration order, at the state of these multipliers.
    [[nodiscard]] std::vector<ConstraintReaction> CalcReactions(
        const multibody_model::MultibodyEvaluationContext& context,
        const Eigen::VectorXd& multipliers) const;

    // Coordinate couplings only, in declaration order and then term order.
    [[nodiscard]] std::vector<CouplingLoad> CalcCouplingLoads(
        const Eigen::VectorXd& multipliers) const;

    // Append both kinds of reaction as loads for forward dynamics.
    void AppendAppliedLoads(
        const multibody_model::MultibodyEvaluationContext& context,
        const Eigen::VectorXd& multipliers,
        std::vector<multibody_model::AppliedBodyWrench>& body_wrenches,
        std::vector<multibody_model::AppliedRevoluteJointTorque>& torques,
        std::vector<multibody_model::AppliedPrismaticJointForce>& forces) const;

  private:
    struct ConstraintEnd {
        std::optional<multibody_model::RigidBodyHandle> body;  // None in the world.
        int body_index;
        int tree_velocity, tree_velocity_count;  // Of the tree the body belongs to.
    };
    struct ResolvedFramePair {
        FramePairConstraint stated;
        ConstraintEnd first, second;
        int translation_count;
    };
    struct ResolvedDistance {
        DistanceConstraint stated;
        ConstraintEnd first, second;
    };
    struct ResolvedCoupling {
        struct Term {
            multibody_model::JointHandle joint;
            multibody_model::JointType type;
            int position, velocity;
            double coefficient;
        };
        std::vector<Term> terms;
        double constant, rounding_factor, row_norm;

        template <typename Action>
        void ForEachLoad(double multiplier, Action action) const {
            for (const auto& term : terms) {
                const double load = term.coefficient * multiplier;
                if (term.type == multibody_model::JointType::kRevolute)
                    action(multibody_model::AppliedRevoluteJointTorque{term.joint, load});
                else
                    action(multibody_model::AppliedPrismaticJointForce{term.joint, load});
            }
        }
    };
    using ResolvedEquations = std::variant<ResolvedFramePair, ResolvedDistance, ResolvedCoupling>;
    struct EquationRows {
        int first, count;
    };
    struct ResolvedConstraint {
        ResolvedEquations equations;
        EquationRows rows;
        bool may_be_redundant;
    };

    // One visit per declaration, with all its rows together in declaration order.
    template <typename Action>
    void ForEachConstraint(Action action) const {
        for (const auto& constraint : constraints_)
            std::visit([&](const auto& equations) { action(equations, constraint.rows); },
                       constraint.equations);
    }

    using IndependenceAtStart = ConstraintWorkspace::IndependenceAtStart;

    // The mass matrix couples no velocities of different trees. Outside those that the constraints
    // touch, the Jacobian and all that follows from it are zero and left out.
    struct TouchedTree {
        int velocity, count;  // In the model.
        int first;            // Among the velocities of all touched trees.
    };

    // Stated positions can be far from closed ones. Only accelerations take the biases, which need
    // the motion of all bodies. Otherwise these are left at zero.
    enum class Purpose { kAssembling, kClosing, kAccelerating };

    // Resolve appends the equation names in the order in which CalcRows fills their rows.
    ResolvedFramePair Resolve(FramePairConstraint stated,
                              const multibody_model::MultibodyEvaluationContext& context);
    void CalcRows(const ResolvedFramePair& pair, EquationRows rows,
                  const multibody_model::MultibodyEvaluationContext& context,
                  ConstraintWorkspace& workspace, Purpose purpose) const;
    void AppendHeldPoints(const ResolvedFramePair& pair, int body_index,
                          const multibody_model::MultibodyEvaluationContext& context,
                          std::vector<Eigen::Vector3d>& points) const;
    void SetEquationScales(const ResolvedFramePair& pair, EquationRows rows,
                           const multibody_model::MultibodyEvaluationContext& context,
                           ConstraintWorkspace& workspace, IndependenceAtStart& start) const;
    [[nodiscard]] ConstraintReaction CalcReaction(
        const ResolvedFramePair& pair, const multibody_model::MultibodyEvaluationContext& context,
        const Eigen::Ref<const Eigen::VectorXd>& multipliers) const;
    void AppendBodyWrenches(const ResolvedFramePair& pair,
                            const multibody_model::MultibodyEvaluationContext& context,
                            const ConstraintReaction& reaction,
                            std::vector<multibody_model::AppliedBodyWrench>& body_wrenches) const;

    ResolvedDistance Resolve(DistanceConstraint stated,
                             const multibody_model::MultibodyEvaluationContext& context);
    void CalcRows(const ResolvedDistance& link, EquationRows rows,
                  const multibody_model::MultibodyEvaluationContext& context,
                  ConstraintWorkspace& workspace, Purpose purpose) const;
    void AppendHeldPoints(const ResolvedDistance& link, int body_index,
                          const multibody_model::MultibodyEvaluationContext& context,
                          std::vector<Eigen::Vector3d>& points) const;
    void SetEquationScales(const ResolvedDistance& link, EquationRows rows,
                           const multibody_model::MultibodyEvaluationContext& context,
                           ConstraintWorkspace& workspace, IndependenceAtStart& start) const;
    [[nodiscard]] ConstraintReaction CalcReaction(
        const ResolvedDistance& link, const multibody_model::MultibodyEvaluationContext& context,
        const Eigen::Ref<const Eigen::VectorXd>& multipliers) const;
    void AppendBodyWrenches(const ResolvedDistance& link,
                            const multibody_model::MultibodyEvaluationContext& context,
                            const ConstraintReaction& reaction,
                            std::vector<multibody_model::AppliedBodyWrench>& body_wrenches) const;

    ResolvedCoupling Resolve(CoordinateCouplingConstraint stated,
                             const multibody_model::MultibodyEvaluationContext& context);
    void CalcRows(const ResolvedCoupling& coupling, EquationRows rows,
                  const multibody_model::MultibodyEvaluationContext& context,
                  ConstraintWorkspace& workspace, Purpose purpose) const;
    void AppendHeldPoints(const ResolvedCoupling&, int,
                          const multibody_model::MultibodyEvaluationContext&,
                          std::vector<Eigen::Vector3d>&) const {}
    void SetEquationScales(const ResolvedCoupling& coupling, EquationRows rows,
                           const multibody_model::MultibodyEvaluationContext& context,
                           ConstraintWorkspace& workspace, IndependenceAtStart& start) const;

    // Departures of the measured Jacobian from quadratic interpolation over a step.
    [[nodiscard]] double EstimateTurnRemainder(
        multibody_model::MultibodyEvaluationContext& context,
        const Eigen::Ref<const Eigen::VectorXd>& from) const;
    [[nodiscard]] Eigen::Vector3d LineOfActionAt(
        const multibody_model::MultibodyEvaluationContext& context, std::size_t index) const;
    void RecordStepEndLines(const multibody_model::MultibodyEvaluationContext& context,
                            ConstraintWorkspace& workspace) const;
    [[nodiscard]] double EstimateDirectionRemainder(
        const Eigen::Ref<const Eigen::VectorXd>& from, const Eigen::VectorXd& to,
        const Eigen::MatrixXd& start, const Eigen::MatrixXd& middle, const Eigen::MatrixXd& end,
        multibody_model::MultibodyEvaluationContext& context, ConstraintWorkspace& workspace) const;

    [[nodiscard]] std::pair<ConstraintEnd, ConstraintEnd> ResolveEnds(
        multibody_model::FrameHandle first, multibody_model::FrameHandle second,
        const std::string& name, const multibody_model::MultibodyEvaluationContext& context) const;
    [[nodiscard]] internal::BodyMotion CalcBodyMotion(
        const ConstraintEnd& end, const multibody_model::MultibodyEvaluationContext& context,
        const ConstraintWorkspace& workspace) const;
    // Of the point given for each end. Zero outside the trees of the two.
    void CalcRelativeJacobian(
        const multibody_model::MultibodyEvaluationContext& context,
        const ConstraintEnd& first, const ConstraintEnd& second,
        const Eigen::Vector3d& first_point_in_world, const Eigen::Vector3d& second_point_in_world,
        ConstraintWorkspace& workspace) const;
    // From the torque and the force that a unit multiplier of each equation puts on the second end,
    // side by side in one row.
    using UnitLoads = Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::ColMajor, 6, 6>;
    void SetJacobianRows(const ConstraintEnd& first, const ConstraintEnd& second, EquationRows rows,
                         const UnitLoads& loads, ConstraintWorkspace& workspace) const;
    // Returns the equation directions used in a reduced solve, or nullptr for a full one.
    // A change of velocities alone leaves these directions and their checks valid.
    const Eigen::MatrixXd* FactorResponse(
        const multibody_model::MultibodyEvaluationContext& context, ConstraintWorkspace& workspace,
        bool closed = false) const;
    // Throws std::runtime_error unless this part of the mass matrix could be factored.
    static void RequireFactored(Eigen::ComputationInfo result);
    // From the equation rates, the multipliers and the velocity change M^-1 J^T lambda.
    void SolveResponse(ConstraintWorkspace& workspace) const;
    // Moves the positions by the velocity change of the workspace, taken for one unit of time. A
    // quaternion keeps its length.
    void MovePositions(multibody_model::MultibodyEvaluationContext& context,
                       ConstraintWorkspace& workspace) const;
    void CalcEquations(const multibody_model::MultibodyEvaluationContext& context,
                       ConstraintWorkspace& workspace, Purpose purpose) const;
    // CloseVelocities at the closed position whose equations are in the workspace.
    void FitVelocities(multibody_model::MultibodyEvaluationContext& context,
                       ConstraintWorkspace& workspace) const;
    // As ClosePositions, but returns false where that throws for positions that do not close.
    bool TryClosePositions(multibody_model::MultibodyEvaluationContext& context,
                           ConstraintWorkspace& workspace, Purpose purpose) const;
    // Moves these velocities' positions alone until the equations are closed, every step leaving
    // them less open than the one before. Returns false when they do not close, at the positions
    // it found least open, whose assembly errors are then in the workspace.
    bool CloseByFollowers(const std::vector<int>& following,
                          multibody_model::MultibodyEvaluationContext& context,
                          ConstraintWorkspace& workspace) const;
    [[nodiscard]] std::shared_ptr<const IndependenceAtStart> MeasureStart(
        const multibody_model::MultibodyEvaluationContext& context,
        ConstraintWorkspace& workspace) const;
    void EstablishStart(multibody_model::MultibodyEvaluationContext& context,
                        ConstraintWorkspace& workspace,
                        std::shared_ptr<const IndependenceAtStart> start) const;
    void CheckNearbyPositions(multibody_model::MultibodyEvaluationContext& context,
                              ConstraintWorkspace& workspace,
                              const Eigen::MatrixXd& start_directions) const;
    void RequireSeparation(const Eigen::VectorXd& values, const Eigen::MatrixXd& directions,
                           int count, bool closed) const;
    void RequirePermission(const Eigen::MatrixXd& directions, int count) const;
    [[nodiscard]] const Eigen::MatrixXd& EquationDirections(ConstraintWorkspace& workspace,
                                                            bool closed) const;
    void RequireCompatibleMotion(const multibody_model::MultibodyEvaluationContext& context,
                                 ConstraintWorkspace& workspace, const Eigen::MatrixXd& directions,
                                 bool probing = false) const;
    // In units of the start: how fast the equations change for bodies of unit speed.
    [[nodiscard]] Eigen::MatrixXd MeasureJacobian(const IndependenceAtStart& start,
                                                  const Eigen::MatrixXd& jacobian) const;
    [[nodiscard]] Eigen::MatrixXd MeasureJacobianAt(
        const Eigen::Ref<const Eigen::VectorXd>& positions,
        multibody_model::MultibodyEvaluationContext& context, ConstraintWorkspace& workspace) const;
    // Those with a large part in a combination of equations.
    [[nodiscard]] std::string NameEquations(const Eigen::VectorXd& combination) const;
    // Those beyond the limit, with their errors.
    [[nodiscard]] std::string ListErrors(const Eigen::VectorXd& errors, double limit) const;
    [[nodiscard]] std::string NameVelocity(Eigen::Index velocity_index) const;

    const multibody_model::MultibodyModel* model_;
    std::vector<ResolvedConstraint> constraints_;
    std::vector<std::size_t> distance_indices_;
    std::vector<TouchedTree> touched_trees_;  // In the order of the model.
    int touched_velocity_count_{};
    std::size_t coupling_count_{};
    bool has_permission_{};
    std::vector<std::string> equation_names_;  // "coupler_pin along x"
};

}  // namespace orvd::multibody_constraints
