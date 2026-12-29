#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "orvd/multibody_model/multibody_applied_forces.h"
#include "orvd/multibody_model/multibody_model.h"
#include "orvd/track_geometry/track_geometry.h"
#include "orvd/wheel_rail_contact/track_irregularity_field.h"
#include "orvd/wheel_rail_contact/wheel_rail_contact_runtime_personality.h"

// A frozen, model-bound wheel-rail force source.
//
// The plan owns the line, an optional immutable track-irregularity field, and
// the immutable runtime contact personality. The only object it borrows is the
// finalized multibody model it was compiled against. Construction resolves
// every name and fixes every interface; a right-hand-side evaluation performs
// no lookup and changes no plan state.

namespace orvd::forces {

struct WheelRailContactCarrierDefinition {
    std::string carrier_name;
    std::string body_name;
    double initial_projection_station_meters{0.0};
    // Fixed basis of the non-spinning, axisymmetric wheel-profile frame P in
    // the station-reference body B. The profile pose is R_TP = R_TB * R_BP;
    // wheel spin never enters this rotation.
    Eigen::Matrix3d rotation_body_from_nonspinning_wheel_profile{
        Eigen::Matrix3d::Identity()};
};

// The relative spin coordinate used when the projection carrier is an axle
// bridge and the wheel is a separate rigid body. The closed vehicle scenario
// names this relation explicitly; the force plan never infers it from body or
// interface names.
struct IndependentWheelRevoluteJointDefinition {
    std::string joint_name;
};

struct WheelRailContactInterfaceDefinition {
    std::string interface_name;
    std::string carrier_name;
    std::string wheel_body_name;
    wheel_rail_contact::WheelSide side{
        wheel_rail_contact::WheelSide::kRight};
    // Absent for a rigid wheelset, where the projection carrier is also the
    // wheel body. For an independent wheel the joint axis points along
    // negative profile y. Its negated rate sets the creep reference, while
    // the full rigid motion of `wheel_body_name` determines slip.
    std::optional<IndependentWheelRevoluteJointDefinition>
        independent_wheel_revolute_joint;
};

// One patch from the same real contact evaluation that produced an interface
// wrench. The carrier track frame is Track-T evaluated at the interface's
// projection carrier station; its origin, rather than the effective rail-profile
// station, is also the point-coordinate origin below. The contact point is the
// reference point of the patch wrench. Local Tx/Ty and creepages are resolved in
// the three-dimensional contact frame. The reported angle describes its
// normal projected into the carrier track cross-section. The patch ordinal
// is its position in this fixed array for one evaluation, not a persistent
// identity over time.
struct WheelRailContactPatchObservation {
    Eigen::Vector3d contact_point_in_carrier_track_frame_meters{
        Eigen::Vector3d::Zero()};
    Eigen::Vector3d force_on_wheel_in_carrier_track_frame_newtons{
        Eigen::Vector3d::Zero()};
    double normal_force_newtons{0.0};
    double longitudinal_force_on_wheel_in_contact_frame_newtons{0.0};
    double lateral_force_on_wheel_in_contact_frame_newtons{0.0};
    // Copied from the contact result that produced this observation; not
    // recomputed by the force plan.
    double longitudinal_creepage{0.0};
    double lateral_creepage{0.0};
    double contact_frame_angle_radians{0.0};
};

// Migration-time observations emitted from the same real contact evaluation
// that produced an interface wrench. They are not a second force law. Q and N
// are totals over zero or more patches. Forces can be summed only after they
// are expressed in the common Track-T frame; each patch therefore retains its
// own contact-frame Tx/Ty separately.
struct WheelRailContactInterfaceObservation {
    std::size_t contact_patch_count{0};
    // The ideal Track Line station at which this side's rail profile frame was
    // placed.  This is the side-specific quantity averaged by SIMPACK Result
    // Element 82 channel 3; it is distinct from the wheelset-body origin
    // projection used to continue the local track branch.
    double rail_profile_reference_marker_track_station_meters{0.0};
    double vertical_support_force_on_wheel_newtons{0.0};
    double normal_force_newtons{0.0};
    Eigen::Vector3d total_force_on_wheel_in_carrier_track_frame_newtons{
        Eigen::Vector3d::Zero()};
    std::array<WheelRailContactPatchObservation,
               wheel_rail_contact::kMaxContactPatches>
        patches{};
};

// What a replay may ask of an interface beyond its observation, where the
// contact theory gives more than loads. The asker sets `solver.detail_wanted`
// before the evaluation.
struct WheelRailContactSolverObservation {
    // Of the rail on the wheel about each patch's contact point, in the carrier
    // track frame like the patch's force.
    std::array<Eigen::Vector3d, wheel_rail_contact::kMaxContactPatches>
        patch_moment_on_wheel_in_carrier_track_frame_newton_meters{};
    wheel_rail_contact::WheelContactObservation solver;
};

class WheelRailContactForcePlan;
class WheelRailContactForceWorkspace;

namespace internal {

// Seeds only the exact per-interface input-key/load caches. Solver workspaces
// and all other evaluation scratch remain context-owned. Workspaces using
// different solution methods cannot share a cached load.
void SeedExactWheelRailContactEvaluationCaches(
    const WheelRailContactForceWorkspace& source,
    WheelRailContactForceWorkspace& destination);

}  // namespace internal

// History and scratch for one runtime context. Each solver call owns one solver
// workspace so the independent calls can run concurrently without
// thread-indexed storage or shared mutable caches. The carrier, result and
// failure arrays are sized once with the frozen plan.
class WheelRailContactForceWorkspace {
   public:
    ~WheelRailContactForceWorkspace();

    [[nodiscard]] std::span<const double> projection_station_hints_meters() const {
        return projection_station_hints_meters_;
    }
    // Supply one finite station per carrier. A wrong count leaves all stations unchanged.
    void SetProjectionStationHints(std::span<const double> stations_meters);
    void UpdateProjectionStationHints(const multibody_model::MultibodyEvaluationContext& context);

    WheelRailContactForceWorkspace(const WheelRailContactForceWorkspace&) =
        delete;
    WheelRailContactForceWorkspace& operator=(
        const WheelRailContactForceWorkspace&) = delete;
    WheelRailContactForceWorkspace(WheelRailContactForceWorkspace&&) = delete;
    WheelRailContactForceWorkspace& operator=(
        WheelRailContactForceWorkspace&&) = delete;

   private:
    friend class WheelRailContactForcePlan;
    friend void internal::SeedExactWheelRailContactEvaluationCaches(
        const WheelRailContactForceWorkspace&,
        WheelRailContactForceWorkspace&);

    struct CarrierScratch {
        Eigen::Vector3d body_origin_in_inertial_meters{Eigen::Vector3d::Zero()};
        Eigen::Matrix3d rotation_inertial_from_body{
            Eigen::Matrix3d::Identity()};
        Eigen::Vector3d body_origin_velocity_in_inertial_meters_per_second{
            Eigen::Vector3d::Zero()};
        Eigen::Vector3d body_angular_velocity_in_inertial_radians_per_second{
            Eigen::Vector3d::Zero()};
        Eigen::Vector3d track_origin_in_inertial_meters{
            Eigen::Vector3d::Zero()};
        Eigen::Matrix3d rotation_inertial_from_track{
            Eigen::Matrix3d::Identity()};
        Eigen::Vector3d body_origin_in_track_meters{Eigen::Vector3d::Zero()};
        Eigen::Vector3d body_origin_velocity_in_track_meters_per_second{
            Eigen::Vector3d::Zero()};
        Eigen::Vector3d body_angular_velocity_in_track_radians_per_second{
            Eigen::Vector3d::Zero()};
        double track_station_meters{0.0};
        double station_rate_meters_per_second{0.0};
        double roll_radians{0.0};
        double yaw_radians{0.0};
        double carrier_pitch_rate_radians_per_second{0.0};
        double curvature_radians_per_meter{0.0};
    };

    struct InterfaceScratch {
        Eigen::Vector3d wheel_body_origin_in_track_meters{
            Eigen::Vector3d::Zero()};
        Eigen::Vector3d wheel_body_origin_velocity_in_track_meters_per_second{
            Eigen::Vector3d::Zero()};
        Eigen::Vector3d wheel_body_angular_velocity_in_track_radians_per_second{
            Eigen::Vector3d::Zero()};
        double creep_reference_rotation_rate_radians_per_second{0.0};
    };

    // One interface between the completed kinematics and its contact load:
    // the contact input with the rail placed at a nominal offset.
    struct PreparedInterface {
        wheel_rail_contact::WheelRailContactInput input;
        double effective_station_meters{0.0};
        Eigen::Vector3d wheel_body_origin_in_track_meters{
            Eigen::Vector3d::Zero()};
    };

    struct InterfaceEvaluationCache {
        // The canonical key contains every double of a contact input: pose
        // (4), rail frame (12), and wheel rigid motion (20). It is built field
        // by field rather than from Eigen or structure padding. One changed
        // bit, including the sign of zero, is a miss.
        bool valid{false};
        std::array<std::uint64_t, 36> input_key{};
        wheel_rail_contact::WheelContactLoad load;
    };

    // What the theory observed of the solution in the evaluation cache, while
    // it is that solution's.
    struct InterfaceObservationCache {
        bool valid{false};
        wheel_rail_contact::WheelContactObservation observation;
    };

    WheelRailContactForceWorkspace(
        const WheelRailContactForcePlan* issuer, std::size_t carrier_count,
        std::size_t interface_count, std::size_t interfaces_per_solver_call);

    const WheelRailContactForcePlan* issuer_;
    bool is_for_distinct_finite_difference_method_{false};

    // History changes only on a successful step or a state transfer.
    std::vector<double> projection_station_hints_meters_;

    // Each evaluation may overwrite the scratch and caches below.
    // Interfaces in plan order go to the solver in calls of this many, each
    // call in a solver workspace of its own.
    std::size_t interfaces_per_solver_call_;
    std::vector<
        std::unique_ptr<wheel_rail_contact::WheelRailContactSolver::Workspace>>
        solver_workspaces_;
    std::vector<InterfaceEvaluationCache> interface_evaluation_caches_;
    // Empty until a replay first asks for the theory's observations.
    std::vector<InterfaceObservationCache> interface_observation_caches_;
    std::vector<wheel_rail_contact::WheelContactObservation*> solver_observations_;
    std::vector<CarrierScratch> carriers_;
    std::vector<InterfaceScratch> interfaces_;
    std::vector<PreparedInterface> prepared_;
    std::vector<wheel_rail_contact::WheelContactTask> solver_tasks_;
    std::vector<multibody_model::AppliedBodyWrench> pending_wrenches_;
    std::vector<WheelRailContactInterfaceObservation>
        pending_interface_observations_;
    std::vector<std::exception_ptr> pending_failures_;
};

class WheelRailContactForcePlan {
   public:
    WheelRailContactForcePlan(
        const multibody_model::MultibodyModel& model,
        track_geometry::TrackGeometry line,
        std::unique_ptr<
            wheel_rail_contact::WheelRailContactRuntimePersonality>
            personality,
        std::shared_ptr<const wheel_rail_contact::TrackIrregularityField>
            track_irregularity,
        std::vector<WheelRailContactCarrierDefinition> carriers,
        std::vector<WheelRailContactInterfaceDefinition> interfaces);
    WheelRailContactForcePlan(
        multibody_model::MultibodyModel&&, track_geometry::TrackGeometry,
        std::unique_ptr<
            wheel_rail_contact::WheelRailContactRuntimePersonality>,
        std::shared_ptr<const wheel_rail_contact::TrackIrregularityField>,
        std::vector<WheelRailContactCarrierDefinition>,
        std::vector<WheelRailContactInterfaceDefinition>) = delete;
    WheelRailContactForcePlan(const WheelRailContactForcePlan&) = delete;
    WheelRailContactForcePlan& operator=(const WheelRailContactForcePlan&) =
        delete;
    WheelRailContactForcePlan(WheelRailContactForcePlan&&) = delete;
    WheelRailContactForcePlan& operator=(WheelRailContactForcePlan&&) = delete;

    [[nodiscard]] const multibody_model::MultibodyModel& model() const {
        return *model_;
    }
    [[nodiscard]] const track_geometry::TrackGeometry& track_geometry() const {
        return line_;
    }
    // The immutable field retained by this plan, or null for a zero-irregularity
    // scenario. The pointer stays valid throughout the plan's lifetime.
    [[nodiscard]] const wheel_rail_contact::TrackIrregularityField*
    track_irregularity_field() const noexcept {
        return track_irregularity_.get();
    }
    [[nodiscard]] int carrier_count() const {
        return static_cast<int>(carriers_.size());
    }
    [[nodiscard]] int interface_count() const {
        return static_cast<int>(interfaces_.size());
    }
    [[nodiscard]] int body_wrench_count() const { return interface_count(); }

    // Implementation cap for contact solver calls running side by side.
    [[nodiscard]] int maximum_worker_count() const noexcept;
    // Requested count for an evaluation in a workspace of CreateWorkspace, in
    // the calling thread's current OpenMP environment, including serial
    // execution inside an existing parallel region. This is not a measurement
    // of the team size granted by the OpenMP runtime.
    [[nodiscard]] int requested_worker_count() const noexcept;
    [[nodiscard]] std::string_view carrier_name(int index) const;
    [[nodiscard]] std::string_view interface_name(int index) const;
    [[nodiscard]] double initial_projection_station_meters(int index) const;

    // The frozen definitions this plan was constructed from, in plan order.
    // They name the station-reference body, the wheel body, the side and the
    // non-spinning wheel-profile basis, which a scene observer needs to place
    // a wheel on its axle without repeating a vehicle's naming convention.
    [[nodiscard]] const WheelRailContactCarrierDefinition& carrier_definition(
        int index) const;
    [[nodiscard]] const WheelRailContactInterfaceDefinition&
    interface_definition(int index) const;

    // The shared wheel/rail placement constants of one side: rail datum,
    // wheel lateral datum and nominal rolling radius. An evaluation replaces
    // the vertical rail datum by the nominal rail offset of the interface it
    // evaluates.
    [[nodiscard]] const wheel_rail_contact::WheelRailPoseConstants&
    pose_constants(wheel_rail_contact::WheelSide side) const {
        return personality_->pose_constants(side);
    }

    // What the contact theory gives with each patch when a replay observes it.
    [[nodiscard]] std::span<const wheel_rail_contact::PatchObservationColumn>
    solver_patch_observation_columns() const {
        return personality_->solver().PatchObservationColumns();
    }

    [[nodiscard]] std::unique_ptr<WheelRailContactForceWorkspace>
    CreateWorkspace() const;

    // Whether the contact theory solves for finite differences by a method of
    // its own. A finite difference taken in finite-difference workspaces,
    // where the theory solves by it, has both its ends in them. With one
    // method, such a workspace is as any other.
    [[nodiscard]] bool uses_distinct_finite_difference_method() const {
        return personality_->solver().UsesDistinctFiniteDifferenceMethod();
    }
    [[nodiscard]] std::unique_ptr<WheelRailContactForceWorkspace>
    CreateFiniteDifferenceWorkspace() const;

    // Evaluates every frozen interface once.  Every valid call writes exactly
    // `body_wrench_count()` entries, one equivalent wrench at each wheel-body
    // origin.  A no-contact interface writes a valid zero wrench rather than
    // disappearing from the topology.
    //
    // The nominal rail offsets are one per interface, in plan order: where the
    // datum of that interface's rail profile lies along +z_T. They replace the
    // vertical rail datum of the shared constants before gauge and roll place
    // the rail.
    void CalcAppliedForces(
        const multibody_model::MultibodyEvaluationContext& context,
        WheelRailContactForceWorkspace& workspace,
        std::span<const double> projection_station_hints_meters,
        std::span<const double> nominal_rail_offsets_meters,
        std::span<multibody_model::AppliedBodyWrench> body_wrenches) const;

    // Evaluates the same force path while also publishing its per-interface
    // migration observations. Zero, one and multiple patches are admitted.
    // Totals use the common Track-T frame; local Tx/Ty remain in the valid
    // prefix of each interface's fixed patch array. Every output span is
    // replaced only after all interfaces succeed.
    //
    // Given one solver observation for each interface, the contact theory is
    // asked for what it gives beyond the loads as well. An interface whose
    // cached solution lacks what is asked is solved again.
    void CalcAppliedForcesAndObservations(
        const multibody_model::MultibodyEvaluationContext& context,
        WheelRailContactForceWorkspace& workspace,
        std::span<const double> projection_station_hints_meters,
        std::span<const double> nominal_rail_offsets_meters,
        std::span<multibody_model::AppliedBodyWrench> body_wrenches,
        std::span<WheelRailContactInterfaceObservation> interface_observations,
        std::span<WheelRailContactSolverObservation> solver_observations = {}) const;

    // The nominal rail offset of every interface, in plan order, at which its
    // contact carries the target vertical support in the state of `context`:
    // the force on the wheel along -z_T of the carrier track frame, as the
    // observations report it. This is how SIMPACK shifts the rail at the
    // initialisation of a solver.
    //
    // As there, an offset lies within +/-2 mm. Throws std::runtime_error,
    // naming the interface, when the target lies outside the supports at the
    // two ends, or when the support closest to it still misses it by more than
    // 1e-5 of the target.
    [[nodiscard]] std::vector<double> CalcNominalRailOffsets(
        const multibody_model::MultibodyEvaluationContext& context,
        WheelRailContactForceWorkspace& workspace,
        std::span<const double> projection_station_hints_meters,
        std::span<const double> target_vertical_support_forces_newtons) const;

    // The radius at which each wheel rolls in the state of `context`, in plan
    // order, for setting its spin, as the contact solver gives it.
    [[nodiscard]] std::vector<double> CalcEffectiveRollingRadii(
        const multibody_model::MultibodyEvaluationContext& context,
        WheelRailContactForceWorkspace& workspace,
        std::span<const double> projection_station_hints_meters,
        std::span<const double> nominal_rail_offsets_meters) const;

    // Re-evaluates only the unique carrier projections at one accepted
    // endpoint. The current hints select the local branches; the output is
    // written only after every carrier succeeds. No wheel contact kernel is
    // evaluated on this path.
    void CalcProjectionStationHints(
        const multibody_model::MultibodyEvaluationContext& context,
        WheelRailContactForceWorkspace& workspace,
        std::span<const double> current_hints_meters,
        std::span<double> updated_hints_meters) const;

   private:
    struct CarrierBinding {
        std::string name;
        multibody_model::RigidBodyHandle body;
        double initial_projection_station_meters{0.0};
        Eigen::Matrix3d rotation_body_from_nonspinning_wheel_profile{
            Eigen::Matrix3d::Identity()};
        bool nonspinning_wheel_profile_is_body_frame{true};
    };
    struct InterfaceBinding {
        struct IndependentWheelBinding {
            multibody_model::GeneralizedVelocityRange velocity_range;
        };

        std::string name;
        std::size_t carrier_ordinal{0};
        multibody_model::RigidBodyHandle wheel_body;
        wheel_rail_contact::WheelSide side{
            wheel_rail_contact::WheelSide::kRight};
        std::optional<IndependentWheelBinding> independent_wheel;
    };

    void EvaluateCarrierProjections(
        const multibody_model::MultibodyEvaluationContext& context,
        WheelRailContactForceWorkspace& workspace,
        std::span<const double> projection_station_hints_meters) const;
    void CompleteCarrierKinematics(
        const multibody_model::MultibodyEvaluationContext& context,
        WheelRailContactForceWorkspace& workspace) const;
    void CompleteInterfaceKinematics(
        const multibody_model::MultibodyEvaluationContext& context,
        WheelRailContactForceWorkspace& workspace) const;

    [[nodiscard]] WheelRailContactForceWorkspace::PreparedInterface
    PrepareInterface(const WheelRailContactForceWorkspace& workspace,
                     std::size_t ordinal,
                     double nominal_rail_offset_meters) const;

    [[nodiscard]] std::unique_ptr<WheelRailContactForceWorkspace> CreateWorkspace(
        bool for_finite_differences) const;

    // Brings the cached loads of the prepared interfaces [first, last) up to
    // date, and what the theory observes of them where `asked` is not empty.
    // Only an interface whose input has changed, or whose cached solution
    // lacks what is asked, goes to the solver, in one call for the range.
    void SolvePrepared(WheelRailContactForceWorkspace& workspace, std::size_t first,
                       std::size_t last,
                       std::span<const WheelRailContactSolverObservation> asked) const;
    // The count requested for this many solver calls side by side.
    [[nodiscard]] int RequestedWorkerCount(std::size_t solver_call_count) const noexcept;

    void CalcAppliedForcesImpl(
        const multibody_model::MultibodyEvaluationContext& context,
        WheelRailContactForceWorkspace& workspace,
        std::span<const double> projection_station_hints_meters,
        std::span<const double> nominal_rail_offsets_meters,
        std::span<multibody_model::AppliedBodyWrench> body_wrenches,
        std::span<WheelRailContactInterfaceObservation> interface_observations,
        std::span<WheelRailContactSolverObservation> solver_observations,
        bool publish_observations) const;

    const multibody_model::MultibodyModel* model_;
    track_geometry::TrackGeometry line_;
    std::unique_ptr<wheel_rail_contact::WheelRailContactRuntimePersonality>
        personality_;
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField>
        track_irregularity_;
    std::vector<CarrierBinding> carriers_;
    std::vector<InterfaceBinding> interfaces_;
    std::vector<WheelRailContactCarrierDefinition> carrier_definitions_;
    std::vector<WheelRailContactInterfaceDefinition> interface_definitions_;
};

}  // namespace orvd::forces
