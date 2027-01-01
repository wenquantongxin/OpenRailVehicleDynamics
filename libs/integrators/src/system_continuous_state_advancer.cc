#include "orvd/integrators/system_continuous_state_advancer.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <format>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>

#include "orvd/system_assembly/compiled_system_plan.h"
#include "orvd/system_assembly/system_instance.h"

#include "coordinate_numerical_failure.h"
#include "newmark_coordinate_layout.h"
#include "orvd/multibody_constraints/constraint_failure.h"
#include "orvd/multibody_model/multibody_model.h"
#include <type_traits>
#include "system_continuous_state_backend.h"

namespace orvd::integrators {
namespace {

bool SameDoubleBits(double left, double right) {
    return std::bit_cast<std::uint64_t>(left) ==
           std::bit_cast<std::uint64_t>(right);
}

void RequireValidTargetTime(double accepted_time_seconds, double target_time_seconds) {
    if (!std::isfinite(target_time_seconds)) {
        throw std::invalid_argument("system continuous-state advancer: target time must be finite");
    }
    if (target_time_seconds < accepted_time_seconds) {
        throw std::invalid_argument(
            "system continuous-state advancer: target time precedes the accepted time");
    }
}

std::size_t ValidateWorkBudget(std::size_t value) {
    if (value == 0) {
        throw std::invalid_argument(
            "system continuous-state advancer: maximum_internal_steps_per_advance must be positive");
    }
    return value;
}

void ValidateConfiguration(
    const SystemIntegrationConfiguration& configuration,
    const system_assembly::SystemInstance& system,
    const system_assembly::CompiledSystemPlan& plan,
    system_assembly::SystemRuntimeContext& accepted) {
    // Check method parameters before model binding and backend allocation.
    const auto z = system.internal_state_range();
    std::visit([&](const auto& method) {
        using Method = std::decay_t<decltype(method)>;
        if constexpr (std::is_same_v<Method, NewmarkConfiguration>) {
            internal::ValidateNewmarkConfiguration(method, z.size());
        } else if constexpr (std::is_same_v<Method, ZhaiConfiguration>) {
            if (!std::isfinite(method.step_size_seconds) || method.step_size_seconds <= 0.0) {
                throw std::invalid_argument("zhai.step_size_seconds must be positive and finite");
            }
        }
    }, configuration.method);

    // Resolving the view checks both plan and accepted-context ownership.
    const auto component = system.GetMultibodyComponentView(accepted, plan.derivative_component());
    const auto& model = component.model();
    const auto q = system.generalized_positions_state_range();
    const auto v = system.generalized_velocities_state_range();
    if (q.start() != 0 || q.size() != model.num_generalized_positions() ||
        v.start() != q.size() || v.size() != model.num_generalized_velocities() ||
        z.start() != q.size() + v.size() ||
        z.start() + z.size() != system.continuous_state_size()) {
        throw std::invalid_argument("system integration: unsupported continuous_state layout");
    }
    Eigen::VectorXd initial(system.continuous_state_size());
    system.CopyContinuousState(accepted, initial);
    if (!initial.allFinite() || !std::isfinite(accepted.time_seconds())) {
        throw std::invalid_argument("system integration: initial_state must be finite");
    }
    std::visit([&](const auto& method) {
        using Method = std::decay_t<decltype(method)>;
        if constexpr (requires { method.tolerances; }) {
            if (method.tolerances.component_absolute_tolerances().size() != initial.size()) {
                throw std::invalid_argument("system integration: tolerances.component_absolute_tolerances has wrong size");
            }
        } else {
            if (q.size() <= 0) {
                constexpr auto name = std::is_same_v<Method, NewmarkConfiguration>
                    ? method_words::kNewmark : method_words::kZhai;
                throw std::invalid_argument(std::string(name) + " requires mechanical coordinates");
            }
        }
        // Validate quaternion storage before numerical resources are created.
        auto geometry = model.CreateDefaultContext();
        const Eigen::VectorXd positions = initial.segment(q.start(), q.size());
        model.SetGeneralizedPositions(geometry.get(), positions);
        if constexpr (!requires { method.tolerances; }) {
            const Eigen::VectorXd velocities = initial.segment(v.start(), v.size());
            Eigen::VectorXd rates(q.size());
            model.MapGeneralizedVelocitiesToPositionDerivatives(*geometry, velocities, &rates);
            if (!rates.allFinite()) {
                throw std::invalid_argument("system integration: initial coordinate rates must be finite");
            }
            if constexpr (std::is_same_v<Method, NewmarkConfiguration>) {
                const internal::NewmarkCoordinateLayout layout(model, z.size());
                (void)layout.Expand(method, positions);
            }
        }
    }, configuration.method);
}

}  // namespace

void RequireValidStateSampleTimes(double accepted_time_seconds, double target_time_seconds,
                                  std::span<const double> sample_times_seconds) {
    RequireValidTargetTime(accepted_time_seconds, target_time_seconds);
    if (sample_times_seconds.empty()) {
        throw std::invalid_argument("system continuous-state advancer: dense sample times must be non-empty");
    }
    for (std::size_t i = 0; i < sample_times_seconds.size(); ++i) {
        if (!std::isfinite(sample_times_seconds[i])) {
            throw std::invalid_argument("system continuous-state advancer: a dense sample time is not finite");
        }
        if (i != 0 && sample_times_seconds[i] <= sample_times_seconds[i - 1]) {
            throw std::invalid_argument(
                "system continuous-state advancer: dense sample times must be strictly increasing");
        }
    }
    if (!SameDoubleBits(sample_times_seconds.front(), accepted_time_seconds)) {
        throw std::invalid_argument(
            "system continuous-state advancer: the first dense sample time must equal the accepted time");
    }
    if (!SameDoubleBits(sample_times_seconds.back(), target_time_seconds)) {
        throw std::invalid_argument(
            "system continuous-state advancer: the last dense sample time must equal the target time");
    }
}

class SystemContinuousStateAdvancer::Implementation final {
   public:
    Implementation(
        SystemIntegrationConfiguration configuration,
        const system_assembly::SystemInstance& system,
        const system_assembly::CompiledSystemPlan& plan,
        system_assembly::SystemRuntimeContext& accepted_context,
        NoCallTimeAppliedForces no_call_time_applied_forces)
        : maximum_internal_steps_(ValidateWorkBudget(
              configuration.maximum_internal_steps_per_advance)),
          times_wheel_rail_contact_(configuration.times_wheel_rail_contact),
          system_(&system),
          plan_(&plan),
          accepted_context_(&accepted_context),
          candidate_state_(system.continuous_state_size()) {
        ValidateConfiguration(configuration, system, plan, accepted_context);
        // Establish the start with the accepted inputs before the backend copies them.
        if (system.constraints() != nullptr) plan.RequireIndependentConstraints(accepted_context);
        candidate_context_ = system.CreateDefaultRuntimeContext(accepted_context.time_seconds());
        system_->CopyContinuousState(*accepted_context_, candidate_state_);
        plan_->SetStateWithHistory(*candidate_context_, accepted_context_->time_seconds(),
                                   candidate_state_, *accepted_context_);
        plan_->BeginTrialInterval(*candidate_context_);
        backend_ =
            std::make_unique<internal::SystemContinuousStateBackend>(
                std::move(configuration.method), system, plan, *candidate_context_,
                *accepted_context_, candidate_state_,
                no_call_time_applied_forces);
    }

    void AdvanceTo(double target_time_seconds) {
        AdvanceToImpl(target_time_seconds, {}, nullptr, {});
    }

    Eigen::MatrixXd AdvanceToWithDenseStateSamples(
        double target_time_seconds,
        std::span<const double> sample_times_seconds,
        const std::function<void(double)>& on_accepted_step) {
        Eigen::MatrixXd samples;
        AdvanceToImpl(target_time_seconds, sample_times_seconds, &samples, on_accepted_step);
        return samples;
    }

    [[nodiscard]] ContinuousStateIntegrationStatistics Statistics() const {
        auto work = BackendBundle().integration_statistics();
        const auto& prior = completed_intervals_;
        work.successful_internal_step_count += prior.successful_internal_step_count;
        work.right_hand_side_evaluation_count += prior.right_hand_side_evaluation_count;
        work.linear_solver_right_hand_side_evaluation_count +=
            prior.linear_solver_right_hand_side_evaluation_count;
        work.error_test_failure_count += prior.error_test_failure_count;
        work.nonlinear_solver_iteration_count += prior.nonlinear_solver_iteration_count;
        work.nonlinear_solver_convergence_failure_count +=
            prior.nonlinear_solver_convergence_failure_count;
        work.linear_solver_setup_count += prior.linear_solver_setup_count;
        work.jacobian_evaluation_count += prior.jacobian_evaluation_count;
        work.previous_tick_jacobian_reuse_count += prior.previous_tick_jacobian_reuse_count;
        work.peak_jacobian_worker_count =
            std::max(work.peak_jacobian_worker_count, prior.peak_jacobian_worker_count);
        work.peak_contact_worker_count =
            std::max(work.peak_contact_worker_count, prior.peak_contact_worker_count);
        return work;
    }

    [[nodiscard]] std::optional<WheelRailContactTimings> ContactTimings() const {
        if (!times_wheel_rail_contact_) return std::nullopt;
        return WheelRailContactTimings{
            candidate_context_->timed_wheel_rail_contact_seconds(),
            backend_->parallel_jacobian_timings()};
    }

    [[nodiscard]] EffectiveIntegrationSettings Settings() const {
        return {MethodIdentifier(), maximum_internal_steps_, backend_->effective_settings()};
    }

    [[nodiscard]] std::string_view MethodIdentifier() const noexcept {
        return backend_->method_identifier();
    }

    void AdvanceToImpl(double target_time_seconds,
                       std::span<const double> sample_times_seconds,
                       Eigen::MatrixXd* samples,
                       const std::function<void(double)>& on_accepted_step) {
        if (samples) {
            RequireValidStateSampleTimes(accepted_context_->time_seconds(), target_time_seconds,
                                         sample_times_seconds);
        } else {
            RequireValidTargetTime(accepted_context_->time_seconds(), target_time_seconds);
        }
        if (requires_synchronization_) {
            throw std::logic_error(
                "system continuous-state advancer: synchronize from the "
                "accepted context before advancing");
        }
        if (target_time_seconds == accepted_context_->time_seconds()) {
            if (samples != nullptr) {
                samples->resize(system_->continuous_state_size(), 1);
                system_->CopyContinuousState(*accepted_context_,
                                             samples->col(0));
            }
            return;
        }

        std::size_t next_sample = 0;
        if (samples != nullptr) {
            samples->resize(
                system_->continuous_state_size(),
                static_cast<Eigen::Index>(sample_times_seconds.size()));
            system_->CopyContinuousState(*accepted_context_, samples->col(0));
            next_sample = 1;
        }

        // Only what an advance evaluates is timed: construction and
        // synchronization evaluate on the same context.
        system_->TimeWheelRailContact(*candidate_context_, times_wheel_rail_contact_);
        double expected_step_begin_time_seconds =
            accepted_context_->time_seconds();
        const auto next_bound = [&](double current_time_seconds) {
            return plan_->NextRequiredStepTime(current_time_seconds, target_time_seconds)
                .value_or(target_time_seconds);
        };
        double upper_bound = next_bound(expected_step_begin_time_seconds);
        const auto accept_end_of_last_step = [&] {
            plan_->SetStateWithHistory(*accepted_context_, expected_step_begin_time_seconds,
                                       candidate_state_, *candidate_context_);
        };
        try {
            bool reached_target = false;
            bool at_bound = true;
            std::size_t successful_internal_step_count = 0;
            while (!reached_target) {
                if (successful_internal_step_count ==
                    maximum_internal_steps_) {
                    throw ContinuousStateNumericalFailure(
                        ContinuousStateNumericalFailure::Reason::kAdvanceWorkBudgetExhausted,
                        0,
                        "system continuous-state advancer: one public "
                        "advance exceeded " +
                        std::to_string(maximum_internal_steps_) +
                        " successful internal steps");
                }
                // A step just short of the bound may already round to its tick.
                // Switch sides only at the bound, and only if another step follows.
                if (at_bound && plan_->ReachedDerivativeJump(*candidate_context_)) {
                    const auto completed = Statistics();
                    plan_->BeginTrialInterval(*candidate_context_);
                    Backend().ReinitializeAfterExternalChange(
                        expected_step_begin_time_seconds, candidate_state_);
                    completed_intervals_ = completed;
                }
                ContinuousStateInternalStep step;
                try {
                    step = Backend().AdvanceOneInternalStepToward(
                        upper_bound, candidate_state_);
                } catch (const multibody_constraints::ConstraintFailure& failure) {
                    // The trials have left the candidate context at a state of their own.
                    system_->SetTimeAndContinuousState(
                        *candidate_context_, expected_step_begin_time_seconds, candidate_state_);
                    const auto singular = plan_->DescribeSingularPosition(*candidate_context_);
                    if (!singular) throw;
                    accept_end_of_last_step();
                    if (samples != nullptr) {
                        samples->conservativeResize(Eigen::NoChange,
                                                    static_cast<Eigen::Index>(next_sample));
                    }
                    throw AdvanceStoppedByConstraints(
                        std::format("no motion past t = {} s: {} ({})",
                                    expected_step_begin_time_seconds, *singular, failure.what()),
                        samples != nullptr ? std::move(*samples) : Eigen::MatrixXd{});
                }
                ++successful_internal_step_count;
                // The last RHS trial need not be at the accepted backend
                // endpoint. Continuity is checked against the preceding
                // backend endpoint, then the returned endpoint is installed
                // explicitly below.
                if (step.start_time_seconds !=
                        expected_step_begin_time_seconds ||
                    !(step.end_time_seconds > step.start_time_seconds)) {
                    throw std::runtime_error(
                        "system continuous-state advancer: the backend "
                        "returned a non-contiguous internal endpoint");
                }
                if (step.end_time_seconds > upper_bound ||
                    step.reached_stop != (step.end_time_seconds == upper_bound)) {
                    throw std::runtime_error(
                        "system continuous-state advancer: the backend "
                        "returned endpoint metadata inconsistent with the "
                        "requested stop");
                }
                if (samples != nullptr) {
                    const auto interval = Backend().dense_output_interval();
                    if (!interval.has_value() ||
                        !(interval->end_time_seconds >
                          interval->start_time_seconds) ||
                        interval->end_time_seconds != step.end_time_seconds) {
                        throw std::runtime_error(
                            "system continuous-state advancer: the backend "
                            "did not expose a dense-output interval ending "
                            "at the successful internal endpoint");
                    }
                    // The last sample is copied from the accepted endpoint
                    // below. Every earlier requested time is read from the one
                    // successful interval that contains it.
                    while (next_sample + 1 < sample_times_seconds.size() &&
                           sample_times_seconds[next_sample] <=
                               step.end_time_seconds) {
                        if (sample_times_seconds[next_sample] <
                            interval->start_time_seconds) {
                            throw std::runtime_error(
                                "system continuous-state advancer: a dense "
                                "sample was not covered by the backend's "
                                "successful dense-output intervals");
                        }
                        Backend().CopyDenseState(
                            sample_times_seconds[next_sample],
                            samples->col(
                                static_cast<Eigen::Index>(next_sample)));
                        ++next_sample;
                    }
                }
                system_->SetTimeAndContinuousState(
                    *candidate_context_, step.end_time_seconds,
                    candidate_state_);
                if (plan_->UpdateStepHistory(*candidate_context_)) {
                    BackendBundle().NotifyStepHistoryUpdate();
                }
                expected_step_begin_time_seconds = step.end_time_seconds;
                // Keep the selected bound until the backend has reached it exactly.
                at_bound = step.reached_stop;
                if (at_bound) {
                    reached_target = upper_bound == target_time_seconds;
                    if (!reached_target) upper_bound = next_bound(step.end_time_seconds);
                }
                if (on_accepted_step)
                    on_accepted_step(step.end_time_seconds);
            }
            if (samples != nullptr &&
                next_sample + 1 != sample_times_seconds.size()) {
                throw std::runtime_error(
                    "system continuous-state advancer: not every dense sample "
                    "time was covered before the target endpoint");
            }
            if (samples != nullptr) {
                samples->col(samples->cols() - 1) = candidate_state_;
            }
            accept_end_of_last_step();
        } catch (...) {
            system_->TimeWheelRailContact(*candidate_context_, false);
            requires_synchronization_ = true;
            throw;
        }
        system_->TimeWheelRailContact(*candidate_context_, false);
    }

    void SynchronizeAfterAcceptedContextChange(bool held_torque_tick) {
        const bool completed = !requires_synchronization_;
        requires_synchronization_ = true;
        if (system_->constraints() != nullptr &&
            accepted_context_->held_inputs().angles_radians !=
                candidate_context_->held_inputs().angles_radians) {
            throw std::invalid_argument(
                "system continuous-state advancer: input angles cannot change on the way of a "
                "system with constraints, which they might open");
        }
        // Compare before the copy overwrites the previous endpoint and the
        // interval that identifies a derivative jump coinciding with this tick.
        const bool reuse = held_torque_tick && completed && backend_->has_fresh_jacobian() &&
            !plan_->ReachedDerivativeJump(*candidate_context_) &&
            system_->CanContinueWithHeldTorques(*accepted_context_, *candidate_context_);
        system_->CopyContinuousState(*accepted_context_, candidate_state_);
        plan_->SetStateWithHistory(*candidate_context_, accepted_context_->time_seconds(),
                                   candidate_state_, *accepted_context_);
        backend_->SynchronizeContextLocalDataFrom(*accepted_context_);
        plan_->BeginTrialInterval(*candidate_context_);
        if (reuse) {
            backend_->ReinitializeForHeldTorqueTick(accepted_context_->time_seconds(), candidate_state_);
        } else {
            Backend().ReinitializeAfterExternalChange(
                accepted_context_->time_seconds(), candidate_state_);
        }
        completed_intervals_ = {};
        requires_synchronization_ = false;
    }

   private:
    [[nodiscard]] internal::SystemContinuousStateBackend& BackendBundle() {
        if (backend_ == nullptr) {
            throw std::logic_error(
                "system continuous-state advancer: backend bundle is not "
                "initialized");
        }
        return *backend_;
    }

    [[nodiscard]] const internal::SystemContinuousStateBackend& BackendBundle()
        const {
        if (backend_ == nullptr) {
            throw std::logic_error(
                "system continuous-state advancer: backend bundle is not "
                "initialized");
        }
        return *backend_;
    }

    [[nodiscard]] ContinuousStateAdvancer& Backend() {
        return BackendBundle().advancer();
    }

    [[nodiscard]] const ContinuousStateAdvancer& Backend() const {
        return BackendBundle().advancer();
    }

    const std::size_t maximum_internal_steps_;
    const bool times_wheel_rail_contact_;
    const system_assembly::SystemInstance* system_;
    const system_assembly::CompiledSystemPlan* plan_;
    system_assembly::SystemRuntimeContext* accepted_context_;
    // Declared before backend_ because its RHS borrows this context.
    std::unique_ptr<system_assembly::SystemRuntimeContext> candidate_context_;
    Eigen::VectorXd candidate_state_;
    std::unique_ptr<internal::SystemContinuousStateBackend> backend_;
    ContinuousStateIntegrationStatistics completed_intervals_;
    bool requires_synchronization_{false};
};

SystemContinuousStateAdvancer::SystemContinuousStateAdvancer(
    const system_assembly::SystemInstance& system,
    const system_assembly::CompiledSystemPlan& plan,
    system_assembly::SystemRuntimeContext& accepted_context,
    SystemIntegrationConfiguration configuration,
    NoCallTimeAppliedForces no_call_time_applied_forces) try
    : implementation_(std::make_unique<Implementation>(
          std::move(configuration), system, plan, accepted_context,
          no_call_time_applied_forces)) {}
    catch (const internal::CoordinateIntegrationFailure& failure) {
        internal::RethrowCoordinateNumericalFailure(failure);
    }

SystemContinuousStateAdvancer::~SystemContinuousStateAdvancer() = default;

std::optional<WheelRailContactTimings>
SystemContinuousStateAdvancer::wheel_rail_contact_timings() const {
    return implementation_->ContactTimings();
}

EffectiveIntegrationSettings SystemContinuousStateAdvancer::effective_settings() const {
    return implementation_->Settings();
}

std::string_view SystemContinuousStateAdvancer::method_identifier() const noexcept {
    return implementation_->MethodIdentifier();
}

void SystemContinuousStateAdvancer::AdvanceTo(double target_time_seconds) {
    try { implementation_->AdvanceTo(target_time_seconds); }
    catch (const internal::CoordinateIntegrationFailure& failure) {
        internal::RethrowCoordinateNumericalFailure(failure);
    }
}

Eigen::MatrixXd
SystemContinuousStateAdvancer::AdvanceToWithDenseStateSamples(
    double target_time_seconds,
    std::span<const double> sample_times_seconds,
    const std::function<void(double)>& on_accepted_step) {
    try {
        return implementation_->AdvanceToWithDenseStateSamples(
            target_time_seconds, sample_times_seconds, on_accepted_step);
    } catch (const internal::CoordinateIntegrationFailure& failure) {
        internal::RethrowCoordinateNumericalFailure(failure);
    }
}

ContinuousStateIntegrationStatistics
SystemContinuousStateAdvancer::integration_statistics() const {
    return implementation_->Statistics();
}

void SystemContinuousStateAdvancer::SynchronizeAfterAcceptedContextChange() {
    Synchronize(false);
}

void SystemContinuousStateAdvancer::SynchronizeAfterAcceptedContextChange(HeldTorqueControlTick) {
    Synchronize(true);
}

void SystemContinuousStateAdvancer::Synchronize(bool held_torque_tick) {
    try { implementation_->SynchronizeAfterAcceptedContextChange(held_torque_tick); }
    catch (const internal::CoordinateIntegrationFailure& failure) {
        internal::RethrowCoordinateNumericalFailure(failure);
    }
}

}  // namespace orvd::integrators
