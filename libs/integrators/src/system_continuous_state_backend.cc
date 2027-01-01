#include "system_continuous_state_backend.h"

#include <memory>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "cvode_continuous_state_advancer.h"
#include "evaluation_worker_count.h"
#include "orvd/system_assembly/compiled_system_plan.h"
#include "orvd/system_assembly/system_instance.h"

#include "radau5_continuous_state_advancer.h"
#include "newmark_continuous_state_advancer.h"
#include "zhai_continuous_state_advancer.h"
#include "system_coordinate_problem.h"
#include "system_derivative_batch.h"

namespace orvd::integrators::internal {
namespace {

// In coordinate form [q,s,z]' = [s,b,g]. Each worker has its own mappings
// between coordinate rates and generalized velocities.
class CoordinateRhs final : public ContinuousStateRhs {
   public:
    CoordinateRhs(const system_assembly::SystemInstance& system,
                  const system_assembly::CompiledSystemPlan& plan,
                  system_assembly::SystemRuntimeContext& context, NoCallTimeAppliedForces forces)
        : problem_(system, plan, context, forces) {}

    [[nodiscard]] int continuous_state_size() const override {
        return 2 * problem_.coordinate_size() + problem_.internal_state_size();
    }

    void CalcTimeDerivatives(double time, const Eigen::Ref<const Eigen::VectorXd>& state,
                             Eigen::Ref<Eigen::VectorXd> derivatives) override {
        const int nq = problem_.coordinate_size();
        const int nz = problem_.internal_state_size();
        const auto s = state.segment(nq, nq);
        problem_.Evaluate(time, state.head(nq), s, state.tail(nz),
                          derivatives.segment(nq, nq), derivatives.tail(nz));
        derivatives.head(nq) = s;
    }

   private:
    SystemCoordinateProblem problem_;
};

template <class Rhs = SystemRhsBridge>
std::unique_ptr<SystemDerivativeBatch> MakeDerivativeBatch(
    const system_assembly::SystemInstance& system,
    const system_assembly::CompiledSystemPlan& plan,
    const system_assembly::SystemRuntimeContext& candidate,
    NoCallTimeAppliedForces forces, int columns, auto make_context,
    std::unique_ptr<system_assembly::SystemRuntimeContext> baseline = nullptr) {
    const int count = multibody_runtime::internal::EvaluationWorkerCount(
        candidate.core_count(), columns);
    if (count == 0 || (count == 1 && !baseline)) return nullptr;
    const auto make_worker = [&](auto context) {
        auto rhs = std::make_unique<Rhs>(system, plan, *context, forces);
        return SystemDerivativeBatch::Worker{std::move(context), std::move(rhs)};
    };
    std::vector<SystemDerivativeBatch::Worker> workers;
    workers.reserve(static_cast<std::size_t>(count));
    for (int index = 0; index < count; ++index) workers.push_back(make_worker(make_context()));
    std::optional<SystemDerivativeBatch::Worker> separate;
    if (baseline) separate = make_worker(std::move(baseline));
    return std::make_unique<SystemDerivativeBatch>(
        system, plan, candidate, std::move(workers), std::move(separate));
}

template <class Configuration, int Order>
struct CvodeRuntime final {
    static constexpr auto kIdentifier =
        Order == 2 ? method_words::kCvodeBdf2 : method_words::kCvodeBdf5;

    CvodeRuntime(const system_assembly::SystemInstance& system,
                 const system_assembly::CompiledSystemPlan& plan,
                 system_assembly::SystemRuntimeContext& candidate,
                 const system_assembly::SystemRuntimeContext& accepted,
                 const Eigen::VectorXd& initial, Configuration configuration,
                 NoCallTimeAppliedForces forces)
        : rhs(system, plan, candidate, forces) {
        rhs.SynchronizeContextLocalDataFrom(accepted);
        const auto make_context = [&] {
            return system.CreateFiniteDifferenceRuntimeContext(candidate.time_seconds());
        };
        // Both sides of the difference must use the same method, even with one worker.
        const bool distinct = system.uses_distinct_finite_difference_method();
        batch = MakeDerivativeBatch(system, plan, candidate, forces, system.continuous_state_size(),
                                    make_context, distinct ? make_context() : nullptr);
        int reuse_ticks = 0;
        if constexpr (Order == 2) reuse_ticks = configuration.maximum_jacobian_reuse_control_ticks;
        advancer = std::make_unique<CvodeContinuousStateAdvancer>(
            rhs, accepted.time_seconds(), initial,
            std::move(configuration.tolerances),
            Order == 2 ? MaximumBdfOrder::kSecond : MaximumBdfOrder::kFifth,
            configuration.jacobian_increment_rule, reuse_ticks);
        if (batch) {
            DenseFiniteDifferenceJacobianRegistration::Attach(*advancer, *batch);
        }
        if (advancer->configured_maximum_bdf_order() != Order) {
            throw std::logic_error("system integration backend: CVODE recipe identity mismatch");
        }
    }

    void SynchronizeContextLocalDataFrom(
        const system_assembly::SystemRuntimeContext& accepted) {
        rhs.SynchronizeContextLocalDataFrom(accepted);
        if (batch) batch->SynchronizeContextLocalDataFrom(accepted);
    }
    void NotifyStepHistoryUpdate() noexcept {}

    // Borrowers are destroyed first; the enclosing object never moves.
    SystemRhsBridge rhs;
    std::unique_ptr<SystemDerivativeBatch> batch;
    std::unique_ptr<CvodeContinuousStateAdvancer> advancer;
};
using CvodeBdf2Runtime = CvodeRuntime<CvodeBdf2Configuration, 2>;
using CvodeBdf5Runtime = CvodeRuntime<CvodeBdf5Configuration, 5>;

struct Radau5Runtime final {
    static constexpr std::string_view kIdentifier = method_words::kRadau5;
    Radau5Runtime(const system_assembly::SystemInstance& system,
                  const system_assembly::CompiledSystemPlan& plan,
                  system_assembly::SystemRuntimeContext& candidate,
                  const system_assembly::SystemRuntimeContext& accepted,
                  const Eigen::VectorXd& initial, Radau5Configuration configuration,
                  NoCallTimeAppliedForces forces)
        : rhs(system, plan, candidate, forces) {
        rhs.SynchronizeContextLocalDataFrom(accepted);
        batch = MakeDerivativeBatch(
            system, plan, candidate, forces, system.continuous_state_size(),
            [&] { return system.CreateDefaultRuntimeContext(candidate.time_seconds()); });
        advancer = std::make_unique<Radau5ContinuousStateAdvancer>(
            rhs, accepted.time_seconds(), initial, std::move(configuration.tolerances),
            batch.get());
    }
    void SynchronizeContextLocalDataFrom(
        const system_assembly::SystemRuntimeContext& accepted) {
        rhs.SynchronizeContextLocalDataFrom(accepted);
        if (batch) batch->SynchronizeContextLocalDataFrom(accepted);
    }
    void NotifyStepHistoryUpdate() noexcept {
        advancer->InvalidateLinearizationAfterNumericalRhsHistoryChange();
    }
    SystemRhsBridge rhs;
    std::unique_ptr<SystemDerivativeBatch> batch;
    std::unique_ptr<Radau5ContinuousStateAdvancer> advancer;
};

template <class Configuration, class Advancer>
struct CoordinateRuntime final {
    static constexpr std::string_view kIdentifier =
        std::is_same_v<Configuration, NewmarkConfiguration> ? method_words::kNewmark : method_words::kZhai;
    CoordinateRuntime(const system_assembly::SystemInstance& system,
                      const system_assembly::CompiledSystemPlan& plan,
                      system_assembly::SystemRuntimeContext& candidate,
                      const system_assembly::SystemRuntimeContext& accepted,
                      const Eigen::VectorXd& initial, Configuration configuration,
                      NoCallTimeAppliedForces forces)
        : batch(PrepareTrial(system, plan, candidate, accepted, forces)),
          problem(system, plan, candidate, forces, batch.get()) {
        advancer = std::make_unique<Advancer>(
            problem, accepted.time_seconds(), initial, std::move(configuration));
    }
    static std::unique_ptr<SystemDerivativeBatch> PrepareTrial(
        const system_assembly::SystemInstance& system,
        const system_assembly::CompiledSystemPlan& plan,
        system_assembly::SystemRuntimeContext& candidate,
        const system_assembly::SystemRuntimeContext& accepted, NoCallTimeAppliedForces forces) {
        // Both the workers and the initial evaluation must see the accepted inputs.
        system.CopyContextLocalData(accepted, candidate);
        if constexpr (std::is_same_v<Configuration, NewmarkConfiguration>) {
            const int columns = system.generalized_positions_state_range().size() +
                                system.internal_state_range().size();
            return MakeDerivativeBatch<CoordinateRhs>(
                system, plan, candidate, forces, columns,
                [&] { return system.CreateDefaultRuntimeContext(candidate.time_seconds()); });
        }
        return nullptr;
    }
    void SynchronizeContextLocalDataFrom(
        const system_assembly::SystemRuntimeContext& accepted) {
        problem.SynchronizeContextLocalDataFrom(accepted);
        if (batch) batch->SynchronizeContextLocalDataFrom(accepted);
    }
    void NotifyStepHistoryUpdate() noexcept {
        // At the same endpoint B/G remain valid. Keep the Zhai history.
        // External changes require explicit synchronization.
    }
    std::unique_ptr<SystemDerivativeBatch> batch;
    SystemCoordinateProblem problem;
    std::unique_ptr<Advancer> advancer;
};
using NewmarkRuntime = CoordinateRuntime<NewmarkConfiguration, NewmarkContinuousStateAdvancer>;
using ZhaiRuntime = CoordinateRuntime<ZhaiConfiguration, ZhaiContinuousStateAdvancer>;

using ConcreteRuntime = std::variant<std::unique_ptr<CvodeBdf2Runtime>,
    std::unique_ptr<CvodeBdf5Runtime>, std::unique_ptr<Radau5Runtime>,
    std::unique_ptr<NewmarkRuntime>, std::unique_ptr<ZhaiRuntime>>;

ConcreteRuntime MakeRuntime(
    SystemIntegrationMethodConfiguration method,
    const system_assembly::SystemInstance& system,
    const system_assembly::CompiledSystemPlan& plan,
    system_assembly::SystemRuntimeContext& candidate,
    const system_assembly::SystemRuntimeContext& accepted,
    const Eigen::VectorXd& initial, NoCallTimeAppliedForces forces) {
    return std::visit([&](auto&& configuration) -> ConcreteRuntime {
        using Configuration = std::decay_t<decltype(configuration)>;
        using Runtime = std::conditional_t<std::is_same_v<Configuration, CvodeBdf2Configuration>,
            CvodeBdf2Runtime,
            std::conditional_t<std::is_same_v<Configuration, CvodeBdf5Configuration>,
                CvodeBdf5Runtime,
                std::conditional_t<std::is_same_v<Configuration, Radau5Configuration>,
                    Radau5Runtime,
                    std::conditional_t<std::is_same_v<Configuration, NewmarkConfiguration>,
                        NewmarkRuntime, ZhaiRuntime>>>>;
        static_assert(std::is_same_v<Configuration, CvodeBdf2Configuration> ||
                      std::is_same_v<Configuration, CvodeBdf5Configuration> ||
                      std::is_same_v<Configuration, Radau5Configuration> ||
                      std::is_same_v<Configuration, NewmarkConfiguration> ||
                      std::is_same_v<Configuration, ZhaiConfiguration>);
        return std::make_unique<Runtime>(system, plan, candidate, accepted, initial,
                                         std::move(configuration), forces);
    }, std::move(method));
}

}  // namespace

class SystemContinuousStateBackend::Implementation final {
   public:
    Implementation(SystemIntegrationMethodConfiguration configuration,
                   const system_assembly::SystemInstance& system,
                   const system_assembly::CompiledSystemPlan& plan,
                   system_assembly::SystemRuntimeContext& candidate,
                   const system_assembly::SystemRuntimeContext& accepted,
                   const Eigen::VectorXd& initial, NoCallTimeAppliedForces forces)
        : candidate_(&candidate),
          runtime_(MakeRuntime(std::move(configuration), system, plan, candidate,
                               accepted, initial, forces)) {}

    ContinuousStateAdvancer& advancer() {
        return std::visit([](auto& runtime) -> ContinuousStateAdvancer& {
            return *runtime->advancer;
        }, runtime_);
    }
    const ContinuousStateAdvancer& advancer() const {
        return std::visit([](const auto& runtime) -> const ContinuousStateAdvancer& {
            return *runtime->advancer;
        }, runtime_);
    }
    ContinuousStateIntegrationStatistics integration_statistics() const {
        return std::visit([&](const auto& runtime) {
            auto work = runtime->advancer->integration_statistics();
            work.peak_contact_worker_count = candidate_->peak_contact_worker_count();
            if (work.jacobian_evaluation_count > work.previous_tick_jacobian_reuse_count) {
                work.peak_jacobian_worker_count = 1;
                if (runtime->batch) runtime->batch->IncludeWorkerCounts(work);
            }
            return work;
        }, runtime_);
    }
    EffectiveMethodSettings effective_settings() const {
        return std::visit([](const auto& runtime) -> EffectiveMethodSettings {
            return runtime->advancer->effective_settings();
        }, runtime_);
    }

    std::string_view method_identifier() const noexcept {
        return std::visit([](const auto& runtime) {
            return std::remove_reference_t<decltype(*runtime)>::kIdentifier;
        }, runtime_);
    }
    std::optional<WheelRailContactTimings::ParallelJacobian> parallel_jacobian_timings() const {
        return std::visit(
            [](const auto& runtime) -> std::optional<WheelRailContactTimings::ParallelJacobian> {
                if (runtime->batch) return runtime->batch->timings();
                return std::nullopt;
            }, runtime_);
    }
    void SynchronizeContextLocalDataFrom(
        const system_assembly::SystemRuntimeContext& accepted) {
        std::visit([&](auto& runtime) { runtime->SynchronizeContextLocalDataFrom(accepted); }, runtime_);
    }
    bool has_fresh_jacobian() const {
        const auto* bdf2 = std::get_if<std::unique_ptr<CvodeBdf2Runtime>>(&runtime_);
        return bdf2 && (*bdf2)->advancer->has_fresh_jacobian();
    }
    void ReinitializeForHeldTorqueTick(double time, const Eigen::VectorXd& state) {
        std::get<std::unique_ptr<CvodeBdf2Runtime>>(runtime_)->advancer
            ->ReinitializeForHeldTorqueTick(time, state);
    }
    void NotifyStepHistoryUpdate() {
        std::visit([](auto& runtime) { runtime->NotifyStepHistoryUpdate(); }, runtime_);
    }

   private:
    const system_assembly::SystemRuntimeContext* candidate_;
    ConcreteRuntime runtime_;
};

SystemContinuousStateBackend::SystemContinuousStateBackend(
    SystemIntegrationMethodConfiguration configuration,
    const system_assembly::SystemInstance& system,
    const system_assembly::CompiledSystemPlan& plan,
    system_assembly::SystemRuntimeContext& candidate_context,
    const system_assembly::SystemRuntimeContext& accepted_context,
    const Eigen::VectorXd& initial_continuous_state,
    NoCallTimeAppliedForces no_call_time_applied_forces)
    : implementation_(std::make_unique<Implementation>(
          std::move(configuration), system, plan, candidate_context, accepted_context,
          initial_continuous_state, no_call_time_applied_forces)) {}

SystemContinuousStateBackend::~SystemContinuousStateBackend() = default;

ContinuousStateAdvancer& SystemContinuousStateBackend::advancer() {
    return implementation_->advancer();
}

const ContinuousStateAdvancer& SystemContinuousStateBackend::advancer()
    const {
    return implementation_->advancer();
}

ContinuousStateIntegrationStatistics
SystemContinuousStateBackend::integration_statistics() const {
    return implementation_->integration_statistics();
}

EffectiveMethodSettings SystemContinuousStateBackend::effective_settings() const {
    return implementation_->effective_settings();
}

std::string_view SystemContinuousStateBackend::method_identifier() const noexcept {
    return implementation_->method_identifier();
}

std::optional<WheelRailContactTimings::ParallelJacobian>
SystemContinuousStateBackend::parallel_jacobian_timings() const {
    return implementation_->parallel_jacobian_timings();
}

void SystemContinuousStateBackend::SynchronizeContextLocalDataFrom(
    const system_assembly::SystemRuntimeContext& accepted_context) {
    implementation_->SynchronizeContextLocalDataFrom(accepted_context);
}

bool SystemContinuousStateBackend::has_fresh_jacobian() const {
    return implementation_->has_fresh_jacobian();
}

void SystemContinuousStateBackend::ReinitializeForHeldTorqueTick(
    double time_seconds, const Eigen::VectorXd& state) {
    implementation_->ReinitializeForHeldTorqueTick(time_seconds, state);
}

void SystemContinuousStateBackend::NotifyStepHistoryUpdate() {
    implementation_->NotifyStepHistoryUpdate();
}

}  // namespace orvd::integrators::internal
