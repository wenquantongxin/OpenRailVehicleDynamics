#pragma once

namespace orvd::integrators::internal {

// The RHS signature is shared by ordinary evaluations and differences. Only
// diagnostics read this flag. Each worker restores its caller's scope on exit.
class JacobianEvaluation final {
   public:
    JacobianEvaluation() : previous_(active_) { active_ = true; }
    ~JacobianEvaluation() { active_ = previous_; }
    JacobianEvaluation(const JacobianEvaluation&) = delete;
    JacobianEvaluation& operator=(const JacobianEvaluation&) = delete;

    [[nodiscard]] static bool active() noexcept { return active_; }

   private:
    static inline thread_local bool active_{false};
    bool previous_;
};

}  // namespace orvd::integrators::internal
