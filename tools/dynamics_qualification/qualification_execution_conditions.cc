#include "qualification_execution_conditions.h"

#include <utility>

#include <nlohmann/json.hpp>
#include <omp.h>
#if defined(__linux__)
#include <sched.h>
#endif

#include "orvd/forces/wheel_rail_contact_force_plan.h"

namespace orvd::dynamics_qualification {

nlohmann::json CaptureExecutionConditions(
    const forces::WheelRailContactForcePlan& contact_plan) {
    const int maximum_threads = omp_get_max_threads();
    nlohmann::json affinity = nullptr;
#if defined(__linux__)
    cpu_set_t allowed;
    CPU_ZERO(&allowed);
    if (sched_getaffinity(0, sizeof(allowed), &allowed) == 0) {
        affinity = nlohmann::json::array();
        for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu) {
            if (CPU_ISSET(cpu, &allowed)) affinity.push_back(cpu);
        }
    }
#endif
    return {{"openmp_runtime_maximum_threads", maximum_threads},
            {"openmp_dynamic_teams_enabled", omp_get_dynamic() != 0},
            {"contact_batch_worker_cap", contact_plan.maximum_worker_count()},
            {"contact_batch_requested_worker_count",
             contact_plan.requested_worker_count()},
            {"cpu_affinity_at_start", std::move(affinity)}};
}

}  // namespace orvd::dynamics_qualification
