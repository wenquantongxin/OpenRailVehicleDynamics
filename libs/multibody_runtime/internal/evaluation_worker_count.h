#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>

#include <omp.h>

namespace orvd::multibody_runtime::internal {

// Resolve the project's limit once, before the run creates its worker contexts.
[[nodiscard]] inline std::optional<std::uint64_t> AvailableCoreCount(
    std::optional<std::uint64_t> core_count) {
    if (!core_count) return std::nullopt;
    return std::min<std::uint64_t>(*core_count, omp_get_num_procs());
}

// Library calls without a project inherit the calling thread's OpenMP setting.
// A batch inside another parallel batch stays on the calling worker.
[[nodiscard]] inline int EvaluationWorkerCount(std::optional<std::uint64_t> core_count,
                                                std::size_t task_count) {
    if (omp_in_parallel()) return 1;
    const std::uint64_t requested = core_count ? *core_count : omp_get_max_threads();
    return static_cast<int>(std::min<std::uint64_t>(requested, task_count));
}

}  // namespace orvd::multibody_runtime::internal
