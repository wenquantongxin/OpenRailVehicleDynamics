#pragma once

#include <filesystem>
#include <functional>
#include <string>

namespace orvd::vehicle_simulation {

struct IntegrationFailure;

[[nodiscard]] std::filesystem::path FailureResultPath(
    const std::filesystem::path& output_directory);

[[nodiscard]] std::filesystem::path FailureResultWorkingDirectory(
    const std::filesystem::path& failure_result);

// The success directory and failure result must be absent. The success
// directory's sibling .partial may remain alive while a failure is recorded.
void RequireFailureResultDestinationAvailable(
    const std::filesystem::path& output_directory);

// Records a failed advance alongside its output directory. The input and method
// description is serialized only when publishing the failure record.
struct SimulationFailureArchive {
    std::filesystem::path output_directory;
    std::function<std::string()> serialize_configuration;
    void operator()(const IntegrationFailure& failure) const;
};

}  // namespace orvd::vehicle_simulation
