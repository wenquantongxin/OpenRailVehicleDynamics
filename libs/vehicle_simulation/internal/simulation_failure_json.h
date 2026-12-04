#pragma once

#include <exception>
#include <filesystem>
#include <optional>

#include <nlohmann/json_fwd.hpp>

namespace orvd::vehicle_simulation {

struct IntegrationFailure;
std::optional<std::filesystem::path> RecordIntegrationFailure(
    const std::filesystem::path& output_directory, const IntegrationFailure& failure,
    nlohmann::json configuration);

// Records public numerical classifications and original non-numerical
// exception categories. Private core failures are translated by the library.
[[nodiscard]] nlohmann::json IntegrationFailureToJson(std::exception_ptr failure);

// Publish a complete failure record by renaming its temporary file.
void PublishFailureResult(const std::filesystem::path& output_directory,
                          nlohmann::json result);

}  // namespace orvd::vehicle_simulation
