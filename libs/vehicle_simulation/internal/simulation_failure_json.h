#pragma once

#include <exception>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>

#include <nlohmann/json_fwd.hpp>

namespace orvd::vehicle_simulation {

struct IntegrationFailure;
void RecordIntegrationFailure(const std::filesystem::path& output_directory,
                              const IntegrationFailure& failure,
                              const std::function<nlohmann::json()>& configuration);

// Records public numerical classifications and original non-numerical
// exception categories. Private core failures are translated by the library.
[[nodiscard]] nlohmann::json IntegrationFailureToJson(std::exception_ptr failure);

// Publish an object with status FAILED, through an exclusively owned temporary
// directory and an atomic no-replace hard link. Existing paths are never
// overwritten. Filesystems without hard-link support report an I/O failure.
void PublishFailureResult(const std::filesystem::path& output_directory,
                          const nlohmann::json& payload);

// Intended for a runner's catch block: nullopt means published; a populated
// string describes the secondary write failure (possibly empty under memory
// pressure). The caller retains and rethrows its original exception.
[[nodiscard]] std::optional<std::string> TryPublishFailureResult(
    const std::filesystem::path& output_directory,
    const std::function<nlohmann::json()>& make_payload) noexcept;

}  // namespace orvd::vehicle_simulation
