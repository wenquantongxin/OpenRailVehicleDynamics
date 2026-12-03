#include "orvd/vehicle_simulation/simulation_failure_archive.h"

#include <cmath>
#include <fstream>
#include <stdexcept>
#include <system_error>
#include <utility>

#include <nlohmann/json.hpp>

#include "simulation_failure_json.h"

namespace orvd::vehicle_simulation {

namespace {

void RequireFiniteJson(const nlohmann::json& value) {
    if (value.is_number_float() && !std::isfinite(value.get<double>())) {
        throw std::invalid_argument("simulation failure result: non-finite JSON value");
    }
    if (value.is_object() || value.is_array()) {
        for (const auto& child : value) RequireFiniteJson(child);
    }
}

bool EntryExists(const std::filesystem::path& path) {
    return std::filesystem::exists(std::filesystem::symlink_status(path));
}

class OwnedFailureTemporaryDirectory final {
   public:
    explicit OwnedFailureTemporaryDirectory(std::filesystem::path path)
        : path_(std::move(path)) {
        if (!std::filesystem::create_directory(path_)) {
            throw std::runtime_error(
                "simulation failure result: temporary destination already exists");
        }
    }
    ~OwnedFailureTemporaryDirectory() noexcept {
        std::error_code ignored;
        std::filesystem::remove_all(path_, ignored);
    }
    OwnedFailureTemporaryDirectory(const OwnedFailureTemporaryDirectory&) = delete;
    OwnedFailureTemporaryDirectory& operator=(const OwnedFailureTemporaryDirectory&) = delete;
    [[nodiscard]] const std::filesystem::path& path() const noexcept { return path_; }

   private:
    std::filesystem::path path_;
};

}  // namespace

std::filesystem::path FailureResultPath(const std::filesystem::path& output_directory) {
    if (output_directory.empty() || output_directory.filename().empty() ||
        output_directory.filename() == "." || output_directory.filename() == "..") {
        throw std::invalid_argument("simulation failure result: output must name a directory");
    }
    return output_directory.parent_path() /
           (output_directory.filename().string() + ".failure_result.json");
}

std::filesystem::path FailureResultWorkingDirectory(const std::filesystem::path& failure_result) {
    return failure_result.parent_path() / (failure_result.filename().string() + ".partial");
}

void RequireFailureResultDestinationAvailable(const std::filesystem::path& output_directory) {
    const auto destination = FailureResultPath(output_directory);
    const auto parent = destination.has_parent_path() ? destination.parent_path() : std::filesystem::path(".");
    if (!std::filesystem::is_directory(parent)) {
        throw std::invalid_argument("simulation failure result: parent directory does not exist");
    }
    if (EntryExists(output_directory) || EntryExists(destination) ||
        EntryExists(FailureResultWorkingDirectory(destination))) {
        throw std::invalid_argument("simulation failure result: success or failure destination already exists");
    }
}

void PublishFailureResult(const std::filesystem::path& output_directory,
                          const nlohmann::json& payload) {
    static const nlohmann::json failed_status = "FAILED";
    if (!payload.is_object() ||
        (payload.contains("status") && payload.at("status") != failed_status)) {
        throw std::invalid_argument("simulation failure result: expected an object with status FAILED");
    }
    RequireFiniteJson(payload);
    nlohmann::json result = payload;
    result["status"] = failed_status;
    const std::string encoded = result.dump(2) + "\n";
    RequireFailureResultDestinationAvailable(output_directory);
    const auto destination = FailureResultPath(output_directory);
    OwnedFailureTemporaryDirectory temporary(FailureResultWorkingDirectory(destination));
    const auto temporary_file = temporary.path() / "failure_result.json";
    std::ofstream output;
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output.open(temporary_file, std::ios::binary);
    output.write(encoded.data(), static_cast<std::streamsize>(encoded.size()));
    output.close();
    // Unlike rename on POSIX, hard-link creation cannot replace an existing
    // file, even if another publisher created it after our preflight check.
    std::filesystem::create_hard_link(temporary_file, destination);
}

std::optional<std::string> TryPublishFailureResult(
    const std::filesystem::path& output_directory,
    const std::function<nlohmann::json()>& make_payload) noexcept {
    try {
        PublishFailureResult(output_directory, make_payload());
        return std::nullopt;
    } catch (const std::exception& error) {
        try { return std::string(error.what()); }
        catch (...) { return std::string{}; }
    } catch (...) {
        return std::string{};
    }
}

}  // namespace orvd::vehicle_simulation
