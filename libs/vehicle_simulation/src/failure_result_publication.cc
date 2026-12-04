#include "orvd/vehicle_simulation/simulation_failure_archive.h"

#include <fstream>
#include <stdexcept>
#include <system_error>
#include <utility>

#include <nlohmann/json.hpp>

#include "simulation_failure_json.h"

namespace orvd::vehicle_simulation {

namespace {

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
    return output_directory.parent_path() /
           (output_directory.filename().string() + ".failure_result.json");
}

std::filesystem::path FailureResultWorkingDirectory(const std::filesystem::path& failure_result) {
    return failure_result.parent_path() / (failure_result.filename().string() + ".partial");
}

void RequireFailureResultDestinationAvailable(const std::filesystem::path& output_directory) {
    const auto destination = FailureResultPath(output_directory);
    if (std::filesystem::exists(output_directory) || std::filesystem::exists(destination) ||
        std::filesystem::exists(FailureResultWorkingDirectory(destination))) {
        throw std::invalid_argument("simulation failure result: success or failure destination already exists");
    }
}

void PublishFailureResult(const std::filesystem::path& output_directory,
                          nlohmann::json result) {
    result["status"] = "FAILED";
    const std::string encoded = result.dump(2) + "\n";
    const auto destination = FailureResultPath(output_directory);
    OwnedFailureTemporaryDirectory temporary(FailureResultWorkingDirectory(destination));
    const auto temporary_file = temporary.path() / "failure_result.json";
    std::ofstream output;
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output.open(temporary_file, std::ios::binary);
    output.write(encoded.data(), static_cast<std::streamsize>(encoded.size()));
    output.close();
    std::filesystem::rename(temporary_file, destination);
}

}  // namespace orvd::vehicle_simulation
