#include "orvd/vehicle_simulation/simulation_result_directory.h"

#include <system_error>
#include <stdexcept>
#include <string>
#include <utility>

namespace orvd::vehicle_simulation {

std::ofstream OpenSimulationResultFile(const std::filesystem::path& path) {
    std::ofstream output;
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output.open(path);
    return output;
}

SimulationResultDirectory::SimulationResultDirectory(
    std::filesystem::path final_path)
    : final_path_(std::move(final_path)) {
    if (final_path_.empty() || final_path_.filename().empty()) {
        throw std::invalid_argument(
            "simulation output directory must name a final directory");
    }

    const std::filesystem::path parent = final_path_.has_parent_path()
                                             ? final_path_.parent_path()
                                             : std::filesystem::path(".");
    if (!std::filesystem::is_directory(parent)) {
        throw std::invalid_argument(
            "simulation output parent '" + parent.string() +
            "' is not an existing directory");
    }
    if (std::filesystem::exists(final_path_)) {
        throw std::invalid_argument(
            "simulation output path '" + final_path_.string() +
            "' already exists");
    }

    working_path_ = parent / (final_path_.filename().string() + ".partial");
    if (std::filesystem::exists(working_path_)) {
        throw std::invalid_argument(
            "simulation partial path '" + working_path_.string() +
            "' already exists");
    }
    if (!std::filesystem::create_directory(working_path_)) {
        throw std::runtime_error(
            "simulation partial directory '" + working_path_.string() +
            "' could not be created");
    }
    owns_working_directory_ = true;
}

SimulationResultDirectory::~SimulationResultDirectory() {
    if (owns_working_directory_ && !published_) {
        std::error_code ignored;
        std::filesystem::remove_all(working_path_, ignored);
    }
}

void SimulationResultDirectory::Publish() {
    if (published_ || !owns_working_directory_) {
        throw std::logic_error(
            "simulation output directory has already been published");
    }
    if (std::filesystem::exists(final_path_)) {
        throw std::runtime_error(
            "simulation output path '" + final_path_.string() +
            "' appeared before publication; it was not overwritten");
    }
    std::filesystem::rename(working_path_, final_path_);
    published_ = true;
    owns_working_directory_ = false;
}

}  // namespace orvd::vehicle_simulation
