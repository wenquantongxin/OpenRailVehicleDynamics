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
    : final_path_(std::move(final_path)), working_path_(final_path_) {
    if (std::filesystem::exists(final_path_)) {
        throw std::invalid_argument(
            "simulation output path '" + final_path_.string() +
            "' already exists");
    }

    working_path_ += ".partial";
    if (!std::filesystem::create_directory(working_path_)) {
        throw std::runtime_error(
            "simulation partial directory '" + working_path_.string() +
            "' could not be created");
    }
}

SimulationResultDirectory::~SimulationResultDirectory() {
    if (!published_) {
        std::error_code ignored;
        std::filesystem::remove_all(working_path_, ignored);
    }
}

void SimulationResultDirectory::Publish() {
    std::filesystem::rename(working_path_, final_path_);
    published_ = true;
}

}  // namespace orvd::vehicle_simulation
