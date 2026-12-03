#pragma once

#include <filesystem>
#include <fstream>

namespace orvd::vehicle_simulation {

// Open a text result with stream exceptions enabled through its explicit close.
[[nodiscard]] std::ofstream OpenSimulationResultFile(const std::filesystem::path& path);

// One unpublished simulation result directory.
//
// Construction creates a sibling `<final-name>.partial` directory. The caller
// writes and closes every file below `working_path()` and then calls Publish(),
// which performs one same-parent rename. A failed or abandoned instance removes
// only the partial directory it created. Existing partial and final paths are
// refused and are never removed or overwritten.
class SimulationResultDirectory final {
   public:
    explicit SimulationResultDirectory(
        std::filesystem::path final_path);
    ~SimulationResultDirectory();

    SimulationResultDirectory(const SimulationResultDirectory&) = delete;
    SimulationResultDirectory& operator=(
        const SimulationResultDirectory&) = delete;
    SimulationResultDirectory(SimulationResultDirectory&&) = delete;
    SimulationResultDirectory& operator=(SimulationResultDirectory&&) =
        delete;

    [[nodiscard]] const std::filesystem::path& final_path() const noexcept {
        return final_path_;
    }
    [[nodiscard]] const std::filesystem::path& working_path() const noexcept {
        return working_path_;
    }
    [[nodiscard]] bool published() const noexcept { return published_; }

    void Publish();

   private:
    std::filesystem::path final_path_;
    std::filesystem::path working_path_;
    bool owns_working_directory_{false};
    bool published_{false};
};

}  // namespace orvd::vehicle_simulation
