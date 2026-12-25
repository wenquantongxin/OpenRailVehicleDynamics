#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace orvd::vehicle_simulation {

struct ResultCurveChannel {
    std::string object;
    std::string quantity;
    std::string unit;
    std::string reference_frame;  // Empty for frame-independent scalars.
    std::string column_name;      // As written in the TSV header.
    std::optional<int> patch_ordinal;  // Within the interface at each sample.
    std::string joint_name{};     // For a coupling, which joint receives this load.
    bool non_unique_at_some_sample{};  // Over the entire result, independent of the plot window.
};

struct ResultCurvePoint {
    std::int64_t time_nanoseconds;
    double value;
};

struct SampledResultCurve {
    // Each segment covers consecutive samples of the same object and quantity.
    std::vector<std::vector<ResultCurvePoint>> segments;
};

struct ResultCurveSample {
    std::optional<std::int64_t> time_nanoseconds;
    std::vector<std::optional<double>> values;
};

// Reads one published simulation result independently of its source project.
// Tables are identified by filename and indexed in memory on first use.
class SimulationResultCurves final {
  public:
    explicit SimulationResultCurves(const std::filesystem::path& directory);
    ~SimulationResultCurves();

    [[nodiscard]] std::int64_t start_time_nanoseconds() const;
    [[nodiscard]] std::int64_t terminal_time_nanoseconds() const;
    [[nodiscard]] const std::vector<std::string>& tables() const;
    [[nodiscard]] const std::vector<ResultCurveChannel>& channels(std::string_view table);

    // Both endpoints are inclusive. Indices refer to channels(table); the reply
    // follows their requested order. A positive pixel width controls reduction
    // in dense windows. All returned points retain their recorded times.
    [[nodiscard]] std::vector<SampledResultCurve> ReadWindow(
        std::string_view table, std::span<const std::size_t> channel_indices,
        std::int64_t start_nanoseconds, std::int64_t end_nanoseconds, std::size_t pixel_width);

    // Read the latest output sample at or before the requested time. Before
    // the first output its time is empty. Missing channel values (such as
    // absent contact patches) are empty at the selected output time.
    [[nodiscard]] ResultCurveSample ReadSample(std::string_view table,
        std::span<const std::size_t> channel_indices, std::int64_t time_nanoseconds);

  private:
    class Catalogue;
    std::unique_ptr<Catalogue> catalogue_;
};

}  // namespace orvd::vehicle_simulation
