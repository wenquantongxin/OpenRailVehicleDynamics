#pragma once

#include <compare>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <ios>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "orvd/vehicle_simulation/simulation_result_curves.h"

namespace orvd::vehicle_simulation::internal {

struct ResultRowKey {
    std::string object;
    std::optional<int> patch_ordinal;
    std::string joint_name{};
    auto operator<=>(const ResultRowKey&) const = default;
};

struct ResultColumnSelection {
    std::size_t column;
    ResultRowKey row;
};

class ResultTableIndex {
  public:
    explicit ResultTableIndex(std::filesystem::path path);

    const std::vector<std::string>& columns() const { return columns_; }
    const std::set<ResultRowKey>& row_keys() const { return row_keys_; }
    // Set while indexing all samples, before any time selection or reduction for display.
    bool EverNonUnique(const ResultRowKey& row, std::string_view flag) const;
    std::vector<SampledResultCurve> ReadWindow(std::span<const ResultColumnSelection> selections,
                                               std::int64_t start_nanoseconds, std::int64_t end_nanoseconds,
                                               std::size_t pixel_width) const;
    std::vector<std::optional<double>> ReadSample(std::span<const ResultColumnSelection> selections,
                                                  std::int64_t time_nanoseconds) const;

  private:
    template <typename Visitor>
    void VisitValues(std::span<const ResultColumnSelection> selections, std::int64_t start_nanoseconds,
                     std::int64_t end_nanoseconds, Visitor visit) const;

    struct FrameAnchor {
        std::int64_t time_nanoseconds;
        std::streamoff offset;
    };
    std::filesystem::path path_;
    std::vector<std::string> columns_;
    std::size_t sample_column_;
    std::size_t time_column_;
    std::optional<std::size_t> object_column_;
    std::optional<std::size_t> ordinal_column_;
    std::optional<std::size_t> joint_column_;
    std::set<ResultRowKey> row_keys_;
    std::map<ResultRowKey, std::set<std::string, std::less<>>> non_unique_;
    std::vector<FrameAnchor> anchors_;
};

}  // namespace orvd::vehicle_simulation::internal
