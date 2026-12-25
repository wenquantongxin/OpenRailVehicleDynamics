#include "result_table_index.h"

#include <algorithm>
#include <charconv>
#include <fstream>
#include <iterator>
#include <map>
#include <stdexcept>
#include <string_view>
#include <tuple>
#include <utility>

#include "simulation_result_columns.h"

namespace orvd::vehicle_simulation::internal {
namespace {

std::ifstream OpenTable(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input)
        throw std::runtime_error("could not open result table '" + path.string() + "'");
    input.exceptions(std::ios::badbit);
    return input;
}

// Keep only the prefix needed for indexing or reading the requested columns.
void SplitColumns(std::string_view line, std::size_t count, std::vector<std::string_view>& fields) {
    if (line.ends_with('\r'))
        line.remove_suffix(1);
    fields.clear();
    while (fields.size() < count) {
        const auto tab = line.find('\t');
        fields.push_back(line.substr(0, tab));
        if (tab == line.npos)
            break;
        line.remove_prefix(tab + 1);
    }
}

template <typename Number>
Number ReadNumber(std::string_view text) {
    Number value;
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (error != std::errc{} || end != text.data() + text.size())
        throw std::invalid_argument("invalid result table number '" + std::string(text) + "'");
    return value;
}

using RowIdentity = std::tuple<std::string_view, std::optional<int>, std::string_view>;

RowIdentity IdentifyRow(const std::vector<std::string_view>& fields,
                        std::optional<std::size_t> object, std::optional<std::size_t> ordinal,
                        std::optional<std::size_t> joint) {
    return {object ? fields.at(*object) : std::string_view{},
            ordinal ? std::optional(ReadNumber<int>(fields.at(*ordinal))) : std::nullopt,
            joint ? fields.at(*joint) : std::string_view{}};
}

struct PixelExtrema {
    std::size_t pixel;
    ResultCurvePoint minimum;
    ResultCurvePoint maximum;
};

// Keep a bounded raw alternative until the trace has more samples than pixels.
// Extrema are accumulated per uninterrupted segment, even inside the same pixel.
class WindowCurve {
  public:
    void Append(std::uint64_t sample, ResultCurvePoint point, std::size_t pixel, std::size_t width) {
        const bool new_segment = !previous_sample_ || sample != *previous_sample_ + 1;
        if (sample_count_ < width) {
            if (new_segment)
                raw_.segments.emplace_back();
            raw_.segments.back().push_back(point);
        } else if (sample_count_ == width) {
            raw_.segments.clear();
        }
        ++sample_count_;
        if (new_segment || extrema_->pixel != pixel) {
            if (extrema_) {
                KeepExtrema();
                if (new_segment)
                    Keep(last_);
            }
            if (new_segment)
                reduced_.segments.emplace_back().push_back(point);
            extrema_ = PixelExtrema{pixel, point, point};
        } else {
            if (point.value < extrema_->minimum.value)
                extrema_->minimum = point;
            if (point.value > extrema_->maximum.value)
                extrema_->maximum = point;
        }
        last_ = point;
        previous_sample_ = sample;
    }

    SampledResultCurve Finish() {
        if (!raw_.segments.empty())
            return std::move(raw_);
        if (extrema_) {
            KeepExtrema();
            Keep(last_);
        }
        return std::move(reduced_);
    }

  private:
    void Keep(ResultCurvePoint point) {
        auto& segment = reduced_.segments.back();
        if (segment.back().time_nanoseconds != point.time_nanoseconds)
            segment.push_back(point);
    }

    void KeepExtrema() {
        auto first = extrema_->minimum;
        auto second = extrema_->maximum;
        if (second.time_nanoseconds < first.time_nanoseconds)
            std::swap(first, second);
        Keep(first);
        Keep(second);
    }

    std::size_t sample_count_{};
    std::optional<std::uint64_t> previous_sample_;
    std::optional<PixelExtrema> extrema_;
    ResultCurvePoint last_{};
    SampledResultCurve raw_;
    SampledResultCurve reduced_;
};

}  // namespace

ResultTableIndex::ResultTableIndex(std::filesystem::path path) : path_(std::move(path)) {
    auto input = OpenTable(path_);
    std::string line;
    std::vector<std::string_view> fields;
    std::getline(input, line);
    SplitColumns(line, line.size() + 1, fields);
    columns_.assign(fields.begin(), fields.end());
    const auto column = [&](std::string_view name) -> std::optional<std::size_t> {
        auto found = std::ranges::find(columns_, name);
        if (found == columns_.end())
            return std::nullopt;
        return static_cast<std::size_t>(found - columns_.begin());
    };
    sample_column_ = column(kObservationJoinKey[0]).value();
    time_column_ = column(kObservationJoinKey[1]).value();
    object_column_ = column(kElementNameColumn);
    if (!object_column_)
        object_column_ = column(kInterfaceNameColumn);
    ordinal_column_ = column(kPatchOrdinalColumn);
    joint_column_ = column(kJointNameColumn);

    auto prefix = 1 + std::max({sample_column_, time_column_, object_column_.value_or(0),
                                 ordinal_column_.value_or(0), joint_column_.value_or(0)});
    std::vector<std::size_t> flags;
    for (std::size_t i = 0; i < columns_.size(); ++i) {
        if (columns_[i].ends_with("_unique")) {
            flags.push_back(i);
            prefix = std::max(prefix, i + 1);
        }
    }
    std::size_t frame_count = 0;
    std::optional<std::uint64_t> previous;
    constexpr std::size_t frames_per_anchor = 256;
    for (std::streamoff offset = input.tellg(); std::getline(input, line);
         offset += static_cast<std::streamoff>(line.size()) + 1) {
        SplitColumns(line, prefix, fields);
        const auto sample = ReadNumber<std::uint64_t>(fields.at(sample_column_));
        if (sample != previous) {
            if (frame_count % frames_per_anchor == 0)
                anchors_.push_back({ReadNumber<std::int64_t>(fields.at(time_column_)), offset});
            ++frame_count;
            previous = sample;
        }
        if (object_column_) {
            const auto [object, ordinal, joint] =
                IdentifyRow(fields, object_column_, ordinal_column_, joint_column_);
            const auto& row =
                *row_keys_.insert({std::string(object), ordinal, std::string(joint)}).first;
            for (const auto flag : flags)
                if (fields.at(flag) == "0") non_unique_[row].insert(columns_[flag]);
        }
    }
}

bool ResultTableIndex::EverNonUnique(const ResultRowKey& row, std::string_view flag) const {
    const auto found = non_unique_.find(row);
    return found != non_unique_.end() && found->second.contains(flag);
}

template <typename Visitor>
void ResultTableIndex::VisitValues(
    std::span<const ResultColumnSelection> selections, std::int64_t start_nanoseconds,
    std::int64_t end_nanoseconds, Visitor visit) const {
    if (anchors_.empty() || selections.empty())
        return;

    std::multimap<RowIdentity, std::size_t> by_object;
    auto last_column = std::max({sample_column_, time_column_, object_column_.value_or(0),
                                 ordinal_column_.value_or(0), joint_column_.value_or(0)});
    for (std::size_t index = 0; index < selections.size(); ++index) {
        const auto& selection = selections[index];
        const auto& row = selection.row;
        by_object.emplace(RowIdentity{row.object, row.patch_ordinal, row.joint_name}, index);
        last_column = std::max(last_column, selection.column);
    }
    const auto after = std::ranges::upper_bound(anchors_, start_nanoseconds, {}, &FrameAnchor::time_nanoseconds);
    auto input = OpenTable(path_);
    input.seekg((after == anchors_.begin() ? after : std::prev(after))->offset);
    std::string line;
    std::vector<std::string_view> fields;
    while (std::getline(input, line)) {
        SplitColumns(line, time_column_ + 1, fields);
        const auto time = ReadNumber<std::int64_t>(fields.at(time_column_));
        if (time < start_nanoseconds)
            continue;
        if (time > end_nanoseconds)
            break;
        SplitColumns(line, last_column + 1, fields);
        const auto sample = ReadNumber<std::uint64_t>(fields.at(sample_column_));
        const auto [begin, end] = by_object.equal_range(
            IdentifyRow(fields, object_column_, ordinal_column_, joint_column_));
        for (auto match = begin; match != end; ++match) {
            const auto index = match->second;
            visit(index, sample, ResultCurvePoint{time, ReadNumber<double>(fields.at(selections[index].column))});
        }
    }
}

std::vector<std::optional<double>> ResultTableIndex::ReadSample(
    std::span<const ResultColumnSelection> selections, std::int64_t time_nanoseconds) const {
    std::vector<std::optional<double>> values(selections.size());
    VisitValues(selections, time_nanoseconds, time_nanoseconds,
        [&](std::size_t index, std::uint64_t, ResultCurvePoint point) { values[index] = point.value; });
    return values;
}

std::vector<SampledResultCurve> ResultTableIndex::ReadWindow(
    std::span<const ResultColumnSelection> selections, std::int64_t start_nanoseconds,
    std::int64_t end_nanoseconds, std::size_t pixel_width) const {
    std::vector<WindowCurve> curves(selections.size());
    const auto start = static_cast<std::uint64_t>(start_nanoseconds);
    const auto duration = static_cast<std::uint64_t>(end_nanoseconds) - start;
    VisitValues(selections, start_nanoseconds, end_nanoseconds,
        [&](std::size_t index, std::uint64_t sample, ResultCurvePoint point) {
            const auto elapsed = static_cast<std::uint64_t>(point.time_nanoseconds) - start;
            const auto pixel = point.time_nanoseconds == end_nanoseconds ? pixel_width - 1 :
                static_cast<std::size_t>(static_cast<long double>(elapsed) * pixel_width / duration);
            curves[index].Append(sample, point, pixel, pixel_width);
        });
    std::vector<SampledResultCurve> result;
    for (auto& curve : curves)
        result.push_back(curve.Finish());
    return result;
}

}  // namespace orvd::vehicle_simulation::internal
