#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <stdexcept>

#include "configuration_identifier_validation.h"
#include "orvd/configuration/load_track_irregularity_field.h"

namespace orvd::configuration {
namespace {
using Row = std::vector<std::string>;

// Treat a quoted line break as field content; a doubled quote denotes one quote.
template <class ReadRow>
void ReadTable(std::string_view text, char delimiter, ReadRow read) {
    if (text.starts_with("\xef\xbb\xbf"))
        text.remove_prefix(3);
    Row row;
    std::string cell;
    bool quoted = false, closed = false;
    const auto next_cell = [&] {
        row.push_back(std::move(cell));
        cell.clear();
        closed = false;
    };
    std::size_t line = 1, record_line = 1;
    const auto next_row = [&] {
        next_cell();
        if (row.size() != 1 || !row[0].empty())
            read(row, record_line);
        row.clear();
    };
    for (std::size_t i = 0; i < text.size(); ++i) {
        const char ch = text[i];
        if (quoted) {
            if (ch == '\r' || (ch == '\n' && (i == 0 || text[i - 1] != '\r')))
                ++line;
            if (ch != '"')
                cell += ch;
            else if (i + 1 < text.size() && text[i + 1] == '"') {
                cell += '"';
                ++i;
            } else {
                quoted = false;
                closed = true;
            }
        } else if (ch == delimiter)
            next_cell();
        else if (ch == '\r' || ch == '\n') {
            if (ch == '\r' && i + 1 < text.size() && text[i + 1] == '\n')
                ++i;
            next_row();
            record_line = ++line;
        } else if (ch == '"' && cell.empty() && !closed)
            quoted = true;
        else if (closed || ch == '"')
            throw std::invalid_argument("unexpected character in quoted table field on line " +
                                        std::to_string(line));
        else
            cell += ch;
    }
    if (quoted)
        throw std::invalid_argument("unclosed quoted table field on line " +
                                    std::to_string(record_line));
    if (!row.empty() || !cell.empty() || closed)
        next_row();
}

double Number(std::string_view text, const std::string& column, std::size_t row) {
    const auto first = text.find_first_not_of(" \t");
    if (first != text.npos)
        text = text.substr(first, text.find_last_not_of(" \t") - first + 1);
    if (text.starts_with('+') && !text.starts_with("+-"))
        text.remove_prefix(1);
    double result{};
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), result);
    if (error != std::errc{} || end != text.data() + text.size() || !std::isfinite(result))
        throw std::invalid_argument("column '" + column + "', row " + std::to_string(row) +
                                    " requires a finite number");
    return result;
}

void ReadSeries(IrregularitySeries& series, const DelimitedSeriesMapping& map) {
    auto suffix = std::filesystem::path(map.filename).extension().string();
    std::ranges::transform(suffix, suffix.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (suffix != ".csv" && suffix != ".tsv")
        throw std::invalid_argument("select a comma-separated .csv or tab-separated .tsv file");
    std::size_t columns = 0, station = 0, value = 0;
    ReadTable(map.text, suffix == ".csv" ? ',' : '\t', [&](const Row& row, std::size_t row_number) {
        if (columns == 0) {
            columns = row.size();
            const auto index = [&](const std::string& name) {
                if (name.empty() || std::ranges::count(row, name) != 1)
                    throw std::invalid_argument("table must contain exactly one column named '" +
                                                name + "'");
                return static_cast<std::size_t>(std::ranges::find(row, name) - row.begin());
            };
            station = index(map.station_column);
            value = index(map.value_column);
            return;
        }
        if (row.size() != columns)
            throw std::invalid_argument("row " + std::to_string(row_number) +
                                        " has a different number of columns than the header");
        if (row[station].empty() && row[value].empty())
            return;
        series.stations.push_back(Number(row[station], map.station_column, row_number));
        series.values.push_back(Number(row[value], map.value_column, row_number));
        if (series.stations.size() > 1 &&
            series.stations.back() <= series.stations[series.stations.size() - 2])
            throw std::invalid_argument("station must increase at row " +
                                        std::to_string(row_number));
    });
    if (series.stations.size() < 2)
        throw std::invalid_argument("at least two station/value pairs are required");
}
}  // namespace

TrackIrregularityData ImportDelimitedTrackIrregularity(
    std::string identifier, const std::array<std::optional<DelimitedSeriesMapping>, 4>& mappings) {
    internal::RequireConfigurationIdentifier(identifier, "track_irregularity_identifier",
                                             "track irregularity identifier");
    TrackIrregularityData data{.identifier = std::move(identifier)};
    for (std::size_t i = 0; i < mappings.size(); ++i) {
        const auto& spec = kIrregularityChannels[i];
        if (!mappings[i]) {
            if (spec.required)
                throw std::invalid_argument(std::string(spec.name) +
                                            " channel mapping is required");
            continue;
        }
        auto& series = data.channels[i];
        series.identifier = data.identifier + "_" + std::string(spec.name);
        try {
            ReadSeries(series, *mappings[i]);
        } catch (const std::invalid_argument& e) {
            throw std::invalid_argument(std::string(spec.name) + ": " + e.what());
        }
    }
    return data;
}
}  // namespace orvd::configuration
