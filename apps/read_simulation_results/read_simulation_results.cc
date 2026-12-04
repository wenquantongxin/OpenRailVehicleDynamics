// One JSON exchange per line; EOF closes the reader. All three commands take
// result_directory. open_result gives the time bounds and available tables.
// list_channels gives the channel order for a table. read_curves returns each
// selected channel in request order, with [time_nanoseconds, value] per point.
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "orvd/vehicle_simulation/simulation_result_curves.h"
#include "result_quantity_titles.h"

namespace {

using Json = nlohmann::json;
using orvd::read_simulation_results::kQuantityTitles;
using orvd::read_simulation_results::QuantityTitle;
using orvd::vehicle_simulation::ResultCurveChannel;
using orvd::vehicle_simulation::SimulationResultCurves;

struct OpenResult {
    explicit OpenResult(std::filesystem::path path) : directory(std::move(path)), curves(directory) {}
    std::filesystem::path directory;
    SimulationResultCurves curves;
};

Json DescribeChannel(const ResultCurveChannel& channel) {
    Json description{{"object", channel.object}, {"quantity", channel.quantity},
                     {"unit", channel.unit}, {"reference_frame", channel.reference_frame},
                     {"column_name", channel.column_name}, {"patch_ordinal", channel.patch_ordinal}};
    const auto* title = std::ranges::find(kQuantityTitles, channel.quantity, &QuantityTitle::quantity);
    if (title != std::end(kQuantityTitles)) {
        description["title"] = {{"en", title->english}, {"zh", title->chinese}};
    }
    return description;
}

Json QueryResult(const Json& request, std::optional<OpenResult>& opened) {
    const auto directory = request.at("result_directory").get<std::filesystem::path>();
    if (!opened || opened->directory != directory) {
        opened.emplace(directory);
    }
    auto& curves = opened->curves;
    const auto& command = request.at("command").get_ref<const std::string&>();
    if (command == "open_result") {
        return {{"start_time_nanoseconds", curves.start_time_nanoseconds()},
                {"terminal_time_nanoseconds", curves.terminal_time_nanoseconds()},
                {"tables", curves.tables()}};
    }
    if (command == "list_channels") {
        Json channels = Json::array();
        for (const auto& channel : curves.channels(request.at("table").get_ref<const std::string&>())) {
            channels.push_back(DescribeChannel(channel));
        }
        return {{"channels", std::move(channels)}};
    }
    if (command == "read_curves") {
        const auto sampled = curves.ReadWindow(request.at("table").get_ref<const std::string&>(),
            request.at("channel_indices").get<std::vector<std::size_t>>(),
            request.at("start_nanoseconds").get<std::int64_t>(),
            request.at("end_nanoseconds").get<std::int64_t>(),
            request.at("pixel_width").get<std::size_t>());
        Json selections = Json::array();
        for (const auto& curve : sampled) {
            Json segments = Json::array();
            for (const auto& segment : curve.segments) {
                Json points = Json::array();
                for (const auto& point : segment) {
                    points.push_back({point.time_nanoseconds, point.value});
                }
                segments.push_back(std::move(points));
            }
            selections.push_back({{"segments", std::move(segments)}});
        }
        return {{"curves", std::move(selections)}};
    }
    throw std::invalid_argument("unknown result command: " + command);
}

Json Respond(const std::string& line, std::optional<OpenResult>& opened) {
    Json id;
    try {
        const Json request = Json::parse(line);
        id = request.at("id");
        return {{"id", id}, {"ok", true}, {"revision", nullptr}, {"can_undo", nullptr},
                {"can_redo", nullptr}, {"has_unsaved_changes", nullptr},
                {"result", QueryResult(request, opened)}};
    } catch (const std::exception& error) {
        return {{"id", id}, {"ok", false},
                {"error", {{"subject", nullptr}, {"property", nullptr}, {"message", error.what()}}}};
    }
}

}  // namespace

int main() {
    std::optional<OpenResult> opened;
    std::string line;
    while (std::getline(std::cin, line)) {
        std::cout << Respond(line, opened).dump() << '\n' << std::flush;
    }
}
