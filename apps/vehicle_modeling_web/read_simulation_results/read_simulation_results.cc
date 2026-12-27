// One JSON exchange per line; EOF closes the reader. Each command takes
// result_directory. open_result gives the time bounds, tables and scene availability.
// list_channels gives the channel order for a table. read_curves returns each
// selected channel in request order, with [time_nanoseconds, value] per point.
// read_sample returns the preceding or coincident output time and selected
// values at that time, using null for missing data.
// read_scene gives the static scene. read_scene_frames returns recorded frames
// in body slot order, starting with the frame current at the window's left edge.
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <iterator>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "orvd/scene_record/scene_record_reader.h"
#include "orvd/vehicle_simulation/simulation_result_curves.h"
#include "result_quantity_titles.h"

namespace {

using Json = nlohmann::json;
using orvd::scene_record::SceneRecordReader;
using orvd::read_simulation_results::kCouplingLoadTitles;
using orvd::read_simulation_results::kQuantityTitles;
using orvd::read_simulation_results::QuantityTitle;
using orvd::vehicle_simulation::ResultCurveChannel;
using orvd::vehicle_simulation::SimulationResultCurves;

struct OpenResult {
    explicit OpenResult(std::filesystem::path path)
        : directory(std::move(path)), curves(directory), scene_directory(directory / "scene_record") {}

    SceneRecordReader& OpenScene() {
        return scene ? *scene : scene.emplace(scene_directory);
    }

    std::filesystem::path directory;
    SimulationResultCurves curves;
    std::filesystem::path scene_directory;
    std::optional<SceneRecordReader> scene;
    std::optional<Json> static_scene;
};

Json DescribeChannel(const ResultCurveChannel& channel) {
    Json description{{"object", channel.object}, {"quantity", channel.quantity},
                     {"unit", channel.unit}, {"reference_frame", channel.reference_frame},
                     {"column_name", channel.column_name}, {"patch_ordinal", channel.patch_ordinal}};
    if (channel.non_unique_at_some_sample) description["non_unique_at_some_sample"] = true;
    std::span<const QuantityTitle> titles = kQuantityTitles;
    if (!channel.joint_name.empty()) {
        description["joint_name"] = channel.joint_name;
        titles = kCouplingLoadTitles;
    }
    const auto title = std::ranges::find(titles, channel.quantity, &QuantityTitle::quantity);
    if (title != titles.end()) {
        description["title"] = {{"en", title->english}, {"zh", title->chinese}};
    }
    return description;
}

Json DescribeFrame(const orvd::scene_observation::SceneFrame& frame) {
    Json bodies = Json::array();
    for (const auto& body : frame.bodies) {
        bodies.push_back({{"position_meters", body.position_meters},
                          {"orientation_wxyz", body.orientation_wxyz},
                          {"linear_velocity_meters_per_second", body.linear_velocity_meters_per_second},
                          {"angular_velocity_radians_per_second", body.angular_velocity_radians_per_second}});
    }
    return {{"sample_index", frame.identity.sample_index},
            {"time_nanoseconds", frame.identity.time_nanoseconds},
            {"time_seconds", frame.identity.time_seconds},
            {"bodies", std::move(bodies)}, {"wheel_spin_angles_radians", frame.wheel_spin_angles_radians}};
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
                {"tables", curves.tables()}, {"has_scene", std::filesystem::is_directory(opened->scene_directory)}};
    }
    if (command == "read_scene") {
        if (!opened->static_scene) {
            const auto& scene = opened->OpenScene();
            opened->static_scene = {{"frame_count", scene.frame_count()},
                {"description", Json::parse(orvd::scene_observation::EncodeSceneDescription(scene.description()))},
                {"assets", Json::parse(orvd::scene_record::EncodeInlineSceneAssets(scene.assets()))}};
        }
        return *opened->static_scene;
    }
    if (command == "read_scene_frames") {
        Json frames = Json::array();
        for (const auto& frame : opened->OpenScene().ReadFrames(
                 request.at("start_nanoseconds").get<std::int64_t>(),
                 request.at("end_nanoseconds").get<std::int64_t>())) {
            frames.push_back(DescribeFrame(frame));
        }
        return {{"frames", std::move(frames)}};
    }
    if (command == "list_channels") {
        Json channels = Json::array();
        for (const auto& channel : curves.channels(request.at("table").get_ref<const std::string&>())) {
            channels.push_back(DescribeChannel(channel));
        }
        return {{"channels", std::move(channels)}};
    }
    if (command == "read_sample") {
        const auto sample = curves.ReadSample(request.at("table").get_ref<const std::string&>(),
            request.at("channel_indices").get<std::vector<std::size_t>>(),
            request.at("time_nanoseconds").get<std::int64_t>());
        return {{"time_nanoseconds", sample.time_nanoseconds}, {"values", sample.values}};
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
                {"error", {{"subject", nullptr}, {"property", nullptr}, {"message", error.what()},
                           {"message_zh", nullptr}}}};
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
