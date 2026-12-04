#include "orvd/scene_record/scene_record_reader.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <ranges>
#include <stdexcept>
#include <utility>

#include <nlohmann/json.hpp>

#include "scene_assets_json.h"
#include "scene_record_layout.h"

namespace orvd::scene_record {
namespace {

using scene_observation::SamplePhase;

[[noreturn]] void Reject(const std::string& detail) {
    throw std::runtime_error("scene record reader: " + detail);
}

double LittleEndianDouble(const unsigned char* bytes) {
    std::uint64_t bits = 0;
    for (unsigned byte = 0; byte < 8; ++byte) {
        bits |= static_cast<std::uint64_t>(bytes[byte]) << (byte * 8);
    }
    return std::bit_cast<double>(bits);
}

SamplePhase ParsePhase(double code) {
    if (code == static_cast<double>(SamplePhase::kInitialAcceptedState)) {
        return SamplePhase::kInitialAcceptedState;
    }
    if (code == static_cast<double>(SamplePhase::kDenseIntermediateSample)) {
        return SamplePhase::kDenseIntermediateSample;
    }
    if (code == static_cast<double>(SamplePhase::kAcceptedEndpoint)) {
        return SamplePhase::kAcceptedEndpoint;
    }
    Reject("unknown sample phase code");
}

}  // namespace

SceneRecordReader::SceneRecordReader(const std::filesystem::path& directory) try {
    const std::filesystem::path scene_path =
        directory / internal::kSceneFileName;
    if (!std::filesystem::exists(scene_path)) {
        Reject("'" + directory.string() +
               "' has no scene.json; the record is incomplete or absent");
    }
    const nlohmann::json scene = internal::ReadSceneDocument(scene_path);
    if (scene.at("schema").get<std::string>() != internal::kRecordIdentifier) {
        Reject("'" + scene_path.string() + "' is not an ORVD scene record");
    }

    description_ = scene_observation::DecodeSceneDescription(
        scene.at("description").dump());
    assets_ = internal::DecodeSceneAssets(scene.at("assets"), directory);
    if (description_.world_frame != assets_.world_frame) {
        Reject("description and assets use different world frames");
    }

    const auto& frame_table = scene.at("frame_table");
    frame_count_ = frame_table.at("frame_count").get<std::size_t>();
    const std::size_t row_value_count =
        frame_table.at("row_value_count").get<std::size_t>();
    const auto& columns = frame_table.at("columns");
    const std::size_t body_offset = columns.at("body_states").at("offset").get<std::size_t>();
    const std::size_t body_count = columns.at("body_states").at("body_count").get<std::size_t>();
    const std::size_t values_per_body =
        columns.at("body_states").at("values_per_body").get<std::size_t>();
    const std::size_t scalar_offset = columns.at("scalar_values").at("offset").get<std::size_t>();
    const std::size_t scalar_count = columns.at("scalar_values").at("count").get<std::size_t>();
    const std::size_t spin_offset = columns.at("wheel_spin_angles").at("offset").get<std::size_t>();
    spin_count_ = columns.at("wheel_spin_angles").at("count").get<std::size_t>();
    if (body_count != description_.topology.bodies.size() ||
        values_per_body != internal::kValuesPerBody ||
        body_offset != internal::kIdentityValueCount ||
        spin_offset != body_offset + values_per_body * body_count ||
        (spin_count_ != 0 &&
         spin_count_ != description_.topology.wheel_placements.size()) ||
        scalar_offset != spin_offset + spin_count_ ||
        scalar_count != description_.scalar_definitions.size() ||
        row_value_count != scalar_offset + scalar_count) {
        Reject("the frame table layout disagrees with the topology or the "
               "scalar definitions");
    }

    row_bytes_ = row_value_count * sizeof(double);
    frames_.exceptions(std::ios::failbit | std::ios::badbit);
    frames_.open(directory / frame_table.at("file").get<std::string>(), std::ios::binary | std::ios::ate);
    if (frames_.tellg() != static_cast<std::streamoff>(frame_count_ * row_bytes_)) {
        Reject("frames file size disagrees with the stated frame count");
    }
    const auto& status_table = scene.at("scalar_status_table");
    statuses_.exceptions(std::ios::failbit | std::ios::badbit);
    statuses_.open(directory / status_table.at("file").get<std::string>(), std::ios::binary | std::ios::ate);
    if (statuses_.tellg() != static_cast<std::streamoff>(frame_count_ * scalar_count)) {
        Reject("scalar status file size disagrees with the stated counts");
    }
} catch (const nlohmann::json::exception& error) {
    Reject(std::string("invalid scene record: ") + error.what());
} catch (const std::invalid_argument& error) {
    Reject(error.what());
}

std::size_t SceneRecordReader::FirstFrameAfter(std::int64_t time_nanoseconds) {
    const auto rows = std::views::iota(std::size_t{0}, frame_count_);
    const auto at_or_before = [&](std::size_t row) {
        std::array<std::array<unsigned char, sizeof(double)>, internal::kTimeNanosecondsColumn + 1> times;
        frames_.seekg(static_cast<std::streamoff>(row * row_bytes_));
        frames_.read(reinterpret_cast<char*>(times.data()), sizeof(times));
        const auto tick = static_cast<std::int64_t>(
            LittleEndianDouble(times[internal::kTimeNanosecondsColumn].data()));
        if (tick != -1)
            return tick <= time_nanoseconds;
        const auto seconds = LittleEndianDouble(times[internal::kTimeSecondsColumn].data());
        return seconds <= static_cast<double>(time_nanoseconds) / 1'000'000'000.0;
    };
    return static_cast<std::size_t>(std::ranges::partition_point(rows, at_or_before) - rows.begin());
}

std::vector<scene_observation::SceneFrame> SceneRecordReader::ReadFrames(
    std::int64_t start_nanoseconds, std::int64_t end_nanoseconds) {
    const auto after_start = FirstFrameAfter(start_nanoseconds);
    return ReadRows(after_start == 0 ? 0 : after_start - 1, FirstFrameAfter(end_nanoseconds));
}

std::vector<scene_observation::SceneFrame> SceneRecordReader::ReadRows(
    std::size_t first, std::size_t stop) {
    const auto body_count = description_.topology.bodies.size();
    const auto scalar_count = description_.scalar_definitions.size();
    const auto spin_offset = internal::kIdentityValueCount + internal::kValuesPerBody * body_count;
    const auto scalar_offset = spin_offset + spin_count_;
    frames_.seekg(static_cast<std::streamoff>(first * row_bytes_));
    statuses_.seekg(static_cast<std::streamoff>(first * scalar_count));
    std::vector<scene_observation::SceneFrame> frames;
    frames.reserve(stop - first);
    std::vector<unsigned char> row(row_bytes_);
    for (std::size_t frame_index = first; frame_index < stop; ++frame_index) {
        frames_.read(reinterpret_cast<char*>(row.data()), static_cast<std::streamsize>(row.size()));
        const auto value_at = [&row](std::size_t column) {
            return LittleEndianDouble(row.data() + column * sizeof(double));
        };
        scene_observation::SceneFrame frame;
        frame.identity.time_seconds = value_at(internal::kTimeSecondsColumn);
        frame.identity.time_nanoseconds = static_cast<std::int64_t>(
            value_at(internal::kTimeNanosecondsColumn));
        frame.identity.sample_index =
            static_cast<std::int64_t>(value_at(internal::kSampleIndexColumn));
        frame.identity.phase = ParsePhase(value_at(internal::kPhaseColumn));
        frame.bodies.resize(body_count);
        for (std::size_t body = 0; body < body_count; ++body) {
            const std::size_t base = internal::kIdentityValueCount + body * internal::kValuesPerBody;
            auto& state = frame.bodies[body];
            for (std::size_t k = 0; k < 3; ++k) {
                state.position_meters[k] = value_at(base + k);
            }
            for (std::size_t k = 0; k < 4; ++k) {
                state.orientation_wxyz[k] = value_at(base + 3 + k);
            }
            for (std::size_t k = 0; k < 3; ++k) {
                state.linear_velocity_meters_per_second[k] =
                    value_at(base + 7 + k);
            }
            for (std::size_t k = 0; k < 3; ++k) {
                state.angular_velocity_radians_per_second[k] =
                    value_at(base + 10 + k);
            }
        }
        frame.wheel_spin_angles_radians.resize(spin_count_);
        for (std::size_t wheel = 0; wheel < spin_count_; ++wheel) {
            frame.wheel_spin_angles_radians[wheel] = value_at(spin_offset + wheel);
        }
        frame.scalars.values.resize(scalar_count);
        frame.scalars.statuses.resize(scalar_count);
        for (std::size_t scalar = 0; scalar < scalar_count; ++scalar) {
            frame.scalars.values[scalar] = value_at(scalar_offset + scalar);
        }
        if (scalar_count != 0) {
            statuses_.read(reinterpret_cast<char*>(frame.scalars.statuses.data()),
                           static_cast<std::streamsize>(scalar_count));
        }
        frames.push_back(std::move(frame));
    }
    return frames;
}

SceneRecord ReadSceneRecord(const std::filesystem::path& directory) {
    SceneRecordReader reader(directory);
    auto frames = reader.ReadRows(0, reader.frame_count());
    return {std::move(reader.description_), std::move(reader.assets_), std::move(frames)};
}

}  // namespace orvd::scene_record
