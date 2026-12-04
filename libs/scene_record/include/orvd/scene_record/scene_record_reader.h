#pragma once

/// @file
/// Reads recorded scene assets and frames. The record
/// is first-party output and is read as trusted input: the fields the reader
/// uses must be present and consistent, and anything else is ignored.

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <vector>

#include "orvd/scene_observation/scene_description.h"
#include "orvd/scene_observation/scene_frame.h"
#include "orvd/scene_record/scene_assets.h"

namespace orvd::scene_record {

struct SceneRecord {
    scene_observation::SceneDescription description;
    SceneAssets assets;
    std::vector<scene_observation::SceneFrame> frames;
};

/// Opens the static description, assets and fixed-width frame tables once.
class SceneRecordReader {
   public:
    explicit SceneRecordReader(const std::filesystem::path& directory);

    [[nodiscard]] const scene_observation::SceneDescription& description() const { return description_; }
    [[nodiscard]] const SceneAssets& assets() const { return assets_; }
    [[nodiscard]] std::size_t frame_count() const { return frame_count_; }

    /// Returns the last frame at or before start, if present, and all later
    /// frames through end (inclusive). The endpoints are in recorded nanoseconds.
    [[nodiscard]] std::vector<scene_observation::SceneFrame> ReadFrames(
        std::int64_t start_nanoseconds, std::int64_t end_nanoseconds);

   private:
    friend SceneRecord ReadSceneRecord(const std::filesystem::path& directory);
    [[nodiscard]] std::size_t FirstFrameAfter(std::int64_t time_nanoseconds);
    [[nodiscard]] std::vector<scene_observation::SceneFrame> ReadRows(
        std::size_t first, std::size_t stop);

    scene_observation::SceneDescription description_;
    SceneAssets assets_;
    std::ifstream frames_;
    std::ifstream statuses_;
    std::size_t frame_count_;
    std::size_t row_bytes_;
    std::size_t spin_count_;
};

/// @throws std::runtime_error when the record is incomplete or its tables
/// disagree with the layout stated in scene.json.
[[nodiscard]] SceneRecord ReadSceneRecord(
    const std::filesystem::path& directory);

}  // namespace orvd::scene_record
