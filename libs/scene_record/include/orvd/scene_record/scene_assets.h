#pragma once

/// Static scene assets shared by live observations and recorded playback.

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "orvd/scene_observation/scene_description.h"
#include "orvd/scene_observation/track_sampling.h"

namespace orvd::scene_record {

/// Position in the scene world frame and rotation from the section frame to world.
struct SceneTrackFrame {
    std::array<double, 3> origin_meters;
    std::array<double, 4> rotation_wxyz;
};

/// The design centerline and its straight end extensions. The cross sections
/// contain lateral/vertical points in meters. Each follows the centerline
/// unless it has a separate, displaced sweep including the recorded extensions.
struct SceneTrackDrawing {
    std::vector<SceneTrackFrame> path_frames;
    std::array<double, 2> path_extension_lengths_meters;
    std::vector<std::vector<std::array<double, 2>>> swept_sections;
    std::vector<std::vector<SceneTrackFrame>> section_frames;
};

struct SceneWorldMarker {
    std::string name;
    std::array<double, 3> origin_meters;
    std::array<double, 4> rotation_wxyz;
};

struct SceneAssets {
    std::optional<scene_observation::TrackSampleTable> track{};
    /// One JSON object, preserved verbatim; empty means absent.
    std::string visual_definition_json;
    std::string world_frame{scene_observation::kSceneWorldFrame};
    std::optional<SceneTrackDrawing> track_drawing{};
    std::vector<SceneWorldMarker> world_markers{};
};

/// Creates a new directory. scene.json is published after all other assets.
void WriteSceneBundle(const std::filesystem::path& directory,
                      const SceneAssets& assets);

[[nodiscard]] SceneAssets ReadSceneBundle(
    const std::filesystem::path& directory);

/// Reads static assets from a record or bundle scene.json, without opening
/// either frame table. A record's description and assets must share a frame.
[[nodiscard]] SceneAssets ReadSceneAssets(
    const std::filesystem::path& scene_json_path);

/// Encodes the geometry in one JSON object with the visual definition inline.
[[nodiscard]] std::string EncodeInlineSceneAssets(const SceneAssets& assets);

/// Present selected assets replace base assets; absent ones retain the base.
/// Both sets must name the same world frame.
[[nodiscard]] SceneAssets ComposeSceneAssets(const SceneAssets& base,
                                            const SceneAssets& selected);

}  // namespace orvd::scene_record
