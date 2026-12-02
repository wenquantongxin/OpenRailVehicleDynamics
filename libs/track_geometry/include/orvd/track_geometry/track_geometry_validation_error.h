#pragma once

#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>

namespace orvd::track_geometry {

enum class TrackProfileKind { kCurvature, kSuperelevation, kVertical };
enum class TrackGeometryPart { kDefinition, kSegment, kSeam };
enum class TrackGeometryField {
    kNone,
    kStartTrackStation,
    kStationNodeSpacing,
    kSuperelevationReferenceBaselength,
    kSegments,
    kShape,
    kLength,
    kValue,
    kStartValue,
    kEndValue,
    kPrecedingSegmentIndex,
    kWindowLength,
};

// Segment and seam indices refer to their original, zero-based declaration order.
// A named profile keeps the kind supplied at construction. A field identifies
// a checked input; a rule on a computed quantity identifies its source only.
struct TrackGeometryLocation {
    std::optional<TrackProfileKind> profile{};
    TrackGeometryPart part{TrackGeometryPart::kDefinition};
    std::size_t index{};
    TrackGeometryField field{TrackGeometryField::kNone};

    [[nodiscard]] static constexpr TrackGeometryLocation SegmentStart(
        std::optional<TrackProfileKind> profile, std::size_t index, bool constant) {
        return {profile, TrackGeometryPart::kSegment, index,
                constant ? TrackGeometryField::kValue : TrackGeometryField::kStartValue};
    }
    [[nodiscard]] constexpr TrackGeometryLocation WithField(TrackGeometryField value) const {
        return {profile, part, index, value};
    }
    bool operator==(const TrackGeometryLocation&) const = default;
};

struct TrackGeometryValidationError : std::invalid_argument {
    TrackGeometryValidationError(TrackGeometryLocation location, const std::string& message)
        : std::invalid_argument(message), location(location) {}

    TrackGeometryLocation location;
};

}  // namespace orvd::track_geometry
