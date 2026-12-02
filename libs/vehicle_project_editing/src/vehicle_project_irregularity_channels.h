#pragma once

#include <utility>

#include "orvd/configuration/load_track_irregularity_field.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"

namespace orvd::vehicle_project_editing::internal {

struct IrregularityPage {
    ProjectSettings settings;
    PropertyTitle title;
    double (configuration::SpatialField::*value)(double) const;
};

constexpr IrregularityPage ChannelPage(configuration::IrregularityComponent component) {
    using enum configuration::IrregularityComponent;
    using configuration::SpatialField;
    switch (component) {
        case kLateral:
            return {ProjectSettings::kAlignment,
                    {"Alignment (+right)", "方向（向右为正）"},
                    &SpatialField::LateralDisplacementMeters};
        case kVertical:
            return {ProjectSettings::kLevel,
                    {"Longitudinal level (+down)", "高低（向下为正）"},
                    &SpatialField::VerticalDisplacementMeters};
        case kGauge:
            return {ProjectSettings::kGaugeNarrowing,
                    {"Gauge narrowing (+narrower)", "轨距缩窄（变窄为正）"},
                    &SpatialField::GaugeNarrowingMeters};
        case kRoll:
            return {ProjectSettings::kTrackRoll,
                    {"Cross level (+right rail down)", "水平角（右轨下沉为正）"},
                    &SpatialField::RollRadians};
    }
    std::unreachable();
}
}  // namespace orvd::vehicle_project_editing::internal
