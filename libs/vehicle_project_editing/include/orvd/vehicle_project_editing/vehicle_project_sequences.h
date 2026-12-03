#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"
#include "orvd/vehicle_project_editing/vehicle_project_titles_in_english_and_chinese.h"

namespace orvd::vehicle_project_editing {

struct SequenceColumn {
    PropertyDescription property;
    std::string_view unit;
};

struct SequenceRow {
    std::string label;
    std::vector<std::optional<PropertyValue>> cells;
};

struct SequenceTable {
    Title title;
    std::vector<SequenceColumn> columns;
    std::vector<SequenceRow> rows;
    std::vector<std::pair<std::string_view, PropertyTitle>> insert_choices;
};

struct PlotAxis {
    PropertyTitle title;
    std::string_view unit;
};

struct PlotCurve {
    PropertyTitle title;
    std::vector<std::array<double, 2>> points;
};

struct ProfilePlot {
    PlotAxis horizontal;
    PlotAxis vertical;
    PlotAxis parameter;
    bool equal_scale{};
    std::array<double, 2> range;
    std::vector<PlotCurve> curves;
    std::optional<Title> note{};
};

struct InsertSequenceRow {
    std::string choice;
};
struct RemoveSequenceRow {};
struct MoveSequenceRow {
    std::size_t to;
};
using SequenceEdit = std::variant<InsertSequenceRow, RemoveSequenceRow, MoveSequenceRow>;

[[nodiscard]] std::optional<PropertySubject> PlotSubjectFor(const PropertySubject& subject);

[[nodiscard]] SequenceTable ReadSequenceTable(const vehicle_project::VehicleProject& project,
                                              const SequenceSubject& subject);

}  // namespace orvd::vehicle_project_editing
