#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>

#include "orvd/forces/track_irregularity_on_line.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "vehicle_project_irregularity_channels.h"
#include "vehicle_project_sequence_edit.h"
#include "vehicle_project_track_profile_operations.h"
#include "vehicle_project_track_profile_stations.h"

namespace orvd::vehicle_project_editing {
namespace {
using namespace std::string_view_literals;
using configuration::ConstantScalarSegment;
using configuration::HermiteCubicBlendSegment;
using configuration::TrackGeometryRecord;
using configuration::TrackScalarSegmentRecord;
using track_geometry::CircularVerticalCurveSegment;
using track_geometry::ConstantGradeSegment;
using track_geometry::ParabolicVerticalCurveSegment;
using track_geometry::TrackVerticalSegment;
using Field = track_geometry::TrackGeometryField;
using Kind = track_geometry::TrackProfileKind;

struct Profile {
    Kind kind;
    std::string_view key;
    PropertyTitle title;
};
constexpr Profile profiles[] = {
    {Kind::kCurvature, "curvature_profile", {"Horizontal alignment", "平面"}},
    {Kind::kVertical, "vertical_profile", {"Longitudinal profile", "纵断面"}},
    {Kind::kSuperelevation, "superelevation_profile", {"Superelevation", "超高"}}};
constexpr auto segments = "segments"sv;
constexpr auto seams = "seam_transitions"sv;
constexpr PropertyTitle segment_title{"Segments", "段表"},
    seam_title{"Quintic seams", "五次接缝表"};
std::string RowLabel(std::size_t index) {
    return std::to_string(index);
}

Title Owned(PropertyTitle title) {
    return {std::string(title.en), std::string(title.zh)};
}

const Profile& ProfileOf(const SequenceSubject& subject) {
    const auto profile = std::ranges::find(profiles, subject.group, &Profile::key);
    if (profile == std::end(profiles) || (subject.table != segments && subject.table != seams)) {
        throw std::invalid_argument("unknown sequence '" + subject.group + "/" + subject.table +
                                    "'");
    }
    return *profile;
}

decltype(auto) WithProfile(auto& geometry, Kind kind, auto&& visit) {
    switch (kind) {
        case Kind::kCurvature:
            return visit(geometry.curvature_profile);
        case Kind::kVertical:
            return visit(geometry.vertical_profile);
        case Kind::kSuperelevation:
            return visit(geometry.superelevation_profile);
    }
    throw std::invalid_argument("unknown track profile");
}

auto& GeometryOf(auto& project) {
    if (!project.track) {
        throw std::invalid_argument("line geometry requires a project with a track");
    }
    return project.track->geometry;
}

struct Choice {
    std::string_view word;
    PropertyTitle title;
};
struct Bend {
    Choice shape;
    PropertyTitle side_title;
    int sign;
};
constexpr Bend bends[] = {
    {{"straight", {"Straight", "直线"}}, {"Straight", "直线"}, 0},
    {{"left_arc", {"Left circular curve", "左圆曲线"}}, {"Left", "左弯"}, -1},
    {{"right_arc", {"Right circular curve", "右圆曲线"}}, {"Right", "右弯"}, 1}};
constexpr auto hermite = "hermite_cubic_blend"sv;
constexpr Choice transition{hermite, {"Hermite cubic transition", "Hermite 三次缓和段"}},
    blend{hermite, {"Hermite cubic transition", "Hermite 三次过渡段"}},
    constant{"constant", {"Constant", "常值段"}},
    grade{"constant_grade", {"Constant grade", "等坡段"}},
    parabolic{"parabolic_vertical_curve", {"Parabolic vertical curve", "抛物线竖曲线"}},
    circular{"circular_vertical_curve", {"Circular vertical curve", "圆弧竖曲线"}},
    quintic{"quintic", {"Quintic seam", "五次接缝"}};

const Bend& BendOf(double curvature) {
    const int sign = curvature == 0 ? 0 : (std::signbit(curvature) ? -1 : 1);
    return *std::ranges::find(bends, sign, &Bend::sign);
}

double ReciprocalMagnitude(double value) {
    return 1.0 / std::abs(value);
}

double WithBend(double curvature, std::string_view word) {
    const auto bend =
        std::ranges::find_if(bends, [word](const Bend& b) { return b.shape.word == word; });
    if (bend == std::end(bends)) {
        throw std::invalid_argument("unknown bend direction '" + std::string(word) + "'");
    }
    if (bend->sign == 0)
        return 0.0;
    const double magnitude = curvature == 0 ? ReciprocalMagnitude(300.0) : std::abs(curvature);
    return bend->sign * magnitude;
}

template <std::size_t N>
struct Menu {
    std::array<std::string_view, N> words;
    std::array<PropertyTitle, N> titles;
    constexpr explicit Menu(const std::array<Choice, N>& choices) {
        for (std::size_t i = 0; i < N; ++i) {
            words[i] = choices[i].word;
            titles[i] = choices[i].title;
        }
    }
};
constexpr Menu planar_menu(std::array{bends[0].shape, bends[1].shape, bends[2].shape, transition});
constexpr Menu side_menu(std::to_array<Choice>({{bends[0].shape.word, bends[0].side_title},
                                                {bends[1].shape.word, bends[1].side_title},
                                                {bends[2].shape.word, bends[2].side_title}}));
constexpr Menu vertical_menu(std::array{grade, parabolic, circular});
constexpr Menu cant_menu(std::array{constant, blend});

struct Column : SequenceColumn {
    Field source;
};
constexpr Column Number(std::string_view name, PropertyTitle title, std::string_view unit,
                        Field source, bool editable = true) {
    return {{{.name = name,
              .title = title,
              .value_kind = PropertyValueKind::kNumber,
              .editable = editable},
             unit},
            source};
}
constexpr Column Token(std::string_view name, PropertyTitle title, const auto& menu, Field source) {
    return {{{.name = name,
              .title = title,
              .value_kind = PropertyValueKind::kToken,
              .editable = true,
              .choices = menu.words,
              .choice_titles = menu.titles},
             ""},
            source};
}
constexpr Column Shape(const auto& menu) {
    return Token("shape", {"Shape", "段型"}, menu, Field::kShape);
}
constexpr auto length_column = Number("length_meters", {"Length", "长度"}, "m", Field::kLength);
constexpr auto radius_column = Number("radius_meters", {"Radius", "半径"}, "m", Field::kValue);
constexpr auto start_side_column =
    Token("start_side", {"Start side", "起点侧别"}, side_menu, Field::kStartValue);
constexpr auto start_radius_column =
    Number("start_radius_meters", {"Start radius", "起点半径"}, "m", Field::kStartValue);
constexpr auto end_side_column =
    Token("end_side", {"End side", "终点侧别"}, side_menu, Field::kEndValue);
constexpr auto end_radius_column =
    Number("end_radius_meters", {"End radius", "终点半径"}, "m", Field::kEndValue);
constexpr auto grade_column =
    Number("centerline_upward_grade", {"Grade", "坡度"}, "m/m", Field::kValue);
constexpr auto start_grade_column =
    Number("start_centerline_upward_grade", {"Start grade", "起点坡度"}, "m/m", Field::kStartValue);
constexpr auto end_grade_column =
    Number("end_centerline_upward_grade", {"End grade", "终点坡度"}, "m/m", Field::kEndValue);
constexpr auto cant_column =
    Number("superelevation_meters", {"Level difference", "超高值"}, "m", Field::kValue);
constexpr auto start_cant_column = Number(
    "start_superelevation_meters", {"Start level difference", "起点超高"}, "m", Field::kStartValue);
constexpr auto end_cant_column = Number(
    "end_superelevation_meters", {"End level difference", "终点超高"}, "m", Field::kEndValue);
constexpr auto preceding_segment_column =
    Number("after_segment", {"After segment", "前段序号"}, "", Field::kPrecedingSegmentIndex);
constexpr auto following_segment_column =
    Number("before_segment", {"Before segment", "后段序号"}, "", Field::kNone, false);
constexpr auto window_length_column =
    Number("window_length_meters", {"Window length", "接缝窗长"}, "m", Field::kWindowLength);
constexpr Column planar_columns[] = {Shape(planar_menu), length_column,       radius_column,
                                     start_side_column,  start_radius_column, end_side_column,
                                     end_radius_column};
constexpr Column vertical_columns[] = {Shape(vertical_menu), length_column, grade_column,
                                       start_grade_column, end_grade_column};
constexpr Column cant_columns[] = {Shape(cant_menu), length_column, cant_column, start_cant_column,
                                   end_cant_column};
constexpr Column seam_columns[] = {preceding_segment_column, following_segment_column,
                                   window_length_column};

std::span<const Column> Columns(Kind kind, bool seam) {
    if (seam) {
        return seam_columns;
    }
    switch (kind) {
        case Kind::kCurvature:
            return planar_columns;
        case Kind::kVertical:
            return vertical_columns;
        case Kind::kSuperelevation:
            return cant_columns;
    }
    throw std::invalid_argument("unknown track profile");
}

const Choice& ShapeOf(Kind kind, const TrackScalarSegmentRecord& segment) {
    return std::visit(
        [kind](const auto& s) -> const Choice& {
            if constexpr (std::is_same_v<std::remove_cvref_t<decltype(s)>, ConstantScalarSegment>) {
                return kind == Kind::kCurvature ? BendOf(s.value).shape : constant;
            } else {
                static_assert(
                    std::is_same_v<std::remove_cvref_t<decltype(s)>, HermiteCubicBlendSegment>);
                return kind == Kind::kCurvature ? transition : blend;
            }
        },
        segment);
}
const Choice& ShapeOf(Kind, const TrackVerticalSegment& segment) {
    return std::visit(
        [](const auto& s) -> const Choice& {
            using S = std::remove_cvref_t<decltype(s)>;
            if constexpr (std::is_same_v<S, ConstantGradeSegment>)
                return grade;
            else if constexpr (std::is_same_v<S, ParabolicVerticalCurveSegment>)
                return parabolic;
            else {
                static_assert(std::is_same_v<S, CircularVerticalCurveSegment>);
                return circular;
            }
        },
        segment);
}

void SetShape(TrackScalarSegmentRecord& segment, Kind kind, std::string_view shape) {
    const double length = internal::TrackSegmentLength(segment);
    const auto* constant = std::get_if<ConstantScalarSegment>(&segment);
    const auto start =
        constant ? constant->value : std::get<HermiteCubicBlendSegment>(segment).start_value;
    if (shape == hermite) {
        if (constant)
            segment = HermiteCubicBlendSegment{length, start, start};
    } else {
        segment = ConstantScalarSegment{length,
                                        kind == Kind::kCurvature ? WithBend(start, shape) : start};
    }
}

std::array<double, 2> EndpointGrades(const TrackVerticalSegment& segment) {
    return std::visit(
        [](const auto& s) -> std::array<double, 2> {
            if constexpr (requires { s.centerline_upward_grade; }) {
                return {s.centerline_upward_grade, s.centerline_upward_grade};
            } else {
                return {s.start_centerline_upward_grade, s.end_centerline_upward_grade};
            }
        },
        segment);
}

TrackVerticalSegment VerticalSegment(std::string_view shape, double length,
                                     std::array<double, 2> ends) {
    if (shape == grade.word)
        return ConstantGradeSegment{length, ends[0]};
    if (shape == parabolic.word)
        return ParabolicVerticalCurveSegment{length, ends[0], ends[1]};
    return CircularVerticalCurveSegment{length, ends[0], ends[1]};
}

std::array<double, 2> AdjacentGrades(const std::vector<TrackVerticalSegment>& rows,
                                     std::size_t first, std::size_t past, double isolated_grade) {
    const auto before =
        first > 0 ? std::optional{EndpointGrades(rows[first - 1])[1]} : std::nullopt;
    const auto after =
        past < rows.size() ? std::optional{EndpointGrades(rows[past])[0]} : std::nullopt;
    return {before.value_or(after.value_or(isolated_grade)),
            after.value_or(before.value_or(isolated_grade))};
}

void SetRowShape(std::vector<TrackVerticalSegment>& rows, std::size_t index, Kind,
                 std::string_view shape) {
    auto& segment = rows[index];
    auto ends = EndpointGrades(segment);
    if (std::holds_alternative<ConstantGradeSegment>(segment) && shape != grade.word) {
        ends = AdjacentGrades(rows, index, index + 1, ends[0]);
    }
    segment = VerticalSegment(shape, internal::TrackSegmentLength(segment), ends);
}

void SetRowShape(std::vector<TrackScalarSegmentRecord>& rows, std::size_t index, Kind kind,
                 std::string_view shape) {
    SetShape(rows[index], kind, shape);
}

void RequireShape(const PropertyDescription& shape, std::string_view token) {
    if (std::ranges::find(shape.choices, token) == shape.choices.end()) {
        throw std::invalid_argument("unknown segment shape '" + std::string(token) + "'");
    }
}

enum class Representation { kDirect, kSide, kRadius, kBefore };

// A row visits its declared members once for both reading and editing.
void VisitCells(auto& profile, Kind kind, const SequenceSubject& subject, auto&& visit) {
    if (subject.table == seams) {
        auto& seam = profile.seam_transitions.at(*subject.index);
        visit(preceding_segment_column, seam.preceding_segment_index, Representation::kDirect);
        visit(following_segment_column, seam.preceding_segment_index, Representation::kBefore);
        visit(window_length_column, seam.window_length_meters, Representation::kDirect);
        return;
    }
    std::visit(
        [&](auto& segment) {
            visit(length_column, segment.length_meters, Representation::kDirect);
            if constexpr (requires { segment.centerline_upward_grade; }) {
                visit(grade_column, segment.centerline_upward_grade, Representation::kDirect);
            } else if constexpr (requires { segment.start_centerline_upward_grade; }) {
                visit(start_grade_column, segment.start_centerline_upward_grade,
                      Representation::kDirect);
                visit(end_grade_column, segment.end_centerline_upward_grade,
                      Representation::kDirect);
            } else if constexpr (requires { segment.start_value; }) {
                if (kind == Kind::kCurvature) {
                    const auto endpoint = [&](auto& value, const Column& side,
                                              const Column& radius) {
                        visit(side, value, Representation::kSide);
                        if (value != 0)
                            visit(radius, value, Representation::kRadius);
                    };
                    endpoint(segment.start_value, start_side_column, start_radius_column);
                    endpoint(segment.end_value, end_side_column, end_radius_column);
                } else {
                    visit(start_cant_column, segment.start_value, Representation::kDirect);
                    visit(end_cant_column, segment.end_value, Representation::kDirect);
                }
            } else if (kind == Kind::kSuperelevation) {
                visit(cant_column, segment.value, Representation::kDirect);
            } else if (segment.value != 0) {
                visit(radius_column, segment.value, Representation::kRadius);
            }
        },
        profile.segments.at(*subject.index));
}

std::size_t RowCount(const auto& profile, bool seam) {
    return seam ? profile.seam_transitions.size() : profile.segments.size();
}

void RequireRow(const auto& profile, const SequenceSubject& row) {
    const auto count = RowCount(profile, row.table == seams);
    if (!row.index || *row.index >= count) {
        throw std::invalid_argument("the selected row does not exist");
    }
}

std::vector<PropertyReading> ReadRow(const auto& profile, Kind kind,
                                     const SequenceSubject& subject) {
    std::vector<PropertyReading> readings;
    if (!subject.index) {
        return readings;
    }
    RequireRow(profile, subject);
    if (subject.table == segments) {
        const auto& shape = Columns(kind, false).front().property;
        readings.push_back({shape, PropertyToken{std::string(
                                       ShapeOf(kind, profile.segments.at(*subject.index)).word)}});
    }
    VisitCells(profile, kind, subject, [&](const Column& column, auto raw, Representation as) {
        if (as == Representation::kSide) {
            readings.push_back(
                {column.property, PropertyToken{std::string(BendOf(raw).shape.word)}});
            return;
        }
        double value = static_cast<double>(raw);
        if (as == Representation::kRadius) {
            value = ReciprocalMagnitude(value);
            if (!std::isfinite(value)) {
                readings.push_back({column.property, std::nullopt});
                return;
            }
        }
        if (as == Representation::kBefore)
            value += 1;
        readings.push_back({column.property, value});
    });
    return readings;
}

void WriteNumber(auto& raw, double value, Representation as) {
    using Number = std::remove_cvref_t<decltype(raw)>;
    const auto number = internal::SequenceNumber<Number>(value, "the preceding segment number");
    if (as == Representation::kRadius) {
        const double curvature = ReciprocalMagnitude(value);
        if (value <= 0 || !std::isfinite(curvature)) {
            throw std::invalid_argument("radius must have a finite positive reciprocal");
        }
        raw = std::copysign(curvature, raw);
    } else {
        raw = number;
    }
}

SequenceSubject ChangeTable(auto& profile, Kind kind, SequenceSubject table, std::size_t index,
                            const SequenceEdit& edit) {
    const bool seam = table.table == seams;
    const auto* insert = std::get_if<InsertSequenceRow>(&edit);
    const auto* move = std::get_if<MoveSequenceRow>(&edit);
    if (seam) {
        return internal::ChangeSequenceRows(
            profile.seam_transitions, table, index, edit, [&](std::string_view choice) {
                if (choice != quintic.word)
                    throw std::invalid_argument("unknown seam shape");
                const auto count = profile.segments.size();
                std::vector<bool> occupied(count ? count - 1 : 0);
                for (const auto& existing : profile.seam_transitions) {
                    if (existing.preceding_segment_index < occupied.size()) {
                        occupied[existing.preceding_segment_index] = true;
                    }
                }
                const auto free = std::ranges::find(occupied, false);
                if (free == occupied.end()) {
                    throw std::invalid_argument("no segment boundary is available for a new seam");
                }
                return track_geometry::TrackSeamTransition{
                    static_cast<std::size_t>(free - occupied.begin()), 1.0};
            });
    } else {
        auto selected = internal::ChangeSequenceRows(
            profile.segments, table, index, edit, [&](std::string_view choice) {
                RequireShape(Columns(kind, false).front().property, choice);
                using Segment =
                    typename std::remove_reference_t<decltype(profile.segments)>::value_type;
                if constexpr (std::is_same_v<Segment, TrackVerticalSegment>) {
                    return VerticalSegment(choice, 1.0,
                                           AdjacentGrades(profile.segments, index, index, 0));
                } else {
                    Segment segment = ConstantScalarSegment{1.0, 0.0};
                    SetShape(segment, kind, choice);
                    return segment;
                }
            });
        if (move && move->to == index)
            return selected;
        // A seam survives while its original neighbours stay adjacent in order, counting the end
        // as the last segment's neighbour. A move removes a segment and then inserts it.
        std::vector<track_geometry::TrackSeamTransition> surviving;
        for (auto window : profile.seam_transitions) {
            auto& left = window.preceding_segment_index;
            const auto right_is = [&left](std::size_t row) { return row > 0 && left == row - 1; };
            if (!insert) {
                if (left == index || right_is(index)) {
                    continue;
                }
                if (left > index) {
                    --left;
                }
            }
            if (insert || move) {
                const auto dest = move ? move->to : index;
                if (right_is(dest)) {
                    continue;
                }
                if (left >= dest && left < std::numeric_limits<std::size_t>::max()) {
                    ++left;
                }
            }
            surviving.push_back(window);
        }
        profile.seam_transitions = std::move(surviving);
        return selected;
    }
}

std::expected<const PropertyDescription*, std::string> DescribeProfileRowProperty(
    const SequenceSubject& row, std::string_view name) {
    const auto columns = Columns(ProfileOf(row).kind, row.table == seams);
    for (const auto& column : columns) {
        if (column.property.name == name && row.index) {
            return &column.property;
        }
    }
    return std::unexpected("no sequence row property named '" + std::string(name) + "'");
}

std::vector<PropertyReading> ReadProfileRowProperties(
    const vehicle_project::VehicleProject& project, const SequenceSubject& subject) {
    const auto kind = ProfileOf(subject).kind;
    return WithProfile(GeometryOf(project), kind,
                       [&](const auto& profile) { return ReadRow(profile, kind, subject); });
}

void AssignProfileRowProperty(vehicle_project::VehicleProject& project, const SequenceSubject& row,
                              std::string_view name, const PropertyValue& value) {
    const auto kind = ProfileOf(row).kind;
    WithProfile(
        GeometryOf(project), kind, [&](auto& profile) {
            RequireRow(profile, row);
            if (row.table == segments && name == "shape") {
                const auto* token = std::get_if<PropertyToken>(&value);
                if (!token) {
                    throw std::invalid_argument("shape requires a token");
                }
                RequireShape(Columns(kind, false).front().property, token->token);
                SetRowShape(profile.segments, *row.index, kind, token->token);
                return;
            }
            bool assigned = false;
            VisitCells(profile, kind, row, [&](const Column& column, auto& raw, Representation as) {
                if (column.property.name != name) {
                    return;
                }
                if (!column.property.editable) {
                    throw std::invalid_argument("property is read-only");
                }
                if (as == Representation::kSide) {
                    const auto* token = std::get_if<PropertyToken>(&value);
                    if (!token)
                        throw std::invalid_argument("direction requires a token");
                    raw = WithBend(raw, token->token);
                    assigned = true;
                    return;
                }
                const auto* number = std::get_if<double>(&value);
                if (!number) {
                    throw std::invalid_argument("property requires a number");
                }
                WriteNumber(raw, *number, as);
                assigned = true;
            });
            if (!assigned) {
                throw std::invalid_argument("the selected row has no such property");
            }
        });
}

SequenceSubject EditProfileSequence(vehicle_project::VehicleProject& project,
                                    const SequenceSubject& table, std::size_t index,
                                    const SequenceEdit& edit) {
    const auto kind = ProfileOf(table).kind;
    return WithProfile(GeometryOf(project), kind, [&](auto& profile) {
        return ChangeTable(profile, kind, table, index, edit);
    });
}
}  // namespace

void internal::AppendTrackProfiles(const TrackGeometryRecord& geometry,
                                   std::vector<ModelTreeNode>& nodes) {
    for (const auto& group : profiles) {
        ModelTreeNode page{.key = std::string(group.key), .title = Owned(group.title)};
        WithProfile(geometry, group.kind, [&](const auto& profile) {
            for (bool seam : {false, true}) {
                SequenceSubject table{std::string(group.key), std::string(seam ? seams : segments)};
                ModelTreeNode rows{.key = table.group + "/" + table.table,
                                   .title = Owned(seam ? seam_title : segment_title),
                                   .subject = table};
                for (std::size_t i = 0; i < RowCount(profile, seam); ++i) {
                    auto row = table;
                    row.index = i;
                    const auto ordinal = RowLabel(i);
                    Title title;
                    if (seam) {
                        const auto left = profile.seam_transitions[i].preceding_segment_index;
                        const auto pair =
                            ordinal + " · " + RowLabel(left) + " – " + RowLabel(left + 1);
                        title = {"Seam " + pair, "接缝 " + pair};
                    } else {
                        title = Owned(ShapeOf(group.kind, profile.segments[i]).title);
                        title.en = ordinal + " · " + title.en;
                        title.zh = ordinal + " · " + title.zh;
                    }
                    rows.children.push_back({.key = rows.key + "/" + std::to_string(i),
                                             .title = std::move(title),
                                             .subject = row});
                }
                page.children.push_back(std::move(rows));
            }
        });
        nodes.push_back(std::move(page));
    }
}

namespace {
SequenceTable ReadProfileTable(const vehicle_project::VehicleProject& project,
                               const SequenceSubject& subject) {
    const auto& group = ProfileOf(subject);
    const bool seam = subject.table == seams;
    const auto columns = Columns(group.kind, seam);
    SequenceTable table{.title = Owned(group.title),
                        .columns = {columns.begin(), columns.end()},
                        .rows = {},
                        .insert_choices = {}};
    const PropertyTitle table_title = seam ? seam_title : segment_title;
    table.title.en += " · " + std::string(table_title.en);
    table.title.zh += table_title.zh;
    if (seam) {
        table.insert_choices.emplace_back(quintic.word, quintic.title);
    } else {
        const auto& shapes = table.columns.front().property;
        for (std::size_t i = 0; i < shapes.choices.size(); ++i) {
            table.insert_choices.push_back({shapes.choices[i], shapes.choice_titles[i]});
        }
    }
    WithProfile(GeometryOf(project), group.kind, [&](const auto& profile) {
        auto row = subject;
        for (std::size_t i = 0; i < RowCount(profile, seam); ++i) {
            row.index = i;
            const auto readings = ReadRow(profile, group.kind, row);
            auto& values =
                table.rows.emplace_back(SequenceRow{.label = RowLabel(i), .cells = {}}).cells;
            for (const auto& column : table.columns) {
                const auto found = std::ranges::find_if(readings, [&](const auto& r) {
                    return r.description.name == column.property.name;
                });
                values.push_back(found == readings.end() ? std::nullopt : found->value);
            }
        }
    });
    return table;
}

}  // namespace

void internal::RegisterTrackProfileSequences(SequenceRegistry& registry) {
    static constexpr SequenceOperations operations{
        ReadProfileTable,         ReadProfileRowProperties, DescribeProfileRowProperty,
        AssignProfileRowProperty, EditProfileSequence,      true};
    for (const auto& profile : profiles)
        registry.emplace(profile.key, &operations);
}

MechanicalCheckRefusal internal::LocateTrackGeometryRefusal(
    const TrackGeometryRecord& geometry,
    const track_geometry::TrackGeometryValidationError& error) {
    using Part = track_geometry::TrackGeometryPart;
    const auto& at = error.location;
    const auto setting = [&](std::optional<std::string> field) {
        return MechanicalCheckRefusal{ProjectSettings::kTrackGeometry, std::move(field),
                                      error.what()};
    };
    switch (at.field) {
        case Field::kStartTrackStation:
            return setting("start_track_station_meters");
        case Field::kStationNodeSpacing:
            return setting("station_node_spacing_meters");
        case Field::kSuperelevationReferenceBaselength:
            return setting("superelevation_reference_baselength_meters");
        default:
            break;
    }
    if (!at.profile) {
        return setting(std::nullopt);
    }
    const auto& group = *std::ranges::find(profiles, *at.profile, &Profile::kind);
    SequenceSubject subject{std::string(group.key),
                            std::string(at.part == Part::kSeam ? seams : segments)};
    std::optional<std::string> property;
    if (at.part != Part::kDefinition) {
        subject.index = at.index;
        if (at.field == Field::kShape) {
            property = "shape";
        } else if (at.field != Field::kNone) {
            // One curvature can be edited by side and, when curved, by radius.
            // Visit the cells present on this row, preferring the numeric value.
            WithProfile(geometry, group.kind, [&](const auto& profile) {
                VisitCells(profile, group.kind, subject,
                           [&](const Column& column, const auto&, Representation) {
                               if (column.source == at.field)
                                   property = column.property.name;
                           });
            });
            if (!property && group.kind == Kind::kCurvature && at.field == Field::kValue)
                property = "shape";
        }
    }
    return {subject, std::move(property), error.what()};
}

namespace {
constexpr PlotAxis station_axis{{"Station", "里程"}, "m"};

ProfilePlot SamplePlot(const TrackGeometryRecord& geometry, const Profile& group,
                       const track_geometry::TrackGeometry& line,
                       std::optional<std::array<double, 2>> range, std::size_t count) {
    const bool plan = group.kind == Kind::kCurvature, vertical = group.kind == Kind::kVertical;
    const auto limits = range.value_or(
        std::array{line.start_track_station_meters(), line.end_track_station_meters()});
    // Looking down on the line, positive Y is to the right and initial forward X is up.
    const PropertyTitle curve_title = plan ? PropertyTitle{"Centerline", "中心线"} : group.title;
    ProfilePlot plot{plan ? PlotAxis{{"Inertial Y", "惯性系 Y"}, "m"} : station_axis,
                     plan       ? PlotAxis{{"Inertial X", "惯性系 X"}, "m"}
                     : vertical ? PlotAxis{{"Elevation", "高程"}, "m"}
                                : PlotAxis{{"Level difference", "超高值"}, "m"},
                     station_axis,
                     plan,
                     limits,
                     {{curve_title, {}}}};
    std::vector<double> stations;
    for (std::size_t i = 0; i < count; ++i) {
        stations.push_back(std::lerp(limits[0], limits[1], static_cast<double>(i) / (count - 1)));
    }
    WithProfile(geometry, group.kind, [&](const auto& profile) {
        internal::VisitTrackProfileStations(profile, geometry.start_track_station_meters,
                                            [&](double x) {
                                                if (x >= limits[0] && x <= limits[1]) {
                                                    stations.push_back(x);
                                                }
                                            });
    });
    std::ranges::sort(stations);
    stations.erase(std::unique(stations.begin(), stations.end()), stations.end());
    for (double s : stations) {
        if (group.kind == Kind::kSuperelevation) {
            plot.curves.front().points.push_back({s, line.SuperelevationMeters(s)});
        } else {
            const auto position = line.CenterlinePositionInInertialMeters(s);
            plot.curves.front().points.push_back(plan ? std::array{position.y(), position.x()}
                                                      : std::array{s, -position.z()});
        }
    }
    return plot;
}

std::pair<double, double> ExtremumStations(const wheel_rail_contact::NaturalCubicSpline& spline,
                                           double first, double last) {
    double low_station = first, high_station = first;
    double low = spline.Evaluate(first), high = low;
    const auto observe = [&](double station, double value) {
        if (value < low) {
            low = value;
            low_station = station;
        }
        if (value > high) {
            high = value;
            high_station = station;
        }
    };
    const auto last_segment = spline.segment_at(last);
    for (std::size_t i = spline.segment_at(first); i <= last_segment; ++i) {
        const double start = spline.knot(i);
        const auto& c = spline.polynomial(i);
        if (start > first && start < last)
            observe(start, c.constant);
        const auto extremum = [&](double t) {
            if (t > 0 && t < 1) {
                const double station = start + t / c.inverse_spacing;
                if (station > first && station < last)
                    observe(station, ((c.cubic * t + c.quadratic) * t + c.linear) * t + c.constant);
            }
        };
        const double a = 3 * c.cubic, b = 2 * c.quadratic;
        if (a == 0) {
            if (b != 0)
                extremum(-c.linear / b);
        } else {
            const double discriminant = b * b - 4 * a * c.linear;
            if (discriminant > 0) {
                const double q = -0.5 * (b + std::copysign(std::sqrt(discriminant), b));
                extremum(q / a);
                extremum(c.linear / q);
            }
        }
    }
    observe(last, spline.Evaluate(last));
    return {low_station, high_station};
}

// Keep both sides of the active-domain edges when they fit, then sample interval extrema.
void SampleChannel(PlotCurve& curve, const wheel_rail_contact::NaturalCubicSpline& spline,
                   double from, double to, double active_from, double active_to, std::size_t count,
                   const auto& value) {
    std::vector<double> stations{from, to};
    const double first = std::max(from, active_from), last = std::min(to, active_to);
    if (first <= last) {
        if (from < first) {
            stations.push_back(std::nextafter(first, from));
            stations.push_back(first);
        }
        if (last < to) {
            stations.push_back(last);
            stations.push_back(std::nextafter(last, to));
        }
        if (stations.size() > count)
            stations.resize(2);
        const std::size_t remaining = count - stations.size();
        if (remaining == 1) {
            const auto [low, high] = ExtremumStations(spline, first, last);
            const auto chord_error = [&](double s) {
                return std::abs(value(s) -
                                std::lerp(value(from), value(to), (s - from) / (to - from)));
            };
            stations.push_back(chord_error(low) > chord_error(high) ? low : high);
        } else {
            const auto bins = remaining / 2;
            for (std::size_t i = 0; i < bins; ++i) {
                const double a = std::lerp(first, last, static_cast<double>(i) / bins);
                const double b = std::lerp(first, last, static_cast<double>(i + 1) / bins);
                const auto [low, high] = ExtremumStations(spline, a, b);
                stations.push_back(low);
                stations.push_back(high);
            }
        }
    }
    std::ranges::sort(stations);
    stations.erase(std::unique(stations.begin(), stations.end()), stations.end());
    for (double station : stations)
        curve.points.push_back({station, value(station)});
}

}  // namespace

std::optional<PropertySubject> PlotSubjectFor(const PropertySubject& subject) {
    if (const auto* row = std::get_if<SequenceSubject>(&subject);
        row && internal::OperationsFor(*row).has_plot)
        return SequenceSubject{row->group, row->table};
    if (subject == PropertySubject{ProjectSettings::kTrackCrossSection})
        return subject;
    for (const auto& channel : configuration::kIrregularityChannels)
        if (subject == PropertySubject{internal::ChannelPage(channel.component).settings})
            return subject;
    return std::nullopt;
}

std::optional<ProfilePlot> VehicleProjectEditingSession::ReadPlot(
    const PropertySubject& subject, std::optional<std::array<double, 2>> range, std::size_t count) {
    if (!PlotSubjectFor(subject))
        throw std::invalid_argument("the subject has no plot");
    const auto& geometry = GeometryOf(project_);
    if (count < 2 || count > 4096) {
        throw std::invalid_argument("a plot requires between 2 and 4096 samples");
    }
    if (range && (!std::isfinite((*range)[0]) || !std::isfinite((*range)[1]) ||
                  (*range)[0] >= (*range)[1])) {
        throw std::invalid_argument("a plot needs an increasing finite range");
    }
    try {
        if (const auto* row = std::get_if<SequenceSubject>(&subject)) {
            return SamplePlot(geometry, ProfileOf(*row), ProjectLine(), range, count);
        }
        const auto settings = std::get<ProjectSettings>(subject);
        const bool gauge_plot = settings == ProjectSettings::kTrackCrossSection;
        const auto& channels = configuration::kIrregularityChannels;
        const auto channel_settings = gauge_plot ? ProjectSettings::kGaugeNarrowing : settings;
        const auto channel = std::ranges::find_if(channels, [channel_settings](const auto& item) {
            return internal::ChannelPage(item.component).settings == channel_settings;
        });
        const auto page = internal::ChannelPage(channel->component);
        ProfilePlot plot{station_axis,
                         gauge_plot ? PlotAxis{{"Track gauge", "轨距"}, "m"}
                                    : PlotAxis{page.title, channel->unit},
                         station_axis,
                         false,
                         {},
                         {}};
        const track_geometry::TrackGeometry* line = nullptr;
        const double nominal = project_.track->cross_section.track_gauge_meters;
        const auto line_range = [](const auto& geometry) {
            return std::array{geometry.start_track_station_meters(),
                              geometry.end_track_station_meters()};
        };
        if (gauge_plot) {
            line = &ProjectLine();
            if (!range)
                range = line_range(*line);
            plot.range = *range;
            plot.curves.push_back(
                {{"Nominal gauge", "名义轨距"}, {{(*range)[0], nominal}, {(*range)[1], nominal}}});
        }
        std::shared_ptr<const configuration::SpatialField> field;
        try {
            field = ResolveIrregularityField();
        } catch (const std::exception&) {
            if (gauge_plot)
                return plot;
            throw;
        }
        const auto splines = field ? field->splines() : configuration::SpatialField::Splines{};
        const auto* spline = splines.*channel->spline;
        if (!range)
            range = spline ? std::array{spline->knot(0), spline->knot(spline->size() - 1)}
                           : line_range(ProjectLine());
        const auto [from, to] = plot.range = *range;
        Title supplied{"Supplied channels: ", "已提供通道："};
        bool any = false;
        for (const auto& supplied_channel : channels) {
            if (!(splines.*supplied_channel.spline))
                continue;
            if (any) {
                supplied.en += ", ";
                supplied.zh += "、";
            }
            const auto title = internal::ChannelPage(supplied_channel.component).title;
            supplied.en += title.en;
            supplied.zh += title.zh;
            any = true;
        }
        if (!any) {
            supplied.en += "none";
            supplied.zh += "无";
        }
        plot.note = std::move(supplied);
        auto& curve = plot.curves.emplace_back(
            gauge_plot ? PropertyTitle{"Gauge after narrowing", "扣除缩窄后的轨距"} : page.title);
        if (!spline) {
            const double value = gauge_plot ? nominal : 0.0;
            curve.points = {{from, value}, {to, value}};
            return plot;
        }
        double active_from = spline->knot(0), active_to = spline->knot(spline->size() - 1);
        if (gauge_plot) {
            active_from = std::max(active_from, line->start_track_station_meters());
            active_to = std::min(active_to, line->end_track_station_meters());
        }
        SampleChannel(curve, *spline, from, to, active_from, active_to, count, [&](double s) {
            const double value =
                (!gauge_plot || forces::IrregularityOnLineAt(*line, field.get(), s))
                    ? ((*field).*page.value)(s)
                    : 0.0;
            return gauge_plot ? nominal - value : value;
        });
        return plot;
    } catch (const track_irregularity::GenerationParameterError&) {
        return std::nullopt;
    } catch (const track_geometry::TrackGeometryValidationError&) {
        return std::nullopt;
    }
}

}  // namespace orvd::vehicle_project_editing
