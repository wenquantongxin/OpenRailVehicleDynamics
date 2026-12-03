#include "vehicle_project_spectrum_editing.h"

#include <algorithm>
#include <numeric>
#include <type_traits>

#include "vehicle_project_property_edit_value_checks.h"
#include "vehicle_project_sequence_edit.h"

namespace orvd::vehicle_project_editing::internal {
namespace {
constexpr std::string_view kSpectrumGroup = "spectrum";
using vehicle_project::ProjectSpectrum;
using Component = vehicle_project::ProjectSpectrumComponent;
using Transition = track_irregularity::TrackIrregularitySpatialTransition;
using Spectrum = vehicle_project::TrackIrregularitySpectrum;

struct Table {
    std::string_view key;
    PropertyTitle title;
};
constexpr Table components{"components", {"Spectrum components", "谱分量"}},
    transitions{"transitions", {"Spectrum transitions", "谱过渡区间"}};
constexpr PropertyTitle transition_title{"Transition interval", "过渡区间"};

constexpr auto words = std::apply([](auto... choices) { return std::array{choices.word...}; },
                                  vehicle_project::kSpectrumChoices);
constexpr auto titles = std::apply(
    [](auto... choices) { return std::array{PropertyTitle{choices.english, choices.chinese}...}; },
    vehicle_project::kSpectrumChoices);

template <class Record>
struct Column : SequenceColumn {
    std::variant<double Record::*, std::size_t Record::*, Spectrum Record::*> member;
};
template <class Record, class T>
constexpr Column<Record> Number(std::string_view name, PropertyTitle title, std::string_view unit,
                                T Record::* member) {
    return {
        {{.name = name, .title = title, .value_kind = PropertyValueKind::kNumber, .editable = true},
         unit},
        member};
}
const std::array component_columns{
    Column<Component>{{{.name = "spectrum",
                        .title = {"Spectrum", "谱种类与等级"},
                        .value_kind = PropertyValueKind::kToken,
                        .editable = true,
                        .choices = words,
                        .choice_titles = titles},
                       ""},
                      &Component::spectrum},
    Number("minimum_wavelength_meters", {"Minimum wavelength", "最短波长"}, "m",
           &Component::minimum_wavelength_meters),
    Number("maximum_wavelength_meters", {"Maximum wavelength", "最长波长"}, "m",
           &Component::maximum_wavelength_meters),
    Number("frequency_count", {"Frequency count", "频点数"}, "", &Component::frequency_count)};
const std::array transition_columns{
    Number("start_meters", {"Transition start", "过渡起点"}, "m", &Transition::start_meters),
    Number("end_meters", {"Transition end", "过渡终点"}, "m", &Transition::end_meters)};

decltype(auto) WithTable(const SequenceSubject& row, auto visit) {
    if (row.table == components.key)
        return visit(components, &ProjectSpectrum::components, component_columns);
    if (row.table == transitions.key)
        return visit(transitions, &ProjectSpectrum::transitions, transition_columns);
    throw std::invalid_argument("unknown spectrum table '" + row.table + "'");
}

auto& SpectrumOf(auto& project) {
    auto* spectrum =
        project.track ? std::get_if<ProjectSpectrum>(&project.track->irregularity) : nullptr;
    if (!spectrum)
        throw std::invalid_argument("spectrum parameters require a spectrum source");
    return *spectrum;
}

auto& RowAt(auto& rows, const SequenceSubject& subject) {
    if (!subject.index || *subject.index >= rows.size())
        throw std::invalid_argument("the selected spectrum row does not exist");
    return rows[*subject.index];
}

PropertyValue ReadValue(const auto& row, const auto& column) {
    return std::visit(
        [&](auto member) -> PropertyValue {
            const auto& value = row.*member;
            if constexpr (std::is_same_v<std::remove_cvref_t<decltype(value)>, Spectrum>)
                return PropertyToken{std::string(vehicle_project::ChoiceForSpectrum(value).word)};
            else
                return static_cast<double>(value);
        },
        column.member);
}

Title Owned(PropertyTitle t) {
    return {std::string(t.en), std::string(t.zh)};
}
SequenceSubject Subject(const Table& table, std::optional<std::size_t> index = {}) {
    return {std::string(kSpectrumGroup), std::string(table.key), index};
}
}  // namespace

Component NewSpectrumComponent(Spectrum spectrum) {
    return {spectrum, 4, 20, 41};
}

ModelTreeChoiceAction SelectSpectrumAction() {
    ModelTreeChoiceAction action{
        "generate_track_irregularity", "spectrum", {"Generate from spectrum", "按谱生成"}, {}};
    for (const auto& choice : vehicle_project::kSpectrumChoices) {
        const PropertyTitle title{choice.english, choice.chinese};
        auto label = std::string(title.en);
        if (title.en != title.zh)
            label += " · " + std::string(title.zh);
        action.options.push_back({std::move(label), std::string(choice.word)});
    }
    return action;
}

void AppendSpectrumTables(const ProjectSpectrum& spec, std::vector<ModelTreeNode>& nodes) {
    for (const auto& table : {components, transitions}) {
        auto subject = Subject(table);
        ModelTreeNode node{.key = subject.group + "/" + subject.table,
                           .title = Owned(table.title),
                           .subject = subject};
        WithTable(subject, [&](const Table&, auto member, const auto&) {
            for (const auto& row : spec.*member) {
                const auto i = node.children.size();
                auto title = transition_title;
                if constexpr (requires { row.spectrum; }) {
                    const auto& choice = vehicle_project::ChoiceForSpectrum(row.spectrum);
                    title = {choice.english, choice.chinese};
                }
                const auto prefix = std::to_string(i) + " · ";
                node.children.push_back(
                    {.key = node.key + "/" + std::to_string(i),
                     .title = Title{prefix + std::string(title.en), prefix + std::string(title.zh)},
                     .subject = Subject(table, i)});
            }
        });
        nodes.push_back(std::move(node));
    }
}

namespace {
std::expected<const PropertyDescription*, std::string> DescribeSpectrumRowProperty(
    const SequenceSubject& row, std::string_view name) {
    return WithTable(
        row,
        [&](const Table&, auto,
            const auto& columns) -> std::expected<const PropertyDescription*, std::string> {
            for (const auto& col : columns)
                if (row.index && col.property.name == name)
                    return &col.property;
            return std::unexpected("no spectrum row property named '" + std::string(name) + "'");
        });
}

std::vector<PropertyReading> ReadSpectrumRowProperties(
    const vehicle_project::VehicleProject& project, const SequenceSubject& subject) {
    return WithTable(subject, [&](const Table&, auto member, const auto& columns) {
        std::vector<PropertyReading> readings;
        const auto& rows = SpectrumOf(project).*member;
        if (subject.index) {
            const auto& row = RowAt(rows, subject);
            for (const auto& column : columns)
                readings.push_back({column.property, ReadValue(row, column)});
        }
        return readings;
    });
}

SequenceTable ReadSpectrumTable(const vehicle_project::VehicleProject& project,
                                const SequenceSubject& table) {
    return WithTable(table, [&](const Table& type, auto member, const auto& columns) {
        SequenceTable result{.title = Owned(type.title),
                             .columns = {columns.begin(), columns.end()},
                             .rows = {},
                             .insert_choices = {}};
        if (type.key == components.key)
            for (std::size_t i = 0; i < words.size(); ++i)
                result.insert_choices.emplace_back(words[i], titles[i]);
        else
            result.insert_choices.emplace_back("transition", transition_title);
        for (const auto& row : SpectrumOf(project).*member) {
            SequenceRow data{std::to_string(result.rows.size()), {}};
            for (const auto& column : columns)
                data.cells.push_back(ReadValue(row, column));
            result.rows.push_back(std::move(data));
        }
        return result;
    });
}

void AssignSpectrumRowProperty(vehicle_project::VehicleProject& project,
                               const SequenceSubject& subject, std::string_view name,
                               const PropertyValue& value) {
    WithTable(subject, [&](const Table&, auto member, const auto& columns) {
        auto& row = RowAt(SpectrumOf(project).*member, subject);
        const auto column =
            std::ranges::find_if(columns, [&](const auto& c) { return c.property.name == name; });
        if (column == columns.end())
            throw std::invalid_argument("no spectrum row property named '" + std::string(name) +
                                        "'");
        const auto valid = RequireEditableAndGivenItsValueKind(column->property, value);
        if (!valid)
            throw std::invalid_argument(valid.error());
        std::visit(
            [&](auto ptr) {
                auto& target = row.*ptr;
                using Value = std::remove_cvref_t<decltype(target)>;
                if constexpr (std::is_same_v<Value, Spectrum>) {
                    target =
                        vehicle_project::SpectrumFromWord(std::get<PropertyToken>(value).token);
                } else {
                    target = SequenceNumber<Value>(std::get<double>(value), name);
                }
            },
            column->member);
    });
}

SequenceSubject EditSpectrumSequence(vehicle_project::VehicleProject& project,
                                     const SequenceSubject& table, std::size_t index,
                                     const SequenceEdit& edit) {
    auto& spec = SpectrumOf(project);
    return WithTable(table, [&](const Table&, auto member, const auto&) {
        auto& rows = spec.*member;
        return ChangeSequenceRows(rows, table, index, edit, [&](std::string_view choice) {
            if constexpr (std::is_same_v<
                              typename std::remove_reference_t<decltype(rows)>::value_type,
                              Component>) {
                return NewSpectrumComponent(vehicle_project::SpectrumFromWord(choice));
            } else {
                if (choice != "transition")
                    throw std::invalid_argument("unknown spectrum transition");
                const double left =
                    index == 0 ? spec.placement.start_meters : rows[index - 1].end_meters;
                const double right =
                    index == rows.size() ? spec.placement.end_meters : rows[index].start_meters;
                const double mid = std::midpoint(left, right);
                return Transition{std::midpoint(left, mid), std::midpoint(mid, right)};
            }
        });
    });
}

}  // namespace

void RegisterSpectrumSequences(SequenceRegistry& registry) {
    static constexpr SequenceOperations operations{
        ReadSpectrumTable,         ReadSpectrumRowProperties, DescribeSpectrumRowProperty,
        AssignSpectrumRowProperty, EditSpectrumSequence,      false};
    registry.emplace(kSpectrumGroup, &operations);
}

MechanicalCheckMessage LocateSpectrumMessage(
    const track_irregularity::GenerationParameterLocation& location, std::string reason) {
    using enum track_irregularity::GenerationParameterGroup;
    PropertySubject subject{ProjectSettings::kSpectrumParameters};
    if (location.group != kCommon)
        subject = Subject(location.group == kComponent ? components : transitions, location.index);
    return {std::move(subject), vehicle_project::SpectrumPropertyForParameter(location.field),
            std::move(reason)};
}
}  // namespace orvd::vehicle_project_editing::internal
