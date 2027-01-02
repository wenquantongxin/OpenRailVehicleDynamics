#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <type_traits>
#include <utility>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project_editing/vehicle_project_rigid_body_attachments.h"
#include "simulation_settings_editing.h"
#include "vehicle_project_element_property_tables.h"
#include "vehicle_project_orientation_property_values.h"
#include "vehicle_project_sequence_operations.h"
#include "vehicle_project_settings_property_tables.h"

namespace orvd::vehicle_project_editing {
namespace {

using internal::EditableSettingsMember;
using internal::kRecordProperties;
using internal::kSettingsProperties;
using internal::ReadOnlySettingsMember;
using internal::RecordProperty;
using internal::ReferenceMember;
using internal::SettingsRecordMember;
using internal::SettingsRecordProperty;
using internal::SettingsTokenMember;
using internal::TextTokenMember;
using internal::ValueTokenMember;
using internal::VisualColorMember;
using vehicle_project::ElementKind;
using vehicle_project::ElementReference;
using vehicle_project::InitialStateReferenceFrame;
using vehicle_project::VehicleProject;
using vehicle_project::VisitElementKind;

PropertyDescription Described(std::string_view name, PropertyValueKind value_kind) {
    return {.name = name, .value_kind = value_kind, .editable = true};
}

const PropertyDescription kInstanceName{.name = "name",
                                        .title = {"Name", "名称"},
                                        .value_kind = PropertyValueKind::kElementName,
                                        .editable = true};

// The description of each kind of member.

template <typename Record>
PropertyDescription DescribeMember(std::string_view name, double Record::*) {
    return Described(name, PropertyValueKind::kNumber);
}

template <typename Record>
PropertyDescription DescribeMember(std::string_view name, forces::TimeValue Record::*) {
    static const std::string_view methods[]{
        forces::InterpolationWord(forces::TimeInterpolation::kNaturalCubic),
        forces::InterpolationWord(forces::TimeInterpolation::kSmoothStep5)};
    static constexpr PropertyTitle titles[]{{"Natural cubic spline", "自然三次样条"},
                                            {"Quintic smooth step", "五次平滑过渡"}};
    auto description = Described(name, PropertyValueKind::kTimeValue);
    description.choices = methods;
    description.choice_titles = titles;
    return description;
}

template <typename Record>
PropertyDescription DescribeMember(std::string_view name, std::optional<double> Record::*) {
    return Described(name, PropertyValueKind::kNumber);
}

template <typename Record>
PropertyDescription DescribeMember(std::string_view name, Eigen::Vector3d Record::*) {
    return Described(name, PropertyValueKind::kVector3);
}

template <typename Record>
PropertyDescription DescribeMember(std::string_view name, Eigen::Matrix3d Record::*) {
    return Described(name, PropertyValueKind::kRotation);
}

// The table's one plain text member is the element's own name.
template <typename Record>
PropertyDescription DescribeMember(std::string_view name, std::string Record::*) {
    return Described(name, PropertyValueKind::kElementName);
}

template <typename Record>
PropertyDescription DescribeMember(std::string_view name, internal::TextMember<Record>) {
    return Described(name, PropertyValueKind::kText);
}

template <typename Record, typename Name>
PropertyDescription DescribeMember(std::string_view name,
                                   const ReferenceMember<Record, Name>& reference) {
    constexpr auto kind = std::is_same_v<Name, ReferenceNumberRows>
                              ? PropertyValueKind::kReferenceNumberRows
                              : PropertyValueKind::kElementReference;
    PropertyDescription description = Described(name, kind);
    description.referenced_kinds = reference.referenced_kinds;
    description.frame_use = reference.frame_use;
    description.references_subsystems = reference.ReferencesSubsystems();
    description.may_name_none = std::is_same_v<Name, std::optional<std::string>>;
    return description;
}

template <typename Record>
PropertyDescription DescribeMember(std::string_view name, const TextTokenMember<Record>& token) {
    PropertyDescription description = Described(name, PropertyValueKind::kToken);
    description.choices = token.tokens;
    description.choice_titles = token.titles;
    return description;
}

template <typename Record>
PropertyDescription DescribeMember(std::string_view name, VisualColorMember<Record>) {
    auto description = Described(name, PropertyValueKind::kToken);
    description.choices = internal::kVisualColorChoices.tokens;
    description.choice_titles = internal::kVisualColorChoices.titles;
    description.color_swatches = true;
    return description;
}

template <typename Record, typename Value>
PropertyDescription DescribeMember(std::string_view name,
                                   const ValueTokenMember<Record, Value>& token) {
    PropertyDescription description = Described(name, PropertyValueKind::kToken);
    description.choices = token.tokens;
    description.choice_titles = token.titles;
    return description;
}

template <typename Record>
PropertyDescription DescribeMember(std::string_view name,
                                   SaturatedPiecewiseLinearDamperCurve Record::*) {
    PropertyDescription description =
        Described(name, PropertyValueKind::kSaturatedPiecewiseLinearDamperCurve);
    description.row_fields = internal::kSaturatedPiecewiseLinearDamperCurveRowFields;
    return description;
}

template <typename Record>
PropertyDescription DescribeMember(std::string_view name, Eigen::Quaterniond Record::*) {
    return Described(name, PropertyValueKind::kRotation);
}

void DescribeSection(PropertyDescription& description, internal::PropertySection section,
                     const InitialStateReferenceFrame* frame) {
    using enum internal::PropertySection;
    switch (section) {
        case kInitialReferenceFrame:
            if (!frame) {
                description.component_titles = {};
            } else if (*frame == InitialStateReferenceFrame::kWorld) {
                description.section = Title{"World frame", "世界坐标系"};
                if (description.value_kind == PropertyValueKind::kVector3) {
                    description.component_titles = internal::kCartesianAxes;
                }
            } else {
                description.section = Title{"Track frame", "轨道坐标系"};
            }
            return;
        case kBodyFrame:
            description.section = Title{"Body frame", "刚体坐标系"};
            return;
        case kMassAndInertia:
            description.section = Title{"Mass and inertia", "质量与惯量"};
            return;
        case kAppearance:
            description.section = Title{"Appearance", "外观"};
            return;
    }
}

template <typename Record>
PropertyDescription DescribeProperty(const RecordProperty<Record>& property,
                                     const InitialStateReferenceFrame* frame) {
    auto description = std::visit(
        [&](const auto& member) { return DescribeMember(property.name, member); }, property.member);
    description.title = property.title;
    description.component_titles = property.component_titles;
    description.derivative_title = property.derivative_title;
    if (property.section) {
        DescribeSection(description, *property.section, frame);
    }
    if constexpr (std::is_same_v<Record, vehicle_project::VisualAxes>) {
        description.editable = false;
    }
    return description;
}

template <typename Kind>
std::vector<PropertyDescription> Descriptions(const InitialStateReferenceFrame* frame) {
    static_assert(internal::ListsOwnNameAsTheOnlyPlainText<Kind>());
    std::vector<PropertyDescription> descriptions;
    const auto append = [&](const auto& properties) {
        for (const auto& property : properties) {
            descriptions.push_back(DescribeProperty(property, frame));
        }
    };
    using Record = typename Kind::Record;
    append(kRecordProperties<Record>);
    if constexpr (requires { Record::parameters; })
        append(kRecordProperties<decltype(Record::parameters)>);
    if constexpr (vehicle_project::KindWithInitialRecord<Kind>) {
        append(kRecordProperties<typename Kind::InitialRecord>);
    }
    return descriptions;
}

// The value each kind of member holds, as a property value.

template <typename Record, typename Value>
PropertyValue ReadMember(const Record& record, Value Record::* member) {
    return PropertyValue(std::in_place_type<Value>, record.*member);
}

// An omitted box corner radius draws square corners.
template <typename Record>
PropertyValue ReadMember(const Record& record, std::optional<double> Record::* member) {
    return (record.*member).value_or(0.0);
}

// A carrier's basis and a marker's matrix, the only other record's matrix, are
// rotations by different rules of the check's.
template <typename Record>
PropertyValue ReadMember(const Record& record, Eigen::Matrix3d Record::* member) {
    if constexpr (std::is_same_v<Record, configuration::VehicleContactCarrierDeclaration>) {
        return internal::ReadOrientationOfCarrierBasis(record.*member);
    } else {
        return internal::ReadOrientationOfMarker(record.*member);
    }
}

template <typename Record>
PropertyValue ReadMember(const Record& record, std::string Record::* member) {
    return ElementOwnName{record.*member};
}

template <typename Record>
PropertyValue ReadMember(const Record& record, internal::TextMember<Record> text) {
    return PropertyText{record.*text.member};
}

template <typename Record, typename Name>
PropertyValue ReadMember(const Record& record, const ReferenceMember<Record, Name>& reference) {
    if constexpr (std::is_same_v<Name, ReferenceNumberRows>)
        return record.*reference.member;
    else
        return ReferencedElementName{record.*reference.member};
}

template <typename Record>
PropertyValue ReadMember(const Record& record, const TextTokenMember<Record>& token) {
    return PropertyToken{record.*token.member};
}

template <typename Record>
PropertyValue ReadMember(const Record& record, VisualColorMember<Record> color) {
    return PropertyToken{(record.*color.member).value_or(internal::kFollowStyle)};
}

// The token standing for `value`, among `tokens` standing for `values` at
// their positions.
template <typename Value>
PropertyToken TokenStandingFor(const Value& value, std::span<const std::string_view> tokens,
                               std::span<const Value> values) {
    const auto stated = std::ranges::find(values, value);
    if (stated == values.end()) {
        // Reached only by a value cast into the member's type that none of
        // the tokens stands for.
        throw std::logic_error("a token member holds a value no token stands for");
    }
    return PropertyToken{std::string(tokens[static_cast<std::size_t>(stated - values.begin())])};
}

template <typename Record, typename Value>
PropertyValue ReadMember(const Record& record, const ValueTokenMember<Record, Value>& token) {
    return TokenStandingFor(record.*token.member, token.tokens, token.values);
}

template <typename Record>
PropertyValue ReadMember(const Record& record, Eigen::Quaterniond Record::* member) {
    return internal::ReadInitialOrientation(record.*member);
}

template <typename KindRecords>
std::vector<PropertyReading> ReadProperties(const auto& model, const std::string& local_name,
                                            const ElementReference& element,
                                            const vehicle_project::ProjectInitialState* initial) {
    using Record = typename KindRecords::Record;
    const Record* const record =
        vehicle_project::FindElementRecord<KindRecords>(model, local_name);
    if (record == nullptr) {
        throw std::invalid_argument("this project contains no " +
                                    vehicle_project::DescribeElement(element));
    }
    constexpr bool instance = std::same_as<std::remove_cvref_t<decltype(model)>,
                                           vehicle_project::SubsystemDefinition>;
    const auto* frame = initial ? &initial->reference_frame : nullptr;
    std::vector<PropertyReading> readings;
    internal::VisitPropertyRecords<KindRecords>(initial, local_name, *record, [&](const auto& owner) {
        if constexpr (instance && std::same_as<std::remove_cvref_t<decltype(owner)>,
                                                vehicle_project::FreeBodyInitialState>) {
            const auto& tokens = internal::kInitialFrameTokens;
            PropertyDescription description{.name = "initial_state.reference_frame",
                                            .title = {"Reference frame", "参考系"},
                                            .value_kind = PropertyValueKind::kToken,
                                            .choices = tokens.choices.tokens,
                                            .choice_titles = tokens.choices.titles};
            readings.push_back({description, TokenStandingFor<InitialStateReferenceFrame>(
                *frame, tokens.choices.tokens, tokens.values)});
        }
        for (const auto& property : kRecordProperties<std::remove_cvref_t<decltype(owner)>>) {
            auto description = DescribeProperty(property, frame);
            auto value = std::visit([&](auto member) { return ReadMember(owner, member); },
                                    property.member);
            readings.push_back({description, std::move(value)});
        }
    });
    return readings;
}

// The description of each kind of settings member, by what it holds: a
// number, a number absent until stated and a count are numbers.

template <typename Value>
constexpr PropertyValueKind SettingsValueKind() {
    if constexpr (std::is_same_v<Value, std::string>) {
        return PropertyValueKind::kText;
    } else {
        static_assert(std::is_same_v<Value, double> ||
                          std::is_same_v<Value, std::optional<double>> ||
                          std::is_same_v<Value, std::size_t>,
                      "a settings member holds a number, a count or a text");
        return PropertyValueKind::kNumber;
    }
}

template <typename Record, typename Value>
PropertyDescription DescribeSettingsMember(std::string_view name,
                                           const SettingsRecordMember<Record, Value>&) {
    return {.name = name, .value_kind = SettingsValueKind<Value>()};
}

template <typename Record>
PropertyDescription DescribeSettingsMember(
    std::string_view name, const internal::ConvertedSettingsMember<Record, std::string>&) {
    return {.name = name, .value_kind = PropertyValueKind::kText};
}

template <typename Record, typename Value>
PropertyDescription DescribeSettingsMember(
    std::string_view name, const internal::DerivedSettingsMember<Record, Value>&) {
    return {.name = name, .value_kind = SettingsValueKind<Value>()};
}

template <typename Record>
PropertyDescription DescribeSettingsMember(std::string_view name,
                                           const internal::SettingsSeedMember<Record>&) {
    return {.name = name, .value_kind = PropertyValueKind::kText};
}

template <typename Record, typename Value, typename Access>
PropertyDescription DescribeSettingsMember(
    std::string_view name, const SettingsTokenMember<Record, Value, Access>& token) {
    return {.name = name,
            .value_kind = PropertyValueKind::kToken,
            .choices = token.tokens,
            .choice_titles = token.titles};
}

template <typename Records>
std::span<const PropertyDescription> SettingsDescriptions() {
    using Record = typename Records::Record;
    static const std::vector<PropertyDescription> descriptions = [] {
        std::vector<PropertyDescription> described;
        for (const SettingsRecordProperty<Record>& property : kSettingsProperties<Records>) {
            std::visit(
                [&described, &property](const auto& held) {
                    described.push_back(std::visit(
                        [&property](const auto& member) {
                            return DescribeSettingsMember(property.name, member);
                        },
                        held));
                },
                property.member);
            described.back().title = property.title;
            described.back().editable = property.editable();
        }
        return described;
    }();
    return descriptions;
}

// The value each kind of settings member holds, as a property value: a
// count as a number, a path as its text.

template <typename Record, template <typename, typename> class Access>
std::optional<PropertyValue> ReadSettingsMember(
    const Record& record, const Access<Record, double>& member) {
    return member.in_const(record);
}

template <typename Record>
std::optional<PropertyValue> ReadSettingsMember(
    const Record& record, const SettingsRecordMember<Record, std::optional<double>>& member) {
    const std::optional<double>& stated = member.in_const(record);
    if (!stated.has_value()) {
        return std::nullopt;
    }
    return *stated;
}

template <typename Record, template <typename, typename> class Access>
std::optional<PropertyValue> ReadSettingsMember(
    const Record& record, const Access<Record, std::size_t>& member) {
    return static_cast<double>(member.in_const(record));
}

template <typename Record>
std::optional<PropertyValue> ReadSettingsMember(
    const Record& record, const internal::SettingsSeedMember<Record>& member) {
    return PropertyText{std::to_string(member.in_const(record))};
}

template <typename Record, template <typename, typename> class Access>
std::optional<PropertyValue> ReadSettingsMember(const Record& record,
                                                const Access<Record, std::string>& member) {
    return PropertyText{member.in_const(record)};
}

template <typename Record, typename Value, typename Access>
std::optional<PropertyValue> ReadSettingsMember(
    const Record& record, const SettingsTokenMember<Record, Value, Access>& token) {
    return TokenStandingFor(token.member.in_const(record), token.tokens, token.values);
}

template <typename Records>
std::vector<PropertyReading> ReadSettingsProperties(const VehicleProject& project) {
    using Record = typename Records::Record;
    const Record* const record = Records::RecordIn(project);
    if (const auto missing = internal::MissingSettingsRecord<Records>(record)) {
        throw std::invalid_argument(*missing);
    }
    // The descriptions list the properties in the order this loop reads them.
    const std::span<const PropertyDescription> descriptions = SettingsDescriptions<Records>();
    std::vector<PropertyReading> readings;
    readings.reserve(descriptions.size());
    configuration::IntegrationStateFamilies states;
    if constexpr (std::is_same_v<Records, internal::SettingsRecords<ProjectSettings::kSimulationSettings>>)
        states = internal::ProjectIntegrationStates(project);
    for (std::size_t index = 0; index < descriptions.size(); ++index) {
        const auto& property = kSettingsProperties<Records>[index];
        if (!property.available(*record) || (property.applies && !property.applies(states))) {
            continue;
        }
        auto description = descriptions[index];
        if (property.section)
            description.section = property.section(states);
        readings.push_back({std::move(description),
                            std::visit(
                                [record](const auto& held) {
                                    return std::visit(
                                        [record](const auto& member) {
                                            return ReadSettingsMember(*record, member);
                                        },
                                        held);
                                },
                                property.member)});
    }
    return readings;
}

}  // namespace

std::span<const PropertyDescription> DescribeElementProperties(ElementKind kind) {
    return VisitElementKind(kind, []<typename Kind>(Kind) -> std::span<const PropertyDescription> {
        static const auto descriptions = Descriptions<Kind>(nullptr);
        return descriptions;
    });
}

std::optional<SubjectLink> ElementPropertyLink(ElementKind kind) {
    if (kind == ElementKind::kSeriesSpringViscousDamper ||
        kind == ElementKind::kPointToPointSeriesSpringBilinearDamper) {
        return SubjectLink{{"Internal force settings", "内力数值设置"},
                           ProjectSettings::kSimulationSettings};
    }
    return std::nullopt;
}

std::vector<PropertyDescription> DescribeElementProperties(ElementKind kind,
                                                           InitialStateReferenceFrame frame) {
    return VisitElementKind(kind,
                            [frame]<typename Kind>(Kind) { return Descriptions<Kind>(&frame); });
}

std::span<const PropertyDescription> DescribeSettingsProperties(ProjectSettings settings) {
    return internal::VisitProjectSettings(
        settings, []<typename Records>(Records) { return SettingsDescriptions<Records>(); });
}

std::expected<const PropertyDescription*, std::string> DescribeElementProperty(
    ElementKind kind, std::string_view property_name) {
    const std::span<const PropertyDescription> descriptions = DescribeElementProperties(kind);
    const auto described =
        std::ranges::find(descriptions, property_name, &PropertyDescription::name);
    if (described == descriptions.end()) {
        return std::unexpected("a " + std::string(vehicle_project::DescribeElementKind(kind)) +
                               " has no property named '" + std::string(property_name) + "'");
    }
    return std::to_address(described);
}

std::variant<forces::TimeFunctionSample, TimeCurvePlot> PreviewTimeValue(
    const forces::TimeValue& input, const std::string& field, bool with_derivative,
    std::optional<std::array<double, 2>> range, std::size_t pixel_width) {
    if (pixel_width == 0 || pixel_width > 4096)
        throw std::invalid_argument("the time plot width must be between 1 and 4096 pixels");
    if (range && (!std::isfinite((*range)[0]) || !std::isfinite((*range)[1]) ||
                  (*range)[0] >= (*range)[1]))
        throw std::invalid_argument("a time plot needs an increasing finite range");

    std::vector<double> stops;
    const forces::CompiledTimeFunction function(input, field, stops);
    const auto* curve = std::get_if<forces::TimeCurve>(&input);
    if (!curve) return function.Evaluate(0.0);

    const auto& points = curve->points;
    const double first = points.front().time_seconds, last = points.back().time_seconds;
    const auto [left, right] = range.value_or(std::array{first, last});
    std::vector<double> times;
    for (std::size_t i = 0; i <= pixel_width; ++i)
        times.push_back(std::lerp(left, right, static_cast<double>(i) / pixel_width));

    // Mark the stated knots, even when a nearly uniform spline uses a regular grid.
    TimeCurvePlot plot;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto [time, value] = points[i];
        if (left <= time && time <= right) {
            times.push_back(time);
            plot.nodes.push_back({time, value});
        }
        if (i > 0) {
            const double mid = std::midpoint(points[i - 1].time_seconds, time);
            if (left <= mid && mid <= right) times.push_back(mid);
        }
    }
    std::ranges::sort(times);
    times.erase(std::ranges::unique(times).begin(), times.end());

    // Keep the flat holds separate from the one-sided slopes at the two knots.
    std::vector<TimeCurvePlot::Point> inside;
    for (double time : times) {
        const auto [value, rate] = function.Evaluate(time);
        if (!std::isfinite(value) || (with_derivative && !std::isfinite(rate)))
            throw std::invalid_argument(field + " has a non-finite preview value");
        plot.values.push_back({time, value});
        if (!with_derivative) continue;
        if (time == left && left < first)
            plot.derivative_segments.push_back({{left, rate}, {std::min(first, right), rate}});
        if (first <= time && time <= last) inside.push_back({time, rate});
        if (time == first || time == last) plot.derivative_endpoints.push_back({time, rate});
        if (time == right) {
            if (!inside.empty()) plot.derivative_segments.push_back(std::move(inside));
            if (right > last)
                plot.derivative_segments.push_back({{std::max(last, left), rate}, {right, rate}});
        }
    }
    return plot;
}

std::expected<const PropertyDescription*, std::string> DescribeSubjectProperty(
    const PropertySubject& subject, std::string_view property_name) {
    if (const auto* const element = std::get_if<ElementReference>(&subject)) {
        if (IsWorldOrigin(*element))
            return std::unexpected("the world origin is read-only");
        return DescribeElementProperty(element->kind, property_name);
    }
    if (const auto* sequence = std::get_if<SequenceSubject>(&subject)) {
        return internal::OperationsFor(*sequence).describe(*sequence, property_name);
    }
    if (std::holds_alternative<InstanceSubject>(subject)) {
        if (property_name == kInstanceName.name)
            return &kInstanceName;
        return std::unexpected("an instance has no property named '" + std::string(property_name) + "'");
    }
    const ProjectSettings settings = std::get<ProjectSettings>(subject);
    const std::span<const PropertyDescription> descriptions = DescribeSettingsProperties(settings);
    const auto described =
        std::ranges::find(descriptions, property_name, &PropertyDescription::name);
    if (described == descriptions.end()) {
        return std::unexpected("the " + std::string(internal::DescribeProjectSettings(settings)) +
                               " have no property named '" + std::string(property_name) + "'");
    }
    return std::to_address(described);
}

bool CanRemoveSubject(const PropertySubject& subject) {
    if (const auto* element = std::get_if<ElementReference>(&subject))
        return element->kind != ElementKind::kVisualAxes && !IsWorldOrigin(*element);
    return std::holds_alternative<InstanceSubject>(subject);
}

std::vector<std::string> CollectElementNames(const VehicleProject& project, ElementKind kind) {
    return VisitElementKind(kind, [&project]<typename Kind>(Kind) {
        std::vector<std::string> names;
        const auto append = [&](const auto& model, const std::string& path) {
            if (const auto* records = Kind::Records(model))
                for (const auto& record : *records)
                    names.push_back(vehicle_project::SubsystemObjectAddress(path, record.*Kind::kElementName));
        };
        append(project, {});
        vehicle_project::VisitSubsystemInstances(project, [&](const auto& instance, const auto& path) {
            append(instance.model, path);
        });
        return names;
    });
}

std::vector<ElementReference> ReferenceCandidates(const VehicleProject& project,
                                                 const std::string& owner,
                                                 const PropertyDescription& property) {
    if (property.frame_use)
        return FrameCandidates(project, owner, *property.frame_use);
    const auto collect = [&](const auto& model) {
        std::vector<ElementReference> candidates;
        const auto append = [&](const auto& level, const std::string& path) {
            for (const auto kind : property.referenced_kinds)
                VisitElementKind(kind, [&]<typename Kind>(Kind) {
                    if (const auto* records = Kind::Records(level))
                        for (const auto& record : *records)
                            candidates.push_back({kind, vehicle_project::SubsystemObjectAddress(
                                                           path, record.*Kind::kElementName)});
                });
        };
        append(model, {});
        if (property.references_subsystems)
            vehicle_project::VisitSubsystemInstances(model, [&](const auto& instance,
                                                                const auto& path) {
                append(instance.model, path);
            });
        return candidates;
    };
    if (owner.empty())
        return collect(project);
    return collect(vehicle_project::SubsystemInstanceAt(project.subsystems, owner).model);
}

std::vector<PropertyReading> ReadSubjectProperties(const VehicleProject& project,
                                                   const PropertySubject& subject) {
    if (const auto* instance = std::get_if<InstanceSubject>(&subject)) {
        const auto& record =
            vehicle_project::SubsystemInstanceAt(project.subsystems, instance->path);
        return {{kInstanceName, ElementOwnName{record.name}}};
    }
    if (const auto* element = std::get_if<ElementReference>(&subject)) {
        if (IsWorldOrigin(*element))
            return {};
        const auto separator = element->name.rfind('/');
        if (separator == std::string::npos)
            return VisitElementKind(element->kind, [&]<typename Kind>(Kind) {
                return ReadProperties<Kind>(project, element->name, *element, &project.initial_state);
            });
        const auto scope = element->name.substr(0, separator);
        const auto& instance = vehicle_project::SubsystemInstanceAt(project.subsystems, scope);
        const auto& model = instance.model;
        return VisitElementKind(element->kind, [&]<typename Kind>(Kind) {
            return ReadProperties<Kind>(model, element->name.substr(separator + 1), *element,
                                        model.initial_state ? &*model.initial_state : nullptr);
        });
    }
    if (const auto* sequence = std::get_if<SequenceSubject>(&subject)) {
        return internal::OperationsFor(*sequence).read(project, *sequence);
    }
    const ProjectSettings settings = std::get<ProjectSettings>(subject);
    return internal::VisitProjectSettings(settings, [&project]<typename Records>(Records) {
        return ReadSettingsProperties<Records>(project);
    });
}

}  // namespace orvd::vehicle_project_editing
