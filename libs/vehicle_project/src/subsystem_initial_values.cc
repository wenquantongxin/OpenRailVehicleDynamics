#include <algorithm>
#include <array>
#include <set>
#include <tuple>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "vehicle_project_initial_state_fields.h"
#include "vehicle_project_json_reading_and_writing.h"

namespace orvd::vehicle_project {
namespace {

using configuration::strict_json::ElementPath;
using configuration::strict_json::Json;
using configuration::strict_json::RequireArray;
using configuration::strict_json::RequireExactKeys;
using configuration::strict_json::RequireFiniteNumber;
using configuration::strict_json::RequireObject;
using configuration::strict_json::RequireString;

constexpr std::array kAxes{"x", "y", "z"};
using PartialVector = std::array<std::optional<double>, 3>;

void RequireObjectAddress(std::string_view address, const std::string& path) {
    if (address.empty() || address.front() == '/' || address.back() == '/' ||
        address.contains("//"))
        throw std::invalid_argument(path +
                                    " must be a relative object address with nonempty segments");
}

// The first field in each initial record identifies its owner. All remaining
// fields can be assigned, with exactly the same names as in the complete record.
template <typename Row, typename Action>
void VisitProperties(Action action) {
    std::apply([&](auto, auto... fields) { (action(fields), ...); },
               internal::InitialFields(std::type_identity<Row>{}));
}

template <typename Row, typename Value>
InitialPropertyOverride ReadProperty(const Json& value, const std::string& path,
                                     internal::InitialField<Row, Value> field, auto mark) {
    if constexpr (std::same_as<Value, Eigen::Vector3d>) {
        RequireObject(value, path);
        PartialVector components;
        for (const auto& [axis, number] : value.items()) {
            const auto found = std::ranges::find(kAxes, axis);
            if (found == kAxes.end())
                throw std::invalid_argument(path + "." + axis + " is an unknown axis");
            mark("." + axis);
            components[found - kAxes.begin()] = RequireFiniteNumber(number, path + "." + axis);
        }
        return {field.key, components};
    } else {
        mark("");
        if constexpr (std::same_as<Value, double>)
            return {field.key, RequireFiniteNumber(value, path)};
        else {
            RequireExactKeys(value, path, {"w", "x", "y", "z"});
            const auto number = [&](const char* key) {
                return RequireFiniteNumber(value.at(key), path + "." + key);
            };
            return {field.key,
                    Eigen::Quaterniond(number("w"), number("x"), number("y"), number("z"))};
        }
    }
}

Json EncodeProperty(const InitialPropertyOverride& property) {
    if (const auto* number = std::get_if<double>(&property.value))
        return *number;
    if (const auto* components = std::get_if<PartialVector>(&property.value)) {
        Json object = Json::object();
        for (std::size_t i = 0; i < components->size(); ++i)
            if ((*components)[i])
                object[kAxes[i]] = *(*components)[i];
        return object;
    }
    const auto& q = std::get<Eigen::Quaterniond>(property.value);
    return {{"w", q.w()}, {"x", q.x()}, {"y", q.y()}, {"z", q.z()}};
}

template <typename Kind>
bool ApplyInitialValues(const SubsystemInitialOverride& assignment, const std::string& address,
                        ResolvedSubsystemInitialState& block) {
    auto& rows = block.initial_state.*Kind::kInitialRecords;
    auto row = std::ranges::find(rows, address, Kind::kInitialName);
    if (row == rows.end())
        return false;
    for (const auto& property : assignment.properties) {
        VisitProperties<typename Kind::InitialRecord>([&](auto field) {
            if (property.property != field.key)
                return;
            auto& value = (*row).*field.member;
            using Value = std::remove_cvref_t<decltype(value)>;
            if constexpr (std::same_as<Value, Eigen::Vector3d>) {
                const auto& components = std::get<PartialVector>(property.value);
                for (std::size_t i = 0; i < components.size(); ++i)
                    if (components[i])
                        value[i] = *components[i];
            } else {
                value = std::get<Value>(property.value);
            }
        });
    }
    return true;
}

void CollectInitialStates(const SubsystemDefinition& model, const std::string& path,
                          std::vector<ResolvedSubsystemInitialState>& states,
                          std::vector<InitialOverrideBindingError>* unresolved) {
    if (model.initial_state) {
        auto& local = states.emplace_back(path, *model.initial_state).initial_state;
        VisitInitialRecordKinds([&]<typename Kind>(Kind) {
            for (auto& row : local.*Kind::kInitialRecords)
                row.*Kind::kInitialName = SubsystemObjectAddress(path, row.*Kind::kInitialName);
        });
    }
    for (const auto& instance : model.subsystems) {
        const auto child = SubsystemObjectAddress(path, instance.name);
        CollectInitialStates(*instance.model, child, states, unresolved);
        for (const auto& assignment : instance.initial_values) {
            const auto address = SubsystemObjectAddress(child, assignment.target);
            const auto owner = address.substr(0, address.rfind('/'));
            const auto block =
                std::ranges::find(states, owner, &ResolvedSubsystemInitialState::instance_path);
            VisitElementKind(assignment.kind, [&]<typename Kind>(Kind) {
                if constexpr (KindWithInitialRecord<Kind>) {
                    if (block != states.end() && ApplyInitialValues<Kind>(assignment, address, *block))
                        return;
                    if (!unresolved)
                        throw InitialOverrideBindingError(child, assignment.kind, assignment.target);
                    // Separate rows may assign different components of the same target.
                    if (std::ranges::none_of(*unresolved, [&](const auto& issue) {
                            return issue.instance_path == child && issue.kind == assignment.kind &&
                                   issue.target == assignment.target;
                        }))
                        unresolved->emplace_back(child, assignment.kind, assignment.target);
                }
            });
        }
    }
}

}  // namespace

std::string SubsystemObjectAddress(const std::string& instance_path,
                                   const std::string& relative_address) {
    return instance_path.empty() ? relative_address : instance_path + "/" + relative_address;
}

std::optional<std::string_view> ProjectLocalNameError(std::string_view name) {
    if (name.empty())
        return "an element's name cannot be empty";
    if (name.contains('/'))
        return "a local name cannot contain '/': it separates subsystem instances";
    return {};
}

InitialOverrideBindingError::InitialOverrideBindingError(const std::string& instance,
                                                         ElementKind element_kind,
                                                         const std::string& object)
    : std::invalid_argument("subsystem instance '" + instance + "' initial_values target '" + object +
                            "' has no initial record for " + std::string(ElementKindWord(element_kind))),
      instance_path(instance), kind(element_kind), target(object) {}

std::vector<ResolvedSubsystemInitialState> ResolveSubsystemInitialStates(
    const SubsystemDefinition& model, std::vector<InitialOverrideBindingError>* unresolved) {
    std::vector<ResolvedSubsystemInitialState> result;
    CollectInitialStates(model, "", result, unresolved);
    return result;
}

namespace internal {

void ValidateSubsystemNames(const Json& model, const std::string& path) {
    const auto check = [](const Json& rows, const char* field, const std::string& at) {
        for (std::size_t i = 0; i < rows.size(); ++i) {
            const auto declared = rows[i].find(field);
            if (declared == rows[i].end())
                continue;  // Visual parts can receive generated local names.
            const auto& name = declared->get_ref<const std::string&>();
            if (auto error = ProjectLocalNameError(name))
                throw std::invalid_argument(ElementPath(at, i) + "." + field + " '" + name +
                                            "': " + std::string(*error));
        }
    };
    for (const auto& [family, rows] : model.at("vehicle_definition").items()) {
        if (!rows.is_array())
            continue;
        const auto at = path + ".vehicle_definition." + family;
        check(rows, "name", at);
        for (std::size_t i = 0; i < rows.size(); ++i) {
            for (const auto& [key, value] : rows[i].items()) {
                if (!key.ends_with("_frame_name") && key != "body_name")
                    continue;
                const auto& address = value.get_ref<const std::string&>();
                if (!address.empty())
                    RequireObjectAddress(address, ElementPath(at, i) + "." + key);
            }
        }
    }
    const auto& contact = model.at("contact_declaration");
    if (!contact.is_null()) {
        check(contact.at("carriers"), "carrier_name", path + ".contact_declaration.carriers");
        check(contact.at("interfaces"), "interface_name", path + ".contact_declaration.interfaces");
    }
    const auto& visual = model.at("visual_definition");
    if (visual.contains("parts"))
        check(visual.at("parts"), "name", path + ".visual_definition.parts");
}

namespace {

using AssignedProperties = std::set<std::pair<std::string, std::string>>;

template <typename Kind>
SubsystemInitialOverride ReadOverride(ElementKind kind, const Json& row, const std::string& path,
                                      AssignedProperties& assigned) {
    RequireObject(row, path);
    if (!row.contains("target"))
        throw std::invalid_argument(path + ".target is required");
    auto target = RequireString(row.at("target"), path + ".target");
    RequireObjectAddress(target, path + ".target");
    SubsystemInitialOverride result{kind, std::move(target), {}};
    for (const auto& [key, data] : row.items()) {
        if (key == "target")
            continue;
        const auto property_path = path + "." + key;
        std::optional<InitialPropertyOverride> property;
        VisitProperties<typename Kind::InitialRecord>([&](auto field) {
            if (key != field.key)
                return;
            const auto mark = [&](const std::string& suffix) {
                if (!assigned.emplace(result.target, key + suffix).second)
                    throw std::invalid_argument(property_path + suffix + " assigns '" +
                                                result.target + "' twice");
            };
            property = ReadProperty(data, property_path, field, mark);
        });
        if (!property)
            throw std::invalid_argument(property_path + " is an unknown initial property");
        result.properties.push_back(std::move(*property));
    }
    return result;
}

}  // namespace

std::vector<SubsystemInitialOverride> DecodeSubsystemInitialValues(const Json& value,
                                                                   const std::string& path) {
    RequireObject(value, path);
    std::vector<SubsystemInitialOverride> assignments;
    std::vector<std::string_view> families;
    for (auto kind : kElementKinds) {
        VisitElementKind(kind, [&]<typename Kind>(Kind) {
            if constexpr (KindWithInitialRecord<Kind>) {
                families.push_back(Kind::kInitialRecordsKey);
                const auto rows = value.find(Kind::kInitialRecordsKey);
                if (rows == value.end())
                    return;
                const auto at = path + "." + Kind::kInitialRecordsKey;
                RequireArray(*rows, at);
                AssignedProperties assigned;
                for (std::size_t i = 0; i < rows->size(); ++i)
                    assignments.push_back(
                        ReadOverride<Kind>(kind, rows->at(i), ElementPath(at, i), assigned));
            }
        });
    }
    configuration::strict_json::RequireObjectKeys(value, path, families, {});
    return assignments;
}

Json EncodeSubsystemInitialValues(const std::vector<SubsystemInitialOverride>& overrides) {
    Json result = Json::object();
    for (const auto& row : overrides) {
        VisitElementKind(row.kind, [&]<typename Kind>(Kind) {
            if constexpr (KindWithInitialRecord<Kind>) {
                Json item{{"target", row.target}};
                for (const auto& property : row.properties)
                    item[property.property] = EncodeProperty(property);
                result[Kind::kInitialRecordsKey].push_back(std::move(item));
            }
        });
    }
    configuration::strict_json::RequireFiniteJsonNumbers(result, "initial_values");
    return result;
}

}  // namespace internal
}  // namespace orvd::vehicle_project
