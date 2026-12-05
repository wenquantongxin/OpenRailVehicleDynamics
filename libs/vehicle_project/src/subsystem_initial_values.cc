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

template <typename Value>
void ReadProperty(const Json& input, const std::string& path, Value& result, auto mark) {
    if constexpr (std::same_as<Value, Eigen::Vector3d>) {
        RequireObject(input, path);
        for (const auto& [axis, number] : input.items()) {
            const auto found = std::ranges::find(kAxes, axis);
            if (found == kAxes.end())
                throw std::invalid_argument(path + "." + axis + " is an unknown axis");
            mark("." + axis);
            result[found - kAxes.begin()] = RequireFiniteNumber(number, path + "." + axis);
        }
    } else {
        mark("");
        if constexpr (std::same_as<Value, double>) {
            result = RequireFiniteNumber(input, path);
        } else {
            RequireExactKeys(input, path, {"w", "x", "y", "z"});
            const auto number = [&](const char* key) {
                return RequireFiniteNumber(input.at(key), path + "." + key);
            };
            result = Eigen::Quaterniond(number("w"), number("x"), number("y"), number("z"));
        }
    }
}

void CollectInitialStates(const SubsystemDefinition& model, const std::string& path,
                          std::vector<ResolvedSubsystemInitialState>& states) {
    if (model.initial_state) {
        auto& local = states.emplace_back(path, *model.initial_state).initial_state;
        VisitInitialRecordKinds([&]<typename Kind>(Kind) {
            for (auto& row : local.*Kind::kInitialRecords)
                row.*Kind::kInitialName = SubsystemObjectAddress(path, row.*Kind::kInitialName);
        });
    }
    for (const auto& instance : model.subsystems)
        CollectInitialStates(instance.model, SubsystemObjectAddress(path, instance.name), states);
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

std::vector<ResolvedSubsystemInitialState> ResolveSubsystemInitialStates(const SubsystemDefinition& model) {
    std::vector<ResolvedSubsystemInitialState> result;
    CollectInitialStates(model, "", result);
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
auto* FindInitialRecord(SubsystemDefinition& model, std::string_view target) {
    auto* owner = &model;
    for (auto slash = target.find('/'); slash != target.npos; slash = target.find('/')) {
        auto& children = owner->subsystems;
        const auto child = std::ranges::find(children, target.substr(0, slash), &SubsystemInstance::name);
        if (child == children.end()) {
            owner = nullptr;
            break;
        }
        owner = &child->model;
        target.remove_prefix(slash + 1);
    }
    typename Kind::InitialRecord* result = nullptr;
    if (owner && owner->initial_state) {
        auto& records = (*owner->initial_state).*Kind::kInitialRecords;
        const auto found = std::ranges::find(records, target, Kind::kInitialName);
        if (found != records.end())
            result = &*found;
    }
    return result;
}

template <typename Kind>
void ApplyRow(SubsystemDefinition& model, const std::string& address, const Json& row,
              const std::string& path, AssignedProperties& assigned) {
    RequireObject(row, path);
    if (!row.contains("target"))
        throw std::invalid_argument(path + ".target is required");
    const auto target = RequireString(row.at("target"), path + ".target");
    RequireObjectAddress(target, path + ".target");
    auto* record = FindInitialRecord<Kind>(model, target);
    if (!record)
        throw std::invalid_argument(path + ".target: instance '" + address +
                                    "' has no initial record for '" + target + "'");
    for (const auto& [key, data] : row.items()) {
        if (key == "target")
            continue;
        const auto property_path = path + "." + key;
        bool matched = false;
        VisitProperties<typename Kind::InitialRecord>([&](auto field) {
            if (key != field.key)
                return;
            matched = true;
            ReadProperty(data, property_path, (*record).*field.member, [&](const std::string& suffix) {
                if (!assigned.emplace(target, key + suffix).second)
                    throw std::invalid_argument(property_path + suffix + " assigns '" + target + "' twice");
            });
        });
        if (!matched)
            throw std::invalid_argument(property_path + " is an unknown initial property");
    }
}

}  // namespace

void ApplyManifestInitialValues(SubsystemDefinition& model, const Json& value,
                                const std::string& address, const std::string& path) {
    RequireObject(value, path);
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
                    ApplyRow<Kind>(model, address, rows->at(i), ElementPath(at, i), assigned);
            }
        });
    }
    configuration::strict_json::RequireObjectKeys(value, path, families, {});
}

}  // namespace internal
}  // namespace orvd::vehicle_project
