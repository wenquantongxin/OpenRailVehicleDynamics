#include "visual_definition_json.h"

#include <array>
#include <iterator>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_set>
#include <utility>

#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project {
namespace {

using namespace configuration::strict_json;

const Json& Field(const Json& object, const char* key, const std::string& path) {
    const auto it = object.find(key);
    if (it == object.end()) {
        ThrowExpected(path + "." + key, "present");
    }
    return *it;
}

// Take the fields represented by typed values out of the object. Its remaining
// fields travel with the same record, including labels and their local anchors.
std::string TakeText(Json& object, const char* key, const std::string& path) {
    std::string text = RequireString(Field(object, key, path), path + "." + key);
    object.erase(key);
    return text;
}

constexpr std::string_view kRgbFormat = "an RGB string like #1890A4 (#RRGGBB)";

std::string CheckedColor(const std::string& text, const std::string& path) {
    auto color = ParseVisualColor(text);
    if (!color)
        ThrowExpected(path + ".color ('" + text + "')", kRgbFormat);
    return std::move(*color);
}

double TakeNumber(Json& object, const char* key, const std::string& path) {
    const double number = RequireFiniteNumber(Field(object, key, path), path + "." + key);
    object.erase(key);
    return number;
}

Eigen::Vector3d TakeVector(Json& object, const char* key, const std::string& path) {
    const Json& array = Field(object, key, path);
    const std::string place = path + "." + key;
    if (!array.is_array() || array.size() != 3) {
        ThrowExpected(place, "a three-component array in meters");
    }
    Eigen::Vector3d vector;
    for (std::size_t index = 0; index < 3; ++index) {
        vector[static_cast<Eigen::Index>(index)] =
            RequireFiniteNumber(array[index], ElementPath(place, index));
    }
    object.erase(key);
    return vector;
}

Json EncodeVector(const Eigen::Vector3d& vector) {
    return Json::array({vector.x(), vector.y(), vector.z()});
}

Json ReadExtraFields(const std::string& text, const std::string& path) {
    Json object = ParseStrictJson(text);
    RequireObject(object, path);
    return object;
}

constexpr std::pair<const char*, double VisualWheelSection::*> kSectionFields[]{
    {"width_meters", &VisualWheelSection::width_meters},
    {"back_face_offset_meters", &VisualWheelSection::back_face_offset_meters},
    {"flange_height_meters", &VisualWheelSection::flange_height_meters},
    {"flange_thickness_meters", &VisualWheelSection::flange_thickness_meters},
    {"rim_depth_meters", &VisualWheelSection::rim_depth_meters},
    {"web_thickness_meters", &VisualWheelSection::web_thickness_meters},
    {"hub_radius_meters", &VisualWheelSection::hub_radius_meters},
    {"hub_length_meters", &VisualWheelSection::hub_length_meters},
};

Json EncodeWheelSection(const VisualWheelSection& section, const std::string& path) {
    auto wheel = ReadExtraFields(section.extra_fields, path);
    for (const auto& [key, member] : kSectionFields)
        wheel[key] = section.*member;
    return wheel;
}

void ReadPart(VisualDefinition& visual, Json object, std::size_t order, const std::string& name,
              const std::string& path) {
    object.erase("name");
    const std::string body = TakeText(object, "body_name", path);
    const std::string shape = TakeText(object, "shape", path);
    if (shape == "axes") {
        visual.axes.push_back(
            {.name = name,
             .body_name = body,
             .origin_in_body_frame_meters = TakeVector(object, "origin_in_body_frame_meters", path),
             .length_meters = TakeNumber(object, "length_meters", path),
             .part_order = order,
             .extra_fields = object.dump()});
        return;
    }
    const std::string appearance = TakeText(object, "appearance", path);
    std::optional<std::string> color;
    if (const auto field = object.find("color"); field != object.end()) {
        if (!field->is_string())
            ThrowExpected(path + ".color", kRgbFormat);
        color = CheckedColor(field->get_ref<const std::string&>(), path);
        object.erase(field);
    }
    if (shape == "box") {
        visual.boxes.push_back(
            {.name = name,
             .body_name = body,
             .appearance = appearance,
             .color = color,
             .center_in_body_frame_meters = TakeVector(object, "center_in_body_frame_meters", path),
             .size_meters = TakeVector(object, "size_meters", path),
             .corner_radius_meters =
                 object.contains("corner_radius_meters")
                     ? std::optional(TakeNumber(object, "corner_radius_meters", path))
                     : std::nullopt,
             .part_order = order,
             .extra_fields = object.dump()});
    } else if (shape == "cylinder") {
        visual.cylinders.push_back(
            {.name = name,
             .body_name = body,
             .appearance = appearance,
             .color = color,
             .start_in_body_frame_meters = TakeVector(object, "start_in_body_frame_meters", path),
             .end_in_body_frame_meters = TakeVector(object, "end_in_body_frame_meters", path),
             .radius_meters = TakeNumber(object, "radius_meters", path),
             .part_order = order,
             .extra_fields = object.dump()});
    } else if (shape == "sphere") {
        visual.spheres.push_back(
            {.name = name,
             .body_name = body,
             .appearance = appearance,
             .color = color,
             .center_in_body_frame_meters = TakeVector(object, "center_in_body_frame_meters", path),
             .radius_meters = TakeNumber(object, "radius_meters", path),
             .part_order = order,
             .extra_fields = object.dump()});
    } else {
        ThrowExpected(path + ".shape", "box, cylinder, sphere or axes");
    }
}

template <class Part>
Json EncodePart(const Part& part, const std::string& path) {
    Json object = ReadExtraFields(part.extra_fields, path);
    object["name"] = part.name;
    object["body_name"] = part.body_name;
    if constexpr (std::is_same_v<Part, VisualAxes>) {
        object["shape"] = "axes";
        object["origin_in_body_frame_meters"] = EncodeVector(part.origin_in_body_frame_meters);
        object["length_meters"] = part.length_meters;
    } else {
        object["appearance"] = part.appearance;
        if (part.color) {
            object["color"] = CheckedColor(*part.color, path);
        }
        if constexpr (std::is_same_v<Part, VisualCylinder>) {
            object["shape"] = "cylinder";
            object["start_in_body_frame_meters"] = EncodeVector(part.start_in_body_frame_meters);
            object["end_in_body_frame_meters"] = EncodeVector(part.end_in_body_frame_meters);
            object["radius_meters"] = part.radius_meters;
        } else {
            object["center_in_body_frame_meters"] = EncodeVector(part.center_in_body_frame_meters);
            if constexpr (std::is_same_v<Part, VisualBox>) {
                object["shape"] = "box";
                object["size_meters"] = EncodeVector(part.size_meters);
                if (part.corner_radius_meters) {
                    object["corner_radius_meters"] = *part.corner_radius_meters;
                }
            } else {
                object["shape"] = "sphere";
                object["radius_meters"] = part.radius_meters;
            }
        }
    }
    return object;
}

}  // namespace

namespace internal {

VisualDefinition DecodeVisualDefinition(const Json& value, const std::string& path) {
    RequireObject(value, path);
    Json extra = value;
    if (TakeText(extra, "length_unit", path) != "meter") {
        ThrowExpected(path + ".length_unit", "meter");
    }
    const std::string parts_path = path + ".parts";
    const Json& parts = Field(value, "parts", path);
    RequireArray(parts, parts_path);
    VisualDefinition visual;
    std::unordered_set<std::string> names;
    for (std::size_t index = 0; index < parts.size(); ++index) {
        const Json& object = parts[index];
        const std::string place = ElementPath(parts_path, index);
        RequireObject(object, place);
        if (object.contains("name")) {
            const std::string name = RequireString(object.at("name"), place + ".name");
            if (name.empty() || !names.insert(name).second) {
                ThrowExpected(place + ".name ('" + name + "')",
                              "a nonempty unique visual part name");
            }
        }
    }
    for (std::size_t index = 0; index < parts.size(); ++index) {
        const Json& object = parts[index];
        std::string name = object.value("name", std::string{});
        if (name.empty()) {
            std::size_t suffix = index;
            do {
                name = "part_" + std::to_string(suffix++);
            } while (!names.insert(name).second);
        }
        ReadPart(visual, object, index, name, ElementPath(parts_path, index));
    }
    extra.erase("parts");
    if (extra.contains("wheel_visual")) {
        auto& wheel = extra.at("wheel_visual");
        const std::string wheel_path = path + ".wheel_visual";
        RequireObject(wheel, wheel_path);
        auto& section = visual.wheel_section.emplace();
        for (const auto& [key, member] : kSectionFields) {
            section.*member = TakeNumber(wheel, key, wheel_path);
        }
        section.extra_fields = wheel.dump();
        extra.erase("wheel_visual");
    }
    visual.extra_fields = extra.dump();
    return visual;
}

Json EncodeVisualDefinition(const VisualDefinition& visual, const std::string& path) {
    Json object = ReadExtraFields(visual.extra_fields, path);
    object["length_unit"] = "meter";
    Json& parts = object["parts"] = Json::array();
    VisitVisualPartsInOrder(visual, [&](const auto& part) {
        parts.push_back(EncodePart(part, ElementPath(path + ".parts", parts.size())));
    });
    if (visual.wheel_section)
        object["wheel_visual"] = EncodeWheelSection(*visual.wheel_section, path + ".wheel_visual");
    RequireFiniteJsonNumbers(object, path);
    return object;
}

}  // namespace internal

std::string SerializeVisualDefinition(const VisualDefinition& visual) {
    return internal::EncodeVisualDefinition(visual, "$").dump();
}

ProjectVisuals CollectProjectVisuals(const SubsystemDefinition& model) {
    ProjectVisuals visuals;
    const auto collect = [&](const SubsystemDefinition& definition, const std::string& path) {
        if (!definition.visual_definition)
            return;
        visuals.instances.emplace_back(path, definition);
        if (definition.visual_definition->wheel_section) {
            auto section = std::ranges::find_if(visuals.wheel_sections, [&](const auto& group) {
                return group.definition.visual_definition->wheel_section ==
                       definition.visual_definition->wheel_section;
            });
            if (section == visuals.wheel_sections.end()) {
                visuals.wheel_sections.push_back({definition, {}});
                section = std::prev(visuals.wheel_sections.end());
            }
            if (definition.wheel_rail_contact_declaration) {
                auto& interfaces = section->interfaces;
                for (const auto& interface : definition.wheel_rail_contact_declaration->interfaces)
                    interfaces.push_back(SubsystemObjectAddress(path, interface.interface_name));
            }
        }
    };
    collect(model, {});
    VisitSubsystemInstances(model, [&](const SubsystemInstance& instance, const std::string& path) {
        collect(instance.model, path);
    });
    return visuals;
}

std::string SerializeProjectVisuals(const ProjectVisuals& visuals) {
    Json parts = Json::array();
    for (const auto& [path, definition] : visuals.instances) {
        VisitVisualPartsInOrder(*definition.visual_definition, [&](const auto& part) {
            Json record = EncodePart(part, ElementPath("$.parts", parts.size()));
            record["name"] = configuration::SolverObjectName(SubsystemObjectAddress(path, part.name));
            record["body_name"] =
                configuration::SolverObjectName(SubsystemObjectAddress(path, part.body_name));
            parts.push_back(std::move(record));
        });
    }
    Json wheels = Json::array();
    for (const auto& [definition, interfaces] : visuals.wheel_sections) {
        if (interfaces.empty())
            continue;
        const auto& section = *definition.visual_definition->wheel_section;
        Json names = Json::array();
        for (const auto& interface : interfaces)
            names.push_back(configuration::SolverObjectName(interface));
        wheels.push_back({{"section", EncodeWheelSection(section, "$.wheel_sections")},
                          {"interfaces", std::move(names)}});
    }
    Json value{{"length_unit", "meter"},
               {"parts", std::move(parts)},
               {"wheel_sections", std::move(wheels)}};
    RequireFiniteJsonNumbers(value, "$");
    return value.dump();
}

VisualDefinition ReadVisualDefinitionFromFile(const std::filesystem::path& file) {
    return internal::DecodeVisualDefinition(
        ParseStrictJson(ReadWholeFile(file, "visual definition file")), "$");
}

}  // namespace orvd::vehicle_project
