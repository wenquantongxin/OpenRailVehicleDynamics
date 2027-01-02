#include "orvd/vehicle_project/visual_definition.h"

#include <cmath>
#include <stdexcept>

#include "strict_json.h"

namespace orvd::vehicle_project {
namespace {

using configuration::strict_json::Json;

void Require(bool condition, const std::string& name, const char* requirement) {
    if (!condition) {
        throw std::invalid_argument("visual part '" + name + "': " + requirement);
    }
}

bool PositiveLength(double length) {
    return std::isfinite(length) && length > 0.0;
}

void RequireSolidAppearance(const std::string& name, const std::string& appearance) {
    Require(std::ranges::find(kVisualAppearances, appearance) != kVisualAppearances.end(), name,
            "choose a declared appearance");
}

Json* FindField(Json& object, const char* key) {
    const auto found = object.find(key);
    return found != object.end() ? &*found : nullptr;
}

void ReplaceBodyName(Json& binding, const char* key, const std::string& old_name,
                     const std::string& new_name) {
    if (Json* name = FindField(binding, key); name && *name == old_name) {
        *name = new_name;
    }
}

void EraseMatchingRows(Json* array, const char* field, const std::string& name) {
    if (array && array->is_array()) {
        std::erase_if(array->get_ref<Json::array_t&>(), [&](const Json& row) {
            const auto found = row.find(field);
            return found != row.end() && *found == name;
        });
    }
}

template <class Change>
void EditDisplayBindings(VisualDefinition& visual, Change change) {
    Json extra = Json::parse(visual.extra_fields);
    if (Json* bindings = FindField(extra, "display_bindings"); bindings && bindings->is_object()) {
        change(*bindings);
        visual.extra_fields = extra.dump();
    }
}

template <class Change>
void EditWheelLabels(VisualDefinition& visual, Change change) {
    if (!visual.wheel_section) {
        return;
    }
    auto& text = visual.wheel_section->extra_fields;
    Json wheel = Json::parse(text);
    if (Json* labels = FindField(wheel, "labels"); labels && labels->is_array()) {
        change(*labels);
        text = wheel.dump();
    }
}

}  // namespace

std::optional<std::string> ParseVisualColor(std::string_view text) {
    if (text.size() != 7 || text.front() != '#' ||
        text.find_first_not_of("0123456789ABCDEFabcdef", 1) != std::string_view::npos)
        return std::nullopt;
    std::string color(text);
    for (char& digit : color) {
        if (digit >= 'a' && digit <= 'f')
            digit = static_cast<char>(digit - 'a' + 'A');
    }
    return color;
}

std::size_t NextVisualPartOrder(const VisualDefinition& visual) {
    std::size_t next{};
    const auto collect = [&next](const auto& records) {
        for (const auto& part : records) {
            next = std::max(next, part.part_order + 1);
        }
    };
    collect(visual.boxes);
    collect(visual.cylinders);
    collect(visual.spheres);
    collect(visual.axes);
    return next;
}

void RequireValidVisualPart(const VisualBox& box) {
    RequireSolidAppearance(box.name, box.appearance);
    Require(box.center_in_body_frame_meters.allFinite(), box.name, "the centre must be finite");
    Require(box.size_meters.allFinite() && box.size_meters.minCoeff() > 0.0, box.name,
            "all three sides must be finite and positive");
    const double radius = box.corner_radius_meters.value_or(0.0);
    Require(radius >= 0.0 && radius <= 0.5 * box.size_meters.minCoeff(), box.name,
            "the corner radius must be between zero and half the shortest side");
}

void RequireValidVisualPart(const VisualCylinder& cylinder) {
    RequireSolidAppearance(cylinder.name, cylinder.appearance);
    Require(cylinder.start_in_body_frame_meters.allFinite() &&
                cylinder.end_in_body_frame_meters.allFinite() &&
                cylinder.start_in_body_frame_meters != cylinder.end_in_body_frame_meters,
            cylinder.name, "the ends must be finite and distinct");
    Require(PositiveLength(cylinder.radius_meters), cylinder.name,
            "the radius must be finite and positive");
}

void RequireValidVisualPart(const VisualSphere& sphere) {
    RequireSolidAppearance(sphere.name, sphere.appearance);
    Require(sphere.center_in_body_frame_meters.allFinite(), sphere.name,
            "the centre must be finite");
    Require(PositiveLength(sphere.radius_meters), sphere.name,
            "the radius must be finite and positive");
}

void RequireValidVisualPart(const VisualAxes& axes) {
    Require(axes.origin_in_body_frame_meters.allFinite(), axes.name, "the origin must be finite");
    Require(PositiveLength(axes.length_meters), axes.name,
            "the axis length must be finite and positive");
}

void RequireValidVisualWheelSection(const VisualWheelSection& wheel) {
    for (const double length :
         {wheel.width_meters, wheel.back_face_offset_meters, wheel.flange_height_meters,
          wheel.flange_thickness_meters, wheel.rim_depth_meters, wheel.web_thickness_meters,
          wheel.hub_radius_meters, wheel.hub_length_meters}) {
        if (!PositiveLength(length)) {
            throw std::invalid_argument(
                "wheel_visual: all eight section lengths must be finite and positive");
        }
    }
    if (wheel.back_face_offset_meters >= wheel.width_meters) {
        throw std::invalid_argument("wheel_visual: the back face must lie within the wheel width");
    }
}

void RenameVisualBodyReferences(VisualDefinition& visual, const std::string& old_name,
                                const std::string& new_name) {
    EditDisplayBindings(visual, [&](Json& bindings) {
        if (Json* carbody = FindField(bindings, "carbody")) {
            ReplaceBodyName(*carbody, "body_name", old_name, new_name);
        }
        if (Json* bogies = FindField(bindings, "bogies"); bogies && bogies->is_array()) {
            for (Json& bogie : *bogies) {
                ReplaceBodyName(bogie, "body_name", old_name, new_name);
                if (Json* members = FindField(bogie, "member_body_names");
                    members && members->is_array()) {
                    for (Json& member : *members) {
                        if (member == old_name) {
                            member = new_name;
                        }
                    }
                }
            }
        }
        if (Json* carriers = FindField(bindings, "carriers"); carriers && carriers->is_array()) {
            for (Json& carrier : *carriers) {
                ReplaceBodyName(carrier, "carrier_body_name", old_name, new_name);
            }
        }
    });
}

void RemoveVisualBodyReferences(VisualDefinition& visual, const std::string& name) {
    EditDisplayBindings(visual, [&](Json& bindings) {
        if (Json* carbody = FindField(bindings, "carbody");
            carbody && carbody->contains("body_name") && carbody->at("body_name") == name) {
            *carbody = nullptr;
        }
        Json* bogies = FindField(bindings, "bogies");
        EraseMatchingRows(bogies, "body_name", name);
        if (bogies && bogies->is_array()) {
            for (Json& bogie : *bogies) {
                if (Json* members = FindField(bogie, "member_body_names");
                    members && members->is_array()) {
                    std::erase(members->get_ref<Json::array_t&>(), Json(name));
                }
            }
        }
        EraseMatchingRows(FindField(bindings, "carriers"), "carrier_body_name", name);
    });
}

void RenameVisualInterfaceLabel(VisualDefinition& visual, const std::string& old_name,
                                const std::string& new_name) {
    EditWheelLabels(visual, [&](Json& labels) {
        for (Json& label : labels) {
            ReplaceBodyName(label, "interface_name", old_name, new_name);
        }
    });
}

void RemoveVisualInterfaceLabel(VisualDefinition& visual, const std::string& name) {
    EditWheelLabels(visual,
                    [&](Json& labels) { EraseMatchingRows(&labels, "interface_name", name); });
}

void RemoveVisualCarrierBinding(VisualDefinition& visual, const std::string& body_name) {
    EditDisplayBindings(visual, [&](Json& bindings) {
        EraseMatchingRows(FindField(bindings, "carriers"), "carrier_body_name", body_name);
    });
}

}  // namespace orvd::vehicle_project
