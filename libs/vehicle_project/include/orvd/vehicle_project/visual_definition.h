#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace orvd::vehicle_project {

inline constexpr std::array<std::string_view, 6> kVisualAppearances{"shell",     "glass",  "floor",
                                                                    "structure", "accent", "dark"};

struct VisualColorChoice {
    std::string_view rgb;
    std::string_view en;
    std::string_view zh;
};

// Each column shows one hue family, from dark to light.
inline constexpr auto kVisualColors = std::to_array<VisualColorChoice>({
    {"#822845", "Wine red", "酒红"},       {"#674324", "Umber", "深褐"},
    {"#676823", "Olive", "橄榄黄"},        {"#225840", "Pine green", "松绿"},
    {"#164F60", "Deep cyan", "深青"},      {"#263E78", "Navy blue", "藏蓝"},
    {"#613461", "Aubergine", "茄紫"},      {"#42474A", "Graphite", "石墨灰"},
    {"#B54133", "Brick red", "砖红"},      {"#BF5D1C", "Burnt orange", "焦橙"},
    {"#A38017", "Ochre", "赭黄"},          {"#178258", "Jade green", "翡翠绿"},
    {"#00849B", "Lake cyan", "湖青"},      {"#3F59C2", "Royal blue", "宝蓝"},
    {"#913C78", "Plum", "梅紫"},           {"#756F68", "Warm gray", "暖灰"},
    {"#DE6A55", "Coral", "珊瑚红"},        {"#E88A32", "Tangerine", "橘橙"},
    {"#D1AC24", "Golden yellow", "金黄"},  {"#3AA790", "Sea green", "海绿"},
    {"#32B3CA", "Bright cyan", "亮青"},    {"#809CEC", "Cornflower blue", "矢车菊蓝"},
    {"#B66AAB", "Orchid", "兰紫"},         {"#9EA19A", "Silver gray", "银灰"},
});

// Any six-digit sRGB colour is valid. Return uppercase #RRGGBB or no value for invalid text.
[[nodiscard]] std::optional<std::string> ParseVisualColor(std::string_view text);

// Positions are in the owning body's frame. part_order preserves the order
// shared by all shapes in the file. Extra fields retain labels and other
// presentation data outside the editable geometry.
struct VisualBox {
    std::string name;
    std::string body_name;
    std::string appearance{"structure"};
    std::optional<std::string> color{};
    Eigen::Vector3d center_in_body_frame_meters{Eigen::Vector3d::Zero()};
    Eigen::Vector3d size_meters{Eigen::Vector3d::Ones()};
    std::optional<double> corner_radius_meters{};
    std::size_t part_order{};
    std::string extra_fields{"{}"};
    bool operator==(const VisualBox&) const = default;
};

struct VisualCylinder {
    std::string name;
    std::string body_name;
    std::string appearance{"structure"};
    std::optional<std::string> color{};
    Eigen::Vector3d start_in_body_frame_meters{Eigen::Vector3d::Zero()};
    Eigen::Vector3d end_in_body_frame_meters{Eigen::Vector3d::UnitX()};
    double radius_meters{0.1};
    std::size_t part_order{};
    std::string extra_fields{"{}"};
    bool operator==(const VisualCylinder&) const = default;
};

struct VisualSphere {
    std::string name;
    std::string body_name;
    std::string appearance{"structure"};
    std::optional<std::string> color{};
    Eigen::Vector3d center_in_body_frame_meters{Eigen::Vector3d::Zero()};
    double radius_meters{0.1};
    std::size_t part_order{};
    std::string extra_fields{"{}"};
    bool operator==(const VisualSphere&) const = default;
};

struct VisualAxes {
    std::string name;
    std::string body_name;
    Eigen::Vector3d origin_in_body_frame_meters{Eigen::Vector3d::Zero()};
    double length_meters{1.0};
    std::size_t part_order{};
    std::string extra_fields{"{}"};
    bool operator==(const VisualAxes&) const = default;
};

struct VisualWheelSection {
    double width_meters{};
    double back_face_offset_meters{};
    double flange_height_meters{};
    double flange_thickness_meters{};
    double rim_depth_meters{};
    double web_thickness_meters{};
    double hub_radius_meters{};
    double hub_length_meters{};
    std::string extra_fields{"{}"};
    bool operator==(const VisualWheelSection&) const = default;
};

struct VisualDefinition {
    std::vector<VisualBox> boxes{};
    std::vector<VisualCylinder> cylinders{};
    std::vector<VisualSphere> spheres{};
    std::vector<VisualAxes> axes{};
    std::optional<VisualWheelSection> wheel_section{};
    std::string extra_fields{"{}"};
    bool operator==(const VisualDefinition&) const = default;
};

template <typename Visitor>
void VisitVisualPartsInOrder(const VisualDefinition& visual, Visitor&& visitor) {
    using Part = std::variant<const VisualBox*, const VisualCylinder*, const VisualSphere*,
                              const VisualAxes*>;
    std::vector<Part> parts;
    parts.reserve(visual.boxes.size() + visual.cylinders.size() + visual.spheres.size() +
                  visual.axes.size());
    const auto append = [&parts](const auto& records) {
        for (const auto& record : records) {
            parts.emplace_back(&record);
        }
    };
    append(visual.boxes);
    append(visual.cylinders);
    append(visual.spheres);
    append(visual.axes);
    std::stable_sort(parts.begin(), parts.end(), [](const Part& left, const Part& right) {
        const auto order = [](const auto* record) { return record->part_order; };
        return std::visit(order, left) < std::visit(order, right);
    });
    for (const Part& part : parts) {
        std::visit([&visitor](const auto* record) { visitor(*record); }, part);
    }
}

[[nodiscard]] std::size_t NextVisualPartOrder(const VisualDefinition& visual);
[[nodiscard]] std::string SerializeVisualDefinition(const VisualDefinition& visual);
[[nodiscard]] VisualDefinition ReadVisualDefinitionFromFile(const std::filesystem::path& file);

void RequireValidVisualPart(const VisualBox& box);
void RequireValidVisualPart(const VisualCylinder& cylinder);
void RequireValidVisualPart(const VisualSphere& sphere);
void RequireValidVisualPart(const VisualAxes& axes);
void RequireValidVisualWheelSection(const VisualWheelSection& wheel);

// Follow the references in display roles and wheel labels. Editable parts
// follow their body through the ordinary element reference machinery.
void RenameVisualBodyReferences(VisualDefinition& visual, const std::string& old_name,
                                const std::string& new_name);
void RemoveVisualBodyReferences(VisualDefinition& visual, const std::string& name);
void RenameVisualInterfaceLabel(VisualDefinition& visual, const std::string& old_name,
                                const std::string& new_name);
void RemoveVisualInterfaceLabel(VisualDefinition& visual, const std::string& name);
void RemoveVisualCarrierBinding(VisualDefinition& visual, const std::string& body_name);

}  // namespace orvd::vehicle_project
