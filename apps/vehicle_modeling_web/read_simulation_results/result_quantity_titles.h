#pragma once

#include <string_view>

namespace orvd::read_simulation_results {

struct QuantityTitle {
    std::string_view quantity;
    std::string_view english;
    std::string_view chinese;
};

// In a coupling table force_newtons is a single term, not a spring's resultant.
inline constexpr QuantityTitle kCouplingLoadTitles[] = {
    {"torque_newton_metres", "Coupling torque", "耦合力矩"},
    {"force_newtons", "Coupling force", "耦合力"},
    {"is_unique", "Unique", "是否唯一"},
};

inline constexpr QuantityTitle kQuantityTitles[] = {
    {"force_x_unique", "Unique force X", "X 向力是否唯一"},
    {"force_y_unique", "Unique force Y", "Y 向力是否唯一"},
    {"force_z_unique", "Unique force Z", "Z 向力是否唯一"},
    {"torque_x_unique", "Unique torque X", "X 向力矩是否唯一"},
    {"torque_y_unique", "Unique torque Y", "Y 向力矩是否唯一"},
    {"torque_z_unique", "Unique torque Z", "Z 向力矩是否唯一"},
    {"track_station_meters", "Track station", "线路里程"},
    {"lateral_meters", "Lateral displacement", "横移"},
    {"yaw_radians", "Yaw angle", "摇头角"},
    {"rail_profile_reference_marker_track_station_meters", "Rail profile reference station", "钢轨廓形基准点里程"},
    {"contact_patch_count", "Contact patch count", "接触斑数"},
    {"normal_force_newtons", "Normal force", "法向力"},
    {"longitudinal_force_newtons", "Longitudinal force", "纵向力"},
    {"lateral_force_newtons", "Lateral force", "横向力"},
    {"longitudinal_slip", "Longitudinal slip", "纵滑率"},
    {"sideslip_tangent", "Sideslip tangent", "侧偏正切"},
    {"travel_angle_radians", "Travel angle", "行进角"},
    {"spin_radians_per_second", "Spin angular velocity", "自旋角速度"},
    {"vertical_support_force_on_wheel_newtons", "Vertical support force on wheel", "车轮竖向支承力"},
    {"total_force_on_wheel_in_carrier_track_frame_x_newtons", "Total force on wheel X", "车轮合力 X 分量"},
    {"total_force_on_wheel_in_carrier_track_frame_y_newtons", "Total force on wheel Y", "车轮合力 Y 分量"},
    {"total_force_on_wheel_in_carrier_track_frame_z_newtons", "Total force on wheel Z", "车轮合力 Z 分量"},
    {"primary_patch_ordinal", "Primary patch ordinal", "主接触斑序号"},
    {"primary_patch_normal_force_newtons", "Primary patch normal force", "主接触斑法向力"},
    {"longitudinal_force_on_wheel_newtons", "Primary patch longitudinal force on wheel", "主接触斑作用于车轮的纵向力"},
    {"lateral_force_on_wheel_newtons", "Primary patch lateral force on wheel", "主接触斑作用于车轮的横向力"},
    {"longitudinal_force_on_wheel_in_contact_frame_newtons", "Longitudinal force on wheel", "作用于车轮的纵向力"},
    {"lateral_force_on_wheel_in_contact_frame_newtons", "Lateral force on wheel", "作用于车轮的横向力"},
    {"contact_frame_angle_radians", "Contact frame angle", "接触坐标系角度"},
    {"contact_point_in_carrier_track_frame_x_meters", "Contact point X", "接触点 X 坐标"},
    {"contact_point_in_carrier_track_frame_y_meters", "Contact point Y", "接触点 Y 坐标"},
    {"contact_point_in_carrier_track_frame_z_meters", "Contact point Z", "接触点 Z 坐标"},
    {"force_on_wheel_in_carrier_track_frame_x_newtons", "Force on wheel X", "车轮受力 X 分量"},
    {"force_on_wheel_in_carrier_track_frame_y_newtons", "Force on wheel Y", "车轮受力 Y 分量"},
    {"force_on_wheel_in_carrier_track_frame_z_newtons", "Force on wheel Z", "车轮受力 Z 分量"},
    {"length_meters", "Length", "长度"},
    {"length_rate_meters_per_second", "Length rate", "长度变化率"},
    {"spring_force_newtons", "Spring force", "弹簧力"},
    {"damping_force_newtons", "Damping force", "阻尼力"},
    {"hysteresis_force_newtons", "Hysteresis force", "滞回力"},
    {"force_newtons", "Resultant force", "合力"},
    {"force_x_newtons", "Joint reaction force X", "关节反力 X 分量"},
    {"force_y_newtons", "Joint reaction force Y", "关节反力 Y 分量"},
    {"force_z_newtons", "Joint reaction force Z", "关节反力 Z 分量"},
    {"torque_x_newton_metres", "Joint reaction torque X", "关节反力矩 X 分量"},
    {"torque_y_newton_metres", "Joint reaction torque Y", "关节反力矩 Y 分量"},
    {"torque_z_newton_metres", "Joint reaction torque Z", "关节反力矩 Z 分量"},
    {"position_x_meters", "Position X", "位置 X"},
    {"position_y_meters", "Position Y", "位置 Y"},
    {"position_z_meters", "Position Z", "位置 Z"},
    {"orientation_w", "Orientation quaternion W", "姿态四元数 W"},
    {"orientation_x", "Orientation quaternion X", "姿态四元数 X"},
    {"orientation_y", "Orientation quaternion Y", "姿态四元数 Y"},
    {"orientation_z", "Orientation quaternion Z", "姿态四元数 Z"},
    {"linear_velocity_x_meters_per_second", "Linear velocity X", "线速度 X 分量"},
    {"linear_velocity_y_meters_per_second", "Linear velocity Y", "线速度 Y 分量"},
    {"linear_velocity_z_meters_per_second", "Linear velocity Z", "线速度 Z 分量"},
    {"angular_velocity_x_radians_per_second", "Angular velocity X", "角速度 X 分量"},
    {"angular_velocity_y_radians_per_second", "Angular velocity Y", "角速度 Y 分量"},
    {"angular_velocity_z_radians_per_second", "Angular velocity Z", "角速度 Z 分量"},
    {"position_x", "Position X", "位置 X"},
    {"position_y", "Position Y", "位置 Y"},
    {"position_z", "Position Z", "位置 Z"},
    {"linear_velocity_x", "Linear velocity X", "线速度 X 分量"},
    {"linear_velocity_y", "Linear velocity Y", "线速度 Y 分量"},
    {"linear_velocity_z", "Linear velocity Z", "线速度 Z 分量"},
    {"angular_velocity_x", "Angular velocity X", "角速度 X 分量"},
    {"angular_velocity_y", "Angular velocity Y", "角速度 Y 分量"},
    {"angular_velocity_z", "Angular velocity Z", "角速度 Z 分量"},
    {"stored_quaternion_w", "Stored quaternion W", "存储四元数 W"},
    {"stored_quaternion_x", "Stored quaternion X", "存储四元数 X"},
    {"stored_quaternion_y", "Stored quaternion Y", "存储四元数 Y"},
    {"stored_quaternion_z", "Stored quaternion Z", "存储四元数 Z"},
    {"joint_displacement", "Joint displacement", "关节位移"},
    {"joint_linear_rate", "Joint linear velocity", "关节线速度"},
    {"joint_angle", "Joint angle", "关节角"},
    {"joint_angular_rate", "Joint angular rate", "关节角速度"},
    {"roll", "Roll angle", "滚转角"},
    {"pitch", "Pitch angle", "俯仰角"},
    {"yaw", "Yaw angle", "偏航角"},
    {"internal_force", "Internal force", "内力"},
};

}  // namespace orvd::read_simulation_results
