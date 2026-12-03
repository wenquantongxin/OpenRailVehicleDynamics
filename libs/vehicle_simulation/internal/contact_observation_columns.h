#pragma once

#include <array>

namespace orvd::vehicle_simulation {

inline constexpr std::array kObservationJoinKey{"sample_index", "time_nanoseconds"};

// In TSV order. Each metadata field names the same column in the observation table.
struct ContactObservationColumn {
    const char* metadata_key;
    const char* suffix;
};
inline constexpr ContactObservationColumn kBodyTrackColumns[]{
    {"station_column", ".track_station_meters"},
    {"lateral_column", ".lateral_meters"},
    {"yaw_column", ".yaw_radians"}};
inline constexpr ContactObservationColumn kContactInterfaceColumns[]{
    {"station_column", ".rail_profile_reference_marker_track_station_meters"},
    {"patch_count_column", ".contact_patch_count"},
    {"support_force_column", ".vertical_support_force_on_wheel_newtons"},
    {"normal_force_column", ".normal_force_newtons"}};
inline constexpr ContactObservationColumn kContactForceColumns[]{
    {"x", ".total_force_on_wheel_in_carrier_track_frame_x_newtons"},
    {"y", ".total_force_on_wheel_in_carrier_track_frame_y_newtons"},
    {"z", ".total_force_on_wheel_in_carrier_track_frame_z_newtons"}};

}  // namespace orvd::vehicle_simulation
