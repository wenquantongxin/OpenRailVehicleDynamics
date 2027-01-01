#include "orvd/vehicle_simulation/simulation_result_curves.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <initializer_list>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "orvd/vehicle_simulation/simulation_result_directory.h"

namespace {

using namespace orvd::vehicle_simulation;
namespace fs = std::filesystem;

constexpr std::int64_t kPeriod = 1'000'000;
constexpr int kLastSample = 4096;

void Require(bool condition, const char* reason) {
    if (!condition) throw std::runtime_error(reason);
}

void WriteFixture(const fs::path& directory) {
    fs::create_directories(directory);
    auto metadata = OpenSimulationResultFile(directory / "metadata.json");
    metadata << R"json({
        "continuous_state_observation_contract":{"start_time_nanoseconds":0,"terminal_time_nanoseconds":4096000000,
          "sample_period_nanoseconds":1000000,"sample_count":4097},
        "numerical_execution_contract":{"coordinate_layout":{
          "physical_positions":{"start":0,"size":11},"physical_velocities":{"start":11,"size":10},
          "internal_state":{"start":21,"size":1},"coordinate_blocks":[
            {"owner":"car.1.wheel","family":"quaternion","joint_kind":"free_quaternion","coordinate_start":0,"size":4,
             "position_unit":"stored_quaternion","quaternion_order":"wxyz","rotation_convention":"R_WB",
             "physical_velocity_start":11,"physical_velocity_size":3,"physical_velocity_kind":"angular_velocity",
             "coordinate_velocity_unit":"stored_quaternion/s","physical_velocity_expression_frame":"world"},
            {"owner":"car.1.wheel","family":"translation","joint_kind":"free_translation","coordinate_start":4,"size":3,
             "position_unit":"m","position_expression_frame":"world","physical_velocity_start":14,"physical_velocity_size":3,
             "physical_velocity_kind":"linear_velocity","coordinate_velocity_unit":"m/s","physical_velocity_expression_frame":"world"},
            {"owner":"axle","family":"angle","joint_kind":"revolute","coordinate_start":7,"size":1,"position_unit":"rad",
             "physical_velocity_start":17,"physical_velocity_size":1,"physical_velocity_kind":"joint_angular_rate",
             "coordinate_velocity_unit":"rad/s","physical_velocity_expression_frame":"joint_axis_in_parent_frame"},
            {"owner":"pivot","family":"angle","joint_kind":"ball_rpy","coordinate_start":8,"size":3,"position_unit":"rad",
             "angle_order":"roll_pitch_yaw","rotation_convention":"R_FM=Rz(yaw)*Ry(pitch)*Rx(roll)",
             "physical_velocity_start":18,"physical_velocity_size":3,"physical_velocity_kind":"angular_velocity",
             "coordinate_velocity_unit":"rad/s","physical_velocity_expression_frame":"parent_joint_frame"},
            {"owner":"spring.1","family":"series_force","joint_kind":"series_force","internal_state_start":0,"physical_state_start":21,"size":1,"unit":"N"}
          ]}},
        "physical_observation_contract":{"force_frame":"carrier_projection_track_T",
          "carriers":[{"name":"car.1.wheel","yaw_basis":"wheel_axle_heading_in_track_T_positive_right",
            "station_column":"car.1.wheel.track_station_meters","lateral_column":"car.1.wheel.lateral_meters","yaw_column":"car.1.wheel.yaw_radians"}],
          "interfaces":[{"name":"car.1.right","station_column":"car.1.right.rail_profile_reference_marker_track_station_meters",
            "patch_count_column":"car.1.right.contact_patch_count","support_force_column":"car.1.right.vertical_support_force_on_wheel_newtons",
            "normal_force_column":"car.1.right.normal_force_newtons","force_columns":{
              "x":"car.1.right.total_force_on_wheel_in_carrier_track_frame_x_newtons","y":"car.1.right.total_force_on_wheel_in_carrier_track_frame_y_newtons",
              "z":"car.1.right.total_force_on_wheel_in_carrier_track_frame_z_newtons"}}]},
        "contact_observation_contract":{"interface_totals_frame":"carrier-projection Track-T axes"}
    })json";
    metadata.close();

    constexpr auto clock = "sample_index\ttime_nanoseconds\ttime_seconds\t";
    auto observations = OpenSimulationResultFile(directory / "observations.tsv");
    observations << clock << "car.1.wheel.lateral_meters\tcar.1.wheel.yaw_radians\tframe.main.lateral_meters\tcar.1.right.normal_force_newtons\n";
    auto patches = OpenSimulationResultFile(directory / "contact_patches.tsv");
    patches << clock << "interface_name\tpatch_ordinal\tnormal_force_newtons\n";
    auto states = OpenSimulationResultFile(directory / "continuous_states.tsv");
    states << clock << "q.0\tq.1\tq.2\tq.3\tq.4\tq.5\tq.6\tq.7\tq.8\tq.9\tq.10\t"
                    << "v.0\tv.1\tv.2\tv.3\tv.4\tv.5\tv.6\tv.7\tv.8\tv.9\tz.0\n";
    auto linear = OpenSimulationResultFile(directory / "point_to_point_linear_spring_dampers.tsv");
    auto hysteresis = OpenSimulationResultFile(directory / "point_to_point_hysteretic_springs.tsv");
    linear << clock << "element_name\tdamping_force_newtons\n";
    hysteresis << clock << "element_name\thysteresis_force_newtons\n";
    auto contacts = OpenSimulationResultFile(directory / "point_plane_contacts.tsv");
    contacts << clock << "element_name\tpenetration_meters\tslip_speed_meters_per_second\t"
                      << "normal_force_newtons\tforce_on_point_in_world_z_newtons\n";
    auto springs = OpenSimulationResultFile(directory / "revolute_spring_dampers.tsv");
    springs << clock << "element_name\ttorque_newton_metres\n";
    auto torques = OpenSimulationResultFile(directory / "coupling_torques.tsv");
    auto forces = OpenSimulationResultFile(directory / "coupling_forces.tsv");
    torques << clock << "element_name\tjoint_name\ttorque_newton_metres\tis_unique\n";
    forces << clock << "element_name\tjoint_name\tforce_newtons\tis_unique\n";
    constexpr std::array pattern{0, 19, 4, -7, 8, 3};
    for (int sample = 0; sample <= kLastSample; ++sample) {
        const auto keys = std::to_string(sample) + '\t' + std::to_string(sample * kPeriod) +
                          '\t' + std::to_string(sample * 0.001) + '\t';
        torques << keys << "gear\tunit.axle\t" << sample << "\t1\n"
                << keys << "gear\thinge\t" << sample + 1 << '\t' << (sample != kLastSample) << '\n'
                << keys << "rack\tunit.axle\t" << -sample << "\t1\n";
        forces << keys << "rack\tslide\t" << 2 * sample << "\t1\n";
        const auto value = pattern[sample % pattern.size()];
        observations << keys << value << '\t' << -value << "\t0\t42\n";
        if (sample != 2050) {
            patches << keys << "car.1.left\t0\t" << 2 * sample << '\n' << keys << "car.1.right\t0\t" << sample << '\n';
            if (sample != 2048) patches << keys << "car.1.right\t1\t" << kLastSample + sample << '\n';
        }
        states << keys << "1\t0\t0\t0\t0\t0\t2\t3\t0\t8\t0\t0\t0\t4\t0\t0\t5\t6\t0\t9\t0\t7\n";
        linear << keys << "member.A\t1\n" << keys << "member.B\t2\n";
        hysteresis << keys << "member.A\t9\n";
        contacts << keys << "ground\t0.001\t0\t100\t-100\n";
        springs << keys << "spring\t-0.75\n";
    }
    observations.close();
    patches.close();
    states.close();
    linear.close();
    hysteresis.close();
    contacts.close();
    springs.close();
    torques.close();
    forces.close();
}

std::size_t Channel(const std::vector<ResultCurveChannel>& channels, std::string_view column,
                    std::string_view object, std::string_view unit, std::optional<int> patch = {}) {
    const auto found = std::ranges::find_if(channels, [&](const auto& channel) {
        return channel.column_name == column && channel.object == object && channel.patch_ordinal == patch;
    });
    if (found == channels.end() || found->unit != unit)
        throw std::runtime_error("missing or mislabelled channel " + std::string(column) + " for " + std::string(object));
    return static_cast<std::size_t>(found - channels.begin());
}

void CheckSegment(const std::vector<ResultCurvePoint>& points, std::initializer_list<ResultCurvePoint> expected) {
    Require(std::ranges::equal(points, expected, [](const auto& actual, const auto& wanted) {
        return actual.time_nanoseconds == wanted.time_nanoseconds && actual.value == wanted.value;
    }), "unexpected sample time, value or order in the curve segment");
}

void VerifyCurves(const fs::path& directory) {
    SimulationResultCurves result(directory);
    Require(result.start_time_nanoseconds() == 0 && result.terminal_time_nanoseconds() == kLastSample * kPeriod &&
            result.tables().size() == 9, "wrong result time range or set of available tables");
    const auto& observed = result.channels("observations.tsv");
    const auto lateral = Channel(observed, "car.1.wheel.lateral_meters", "car.1.wheel", "m");
    const auto yaw = Channel(observed, "car.1.wheel.yaw_radians", "car.1.wheel", "rad");
    Channel(observed, "frame.main.lateral_meters", "frame.main", "m");  // Representative body only in the header.
    Channel(observed, "car.1.right.normal_force_newtons", "car.1.right", "N");
    const std::array selection{yaw, lateral};
    const auto peaks = result.ReadWindow("observations.tsv", selection, 0, 5 * kPeriod, 1);
    CheckSegment(peaks.at(0).segments.at(0), {{0, 0}, {kPeriod, -19}, {3 * kPeriod, 7}, {5 * kPeriod, -3}});
    CheckSegment(peaks.at(1).segments.at(0), {{0, 0}, {kPeriod, 19}, {3 * kPeriod, -7}, {5 * kPeriod, 3}});
    const auto raw = result.ReadWindow("observations.tsv", selection, kPeriod + 1, 4 * kPeriod, 8);
    CheckSegment(raw.at(1).segments.at(0), {{2 * kPeriod, 4}, {3 * kPeriod, -7}, {4 * kPeriod, 8}});
    using Values = std::vector<std::optional<double>>;
    for (const auto time : {2 * kPeriod, 3 * kPeriod - 1}) {
        const auto sample = result.ReadSample("observations.tsv", selection, time);
        Require(sample.time_nanoseconds == 2 * kPeriod && sample.values == Values{-4, 4},
                "cursor must select the original sample even when the plot omitted it");
    }
    const auto before = result.ReadSample("observations.tsv", selection, -1);
    Require(!before.time_nanoseconds && before.values == Values{std::nullopt, std::nullopt},
            "there is no cursor sample before the first output");
    const auto after = result.ReadSample("observations.tsv", selection, kLastSample * kPeriod + 1);
    Require(after.time_nanoseconds == kLastSample * kPeriod && after.values == Values{-8, 8},
            "cursor after the last output must keep its time and values");

    const auto& state = result.channels("continuous_states.tsv");
    const std::array indices{
        Channel(state, "q.0", "car.1.wheel", "1"), Channel(state, "q.6", "car.1.wheel", "m"),
        Channel(state, "q.7", "axle", "rad"), Channel(state, "v.2", "car.1.wheel", "rad/s"),
        Channel(state, "v.5", "car.1.wheel", "m/s"), Channel(state, "v.6", "axle", "rad/s"),
        Channel(state, "z.0", "spring.1", "N"), Channel(state, "q.9", "pivot", "rad"),
        Channel(state, "v.8", "pivot", "rad/s")};
    Require(state[indices[0]].reference_frame == "world" && state[indices[3]].reference_frame == "world" &&
            state[indices[5]].reference_frame == "joint_axis_in_parent_frame" &&
            state[indices[7]].reference_frame == "parent_joint_frame" &&
            state[indices[8]].reference_frame == "parent_joint_frame", "wrong orientation or physical velocity frame");
    const auto state_samples = result.ReadWindow("continuous_states.tsv", indices, 7 * kPeriod - 1, 7 * kPeriod + 1, 10);
    for (std::size_t i = 0; i < indices.size(); ++i)
        CheckSegment(state_samples.at(i).segments.at(0), {{7 * kPeriod, static_cast<double>(i + 1)}});

    const auto& patches = result.channels("contact_patches.tsv");
    const std::array patch_indices{Channel(patches, "normal_force_newtons", "car.1.right", "N", 1),
                                   Channel(patches, "normal_force_newtons", "car.1.left", "N", 0)};
    const auto contacts = result.ReadWindow("contact_patches.tsv", patch_indices, 2046 * kPeriod, 2049 * kPeriod, 1);
    const auto& intermittent = contacts.at(0).segments;
    Require(intermittent.size() == 2, "a missing patch sample must break the curve");
    CheckSegment(intermittent.at(0), {{2046 * kPeriod, 6142}, {2047 * kPeriod, 6143}});
    CheckSegment(intermittent.at(1), {{2049 * kPeriod, 6145}});
    CheckSegment(contacts.at(1).segments.at(0), {{2046 * kPeriod, 4092}, {2049 * kPeriod, 4098}});
    const auto one_patch_missing = result.ReadSample("contact_patches.tsv", patch_indices, 2048 * kPeriod + 1);
    Require(one_patch_missing.time_nanoseconds == 2048 * kPeriod &&
            one_patch_missing.values == Values{std::nullopt, 4096}, "a missing patch has no cursor value");
    const auto no_patches = result.ReadSample("contact_patches.tsv", patch_indices, 2050 * kPeriod);
    Require(no_patches.time_nanoseconds == 2050 * kPeriod &&
            no_patches.values == Values{std::nullopt, std::nullopt}, "an output may have no patch rows at all");

    // Neither the coupling nor the joint identifies a row on its own.
    const auto on = [&](const char* table, const char* coupling, const char* joint,
                        const char* quantity, const char* unit) {
        const auto& channels = result.channels(table);
        const auto found = std::ranges::find_if(channels, [&](const auto& channel) {
            return channel.object == coupling && channel.joint_name == joint &&
                   channel.quantity == quantity && channel.unit == unit;
        });
        Require(found != channels.end(), "missing coupling channel or wrong unit");
        return static_cast<std::size_t>(found - channels.begin());
    };
    const auto torque = "coupling_torques.tsv";
    const auto force = "coupling_forces.tsv";
    const std::array loads{on(torque, "gear", "unit.axle", "torque_newton_metres", "N·m"),
                           on(torque, "rack", "unit.axle", "torque_newton_metres", "N·m"),
                           on(torque, "gear", "hinge", "torque_newton_metres", "N·m"),
                           on(torque, "gear", "hinge", "is_unique", "1")};
    Require(result.ReadSample(torque, loads, 300 * kPeriod).values == Values{300, -300, 301, 1},
            "torques on the same joint or from the same coupling were mixed");
    const auto lines = result.ReadWindow(torque, loads, kPeriod, 2 * kPeriod, 10);
    CheckSegment(lines.at(0).segments.at(0), {{kPeriod, 1}, {2 * kPeriod, 2}});
    // The ambiguous last sample lies outside the window. Only this pair of names
    // carries the warning, and only for the torque, not the flag itself.
    for (std::size_t i = 0; i < loads.size(); ++i)
        Require(result.channels(torque)[loads[i]].non_unique_at_some_sample == (i == 2),
                "the warning must cover the whole run and identify just one torque");
    CheckSegment(lines.at(1).segments.at(0), {{kPeriod, -1}, {2 * kPeriod, -2}});
    CheckSegment(lines.at(2).segments.at(0), {{kPeriod, 2}, {2 * kPeriod, 3}});
    const std::array rack{on(force, "rack", "slide", "force_newtons", "N"),
                          on(force, "rack", "slide", "is_unique", "1")};
    Require(result.ReadSample(force, rack, 13 * kPeriod).values == Values{26, 1},
            "the prismatic term is missing");

    const auto check_element = [&](const char* table, const char* column, const char* name, double value) {
        const std::array index{Channel(result.channels(table), column, name, "N")};
        const auto curve = result.ReadWindow(table, index, kLastSample * kPeriod - 1, kLastSample * kPeriod, 2);
        CheckSegment(curve.at(0).segments.at(0), {{kLastSample * kPeriod, value}});
    };
    check_element("point_to_point_linear_spring_dampers.tsv", "damping_force_newtons", "member.B", 2);
    check_element("point_to_point_hysteretic_springs.tsv", "hysteresis_force_newtons", "member.A", 9);
    const auto& point_plane = result.channels("point_plane_contacts.tsv");
    Channel(point_plane, "penetration_meters", "ground", "m");
    Channel(point_plane, "slip_speed_meters_per_second", "ground", "m/s");
    const auto normal = Channel(point_plane, "normal_force_newtons", "ground", "N");
    const auto vertical = Channel(point_plane, "force_on_point_in_world_z_newtons", "ground", "N");
    Require(point_plane[normal].reference_frame.empty() &&
                point_plane[vertical].reference_frame == "world",
            "the normal force is a magnitude and the force on the point is in world axes");
    check_element("point_plane_contacts.tsv", "force_on_point_in_world_z_newtons", "ground", -100);
    const auto table = "revolute_spring_dampers.tsv";
    const auto& springs = result.channels(table);
    const std::array spring{Channel(springs, "torque_newton_metres", "spring", "N·m")};
    Require(springs.size() == 1 && springs.front().joint_name.empty() &&
                result.ReadSample(table, spring, kPeriod).values == Values{-0.75},
            "spring torque belongs to the element alone");
}

void VerifyTimeInputs(const fs::path& directory) {
    fs::create_directories(directory);
    auto metadata = OpenSimulationResultFile(directory / "metadata.json");
    metadata << R"json({
        "continuous_state_observation_contract":{"start_time_nanoseconds":0,
          "terminal_time_nanoseconds":4000000,"sample_period_nanoseconds":1000000},
        "physical_observation_contract":{}
    })json";
    metadata.close();
    const auto forces = "prescribed_forces.tsv";
    const auto commands = "revolute_spring_damper_commands.tsv";
    constexpr auto header = "sample_index\ttime_nanoseconds\ttime_seconds\telement_name\t";
    auto push = OpenSimulationResultFile(directory / forces);
    push << header << "applied_force_newtons\tforce_on_opposite_in_world_x_newtons\t"
         << "force_on_opposite_in_world_y_newtons\tforce_on_opposite_in_world_z_newtons\t"
         << "application_point_in_world_x_meters\tapplication_point_in_world_y_meters\t"
         << "application_point_in_world_z_meters\n";
    auto motor = OpenSimulationResultFile(directory / commands);
    motor << header << "nominal_angle_radians\tnominal_angular_velocity_radians_per_second\t"
          << "additional_torque_newton_metres\n";
    constexpr std::array scale{0, 2, -1, -2, 0};
    for (std::size_t i = 0; i < scale.size(); ++i) {
        const auto keys = std::to_string(i) + '\t' + std::to_string(i * kPeriod) +
                          '\t' + std::to_string(i * 0.001) + '\t';
        const int s = scale[i];
        push << keys << "unit.push\t" << 7 * s << '\t' << 2 * s << '\t' << -3 * s << '\t' << 6 * s << "\t0.25\t-0.5\t1\n";
        motor << keys << "motor\t" << 0.504 - 0.002 * i << "\t-2\t" << s << '\n';
    }
    push.close();
    motor.close();

    SimulationResultCurves result(directory);
    const auto& f = result.channels(forces);
    const std::array load{
        Channel(f, "applied_force_newtons", "unit.push", "N"),
        Channel(f, "force_on_opposite_in_world_x_newtons", "unit.push", "N"),
        Channel(f, "force_on_opposite_in_world_y_newtons", "unit.push", "N"),
        Channel(f, "force_on_opposite_in_world_z_newtons", "unit.push", "N"),
        Channel(f, "application_point_in_world_x_meters", "unit.push", "m"),
        Channel(f, "application_point_in_world_y_meters", "unit.push", "m"),
        Channel(f, "application_point_in_world_z_meters", "unit.push", "m")};
    Require(f.size() == load.size() && f[load.front()].reference_frame.empty(), "expected a signed scalar force");
    for (std::size_t i = 1; i < load.size(); ++i)
        Require(f[load[i]].reference_frame == "world", "the force vector and application point use world axes");
    const auto peaks = result.ReadWindow(forces, load, 0, 4 * kPeriod, 1);
    CheckSegment(peaks.at(0).segments.at(0), {{0, 0}, {kPeriod, 14}, {3 * kPeriod, -14}, {4 * kPeriod, 0}});
    using Values = std::vector<std::optional<double>>;
    const auto sample = result.ReadSample(forces, load, 3 * kPeriod - 1);
    Require(sample.time_nanoseconds == 2 * kPeriod && sample.values == Values{-7, -2, 3, -6, 0.25, -0.5, 1},
            "the cursor must read the original signed load and position between the plotted extrema");
    const auto& c = result.channels(commands);
    const std::array inputs{Channel(c, "nominal_angle_radians", "motor", "rad"),
                            Channel(c, "nominal_angular_velocity_radians_per_second", "motor", "rad/s"),
                            Channel(c, "additional_torque_newton_metres", "motor", "N·m")};
    Require(c.size() == inputs.size() && std::ranges::all_of(c, [](const auto& ch) { return ch.reference_frame.empty(); }) &&
                result.ReadSample(commands, inputs, 2 * kPeriod).values == Values{0.5, -2, -1},
            "wrong revolute spring-damper commands");
    const auto zoom = result.ReadWindow(commands, inputs, kPeriod, 3 * kPeriod, 8);
    CheckSegment(zoom.at(2).segments.at(0), {{kPeriod, 2}, {2 * kPeriod, -1}, {3 * kPeriod, -2}});
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    try {
        WriteFixture(argv[1]);
        VerifyCurves(argv[1]);
        VerifyTimeInputs(fs::path(argv[1]) / "time-inputs");
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
