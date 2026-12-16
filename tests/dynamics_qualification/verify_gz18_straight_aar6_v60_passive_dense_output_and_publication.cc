#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <omp.h>
#include <nlohmann/json.hpp>

#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "gz18_qualification_runner.h"
#include "orvd/configuration/simulation_sample_clock.h"
#include "scene_record_checks.h"
#include "station_series_projection.h"

namespace {

using orvd::vehicle_simulation::SimulationResultDirectory;
using orvd::dynamics_qualification::Gz18QualificationRunConfiguration;
using orvd::dynamics_qualification::QualificationRunSummary;
using orvd::dynamics_qualification::ProjectMonotoneSeriesToStationGrid;
using orvd::configuration::SimulationSampleClock;
using orvd::dynamics_qualification::RunGz18Qualification;
int failures = 0;

void Require(bool condition, std::string_view what) {
    if (!condition) {
        std::fprintf(stderr, "GZ18 straight/AAR6/V60 passive check: %.*s\n",
                     static_cast<int>(what.size()), what.data());
        ++failures;
    }
}

template <class Function>
bool Throws(Function&& function) {
    try {
        function();
    } catch (const std::exception&) {
        return true;
    }
    return false;
}

std::string ReadWholeFile(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::in | std::ios::binary);
    if (!input) {
        throw std::runtime_error("could not open " + path.string());
    }
    return std::string(std::istreambuf_iterator<char>(input),
                       std::istreambuf_iterator<char>());
}

std::vector<std::string> SplitTabs(const std::string& line) {
    std::vector<std::string> fields;
    std::size_t begin = 0;
    while (true) {
        const std::size_t end = line.find('\t', begin);
        fields.push_back(line.substr(begin, end - begin));
        if (end == std::string::npos) {
            return fields;
        }
        begin = end + 1;
    }
}

double ParseDouble(const std::string& text) {
    std::size_t consumed = 0;
    const double result = std::stod(text, &consumed);
    if (consumed != text.size() || !std::isfinite(result)) {
        throw std::runtime_error("invalid finite number in observation file");
    }
    return result;
}

bool SameTrajectoryWork(
    const orvd::integrators::ContinuousStateIntegrationStatistics& left,
    const orvd::integrators::ContinuousStateIntegrationStatistics& right) {
    return left.successful_internal_step_count ==
               right.successful_internal_step_count &&
           left.right_hand_side_evaluation_count ==
               right.right_hand_side_evaluation_count &&
           left.linear_solver_right_hand_side_evaluation_count ==
               right.linear_solver_right_hand_side_evaluation_count &&
           left.error_test_failure_count == right.error_test_failure_count &&
           left.nonlinear_solver_iteration_count ==
               right.nonlinear_solver_iteration_count &&
           left.nonlinear_solver_convergence_failure_count ==
               right.nonlinear_solver_convergence_failure_count &&
           left.linear_solver_setup_count == right.linear_solver_setup_count &&
           left.jacobian_evaluation_count == right.jacobian_evaluation_count;
}

bool SameTerminalState(const QualificationRunSummary& left,
                       const QualificationRunSummary& right) {
    return left.terminal_continuous_state.size() ==
               right.terminal_continuous_state.size() &&
           (left.terminal_continuous_state.array() ==
            right.terminal_continuous_state.array())
               .all();
}

std::size_t FindColumn(const std::vector<std::string>& header,
                       std::string_view name) {
    for (std::size_t index = 0; index < header.size(); ++index) {
        if (header[index] == name) {
            return index;
        }
    }
    throw std::runtime_error("missing observation column " +
                             std::string(name));
}

void CheckIntegerClock() {
    const SimulationSampleClock ten_seconds(10'000'000'000ULL,
                                                500'000ULL);
    const SimulationSampleClock twenty_seconds(20'000'000'000ULL,
                                                   500'000ULL);
    Require(ten_seconds.sample_count() == 20'001 &&
                twenty_seconds.sample_count() == 40'001,
            "the 0.5 ms integer clock has the wrong 10/20 s sample count");
    const auto times = ten_seconds.MakeSampleTimesSeconds();
    Require(times.front() == 0.0 && times.back() == 10.0,
            "the integer clock does not retain its unique endpoints");
    Require(times[19'999] == static_cast<double>(19'999) * 0.0005,
            "the integer-index clock differs from the WRL multiplication "
            "contract");
    Require(Throws([] {
                (void)SimulationSampleClock(1'000'001ULL, 500'000ULL);
            }),
            "a terminal time not divisible by the sample period was accepted");


}

void CheckStationProjection() {
    const std::array<double, 4> source_station{0.0, 0.008, 0.017, 0.026};
    const std::array<double, 4> source_value{0.0, 2.0e-6, -1.0e-6,
                                             5.0e-6};
    const std::array<double, 3> target_station{0.004, 0.0125, 0.0215};
    const auto projected = ProjectMonotoneSeriesToStationGrid(
        source_station, source_value, target_station);
    Require(projected.size() == 3 && projected[0] == 1.0e-6 &&
                std::abs(projected[1] - 0.5e-6) <= 1.0e-20 &&
                std::abs(projected[2] - 2.0e-6) <= 1.0e-20,
            "the adjacent-sample station projection is incorrect");
    const std::array<double, 1> uncovered{0.027};
    Require(Throws([&] {
                (void)ProjectMonotoneSeriesToStationGrid(
                    source_station, source_value, uncovered);
            }),
            "station projection silently extrapolated beyond its source");
}

void CheckAtomicDirectory(const std::filesystem::path& root) {
    const std::filesystem::path abandoned = root / "abandoned";
    {
        SimulationResultDirectory transaction(abandoned);
        std::ofstream partial(transaction.working_path() / "one-row.tsv");
        partial << "one row\n";
    }
    Require(!std::filesystem::exists(abandoned) &&
                !std::filesystem::exists(root / "abandoned.partial"),
            "an abandoned qualification directory was not cleaned");

    const std::filesystem::path successful = root / "prior-success";
    {
        SimulationResultDirectory transaction(successful);
        std::ofstream sentinel(transaction.working_path() / "sentinel.txt",
                               std::ios::out | std::ios::binary);
        sentinel << "prior success\n";
        sentinel.close();
        transaction.Publish();
    }
    Require(Throws([&] {
                (void)SimulationResultDirectory(successful);
            }) &&
                ReadWholeFile(successful / "sentinel.txt") ==
                    "prior success\n",
            "a repeated publication did not preserve the prior success");
}

void CheckConsistRun(const Gz18QualificationRunConfiguration& single,
                     const std::filesystem::path& root) {
    auto config = single;
    auto consist = nlohmann::json::parse(
        ReadWholeFile(config.orvd_data_root / "vehicle_library/gz18/consists/three_car.json"));
    auto& mechanics = consist.at("model").at("vehicle_definition");
    auto linear = mechanics.at("point_to_point_hysteretic_springs").at(0);
    mechanics.at("point_to_point_hysteretic_springs").erase(0);
    consist.at("model").at("initial_state").at("point_to_point_hysteretic_springs").erase(0);
    linear.erase("hysteresis_ratio");
    linear.erase("hysteresis_transition_speed_meters_per_second");
    linear["damping_newton_seconds_per_meter"] = 130000.0;
    mechanics.at("point_to_point_linear_spring_dampers").push_back(linear);
    for (auto& instance : consist.at("model").at("subsystems"))
        instance.at("definition") = {{"data_file", "vehicle_library/gz18/subsystem.json"}};
    const auto write_input = [&](const char* name, const nlohmann::json& value) {
        const auto path = root / name;
        std::ofstream output;
        output.exceptions(std::ios::failbit | std::ios::badbit);
        output.open(path);
        output << value.dump(2) << '\n';
        output.close();
        return path;
    };
    config.consist_path = write_input("mixed_point_to_point_consist.json", consist);

    auto vehicle = nlohmann::json::parse(ReadWholeFile(single.vehicle_definition_path));
    for (auto& frame : vehicle.at("fixed_frames")) {
        if (frame.at("name") == "front_coupler_mount")
            frame.at("position_in_body_frame_meters").at("x") = 11.401;
        if (frame.at("name") == "rear_coupler_mount")
            frame.at("position_in_body_frame_meters").at("x") = -11.402;
    }
    config.vehicle_definition_path = write_input("mechanics.json", vehicle);
    auto startup = nlohmann::json::parse(ReadWholeFile(single.resolved_startup_state_path));
    const double carbody_speed = 16.665;
    for (auto& body : startup.at("free_body_startup_states")) {
        if (body.at("body_name") == "carbody") {
            body.at("track_station_meters") = 300.0;
            body.at("body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second")
                .at("x") = carbody_speed;
        }
    }
    config.resolved_startup_state_path = write_input("startup.json", startup);
    config.output_directory = root / "three-car";
    auto scene = config;
    scene.publish_scene_record = true;
    Require(Throws([&] { (void)RunGz18Qualification(scene); }) &&
                !std::filesystem::exists(config.output_directory),
            "a consist scene-record request reached publication");
    const auto result = RunGz18Qualification(config);
    Require(result.sample_count == 2 && result.terminal_continuous_state.size() == 327 &&
                std::filesystem::exists(config.output_directory / "COMPLETE") &&
                !std::filesystem::exists(root / "three-car.partial"),
            "the consist did not publish a complete 327-state trajectory");
    const auto metadata =
        nlohmann::json::parse(ReadWholeFile(config.output_directory / "metadata.json"));
    const auto& layout = metadata.at("assembled_state_and_force_layout");
    Require(layout.at("generalized_position_count") == 171 &&
                layout.at("generalized_velocity_count") == 150 &&
                layout.at("series_force_state_count") == 6 &&
                layout.at("vehicle_body_wrench_count") == 172 &&
                layout.at("contact_body_wrench_count") == 24 &&
                metadata.at("longest_zero_contact_run_samples").size() == 24,
            "the consist output has the wrong state or contact dimensions");
    const auto& paths = metadata.at("input_paths");
    Require(paths.at("vehicle_definition") ==
                    std::filesystem::canonical(config.vehicle_definition_path).string() &&
                paths.at("resolved_startup_state") ==
                    std::filesystem::canonical(config.resolved_startup_state_path).string() &&
                paths.at("consist") == std::filesystem::canonical(*config.consist_path).string(),
            "reported input paths differ from the actual benchmark inputs");
    std::ifstream input(config.output_directory / "observations.tsv");
    std::string line;
    std::getline(input, line);
    const auto header = SplitTabs(line);
    const std::array<std::string_view, 4> axles{"front_leading_wheelset", "front_trailing_wheelset",
                                                "rear_leading_wheelset", "rear_trailing_wheelset"};
    const std::array<double, 4> offsets{9.1, 6.6, -6.6, -9.1};
    std::size_t sample = 0;
    while (std::getline(input, line)) {
        const auto row = SplitTabs(line);
        Require(row.size() == header.size(), "a consist observation row has the wrong width");
        for (int car = 0; car < 3; ++car) {
            const std::string prefix = "car_" + std::to_string(car + 1) + ".";
            for (const std::string_view body :
                 {"carbody", "front_bogie_frame", "rear_bogie_frame"}) {
                (void)FindColumn(header, prefix + std::string(body) + ".yaw_radians");
            }
            if (sample == 0) {
                const auto column = FindColumn(header, prefix + "carbody.track_station_meters");
                Require(std::abs(ParseDouble(row[column]) + 23.6 * car) <= 1e-12,
                        "the explicit station did not override the startup file");
                Require(metadata.at("initial_longitudinal_velocities_meters_per_second")
                            .at(prefix + "carbody") == carbody_speed,
                        "the reported carbody speed differs from the startup file");
            }
            for (std::size_t axle = 0; axle < axles.size(); ++axle) {
                const std::string name = prefix + std::string(axles[axle]);
                if (sample == 0) {
                    const auto column = FindColumn(header, name + ".track_station_meters");
                    Require(
                        std::abs(ParseDouble(row[column]) - (offsets[axle] - 23.6 * car)) <= 1e-12,
                        "a consist carrier has the wrong initial projection station");
                }
                for (const std::string_view side : {"left", "right"}) {
                    const auto column =
                        FindColumn(header, name + "." + std::string(side) +
                                               ".vertical_support_force_on_wheel_newtons");
                    Require(ParseDouble(row[column]) > 0.0,
                            "a consist interface lost its positive support");
                }
            }
        }
        ++sample;
    }
    Require(sample == 2, "the consist observation sample count is wrong");
    std::vector<std::string> element_names;
    for (const std::string family :
         {"point_to_point_linear_spring_dampers", "point_to_point_hysteretic_springs"}) {
        std::ifstream forces(config.output_directory / (family + ".tsv"));
        std::getline(forces, line);
        const auto force_header = SplitTabs(line);
        const auto length = FindColumn(force_header, "length_meters");
        const auto force = FindColumn(force_header, "force_newtons");
        const auto time = FindColumn(force_header, "time_nanoseconds");
        const auto name = FindColumn(force_header, "element_name");
        (void)FindColumn(force_header, family == "point_to_point_linear_spring_dampers"
                                           ? "damping_force_newtons"
                                           : "hysteresis_force_newtons");
        std::size_t force_rows = 0;
        while (std::getline(forces, line)) {
            const auto row = SplitTabs(line);
            Require(row.size() == force_header.size(),
                    "a point-to-point force row has the wrong width");
            Require(row[time] == "0" || row[time] == "30000000",
                    "the force table is detached from the sample clock");
            if (row[time] == "0") {
                Require(std::abs(ParseDouble(row[length]) - 0.797) < 1e-12 &&
                            std::abs(ParseDouble(row[force]) + 24000.0) < 1e-4,
                        "the couplers did not use the attachment geometry of the supplied mechanics");
                element_names.push_back(row[name]);
            }
            ++force_rows;
        }
        Require(force_rows == 2, "a force family lost a sample");
        Require(!std::filesystem::exists(single.output_directory / (family + ".tsv")),
                "a single-car run published an empty force table");
    }
    Require(element_names.size() == 2 && element_names[0] == "coupler_12" &&
                element_names[1] == "coupler_23",
            "mixed point-to-point output lost its element names");
    std::ifstream states(config.output_directory / "continuous_states.tsv");
    std::getline(states, line);
    const auto state_header = SplitTabs(line);
    Require(state_header.size() == 330 && state_header.back() == "z.5",
            "the consist continuous-state table lost its full state layout");
    std::size_t state_rows = 0;
    while (std::getline(states, line)) {
        const auto row = SplitTabs(line);
        if (state_rows == 0) {
            const auto& blocks =
                metadata.at("numerical_execution_contract").at("coordinate_layout").at("coordinate_blocks");
            int carbodies = 0;
            for (const auto& block : blocks) {
                if (block.at("family") == "translation" &&
                    block.at("owner").get_ref<const std::string&>().ends_with(".carbody")) {
                    const auto column = block.at("physical_velocity_start").get<std::size_t>() + 3;
                    Require(ParseDouble(row[column]) == carbody_speed,
                            "the actual initial carbody velocity differs from the supplied startup");
                    ++carbodies;
                }
            }
            Require(carbodies == 3, "missing an initial carbody velocity");
        }
        if (state_rows == 1) {
            for (Eigen::Index i = 0; i < result.terminal_continuous_state.size(); ++i) {
                Require(ParseDouble(row[static_cast<std::size_t>(i) + 3]) ==
                            result.terminal_continuous_state[i],
                        "the consist published state differs from its accepted endpoint");
            }
        }
        ++state_rows;
    }
    Require(state_rows == 2, "the consist continuous-state table has the wrong sample count");
}

void CheckRealGz18Run(char** argv, const std::filesystem::path& root) {
    const int original_openmp_dynamic = omp_get_dynamic();
    const int original_openmp_max_threads = omp_get_max_threads();
    omp_set_dynamic(0);
    // Parallel evaluation must preserve the serial physical trajectory and work.
    omp_set_num_threads(1);
    Gz18QualificationRunConfiguration configuration;
    configuration.vehicle_definition_path =
        std::filesystem::relative(argv[1]);
    configuration.resolved_startup_state_path =
        std::filesystem::relative(argv[2]);
    configuration.track_geometry_path = std::filesystem::relative(argv[3]);
    configuration.orvd_data_root = std::filesystem::relative(argv[4]);
    configuration.track_irregularity_identifier = argv[5];
    configuration.output_directory = root / "real-gz18";
    configuration.duration_nanoseconds = 30'000'000;
    configuration.sample_period_nanoseconds = 30'000'000;

    const auto summary = RunGz18Qualification(configuration);
    Require(summary.sample_count == 2 &&
                summary.integrator_recipe_identifier == "cvode_bdf2" &&
                summary.maximum_bdf_order == 2 &&
                summary.integration_work.total_statistics()
                        .successful_internal_step_count > 0 &&
                summary.integration_work.total_statistics()
                            .right_hand_side_evaluation_count +
                        summary.integration_work.total_statistics()
                            .linear_solver_right_hand_side_evaluation_count >
                    0 &&
                summary.integration_work.total_statistics().jacobian_evaluation_count > 1 &&
                summary.integration_work.total_statistics()
                        .requested_dense_finite_difference_jacobian_worker_count ==
                    1 &&
                summary.used_before_track_definition_interval &&
                !summary.used_after_track_definition_interval,
            "the short real run has the wrong sample, numerical-work or boundary summary");
    Require(std::filesystem::is_regular_file(
                configuration.output_directory / "COMPLETE") &&
                std::filesystem::is_regular_file(
                    configuration.output_directory / "metadata.json") &&
                std::filesystem::is_regular_file(
                    configuration.output_directory /
                    "continuous_states.tsv") &&
                std::filesystem::is_regular_file(
                    configuration.output_directory / "observations.tsv") &&
                std::filesystem::is_regular_file(
                    configuration.output_directory / "contact_patches.tsv") &&
                std::filesystem::is_regular_file(
                    configuration.output_directory / "performance.json") &&
                !std::filesystem::exists(root / "real-gz18.partial"),
            "the real run did not publish exactly one complete directory");

    std::ifstream continuous_state_input(
        configuration.output_directory / "continuous_states.tsv");
    std::string line;
    std::getline(continuous_state_input, line);
    const std::vector<std::string> continuous_state_header = SplitTabs(line);
    std::vector<std::vector<std::string>> continuous_state_rows;
    while (std::getline(continuous_state_input, line)) {
        continuous_state_rows.push_back(SplitTabs(line));
    }
    Require(continuous_state_header.size() == 3 + 57 + 50 + 2 &&
                continuous_state_header[3] == "q.0" &&
                continuous_state_header[3 + 56] == "q.56" &&
                continuous_state_header[3 + 57] == "v.0" &&
                continuous_state_header[3 + 57 + 49] == "v.49" &&
                continuous_state_header[3 + 57 + 50] == "z.0" &&
                continuous_state_header.back() == "z.1" &&
                continuous_state_rows.size() == 2,
            "the GZ18 continuous-state artifact has the wrong [q;v;z] "
            "layout or sample count");
    const bool continuous_state_rows_are_keyed =
        continuous_state_rows.size() == 2 &&
        continuous_state_rows.front().size() ==
            continuous_state_header.size() &&
        continuous_state_rows.back().size() ==
            continuous_state_header.size() &&
        continuous_state_rows.front()[0] == "0" &&
        continuous_state_rows.front()[1] == "0" &&
        continuous_state_rows.back()[0] == "1" &&
        continuous_state_rows.back()[1] == "30000000";
    Require(continuous_state_rows_are_keyed,
            "the GZ18 continuous-state artifact is not keyed by the "
            "integer qualification clock");
    if (continuous_state_rows_are_keyed) {
        for (Eigen::Index state = 0;
             state < summary.terminal_continuous_state.size(); ++state) {
            Require(ParseDouble(continuous_state_rows.back()[
                        static_cast<std::size_t>(state) + 3]) ==
                        summary.terminal_continuous_state[state],
                    "the GZ18 published terminal state differs from the "
                    "accepted endpoint");
        }
    }

    std::ifstream input(configuration.output_directory / "observations.tsv");
    line.clear();
    std::getline(input, line);
    const std::vector<std::string> header = SplitTabs(line);
    std::vector<std::vector<std::string>> rows;
    while (std::getline(input, line)) {
        rows.push_back(SplitTabs(line));
    }
    Require(rows.size() == 2, "the real artifact does not contain two rows");
    if (rows.size() != 2) {
        return;
    }
    for (const auto& row : rows) {
        Require(row.size() == header.size(),
                "an observation row has the wrong fixed width");
        for (std::size_t column = 0; column < row.size(); ++column) {
            (void)ParseDouble(row[column]);
        }
    }

    const std::size_t front_leading = FindColumn(
        header, "front_leading_wheelset.track_station_meters");
    const std::size_t front_trailing = FindColumn(
        header, "front_trailing_wheelset.track_station_meters");
    const std::size_t rear_leading = FindColumn(
        header, "rear_leading_wheelset.track_station_meters");
    const std::size_t rear_trailing = FindColumn(
        header, "rear_trailing_wheelset.track_station_meters");
    const std::array<std::size_t, 4> station_columns{
        front_leading, front_trailing, rear_leading, rear_trailing};
    const std::array<double, 4> expected_initial{9.1, 6.6, -6.6, -9.1};
    const std::array<std::string_view, 4> carrier_names{
        "front_leading_wheelset", "front_trailing_wheelset",
        "rear_leading_wheelset", "rear_trailing_wheelset"};
    for (std::size_t carrier = 0; carrier < station_columns.size(); ++carrier) {
        const std::size_t column = station_columns[carrier];
        Require(std::abs(ParseDouble(rows.front()[column]) -
                         expected_initial[carrier]) <= 1.0e-12,
                "the formal s_ref=0 wheelset station was shifted");
        Require(ParseDouble(rows[0][column]) < ParseDouble(rows[1][column]),
                "a wheelset station is not strictly forward across samples");
        const std::size_t right_reference_station = FindColumn(
            header, std::string(carrier_names[carrier]) +
                        ".right.rail_profile_reference_marker_track_station_"
                        "meters");
        const std::size_t left_reference_station = FindColumn(
            header, std::string(carrier_names[carrier]) +
                        ".left.rail_profile_reference_marker_track_station_"
                        "meters");
        const double reference_marker_mean =
            0.5 * (ParseDouble(rows.front()[right_reference_station]) +
                   ParseDouble(rows.front()[left_reference_station]));
        Require(std::abs(reference_marker_mean - expected_initial[carrier]) <=
                    1.0e-12,
                "the initial mean rail-profile reference-marker station does "
                "not reproduce the formal s_ref=0 placement");
    }
    const std::size_t time_nanoseconds_column =
        FindColumn(header, "time_nanoseconds");
    const std::size_t time_column = FindColumn(header, "time_seconds");
    Require(rows[0][time_nanoseconds_column] == "0" &&
                rows[1][time_nanoseconds_column] == "30000000" &&
                ParseDouble(rows[0][time_column]) == 0.0,
            "the artifact does not use the integer-index sample times");

    const std::array<std::string, 8> interface_names{
        "front_leading_wheelset.right", "front_leading_wheelset.left",
        "front_trailing_wheelset.right", "front_trailing_wheelset.left",
        "rear_leading_wheelset.right", "rear_leading_wheelset.left",
        "rear_trailing_wheelset.right", "rear_trailing_wheelset.left"};
    std::ifstream patch_input(configuration.output_directory /
                              "contact_patches.tsv");
    std::getline(patch_input, line);
    const std::vector<std::string> patch_header = SplitTabs(line);
    const std::size_t patch_sample_column =
        FindColumn(patch_header, "sample_index");
    const std::size_t patch_time_column =
        FindColumn(patch_header, "time_seconds");
    const std::size_t patch_interface_column =
        FindColumn(patch_header, "interface_name");
    const std::size_t patch_ordinal_column =
        FindColumn(patch_header, "patch_ordinal");
    const std::size_t patch_normal_column =
        FindColumn(patch_header, "normal_force_newtons");
    const std::size_t patch_longitudinal_column = FindColumn(
        patch_header,
        "longitudinal_force_on_wheel_in_contact_frame_newtons");
    const std::size_t patch_lateral_column = FindColumn(
        patch_header,
        "lateral_force_on_wheel_in_contact_frame_newtons");
    const std::size_t patch_force_z_column = FindColumn(
        patch_header,
        "force_on_wheel_in_carrier_track_frame_z_newtons");
    std::array<std::array<bool, 8>, 2> seen_patch{};
    std::size_t patch_row_count = 0;
    while (std::getline(patch_input, line)) {
        const std::vector<std::string> patch_row = SplitTabs(line);
        Require(patch_row.size() == patch_header.size(),
                "a per-patch row has the wrong fixed width");
        if (patch_row.size() != patch_header.size()) {
            continue;
        }
        const double sample_value = ParseDouble(patch_row[patch_sample_column]);
        const double ordinal_value =
            ParseDouble(patch_row[patch_ordinal_column]);
        Require((sample_value == 0.0 || sample_value == 1.0) &&
                    ordinal_value == 0.0,
                "the single-patch real run has an invalid sample or patch ordinal");
        const std::size_t sample = static_cast<std::size_t>(sample_value);
        const auto interface = std::find(
            interface_names.begin(), interface_names.end(),
            patch_row[patch_interface_column]);
        Require(interface != interface_names.end(),
                "the per-patch table contains an unknown interface name");
        if (interface == interface_names.end()) {
            continue;
        }
        const std::size_t interface_ordinal = static_cast<std::size_t>(
            interface - interface_names.begin());
        Require(!seen_patch[sample][interface_ordinal],
                "the per-patch table duplicates a single-patch interface row");
        seen_patch[sample][interface_ordinal] = true;

        for (std::size_t column = 0; column < patch_row.size(); ++column) {
            if (column != patch_interface_column) {
                (void)ParseDouble(patch_row[column]);
            }
        }
        Require(ParseDouble(patch_row[patch_time_column]) ==
                    ParseDouble(rows[sample][time_column]),
                "a per-patch row is detached from its integer sample time");

        const std::string& prefix = interface_names[interface_ordinal];
        const std::size_t count_column =
            FindColumn(header, prefix + ".contact_patch_count");
        const std::size_t primary_ordinal_column =
            FindColumn(header, prefix + ".primary_patch_ordinal");
        const std::size_t primary_normal_column = FindColumn(
            header, prefix + ".primary_patch_normal_force_newtons");
        const std::size_t primary_longitudinal_column = FindColumn(
            header, prefix + ".longitudinal_force_on_wheel_newtons");
        const std::size_t primary_lateral_column = FindColumn(
            header, prefix + ".lateral_force_on_wheel_newtons");
        const std::size_t support_column = FindColumn(
            header, prefix + ".vertical_support_force_on_wheel_newtons");
        Require(ParseDouble(rows[sample][count_column]) == 1.0 &&
                    ParseDouble(rows[sample][primary_ordinal_column]) == 0.0 &&
                    ParseDouble(rows[sample][primary_normal_column]) ==
                        ParseDouble(patch_row[patch_normal_column]) &&
                    ParseDouble(rows[sample][primary_longitudinal_column]) ==
                        ParseDouble(patch_row[patch_longitudinal_column]) &&
                    ParseDouble(rows[sample][primary_lateral_column]) ==
                        ParseDouble(patch_row[patch_lateral_column]) &&
                    ParseDouble(rows[sample][support_column]) ==
                        -ParseDouble(patch_row[patch_force_z_column]),
                "the wide-table primary patch and long-form patch row disagree");
        ++patch_row_count;
    }
    Require(patch_row_count == 16,
            "the two-sample real run does not contain sixteen patch rows");
    for (const auto& sample : seen_patch) {
        Require(std::all_of(sample.begin(), sample.end(),
                            [](bool present) { return present; }),
                "the per-patch table omits a real wheel interface");
    }

    const std::string metadata =
        ReadWholeFile(configuration.output_directory / "metadata.json");
    const nlohmann::json metadata_document = nlohmann::json::parse(metadata);
    Require(metadata_document.at("artifact_schema_identifier") ==
                    "orvd.passive_vehicle_qualification.v2" &&
                metadata_document.at("continuous_state_observation_contract")
                        .at("file") == "continuous_states.tsv" &&
                metadata_document.at("continuous_state_observation_contract")
                        .at("row_join_key") ==
                    nlohmann::json::array(
                        {"sample_index", "time_nanoseconds"}) &&
                metadata_document.at("continuous_state_observation_contract")
                        .at("time_seconds_role") == "audit_only" &&
                metadata_document.at("continuous_state_observation_contract")
                        .at("state_layout") == "[q;v;z]",
            "the artifact does not publish its lossless continuous-state "
            "output contract");
    Require(metadata.find("\"before_definition_interval\": {") !=
                std::string::npos &&
                metadata.find("\"carrier_name\": \"rear_leading_wheelset\"") !=
                    std::string::npos &&
                metadata.find("\"after_definition_interval\": null") !=
                    std::string::npos,
            "the successful artifact lacks its once-per-side boundary summary");
    const auto& body_velocities =
        metadata_document.at("initial_longitudinal_velocities_meters_per_second");
    Require(body_velocities.at("front_leading_wheelset") == 60.0 / 3.6 &&
                body_velocities.at("carbody") == 60.0 / 3.6 && body_velocities.size() == 7,
            "the successful artifact lacks its physical input identity");
    const auto& input_paths = metadata_document.at("input_paths");
    Require(input_paths.at("vehicle_definition").get<std::string>() ==
                    std::filesystem::canonical(argv[1]).string() &&
                input_paths.at("resolved_startup_state").get<std::string>() ==
                    std::filesystem::canonical(argv[2]).string() &&
                input_paths.at("track_geometry").get<std::string>() ==
                    std::filesystem::canonical(argv[3]).string() &&
                input_paths.at("orvd_data_root").get<std::string>() ==
                    std::filesystem::canonical(argv[4]).string(),
            "the successful artifact lacks canonical physical input paths");
    const auto& contract = metadata_document.at("numerical_execution_contract");
    Require(contract.at("integrator_recipe_identifier") == "cvode_bdf2" &&
                contract.at("maximum_bdf_order") == 2 &&
                contract.at("relative_tolerance") == 1e-6 &&
                contract.at("generalized_position_absolute_tolerance") == 1e-7 &&
                contract.at("generalized_velocity_absolute_tolerance") == 1e-6 &&
                contract.at("series_force_absolute_tolerance_newtons") == 0.1,
            "the artifact lost its actual method or physical tolerances");
    const auto& floating_point = contract.at("floating_point_compilation_contract");
    Require(floating_point.at("identifier") == "orvd.strict_ieee_no_fast_math.v1" &&
                floating_point.at("cmake_external_flag_audit_passed") == true &&
                floating_point.at("compile_command_audit_enabled") == true &&
                floating_point.at("fast_math_macro_defined") == false &&
                floating_point.at("finite_math_only_enabled") == false &&
                !floating_point.at("compiler_id").get<std::string>().empty() &&
                !floating_point.at("compiler_version").get<std::string>().empty(),
            "the artifact lost its compiled strict floating-point identity");
    const auto& execution = contract.at("execution_conditions_at_start");
    Require(execution.at("openmp_runtime_maximum_threads") == 1 &&
                execution.at("openmp_dynamic_teams_enabled") == false &&
                execution.at("contact_batch_worker_cap") == 8 &&
                execution.at("contact_batch_requested_worker_count") == 1 &&
                (execution.at("cpu_affinity_at_start").is_null() ||
                 execution.at("cpu_affinity_at_start").is_array()),
            "the artifact lost its one-time execution-condition snapshot");
    Require(metadata_document.contains("contact_observation_contract"),
            "the artifact lost the contact observation units and frames");

    const std::string performance =
        ReadWholeFile(configuration.output_directory / "performance.json");
    Require(performance.find(
                "\"integrator_recipe_identifier\": \"cvode_bdf2\"") !=
                    std::string::npos &&
                performance.find("\"integration_statistics\": {") !=
                    std::string::npos &&
                performance.find("\"successful_internal_step_count\": ") !=
                    std::string::npos &&
                performance.find(
                    "\"linear_solver_right_hand_side_evaluation_count\": ") !=
                    std::string::npos &&
                performance.find(
                    "\"requested_dense_finite_difference_jacobian_worker_count\": 1") !=
                    std::string::npos,
            "the successful artifact lacks its lightweight integration statistics");

    Require(Throws([&] { (void)RunGz18Qualification(configuration); }),
            "the runner overwrote an existing successful artifact");

    const std::string serial_states = ReadWholeFile(
        configuration.output_directory / "continuous_states.tsv");
    const std::string serial_observations = ReadWholeFile(
        configuration.output_directory / "observations.tsv");
    const std::string serial_patches = ReadWholeFile(
        configuration.output_directory / "contact_patches.tsv");
    auto recorded_configuration = configuration;
    recorded_configuration.output_directory = root / "real-gz18-recorded";
    recorded_configuration.publish_scene_record = true;
    const auto recorded = RunGz18Qualification(recorded_configuration);
    Require(recorded.scene_record_frame_count == summary.sample_count &&
                SameTrajectoryWork(summary.integration_work.total_statistics(),
                                   recorded.integration_work.total_statistics()) &&
                SameTerminalState(summary, recorded),
            "scene export changed the GZ18 trajectory or integration work");
    scene_record_checks::CheckExport(configuration.output_directory,
                                    recorded_configuration.output_directory,
                                    configuration.duration_nanoseconds,
                                    configuration.sample_period_nanoseconds, false);
    for (const int requested_threads : {4, 8, 12, 16, 32}) {
        omp_set_num_threads(requested_threads);
        Gz18QualificationRunConfiguration comparison = configuration;
        comparison.output_directory =
            root / ("real-gz18-t" + std::to_string(requested_threads));
        const QualificationRunSummary candidate =
            RunGz18Qualification(comparison);
        Require(candidate.maximum_bdf_order == 2 &&
                    candidate.integration_work.total_statistics()
                        .requested_dense_finite_difference_jacobian_worker_count ==
                    requested_threads &&
                    SameTrajectoryWork(summary.integration_work.total_statistics(),
                                       candidate.integration_work.total_statistics()) &&
                    SameTerminalState(summary, candidate),
                "the 1/4/8/12/16/32-thread dense Jacobian changed the complete "
                "GZ18 trajectory or numerical work");
        Require(ReadWholeFile(comparison.output_directory /
                              "continuous_states.tsv") == serial_states &&
                    ReadWholeFile(comparison.output_directory /
                                  "observations.tsv") ==
                        serial_observations &&
                    ReadWholeFile(comparison.output_directory /
                                  "contact_patches.tsv") == serial_patches,
                "the 1/4/8/12/16/32-thread dense Jacobian changed a GZ18 "
                "physical artifact");
    }

    omp_set_num_threads(1);
    CheckConsistRun(configuration, root);
    omp_set_num_threads(original_openmp_max_threads);
    omp_set_dynamic(original_openmp_dynamic);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 7) {
        std::fprintf(stderr,
                     "usage: verify_gz18_straight_aar6_v60_passive_"
                     "dense_output_and_publication VEHICLE "
                     "STARTUP LINE DATA_ROOT IRREGULARITY_ID TEST_ROOT\n");
        return 2;
    }
    const std::filesystem::path root = argv[6];
    if (root.filename() !=
        "gz18-straight-aar6-v60-passive-artifact-fixtures") {
        std::fprintf(stderr,
                     "refusing an unexpected GZ18 artifact fixture directory\n");
        return 2;
    }
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root);

    try {
        CheckIntegerClock();
        CheckStationProjection();
        CheckAtomicDirectory(root);
        CheckRealGz18Run(argv, root);
    } catch (const std::exception& error) {
        std::fprintf(stderr,
                     "GZ18 straight/AAR6/V60 passive check threw: %s\n",
                     error.what());
        ++failures;
    }
    std::filesystem::remove_all(root);
    if (failures != 0) {
        std::fprintf(stderr, "%d GZ18 artifact assertion(s) failed\n",
                     failures);
        return 1;
    }
    std::puts("GZ18 straight/AAR6/V60 passive artifacts verified");
    return 0;
}
