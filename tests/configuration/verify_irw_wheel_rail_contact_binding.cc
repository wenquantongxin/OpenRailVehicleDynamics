// IRW S1002/UIC60 binding and side-resolved profile preparation.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>

#include "orvd/configuration/irw_wheel_rail_contact.h"
#include "orvd/configuration/load_profile_points.h"
#include "orvd/configuration/load_resolved_startup_state.h"
#include "standard_gauge_fixture.h"

namespace {

namespace fs = std::filesystem;

using orvd::configuration::AssembleIrwWheelRailContact;
using orvd::configuration::IrwWheelRailContact;
using orvd::configuration::LoadResolvedStartupStateFromJsonFile;
using orvd::configuration::ResolvedStartupState;
using orvd::configuration::StartupWheelRailBinding;
using orvd::wheel_rail_contact::OutsideTableRule;
using orvd::wheel_rail_contact::WheelSide;

int failures = 0;

void Require(bool condition, std::string_view what) {
    if (!condition) {
        std::fprintf(stderr, "IRW contact binding: %.*s\n",
                     static_cast<int>(what.size()), what.data());
        ++failures;
    }
}

void RequireClose(double actual, double expected, double tolerance,
                  std::string_view what) {
    if (!(std::abs(actual - expected) <= tolerance)) {
        std::fprintf(stderr,
                     "IRW contact binding: %.*s (expected %.17g, got %.17g)\n",
                     static_cast<int>(what.size()), what.data(), expected,
                     actual);
        ++failures;
    }
}

void RequireRefusal(const std::function<void()>& action,
                    std::string_view diagnostic, std::string_view what) {
    try {
        action();
        Require(false, what);
    } catch (const std::invalid_argument& error) {
        Require(std::string_view(error.what()).find(diagnostic) !=
                    std::string_view::npos,
                what);
    } catch (...) {
        Require(false, what);
    }
}

std::string ReadText(const fs::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw std::runtime_error("cannot read fixture '" + path.string() + "'");
    }
    return std::string(std::istreambuf_iterator<char>(input),
                       std::istreambuf_iterator<char>());
}

void WriteText(const fs::path& path, const std::string& text) {
    fs::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    if (!output || !(output << text)) {
        throw std::runtime_error("cannot write fixture '" + path.string() + "'");
    }
}

void CopyAsset(const fs::path& source_root, const fs::path& destination_root,
               const fs::path& relative, std::string_view from = {},
               std::string_view to = {}) {
    std::string text = ReadText(source_root / relative);
    if (!from.empty()) {
        const std::size_t position = text.find(from);
        if (position == std::string::npos) {
            throw std::runtime_error("fixture mutation anchor was not found");
        }
        text.replace(position, from.size(), to);
    }
    WriteText(destination_root / relative, text);
}

void CheckPersonality(const IrwWheelRailContact& contact, const fs::path& data_root) {
    const auto& binding = contact.binding();
    Require(
        binding.wheel_profile_identifier == orvd::configuration::kIrwWheelProfileIdentifier &&
            binding.wheel_rail_contact_strategy_identifier ==
                orvd::configuration::kIrwWheelRailContactStrategyIdentifier,
        "the wheel or contact strategy identity was not retained");

    const auto& configuration = contact.contact_configuration();
    Require(configuration.geometry.nominal_rolling_radius_meters == 0.43 &&
                configuration.geometry.envelope_bin_width_meters == 2.0e-5 &&
                configuration.geometry.rail_profile_rescan_step_meters == 0.0005 &&
                configuration.geometry.rail_cant_radians == 0.024994792,
            "the IRW contact geometry personality is incomplete");
    Require(configuration.material.youngs_modulus_pascals == 210.0e9 &&
                configuration.material.poisson_ratio == 0.28 &&
                configuration.normal.penetration_equivalence_factor ==
                    1.0 / 0.55 &&
                configuration.normal.reference_damping_newton_seconds_per_meter ==
                    100000.0 &&
                configuration.normal.reference_stiffness_newtons_per_meter ==
                    500000000.0 &&
                configuration.normal.damping_activation_penetration_meters ==
                    1.0e-12,
            "the IRW material and normal-force personality is incomplete");
    Require(configuration.creepage.minimum_reference_speed_meters_per_second ==
                    0.01 &&
                configuration.friction.static_coefficient == 0.3 &&
                configuration.friction.limiting_fraction == 0.4 &&
                configuration.friction.decay_per_meter_per_second == 0.55 &&
                configuration.friction.minimum_reference_speed_meters_per_second ==
                    0.01 &&
                configuration.tangential.longitudinal_cells == 21 &&
                configuration.tangential.lateral_strips == 21 &&
                configuration.tangential.refinement_width == 0.01 &&
                configuration.creep_coefficients_outside_table ==
                    OutsideTableRule::kAsymptotic,
            "the IRW creepage, friction or FASTSIM personality is incomplete");

    const auto& preparation =
        contact.wheel_profile_preprocessing_configuration();
    Require(preparation.equal_arc_length_rescan_step_meters == 0.0001,
            "the IRW wheel resampling step is not 0.1 mm");
    Require(contact.track_gauge_meters() == 1.435 &&
                contact.gauge_measuring_depth_meters() == 0.016 &&
                contact.pose_rail_cant_radians() == 0.02499479361892016,
            "the IRW gauge construction inputs were not retained");

    const auto wheel = orvd::configuration::LoadProfilePointsFromJsonFile(
        data_root /
        "vehicle_library/irw/wheel_profiles/irw_reference_wheel_profile.json");
    Require(wheel.size() == 1000 &&
                wheel.identifier() ==
                    orvd::configuration::kIrwWheelProfileIdentifier,
            "the installed S1002 asset did not retain its 1000-point identity");

    const auto& right_geometry =
        contact.model(WheelSide::kRight).geometry();
    const auto& left_geometry = contact.model(WheelSide::kLeft).geometry();
    const auto right_nodes = right_geometry.wheel_node_lateral_meters();
    const auto left_nodes = left_geometry.wheel_node_lateral_meters();
    const auto right_heights = right_geometry.outline_height_meters();
    const auto left_heights = left_geometry.outline_height_meters();
    const auto right_slopes = right_geometry.outline_height_slope();
    const auto left_slopes = left_geometry.outline_height_slope();
    const bool has_expected_nodes = right_nodes.size() == 1512 &&
        left_nodes.size() == right_nodes.size() &&
        right_heights.size() == right_nodes.size() && left_heights.size() == left_nodes.size() &&
        right_slopes.size() == right_nodes.size() && left_slopes.size() == left_nodes.size();
    Require(has_expected_nodes, "the S1002 wheel did not retain its 0.1 mm resampling grid");
    if (has_expected_nodes) {
        Require(right_nodes.front() == -0.069870003 &&
                    right_nodes.back() == 0.059999999 &&
                    left_nodes.front() == -0.059999999 &&
                    left_nodes.back() == 0.069870003,
                "the wheel rescan lost the authored endpoints");
        for (std::size_t index = 0; index < right_nodes.size(); ++index) {
            const std::size_t mirror = right_nodes.size() - 1 - index;
            Require(left_nodes[index] == -right_nodes[mirror],
                    "the prepared left and right S1002 nodes are not mirrors");
            RequireClose(left_heights[index], right_heights[mirror], 1.0e-14,
                         "the S1002 outline heights are not mirrors");
            RequireClose(left_slopes[index], -right_slopes[mirror], 1.0e-12,
                         "the S1002 outline slopes are not mirrors");
        }
    }

    for (const WheelSide side : {WheelSide::kRight, WheelSide::kLeft}) {
        const auto& constants = contact.pose_constants(side);
        Require(constants.rail_vertical_datum_meters == 0.0 &&
                    constants.nominal_rolling_radius_meters == 0.43,
                "an IRW side does not put the rail at the track or lost its nominal radius");
    }
}

// SIMPACK RE78 and RE80, third right wheel at 15.49 s. A coarser wheel
// profile loses the small patch on the flange.
void CheckFlangeContact(const IrwWheelRailContact& contact) {
    constexpr double yaw = 0.0077712395175434;
    const orvd::wheel_rail_contact::ContactPoseScalars pose{
        0.02420794392003542, yaw, 0.003493105185582816 / std::cos(yaw),
        0.0008989041115575444};
    orvd::wheel_rail_contact::ContactGeometryWorkspace workspace;
    const auto result = contact.model(WheelSide::kRight).geometry().Solve(pose, workspace);
    Require(result.count == 2, "the small flange patch was lost");
    if (result.count != 2) return;
    RequireClose(result.patches[0].rail_reference_lateral_meters, -0.03505820693519048,
                 2e-12, "flange patch ordinate");
    RequireClose(result.patches[1].rail_reference_lateral_meters, -0.030366514182016163,
                 2e-12, "tread patch ordinate");
}

void CheckIdentityRefusals(const fs::path& data_root,
                           const ResolvedStartupState& startup,
                           const fs::path& fixture_root) {
    for (const int field : {0, 1, 2}) {
        StartupWheelRailBinding wrong = startup.wheel_rail_binding;
        std::string* identifier =
            field == 0
                ? &wrong.wheel_profile_identifier
                : field == 1
                      ? &wrong.rail_profile_identifier
                      : &wrong.wheel_rail_contact_strategy_identifier;
        *identifier = "another_identity";
        RequireRefusal(
            [&] {
                (void)AssembleIrwWheelRailContact(
                    data_root, wrong,
                    orvd::test::LoadStandardGaugeCrossSection(data_root));
            },
            "requires", "an incorrect IRW logical identity was accepted");
    }

    StartupWheelRailBinding path_like = startup.wheel_rail_binding;
    path_like.wheel_profile_identifier = "../wheel_profile";
    RequireRefusal(
        [&] {
            (void)AssembleIrwWheelRailContact(
                data_root, path_like,
                orvd::test::LoadStandardGaugeCrossSection(data_root));
        },
        "logical identity", "a path-like IRW logical identity was accepted");

    const fs::path wheel_relative =
        "vehicle_library/irw/wheel_profiles/irw_reference_wheel_profile.json";
    const fs::path rail_relative =
        "track_library/rail_profiles/uic60_rail_profile.json";
    fs::remove_all(fixture_root);
    CopyAsset(data_root, fixture_root, orvd::test::kStandardGaugeCrossSectionPath);
    CopyAsset(data_root, fixture_root, "vehicle_library/irw/contact_record.json");
    CopyAsset(data_root, fixture_root, wheel_relative,
              "\"profile_identifier\": \"irw_reference_wheel_profile\"",
              "\"profile_identifier\": \"wrong_internal_identity\"");
    CopyAsset(data_root, fixture_root, rail_relative);
    RequireRefusal(
        [&] {
            (void)AssembleIrwWheelRailContact(
                fixture_root, startup.wheel_rail_binding,
                orvd::test::LoadStandardGaugeCrossSection(fixture_root));
        },
        "asset declares profile_identifier",
        "an IRW asset with the wrong internal identity was accepted");

    CopyAsset(data_root, fixture_root, wheel_relative);
    CopyAsset(data_root, fixture_root, rail_relative,
              "\"profile_role\": \"rail\"",
              "\"profile_role\": \"wheel\"");
    RequireRefusal(
        [&] {
            (void)AssembleIrwWheelRailContact(
                fixture_root, startup.wheel_rail_binding,
                orvd::test::LoadStandardGaugeCrossSection(fixture_root));
        },
        "is a wheel profile", "an IRW asset with the wrong profile role was accepted");
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc != 4) {
        std::fprintf(stderr,
                     "usage: verify_irw_wheel_rail_contact_binding "
                     "<data-root> <startup.json> <fixture-root>\n");
        return 2;
    }
    try {
        const fs::path data_root = argv[1];
        const ResolvedStartupState startup =
            LoadResolvedStartupStateFromJsonFile(argv[2]);
        const auto contact = AssembleIrwWheelRailContact(
            data_root, startup.wheel_rail_binding,
            orvd::test::LoadStandardGaugeCrossSection(data_root));
        CheckPersonality(*contact, data_root);
        CheckFlangeContact(*contact);
        CheckIdentityRefusals(data_root, startup, argv[3]);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "IRW contact binding threw: %s\n", error.what());
        return 1;
    }
    if (failures != 0) {
        return 1;
    }
    std::puts("IRW wheel-rail contact binding verified");
    return 0;
}
