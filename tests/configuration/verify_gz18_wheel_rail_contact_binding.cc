// GZ18 assets, gauge geometry and contact against native flange contacts.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <stdexcept>
#include <string>
#include <string_view>

#include "orvd/configuration/gz18_wheel_rail_contact.h"
#include "orvd/configuration/load_profile_points.h"
#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/wheel_rail_contact/contact_geometry.h"
#include "standard_gauge_fixture.h"

namespace {

namespace fs = std::filesystem;

using orvd::configuration::AssembleGz18WheelRailContact;
using orvd::configuration::Gz18WheelRailContact;
using orvd::configuration::LoadResolvedStartupStateFromJsonFile;
using orvd::configuration::ResolvedStartupState;
using orvd::configuration::StartupWheelRailBinding;
using orvd::wheel_rail_contact::OutsideTableRule;
using orvd::wheel_rail_contact::WheelSide;

int failures = 0;

void Require(bool condition, std::string_view what) {
    if (!condition) {
        std::fprintf(stderr, "GZ18 contact binding: %.*s\n",
                     static_cast<int>(what.size()), what.data());
        ++failures;
    }
}

void RequireClose(double actual, double expected, double tolerance,
                  std::string_view what) {
    if (!(std::abs(actual - expected) <= tolerance)) {
        std::fprintf(stderr,
                     "GZ18 contact binding: %.*s (expected %.17g, got %.17g)\n",
                     static_cast<int>(what.size()), what.data(), expected,
                     actual);
        ++failures;
    }
}

void RequireRefusal(const std::function<void()>& action,
                    std::string_view diagnostic,
                    std::string_view what) {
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

void CheckPersonality(const Gz18WheelRailContact& contact, const fs::path& data_root) {
    const auto& binding = contact.binding();
    Require(
        binding.wheel_profile_identifier == orvd::configuration::kGz18WheelProfileIdentifier &&
            binding.wheel_rail_contact_strategy_identifier ==
                orvd::configuration::kGz18WheelRailContactStrategyIdentifier,
        "the wheel or contact strategy identity was not retained");

    const auto& configuration = contact.contact_configuration();
    Require(configuration.geometry.nominal_rolling_radius_meters == 0.42 &&
                configuration.geometry.envelope_bin_width_meters == 2.0e-5 &&
                configuration.geometry.rail_profile_rescan_step_meters == 0.0005 &&
                configuration.geometry.rail_cant_radians == 0.024994792,
            "the GZ18 contact geometry personality is incomplete");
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
            "the GZ18 material and normal-force personality is incomplete");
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
            "the GZ18 creepage, friction or FASTSIM personality is incomplete");
    const auto& preparation =
        contact.wheel_profile_preprocessing_configuration();
    Require(preparation.equal_arc_length_rescan_step_meters == 0.0005,
            "the GZ18 wheel resampling step is not 0.5 mm");
    Require(contact.track_gauge_meters() == 1.435 &&
                contact.gauge_measuring_depth_meters() == 0.016 &&
                contact.pose_rail_cant_radians() ==
                    0.02499479361892016,
            "the gauge construction inputs were not retained");
    const auto& right_datum = contact.rail_gauge_datum(WheelSide::kRight);
    const auto& left_datum = contact.rail_gauge_datum(WheelSide::kLeft);
    Require(right_datum.lateral_datum_meters > 0.0 &&
                left_datum.lateral_datum_meters < 0.0 &&
                right_datum.roll_radians < 0.0 &&
                left_datum.roll_radians > 0.0 &&
                right_datum.lateral_datum_meters ==
                    -left_datum.lateral_datum_meters &&
                right_datum.gauge_face_offset_meters ==
                    left_datum.gauge_face_offset_meters &&
                right_datum.roll_radians == -left_datum.roll_radians,
            "the two rail gauge datums lost their signed side identity");
    Require(std::abs(right_datum.lateral_datum_meters - 0.75) > 1.0e-3,
            "the gauge datum was replaced by half the superelevation reference "
            "baselength");
    const auto rail = orvd::configuration::LoadProfilePointsFromJsonFile(
        data_root / "track_library/rail_profiles/uic60_rail_profile.json");
    // SIMPACK rail profile markers for UIC60. With 1:20 cant the gauge face
    // reaches furthest inward above the 17 mm measuring depth.
    RequireClose(right_datum.lateral_datum_meters, 0.7531523046603634, 5.0e-9,
                 "the UIC60 rail datum at 1:40 cant and 16 mm depth differs from SIMPACK");
    const auto steeper = orvd::wheel_rail_contact::ComputeRailGaugeDatum(
        rail, 1.435, 0.017, std::atan(1.0 / 20.0), WheelSide::kRight);
    RequireClose(steeper.lateral_datum_meters, 0.7527462498279632, 1.0e-14,
                 "the UIC60 rail datum at 1:20 cant and 17 mm depth differs from SIMPACK");
    const auto expected_right_datum =
        orvd::wheel_rail_contact::ComputeRailGaugeDatum(
            rail, 1.435, 0.016, 0.02499479361892016,
            WheelSide::kRight);
    const auto expected_left_datum =
        orvd::wheel_rail_contact::ComputeRailGaugeDatum(
            rail, 1.435, 0.016, 0.02499479361892016, WheelSide::kLeft);
    Require(right_datum.gauge_face_offset_meters ==
                    expected_right_datum.gauge_face_offset_meters &&
                right_datum.lateral_datum_meters ==
                    expected_right_datum.lateral_datum_meters &&
                right_datum.roll_radians ==
                    expected_right_datum.roll_radians &&
                left_datum.gauge_face_offset_meters ==
                    expected_left_datum.gauge_face_offset_meters &&
                left_datum.lateral_datum_meters ==
                    expected_left_datum.lateral_datum_meters &&
                left_datum.roll_radians == expected_left_datum.roll_radians,
            "the bundle datum was not derived from the declared gauge inputs");
    const auto deeper_datum = orvd::wheel_rail_contact::ComputeRailGaugeDatum(
        rail, contact.track_gauge_meters(),
        contact.gauge_measuring_depth_meters() + 0.002,
        contact.pose_rail_cant_radians(), WheelSide::kRight);
    Require(std::abs(deeper_datum.lateral_datum_meters -
                     right_datum.lateral_datum_meters) > 1.0e-6,
            "the real rail gauge datum does not respond to measuring depth");

    for (const WheelSide side : {WheelSide::kRight, WheelSide::kLeft}) {
        const auto& constants = contact.pose_constants(side);
        Require(constants.rail_vertical_datum_meters == 0.0 &&
                    constants.nominal_rolling_radius_meters == 0.42,
                "a side's pose constants do not put the rail at the track or lost the radius");
        Require(contact.model(side).geometry().configuration()
                        .nominal_rolling_radius_meters == 0.42 &&
                    contact.model(side).creep_coefficients().outside_rule() ==
                        OutsideTableRule::kAsymptotic,
                "a side model does not carry the inspected personality");
    }
    Require(contact.pose_constants(WheelSide::kRight)
                    .wheel_lateral_datum_meters > 0.0 &&
                contact.pose_constants(WheelSide::kLeft)
                    .wheel_lateral_datum_meters < 0.0,
            "the wheel pose constants lost their signed side identity");

    const auto& right_geometry =
        contact.model(WheelSide::kRight).geometry();
    const auto& left_geometry = contact.model(WheelSide::kLeft).geometry();
    const auto right_nodes = right_geometry.wheel_node_lateral_meters();
    const auto left_nodes = left_geometry.wheel_node_lateral_meters();
    const auto right_heights = right_geometry.outline_height_meters();
    const auto left_heights = left_geometry.outline_height_meters();
    const auto right_slopes = right_geometry.outline_height_slope();
    const auto left_slopes = left_geometry.outline_height_slope();
    const bool has_expected_nodes = right_nodes.size() == 305 &&
        left_nodes.size() == right_nodes.size() &&
        right_heights.size() == right_nodes.size() && left_heights.size() == left_nodes.size() &&
        right_slopes.size() == right_nodes.size() && left_slopes.size() == left_nodes.size();
    Require(has_expected_nodes, "the LM wheel did not retain its 0.5 mm resampling grid");
    if (has_expected_nodes) {
        for (std::size_t index = 0; index < right_nodes.size(); ++index) {
            const std::size_t mirror = right_nodes.size() - 1 - index;
            Require(left_nodes[index] == -right_nodes[mirror],
                    "the prepared left and right LM nodes are not mirrors");
            RequireClose(left_heights[index], right_heights[mirror], 1.0e-14,
                         "the LM outline heights are not mirrors");
            RequireClose(left_slopes[index], -right_slopes[mirror], 1.0e-12,
                         "the LM outline slopes are not mirrors");
        }
    }
}

// SIMPACK RE78, RE79 and RE80 on the first left wheel: at 37.926 s, where its normal
// force peaks, and at 37.9305 s, where it climbs the flange. The pair pose and the
// approach speed are inputs.
void CheckFlangeContact(const Gz18WheelRailContact& contact) {
    const auto& model = contact.model(WheelSide::kLeft);
    struct Reference {
        double roll, yaw, lateral, height, approach;
        double rail_lateral, angle, penetration, elastic, normal;
    };
    constexpr Reference samples[]{
        {-0.023301789337674152, -0.008715018309104762, -0.0033481440844065806,
         0.0016235498348372366, -0.03166088858573528, 0.032598577881396404,
         0.8520840278773397, 0.00011053134114379731, 115821.01789184142, 111237.60411080104},
        {-0.023087248675446547, -0.008364598828970534, -0.003487142205192024,
         0.0019479571955172983, -0.012415439043181625, 0.034813388029322934,
         1.1603417245551904, 4.610878812447758e-05, 31047.55905118041, 29606.77478640306}};
    orvd::wheel_rail_contact::ContactGeometryWorkspace workspace;
    for (const auto& ref : samples) {
        const auto result = model.geometry().Solve(
            {ref.roll, ref.yaw, ref.lateral / std::cos(ref.yaw), ref.height}, workspace);
        Require(result.count == 1, "the flange contact is not a single patch");
        if (result.count != 1) return;
        const auto& g = result.patches[0];
        const auto force = model.normal_law().Solve(
            {g.cross_section_area_square_meters, g.arc_width_meters, g.longitudinal_length_meters},
            ref.approach);
        RequireClose(g.rail_reference_lateral_meters, ref.rail_lateral, 2e-12,
                     "rail contact ordinate");
        RequireClose(g.common_normal_angle_radians, ref.angle, 1e-9, "common normal");
        RequireClose(force.equivalent_penetration_meters, ref.penetration, 1e-12,
                     "equivalent penetration");
        RequireClose(force.elastic_force_newtons, ref.elastic, 0.1, "elastic force");
        RequireClose(force.normal_force_newtons, ref.normal, 0.1, "normal force");
    }
}

void CheckIdentityRefusals(const fs::path& data_root,
                           const ResolvedStartupState& startup,
                           const fs::path& fixture_root) {
    for (const int field : {0, 1, 2}) {
        StartupWheelRailBinding wrong = startup.wheel_rail_binding;
        std::string* identifier = field == 0
                                      ? &wrong.wheel_profile_identifier
                                      : field == 1
                                            ? &wrong.rail_profile_identifier
                                            : &wrong.wheel_rail_contact_strategy_identifier;
        *identifier = "another_identity";
        RequireRefusal(
            [&] {
                (void)AssembleGz18WheelRailContact(
                    data_root, wrong,
                    orvd::test::LoadStandardGaugeCrossSection(data_root));
            },
            "requires", "an incorrect logical identity was accepted");
    }

    StartupWheelRailBinding path_like = startup.wheel_rail_binding;
    path_like.wheel_profile_identifier = "../wheel_profile";
    RequireRefusal(
        [&] {
            (void)AssembleGz18WheelRailContact(
                data_root, path_like,
                orvd::test::LoadStandardGaugeCrossSection(data_root));
        },
        "logical identity", "a path-like logical identity was accepted");

    const fs::path wheel_relative =
        "vehicle_library/gz18/wheel_profiles/gz18_reference_wheel_profile.json";
    const fs::path rail_relative =
        "track_library/rail_profiles/uic60_rail_profile.json";
    fs::remove_all(fixture_root);
    CopyAsset(data_root, fixture_root, orvd::test::kStandardGaugeCrossSectionPath);
    CopyAsset(data_root, fixture_root, "vehicle_library/gz18/contact_record.json");
    CopyAsset(data_root, fixture_root, wheel_relative,
              "\"profile_identifier\": \"gz18_reference_wheel_profile\"",
              "\"profile_identifier\": \"wrong_internal_identity\"");
    CopyAsset(data_root, fixture_root, rail_relative);
    RequireRefusal(
        [&] {
            (void)AssembleGz18WheelRailContact(
                fixture_root, startup.wheel_rail_binding,
                orvd::test::LoadStandardGaugeCrossSection(fixture_root));
        },
        "asset declares profile_identifier",
        "an asset whose internal identity disagrees with its binding was accepted");

    CopyAsset(data_root, fixture_root, wheel_relative);
    CopyAsset(data_root, fixture_root, rail_relative,
              "\"profile_role\": \"rail\"",
              "\"profile_role\": \"wheel\"");
    RequireRefusal(
        [&] {
            (void)AssembleGz18WheelRailContact(
                fixture_root, startup.wheel_rail_binding,
                orvd::test::LoadStandardGaugeCrossSection(fixture_root));
        },
        "is a wheel profile", "an asset whose role disagrees with its binding was accepted");
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc != 4) {
        std::fprintf(stderr,
                     "usage: verify_gz18_wheel_rail_contact_binding "
                     "<data-root> <startup.json> <fixture-root>\n");
        return 2;
    }
    try {
        const fs::path data_root = argv[1];
        const ResolvedStartupState startup =
            LoadResolvedStartupStateFromJsonFile(argv[2]);
        const auto contact = AssembleGz18WheelRailContact(
            data_root, startup.wheel_rail_binding,
            orvd::test::LoadStandardGaugeCrossSection(data_root));
        CheckPersonality(*contact, data_root);
        CheckFlangeContact(*contact);
        CheckIdentityRefusals(data_root, startup, argv[3]);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "GZ18 contact binding threw: %s\n", error.what());
        return 1;
    }
    if (failures != 0) {
        return 1;
    }
    std::puts("GZ18 wheel-rail contact binding verified");
    return 0;
}
