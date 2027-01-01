#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>
#include <vector>

#include "orvd/configuration/load_vehicle_definition.h"
#include "orvd/configuration/simulation_settings.h"
#include "orvd/integrators/system_continuous_state_advancer.h"
#include "qualification_integration_configuration.h"
#include "orvd/vehicle_simulation/simulation_result_metadata.h"

namespace {
namespace cfg = orvd::configuration;
namespace dq = orvd::dynamics_qualification;
namespace ci = orvd::integrators;
using Json = nlohmann::json;

void Require(bool condition, std::string_view message) {
    if (!condition) throw std::runtime_error(std::string(message));
}

template <class Function>
void Reject(Function&& function, std::string_view message) {
    try { function(); }
    catch (const std::invalid_argument&) { return; }
    throw std::runtime_error(std::string(message));
}

void Write(const std::filesystem::path& path, const std::string& text) {
    std::ofstream output(path);
    output << text;
    Require(static_cast<bool>(output), "could not write configuration test input");
}

Json Read(const std::filesystem::path& path) {
    std::ifstream input(path);
    return Json::parse(input);
}

Json ExplicitOdeDocument(const char* method) {
    return {{"schema_version", 1}, {"method", method},
            {"relative_tolerance", 2e-11},
            {"generalized_position_absolute_tolerance", 3e-12},
            {"generalized_velocity_absolute_tolerance", 4e-12},
            {"series_force_absolute_tolerance_newtons", 5e-9},
            {"maximum_internal_steps_per_advance", 5000000}};
}


void Parsing(const std::filesystem::path& examples, const std::filesystem::path& work) {
    const cfg::IntegrationStateFamilies series{.translation = 1, .angle = 1, .quaternion = 1, .series_force = 1};
    auto mixed = series;
    mixed.tyre_lateral_force = 1;
    const auto round_trip = [&](const cfg::IntegrationParameters& parameters, Json fields) {
        const auto file = work / "integration.json";
        cfg::WriteIntegrationConfiguration(file, parameters);
        fields.erase("schema_version");
        Require(Read(file) == fields, "standalone integration fields differ from the project record");
        Require(cfg::ReadIntegrationConfiguration(file) == parameters,
                "integration round trip changed parameters");
    };
    const auto newmark_path = examples / "newmark_explicit_trial.json";
    const auto zhai_path = examples / "zhai_explicit_trial.json";
    const auto newmark = dq::ReadIntegrationConfiguration(newmark_path);
    const auto zhai = dq::ReadIntegrationConfiguration(zhai_path);
    Json fixed{{"method", "zhai"}, {"step_size_nanoseconds", 25000},
               {"maximum_internal_steps_per_advance", 1000000}};
    round_trip(zhai, fixed);
    fixed["method"] = "newmark";
    fixed["newton"] = Read(newmark_path).at("newton");
    round_trip(newmark, fixed);
    for (const auto& method : {zhai, newmark})
        Require(!dq::RequestMetadata(method, series).contains("jacobian_increment_rule"),
                "a fixed-step method reported a BDF perturbation rule");
    Reject([&] { static_cast<void>(cfg::ReadIntegrationConfiguration(zhai_path)); },
           "standalone integration file accepted a qualification-only key");
    Require(std::holds_alternative<orvd::configuration::NewmarkIntegrationParameters>(newmark.method), "Newmark tag was lost");
    Require(std::holds_alternative<orvd::configuration::ZhaiIntegrationParameters>(zhai.method), "Zhai tag was lost");
    Require(std::get<orvd::configuration::NewmarkIntegrationParameters>(newmark.method).step_size_nanoseconds == 25000,
            "integer step changed during parsing");
    Require(!dq::RequestMetadata(newmark, series).at("newton").contains("quaternion_scale_convention"),
            "tool configuration must not duplicate the library quaternion convention");
    const auto path = work / "invalid_configuration.json";
    const auto bad = [&](Json json) {
        Write(path, json.dump());
        Reject([&] { static_cast<void>(dq::ReadIntegrationConfiguration(path)); },
               "malformed configuration was accepted");
    };
    const auto good = Read(newmark_path);
    auto altered = good; altered["method"] = "cvode_bdf2"; bad(altered);
    altered = good; altered["schema_version"] = 2; bad(altered);
    altered = good; altered["schema_version"] = 1.0; bad(altered);
    altered = good; altered["unknown"] = 1; bad(altered);
    altered = good; altered["step_size_nanoseconds"] = 0; bad(altered);
    altered = good; altered["step_size_nanoseconds"] = -1; bad(altered);
    altered = good; altered["step_size_nanoseconds"] = 25000.0; bad(altered);
    altered = good; altered["maximum_internal_steps_per_advance"] = 0; bad(altered);
    altered = good; altered["maximum_internal_steps_per_public_advance"] = 1000; bad(altered);
    altered = good; altered.erase("newton"); bad(altered);
    altered = good; altered["newton"]["maximum_iterations"] = 0; bad(altered);
    altered = good; altered["newton"]["maximum_iterations"] = 2147483648ULL; bad(altered);
    altered = good; altered["newton"]["quaternion_scale_convention"] = "unit_norm"; bad(altered);
    altered = good; altered["newton"]["quaternion_scale_convention"] = "reference_norm_multiple"; bad(altered);
    altered = good; altered["newton"].erase("scales"); bad(altered);
    altered = good; altered["newton"]["scales"]["translation"] = nullptr; bad(altered);
    const auto draft = [&](const Json& document) {
        Write(path, document.dump());
        auto parsed = dq::ReadIntegrationConfiguration(path);
        round_trip(parsed, document);
        return parsed;
    };
    const auto requires_field = [&](const cfg::IntegrationParameters& parameters, std::string_view name) {
        try {
            cfg::RequireValidIntegrationForStates(parameters, series);
        } catch (const cfg::SimulationSettingsError& error) {
            Require(error.field == name, "wrong field reported for an active state");
            return;
        }
        throw std::runtime_error("missing or invalid active parameter accepted");
    };
    altered = good;
    altered["newton"]["scales"] = Json::object();
    cfg::RequireValidIntegrationForStates(draft(altered), {});
    for (const char* family : {"translation", "angle", "quaternion"}) {
        altered = good;
        auto& scales = altered["newton"]["scales"];
        scales.erase(family);
        const auto prefix = std::string("newton.scales.") + family + ".";
        requires_field(draft(altered), prefix + "position_correction");
        scales[family] = {{"position_correction", 1.0}};
        requires_field(draft(altered), prefix + "velocity_correction");
        scales[family]["position_correction"] = 0;
        const auto unused = draft(altered);
        requires_field(unused, prefix + "position_correction");
        cfg::RequireValidIntegrationForStates(unused, {.series_force = 1});
        scales[family]["position_correction"] = nullptr;
        bad(altered);
    }
    for (const char* name : {"series_force", "tyre_lateral_force"}) {
        altered = good;
        auto& scales = altered["newton"]["scales"];
        scales.erase("series_force");
        draft(altered);
        scales[name] = {{"correction", 0}};
        draft(altered);
        scales[name] = {{"correction", 0}, {"residual", 0}, {"reference", 0}};
        draft(altered);
        scales[name]["unknown"] = 0;
        bad(altered);
    }
    altered = good; altered["newton"]["scales"]["series_force"]["residual"] = "0.01"; bad(altered);
    altered = good;
    altered["newton"]["scales"]["series_force"] = {{"correction", 0}, {"residual", -1}, {"reference", 0}};
    Write(path, altered.dump());
    Require(dq::RequestMetadata(dq::ReadIntegrationConfiguration(path), series).at("newton") == altered.at("newton"),
            "parsing must preserve force scales before the system is known");
    altered = good;
    auto& tyre = altered["newton"]["scales"]["tyre_lateral_force"];
    tyre = {{"correction", 1e-8}, {"residual", 2e-8}, {"reference", 3e4}};
    Write(path, altered.dump());
    const auto tyre_newmark = dq::ReadIntegrationConfiguration(path);
    round_trip(tyre_newmark, altered);
    Require(dq::RequestMetadata(tyre_newmark, series).at("newton") == good.at("newton") &&
                dq::RequestMetadata(tyre_newmark, mixed).at("newton") == altered.at("newton"),
            "only active tyres should add Newton scales to the report");
    tyre["reference"] = "30000"; bad(altered);
    tyre["reference"] = nullptr; bad(altered);
    altered = good; altered["newton"]["scales"]["angle"]["physical_velocity"] = 1; bad(altered);
    altered = Read(zhai_path); altered["newton"] = good.at("newton"); bad(altered);
    Write(path, R"({"schema_version":1,"method":"zhai","method":"newmark","step_size_nanoseconds":1})");
    Reject([&] { static_cast<void>(dq::ReadIntegrationConfiguration(path)); },
           "duplicate key accepted");
    std::string duplicate = good.dump();
    const auto key = duplicate.find("\"position_correction\":");
    Require(key != std::string::npos, "missing nested-key fixture");
    duplicate.insert(key, R"("\u0070osition_correction":1,)");
    Write(path, duplicate);
    Reject([&] { static_cast<void>(dq::ReadIntegrationConfiguration(path)); },
           "nested escape-equivalent duplicate key accepted");
    Write(path, R"({"schema_version":1,"method":"zhai","step_size_nanoseconds":1e500})");
    Reject([&] { static_cast<void>(dq::ReadIntegrationConfiguration(path)); },
           "non-finite JSON accepted");
    altered = Read(zhai_path); altered.erase("maximum_internal_steps_per_advance");
    Write(path, altered.dump());
    Require(dq::ReadIntegrationConfiguration(path).maximum_internal_steps_per_advance ==
                ci::kDefaultMaximumInternalStepsPerAdvance,
            "default common budget changed");
    altered.erase("schema_version");
    Write(path, altered.dump());
    Reject([&] { static_cast<void>(cfg::ReadIntegrationConfiguration(path)); },
           "standalone integration file accepted a missing step budget");
    constexpr auto rule = "jacobian_increment_rule";
    for (auto document : {good, Read(zhai_path), ExplicitOdeDocument("radau5")}) {
        document[rule] = "cvode";
        bad(document);
    }
    for (const char* method : {"cvode_bdf2", "cvode_bdf5", "radau5"}) {
        auto ode_json = ExplicitOdeDocument(method);
        const bool bdf = std::string_view(method) != "radau5";
        if (bdf) {
            bad(ode_json);
            ode_json[rule] = "unknown";
            bad(ode_json);
            ode_json[rule] = "tolerance_ratio";
        }
        Write(path, ode_json.dump());
        const auto ode_request = dq::ReadIntegrationConfiguration(path);
        const auto& ode =
            std::get<orvd::configuration::OdeIntegrationParameters>(ode_request.method);
        Require(ode.relative_tolerance == 2e-11 &&
                    ode.generalized_position_absolute_tolerance == 3e-12 &&
                    ode.generalized_velocity_absolute_tolerance == 4e-12 &&
                    ode.series_force_absolute_tolerance_newtons == 5e-9 &&
                    ode_request.maximum_internal_steps_per_advance == 5000000,
                "explicit ODE payload changed during parsing");
        const auto metadata = dq::RequestMetadata(ode_request, series);
        Require(bdf ? metadata.at(rule) == "tolerance_ratio" : !metadata.contains(rule),
                "the run report must identify the selected BDF perturbation rule");
        const char* tyre_field = "tyre_lateral_force_absolute_tolerance_newtons";
        auto with_tyre = ode_json;
        with_tyre[tyre_field] = 1e-8;
        Write(path, with_tyre.dump());
        const auto tyre_request = dq::ReadIntegrationConfiguration(path);
        round_trip(tyre_request, with_tyre);
        Require(!dq::RequestMetadata(tyre_request, series).contains(tyre_field) &&
                    dq::RequestMetadata(tyre_request, mixed).at(tyre_field) == 1e-8,
                "metadata must report the tyre tolerance only for an active tyre family");
        with_tyre[tyre_field] = "1e-8"; bad(with_tyre);
        altered = ode_json;
        altered.erase("series_force_absolute_tolerance_newtons");
        Write(path, altered.dump());
        round_trip(dq::ReadIntegrationConfiguration(path), altered);
        altered[tyre_field] = 0.0;
        Write(path, altered.dump());
        round_trip(dq::ReadIntegrationConfiguration(path), altered);
        for (const double value : {0.0, -1.0}) {
            altered = ode_json;
            altered["series_force_absolute_tolerance_newtons"] = value;
            altered[tyre_field] = value;
            Write(path, altered.dump());
            const auto parsed = dq::ReadIntegrationConfiguration(path);
            const auto& tolerances = std::get<orvd::configuration::OdeIntegrationParameters>(parsed.method);
            Require(tolerances.series_force_absolute_tolerance_newtons == value &&
                        tolerances.tyre_lateral_force_absolute_tolerance_newtons == value,
                    "parsing must preserve internal state tolerances before the system is known");
        }
        Require(metadata.at("integrator_recipe_identifier") == method,
                "explicit ODE request lost its method identity");
        for (const char* field : {"relative_tolerance", "generalized_position_absolute_tolerance",
                                 "generalized_velocity_absolute_tolerance", "series_force_absolute_tolerance_newtons"}) {
            altered = ode_json; altered[field] = "1e-12"; bad(altered);
            altered = ode_json; altered[field] = true; bad(altered);
            altered = ode_json; altered[field] = nullptr; bad(altered);
            if (std::string_view(field) == "relative_tolerance") {
                altered = ode_json; altered.erase(field); bad(altered);
                altered = ode_json; altered[field] = -1; bad(altered);
                if (std::string_view(method) == "radau5") {
                    altered = ode_json; altered[field] = 0; bad(altered);
                }
                continue;
            }
            altered = ode_json; altered.erase(field);
            requires_field(draft(altered), field);
            altered[field] = 0;
            const auto inactive = draft(altered);
            cfg::RequireValidIntegrationForStates(inactive, {});
            requires_field(inactive, field);
            Require(!dq::RequestMetadata(inactive, {}).contains(field), "reported an unused tolerance");
        }
        altered = ode_json; altered["step_size_nanoseconds"] = 12500; bad(altered);
        altered = ode_json; altered["newton"] = good.at("newton"); bad(altered);
        altered = ode_json; altered["tolerance_tier_identifier"] = "reference"; bad(altered);
        altered = ode_json; altered["unexpected"] = 1; bad(altered);
        altered = ode_json; altered["maximum_internal_steps_per_advance"] = 0; bad(altered);
        altered = ode_json; altered["maximum_internal_steps_per_advance"] = 5e6; bad(altered);
        altered = ode_json; altered.erase("maximum_internal_steps_per_advance");
        Write(path, altered.dump());
        Require(dq::ReadIntegrationConfiguration(path).maximum_internal_steps_per_advance ==
                    ci::kDefaultMaximumInternalStepsPerAdvance,
                "explicit ODE changed the default budget");
        duplicate = ode_json.dump();
        duplicate.insert(1, R"("relative_tolerance":1e-10,)");
        Write(path, duplicate);
        Reject([&] { static_cast<void>(dq::ReadIntegrationConfiguration(path)); },
               "duplicate explicit ODE tolerance accepted");
    }
    altered = good; altered["relative_tolerance"] = 1e-6; bad(altered);
    altered = Read(zhai_path); altered["relative_tolerance"] = 1e-6; bad(altered);
}

void CheckScales(const cfg::CoordinateNewtonParameters& expected,
                 const std::optional<ci::CoordinateNewtonScales>& actual) {
    Require(actual && actual->position_correction == expected.position_correction &&
                actual->velocity_correction == expected.velocity_correction &&
                actual->acceleration_residual == expected.acceleration_residual &&
                actual->acceleration_reference == expected.acceleration_reference,
            "public coordinate family differs from the declared tool request");
}

void Vehicle(const std::filesystem::path& vehicle_path, const orvd::configuration::IntegrationParameters& input,
             bool empty_force_state) {
    auto definition = orvd::configuration::LoadVehicleDefinitionFromJsonFile(vehicle_path);
    const auto& linear = definition.force_elements.series_spring_viscous_dampers.at(0);
    const int linear_count =
        static_cast<int>(definition.force_elements.series_spring_viscous_dampers.size());
    const int existing_point_to_point_count = static_cast<int>(
        definition.force_elements.point_to_point_series_spring_bilinear_dampers.size());
    const std::string point_to_point_name = "test_point_to_point_series_damper";
    definition.force_elements.point_to_point_series_spring_bilinear_dampers.push_back(
        {point_to_point_name, linear.reference_frame_name, linear.opposite_frame_name,
         {1.079e7, 776988.0, 1e4, 5e4}});
    if (empty_force_state) {
        definition.force_elements.series_spring_viscous_dampers.clear();
        definition.force_elements.point_to_point_series_spring_bilinear_dampers.clear();
    }
    auto assembled = orvd::configuration::AssembleVehicleSystem(definition, 9.81);
    const auto& system = assembled->system();
    auto context = system.CreateDefaultRuntimeContext(0.0);
    Eigen::VectorXd initial(system.continuous_state_size());
    system.CopyContinuousState(*context, initial);
    const auto& model = assembled->model();
    const auto& binding = assembled->instance_bindings().front().binding;
    // Each free body has a distinct legal non-unit norm and alternating sign.
    double norm = 1.25;
    for (const auto& body : binding.free_body_names) {
        const auto range = model.GetFreeBodyPositionRange(model.GetRigidBodyByName(body));
        initial.segment(range.start(), 4) *= norm;
        norm = norm > 0.0 ? -(norm + 0.25) : -norm + 0.25;
    }
    auto request = input;
    auto& newmark = std::get<orvd::configuration::NewmarkIntegrationParameters>(request.method);
    // Distinct units/families make accidental cross-family reuse visible.
    newmark.newton.translation = {1e-8, 2e-7, 3e-6, 4.0};
    newmark.newton.angle = {5e-8, 6e-7, 7e-6, 8.0};
    newmark.newton.quaternion = {9e-8, 1e-6, 2e-5, 3.0};
    newmark.newton.series_force = {0.02, 0.03, 40000};
    const orvd::configuration::OdeIntegrationParameters defaults{
        orvd::configuration::OdeIntegrationMethod::kCvodeBdf2, 2e-7, 3e-8, 4e-8, 5e-3};
    const auto resolved = dq::ResolveIntegrationConfiguration(request, *assembled, initial, defaults);
    const auto layout = Json::parse(orvd::vehicle_simulation::SerializeContinuousStateLayout(*assembled, initial));
    Require(resolved.metadata.at("coordinate_layout") == layout,
            "Newmark did not use the shared physical layout");
    const auto& actual = std::get<ci::NewmarkConfiguration>(resolved.configuration.method);
    Require(resolved.metadata.at("step_size_nanoseconds") == newmark.step_size_nanoseconds,
            "declared integer step was not preserved in metadata");
    Require(actual.nominal_step_size_seconds == resolved.metadata.at("step_size_seconds").get<double>(),
            "recorded step does not equal the configured step");
    const int nq = system.generalized_positions_state_range().size();
    const auto zr = system.series_spring_damper_force_state_range();
    const int nz = zr.size();
    Require(nz == (empty_force_state ? 0 : linear_count + existing_point_to_point_count + 1),
            "mixed force-state fixture lost a family");
    const auto& scales = actual.nonlinear_solver;
    CheckScales(newmark.newton.translation, scales.translation);
    CheckScales(newmark.newton.angle, scales.angle);
    CheckScales(newmark.newton.quaternion, scales.quaternion);
    const auto check_internal = [nz](const Eigen::VectorXd& values, double expected) {
        Require(values.size() == nz && (values.array() == expected).all(),
                "Newmark scales must cover the assembled internal state");
    };
    check_internal(scales.internal_state_correction_scales, 0.02);
    check_internal(scales.internal_state_residual_scales, 0.03);
    check_internal(scales.internal_state_reference_scales, 40000);
    const auto& groups = resolved.metadata.at("newton").at("scales");
    Require(empty_force_state ? !groups.contains("series_force")
                              : groups.at("series_force") == Json{{"correction", 0.02}, {"residual", 0.03}, {"reference", 40000}},
            "metadata must report scales only when the family is present");
    for (const char* name : {"relative_tolerance", "generalized_position_absolute_tolerance",
                            "generalized_velocity_absolute_tolerance",
                            "maximum_bdf_order"}) {
        Require(resolved.metadata.at(name).is_null(), "mechanical metadata fabricated ODE values");
    }
    Require(!resolved.metadata.at("newton").contains("expanded_scales"),
            "tool metadata must not expose private solver arrays");
    Require(resolved.metadata.at("coordinate_layout").at("initial_quaternion_norms").size() ==
                binding.free_body_names.size(),
            "metadata lost per-body quaternion norms");
    const auto vr = system.generalized_velocities_state_range();
    std::vector<bool> velocity_covered(static_cast<std::size_t>(vr.size()), false);
    std::vector<bool> force_covered(static_cast<std::size_t>(nz), false);
    for (const auto& block : resolved.metadata.at("coordinate_layout").at("coordinate_blocks")) {
        const auto family = block.at("family").get<std::string>();
        if (family == "series_force") {
            const auto owner = block.at("owner").get<std::string>();
            const bool point_to_point = std::find(
                binding.point_to_point_series_spring_bilinear_damper_names.begin(),
                binding.point_to_point_series_spring_bilinear_damper_names.end(), owner) !=
                binding.point_to_point_series_spring_bilinear_damper_names.end();
            const auto range = point_to_point
                ? system.series_spring_damper_force_state_range(
                      system.GetPointToPointSeriesSpringBilinearDamperIndexByName(owner))
                : system.series_spring_damper_force_state_range(
                      system.GetSeriesSpringViscousDamperIndexByName(owner));
            const int start = range.start() - zr.start();
            Require(block.at("joint_kind") == "series_force" &&
                        block.at("unit") == "N" && block.at("size") == 1 &&
                        block.at("internal_state_start") == start &&
                        block.at("physical_state_start") == range.start(),
                    "force state lost its named range, kind or unit");
            Require(!force_covered.at(static_cast<std::size_t>(start)),
                    "metadata force blocks overlap");
            force_covered[static_cast<std::size_t>(start)] = true;
            if (owner == point_to_point_name) {
                Require(start == linear_count + existing_point_to_point_count,
                        "point-to-point state did not follow the linear series states");
            }
            continue;
        }
        const auto owner = block.at("owner").get<std::string>();
        int start;
        int size;
        if (family == "angle") {
            const auto range = model.GetJointVelocityRange(model.GetJointByName(owner));
            start = range.start();
            size = range.size();
            if (std::find(binding.ball_rpy_joint_names.begin(), binding.ball_rpy_joint_names.end(), owner) !=
                binding.ball_rpy_joint_names.end()) {
                Require(block.at("joint_kind") == "ball_rpy" &&
                            block.at("angle_order") == "roll_pitch_yaw" &&
                            block.at("rotation_convention") == "R_FM=Rz(yaw)*Ry(pitch)*Rx(roll)" &&
                            block.at("physical_velocity_kind") == "angular_velocity" &&
                            block.at("physical_velocity_expression_frame") == "parent_joint_frame",
                        "Ball-RPY layout lost its pose or physical velocity convention");
            } else {
                Require(block.at("joint_kind") == "revolute" &&
                            block.at("physical_velocity_kind") == "joint_angular_rate",
                        "revolute layout was conflated with Ball-RPY");
            }
        } else {
            const auto range = model.GetFreeBodyVelocityRange(model.GetRigidBodyByName(owner));
            start = range.start() + (family == "translation" ? 3 : 0);
            size = 3;
            Require(block.at("physical_velocity_expression_frame") == "world",
                    "free-body velocity expression frame changed");
            if (family == "quaternion") {
                Require(block.at("joint_kind") == "free_quaternion" &&
                            block.at("quaternion_order") == "wxyz" &&
                            block.at("rotation_convention") == "R_WB",
                        "free quaternion layout lost its coefficient order or rotation direction");
            } else {
                Require(block.at("joint_kind") == "free_translation" &&
                            block.at("position_expression_frame") == "world",
                        "free translation layout lost its physical convention");
            }
        }
        Require(block.at("physical_velocity_start") == vr.start() + start &&
                    block.at("physical_velocity_size") == size,
                "metadata velocity range differs from actual model ownership");
        for (int i = start; i < start + size; ++i) {
            Require(!velocity_covered.at(static_cast<std::size_t>(i)), "metadata velocity blocks overlap");
            velocity_covered[static_cast<std::size_t>(i)] = true;
        }
    }
    Require(std::all_of(velocity_covered.begin(), velocity_covered.end(), [](bool value) { return value; }),
            "metadata velocity blocks omit a physical velocity");
    Require(std::all_of(force_covered.begin(), force_covered.end(), [](bool value) { return value; }),
            "metadata force blocks omit a series force");
    orvd::configuration::IntegrationParameters zhai{orvd::configuration::ZhaiIntegrationParameters{25000}, 1000000};
    const auto zrsl = dq::ResolveIntegrationConfiguration(zhai, *assembled, initial, defaults);
    Require(zrsl.metadata.at("newton").is_null() &&
                zrsl.metadata.at("coordinate_layout") == resolved.metadata.at("coordinate_layout"),
            "Zhai acquired Newton configuration or lost coordinate ownership");
    auto wrong_initial = initial.head(initial.size() - 1).eval();
    Reject([&] { static_cast<void>(dq::ResolveIntegrationConfiguration(request, *assembled, wrong_initial, defaults)); },
           "wrong physical state dimension accepted");
    auto invalid_initial = initial;
    invalid_initial[0] = std::numeric_limits<double>::quiet_NaN();
    Reject([&] { static_cast<void>(dq::ResolveIntegrationConfiguration(request, *assembled, invalid_initial, defaults)); },
           "non-finite physical state accepted");
    const auto scenario_default =
        dq::ResolveIntegrationConfiguration(std::nullopt, *assembled, initial, defaults);
    Require(scenario_default.metadata.at("relative_tolerance") == defaults.relative_tolerance &&
                scenario_default.metadata.at("maximum_bdf_order") == 2,
            "no-option ODE defaults changed");
    Require(scenario_default.metadata.at("coordinate_layout") == layout,
            "scenario-default ODE lost the shared layout");
    const auto check_series_field = [&](const auto& selected, const auto& fallback, std::string_view field) {
        try {
            (void)dq::ResolveIntegrationConfiguration(selected, *assembled, initial, fallback);
            Require(empty_force_state, "nonpositive scale accepted for active series forces");
        } catch (const std::invalid_argument& error) {
            Require(!empty_force_state && std::string_view(error.what()).contains(field),
                    "qualification refusal must name the active series force field");
        }
    };
    auto trial_newmark = request;
    auto& force = std::get<orvd::configuration::NewmarkIntegrationParameters>(trial_newmark.method).newton.series_force;
    force = {0, 1, 1};
    check_series_field(trial_newmark, defaults, "newton.scales.series_force.correction");
    force = {1, -1, 1};
    check_series_field(trial_newmark, defaults, "newton.scales.series_force.residual");
    force = {1, 1, 0};
    check_series_field(trial_newmark, defaults, "newton.scales.series_force.reference");
    auto trial_defaults = defaults;
    trial_defaults.series_force_absolute_tolerance_newtons = -1.0;
    check_series_field(std::nullopt, trial_defaults, "series_force_absolute_tolerance_newtons");
    for (const auto method : {orvd::configuration::OdeIntegrationMethod::kCvodeBdf2,
                              orvd::configuration::OdeIntegrationMethod::kCvodeBdf5,
                              orvd::configuration::OdeIntegrationMethod::kRadau5}) {
        const orvd::configuration::IntegrationParameters explicit_request{
            orvd::configuration::OdeIntegrationParameters{method, 2e-11, 3e-12, 4e-12, 5e-9},
            5000000};
        auto trial = explicit_request;
        std::get<orvd::configuration::OdeIntegrationParameters>(trial.method)
            .series_force_absolute_tolerance_newtons = 0.0;
        check_series_field(trial, defaults, "series_force_absolute_tolerance_newtons");
        const auto explicit_result = dq::ResolveIntegrationConfiguration(
            explicit_request, *assembled, initial, defaults);
        if (method != cfg::OdeIntegrationMethod::kRadau5)
            Require(explicit_result.metadata.at("jacobian_increment_rule") == "cvode",
                    "C++ BDF recipes default to the CVODE formula");
        Require(explicit_result.configuration.maximum_internal_steps_per_advance == 5000000 &&
                    explicit_result.metadata.at("coordinate_layout") == layout &&
                    explicit_result.metadata.at("step_size_seconds").is_null() &&
                    explicit_result.metadata.at("newton").is_null(),
                "explicit ODE acquired unrelated method data or lost its physical layout");
        Require(explicit_result.metadata.at("relative_tolerance") == 2e-11 &&
                    explicit_result.metadata.at("generalized_position_absolute_tolerance") == 3e-12 &&
                    explicit_result.metadata.at("generalized_velocity_absolute_tolerance") == 4e-12 &&
                    (empty_force_state ? !explicit_result.metadata.contains("series_force_absolute_tolerance_newtons")
                                       : explicit_result.metadata.at("series_force_absolute_tolerance_newtons") == 5e-9),
                "explicit ODE metadata did not preserve the requested tolerances");
        std::visit([&](const auto& configuration) {
            using Method = std::decay_t<decltype(configuration)>;
            if constexpr (requires { configuration.tolerances; }) {
                Require(configuration.tolerances.relative_tolerance() == 2e-11,
                        "explicit relative tolerance did not reach the strong configuration");
                const auto& values = configuration.tolerances.component_absolute_tolerances();
                Require(values.size() == initial.size() && values.head(nq).isConstant(3e-12) &&
                            values.segment(vr.start(), vr.size()).isConstant(4e-12) &&
                            values.segment(zr.start(), nz).isConstant(5e-9),
                        "explicit physical tolerances did not reach their actual ranges");
                if constexpr (std::is_same_v<Method, ci::CvodeBdf2Configuration>) {
                    Require(method == orvd::configuration::OdeIntegrationMethod::kCvodeBdf2 &&
                                explicit_result.metadata.at("maximum_bdf_order") == 2,
                            "explicit BDF2 method identity changed");
                } else if constexpr (std::is_same_v<Method, ci::CvodeBdf5Configuration>) {
                    Require(method == orvd::configuration::OdeIntegrationMethod::kCvodeBdf5 &&
                                explicit_result.metadata.at("maximum_bdf_order") == 5,
                            "explicit BDF5 method identity changed");
                } else {
                    Require(method == orvd::configuration::OdeIntegrationMethod::kRadau5 &&
                                explicit_result.metadata.at("maximum_bdf_order").is_null(),
                            "explicit Radau5 method identity changed");
                }
            } else { Require(false, "explicit ODE request resolved to a mechanical method"); }
        }, explicit_result.configuration.method);
    }
    const auto construct_checked = [&](orvd::configuration::IntegrationParameters parameters) {
        const orvd::configuration::SimulationSettings settings{1'000'000, 10'000, 50'000'000, 1,
                                                              parameters};
        cfg::RequireValidSimulationSettings(settings, cfg::DescribeIntegrationStates(system));
        auto resolved_method =
            dq::ResolveIntegrationConfiguration(parameters, *assembled, initial, defaults);
        ci::SystemContinuousStateAdvancer advancer(system, assembled->compiled_plan(), *context,
                                                   std::move(resolved_method.configuration),
                                                   ci::NoCallTimeAppliedForces{});
    };
    using orvd::configuration::OdeIntegrationMethod;
    for (const auto method : {OdeIntegrationMethod::kCvodeBdf2, OdeIntegrationMethod::kCvodeBdf5,
                              OdeIntegrationMethod::kRadau5}) {
        const double relative =
            method == OdeIntegrationMethod::kRadau5 ? std::nextafter(1e-15, 1.0) : 0.0;
        construct_checked(
            {orvd::configuration::OdeIntegrationParameters{method, relative, 1e-7, 1e-6, 0.1},
             1000});
    }
    construct_checked(input);
    construct_checked({orvd::configuration::ZhaiIntegrationParameters{12'500}, 1000});
    if (empty_force_state) Require(nz == 0, "empty-z fixture was not empty");
}
}  // namespace

int main(int argc, char* argv[]) {
    if (argc != 3) {
        std::fprintf(stderr, "usage: verify_qualification_integration_configuration <source_root> <temporary_directory>\n");
        return 2;
    }
    try {
        const std::filesystem::path source(argv[1]);
        const std::filesystem::path work(argv[2]);
        std::filesystem::create_directories(work);
        const auto examples = source / "tools/dynamics_qualification/integration_configurations";
        Parsing(examples, work);
        const auto request =
            dq::ReadIntegrationConfiguration(examples / "newmark_explicit_trial.json");
        Vehicle(source / "vehicle_library/gz18/vehicle_definition.json", request, false);
        Vehicle(source / "vehicle_library/irw/vehicle_definition.json", request, false);
        Vehicle(source / "vehicle_library/gz18/vehicle_definition.json", request, true);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "qualification integration configuration: %s\n", error.what());
        return 1;
    }
    std::puts("qualification integration configuration verified");
    return 0;
}
