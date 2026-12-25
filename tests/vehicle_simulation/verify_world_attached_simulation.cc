#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iostream>
#include <iterator>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <nlohmann/json.hpp>

#include "orvd/multibody_constraints/multibody_constraints.h"
#include "orvd/scene_record/scene_record_reader.h"
#include "orvd/scene_record/scene_record_writer.h"
#include "orvd/system_assembly/system_assembly_description.h"
#include "orvd/vehicle_simulation/continuous_state_writer.h"
#include "orvd/vehicle_simulation/playback_scene_sampling.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"
#include "integration_statistics_json.h"
#include "passive_simulation_metadata.h"
#include "reaction_uniqueness.h"
#include "../multibody_constraints/rectangular_bricard.h"

namespace {
using namespace orvd;
namespace fs = std::filesystem;
using scene_observation::SamplePhase;
using vehicle_simulation::VehicleIntegration;

void Require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

const auto no_failure_archive = [](const vehicle_simulation::IntegrationFailure&) {};

multibody_runtime::RigidBodyInertiaParameters UnitInertia() {
    multibody_runtime::RigidBodyInertiaParameters inertia;
    inertia.mass_kilograms = 1.0;
    inertia.unit_inertia_moments.setOnes();
    return inertia;
}

auto OdeConfiguration(configuration::OdeIntegrationMethod method,
                      const system_assembly::SystemInstance& system) {
    return vehicle_simulation::MakeVehicleIntegrationConfiguration(
        {configuration::OdeIntegrationParameters{method, 1e-10, {}, {}, 1e-9}, 10000}, system);
}

std::array<integrators::SystemIntegrationMethodConfiguration, 2> MechanicalMethods(int nz) {
    const auto ones = Eigen::VectorXd::Ones(nz);
    return {integrators::NewmarkConfiguration{0.01, {12, {}, {}, {}, ones, ones, ones}},
            integrators::ZhaiConfiguration{0.01}};
}

std::vector<double> ReadRow(std::istream& input) {
    std::string line;
    Require(static_cast<bool>(std::getline(input, line)), "missing sample row");
    std::istringstream values(line);
    return {std::istream_iterator<double>(values), std::istream_iterator<double>()};
}

void CheckBricardReactions() {
    using multibody_constraints::MultibodyConstraints;
    // Alternate pin angles t and s obey (1 + sin t)(1 + sin s) = 1.
    for (double t : {0.0, 0.35}) {
        const double s = std::asin(-std::sin(t) / (1.0 + std::sin(t)));
        std::array<std::array<bool, 6>, 6> reference{};
        for (std::size_t cut = 0; cut < 6; ++cut) {
            multibody_constraints::tests::RectangularBricard loop(cut);
            const MultibodyConstraints constraints(loop.model, {loop.closure});
            const system_assembly::SystemAssemblyDescription description(
                loop.model, {}, &constraints);
            const system_assembly::SystemInstance system(description);
            const system_assembly::CompiledSystemPlan plan(system);
            const auto context = system.CreateDefaultRuntimeContext(0.0);
            const auto component =
                system.GetMultibodyComponentView(*context, system.multibody_component());
            Eigen::VectorXd positions(5);
            for (std::size_t i = 0; i < loop.pins.size(); ++i)
                if (i != cut)
                    positions[loop.model.GetJointPositionRange(loop.pins[i]).start()] =
                        i % 2 ? s : t;
            loop.model.SetGeneralizedPositions(&component.context(), positions);
            plan.RequireIndependentConstraints(*context);
            const auto tree = plan.CalcJointReactions(*context);
            const auto marks = vehicle_simulation::internal::JudgeReactions(system, plan, *context);
            Require(marks.spatial.size() == 6, "all six pins have uniqueness flags");
            decltype(reference) by_pin{};
            for (std::size_t i = 0; i < tree.size(); ++i) {
                const auto name = loop.model.GetJointName(tree[i].joint);
                by_pin.at(name[1] - '0') = marks.spatial[i];
            }
            by_pin[cut] = marks.spatial.back();
            // At the rectangular position only the axial torque at each pin is unique.
            if (t == 0.0) {
                for (std::size_t i = 0; i < by_pin.size(); ++i) {
                    std::array<bool, 6> expected{};
                    expected[3 + (i + 1) % 3] = true;
                    Require(by_pin[i] == expected, "self-equilibrated loads on the six pins");
                }
            }
            if (cut == 0) reference = by_pin;
            Require(by_pin == reference, "changing the cut changed the uniqueness of a reaction");
        }
    }
}

void CheckIndependentGuides() {
    // The slide already holds the point along (x+y)/sqrt(2). A unit load along
    // that line changes the guide torque about z by offset/sqrt(2). The torque's
    // share is about 5 * offset for a small offset (two forces, each scaled by 0.1).
    const auto guides = [](std::initializer_list<double> offsets, double angle = std::atan(1.0)) {
        using namespace multibody_constraints;
        using Eigen::Vector3d;
        multibody_model::MultibodyModel model;
        std::vector<Constraint> holds;
        for (double offset : offsets) {
            const auto id = std::to_string(holds.size());
            const auto body = model.AddRigidBody("block" + id, UnitInertia());
            model.AddPrismaticJoint("guide" + id, model.world_frame(), model.body_frame(body),
                                    Vector3d::UnitZ(), 0.0);
            const multibody_runtime::FixedFramePoseParameters pose{
                Eigen::AngleAxisd(angle, Vector3d::UnitZ()).toRotationMatrix(),
                {0.5, 0.5 + offset, 0.0}};
            const auto fixed = model.AddFixedFrame("fixed" + id,
                                                   multibody_model::WorldFrameOwner{}, pose);
            const auto on_body = model.AddFixedFrame("moving" + id, body, pose);
            holds.emplace_back(FramePairConstraint{"hold" + id, fixed, on_body,
                                                    {true, false, false}, HeldRotation::kNothing,
                                                    true});
        }
        model.Finalize();
        const MultibodyConstraints constraints(model, holds);
        const system_assembly::SystemAssemblyDescription description(model, {}, &constraints);
        const system_assembly::SystemInstance system(description);
        const system_assembly::CompiledSystemPlan plan(system);
        const auto context = system.CreateDefaultRuntimeContext(0.0);
        plan.RequireIndependentConstraints(*context);
        return vehicle_simulation::internal::JudgeReactions(system, plan, *context).spatial;
    };
    // With the load nearly along x, the share of y is about
    // 2e-6 / sqrt(2 + ((0.5 + offset) / 10)^2). It passes the limit between these arms.
    Require(!guides({10.0}, 2e-6).at(0)[1] && guides({20.0}, 2e-6).at(0)[1],
            "the force comparison uses the torque divided by ten metres");
    constexpr double long_arm = 1e4;
    const auto large = guides({long_arm});
    for (double offset : {0.0, 1e-7, 1e-6}) {
        const auto small = guides({offset});
        const auto both = guides({offset, long_arm});
        Require(small.at(0) == std::array{false, false, true, true, true, offset < 1e-6},
                "torque of the offset load and roundoff on a line through the guide");
        Require(both.at(0) == small.at(0) && both.at(1) == large.at(0) &&
                both.at(2) == small.at(1) && both.at(3) == large.at(1),
                "an unrelated guide changed the uniqueness of a reaction");
    }
}

void CheckRunWithNoContinuousState(const fs::path& directory) {
    multibody_model::MultibodyModel model;
    multibody_runtime::FixedFramePoseParameters pose;
    pose.p_PoFo_P = Eigen::Vector3d(1, -2, 3);
    const auto mount = model.AddFixedFrame("mount", multibody_model::WorldFrameOwner{}, pose);
    const auto block = model.AddRigidBody("block", UnitInertia());
    model.AddWeldJoint("support", mount, model.body_frame(block));
    model.Finalize();
    const system_assembly::SystemAssemblyDescription description(model);
    const system_assembly::SystemInstance system(description);
    const system_assembly::CompiledSystemPlan plan(system);
    auto accepted = system.CreateDefaultRuntimeContext(0.0);
    const configuration::SimulationSampleClock output(30'000'000, 10'000'000);
    const auto samples = vehicle_simulation::MakePlaybackSamplingTimes(output, 7'000'000);
    const double stop = output.terminal_time_seconds();
    VehicleIntegration run(OdeConfiguration(configuration::OdeIntegrationMethod::kCvodeBdf2, system),
                           system, plan, *accepted, stop, no_failure_archive);
    std::vector<double> progress;
    const auto states = run.Advance(stop, samples.times_seconds, [&](double t) { progress.push_back(t); });
    Require(states.rows() == 0 && states.cols() == 8 && accepted->time_seconds() == stop,
            "both clocks sample the empty state up to the accepted endpoint");
    Require(std::ranges::equal(progress, std::span(samples.times_seconds).subspan(1)),
            "progress follows both clocks through the terminal time");
    run.Synchronize();
    const auto work = vehicle_simulation::IntegrationWorkToJson(run.ledger());
    Require(run.method_identifier() == "none" && work.at("availability") == "not_required" &&
            work.at("epoch_count") == 0 &&
            work.at("integration_statistics").at("successful_internal_step_count") == 0 &&
            work.at("total_right_hand_side_evaluation_count") == 0 &&
            run.timings().total_wall_seconds() == 0, "clock samples record no numerical work");
    for (auto method : MechanicalMethods(system.internal_state_range().size())) {
        auto context = system.CreateDefaultRuntimeContext(0.0);
        VehicleIntegration mechanical(integrators::SystemIntegrationConfiguration{std::move(method)},
                                      system, plan, *context, stop, no_failure_archive);
        const auto samples_at_ticks = mechanical.Advance(stop, samples.times_seconds);
        Require(samples_at_ticks.rows() == 0 && samples_at_ticks.cols() == states.cols() &&
                context->time_seconds() == stop && mechanical.ledger().epoch_count() == 0,
                "an empty state needs no mechanical integrator either");
    }

    const auto output_times = output.MakeSampleTimesSeconds();
    const Eigen::MatrixXd output_states = states(Eigen::all, samples.output_columns);
    vehicle_simulation::WriteContinuousStates(
        directory / "continuous_states.tsv", output, output_times, output_states, 0, 0, 0);
    const auto observations = vehicle_simulation::WriteMechanicalObservations(
        directory, system, plan, *accepted, output, output_times, output_states);
    Require(observations.world_body_names == std::vector<std::string>{"block"}, "only the welded body is observed");
    std::ifstream state_file(directory / "continuous_states.tsv"), body_file(directory / "observations.tsv");
    std::string line;
    std::getline(state_file, line);
    Require(line == "sample_index\ttime_nanoseconds\ttime_seconds", "only the clock columns are written");
    std::getline(body_file, line);
    for (std::size_t i = 0; i < output_times.size(); ++i) {
        std::vector<double> row{static_cast<double>(i), static_cast<double>(output.TargetTimeNanoseconds(i)),
                                output_times[i]};
        Require(ReadRow(state_file) == row, "state row follows the output clock");
        row.insert(row.end(), {1, -2, 3, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0});
        Require(ReadRow(body_file) == row, "observation records the fixed pose and zero velocity");
    }
    Require(!std::getline(state_file, line) && !std::getline(body_file, line), "one row per output tick");

    scene_observation::SceneDescription scene;
    scene.topology = scene_observation::DescribeSceneTopology(model, nullptr);
    const vehicle_simulation::PlaybackSceneSampler sampler(
        model, scene.topology, run.ledger().integration_required());
    scene_record::SceneRecordWriter writer(directory / "scene", scene, {}, false);
    auto playback = system.CreateDefaultRuntimeContext(0.0);
    const auto component = system.GetMultibodyComponentView(*playback, system.multibody_component());
    for (std::size_t i = 0; i < samples.frames.size(); ++i) {
        const auto& frame = samples.frames[i];
        const double time = samples.times_seconds[frame.column];
        system.SetTimeAndContinuousState(*playback, time, states.col(frame.column));
        writer.WriteFrame(sampler.Sample(component.context(), i, samples.frames.size(),
                                         time, frame.time_nanoseconds));
    }
    writer.Close();
    const auto record = scene_record::ReadSceneRecord(directory / "scene");
    const std::array<int, 6> frame_ms{0, 7, 14, 21, 28, 30};
    Require(record.frames.size() == frame_ms.size(), "the final playback interval may be shorter");
    for (std::size_t i = 0; i < record.frames.size(); ++i) {
        const auto& frame = record.frames[i];
        const auto phase = i == 0 ? SamplePhase::kInitialAcceptedState : SamplePhase::kAcceptedEndpoint;
        Require(frame.identity.time_nanoseconds == frame_ms[i] * 1'000'000 &&
                frame.identity.phase == phase &&
                frame.bodies.at(0).position_meters == std::array<double, 3>{1, -2, 3},
                "each playback tick records the fixed body at its clock time");
    }
}

void CheckRunWithOnlyInternalForce() {
    multibody_model::MultibodyModel model;
    const auto body = model.AddRigidBody("body", UnitInertia());
    model.AddWeldJoint("support", model.world_frame(), model.body_frame(body));
    model.Finalize();
    forces::VehicleForceElementCollection elements;
    elements.series_spring_viscous_dampers.push_back(
        {"relaxation", {model.world_frame()}, {model.body_frame(body)}, forces::ForceElementAxis::kLongitudinal, 8.0, 2.0});
    const forces::VehicleForcePlan force_plan(model, std::move(elements));
    const system_assembly::SystemAssemblyDescription description(model, {.vehicle = &force_plan});
    const system_assembly::SystemInstance system(description);
    const system_assembly::CompiledSystemPlan plan(system);
    using configuration::OdeIntegrationMethod;
    const std::array times{0.0, 0.1, 0.2, 0.3};
    for (auto method : {OdeIntegrationMethod::kCvodeBdf2, OdeIntegrationMethod::kCvodeBdf5,
                        OdeIntegrationMethod::kRadau5}) {
        auto context = system.CreateDefaultRuntimeContext(0.0);
        system.SetContinuousState(*context, Eigen::VectorXd::Constant(1, 120.0));
        VehicleIntegration run(OdeConfiguration(method, system), system, plan, *context,
                               times.back(), no_failure_archive);
        const auto states = run.Advance(times.back(), times);
        Require(states.rows() == 1 && states.cols() == 4 && context->time_seconds() == times.back() &&
                run.ledger().total_statistics().successful_internal_step_count > 0,
                "the force state takes numerical steps");
        for (std::size_t i = 0; i < times.size(); ++i) {
            Require(std::abs(states(0, i) - 120.0 * std::exp(-4.0 * times[i])) < 1e-5,
                    "a series element between world and a stationary body follows Maxwell relaxation");
        }
    }
    for (auto method : MechanicalMethods(system.internal_state_range().size())) {
        const auto* name = std::holds_alternative<integrators::NewmarkConfiguration>(method) ? "newmark" : "zhai";
        auto context = system.CreateDefaultRuntimeContext(0.0);
        bool statistics_unavailable = false;
        const auto record_failure = [&](const vehicle_simulation::IntegrationFailure& failure) {
            const auto work = vehicle_simulation::IntegrationWorkToJson(failure.work);
            statistics_unavailable = work.at("availability") == "unavailable" &&
                                     work.at("integration_statistics").is_null();
        };
        try {
            VehicleIntegration run(integrators::SystemIntegrationConfiguration{std::move(method)},
                                   system, plan, *context, times.back(), record_failure);
        } catch (const std::invalid_argument& error) {
            Require(statistics_unavailable && error.what() == std::string(name) + " requires mechanical coordinates",
                    "the failure identifies the method and records unavailable statistics");
            continue;
        }
        throw std::runtime_error("a mechanical integration method accepted a pure force state");
    }
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    try {
        const auto directory = fs::path(argv[1]) /
            std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
        fs::create_directories(directory);
        CheckBricardReactions();
        CheckIndependentGuides();
        CheckRunWithNoContinuousState(directory);
        CheckRunWithOnlyInternalForce();
        fs::remove_all(directory);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
