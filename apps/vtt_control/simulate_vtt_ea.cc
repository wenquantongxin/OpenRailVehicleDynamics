#include <algorithm>
#include <array>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/load_vtt_ea_mpc.h"
#include "orvd/configuration/simulation_settings.h"
#include "orvd/control/vtt_ea_reference_path.h"
#include "orvd/multibody_model/multibody_evaluation_context.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"

namespace {
namespace fs = std::filesystem;
namespace cfg = orvd::configuration;
namespace ctl = orvd::control;
namespace mb = orvd::multibody_model;
namespace sim = orvd::vehicle_simulation;
namespace project = orvd::vehicle_project;

struct Task {
    ctl::VttEaReferencePath path;
    double target_speed;
};

Task ReadTask(const fs::path& file, double hinge_distance) {
    const auto task = nlohmann::json::parse(std::ifstream(file));
    const auto& road = task.at("road_meters");
    const auto& circle = task.at("circle_meters");
    const auto& box = task.at("rectangle_meters");
    // Task geometry is right-positive; the controller and observations are left-positive.
    const ctl::VttEaRoadTask geometry{
        road.at("min_x"), road.at("max_x"), -road.at("max_y").get<double>(), -road.at("min_y").get<double>(),
        circle.at("x"), -circle.at("y").get<double>(), circle.at("radius"),
        box.at("x"), -box.at("y").get<double>(), box.at("length"), box.at("width"),
        task.at("reference_clearance_meters"), task.at("reference_spacing_meters")};
    return {{geometry, task.at("body_length_meters"), task.at("body_width_meters"), hinge_distance},
            task.at("target_speed_meters_per_second")};
}

// Each section's two axle angles precede its four torques in the recording.
template <typename T>
std::array<T, 18> SectionOrder(const std::array<T, 6>& angles, const std::array<T, 12>& torques) {
    std::array<T, 18> ports;
    for (std::size_t i = 0; i < 3; ++i) {
        std::copy_n(angles.data() + 2 * i, 2, ports.data() + 6 * i);
        std::copy_n(torques.data() + 4 * i, 4, ports.data() + 6 * i + 2);
    }
    return ports;
}

struct Hinge {
    mb::JointHandle joint;
    mb::FrameHandle from;
};

struct HingeForces {
    Eigen::Vector3d from, world;  // Parent on child in ORVD axes (N).
};

std::vector<HingeForces> Reactions(const cfg::AssembledVehicleSystem& assembly,
                                  orvd::system_assembly::SystemRuntimeContext& accepted,
                                  const std::vector<Hinge>& hinges) {
    const auto all = assembly.compiled_plan().CalcJointReactions(accepted);
    const auto& system = assembly.system();
    const auto view = system.GetMultibodyComponentView(accepted, system.multibody_component());
    std::vector<HingeForces> forces;
    for (const auto& hinge : hinges) {
        const auto& world = std::ranges::find(all, hinge.joint, &mb::JointReaction::joint)->force_in_world_newtons;
        const auto from = assembly.model().CalcPoseInWorld(view.context(), hinge.from);
        forces.push_back({from.rotation().transpose() * world, world});
    }
    return forces;
}

void WriteSample(std::ostream& csv, double time, const cfg::VttEaSample& sample,
                 const std::vector<HingeForces>& forces, const ctl::VttControlCommand* outgoing) {
    csv << time;
    for (std::size_t i = 0; i < 9; ++i) csv << ',' << sample.observation.planar_state[i];
    if (outgoing) {
        for (double value : SectionOrder(outgoing->angles_radians, outgoing->torques_newton_metres))
            csv << ',' << value;
    } else {
        csv << std::string(18, ',');  // The terminal observation has no outgoing interval.
    }
    for (const auto& force : forces) {
        for (const auto& vector : {force.from, force.world})
            csv << ',' << vector.x() << ',' << -vector.y() << ',' << -vector.z();
    }
    csv << '\n';
}

void Run(const fs::path& subsystem, const fs::path& parameters, const fs::path& scenario,
         const fs::path& output, const cfg::IntegrationParameters& integration_parameters) {
    sim::SimulationResultDirectory results(output);
    const auto& directory = results.working_path();
    fs::copy_file(parameters, directory / "ea_mpc.json");
    fs::copy_file(scenario, directory / "task.json");

    const auto document = project::ReadProjectDocument(subsystem, {});
    const auto input = project::ResolveProjectAssemblyInput(document.model, 9.81, {}, {});
    auto assembled = cfg::AssembleMechanicalSystem(input);
    const auto& assembly = *assembled.vehicle_system;
    auto configuration = sim::MakeVehicleIntegrationConfiguration(integration_parameters, assembly.system());
    cfg::WriteIntegrationConfiguration(directory / "integration.json", integration_parameters);
    auto& accepted = *assembled.initial_context;
    const auto asset = cfg::LoadVttEaMpcFromJsonFile(directory / "ea_mpc.json");
    const auto task = ReadTask(directory / "task.json", asset.controller.hinge_distance_meters);
    cfg::VttEaMpcEventSession session(assembly, asset.binding, ctl::VttEaMpcController(asset.controller),
                                      asset.actuator);

    auto csv = sim::OpenSimulationResultFile(directory / "observations.csv");
    csv << std::setprecision(std::numeric_limits<double>::max_digits10) << "time_s";
    for (unsigned i = 1; i <= asset.binding.observation_frames.size(); ++i)
        csv << ",car" << i << "_x_m,car" << i << "_y_m,car" << i << "_heading_rad";
    for (const auto& name : SectionOrder(asset.binding.angle_channels, asset.binding.torque_channels))
        csv << ',' << name;
    std::vector<Hinge> hinges;
    for (const auto& joint : input.blocks.front().mechanics.ball_rpy_joints) {
        hinges.push_back({assembly.model().GetJointByName(joint.name),
                          assembly.model().GetFrameByName(joint.parent_frame_name)});
        for (const auto* frame : {"", "_world"})
            for (char axis : std::string_view{"xyz"})
                csv << ',' << joint.name << frame << "_f" << axis << "_N";
    }
    csv << '\n';

    std::size_t decisions{}, applications{};
    auto commit = [&] {
        // Sample endpoint forces before changing the inputs for the next interval.
        const auto forces = Reactions(assembly, accepted, hinges);
        const auto event = session.ApplyUpdate(accepted, task.path, task.target_speed);
        WriteSample(csv, event.time_seconds, event.sample, forces, &event.applied);
        decisions += event.decision;
        ++applications;
    };

    constexpr double duration = 16.0;
    commit();
    sim::VehicleIntegration integration(
        std::move(configuration), assembly, accepted, duration, [](const auto& error) {
            std::cerr << error.phase << " failed at " << error.last_accepted_time_seconds << " s\n";
        });
    session.ConfirmBackendSynchronized();
    while (true) {
        session.RequireReadyToAdvance();
        const std::array times{accepted.time_seconds(), session.next_event_time_seconds()};
        integration.Advance(times.back(), times);
        if (times.back() == duration) break;
        commit();
        integration.Synchronize();
        session.ConfirmBackendSynchronized();
    }
    WriteSample(csv, accepted.time_seconds(), session.Observe(accepted), Reactions(assembly, accepted, hinges), nullptr);
    csv.close();
    auto run = sim::OpenSimulationResultFile(directory / "run.json");
    const nlohmann::json counts{{"decisions", decisions}, {"applications", applications}, {"duration_seconds", duration}};
    run << counts.dump(2) << '\n';
    run.close();
    results.Publish();
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 5 && !(argc == 7 && std::string_view(argv[5]) == "--integration-config")) {
        std::cerr << "usage: orvd_simulate_vtt_ea SUBSYSTEM.json EA_MPC.json TASK.json OUTPUT_DIR"
                     " [--integration-config PATH]\n";
        return 2;
    }
    try {
        const cfg::IntegrationParameters defaults{
            cfg::OdeIntegrationParameters{cfg::OdeIntegrationMethod::kCvodeBdf5, 1e-13, 1e-14, 1e-14, {}, 1e-9},
            orvd::integrators::kDefaultMaximumInternalStepsPerAdvance};
        Run(argv[1], argv[2], argv[3], argv[4], argc == 7 ? cfg::ReadIntegrationConfiguration(argv[6]) : defaults);
        return 0;
    } catch (const cfg::SimulationSettingsError& error) {
        std::cerr << error.field << ": " << error.what() << '\n';
        return 1;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
