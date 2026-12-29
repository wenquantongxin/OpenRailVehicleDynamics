#include <cmath>
#include <exception>
#include <cstdio>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/integrators/system_continuous_state_advancer.h"

namespace {

using namespace orvd;
constexpr double kAmplitudeMeters = 0.25;

configuration::MechanicalAssemblyInput Oscillator() {
    configuration::MechanicalAssemblyInput input{};
    input.gravitational_acceleration_meters_per_second_squared = 9.81;
    auto& block = input.blocks.emplace_back();
    auto& model = block.mechanics;
    model.vehicle_name = "oscillator";
    model.mechanical_definition_identifier = "oscillator";
    model.rigid_bodies.push_back({.name = "mass", .mass_kilograms = 2.0,
        .inertia_moments_about_center_of_mass_kilogram_square_meters = Eigen::Vector3d::Ones()});
    model.fixed_frames.push_back({.name = "anchor", .body_name = "world",
        .position_in_body_frame_meters = -Eigen::Vector3d::UnitX()});
    model.prismatic_joints.push_back({"slide", "world", "mass", Eigen::Vector3d::UnitX(), 0.0});
    model.force_elements.point_to_point_linear_spring_dampers.push_back(
        {"spring", "anchor", "mass", {1.0, 8.0, 0.0}});
    block.prismatic_joints.push_back({"slide", kAmplitudeMeters, 0.0});
    return input;
}

void CheckNear(double measured, double expected, const char* quantity) {
    const double tolerance = 1e-8 * (std::abs(expected) < 1e-8 ? 1.0 : std::abs(expected));
    if (!(std::abs(measured - expected) <= tolerance)) {
        throw std::runtime_error(std::string(quantity) + ": expected " + std::to_string(expected) +
                                 ", measured " + std::to_string(measured));
    }
}

void CheckMotion(const configuration::MechanicalAssemblyInput& input) {
    const auto run = configuration::AssembleMechanicalSystem(input);
    const auto& model = *run.vehicle_system;
    integrators::SystemContinuousStateAdvancer advancer(
        model.system(), model.compiled_plan(), *run.initial_context,
        integrators::SystemIntegrationConfiguration{integrators::CvodeBdf5Configuration{
            {1e-13, Eigen::Vector2d::Constant(1e-15)}}}, integrators::NoCallTimeAppliedForces{});

    std::vector<double> times;
    for (int i = 0; i <= 2100; ++i) times.push_back(0.002 * i);
    const auto states = advancer.AdvanceToWithDenseStateSamples(times.back(), times);
    std::vector<double> descending_crossings;
    for (std::size_t i = 0; i < times.size(); ++i) {
        const double x = states(0, i);
        CheckNear(x, kAmplitudeMeters * std::cos(2 * times[i]), "displacement (m)");
        CheckNear(states(1, i), -2 * kAmplitudeMeters * std::sin(2 * times[i]), "velocity (m/s)");
        if (i > 0 && states(0, i - 1) > 0.0 && x <= 0.0) {
            const double previous = states(0, i - 1);
            descending_crossings.push_back(std::lerp(times[i - 1], times[i], previous / (previous - x)));
        }
    }
    if (descending_crossings.size() != 2) throw std::runtime_error("expected two descending crossings");
    const double period = descending_crossings[1] - descending_crossings[0];
    CheckNear(period, std::numbers::pi, "period (s)");
    std::printf("Checked %zu states, measured period %.12f s\n", times.size(), period);
}

void CheckWrongInitialState(configuration::MechanicalAssemblyInput input) {
    auto& block = input.blocks.front();
    block.prismatic_joints.clear();
    block.revolute_joints.push_back({"slide", kAmplitudeMeters, 0.0});
    try {
        (void)configuration::AssembleMechanicalSystem(input);
    } catch (const std::invalid_argument& error) {
        if (std::string_view(error.what()).find("slide") != std::string_view::npos &&
            std::string_view(error.what()).find("revolute") != std::string_view::npos) return;
        throw;
    }
    throw std::runtime_error("accepted angular initial values for a prismatic joint");
}

}  // namespace

int main() {
    try {
        const auto input = Oscillator();
        CheckMotion(input);
        CheckWrongInitialState(input);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
