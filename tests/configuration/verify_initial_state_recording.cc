// The way back from a state to the records of an input. Every coordinate, velocity
// and internal force of a vehicle gets a value of its own. Recorded and assembled
// again, the vehicle has to be in the same state.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <Eigen/Dense>

#include "configuration/standard_gauge_fixture.h"
#include "installation/consumer/contact_assembly_input.h"
#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/configuration/load_track_geometry.h"
#include "orvd/configuration/load_vehicle_definition.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

namespace {

namespace cfg = orvd::configuration;
using Eigen::VectorXd;
using enum orvd::multibody_model::MechanicalCoordinateKind;

int failure_count = 0;

void Expect(bool condition, const std::string& description) {
    if (!condition) {
        std::printf("FAIL %s\n", description.c_str());
        ++failure_count;
    }
}

VectorXd StateOf(const orvd::system_assembly::SystemInstance& system,
                 const orvd::system_assembly::SystemRuntimeContext& context) {
    VectorXd state(system.continuous_state_size());
    system.CopyContinuousState(context, state);
    return state;
}

void CheckRecording(const std::string& name, const cfg::MechanicalAssemblyInput& input,
                    const orvd::track_geometry::TrackGeometry* line) {
    const auto scene = cfg::AssembleMechanicalSystem(input);
    const auto& assembled = *scene.vehicle_system;
    const auto& system = assembled.system();
    const auto& model = assembled.model();
    const int nq = model.num_generalized_positions();
    const VectorXd stated = StateOf(system, *scene.initial_context);

    std::vector<cfg::ResolvedBodyPlacement> placements;
    const auto placed = cfg::PlaceMechanicalInitialState(input, line, placements);
    const auto at_rest = placed.MakeRuntimeContextAtRest(assembled);
    const VectorXd resting = StateOf(system, *at_rest);
    Expect(resting.head(nq) == stated.head(nq) && resting.tail(stated.size() - nq).isZero(0.0) &&
               at_rest->nominal_forces() == scene.initial_context->nominal_forces(),
           name + " at rest keeps its positions and nominal forces alone");
    Expect(placed.GeneralizedVelocities(model) ==
               stated.segment(nq, model.num_generalized_velocities()),
           name + " gives out its stated velocities");

    VectorXd state = stated;
    for (int i = 0; i < state.size(); ++i) state[i] += (i % 2 ? 1e-3 : -1e-3) * (1 + i % 7);
    for (const auto& block : model.coordinate_blocks()) {
        auto positions = state.segment(block.positions.start(), block.positions.size());
        if (block.kind == kFreeQuaternion) positions.normalize();
        if (block.kind == kFreeTranslation) positions.array() += 0.3;
    }
    system.SetContinuousState(*scene.initial_context, state);

    auto recorded = input;
    for (auto& block : recorded.blocks) {
        block.series_spring_viscous_dampers.clear();
        block.point_to_point_series_spring_bilinear_dampers.clear();
        block.tyre_lateral_forces.clear();
    }
    cfg::RecordInitialState(assembled, *scene.initial_context, line, recorded);
    // Placed again, the records alone make the round trip. A run would also shift its rails for
    // the target loads in this state, which wheels lifted by 0.3 m do not carry.
    std::vector<cfg::ResolvedBodyPlacement> replaced;
    const auto again =
        cfg::PlaceMechanicalInitialState(recorded, line, replaced).MakeInitialRuntimeContext(assembled);
    VectorXd found = StateOf(system, *again);
    for (const auto& block : model.coordinate_blocks())
        if (block.kind == kFreeQuaternion) {
            auto rotation = found.segment<4>(block.positions.start());
            if (rotation.dot(state.segment<4>(block.positions.start())) < 0.0) rotation *= -1.0;
        }
    const double largest =
        ((found - state).array().abs() / state.array().abs().max(1.0)).maxCoeff();
    Expect(largest < 1e-14, name + " returns to the recorded state");
    for (std::size_t i = 0; i < input.blocks.size(); ++i) {
        const auto& before = input.blocks[i];
        const auto& after = recorded.blocks[i];
        Expect(std::ranges::equal(before.free_bodies, after.free_bodies, {},
                                  [](const auto& body) { return body.index(); },
                                  [](const auto& body) { return body.index(); }) &&
                   before.translational_spring_dampers == after.translational_spring_dampers &&
                   before.point_to_point_hysteretic_springs ==
                       after.point_to_point_hysteretic_springs &&
                   before.wheel_pair_target_support_forces ==
                       after.wheel_pair_target_support_forces,
               name + " keeps its kinds of coordinates, nominal forces and wheel loads");
    }
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: verify_initial_state_recording DATA_ROOT\n");
        return 2;
    }
    const std::filesystem::path root = argv[1];
    const auto vehicles = root / "vehicle_library";

    // Where the line goes from a tangent into a canted curve.
    const cfg::MechanicalAssemblyTrack track{
        cfg::LoadTrackGeometryRecordFromJsonFile(
            root / "track_library/geometries/r300_centerline_superelevation_1100m.json"),
        orvd::test::LoadStandardGaugeCrossSection(root), nullptr};
    const auto line = cfg::BuildTrackGeometry(track.geometry);
    const auto into_the_curve = [&](cfg::MechanicalAssemblyInput input) {
        for (auto& block : input.blocks)
            for (auto& body : block.free_bodies)
                std::get<cfg::FreeBodyStartupState>(body).track_station_meters +=
                    line.first_curved_track_station_meters().value() + 10.0;
        return input;
    };
    const auto rail_vehicle = [&](const char* vehicle) {
        return orvd::test::ContactAssemblyInput(
            cfg::LoadVehicleDefinitionFromJsonFile(vehicles / vehicle / "vehicle_definition.json"),
            cfg::LoadResolvedStartupStateFromJsonFile(
                vehicles / vehicle / "startup_states/moving_startup_60kmh.json"),
            orvd::test::ReferenceContact(root, vehicle), track);
    };
    const auto project = [&](const char* path, auto track_and_contact) {
        const auto document = orvd::vehicle_project::ReadProjectDocument(vehicles / path, {});
        return orvd::vehicle_project::ResolveProjectAssemblyInput(
            document.model, 9.81, std::move(track_and_contact.first),
            std::move(track_and_contact.second));
    };
    auto gz18 = rail_vehicle("gz18");
    CheckRecording("gz18", into_the_curve(gz18), &line);
    CheckRecording("irw", into_the_curve(rail_vehicle("irw")), &line);
    auto train = project("gz18/consists/three_car.json", std::pair{gz18.track, gz18.contact});
    for (auto& block : train.blocks)
        for (auto& coupler : block.point_to_point_hysteretic_springs)
            coupler.axial_force_newtons = -250.0;
    CheckRecording("three gz18", into_the_curve(std::move(train)), &line);
    CheckRecording("vtt",
                   project("vtt/subsystem.json",
                           std::pair<std::optional<cfg::MechanicalAssemblyTrack>,
                                     std::optional<cfg::MechanicalContactSettings>>{}),
                   nullptr);
    if (failure_count != 0) return 1;
    std::printf("PASS initial state recording\n");
    return 0;
}
