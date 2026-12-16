#include "wheels.h"

#include <algorithm>
#include <format>
#include <optional>
#include <stdexcept>
#include <variant>

#include "orvd/equilibrium/solution_not_found.h"

namespace orvd::equilibrium {
namespace {

using configuration::FreeBodyStartupState;
using configuration::MechanicalAssemblyBlock;
using configuration::MechanicalAssemblyInput;
using configuration::VehicleContactCarrierDeclaration;
using configuration::VehicleContactDeclaration;
using configuration::VehicleContactInterfaceDeclaration;
using Eigen::Matrix3d;
using Eigen::Vector3d;
using wheel_rail_contact::WheelSide;

std::size_t CarrierIndex(const VehicleContactDeclaration& contact,
                         const VehicleContactInterfaceDeclaration& interface) {
    return static_cast<std::size_t>(
        std::ranges::find(contact.carriers, interface.carrier_name,
                          &VehicleContactCarrierDeclaration::carrier_name) -
        contact.carriers.begin());
}

// A wheel turns about its axle, which therefore has the same direction in the axes
// of the wheel and of its carrier.
Vector3d AxleToTheLeft(const VehicleContactCarrierDeclaration& carrier) {
    return -carrier.rotation_body_from_nonspinning_wheel_profile.col(1);
}

const FreeBodyStartupState& RequireOnTrack(const MechanicalAssemblyBlock& block,
                                           const std::string& body_name) {
    for (const auto& placed : block.free_bodies)
        if (const auto* body = std::get_if<FreeBodyStartupState>(&placed);
            body && body->body_name == body_name)
            return *body;
    throw std::invalid_argument("contact carrier body '" + body_name +
                                "' requires track coordinates");
}

}  // namespace

std::vector<internal::Wheel> internal::CollectWheels(const MechanicalAssemblyInput& input) {
    std::vector<Wheel> wheels;
    for (const auto& block : input.blocks) {
        if (!block.contact) continue;
        for (const auto& interface : block.contact->interfaces) {
            const auto& body = interface.wheel_body_name;
            const auto& carrier = block.contact->carriers[CarrierIndex(*block.contact, interface)];
            if (std::ranges::find(wheels, body, &Wheel::body_name) == wheels.end())
                wheels.push_back({body, AxleToTheLeft(carrier),
                                  input.contact->wheel.nominal_rolling_radius_meters,
                                  interface.independent_wheel_revolute_joint_name});
        }
    }
    return wheels;
}

std::vector<internal::WheelSupport> internal::CollectWheelSupports(
    const MechanicalAssemblyInput& input, const track_geometry::TrackGeometry* line) {
    std::vector<WheelSupport> supports;
    for (const auto& block : input.blocks) {
        if (!block.contact) continue;
        if (!input.contact)
            throw std::invalid_argument("declared wheel-rail interfaces require contact settings");
        const double datum = input.contact->wheel.wheel_lateral_datum_magnitude_meters;
        for (const auto& interface : block.contact->interfaces) {
            const auto& carrier = block.contact->carriers[CarrierIndex(*block.contact, interface)];
            const auto track = line->EvaluateTrackFrame(
                RequireOnTrack(block, carrier.body_name).track_station_meters);
            supports.push_back(
                {interface.wheel_body_name,
                 (interface.side == WheelSide::kLeft ? datum : -datum) * AxleToTheLeft(carrier),
                 -track.pose().rotation_inertial_from_track().col(2)});
        }
    }
    return supports;
}

std::vector<double> internal::CalcWheelLoads(const configuration::AssembledVehicleSystem& assembled,
                                             system_assembly::SystemRuntimeContext& context) {
    const auto* contact = assembled.wheel_rail_contact_force_plan();
    if (!contact) return {};
    const auto& system = assembled.system();
    const auto count = static_cast<std::size_t>(contact->interface_count());
    std::vector<multibody_model::AppliedBodyWrench> wrenches(count);
    std::vector<forces::WheelRailContactInterfaceObservation> observations(count);
    contact->CalcAppliedForcesAndObservations(
        system.GetMultibodyComponentView(context, system.multibody_component()).context(),
        *contact->CreateWorkspace(), context.wheel_rail_projection_station_hints_meters(), wrenches,
        observations);
    std::vector<double> loads;
    for (const auto& observation : observations)
        loads.push_back(observation.vertical_support_force_on_wheel_newtons);
    return loads;
}

void internal::RecordWheelLoads(std::span<const double> loads, MechanicalAssemblyInput& input) {
    auto load = loads.begin();
    for (auto& block : input.blocks) {
        auto& pairs = block.wheel_pair_target_support_forces;
        pairs.clear();
        if (!block.contact) continue;
        for (const auto& carrier : block.contact->carriers) pairs.push_back({carrier.body_name});
        for (const auto& interface : block.contact->interfaces) {
            auto& pair = pairs[CarrierIndex(*block.contact, interface)];
            (interface.side == WheelSide::kLeft ? pair.left_support_force_newtons
                                                : pair.right_support_force_newtons) = *load++;
        }
    }
}

void internal::RequireLoadedWheels(std::span<const double> loads, double total_weight,
                                   const MechanicalAssemblyInput& input) {
    auto load = loads.begin();
    for (const auto& block : input.blocks) {
        if (!block.contact) continue;
        for (const auto& interface : block.contact->interfaces) {
            if (!(*load > 1e-12 * total_weight))
                throw SolutionNotFound(std::format(
                    "the solution gives interface '{}' a support of {} N, not a compressive one",
                    interface.interface_name, *load));
            ++load;
        }
    }
}

Vector3d internal::CalcTrackDirection(const MechanicalAssemblyInput& input,
                                      const track_geometry::TrackGeometry& line) {
    constexpr double kRounding = 1e-9;
    std::optional<Matrix3d> first;
    for (const auto& block : input.blocks)
        for (const auto& placed : block.free_bodies) {
            const auto* body = std::get_if<FreeBodyStartupState>(&placed);
            if (!body) continue;
            const auto track = line.EvaluateTrackFrame(body->track_station_meters);
            const Matrix3d rotation = track.pose().rotation_inertial_from_track();
            if (!first) first = rotation;
            if ((rotation - *first).norm() > kRounding ||
                track.track_frame_rotation_rate_in_inertial_radians_per_meter().norm() > kRounding)
                throw std::invalid_argument(
                    "a straight run needs track of one direction, grade and superelevation under "
                    "the whole vehicle; it changes at '" +
                    body->body_name + "'");
        }
    return first->col(0);
}

void internal::RequireNoTyres(const MechanicalAssemblyInput& input) {
    for (const auto& block : input.blocks)
        if (!block.mechanics.tyre_road_contacts.empty())
            throw std::invalid_argument(
                "a system with tyres is not supported by the equilibrium solvers");
}

}  // namespace orvd::equilibrium
