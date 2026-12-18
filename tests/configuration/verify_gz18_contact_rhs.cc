// G53/G54: the installed GZ18 contact personality enters the vehicle RHS, and
// the same real scenario advances its local projection branches at accepted
// endpoints.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <omp.h>

#include "../installation/consumer/contact_assembly_input.h"
#include "orvd/configuration/gz18_wheel_rail_contact.h"
#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/configuration/load_track_geometry.h"
#include "orvd/configuration/load_vehicle_definition.h"
#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "orvd/integrators/system_continuous_state_advancer.h"
#include "orvd/multibody_model/multibody_model.h"
#include "orvd/wheel_rail_contact/contact_wrench.h"
#include "orvd/wheel_rail_contact/roll_yaw_pitch.h"
#include "standard_gauge_fixture.h"
#include "wheel_rail_contact/allocation_probe.h"

namespace {

using orvd::configuration::AssembledMechanicalSystem;
using orvd::configuration::LoadResolvedStartupStateFromJsonFile;
using orvd::configuration::LoadTrackGeometryFromJsonFile;
using orvd::configuration::LoadTrackGeometryRecordFromJsonFile;
using orvd::configuration::LoadVehicleDefinitionFromJsonFile;
using orvd::configuration::ResolvedWheelPairPlacement;
using orvd::integrators::ContinuousStateErrorTolerances;
using orvd::integrators::NoCallTimeAppliedForces;
using orvd::integrators::SystemContinuousStateAdvancer;
using orvd::multibody_model::AppliedBodyWrench;
using orvd::track_geometry::TrackStationRegion;

int failures = 0;

void Require(bool condition, std::string_view what) {
    if (!condition) {
        std::fprintf(stderr, "GZ18 contact RHS: %.*s\n",
                     static_cast<int>(what.size()), what.data());
        ++failures;
    }
}

double RelativeTolerance(double scale) {
    return 2.0e-10 * std::max(1.0, scale);
}

bool Near(const Eigen::VectorXd& actual, const Eigen::VectorXd& expected) {
    return (actual - expected).lpNorm<Eigen::Infinity>() <=
           RelativeTolerance(expected.lpNorm<Eigen::Infinity>());
}

bool Near(const Eigen::Vector3d& actual, const Eigen::Vector3d& expected,
          double relative = 2.0e-10) {
    return (actual - expected).lpNorm<Eigen::Infinity>() <=
           relative * std::max(1.0, expected.lpNorm<Eigen::Infinity>());
}

ContinuousStateErrorTolerances MakeGz18Tolerances() {
    Eigen::VectorXd absolute = Eigen::VectorXd::Constant(109, 1.0e-7);
    absolute.head(57).setConstant(1.0e-8);
    absolute.tail(2).setConstant(1.0);
    return ContinuousStateErrorTolerances(1.0e-6, std::move(absolute));
}

orvd::configuration::TrackGeometryRecord MakeCantedCurveWithGrade(double grade) {
    constexpr double length = 2000.0;
    return {
        .start_track_station_meters = 0.0,
        .station_node_spacing_meters = 0.5,
        .superelevation_reference_baselength_meters = 1.5,
        .curvature_profile = {{orvd::configuration::ConstantScalarSegment{length, 1.0 / 300.0}}, {}},
        .superelevation_profile = {{orvd::configuration::ConstantScalarSegment{length, 0.06}}, {}},
        .vertical_profile = {{orvd::track_geometry::ConstantGradeSegment{length, grade}}, {}}};
}

bool SameWrenchComponents(const AppliedBodyWrench& actual,
                          const AppliedBodyWrench& expected) {
    return actual.point_position_in_body_frame_meters ==
               expected.point_position_in_body_frame_meters &&
           actual.force_newtons == expected.force_newtons &&
           actual.torque_about_point_newton_metres ==
               expected.torque_about_point_newton_metres;
}

bool SameObservation(
    const orvd::forces::WheelRailContactInterfaceObservation& actual,
    const orvd::forces::WheelRailContactInterfaceObservation& expected) {
    if (actual.contact_patch_count != expected.contact_patch_count ||
        actual.rail_profile_reference_marker_track_station_meters !=
            expected.rail_profile_reference_marker_track_station_meters ||
        actual.vertical_support_force_on_wheel_newtons !=
            expected.vertical_support_force_on_wheel_newtons ||
        actual.normal_force_newtons != expected.normal_force_newtons ||
        actual.total_force_on_wheel_in_carrier_track_frame_newtons !=
            expected.total_force_on_wheel_in_carrier_track_frame_newtons) {
        return false;
    }
    for (std::size_t patch = 0; patch < actual.patches.size(); ++patch) {
        const auto& left = actual.patches[patch];
        const auto& right = expected.patches[patch];
        if (left.contact_point_in_carrier_track_frame_meters !=
                right.contact_point_in_carrier_track_frame_meters ||
            left.force_on_wheel_in_carrier_track_frame_newtons !=
                right.force_on_wheel_in_carrier_track_frame_newtons ||
            left.normal_force_newtons != right.normal_force_newtons ||
            left.longitudinal_force_on_wheel_in_contact_frame_newtons !=
                right.longitudinal_force_on_wheel_in_contact_frame_newtons ||
            left.lateral_force_on_wheel_in_contact_frame_newtons !=
                right.lateral_force_on_wheel_in_contact_frame_newtons ||
            left.longitudinal_creepage != right.longitudinal_creepage ||
            left.lateral_creepage != right.lateral_creepage ||
            left.contact_frame_angle_radians !=
                right.contact_frame_angle_radians) {
            return false;
        }
    }
    return true;
}

std::vector<AppliedBodyWrench> EvaluateContactForces(
    const AssembledMechanicalSystem& scenario,
    orvd::forces::WheelRailContactForceWorkspace& workspace) {
    const auto& assembled = *scenario.vehicle_system;
    const auto* plan = assembled.wheel_rail_contact_force_plan();
    std::vector<AppliedBodyWrench> wrenches(
        static_cast<std::size_t>(plan->body_wrench_count()));
    auto view = assembled.system().GetMultibodyComponentView(
        *scenario.initial_context,
        assembled.system().multibody_component());
    plan->CalcAppliedForces(
        view.context(), workspace,
        scenario.initial_context->wheel_rail_projection_station_hints_meters(),
        scenario.initial_context->nominal_rail_offsets_meters(),
        wrenches);
    return wrenches;
}

std::array<orvd::forces::WheelRailContactInterfaceObservation, 8>
EvaluateContactObservations(
    const AssembledMechanicalSystem& scenario,
    orvd::forces::WheelRailContactForceWorkspace& workspace) {
    const auto& assembled = *scenario.vehicle_system;
    const auto* plan = assembled.wheel_rail_contact_force_plan();
    std::array<AppliedBodyWrench, 8> wrenches;
    std::array<orvd::forces::WheelRailContactInterfaceObservation, 8>
        observations;
    auto view = assembled.system().GetMultibodyComponentView(
        *scenario.initial_context,
        assembled.system().multibody_component());
    plan->CalcAppliedForcesAndObservations(
        view.context(), workspace,
        scenario.initial_context->wheel_rail_projection_station_hints_meters(),
        scenario.initial_context->nominal_rail_offsets_meters(),
        wrenches, observations);
    return observations;
}

orvd::configuration::FreeBodyStartupState& MutableBodyState(
    orvd::configuration::ResolvedStartupState& startup,
    std::string_view name) {
    for (auto& state : startup.free_body_startup_states) {
        if (state.body_name == name) {
            return state;
        }
    }
    throw std::logic_error("test fixture has no free body named " +
                           std::string(name));
}

}  // namespace

// Calibrated at assembly, every interface carries its target load, and changing one target
// moves one rail. Two contexts of one plan hold their own offsets, a copy carries them, and
// what is not one finite offset per interface is refused with nothing written.
void CheckNominalRailOffsetsPerContext(
    const orvd::configuration::MechanicalAssemblyInput& input) {
    using orvd::forces::WheelRailContactInterfaceObservation;
    using orvd::wheel_rail_contact::WheelSide;
    const auto first = orvd::configuration::AssembleMechanicalSystem(input);
    const auto& assembled = *first.vehicle_system;
    const auto& system = assembled.system();
    const auto* plan = assembled.wheel_rail_contact_force_plan();
    auto& own = *first.initial_context;
    const auto count = static_cast<std::size_t>(plan->interface_count());

    const auto target_of = [&](int interface) {
        const auto& definition = plan->interface_definition(interface);
        std::string body;
        for (int carrier = 0; carrier < plan->carrier_count(); ++carrier)
            if (plan->carrier_definition(carrier).carrier_name == definition.carrier_name)
                body = plan->carrier_definition(carrier).body_name;
        const auto& pair = *std::ranges::find(first.wheel_pair_placements, body,
                                              &ResolvedWheelPairPlacement::station_reference_body_name);
        return definition.side == WheelSide::kLeft ? pair.left_support_force_newtons
                                                   : pair.right_support_force_newtons;
    };
    const auto forces_of = [&](orvd::system_assembly::SystemRuntimeContext& context) {
        std::vector<AppliedBodyWrench> wrenches(count);
        std::vector<WheelRailContactInterfaceObservation> seen(count);
        auto view = system.GetMultibodyComponentView(context, system.multibody_component());
        plan->CalcAppliedForcesAndObservations(
            view.context(), *plan->CreateWorkspace(),
            context.wheel_rail_projection_station_hints_meters(),
            context.nominal_rail_offsets_meters(), wrenches, seen);
        return std::pair{wrenches, seen};
    };
    const auto [stated_wrenches, stated_seen] = forces_of(own);
    for (int interface = 0; interface < plan->interface_count(); ++interface) {
        const double target = target_of(interface);
        Require(std::abs(stated_seen[static_cast<std::size_t>(interface)]
                             .vertical_support_force_on_wheel_newtons -
                         target) <= 1e-5 * target,
                "a calibrated interface does not carry its target load");
    }

    auto lighter = input;
    auto& changed_pair = lighter.blocks.front().wheel_pair_target_support_forces.front();
    changed_pair.left_support_force_newtons -= 10500.0;
    const auto second = orvd::configuration::AssembleMechanicalSystem(lighter);
    const auto moved = second.initial_context->nominal_rail_offsets_meters();
    for (int interface = 0; interface < plan->interface_count(); ++interface) {
        const auto& definition = plan->interface_definition(interface);
        const bool changed = definition.side == WheelSide::kLeft &&
                             definition.carrier_name == changed_pair.station_reference_body_name;
        const auto i = static_cast<std::size_t>(interface);
        Require(changed ? moved[i] > own.nominal_rail_offsets_meters()[i]
                        : moved[i] == own.nominal_rail_offsets_meters()[i],
                "a lighter target did not lower the rail of its own wheel alone");
    }

    const auto same = [](const std::vector<AppliedBodyWrench>& a,
                         const std::vector<AppliedBodyWrench>& b) {
        return std::ranges::equal(a, b, SameWrenchComponents);
    };
    Eigen::VectorXd state(system.continuous_state_size());
    system.CopyContinuousState(own, state);
    const auto context_at_same_state = [&] {
        auto context = system.CreateDefaultRuntimeContext(0.0);
        system.SetTimeContinuousStateAndWheelRailProjectionHints(
            *context, own.time_seconds(), state,
            own.wheel_rail_projection_station_hints_meters());
        return context;
    };
    auto other = context_at_same_state();
    system.CopyContextLocalData(own, *other);
    std::vector<double> raised(own.nominal_rail_offsets_meters().begin(),
                               own.nominal_rail_offsets_meters().end());
    for (double& offset : raised) offset -= 1.0e-5;
    system.SetNominalRailOffsets(*other, raised);
    Require(forces_of(*other).second.front().vertical_support_force_on_wheel_newtons >
                    stated_seen.front().vertical_support_force_on_wheel_newtons &&
                same(forces_of(own).first, stated_wrenches),
            "a raised rail in one context did not press harder there alone");
    auto copy = context_at_same_state();
    system.CopyContextLocalData(*other, *copy);
    Require(std::ranges::equal(copy->nominal_rail_offsets_meters(), raised) &&
                same(forces_of(*copy).first, forces_of(*other).first),
            "copying the context-local data lost the nominal rail offsets");

    const auto refused_untouched = [&](auto&& attempt) {
        try {
            attempt();
        } catch (const std::invalid_argument&) {
            return std::ranges::equal(other->nominal_rail_offsets_meters(), raised);
        }
        return false;
    };
    const std::vector<double> too_few(raised.size() - 1, 0.0);
    std::vector<double> not_finite(raised.size(), 0.0);
    not_finite.back() = std::numeric_limits<double>::quiet_NaN();
    Require(refused_untouched([&] { system.SetNominalRailOffsets(*other, too_few); }) &&
                refused_untouched(
                    [&] { system.SetNominalRailOffsets(*other, not_finite); }) &&
                refused_untouched([&] {
                    second.vehicle_system->system().SetNominalRailOffsets(*other, raised);
                }),
            "a wrong count, a non-finite offset or a foreign context was not "
            "refused with nothing written");
}

int main(int argc, char** argv) {
    if (argc != 5) {
        std::fprintf(stderr,
                     "usage: verify_gz18_contact_rhs VEHICLE STARTUP LINE "
                     "DATA_ROOT\n");
        return 2;
    }

    const auto vehicle = LoadVehicleDefinitionFromJsonFile(argv[1]);
    const auto startup = LoadResolvedStartupStateFromJsonFile(argv[2]);
    auto line = LoadTrackGeometryRecordFromJsonFile(argv[3]);
    const auto contact = orvd::test::ReferenceContact(argv[4], "gz18");
    const auto section = orvd::test::LoadStandardGaugeCrossSection(argv[4]);
    const auto input = orvd::test::ContactAssemblyInput(
        vehicle, startup, contact,
        {std::move(line), section, nullptr});
    const auto scenario = orvd::configuration::AssembleMechanicalSystem(input);

    const auto& assembled = *scenario.vehicle_system;
    const auto* contact_plan = assembled.wheel_rail_contact_force_plan();
    Require(contact_plan != nullptr, "the assembled system lost its contact plan");
    if (contact_plan == nullptr) {
        return 1;
    }
    Require(contact_plan->carrier_count() == 4,
            "the GZ18 plan does not have four shared wheelset carriers");
    Require(contact_plan->interface_count() == 8 &&
                contact_plan->body_wrench_count() == 8,
            "the GZ18 plan does not have eight fixed contact interfaces");
    Require(assembled.system().vehicle_body_wrench_count() == 56 &&
                assembled.system().wheel_rail_body_wrench_count() == 8,
            "the two force families do not occupy the expected fixed slices");
    Require(assembled.system().continuous_state_size() == 109,
            "contact changed the GZ18 continuous-state dimension");

    auto& runtime_context = *scenario.initial_context;

    // Exercise the combined accepted-state transaction directly on the real
    // GZ18 context. Invalid projection hints must be rejected before a valid,
    // deliberately changed time or state can be partially committed.
    Eigen::VectorXd transaction_baseline_state(109);
    assembled.system().CopyContinuousState(runtime_context,
                                           transaction_baseline_state);
    const double transaction_baseline_time = runtime_context.time_seconds();
    const std::vector<double> transaction_baseline_hints(
        runtime_context.wheel_rail_projection_station_hints_meters().begin(),
        runtime_context.wheel_rail_projection_station_hints_meters().end());
    Eigen::VectorXd transaction_candidate_state = transaction_baseline_state;
    transaction_candidate_state.tail(2) += Eigen::Vector2d(1.0, -1.0);
    const auto RequireProjectionTransactionRefusal =
        [&](std::span<const double> invalid_hints, std::string_view message) {
            bool rejected = false;
            try {
                assembled.system()
                    .SetTimeContinuousStateAndWheelRailProjectionHints(
                        runtime_context, transaction_baseline_time + 0.125,
                        transaction_candidate_state, invalid_hints);
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            Eigen::VectorXd state_after_refusal(109);
            assembled.system().CopyContinuousState(runtime_context,
                                                   state_after_refusal);
            Require(rejected &&
                        runtime_context.time_seconds() ==
                            transaction_baseline_time &&
                        state_after_refusal == transaction_baseline_state &&
                        std::equal(
                            transaction_baseline_hints.begin(),
                            transaction_baseline_hints.end(),
                            runtime_context
                                .wheel_rail_projection_station_hints_meters()
                                .begin()),
                    message);
        };
    std::vector<double> wrong_count_hints = transaction_baseline_hints;
    wrong_count_hints.pop_back();
    RequireProjectionTransactionRefusal(
        wrong_count_hints,
        "wrong-sized projection hints partially committed accepted state");
    std::vector<double> nonfinite_hints = transaction_baseline_hints;
    nonfinite_hints.front() = std::numeric_limits<double>::quiet_NaN();
    RequireProjectionTransactionRefusal(
        nonfinite_hints,
        "non-finite projection hints partially committed accepted state");

    std::unordered_map<std::string, double> resolved_station;
    std::unordered_map<std::string, const ResolvedWheelPairPlacement*>
        resolved_placement;
    for (const ResolvedWheelPairPlacement& placement :
         scenario.wheel_pair_placements) {
        resolved_station.emplace(placement.station_reference_body_name,
                                 placement.track_station_meters);
        resolved_placement.emplace(placement.station_reference_body_name,
                                   &placement);
    }
    struct ExpectedWheelsetStation {
        std::string_view body_name;
        double station_meters;
        TrackStationRegion region;
    };
    constexpr std::array<ExpectedWheelsetStation, 4> kExpectedWheelsetStations{
        ExpectedWheelsetStation{"front_leading_wheelset", 9.1,
                                TrackStationRegion::kWithinDefinedInterval},
        ExpectedWheelsetStation{"front_trailing_wheelset", 6.6,
                                TrackStationRegion::kWithinDefinedInterval},
        ExpectedWheelsetStation{"rear_leading_wheelset", -6.6,
                                TrackStationRegion::kBeforeDefinedInterval},
        ExpectedWheelsetStation{"rear_trailing_wheelset", -9.1,
                                TrackStationRegion::kBeforeDefinedInterval},
    };
    for (const ExpectedWheelsetStation& expected :
         kExpectedWheelsetStations) {
        const std::string name(expected.body_name);
        Require(resolved_station.contains(name) &&
                    resolved_station.at(name) == expected.station_meters,
                "the formal zero-reference GZ18 scene lost an authoritative "
                "wheelset station");
        Require(contact_plan->track_geometry().ClassifyTrackStation(
                    expected.station_meters) == expected.region,
                "a formal GZ18 wheelset is in the wrong base-track definition "
                "region");
    }
    for (int carrier = 0; carrier < contact_plan->carrier_count(); ++carrier) {
        const std::string name(contact_plan->carrier_name(carrier));
        Require(resolved_station.contains(name),
                "a frozen carrier has no resolved wheelset placement");
        if (resolved_station.contains(name)) {
            Require(contact_plan->initial_projection_station_meters(carrier) ==
                        resolved_station.at(name),
                    "a projection anchor differs from its resolved wheelset "
                    "station");
        }
        Require(runtime_context
                        .wheel_rail_projection_station_hints_meters()[
                            static_cast<std::size_t>(carrier)] ==
                    contact_plan->initial_projection_station_meters(carrier),
                "a runtime projection history was not seeded from its G53 "
                "anchor");
        Require(contact_plan->interface_name(2 * carrier) == name + ".left" &&
                    contact_plan->interface_name(2 * carrier + 1) ==
                        name + ".right",
                "a carrier does not own one left and one right interface");
    }

    Eigen::VectorXd compiled_derivatives(109);
    assembled.compiled_plan().CalcStateTimeDerivatives(
        runtime_context, compiled_derivatives);
    Require(compiled_derivatives.allFinite(),
            "the first contact-enabled direct RHS is not finite");

    // Rebuild the same static evaluation order through the public typed plans.
    // This is independent of CompiledSystemPlan's wrench slicing and catches a
    // missing source, overlapping slices or forward dynamics evaluated early.
    auto component = assembled.system().GetMultibodyComponentView(
        runtime_context, assembled.system().multibody_component());
    std::vector<AppliedBodyWrench> all_wrenches(64);
    Eigen::VectorXd series_derivatives(2);
    assembled.force_plan().CalcAppliedForces(
        component.context(), runtime_context.series_spring_damper_forces(),
        runtime_context.nominal_forces(),
        std::span(all_wrenches).first(56), series_derivatives);
    auto independent_contact_workspace = contact_plan->CreateWorkspace();
    contact_plan->CalcAppliedForces(
        component.context(), *independent_contact_workspace,
        runtime_context.wheel_rail_projection_station_hints_meters(),
        runtime_context.nominal_rail_offsets_meters(),
        std::span(all_wrenches).subspan(56, 8));
    Eigen::VectorXd multibody_derivatives(107);
    component.model().CalcStateTimeDerivatives(
        component.context(), all_wrenches, {}, {},
        component.forward_dynamics_workspace(), multibody_derivatives);
    Eigen::VectorXd independently_rebuilt(109);
    independently_rebuilt.head(107) = multibody_derivatives;
    independently_rebuilt.tail(2) = series_derivatives;
    Require(Near(compiled_derivatives, independently_rebuilt),
            "the compiled direct RHS differs from its independently rebuilt "
            "typed-force order");

    // One binary and one real GZ18 state request 1/2/4/8/16 threads through the
    // standard OpenMP process setting. The runtime may apply a tighter resource
    // limit. Each wheel owns a fixed output slot and no
    // cross-wheel floating-point reduction exists, so anything short of
    // bitwise equality would expose shared scratch or nondeterministic publish
    // order rather than an acceptable parallel rounding difference.
    const int original_openmp_dynamic = omp_get_dynamic();
    const int original_openmp_max_threads = omp_get_max_threads();
    Require(contact_plan->maximum_worker_count() == 8,
            "the contact plan must expose its actual eight-worker cap");
    omp_set_dynamic(0);
    std::array<AppliedBodyWrench, 8> reference_parallel_wrenches;
    std::array<orvd::forces::WheelRailContactInterfaceObservation, 8>
        reference_parallel_observations;
    Eigen::VectorXd reference_parallel_rhs(109);
    bool have_parallel_reference = false;
    for (const int requested_threads : {1, 2, 4, 8, 16}) {
        omp_set_num_threads(requested_threads);
        Require(contact_plan->requested_worker_count() ==
                    std::min(8, requested_threads) &&
                    omp_get_max_threads() == requested_threads &&
                    omp_get_dynamic() == 0,
                "contact worker queries must respect the cap without changing OpenMP settings");
        // Keep every worker-count comparison on a fresh exact-input cache so
        // the real eight-interface contact kernel, rather than eight cache
        // hits left by the preceding request, remains under test.
        auto parallel_contact_workspace = contact_plan->CreateWorkspace();
        std::array<AppliedBodyWrench, 8> candidate_wrenches;
        std::array<orvd::forces::WheelRailContactInterfaceObservation, 8>
            candidate_observations;
        contact_plan->CalcAppliedForcesAndObservations(
            component.context(), *parallel_contact_workspace,
            runtime_context.wheel_rail_projection_station_hints_meters(),
            runtime_context.nominal_rail_offsets_meters(),
            candidate_wrenches, candidate_observations);
        Eigen::VectorXd candidate_rhs(109);
        assembled.compiled_plan().CalcStateTimeDerivatives(runtime_context,
                                                            candidate_rhs);
        if (!have_parallel_reference) {
            reference_parallel_wrenches = candidate_wrenches;
            reference_parallel_observations = candidate_observations;
            reference_parallel_rhs = candidate_rhs;
            have_parallel_reference = true;
            continue;
        }
        for (std::size_t ordinal = 0; ordinal < candidate_wrenches.size();
             ++ordinal) {
            Require(candidate_wrenches[ordinal].body ==
                            reference_parallel_wrenches[ordinal].body &&
                        candidate_wrenches[ordinal].expressed_in_frame ==
                            reference_parallel_wrenches[ordinal]
                                .expressed_in_frame &&
                        SameWrenchComponents(
                            candidate_wrenches[ordinal],
                            reference_parallel_wrenches[ordinal]),
                    "changing the requested OpenMP worker count changed an interface "
                    "wrench");
            Require(SameObservation(
                        candidate_observations[ordinal],
                        reference_parallel_observations[ordinal]),
                    "changing the requested OpenMP worker count changed an interface "
                    "observation");
        }
        Require(candidate_rhs == reference_parallel_rhs,
                "changing the requested OpenMP worker count changed the "
                "109-state RHS");
    }

    // Create and prepare a fresh cache outside the allocation scope. Its first
    // batch is then a real cold-cache contact evaluation, not a cache-only
    // surrogate. Neither that batch nor the warmed direct RHS may reach the
    // ordinary global C++ allocation replacements; the probe intentionally
    // does not claim to intercept direct malloc or an OpenMP runtime's private
    // allocator.
    auto allocation_contact_workspace = contact_plan->CreateWorkspace();
    std::size_t rhs_allocations = 0;
    {
        orvd::test::AllocationScope allocation_scope;
        contact_plan->CalcAppliedForces(
            component.context(), *allocation_contact_workspace,
            runtime_context.wheel_rail_projection_station_hints_meters(),
            runtime_context.nominal_rail_offsets_meters(),
            std::span(all_wrenches).subspan(56, 8));
        assembled.compiled_plan().CalcStateTimeDerivatives(
            runtime_context, compiled_derivatives);
        assembled.compiled_plan().CalcStateTimeDerivatives(
            runtime_context, compiled_derivatives);
        rhs_allocations = allocation_scope.allocations();
    }
    Require(rhs_allocations == 0,
            "a prepared cold-cache contact batch or warmed direct RHS called "
            "first-party ordinary C++ operator new/new[]");
    int nested_request = 0;
    bool active_parallel_region = false;
#pragma omp parallel num_threads(2)
    {
#pragma omp single
        {
            active_parallel_region = omp_in_parallel() != 0;
            nested_request = contact_plan->requested_worker_count();
        }
    }
    Require(!active_parallel_region || nested_request == 1,
            "contact evaluation inside an active OpenMP region must request serial work");
    omp_set_num_threads(original_openmp_max_threads);
    omp_set_dynamic(original_openmp_dynamic);

    const auto baseline_contact = EvaluateContactForces(
        scenario, *independent_contact_workspace);
    const Eigen::Matrix3d polar_mirror =
        (Eigen::Vector3d(1.0, -1.0, 1.0)).asDiagonal();
    const Eigen::Matrix3d axial_mirror =
        (Eigen::Vector3d(-1.0, 1.0, -1.0)).asDiagonal();
    double largest_support_arm_moment = 0.0;
    for (int carrier = 0; carrier < contact_plan->carrier_count(); ++carrier) {
        const auto& left = baseline_contact[2 * carrier];
        const auto& right = baseline_contact[2 * carrier + 1];
        const auto wheelset = assembled.model().GetRigidBodyByName(
            contact_plan->carrier_name(carrier));
        Require(right.body == wheelset && left.body == wheelset,
                "a contact wrench is bound to the wrong rigid body");
        Require(right.point_position_in_body_frame_meters.isZero() &&
                    left.point_position_in_body_frame_meters.isZero() &&
                    right.expressed_in_frame == assembled.model().world_frame() &&
                    left.expressed_in_frame == assembled.model().world_frame(),
                "a contact wrench is not reduced to the wheelset origin in "
                "the inertial frame");
        Require(Near(left.force_newtons, polar_mirror * right.force_newtons) &&
                    Near(left.torque_about_point_newton_metres,
                         axial_mirror *
                             right.torque_about_point_newton_metres),
                "the straight-track left/right contact wrenches are not mirror "
                "images");
        largest_support_arm_moment = std::max(
            {largest_support_arm_moment,
             right.torque_about_point_newton_metres.norm(),
             left.torque_about_point_newton_metres.norm()});
        const auto& placement =
            *resolved_placement.at(std::string(contact_plan->carrier_name(
                carrier)));
        Require(std::abs(-right.force_newtons.z() -
                         placement.right_support_force_newtons) < 5.0 &&
                    std::abs(-left.force_newtons.z() -
                             placement.left_support_force_newtons) < 5.0,
                "the resolved start-up support load does not reach the direct "
                "contact wrench");
    }
    Require(largest_support_arm_moment > 1000.0,
            "the wrench fixture has no observable contact support-arm moment");

    // Independently reduce the eight spatial wrenches to generalized force,
    // then check both virtual power and the resulting acceleration increment.
    const int nv = assembled.model().num_generalized_velocities();
    const int nq = assembled.model().num_generalized_positions();
    Eigen::VectorXd contact_generalized_force = Eigen::VectorXd::Zero(nv);
    double spatial_power = 0.0;
    Eigen::MatrixXd angular_jacobian(3, nv);
    Eigen::MatrixXd translational_jacobian(3, nv);
    for (const AppliedBodyWrench& wrench : baseline_contact) {
        assembled.model()
            .CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
                component.context(), wrench.body,
                wrench.point_position_in_body_frame_meters, &angular_jacobian,
                &translational_jacobian);
        contact_generalized_force.noalias() +=
            angular_jacobian.transpose() *
                wrench.torque_about_point_newton_metres +
            translational_jacobian.transpose() * wrench.force_newtons;
        const auto velocity =
            assembled.model()
                .CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(
                    component.context(), wrench.body);
        spatial_power +=
            wrench.torque_about_point_newton_metres.dot(
                velocity.angular_velocity_radians_per_second()) +
            wrench.force_newtons.dot(
                velocity
                    .translational_velocity_at_frame_origin_meters_per_second());
    }
    Require(std::abs(contact_generalized_force.dot(
                         runtime_context.generalized_velocities()) -
                     spatial_power) <= RelativeTolerance(std::abs(spatial_power)),
            "contact generalized force and spatial-wrench virtual power "
            "disagree");

    Eigen::VectorXd vehicle_only_derivatives(107);
    component.model().CalcStateTimeDerivatives(
        component.context(), std::span(all_wrenches).first(56), {}, {},
        component.forward_dynamics_workspace(), vehicle_only_derivatives);
    Eigen::MatrixXd mass_matrix(nv, nv);
    component.model().CalcGeneralizedMassMatrix(component.context(),
                                                mass_matrix);
    const Eigen::VectorXd recovered_contact_force =
        mass_matrix *
        (independently_rebuilt.segment(nq, nv) -
         vehicle_only_derivatives.segment(nq, nv));
    Require(Near(recovered_contact_force, contact_generalized_force),
            "the acceleration increment does not equal M^-1 times the eight "
            "contact wrenches");

    // Lift one wheelset by a mechanical 50 mm. Its two fixed interface slots
    // remain present and become valid zero wrenches; the other three wheelsets
    // must be unaffected. This rejects output compression and stale shared
    // workspace state without treating an ordinary loss of contact as an error.
    Eigen::VectorXd original_state(assembled.system().continuous_state_size());
    assembled.system().CopyContinuousState(runtime_context, original_state);
    Eigen::VectorXd lifted_state = original_state;
    const auto lifted_body = assembled.model().GetRigidBodyByName(
        contact_plan->carrier_name(0));
    const auto lifted_range =
        assembled.model().GetFreeBodyPositionRange(lifted_body);
    lifted_state[lifted_range.start() + 6] -= 0.05;
    assembled.system().SetContinuousState(runtime_context, lifted_state);
    const auto lifted_contact = EvaluateContactForces(
        scenario, *independent_contact_workspace);
    for (int interface = 0; interface < 2; ++interface) {
        Require(lifted_contact[interface].force_newtons.isZero() &&
                    lifted_contact[interface]
                        .torque_about_point_newton_metres.isZero(),
                "a lifted wheelset did not retain two zero-wrench interface "
                "slots");
    }
    for (std::size_t interface = 2; interface < lifted_contact.size();
         ++interface) {
        Require(lifted_contact[interface].force_newtons ==
                        baseline_contact[interface].force_newtons &&
                    lifted_contact[interface].torque_about_point_newton_metres ==
                        baseline_contact[interface]
                            .torque_about_point_newton_metres,
                "lifting one carrier changed another carrier's contact "
                "wrench");
    }
    assembled.system().SetContinuousState(runtime_context, original_state);

    // A yawed, graded, canted-curve irregularity fixture checks both
    // stages of the frozen WRL/GZ18 station selection at the real force-plan
    // call site. The shared carrier station first supplies the lateral slope
    // that corrects yaw; the corrected yaw then chooses the side-specific
    // profile station. Both series have visibly different slopes at the shared,
    // right and left stations, so sampling a fixed station cannot masquerade as
    // the two-stage contract. The grade also separates planar ds/dt from the
    // three-dimensional path speed.
    auto yawed_startup = startup;
    constexpr double kYawRadians = 0.04;
    constexpr double kAccumulatedSpinRadians = 0.31;
    const std::string yawed_wheelset =
        vehicle.mechanical_track_station_layout
            .wheel_pair_station_reference_body_names.front();
    auto& yawed_body = MutableBodyState(yawed_startup, yawed_wheelset);
    yawed_body.rotation_local_track_from_body = Eigen::Quaterniond(
        Eigen::AngleAxisd(kYawRadians, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(kAccumulatedSpinRadians,
                          Eigen::Vector3d::UnitY()));
    yawed_body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second +=
        Eigen::Vector3d(0.02, 0.0, -0.01);
    constexpr std::array<double, 9> fixture_stations{
        -20.0, 0.0, 8.8, 9.0, 9.1, 9.2, 9.4, 20.0, 40.0};
    constexpr std::array<double, 9> fixture_lateral{
        -8.0e-6, 6.0e-6, -4.0e-6, 3.0e-6, 9.0e-6,
        -5.0e-6, 2.0e-6, -3.0e-6, 5.0e-6};
    constexpr std::array<double, 9> fixture_vertical{
        7.0e-6, -5.0e-6, 5.0e-6, -7.0e-6, 1.0e-6,
        8.0e-6, -4.0e-6, 4.0e-6, -6.0e-6};
    constexpr std::array<double, 9> fixture_gauge{
        1e-6, -2e-6, 3e-6, -4e-6, 5e-6, -6e-6, 7e-6, -8e-6, 9e-6};
    constexpr std::array<double, 9> fixture_roll{
        -1e-6, 2e-6, -3e-6, 4e-6, -5e-6, 6e-6, -7e-6, 8e-6, -9e-6};
    const orvd::wheel_rail_contact::TrackIrregularityField fixture_oracle(
        fixture_stations, fixture_lateral, fixture_stations,
        fixture_vertical, fixture_stations, fixture_gauge,
        fixture_stations, fixture_roll);
    auto fixture_irregularity = std::make_unique<
        orvd::wheel_rail_contact::TrackIrregularityField>(
        fixture_stations, fixture_lateral, fixture_stations,
        fixture_vertical, fixture_stations, fixture_gauge,
        fixture_stations, fixture_roll);
    const auto* const fixture_irregularity_address =
        fixture_irregularity.get();
    constexpr double kFixtureGrade = 0.02;
    auto yawed_input = orvd::test::ContactAssemblyInput(
        vehicle, yawed_startup, contact,
        {MakeCantedCurveWithGrade(kFixtureGrade), section, std::move(fixture_irregularity)});
    const auto yawed_scenario = orvd::configuration::AssembleMechanicalSystem(yawed_input);
    yawed_input.track->irregularity.reset();
    const auto yawed_zero_field_scenario =
        orvd::configuration::AssembleMechanicalSystem(yawed_input);
    const auto* yawed_plan =
        yawed_scenario.vehicle_system->wheel_rail_contact_force_plan();
    const auto* yawed_zero_field_plan =
        yawed_zero_field_scenario.vehicle_system->wheel_rail_contact_force_plan();
    Require(yawed_plan->track_irregularity_field() ==
                fixture_irregularity_address,
            "the contact plan did not expose its owned irregularity field");
    Require(yawed_zero_field_plan->track_irregularity_field() == nullptr,
            "the zero-irregularity contact plan exposed a field");
    auto yawed_workspace = yawed_plan->CreateWorkspace();
    const auto yawed_wrenches =
        EvaluateContactForces(yawed_scenario, *yawed_workspace);
    const auto yawed_observations =
        EvaluateContactObservations(yawed_scenario, *yawed_workspace);
    auto yawed_zero_field_workspace =
        yawed_zero_field_plan->CreateWorkspace();
    const auto yawed_zero_field_wrenches = EvaluateContactForces(
        yawed_zero_field_scenario, *yawed_zero_field_workspace);

    const auto independent_personality = orvd::configuration::AssembleGz18WheelRailContact(
        argv[4], yawed_startup.wheel_rail_binding,
        orvd::test::LoadStandardGaugeCrossSection(argv[4]));
    using orvd::wheel_rail_contact::BuildContactPoseScalars;
    using orvd::wheel_rail_contact::PlaceRailProfileLongitudinalOrigin;
    using orvd::wheel_rail_contact::RailProfileFrame;
    using orvd::wheel_rail_contact::ResolveRollYawPitch;
    using orvd::wheel_rail_contact::ResolveRollYawPitchRates;
    using orvd::wheel_rail_contact::SafeAtan2Ratio;
    using orvd::wheel_rail_contact::SpatialWrench;
    using orvd::wheel_rail_contact::TrackIrregularity;
    using orvd::wheel_rail_contact::WheelProfileRigidMotion;
    using orvd::wheel_rail_contact::WheelRailContactInput;
    using orvd::wheel_rail_contact::WheelRailPoseInput;
    using orvd::wheel_rail_contact::WheelSide;

    const auto& yawed_assembled = *yawed_scenario.vehicle_system;
    auto yawed_component = yawed_assembled.system().GetMultibodyComponentView(
        *yawed_scenario.initial_context,
        yawed_assembled.system().multibody_component());
    const auto wheel_body =
        yawed_assembled.model().GetRigidBodyByName(yawed_wheelset);
    const auto body_pose = yawed_assembled.model().CalcPoseInWorld(
        yawed_component.context(), wheel_body);
    const auto body_velocity = yawed_assembled.model()
                                   .CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(
                                       yawed_component.context(), wheel_body);
    const double shared_station =
        yawed_plan->initial_projection_station_meters(0);
    const auto shared_track =
        yawed_plan->track_geometry().EvaluateTrackFrame(shared_station);
    const Eigen::Matrix3d rotation_track_from_inertial =
        shared_track.pose().rotation_inertial_from_track().transpose();
    const Eigen::Vector3d body_origin_in_track =
        rotation_track_from_inertial *
        (body_pose.translation() -
         shared_track.pose().origin_in_inertial_meters());
    const Eigen::Vector3d body_velocity_in_track =
        rotation_track_from_inertial *
        body_velocity
            .translational_velocity_at_frame_origin_meters_per_second();
    const Eigen::Vector3d body_omega_in_track =
        rotation_track_from_inertial *
        body_velocity.angular_velocity_radians_per_second();
    const auto angles = ResolveRollYawPitch(
        rotation_track_from_inertial * body_pose.rotation());
    const Eigen::Vector3d centerline_derivative_in_track =
        rotation_track_from_inertial *
        shared_track.centerline_derivative_in_inertial_meters_per_meter();
    const Eigen::Vector3d track_rotation_rate_in_track =
        rotation_track_from_inertial *
        shared_track.track_frame_rotation_rate_in_inertial_radians_per_meter();
    const double station_rate =
        body_velocity_in_track.x() /
        (centerline_derivative_in_track.x() +
         track_rotation_rate_in_track.cross(body_origin_in_track).x());
    const auto rates = ResolveRollYawPitchRates(
        body_omega_in_track - track_rotation_rate_in_track * station_rate,
        angles.roll_radians, angles.yaw_radians);
    const double path_rate =
        shared_track.centerline_derivative_in_inertial_meters_per_meter().norm() *
        station_rate;
    Require(std::abs(path_rate - station_rate) > 1.0e-3,
            "the graded fixture did not separate path speed from planar "
            "station rate");
    const double shared_lateral_slope =
        fixture_oracle.LateralSlopeMetersPerMeter(shared_station);
    const Eigen::Matrix3d rotation_track_from_wheel_profile =
        Eigen::AngleAxisd(angles.roll_radians, Eigen::Vector3d::UnitX())
            .toRotationMatrix() *
        Eigen::AngleAxisd(angles.yaw_radians, Eigen::Vector3d::UnitZ())
            .toRotationMatrix();
    Require(std::abs(angles.pitch_radians - kAccumulatedSpinRadians) < 1.0e-14,
            "the integration fixture lost its non-zero accumulated wheel spin");
    struct DirectInterfaceResult {
        SpatialWrench wrench_in_inertial;
        double effective_station_meters{0.0};
        double lateral_slope_meters_per_meter{0.0};
        double vertical_slope_meters_per_meter{0.0};
    };
    const auto RebuildInterface = [&](WheelSide side) {
        auto constants = independent_personality->pose_constants(side);
        // The plan places this rail at the offset calibrated for its interface.
        constants.rail_vertical_datum_meters =
            yawed_scenario.initial_context->nominal_rail_offsets_meters()[
                side == WheelSide::kLeft ? 0 : 1];
        const double gauge_sign = side == WheelSide::kLeft ? 1.0 : -1.0;
        const double effective_yaw = angles.yaw_radians - SafeAtan2Ratio(
            (shared_lateral_slope + gauge_sign * 0.5 *
                 fixture_oracle.GaugeSlopeMetersPerMeter(shared_station)) *
                station_rate,
            station_rate);
        const double effective_offset =
            -std::sin(effective_yaw) *
            constants.wheel_lateral_datum_meters;
        const double effective_lateral =
            body_origin_in_track.y() +
            std::cos(effective_yaw) *
                constants.wheel_lateral_datum_meters;
        const double effective_station =
            shared_station +
            effective_offset /
                (1.0 - yawed_plan->track_geometry().CurvatureRadiansPerMeter(
                           shared_station) *
                           effective_lateral);
        const auto profile_track =
            yawed_plan->track_geometry().EvaluateTrackFrame(effective_station);
        const double irregularity_lateral =
            fixture_oracle.LateralDisplacementMeters(effective_station);
        const double irregularity_vertical =
            fixture_oracle.VerticalDisplacementMeters(effective_station);
        const double lateral_slope =
            fixture_oracle.LateralSlopeMetersPerMeter(effective_station) +
            gauge_sign * 0.5 *
                fixture_oracle.GaugeSlopeMetersPerMeter(effective_station);
        const double vertical_slope =
            fixture_oracle.VerticalSlopeMetersPerMeter(effective_station);

        // Independently place the nominal datum with a vector rotation and a
        // subsequent track-axis gauge translation. Do not call the production
        // placement helper when constructing this force-plan oracle.
        const double roll = fixture_oracle.RollRadians(effective_station);
        const Eigen::Vector3d rotated_datum =
            Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()) *
            Eigen::Vector3d(0.0, constants.rail_lateral_datum_meters,
                            constants.rail_vertical_datum_meters);
        constants.rail_lateral_datum_meters = rotated_datum.y() +
            gauge_sign * 0.5 *
                fixture_oracle.GaugeNarrowingMeters(effective_station);
        constants.rail_vertical_datum_meters = rotated_datum.z();
        constants.rail_roll_radians += roll;

        const Eigen::Vector3d wheel_profile_offset =
            rotation_track_from_wheel_profile *
            Eigen::Vector3d(0.0, constants.wheel_lateral_datum_meters, 0.0);
        Require(body_omega_in_track.cross(wheel_profile_offset).norm() >
                    1.0e-3,
                "the integration fixture lost its non-collinear "
                "profile-datum velocity");
        WheelProfileRigidMotion wheel_motion;
        wheel_motion.origin_track_meters =
            body_origin_in_track + wheel_profile_offset;
        wheel_motion.rotation_track_from_profile =
            rotation_track_from_wheel_profile;
        wheel_motion.origin_velocity_track_meters_per_second =
            body_velocity_in_track +
            body_omega_in_track.cross(wheel_profile_offset);
        wheel_motion.angular_velocity_track_radians_per_second =
            body_omega_in_track;
        wheel_motion.arc_rate_meters_per_second = path_rate;
        wheel_motion.wheel_pitch_rate_radians_per_second =
            rates.pitch_rate_radians_per_second;

        RailProfileFrame rail_frame;
        const Eigen::Vector3d rail_origin_in_inertial =
            profile_track.pose().origin_in_inertial_meters() +
            profile_track.pose().rotation_inertial_from_track() *
                Eigen::Vector3d(
                    0.0,
                    constants.rail_lateral_datum_meters +
                        irregularity_lateral,
                    constants.rail_vertical_datum_meters +
                        irregularity_vertical);
        rail_frame.origin_track_meters =
            rotation_track_from_inertial *
            (rail_origin_in_inertial -
             shared_track.pose().origin_in_inertial_meters());
        rail_frame.rotation_track_from_profile =
            rotation_track_from_inertial *
            profile_track.pose().rotation_inertial_from_track() *
            Eigen::AngleAxisd(std::atan2(lateral_slope, 1.0),
                              Eigen::Vector3d::UnitZ())
                .toRotationMatrix() *
            Eigen::AngleAxisd(-std::atan2(vertical_slope, 1.0),
                              Eigen::Vector3d::UnitY())
                .toRotationMatrix() *
            Eigen::AngleAxisd(constants.rail_roll_radians,
                              Eigen::Vector3d::UnitX())
                .toRotationMatrix();
        rail_frame.origin_track_meters = PlaceRailProfileLongitudinalOrigin(
            independent_personality->rail_profile_origin_mode(),
            rail_frame.origin_track_meters,
            rail_frame.rotation_track_from_profile, body_origin_in_track,
            effective_station - shared_station);
        const double actual_profile_coordinate =
            (rail_frame.rotation_track_from_profile.transpose() *
             (rail_frame.origin_track_meters - body_origin_in_track))
                .x();
        Require(std::abs(actual_profile_coordinate -
                         (effective_station - shared_station)) <
                    1.0e-14,
                "the non-zero-yaw rail origin does not satisfy the profile "
                "coordinate invariant");

        WheelRailPoseInput pose_input;
        pose_input.placement = {
            body_origin_in_track.y(), body_origin_in_track.z(),
            angles.roll_radians, angles.yaw_radians};
        pose_input.track_station_rate_meters_per_second = station_rate;
        pose_input.irregularity = TrackIrregularity{
            irregularity_lateral, irregularity_vertical,
            lateral_slope * station_rate, vertical_slope * station_rate};
        WheelRailContactInput contact_input;
        contact_input.pose = BuildContactPoseScalars(constants, pose_input);
        contact_input.rail_frame = rail_frame;
        contact_input.wheel = wheel_motion;
        contact_input.rail_roll_excitation_radians = roll;
        orvd::wheel_rail_contact::WheelRailContactWorkspace contact_workspace;
        independent_personality->model(side).PrepareWorkspace(contact_workspace);
        const auto contact_result =
            independent_personality->model(side).Evaluate(contact_input,
                                                           contact_workspace);
        SpatialWrench direct_wrench;
        for (std::size_t patch = 0; patch < contact_result.count; ++patch) {
            const auto at_body = orvd::wheel_rail_contact::TransportWrench(
                contact_result.patches[patch].wrench.rail_on_wheel,
                contact_result.patches[patch].wrench.contact_point_meters,
                body_origin_in_track);
            direct_wrench.force_newtons += at_body.force_newtons;
            direct_wrench.moment_newton_meters += at_body.moment_newton_meters;
        }
        direct_wrench = orvd::wheel_rail_contact::RotateWrench(
            direct_wrench,
            shared_track.pose().rotation_inertial_from_track());
        return DirectInterfaceResult{direct_wrench, effective_station,
                                     lateral_slope, vertical_slope};
    };
    const DirectInterfaceResult direct_right =
        RebuildInterface(WheelSide::kRight);
    const DirectInterfaceResult direct_left =
        RebuildInterface(WheelSide::kLeft);
    Require(std::abs(direct_right.effective_station_meters - shared_station) >
                    1.0e-3 &&
                std::abs(direct_left.effective_station_meters - shared_station) >
                    1.0e-3 &&
                std::abs(direct_right.effective_station_meters -
                         direct_left.effective_station_meters) > 4.0e-2,
            "the fixture did not separate the shared, right and left "
            "sampling stations");
    Require(std::abs(shared_lateral_slope -
                     direct_right.lateral_slope_meters_per_meter) > 1.0e-8 &&
                std::abs(shared_lateral_slope -
                         direct_left.lateral_slope_meters_per_meter) > 1.0e-8 &&
                std::abs(direct_right.lateral_slope_meters_per_meter -
                         direct_left.lateral_slope_meters_per_meter) > 1.0e-8 &&
                std::abs(direct_right.vertical_slope_meters_per_meter -
                         direct_left.vertical_slope_meters_per_meter) > 1.0e-8,
            "the nonlinear field did not distinguish the three slope "
            "sampling stations");
    for (const auto& [interface, direct] :
         {std::pair{1, &direct_right}, std::pair{0, &direct_left}}) {
        Require(yawed_observations[interface]
                        .rail_profile_reference_marker_track_station_meters ==
                    direct->effective_station_meters,
                "the published rail-profile reference-marker station does "
                "not equal the station consumed by the real interface");
        Require(Near(yawed_wrenches[interface].force_newtons,
                     direct->wrench_in_inertial.force_newtons) &&
                    Near(yawed_wrenches[interface]
                             .torque_about_point_newton_metres,
                         direct->wrench_in_inertial.moment_newton_meters),
                "the force plan's non-zero-yaw irregularity wrench does not "
                "use the two-stage profile-station and rigid-profile "
                "contract");
    }
    for (int interface = 4; interface < 8; ++interface) {
        Require(SameWrenchComponents(
                    yawed_wrenches[interface],
                    yawed_zero_field_wrenches[interface]),
                "an interface on the left straight continuation consumed "
                "irregularity outside the base-track definition interval");
    }
    Require(std::abs(fixture_oracle.LateralDisplacementMeters(-6.6)) +
                        std::abs(fixture_oracle.VerticalDisplacementMeters(
                            -9.1)) >
                    1.0e-6,
            "the rear-interface suppression fixture has no non-zero raw "
            "field outside the base-track definition interval");
    std::array<AppliedBodyWrench, 8> irregularity_hot_wrenches;
    std::size_t irregularity_allocations = 0;
    {
        orvd::test::AllocationScope allocation_scope;
        yawed_plan->CalcAppliedForces(
            yawed_component.context(), *yawed_workspace,
            yawed_scenario.initial_context->wheel_rail_projection_station_hints_meters(),
            yawed_scenario.initial_context->nominal_rail_offsets_meters(),
            irregularity_hot_wrenches);
        yawed_plan->CalcAppliedForces(
            yawed_component.context(), *yawed_workspace,
            yawed_scenario.initial_context->wheel_rail_projection_station_hints_meters(),
            yawed_scenario.initial_context->nominal_rail_offsets_meters(),
            irregularity_hot_wrenches);
        irregularity_allocations = allocation_scope.allocations();
    }
    Require(irregularity_allocations == 0,
            "the warmed non-zero-irregularity contact path allocated heap "
            "storage");

    // A contact-enabled system owns one line.  The lower-level research overload
    // remains available for systems without contact, but it must not create a
    // start-up context against a second line while the contact plan evaluates
    // another one.
    bool separate_line_was_rejected = false;
    try {
        const auto separate_line = LoadTrackGeometryFromJsonFile(argv[3]);
        (void)orvd::configuration::AssembleResolvedInitialContext(
            assembled, startup, separate_line);
    } catch (const std::invalid_argument& error) {
        separate_line_was_rejected =
            std::string_view(error.what()).find("already owns the line") !=
            std::string_view::npos;
    }
    Require(separate_line_was_rejected,
            "a contact-enabled system accepted a second line for start-up "
            "assembly");

    // Put the same real vehicle just inside the base track's right definition
    // boundary.
    // The accepted vehicle then crosses onto TrackGeometry's native straight
    // continuation. The finite JSON interval stays observable, but is not a
    // wall in the vehicle dynamics.
    auto boundary_line = LoadTrackGeometryRecordFromJsonFile(argv[3]);
    const double boundary_end_station =
        orvd::configuration::BuildTrackGeometry(boundary_line).end_track_station_meters();
    double foremost_station = -std::numeric_limits<double>::infinity();
    for (const auto& placement : scenario.wheel_pair_placements) {
        foremost_station = std::max(foremost_station, placement.track_station_meters);
    }
    constexpr double kBoundaryInitialInsetMeters = 0.035;
    auto boundary_startup = startup;
    const double distance_to_boundary_start =
        boundary_end_station - kBoundaryInitialInsetMeters - foremost_station;
    for (auto& body : boundary_startup.free_body_startup_states) {
        body.track_station_meters += distance_to_boundary_start;
    }
    const auto boundary_input = orvd::test::ContactAssemblyInput(
        vehicle, boundary_startup, contact,
        {std::move(boundary_line), section, nullptr});
    const auto boundary_scenario = orvd::configuration::AssembleMechanicalSystem(boundary_input);
    const auto& boundary_system = *boundary_scenario.vehicle_system;
    auto& boundary_context = *boundary_scenario.initial_context;
    SystemContinuousStateAdvancer boundary_advancer(
        boundary_system.system(), boundary_system.compiled_plan(),
        boundary_context, orvd::integrators::SystemIntegrationConfiguration{
            orvd::integrators::CvodeBdf2Configuration{MakeGz18Tolerances()}}, NoCallTimeAppliedForces{});
    constexpr double kAcceptedHistoryTargetSeconds = 1.0e-3;
    boundary_advancer.AdvanceTo(kAcceptedHistoryTargetSeconds);
    Require(boundary_context.time_seconds() == kAcceptedHistoryTargetSeconds,
            "the boundary scenario did not establish an accepted history");
    const std::array<double, 5> boundary_sample_times{
        kAcceptedHistoryTargetSeconds, 1.5e-3, 2.0e-3, 2.5e-3, 3.0e-3};
    const Eigen::MatrixXd boundary_samples =
        boundary_advancer.AdvanceToWithDenseStateSamples(
            boundary_sample_times.back(), boundary_sample_times);
    Require(boundary_context.time_seconds() == boundary_sample_times.back() &&
                boundary_samples.rows() == 109 &&
                boundary_samples.cols() ==
                    static_cast<Eigen::Index>(boundary_sample_times.size()) &&
                boundary_samples.allFinite(),
            "the GZ18 right-boundary crossing did not produce one finite "
            "accepted state batch");
    const auto continued_hints =
        boundary_context.wheel_rail_projection_station_hints_meters();
    Require(std::any_of(continued_hints.begin(), continued_hints.end(),
                        [&](double station) {
                            return station > boundary_end_station;
                        }),
            "no GZ18 carrier crossed onto the right straight continuation");
    Eigen::VectorXd continued_rhs(109);
    boundary_system.compiled_plan().CalcStateTimeDerivatives(boundary_context,
                                                             continued_rhs);
    Require(continued_rhs.allFinite(),
            "the right straight continuation did not feed a finite vehicle "
            "RHS");

    CheckNominalRailOffsetsPerContext(input);

    if (failures != 0) {
        return 1;
    }
    std::puts("GZ18 contact direct RHS verified");
    return 0;
}
