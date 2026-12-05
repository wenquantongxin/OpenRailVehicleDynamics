#pragma once

#include <algorithm>
#include <cstdint>
#include <expected>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "orvd/configuration/initial_positions.h"
#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/configuration/load_track_geometry.h"
#include "orvd/configuration/load_vehicle_contact_record.h"
#include "orvd/configuration/load_vehicle_definition.h"
#include "orvd/configuration/resolved_startup_state.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/configuration/vehicle_definition.h"
#include "orvd/vehicle_project/make_vehicle_project_from_vehicle_definition.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_initial_state.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "orvd/vehicle_project_editing/vehicle_project_mechanical_check_report.h"
#include "orvd/vehicle_project_editing/vehicle_project_property_subjects.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_edit_refusal.h"
#include "vehicle_project/simulation_settings_example.h"
#include "vehicle_project/vehicle_project_comparison.h"

// What the vehicle project editing verifications share: failing with a
// message that says what is wrong; the bundled reference vehicles, loaded
// with the strict loaders and opened as projects; and requiring an edit to be
// accepted, or refused without a trace, and a session's project to pass its
// check.

namespace orvd::editing_verification {

[[noreturn]] inline void Fail(const std::string& detail) {
    throw std::runtime_error(detail);
}

inline void Require(bool condition, const std::string& detail) {
    if (!condition) {
        Fail(detail);
    }
}

inline const vehicle_project::FreeBodyInitialState* FindInitialPose(
    const vehicle_project::VehicleProject& project, const std::string& body_name) {
    const auto& bodies = project.initial_state.free_bodies;
    const auto found =
        std::ranges::find(bodies, body_name, &vehicle_project::FreeBodyInitialState::body_name);
    return found == bodies.end() ? nullptr : &*found;
}

struct ReferenceVehicle {
    configuration::VehicleDefinition definition;
    configuration::ResolvedStartupState startup_state;
    configuration::VehicleContactRecord contact_record;
    vehicle_project::ProjectTrack track;
};

inline ReferenceVehicle LoadReferenceVehicle(const char* vehicle_path,
                                             const char* startup_state_path,
                                             const char* contact_record_path,
                                             const char* track_geometry_path,
                                             const char* cross_section_path) {
    configuration::VehicleDefinition definition =
        configuration::LoadVehicleDefinitionFromJsonFile(vehicle_path);
    const auto data_root =
        std::filesystem::path(contact_record_path).parent_path().parent_path().parent_path();
    auto contact_record = configuration::LoadVehicleContactRecordFromJsonFile(contact_record_path, data_root);
    return {std::move(definition),
            configuration::LoadResolvedStartupStateFromJsonFile(startup_state_path),
            std::move(contact_record),
            {configuration::LoadTrackGeometryRecordFromJsonFile(track_geometry_path),
             configuration::LoadTrackCrossSectionFromJsonFile(cross_section_path)}};
}

inline vehicle_project::VehicleProject PlacedProjectWithContact(const ReferenceVehicle& reference) {
    auto project = vehicle_project::MakeVehicleProject(
        reference.definition, orvd::testing::kSimulationSettingsExample, reference.contact_record);
    project.track = reference.track;
    vehicle_project::ImportInitialState(project, reference.startup_state);
    return project;
}

inline vehicle_project::VehicleProject PlacedProject(const ReferenceVehicle& reference) {
    auto project = PlacedProjectWithContact(reference);
    project.contact_record.reset();
    project.initial_state.contact_carriers.clear();
    return project;
}

inline vehicle_project_editing::MechanicalCheckReport RequireCheckPasses(
    vehicle_project_editing::VehicleProjectEditingSession& session, const std::string& what) {
    const vehicle_project_editing::MechanicalCheckReport report = session.CheckMechanics();
    Require(report.refusals.empty(),
            what + " did not pass the check: " +
                (report.refusals.empty() ? std::string() : report.refusals.front().reason));
    return report;
}

inline void RequireCheckRefusal(
    const vehicle_project_editing::MechanicalCheckReport& report,
    const std::string& reason_fragment,
    const std::optional<vehicle_project_editing::PropertySubject>& subject,
    const std::optional<std::string>& property = std::nullopt) {
    Require(report.refusals.size() == 1,
            "expected one check refusal containing '" + reason_fragment + "'");
    const auto& refusal = report.refusals.front();
    Require(refusal.reason.find(reason_fragment) != std::string::npos,
            "expected '" + reason_fragment + "' in the refusal: " + refusal.reason);
    Require(refusal.subject == subject && refusal.property_name == property,
            "incorrect location for " + refusal.reason);
}

// An accepted edit's result, or a failure saying what was refused and why.
template <typename Value>
Value RequireAccepted(
    const std::expected<Value, vehicle_project_editing::SubjectEditRefusal>& outcome,
    const std::string& what) {
    Require(outcome.has_value(),
            what + " was refused: " + (outcome.has_value() ? "" : outcome.error().reason));
    return *outcome;
}

// A refusal names `element` and `property_name` and leaves the project, its
// history and its revision as they were.
template <typename Value>
void RequireRefused(
    const std::expected<Value, vehicle_project_editing::SubjectEditRefusal>& outcome,
    const vehicle_project::ElementReference& element,
    const std::optional<std::string>& property_name,
    const vehicle_project_editing::VehicleProjectEditingSession& session,
    const vehicle_project::VehicleProject& before, std::uint64_t revision_before,
    bool could_undo_before, const std::string& what) {
    Require(!outcome.has_value(), what + " was accepted");
    const vehicle_project_editing::SubjectEditRefusal& refusal = outcome.error();
    Require(refusal.subject == vehicle_project_editing::PropertySubject{element} &&
                refusal.property_name == property_name && !refusal.reason.empty(),
            what + " was refused without naming its element and property and saying why");
    Require(vehicle_project_comparison::SameProject(before, session.project()) &&
                session.revision() == revision_before && session.can_undo() == could_undo_before &&
                !session.can_redo(),
            what + " changed the project, its history or its revision");
}

}  // namespace orvd::editing_verification
