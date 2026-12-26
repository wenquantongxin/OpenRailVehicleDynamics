#include "orvd/contact_rs/contact_rs_solver.h"

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <exception>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <contact_rs.h>

#include "orvd/wheel_rail_contact/contact_wrench.h"
#include "strict_json.h"

namespace orvd::contact_rs {
namespace {

using Eigen::Map;
using Eigen::Matrix3d;
using Eigen::Vector3d;
using wheel_rail_contact::ContactPatchLoad;
using wheel_rail_contact::kMaxContactPatches;
using wheel_rail_contact::PatchObservationColumn;
using wheel_rail_contact::ProfilePoints;
using wheel_rail_contact::WheelContactDetail;
using wheel_rail_contact::WheelContactLoad;
using wheel_rail_contact::WheelContactObservation;
using wheel_rail_contact::WheelContactTask;
using wheel_rail_contact::WheelRailContactInput;
using wheel_rail_contact::WheelRailContactSolver;
using wheel_rail_contact::WheelSide;

// The speed that a wheel's trial motions share between running and turning
// for its rolling radius. Creepages are ratios, and the friction coefficient
// of the model that the radius is found with is constant, so the radius does
// not depend on it.
constexpr double kTrialSpeedMetersPerSecond = 1.0;
// How closely the share of turning is found.
constexpr double kTurningShareResolution = 1.0e-9;

// What CONTACT-rs tells of a patch beyond its load: the grid it was solved on,
// its pressure and contact area, and the spin of the wheel on the rail.
constexpr PatchObservationColumn kPatchObservationColumns[]{
    {"grid_step_longitudinal_meters", "m"}, {"grid_step_lateral_meters", "m"},
    {"peak_normal_pressure_pascals", "Pa"}, {"pressure_region_count", "1"},
    {"contact_element_count", "1"},         {"slip_element_count", "1"},
    {"spin_creepage_per_meter", "1/m"}};

struct ModelDeleter {
    void operator()(contact_rs_model* model) const { contact_rs_model_destroy(model); }
};
struct NormalCacheDeleter {
    void operator()(contact_rs_normal_cache* cache) const {
        contact_rs_normal_cache_destroy(cache);
    }
};
struct DeviceDeleter {
    void operator()(contact_rs_device* device) const { contact_rs_device_destroy(device); }
};

[[noreturn]] void Fail(const char* reason) {
    throw std::runtime_error(std::string("CONTACT-rs: ") + reason);
}

// The authored points as CONTACT-rs reads them: pairs (y, z).
std::vector<double> Pairs(const ProfilePoints& profile) {
    const std::span<const double> lateral = profile.authored_lateral_meters();
    const std::span<const double> vertical = profile.authored_vertical_meters();
    std::vector<double> pairs;
    pairs.reserve(2 * lateral.size());
    for (std::size_t i = 0; i < lateral.size(); ++i) {
        pairs.push_back(lateral[i]);
        pairs.push_back(vertical[i]);
    }
    return pairs;
}

contact_rs_wheel ToWheel(WheelSide side, const WheelRailContactInput& input) {
    contact_rs_wheel wheel;
    wheel.side = side == WheelSide::kRight ? CONTACT_RS_RIGHT : CONTACT_RS_LEFT;
    Map<Vector3d>(wheel.rail_origin) = input.rail_frame.origin_track_meters;
    Map<Matrix3d>(wheel.rail_rotation) = input.rail_frame.rotation_track_from_profile;
    Map<Vector3d>(wheel.wheel_origin) = input.wheel.origin_track_meters;
    Map<Matrix3d>(wheel.wheel_rotation) = input.wheel.rotation_track_from_profile;
    Map<Vector3d>(wheel.wheel_velocity) = input.wheel.origin_velocity_track_meters_per_second;
    Map<Vector3d>(wheel.wheel_angular_velocity) =
        input.wheel.angular_velocity_track_radians_per_second;
    return wheel;
}

ContactPatchLoad ToLoad(const contact_rs_patch& patch) {
    const Map<const Matrix3d> rotation_track_from_contact(patch.rotation);
    ContactPatchLoad load;
    load.point_meters = Map<const Vector3d>(patch.point);
    load.rail_on_wheel.force_newtons = Map<const Vector3d>(patch.force);
    load.rail_on_wheel.moment_newton_meters = Map<const Vector3d>(patch.moment);
    const Vector3d force_in_contact =
        rotation_track_from_contact.transpose() * load.rail_on_wheel.force_newtons;
    load.normal_force_newtons = -force_in_contact.z();
    load.longitudinal_force_newtons = force_in_contact.x();
    load.lateral_force_newtons = force_in_contact.y();
    load.longitudinal_creepage = patch.creepage[0];
    load.lateral_creepage = patch.creepage[1];
    load.contact_frame_angle_radians = std::atan2(-rotation_track_from_contact(1, 2),
                                                  rotation_track_from_contact(2, 2));
    return load;
}

contact_rs_settings ToModelSettings(const ContactRsSettings& settings,
                                    const configuration::MechanicalContactSettings& contact) {
    return {
        .nominal_radius = contact.wheel.nominal_rolling_radius_meters,
        .youngs_modulus = contact.computation.material.youngs_modulus_pascals,
        .poisson_ratio = contact.computation.material.poisson_ratio,
        .friction_coefficient = contact.computation.friction.static_coefficient,
        .longitudinal_step = settings.longitudinal_step_meters,
        .lateral_step = settings.lateral_step_meters,
        .tolerance = settings.tolerance,
        .inner_iteration_limit = settings.inner_iteration_limit,
        .outer_iteration_limit = settings.outer_iteration_limit,
        .element_limit = settings.element_limit,
    };
}

class Record final : public ContactRsRecord {
  public:
    explicit Record(contact_rs_record* handle) : handle_(handle) {}

    // A record left open, as by a run that failed, is closed as it is.
    ~Record() override {
        if (handle_ != nullptr) {
            char reason[256];
            contact_rs_record_finish(handle_, reason, sizeof reason);
        }
    }

    void Start() override { records_calls_ = true; }

    void AppendInputs(std::uint64_t sample_index, std::size_t interface_ordinal,
                      const WheelContactDetail& detail) override {
        const auto& fields = static_cast<const ContactRsFields&>(detail);
        const contact_rs_wheel wheel = ToWheel(fields.side, fields.input);
        const std::string kind =
            "fields:" + std::to_string(sample_index) + ':' + std::to_string(interface_ordinal);
        Append(kind.c_str(), {&wheel, 1}, {}, nullptr);
    }

    void Finish() override {
        records_calls_ = false;
        char reason[256];
        if (contact_rs_record_finish(std::exchange(handle_, nullptr), reason, sizeof reason) !=
            0) {
            Fail(reason);
        }
    }

    [[nodiscard]] bool records_calls() const { return records_calls_; }

    // Appends the wheels with the work that the workspaces and the device have
    // counted since they were cleared: a call on the device, or on the host
    // where there is none. Without workspaces and device, the inputs only.
    void Append(const char* kind, std::span<const contact_rs_wheel> wheels,
                std::span<contact_rs_workspace* const> handles,
                const contact_rs_device* device) const {
        char reason[256];
        if (contact_rs_record_append(handle_, kind, wheels.data(), wheels.size(),
                                     handles.data(), handles.size(), device, reason,
                                     sizeof reason) != 0) {
            Fail(reason);
        }
    }

  private:
    contact_rs_record* handle_;
    std::atomic<bool> records_calls_{false};
};

struct ContactRsWorkspace final : WheelRailContactSolver::Workspace {
    ~ContactRsWorkspace() override {
        for (contact_rs_workspace* handle : handles) {
            contact_rs_workspace_destroy(handle);
        }
    }

    // Whether the calls in it are for finite differences.
    bool for_finite_differences{false};
    // The device that solves the wheels of a call together. Null where they
    // are solved on the host.
    std::unique_ptr<contact_rs_device, DeviceDeleter> device;
    // CONTACT-rs's workspaces, made as calls need them: one on the host, and
    // on the device one for each wheel of a call.
    std::vector<contact_rs_workspace*> handles;
    // The wheels of one call, their patches kMaxContactPatches apart, and how
    // many each has. The observations lie beside the patches of a call that
    // observes.
    std::vector<contact_rs_wheel> wheels;
    std::vector<contact_rs_patch> patches;
    std::vector<contact_rs_observation> observations;
    std::vector<std::size_t> patch_counts;
    // For each wheel of a call that observes: whether its fields are kept, and
    // the fields. A failure to keep one waits here until CONTACT-rs has returned.
    std::vector<unsigned char> fields_wanted;
    std::vector<std::shared_ptr<ContactRsFields>> fields;
    std::exception_ptr field_failure;
};

// Keeps the field of a patch as CONTACT-rs gives it, with the fields of its
// wheel. Nothing may unwind through CONTACT-rs.
void KeepField(void* workspace, const contact_rs_field* given) noexcept {
    auto& own = *static_cast<ContactRsWorkspace*>(workspace);
    if (own.field_failure) {
        return;
    }
    try {
        ContactRsPatchField& field = own.fields[given->wheel]->patches.emplace_back();
        field.longitudinal_count = given->counts[0];
        field.lateral_count = given->counts[1];
        field.first_longitudinal_meters = given->first[0];
        field.first_lateral_meters = given->first[1];
        const std::size_t count = given->counts[0] * given->counts[1];
        field.normal_pressure_pascals.assign(given->pressure, given->pressure + count);
        field.longitudinal_traction_pascals.assign(given->traction_x, given->traction_x + count);
        field.lateral_traction_pascals.assign(given->traction_y, given->traction_y + count);
        field.state.assign(given->state, given->state + count);
    } catch (...) {
        own.field_failure = std::current_exception();
    }
}

using Model = std::unique_ptr<contact_rs_model, ModelDeleter>;

class ContactRsSolver final : public WheelRailContactSolver {
  public:
    ContactRsSolver(Model model, Model static_friction_model,
                    const ContactRsSettings& settings, double nominal_rolling_radius_meters,
                    std::shared_ptr<Record> record)
        : model_(std::move(model)),
          static_friction_model_(std::move(static_friction_model)),
          record_(std::move(record)),
          normal_cache_(contact_rs_normal_cache_create(settings.normal_solution_capacity)),
          grid_capacity_(settings.grid_capacity),
          solves_loads_on_cuda_(settings.solves_loads_on_cuda),
          nominal_rolling_radius_meters_(nominal_rolling_radius_meters) {}

    [[nodiscard]] bool TakesAllWheelsAtOnce() const override { return solves_loads_on_cuda_; }

    [[nodiscard]] std::unique_ptr<Workspace> CreateWorkspace() const override {
        auto workspace = std::make_unique<ContactRsWorkspace>();
        if (solves_loads_on_cuda_) {
            char reason[256];
            workspace->device.reset(contact_rs_device_create(reason, sizeof reason));
            if (workspace->device == nullptr) {
                Fail(reason);
            }
        }
        return workspace;
    }

    // With the device for the loads, the host solves for finite differences,
    // wheel by wheel as a solver without the device does.
    [[nodiscard]] bool UsesDistinctFiniteDifferenceMethod() const override {
        return solves_loads_on_cuda_;
    }

    [[nodiscard]] std::unique_ptr<Workspace> CreateFiniteDifferenceWorkspace() const override {
        auto workspace = std::make_unique<ContactRsWorkspace>();
        workspace->for_finite_differences = true;
        return workspace;
    }

    [[nodiscard]] bool TakesAllWheelsAtOnceForFiniteDifferences() const override {
        return false;
    }

    void Evaluate(std::span<const WheelContactTask> wheels,
                  Workspace& workspace) const override {
        Solve(wheels, static_cast<ContactRsWorkspace&>(workspace), false);
    }

    [[nodiscard]] std::span<const PatchObservationColumn> PatchObservationColumns()
        const override {
        return kPatchObservationColumns;
    }

    void EvaluateAndObserve(std::span<const WheelContactTask> wheels,
                            std::span<WheelContactObservation* const> observations,
                            Workspace& workspace) const override {
        auto& own = static_cast<ContactRsWorkspace&>(workspace);
        own.fields_wanted.clear();
        own.fields.clear();
        for (std::size_t i = 0; i < wheels.size(); ++i) {
            const bool wanted = observations[i]->detail_wanted;
            own.fields_wanted.push_back(wanted);
            own.fields.push_back(wanted ? std::make_shared<ContactRsFields>() : nullptr);
            if (wanted) {
                own.fields[i]->side = wheels[i].side;
                own.fields[i]->input = *wheels[i].input;
            }
        }
        Solve(wheels, own, true);
        for (std::size_t i = 0; i < wheels.size(); ++i) {
            std::vector<double>& values = observations[i]->patch_values;
            for (std::size_t slot = 0; slot < own.patch_counts[i]; ++slot) {
                const contact_rs_patch& patch = own.patches[i * kMaxContactPatches + slot];
                const contact_rs_observation& seen =
                    own.observations[i * kMaxContactPatches + slot];
                values.insert(values.end(),
                              {patch.step[0], patch.step[1], seen.peak_pressure,
                               static_cast<double>(seen.pressure_regions),
                               static_cast<double>(seen.contact_elements),
                               static_cast<double>(seen.slip_elements), patch.creepage[2]});
                if (own.fields[i]) {
                    // The patch tells where the grid of its field lies.
                    ContactRsPatchField& field = own.fields[i]->patches[slot];
                    field.rotation_track_from_contact = Map<const Matrix3d>(patch.rotation);
                    field.longitudinal_step_meters = patch.step[0];
                    field.lateral_step_meters = patch.step[1];
                }
            }
            observations[i]->detail = std::move(own.fields[i]);
        }
    }

    [[nodiscard]] double CalcEffectiveRollingRadius(WheelSide side,
                                                    const WheelRailContactInput& input,
                                                    Workspace& workspace) const override {
        auto& own = static_cast<ContactRsWorkspace&>(workspace);
        const contact_rs_model& model =
            static_friction_model_ != nullptr ? *static_friction_model_ : *model_;
        const Vector3d axle = input.wheel.rotation_track_from_profile.col(1);
        const Vector3d forward = input.rail_frame.rotation_track_from_profile.col(0);
        contact_rs_wheel wheel = ToWheel(side, input);
        // The wheel runs along the rail and turns about its axle, sharing one
        // speed between the two: only running at a share of 0, only turning at
        // 1, and rolling at the nominal radius at one half. The rail turns the
        // wheel backwards about its axle where it turns less than it rolls,
        // and forwards where it turns more.
        const auto axle_moment = [&](double turning_share) {
            Map<Vector3d>(wheel.wheel_velocity) =
                (1.0 - turning_share) * kTrialSpeedMetersPerSecond * forward;
            Map<Vector3d>(wheel.wheel_angular_velocity) =
                -turning_share * kTrialSpeedMetersPerSecond / nominal_rolling_radius_meters_ *
                axle;
            own.wheels.assign(1, wheel);
            SolveWheels(model, own, false, false);
            double moment = 0.0;
            for (std::size_t slot = 0; slot < own.patch_counts[0]; ++slot) {
                const ContactPatchLoad load = ToLoad(own.patches[slot]);
                moment += axle.dot(wheel_rail_contact::TransportWrench(
                                       load.rail_on_wheel, load.point_meters,
                                       input.wheel.origin_track_meters)
                                       .moment_newton_meters);
            }
            return moment;
        };
        double low = 0.0;
        double high = 1.0;
        double weight_low = axle_moment(low);
        if (own.patch_counts[0] == 0) {
            return nominal_rolling_radius_meters_;
        }
        double weight_high = axle_moment(high);
        if (!(weight_low < 0.0 && weight_high > 0.0)) {
            Fail("the rail's moment about the axle does not change sign between a wheel that "
                 "only runs and one that only turns");
        }
        // Regula falsi with the Illinois modification: when one end is kept
        // twice, its moment is halved, for choosing the next share only.
        int last_replaced = 0;  // -1 for the low end, +1 for the high end
        while (high - low > kTurningShareResolution) {
            double next = (low * weight_high - high * weight_low) / (weight_high - weight_low);
            if (!(next > low && next < high)) next = low + 0.5 * (high - low);
            const double at_next = axle_moment(next);
            if (at_next < 0.0) {
                low = next;
                weight_low = at_next;
                if (last_replaced == -1) weight_high *= 0.5;
                last_replaced = -1;
            } else {
                high = next;
                weight_high = at_next;
                if (last_replaced == 1) weight_low *= 0.5;
                last_replaced = 1;
            }
        }
        const double turning_share = low + 0.5 * (high - low);
        return nominal_rolling_radius_meters_ * (1.0 - turning_share) / turning_share;
    }

  private:
    // Solves the wheels and gives each its load.
    void Solve(std::span<const WheelContactTask> wheels, ContactRsWorkspace& own,
               bool observe) const {
        own.wheels.clear();
        for (const WheelContactTask& wheel : wheels) {
            own.wheels.push_back(ToWheel(wheel.side, *wheel.input));
        }
        SolveWheels(*model_, own, observe, record_ != nullptr && record_->records_calls());
        for (std::size_t i = 0; i < wheels.size(); ++i) {
            WheelContactLoad& load = *wheels[i].load;
            load.patch_count = own.patch_counts[i];
            for (std::size_t slot = 0; slot < load.patch_count; ++slot) {
                load.patches[slot] = ToLoad(own.patches[i * kMaxContactPatches + slot]);
            }
        }
    }

    // Solves the wheels of the workspace with the model: together on its
    // device, each in a workspace of CONTACT-rs of its own, or one after
    // another on the host. Asked to observe, it observes their patches and
    // keeps the fields of the wheels the workspace names. A recorded call goes
    // into the record with the work it took.
    void SolveWheels(const contact_rs_model& model, ContactRsWorkspace& workspace, bool observe,
                     bool recorded) const {
        const std::size_t count = workspace.wheels.size();
        contact_rs_device* const device = workspace.device.get();
        const std::size_t handle_count = device != nullptr ? count : 1;
        workspace.handles.reserve(handle_count);
        while (workspace.handles.size() < handle_count) {
            workspace.handles.push_back(
                contact_rs_workspace_create_sharing(grid_capacity_, normal_cache_.get()));
        }
        workspace.patches.resize(count * kMaxContactPatches);
        workspace.patch_counts.resize(count);
        char reason[256];
        if (observe) {
            workspace.observations.resize(count * kMaxContactPatches);
        }
        const std::span<contact_rs_workspace* const> handles(workspace.handles.data(),
                                                             handle_count);
        if (recorded) {
            contact_rs_work_clear(handles.data(), handles.size(), device);
        }
        std::int32_t failed;
        if (device != nullptr) {
            failed = observe
                         ? contact_rs_solve_observed_on_device(
                               &model, device, workspace.handles.data(),
                               workspace.wheels.data(), count, workspace.patches.data(),
                               workspace.observations.data(), kMaxContactPatches,
                               workspace.patch_counts.data(), workspace.fields_wanted.data(),
                               KeepField, &workspace, reason, sizeof reason)
                         : contact_rs_solve_on_device(
                               &model, device, workspace.handles.data(),
                               workspace.wheels.data(), count, workspace.patches.data(),
                               kMaxContactPatches, workspace.patch_counts.data(), reason,
                               sizeof reason);
        } else {
            contact_rs_workspace* const handle = workspace.handles.front();
            failed = observe
                         ? contact_rs_solve_observed(
                               &model, handle, workspace.wheels.data(), count,
                               workspace.patches.data(), workspace.observations.data(),
                               kMaxContactPatches, workspace.patch_counts.data(),
                               workspace.fields_wanted.data(), KeepField, &workspace, reason,
                               sizeof reason)
                         : contact_rs_solve(&model, handle, workspace.wheels.data(), count,
                                            workspace.patches.data(), kMaxContactPatches,
                                            workspace.patch_counts.data(), reason, sizeof reason);
        }
        if (const auto failure = std::exchange(workspace.field_failure, nullptr)) {
            std::rethrow_exception(failure);
        }
        if (failed != 0) {
            Fail(reason);
        }
        if (recorded) {
            record_->Append(workspace.for_finite_differences ? "differences" : "loads",
                            workspace.wheels, handles, device);
        }
    }

    Model model_;
    // Under a friction law that falls with the sliding speed, the model with the
    // static coefficient alone, which the rolling radius is found with. Null
    // where the friction is constant: model_ is then that model.
    Model static_friction_model_;
    // Where the solve calls go while it records them. Null without a record.
    std::shared_ptr<Record> record_;
    // The normal solutions that the workspaces of this solver share.
    std::unique_ptr<contact_rs_normal_cache, NormalCacheDeleter> normal_cache_;
    std::size_t grid_capacity_;
    bool solves_loads_on_cuda_;
    double nominal_rolling_radius_meters_;
};

}  // namespace

ContactRsSettings ReadContactRsSettings(const std::filesystem::path& path) {
    namespace json = configuration::strict_json;
    const auto settings = json::ParseStrictJson(json::ReadWholeFile(path, "CONTACT-rs settings"));
    constexpr std::array<std::string_view, 11> names{
        "longitudinal_step_meters", "lateral_step_meters",      "tolerance",
        "inner_iteration_limit",    "outer_iteration_limit",    "element_limit",
        "grid_capacity",            "normal_solution_capacity", "solves_loads_on_cuda",
        "friction_law",             "recorded_calls"};
    // The first eight are required.
    json::RequireObjectKeys(settings, "$", names, std::span(names).first(8));
    const auto number = [&](const char* name) {
        return json::RequireFiniteNumber(settings.at(name), std::string("$.") + name);
    };
    const auto count = [&](const char* name) {
        return json::RequireIndex(settings.at(name), std::string("$.") + name);
    };
    auto friction_law = ContactRsFrictionLaw::kConstant;
    if (settings.contains("friction_law")) {
        const std::string law = json::RequireString(settings.at("friction_law"), "$.friction_law");
        if (law == "patch_exponential") {
            friction_law = ContactRsFrictionLaw::kPatchExponential;
        } else if (law != "constant") {
            json::ThrowExpected("$.friction_law", "'constant' or 'patch_exponential'");
        }
    }
    auto recorded_calls = ContactRsRecordedCalls::kNone;
    if (settings.contains("recorded_calls")) {
        const std::string calls =
            json::RequireString(settings.at("recorded_calls"), "$.recorded_calls");
        if (calls == "advance") {
            recorded_calls = ContactRsRecordedCalls::kAdvance;
        } else if (calls == "field_samples") {
            recorded_calls = ContactRsRecordedCalls::kFieldSamples;
        } else if (calls != "none") {
            json::ThrowExpected("$.recorded_calls", "'none', 'advance' or 'field_samples'");
        }
    }
    return {.longitudinal_step_meters = number("longitudinal_step_meters"),
            .lateral_step_meters = number("lateral_step_meters"),
            .tolerance = number("tolerance"),
            .inner_iteration_limit = count("inner_iteration_limit"),
            .outer_iteration_limit = count("outer_iteration_limit"),
            .element_limit = count("element_limit"),
            .grid_capacity = count("grid_capacity"),
            .normal_solution_capacity = count("normal_solution_capacity"),
            .solves_loads_on_cuda =
                settings.contains("solves_loads_on_cuda") &&
                json::RequireBool(settings.at("solves_loads_on_cuda"), "$.solves_loads_on_cuda"),
            .friction_law = friction_law,
            .recorded_calls = recorded_calls};
}

std::shared_ptr<ContactRsRecord> MakeContactRsRecord(
    const std::filesystem::path& file, const ContactRsSettings& settings,
    const configuration::MechanicalContactSettings& contact,
    const configuration::TrackCrossSection& cross_section) {
    const contact_rs_settings model_settings = ToModelSettings(settings, contact);
    const std::vector<double> rail = Pairs(cross_section.rail_profile);
    const std::vector<double> wheel = Pairs(contact.wheel.profile);
    // A limiting fraction of 1 states constant friction.
    const bool falls = settings.friction_law == ContactRsFrictionLaw::kPatchExponential;
    const auto& friction = contact.computation.friction;
    char reason[256];
    contact_rs_record* const handle = contact_rs_record_create(
        file.string().c_str(), &model_settings, falls ? friction.limiting_fraction : 1.0,
        falls ? friction.decay_per_meter_per_second : 0.0, rail.data(), rail.size() / 2,
        wheel.data(), wheel.size() / 2, settings.grid_capacity, settings.normal_solution_capacity,
        settings.solves_loads_on_cuda ? 1 : 0, reason, sizeof reason);
    if (handle == nullptr) {
        Fail(reason);
    }
    return std::make_shared<Record>(handle);
}

std::shared_ptr<const WheelRailContactSolver> MakeContactRsSolver(
    const ContactRsSettings& settings, const configuration::MechanicalContactSettings& contact,
    const configuration::TrackCrossSection& cross_section,
    std::shared_ptr<ContactRsRecord> record) {
    const contact_rs_settings model_settings = ToModelSettings(settings, contact);
    const std::vector<double> rail = Pairs(cross_section.rail_profile);
    const std::vector<double> wheel = Pairs(contact.wheel.profile);
    char reason[256];
    Model model(contact_rs_model_create(&model_settings, rail.data(), rail.size() / 2,
                                        wheel.data(), wheel.size() / 2, reason, sizeof reason));
    if (model == nullptr) {
        Fail(reason);
    }
    Model static_friction_model;
    if (settings.friction_law == ContactRsFrictionLaw::kPatchExponential) {
        // The run has the law. The model made first keeps the static
        // coefficient, for the rolling radius.
        static_friction_model = std::move(model);
        const auto& friction = contact.computation.friction;
        model.reset(contact_rs_model_create_with_exponential_patch_friction(
            &model_settings, friction.limiting_fraction, friction.decay_per_meter_per_second,
            rail.data(), rail.size() / 2, wheel.data(), wheel.size() / 2, reason, sizeof reason));
        if (model == nullptr) {
            Fail(reason);
        }
    }
    return std::make_shared<const ContactRsSolver>(
        std::move(model), std::move(static_friction_model), settings,
        contact.wheel.nominal_rolling_radius_meters,
        std::static_pointer_cast<Record>(std::move(record)));
}

}  // namespace orvd::contact_rs
