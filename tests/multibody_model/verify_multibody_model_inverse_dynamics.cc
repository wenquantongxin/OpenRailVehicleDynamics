#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <span>
#include <string>

#include <Eigen/Dense>

#include "orvd/multibody_model/multibody_model.h"

namespace {

using orvd::multibody_model::MultibodyModel;
using orvd::multibody_model::AppliedBodyWrench;
using orvd::multibody_model::AppliedPrismaticJointForce;
using orvd::multibody_model::AppliedRevoluteJointTorque;
using orvd::multibody_model::JointReaction;
using orvd::multibody_runtime::FixedFramePoseParameters;
using orvd::multibody_runtime::RigidBodyInertiaParameters;

int failure_count = 0;

void Expect(bool condition, const char* description) {
    if (!condition) {
        std::printf("FAIL %s\n", description);
        ++failure_count;
    }
}

void ExpectNear(double actual, double expected, const char* description) {
    const double tolerance = 512.0 * std::numeric_limits<double>::epsilon() *
                             std::max(1.0, std::abs(expected));
    Expect(std::abs(actual - expected) <= tolerance, description);
}

RigidBodyInertiaParameters MakeInertia(double mass, double com_x,
                                       double central_unit_izz) {
    RigidBodyInertiaParameters inertia;
    inertia.mass_kilograms = mass;
    inertia.center_of_mass_in_body_frame = Eigen::Vector3d(com_x, 0.0, 0.0);
    inertia.unit_inertia_moments =
        Eigen::Vector3d(central_unit_izz + com_x * com_x,
                        central_unit_izz + com_x * com_x,
                        central_unit_izz + com_x * com_x);
    inertia.unit_inertia_products.setZero();
    return inertia;
}

void CheckSingleRevoluteDynamics() {
    constexpr double mass = 2.0;
    constexpr double com_x = 0.4;
    constexpr double central_unit_izz = 0.2;
    constexpr double damping = 0.7;
    constexpr double velocity = 1.5;
    constexpr double acceleration = 2.3;

    MultibodyModel model;
    const auto body =
        model.AddRigidBody("pendulum", MakeInertia(mass, com_x,
                                                   central_unit_izz));
    model.AddRevoluteJoint("hinge", model.world_frame(),
                           model.body_frame(body), Eigen::Vector3d::UnitZ(),
                           damping);
    model.SetGravityVector(Eigen::Vector3d(0.0, -9.81, 0.0));
    model.Finalize();
    auto context = model.CreateDefaultContext();
    model.SetGeneralizedPositions(context.get(), Eigen::VectorXd::Zero(1));
    Eigen::VectorXd velocities(1);
    velocities << velocity;
    model.SetGeneralizedVelocities(context.get(), velocities);

    Eigen::VectorXd bias(1), gravity(1), damping_force(1), required(1);
    const double* const required_storage = required.data();
    Eigen::VectorXd vdot(1);
    vdot << acceleration;
    model.CalcVelocityBiasGeneralizedForces(*context, bias);
    model.CalcGravityAppliedGeneralizedForces(*context, gravity);
    model.CalcJointDampingAppliedGeneralizedForces(*context, damping_force);
    model.CalcRequiredGeneralizedForces(*context, vdot, required);

    const double inertia_about_axis =
        mass * (central_unit_izz + com_x * com_x);
    const double expected_gravity = -mass * 9.81 * com_x;
    const double expected_damping = -damping * velocity;
    const double expected_required = inertia_about_axis * acceleration -
                                     expected_gravity - expected_damping;
    ExpectNear(bias[0], 0.0, "single-axis velocity bias is zero");
    ExpectNear(gravity[0], expected_gravity,
               "gravity has the applied-force sign");
    ExpectNear(damping_force[0], expected_damping,
               "joint damping opposes velocity");
    ExpectNear(required[0], expected_required,
               "inverse dynamics follows the documented force balance");
    Expect(required.data() == required_storage,
           "inverse dynamics retains caller-owned output storage");

    Eigen::MatrixXd mass_matrix(1, 1);
    model.CalcGeneralizedMassMatrix(*context, mass_matrix);
    ExpectNear(required[0], mass_matrix(0, 0) * acceleration + bias[0] -
                                gravity[0] - damping_force[0],
               "the four public dynamics quantities close their balance");
}

// A free base carries an arm on a hinge, the arm a slider whose joint is
// declared from the slider's side, and the slider a ball-jointed tip. Gravity,
// hinge damping and motion are present and must not enter the result.
void CheckBodyWrenchGeneralizedForces() {
    MultibodyModel model;
    const auto base = model.AddRigidBody("base", MakeInertia(3.0, 0.1, 0.4));
    const auto arm = model.AddRigidBody("arm", MakeInertia(2.0, 0.3, 0.3));
    const auto slider = model.AddRigidBody("slider", MakeInertia(1.0, 0.0, 0.2));
    const auto tip = model.AddRigidBody("tip", MakeInertia(0.5, -0.2, 0.1));
    FixedFramePoseParameters mount;
    mount.p_PoFo_P = Eigen::Vector3d(0.7, -0.2, 0.1);
    mount.R_PF = Eigen::AngleAxisd(0.6, Eigen::Vector3d(1.0, 2.0, -1.0).normalized())
                     .toRotationMatrix();
    const auto hinge_mount = model.AddFixedFrame("hinge_mount", base, mount);
    const auto slide_mount = model.AddFixedFrame("slide_mount", arm, mount);
    const auto tip_mount = model.AddFixedFrame("tip_mount", slider, mount);
    model.DeclareFreeBody(base);
    model.AddRevoluteJoint("hinge", hinge_mount, model.body_frame(arm),
                           Eigen::Vector3d::UnitY(), 0.8);
    model.AddPrismaticJoint("slide", model.body_frame(slider), slide_mount,
                            Eigen::Vector3d::UnitX(), 0.0);
    model.AddBallRpyJoint("ball", tip_mount, model.body_frame(tip),
                          Eigen::Vector3d(0.2, -0.4, 0.9));
    model.SetGravityVector(Eigen::Vector3d(0.0, 0.0, 9.81));
    model.Finalize();

    auto context = model.CreateDefaultContext();
    const int nv = model.num_generalized_velocities();
    Eigen::VectorXd positions(model.num_generalized_positions());
    const auto base_positions = model.GetFreeBodyPositionRange(base);
    const Eigen::Quaterniond attitude(
        Eigen::AngleAxisd(0.5, Eigen::Vector3d(0.3, -0.6, 0.7).normalized()));
    positions.setConstant(0.35);
    positions.segment<4>(base_positions.start()) << attitude.w(), attitude.x(),
        attitude.y(), attitude.z();
    model.SetGeneralizedPositions(context.get(), positions);
    model.SetGeneralizedVelocities(context.get(), Eigen::VectorXd::LinSpaced(nv, -1.0, 2.0));

    const std::array first{
        AppliedBodyWrench{
            arm, {0.4, -0.3, 0.2}, model.body_frame(arm), {1.0, -2.0, 0.5}, {3.0, 1.0, -4.0}},
        AppliedBodyWrench{arm, {-0.1, 0.6, 0.0}, tip_mount, {0.0, 0.7, 0.0}, {-2.0, 5.0, 1.0}},
        AppliedBodyWrench{
            slider, {0.0, 0.2, -0.5}, model.world_frame(), {0.3, 0.0, 0.0}, {0.0, -1.0, 6.0}},
        AppliedBodyWrench{
            tip, {0.1, 0.1, 0.1}, model.body_frame(base), {-0.4, 0.9, 1.1}, {2.0, 2.0, -1.0}}};
    const std::array second{
        AppliedBodyWrench{base, {0.0, 0.0, 0.3}, hinge_mount, {0.2, 0.1, 0.0}, {7.0, 0.0, 2.0}}};

    const auto query = [&](std::span<const AppliedBodyWrench> wrenches) {
        Eigen::VectorXd result = Eigen::VectorXd::Constant(nv, 17.0);
        model.CalcBodyWrenchAppliedGeneralizedForces(*context, wrenches, result);
        return result;
    };
    const Eigen::VectorXd result = query(first);

    // Virtual power with the point Jacobians; and, for the base, the resultant
    // force and its moment about the base origin in world axes.
    Eigen::VectorXd projected = Eigen::VectorXd::Zero(nv);
    Eigen::Vector3d force_sum = Eigen::Vector3d::Zero();
    Eigen::Vector3d moment_sum = Eigen::Vector3d::Zero();
    const Eigen::Vector3d base_origin = model.CalcPoseInWorld(*context, base).translation();
    for (const AppliedBodyWrench& wrench : first) {
        const Eigen::Matrix3d axes =
            model.CalcPoseInWorld(*context, wrench.expressed_in_frame).rotation();
        const Eigen::Vector3d force = axes * wrench.force_newtons;
        const Eigen::Vector3d torque = axes * wrench.torque_about_point_newton_metres;
        Eigen::MatrixXd angular(3, nv), translational(3, nv);
        model.CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
            *context, wrench.body, wrench.point_position_in_body_frame_meters, &angular,
            &translational);
        projected += angular.transpose() * torque + translational.transpose() * force;
        const auto pose = model.CalcPoseInWorld(*context, wrench.body);
        const Eigen::Vector3d point =
            pose.translation() + pose.rotation() * wrench.point_position_in_body_frame_meters;
        force_sum += force;
        moment_sum += torque + (point - base_origin).cross(force);
    }
    const auto base_velocities = model.GetFreeBodyVelocityRange(base);
    for (int i = 0; i < nv; ++i)
        ExpectNear(result[i], projected[i], "body wrenches project with the point Jacobians");
    for (int i = 0; i < 3; ++i) {
        ExpectNear(result[base_velocities.start() + i], moment_sum[i],
                   "the base receives the moment of every wrench above it");
        ExpectNear(result[base_velocities.start() + 3 + i], force_sum[i],
                   "the base receives the resultant of every wrench above it");
    }

    Expect(query(second) != result && query({}).isZero(0.0) && query(first) == result,
           "each query stands alone: nothing is left of the previous wrenches");

    auto invalid = first;
    invalid[2].force_newtons.x() = std::numeric_limits<double>::quiet_NaN();
    Eigen::VectorXd output = Eigen::VectorXd::Constant(nv, 23.0);
    bool refused = false;
    try {
        model.CalcBodyWrenchAppliedGeneralizedForces(*context, invalid, output);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    Expect(refused && (output.array() == 23.0).all(),
           "a non-finite wrench is refused before writing");
}

void CheckRefusalsAndEmptyModel() {
    MultibodyModel model;
    model.Finalize();
    auto context = model.CreateDefaultContext();
    Eigen::VectorXd empty_output;
    const Eigen::VectorXd empty_input;
    model.CalcVelocityBiasGeneralizedForces(*context, empty_output);
    model.CalcGravityAppliedGeneralizedForces(*context, empty_output);
    model.CalcJointDampingAppliedGeneralizedForces(*context, empty_output);
    model.CalcRequiredGeneralizedForces(*context, empty_input, empty_output);
    Expect(empty_output.size() == 0,
           "a zero-velocity model has empty force vectors");

    MultibodyModel one;
    const auto body = one.AddRigidBody("body", MakeInertia(1.0, 0.1, 0.2));
    one.AddRevoluteJoint("joint", one.world_frame(), one.body_frame(body),
                         Eigen::Vector3d::UnitZ(), 0.0);
    one.Finalize();
    auto one_context = one.CreateDefaultContext();
    Eigen::VectorXd wrong = Eigen::VectorXd::Constant(2, 17.0);
    const Eigen::VectorXd before = wrong;
    bool refused = false;
    try {
        one.CalcVelocityBiasGeneralizedForces(*one_context, wrong);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    Expect(refused && wrong == before,
           "wrong output size is refused before writing");

    Eigen::VectorXd nonfinite(1), output = Eigen::VectorXd::Constant(1, 23.0);
    nonfinite << std::numeric_limits<double>::quiet_NaN();
    const Eigen::VectorXd output_before = output;
    refused = false;
    try {
        one.CalcRequiredGeneralizedForces(*one_context, nonfinite, output);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    Expect(refused && output == output_before,
           "non-finite acceleration is refused before writing");
}

void ExpectReaction(const JointReaction& reaction, const Eigen::Vector3d& force,
                    const Eigen::Vector3d& moment) {
    for (int i = 0; i < 3; ++i) {
        ExpectNear(reaction.force_in_world_newtons[i], force[i],
                   "joint force on declared child, in world axes (N)");
        ExpectNear(reaction.torque_in_world_newton_metres[i], moment[i],
                   "joint moment about declared child origin, in world axes (N m)");
    }
}

void CheckWeldReaction() {
    MultibodyModel model;
    const auto body = model.AddRigidBody("mass", MakeInertia(2.0, 0.0, 0.5));
    const auto joint = model.AddWeldJoint("support", model.world_frame(),
                                          model.body_frame(body));
    model.SetGravityVector({0.0, 0.0, -10.0});
    model.Finalize();
    auto context = model.CreateDefaultContext();
    auto workspace = model.CreateForwardDynamicsWorkspace();
    const std::array forces{AppliedBodyWrench{body, Eigen::Vector3d::UnitX(),
        model.world_frame(), Eigen::Vector3d::Zero(), {0.0, 3.0, 0.0}}};
    const auto reactions = model.CalcJointReactions(*context, forces, {}, {}, *workspace);
    Expect(reactions.size() == 1 && reactions.at(0).joint == joint,
           "a model without coordinates reports its weld reaction");
    ExpectReaction(reactions.at(0), {0.0, -3.0, 20.0}, {0.0, 0.0, -3.0});
}

void CheckRevoluteReaction() {
    MultibodyModel model;
    const auto body = model.AddRigidBody("rotor", MakeInertia(2.0, 0.0, 0.5));
    const auto bearing = model.AddRevoluteJoint(
        "bearing", model.world_frame(), model.body_frame(body), Eigen::Vector3d::UnitZ(), 0.5);
    model.SetGravityVector(Eigen::Vector3d::Zero());
    model.Finalize();
    auto context = model.CreateDefaultContext();
    auto workspace = model.CreateForwardDynamicsWorkspace();
    const std::array forces{AppliedBodyWrench{body, Eigen::Vector3d::UnitX(),
        model.world_frame(), Eigen::Vector3d::Zero(), {0.0, 3.0, 0.0}}};
    Eigen::VectorXd acceleration(1);
    model.CalcGeneralizedVelocityDerivatives(
        *context, forces, {}, {}, *workspace, acceleration);
    ExpectNear(acceleration[0], 3.0, "offset force gives +3 rad/s^2 at Izz = 1 kg m^2");
    const auto reactions = model.CalcJointReactions(*context, forces, {}, {}, *workspace);
    ExpectReaction(reactions.at(0), {0.0, -3.0, 0.0}, Eigen::Vector3d::Zero());
    // The joint transmits both the applied -2 N m and -1 N m of damping.
    model.SetGeneralizedVelocities(context.get(), Eigen::VectorXd::Constant(1, 2.0));
    const std::array torques{AppliedRevoluteJointTorque{bearing, -2.0}};
    const auto driven = model.CalcJointReactions(*context, forces, torques, {}, *workspace);
    ExpectReaction(driven.at(0), {0.0, -3.0, 0.0}, {0.0, 0.0, -3.0});
}

void CheckReversedPrismaticReaction() {
    MultibodyModel model;
    const auto slider = model.AddRigidBody("slider", MakeInertia(1.0, 0.0, 1.0));
    const auto base = model.AddRigidBody("base", MakeInertia(1.0, 0.0, 1.0));
    const auto slide = model.AddPrismaticJoint("slide", model.body_frame(slider),
        model.body_frame(base), Eigen::Vector3d::UnitX(), 0.0);
    const auto weld = model.AddWeldJoint("support", model.world_frame(), model.body_frame(base));
    model.SetGravityVector(Eigen::Vector3d::Zero());
    model.Finalize();
    auto context = model.CreateDefaultContext();
    model.SetGeneralizedPositions(context.get(), Eigen::VectorXd::Constant(1, 2.0));
    auto workspace = model.CreateForwardDynamicsWorkspace();
    const std::array forces{AppliedBodyWrench{slider, Eigen::Vector3d::Zero(),
        model.world_frame(), {0.0, 0.0, 1.0}, {0.0, 3.0, 0.0}}};
    const std::array efforts{AppliedPrismaticJointForce{slide, 4.0}};
    const auto reactions = model.CalcJointReactions(*context, forces, {}, efforts, *workspace);
    Expect(reactions.size() == 2 && reactions.at(0).joint == slide &&
           reactions.at(1).joint == weld, "reactions follow the declared joint order");
    // The slider lies 2 m to the left of the base. It passes +3 N in Y
    // and 1 - 2*3 N m about Z to the base at its origin.
    ExpectReaction(reactions.at(0), {4.0, 3.0, 0.0}, {0.0, 0.0, -5.0});
    ExpectReaction(reactions.at(1), {-4.0, -3.0, 0.0}, {0.0, 0.0, 5.0});
}

}  // namespace

int main() {
    CheckSingleRevoluteDynamics();
    CheckBodyWrenchGeneralizedForces();
    CheckRefusalsAndEmptyModel();
    CheckWeldReaction();
    CheckRevoluteReaction();
    CheckReversedPrismaticReaction();
    if (failure_count != 0) return 1;
    std::printf("PASS multibody inverse dynamics and force elements\n");
    return 0;
}
