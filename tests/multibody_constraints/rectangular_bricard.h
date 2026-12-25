#pragma once

#include <array>
#include <string>

#include "orvd/multibody_constraints/frame_pair_constraint.h"
#include "orvd/multibody_model/multibody_model.h"

namespace orvd::multibody_constraints::tests {

// IFToMM Rectangular Bricard. P5 to P0 is fixed. Put each moving body's origin at
// the lower-numbered pin so that all six cuts report the same physical accelerations.
struct RectangularBricard {
    multibody_model::MultibodyModel model;
    std::array<multibody_model::JointHandle, 6> pins;
    FramePairConstraint closure;

    explicit RectangularBricard(std::size_t cut) {
        using Eigen::Matrix3d;
        using Eigen::Vector3d;
        using multibody_model::WorldFrameOwner;
        const std::array<Vector3d, 6> points{{{0, 0, 0}, {1, 0, 0}, {1, -1, 0},
                                              {1, -1, 1}, {0, -1, 1}, {0, 0, 1}}};
        std::array<multibody_model::RigidBodyHandle, 5> rods;
        for (std::size_t i = 0; i < rods.size(); ++i) {
            // Unit mass, length one, square section of side 0.1 m. Inertia about the pin.
            const Vector3d side = points[i + 1] - points[i];
            Vector3d inertia = Vector3d::Constant(1.01 / 12.0 + 0.25);
            inertia[static_cast<int>(i % 3)] = 0.01 / 6.0;
            rods[i] = model.AddRigidBody("rod" + std::to_string(i),
                                         {1.0, 0.5 * side, inertia, Vector3d::Zero()});
        }
        for (std::size_t i = 0; i < points.size(); ++i) {
            const int axis = static_cast<int>((i + 1) % 3);
            Matrix3d axes;
            axes << Vector3d::Unit((axis + 1) % 3), Vector3d::Unit((axis + 2) % 3),
                Vector3d::Unit(axis);
            const std::string pin = "P" + std::to_string(i);
            const auto on = [&](std::size_t rod, const std::string& name) {
                if (rod == rods.size())
                    return model.AddFixedFrame(name, WorldFrameOwner{}, {axes, points[i]});
                return model.AddFixedFrame(name, rods[rod], {axes, points[i] - points[rod]});
            };
            const auto first = on(i == 0 ? rods.size() : i - 1, pin + "_first");
            const auto second = on(i, pin + "_second");
            if (i == cut)
                closure = {pin, first, second, {true, true, true}, HeldRotation::kZAxesParallel,
                           true};
            else
                pins[i] = model.AddRevoluteJoint(pin, first, second, Vector3d::UnitZ(), 0.0);
        }
        model.SetGravityVector({0.0, -9.81, 0.0});
        model.Finalize();
    }
};

}  // namespace orvd::multibody_constraints::tests
