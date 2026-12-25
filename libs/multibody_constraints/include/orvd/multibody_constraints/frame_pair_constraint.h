#pragma once

#include <array>
#include <string>

#include "orvd/multibody_model/multibody_model_handles.h"

namespace orvd::multibody_constraints {

// What is held of the rotation of the second frame against the first.
enum class HeldRotation {
    kNothing,
    // One equation. The frames still turn about the first x axis and about the second y axis, like
    // the two forks of a universal joint.
    kFirstXPerpendicularToSecondY,
    // Two equations. The frames still turn about their z axes, which stay parallel and may point
    // the same way or opposite ways.
    kZAxesParallel,
    // Three equations. The axes of the two frames stay parallel one by one and point the same way.
    kEverything,
};

// Holds two frames together in chosen directions, and so closes a chain of bodies that the joints
// of the model leave open. The frames belong to two bodies, or one of them to the world.
//
// A ball joint holds the origins along all three axes and no rotation. A revolute joint about z
// also holds the z axes parallel. Where the joints of the model already keep all bodies in one
// plane, a pin holds the origins along the two axes in that plane and nothing else.
struct FramePairConstraint {
    std::string name;
    multibody_model::FrameHandle first_frame;
    multibody_model::FrameHandle second_frame;
    // The axes x, y and z of the first frame along which the two origins stay together.
    std::array<bool, 3> origins_held_along{};
    HeldRotation held_rotation{HeldRotation::kNothing};
    bool may_be_redundant{};
};

}  // namespace orvd::multibody_constraints
