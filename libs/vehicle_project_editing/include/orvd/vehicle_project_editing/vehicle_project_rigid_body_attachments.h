#pragma once

#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"
#include "orvd/vehicle_project_editing/vehicle_project_titles_in_english_and_chinese.h"

// How a project's rigid bodies are attached, and how a change of attachment
// is stated.
//
// A group of bodies connected by joints must be loop-free and reach the world
// exactly once, through either a free body or a joint to a world frame. Each
// body hangs on the joint on its path to that anchor, whichever end it names.
// Groups with no connection are unattached. Loops and multiple anchors conflict.
//
// A free body can take a joint. A body hanging on a joint can become free, or
// take another joint in place of the one it hangs on. An unattached body can
// become free, or take a joint. Nothing of a conflicting body changes here:
// removing one of the joints concerned, an ordinary removal, repairs it. A
// joint is created only as a body's attachment, its end on the body being its
// child_frame_name and its other end its parent_frame_name; each change is one
// edit of the session (VehicleProjectEditingSession::SetRigidBodyAttachment
// and AddRigidBody).

namespace orvd::vehicle_project_editing {

inline const Title kWorldOriginTitle{"World origin", "世界原点"};

inline bool IsWorldOrigin(const vehicle_project::ElementReference& frame) {
    return frame.kind == vehicle_project::ElementKind::kFixedFrame &&
           configuration::IsWorldFrameName(frame.name);
}

// Names are relative to the declaring model. Only force endpoints may name descendants.
[[nodiscard]] std::vector<vehicle_project::ElementReference> FrameCandidates(
    const vehicle_project::VehicleProject& project, const std::string& owner,
    configuration::FrameUse use);

enum class RigidBodyAttachmentState {
    kFree,
    kHangsOnJoint,
    kUnattached,
    kConflicting,
};

struct RigidBodyAttachment {
    RigidBodyAttachmentState state{RigidBodyAttachmentState::kUnattached};
    // One short line saying how the body is held; it names no element.
    Title summary{};
    // One line more: what is the matter, or why something cannot be changed.
    std::optional<Title> note{};
    // The joint the body hangs on, and the frame it is held at, at that
    // joint's other end, including the built-in world origin.
    std::optional<vehicle_project::ElementReference> joint{};
    std::optional<vehicle_project::ElementReference> held_at{};
    bool can_become_free{false};
    bool can_take_joint{false};
    // What a new joint's end on the body may name: the body, then its fixed
    // frames.
    std::vector<vehicle_project::ElementReference> frames_on_body{};
    // World frames, then every frame on a body this body
    // does not reach through joints once the joint it hangs on is taken away,
    // body by body in declaration order, each body before its fixed frames.
    std::vector<vehicle_project::ElementReference> frames_it_can_be_held_at{};
};

// The attachment of the rigid body named `body_name`.
//
// Throws std::invalid_argument, naming the body, when the project has no
// rigid body of that name.
[[nodiscard]] RigidBodyAttachment ReadRigidBodyAttachment(
    const vehicle_project::VehicleProject& project, const std::string& body_name);

// What every rigid body's attachment is stated with: its title, the title of
// moving freely, the titles the joint a body hangs on and the frame it is held
// at are shown under, the joint kinds it can take, the joint properties naming
// the end on the body and the other end, and the body's properties only a free
// body has: its initial pose, linear velocity and angular velocity.
struct RigidBodyAttachmentDescription {
    Title title;
    Title free_title;
    Title joint_title;
    Title held_at_title;
    std::span<const vehicle_project::ElementKind> joint_kinds;
    std::string_view body_end_property;
    std::string_view other_end_property;
    std::span<const std::string_view> free_only_properties;
};

[[nodiscard]] RigidBodyAttachmentDescription DescribeRigidBodyAttachment();

// How a rigid body is to be attached: free in the world, or by a new joint of
// a joint kind, with its name and properties.
struct FreeInWorldAttachment {};

struct JointAttachment {
    vehicle_project::ElementKind kind{vehicle_project::ElementKind::kRevoluteJoint};
    std::string name;
    PropertyValuesByName properties{};
};

using RigidBodyAttachmentChoice = std::variant<FreeInWorldAttachment, JointAttachment>;

}  // namespace orvd::vehicle_project_editing
