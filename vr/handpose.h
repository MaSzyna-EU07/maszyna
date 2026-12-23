#pragma once

#include <glm/glm.hpp>

#include <array>
#include <cstddef>
#include <optional>
#include <span>

// the joints of a hand, in the order openxr gives them (XrHandJointEXT)
namespace hand_joint
{
constexpr std::size_t palm{0};
constexpr std::size_t wrist{1};
constexpr std::size_t thumb{2}; // four joints from the wrist to the tip
constexpr std::size_t indexFinger{6}; // five, as the fingers after it
constexpr std::size_t middleFinger{11};
constexpr std::size_t ringFinger{16};
constexpr std::size_t littleFinger{21};
constexpr std::size_t count{26};

// the first and the last joint of a finger, the thumb first
struct finger
{
    std::size_t first;
    std::size_t tip;
};
constexpr std::array<finger, 5> fingers{{{thumb, 5}, {indexFinger, 10}, {middleFinger, 15}, {ringFinger, 20}, {littleFinger, 25}}};
} // namespace hand_joint

using hand_joints = std::array<glm::vec3, hand_joint::count>;
// how far each finger is closed, from 0 to 1, the thumb first
using finger_bends = std::array<float, 5>;
// how thick they are, m
constexpr finger_bends fingerRadii{0.0105f, 0.0095f, 0.0095f, 0.009f, 0.008f};

// a hand which holds a controller, in the axes of its grip (x out of the back of a right hand, -z from the little finger to the
// thumb, -y along the open fingers)
hand_joints PoseHand(bool Left, finger_bends const &Bends);
// where the grip of a controller would be in a hand seen by the headset, in the axes PoseHand() has it in. nothing for joints which don't
// make a hand: at one place, in one line, or not numbers
std::optional<glm::mat4> GripPose(bool Left, hand_joints const &Joints);
// the pose a finger points with, along -z, from its Knuckle to its Tip. Grip: that of the hand. nothing when the two are at one place
std::optional<glm::mat4> PointerPose(glm::vec3 const &Knuckle, glm::vec3 const &Tip, glm::mat4 const &Grip);
// how far the fingers of a hand seen by the headset are closed around something, from 0 to 1
float HandClosed(hand_joints const &Joints);
// how the fingers lie around a thing the hand holds: each closes till it touches it. ToThing: from the axes of the grip to the frame of
// its Triangles, Scale: metres in a unit of that frame. a finger which touches nothing is closed as far as it goes
finger_bends WrapFingers(bool Left, glm::mat4 const &ToThing, float Scale, std::span<glm::vec3 const> Triangles);

enum class hand_shape
{
    other,
    pointing, // the index finger alone
    fist,
    open
};
// the shape a hand makes now, Before being the one it made: it's kept till it's clearly left
hand_shape ShapeOf(hand_joints const &Joints, hand_shape Before);
// whether the thumb lies on the fingers, Before: whether it did
bool ThumbDown(hand_joints const &Joints, bool Before);
