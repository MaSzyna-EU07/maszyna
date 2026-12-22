#pragma once

#include "model/Model3d.h"

#include <glm/glm.hpp>

#include <array>
#include <memory>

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
} // namespace hand_joint

using hand_joints = std::array<glm::vec3, hand_joint::count>;

// a hand which holds a controller, in the axes of its grip (x out of the back of a right hand, -z from the little finger to the
// thumb, -y along the open fingers). Index and Others: how far the index finger and the rest are closed, from 0 to 1
hand_joints PoseHand(bool Left, float Index, float Others);
// how far the fingers of a hand seen by the headset are closed around something, from 0 to 1
float HandClosed(hand_joints const &Joints);

// the hand drawn: a capsule for each bone
class hand_model
{
public:
    hand_model();
    // puts the bones at the joints
    void Place(hand_joints const &Joints);
    TModel3d *Model() const { return model.get(); }

private:
    struct bone
    {
        std::size_t from;
        std::size_t to;
        TSubModel *part;
        float length;
    };
    std::unique_ptr<TModel3d> model;
    std::vector<bone> bones;
};
