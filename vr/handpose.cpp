#include "stdafx.h"
#include "vr/handpose.h"
#include "vehicle/levergrip.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace
{

// a finger of an open right hand: where it leaves the wrist and the palm, and the lengths of its bones past there (m)
struct finger_bones
{
    glm::vec3 root;
    glm::vec3 knuckle;
    std::array<float, 3> bones;
};

std::array<finger_bones, 4> const fingerBones{{
    {{0.030f, 0.045f, -0.016f}, {0.028f, -0.020f, -0.027f}, {0.040f, 0.024f, 0.020f}},
    {{0.031f, 0.045f, -0.005f}, {0.030f, -0.022f, -0.006f}, {0.044f, 0.028f, 0.021f}},
    {{0.030f, 0.045f, 0.006f}, {0.029f, -0.018f, 0.014f}, {0.040f, 0.026f, 0.021f}},
    {{0.028f, 0.045f, 0.016f}, {0.026f, -0.012f, 0.032f}, {0.032f, 0.019f, 0.018f}},
}};

// how straight a finger is: how far its tip is from its knuckle, of its length
float straightness(hand_joints const &Joints, std::size_t const Finger)
{
    auto const &[first, tip]{hand_joint::fingers[Finger]};
    auto length{0.f};
    for (auto joint{first + 1}; joint < tip; ++joint)
        length += glm::distance(Joints[joint], Joints[joint + 1]);
    return length > 0.f ? glm::distance(Joints[first + 1], Joints[tip]) / length : 1.f;
}

} // namespace

hand_joints PoseHand(bool const Left, finger_bends const &Bends)
{
    hand_joints joints;
    joints[hand_joint::palm] = {0.029f, 0.010f, 0.f};
    joints[hand_joint::wrist] = {0.029f, 0.065f, 0.f};
    for (std::size_t finger = 1; finger < hand_joint::fingers.size(); ++finger)
    {
        auto const closed{std::clamp(Bends[finger], 0.f, 1.f)};
        auto const &shape{fingerBones[finger - 1]};
        auto const first{hand_joint::fingers[finger].first};
        joints[first] = shape.root;
        auto place{shape.knuckle};
        joints[first + 1] = place;
        // each bone bends further towards the palm (-x) than the one before
        constexpr std::array<float, 3> bends{62.f, 88.f, 52.f};
        auto bend{0.f};
        for (std::size_t bone = 0; bone < shape.bones.size(); ++bone)
        {
            bend += glm::radians(6.f + bends[bone] * closed);
            place += shape.bones[bone] * glm::vec3{-std::sin(bend), -std::cos(bend), 0.f};
            joints[first + 2 + bone] = place;
        }
    }
    // the thumb lies along the index finger, and closes over the fingers
    auto const closed{std::clamp(Bends[0], 0.f, 1.f)};
    joints[hand_joint::thumb] = {0.022f, 0.045f, -0.022f};
    joints[hand_joint::thumb + 1] = {0.008f, 0.018f, -0.044f};
    joints[hand_joint::thumb + 2] = glm::mix(glm::vec3{0.000f, -0.008f, -0.060f}, glm::vec3{-0.018f, 0.002f, -0.048f}, closed);
    joints[hand_joint::thumb + 3] = glm::mix(glm::vec3{-0.004f, -0.030f, -0.070f}, glm::vec3{-0.032f, -0.016f, -0.040f}, closed);
    if (Left)
    {
        for (auto &joint : joints)
            joint.x = -joint.x;
    }
    return joints;
}

float HandClosed(hand_joints const &Joints)
{
    auto reach{0.f};
    for (std::size_t finger = 1; finger < hand_joint::fingers.size(); ++finger)
        reach += straightness(Joints, finger);
    reach /= static_cast<float>(hand_joint::fingers.size() - 1);
    constexpr float open{0.95f};
    constexpr float shut{0.55f};
    return std::clamp((open - reach) / (open - shut), 0.f, 1.f);
}

finger_bends WrapFingers(bool const Left, glm::mat4 const &ToThing, float const Scale, std::span<glm::vec3 const> const Triangles)
{
    // only what the fingers can get to
    constexpr float reach{0.14f}; // m
    glm::vec3 const middle{ToThing[3]};
    std::vector<glm::vec3> close;
    for (std::size_t corner = 0; corner + 2 < Triangles.size(); corner += 3)
    {
        if (glm::distance(lever_grip::Nearest(middle, Triangles[corner], Triangles[corner + 1], Triangles[corner + 2]), middle) * Scale < reach)
            close.insert(close.end(), {Triangles[corner], Triangles[corner + 1], Triangles[corner + 2]});
    }
    auto const touches = [&close, &ToThing, Scale](glm::vec3 const &Place, float const Radius) {
        glm::vec3 const point{ToThing * glm::vec4{Place, 1.f}};
        for (std::size_t corner = 0; corner < close.size(); corner += 3)
        {
            if (glm::distance(lever_grip::Nearest(point, close[corner], close[corner + 1], close[corner + 2]), point) * Scale < Radius)
                return true;
        }
        return false;
    };
    finger_bends bends;
    bends.fill(1.f);
    std::array<bool, bends.size()> stopped{};
    constexpr int steps{14};
    for (auto step{0}; step <= steps; ++step)
    {
        auto const bend{static_cast<float>(step) / static_cast<float>(steps)};
        finger_bends all;
        all.fill(bend);
        auto const joints{PoseHand(Left, all)};
        for (std::size_t finger = 0; finger < bends.size(); ++finger)
        {
            // the bones out of the palm, felt at their ends and in the middle
            auto const &[first, tip]{hand_joint::fingers[finger]};
            for (auto joint{first + 2}; (joint <= tip) && (false == stopped[finger]); ++joint)
            {
                if (touches(joints[joint], fingerRadii[finger]) || touches((joints[joint] + joints[joint - 1]) * 0.5f, fingerRadii[finger]))
                {
                    stopped[finger] = true;
                    bends[finger] = bend;
                }
            }
        }
    }
    return bends;
}

hand_shape ShapeOf(hand_joints const &Joints, hand_shape const Before)
{
    using enum hand_shape;
    std::array<float, 4> straight{};
    for (std::size_t finger = 0; finger < straight.size(); ++finger)
        straight[finger] = straightness(Joints, finger + 1);
    auto const others{(straight[1] + straight[2] + straight[3]) / 3.f};
    // what the shape was before is let off more easily
    constexpr float kept{0.06f};
    auto const slack = [Before](hand_shape const Shape) { return Before == Shape ? kept : 0.f; };
    if ((straight[0] > 0.9f - slack(pointing)) && (others < 0.75f + slack(pointing)))
        return pointing;
    if ((straight[0] < 0.7f + slack(fist)) && (others < 0.7f + slack(fist)))
        return fist;
    if (std::ranges::min(straight) > 0.88f - slack(open))
        return open;
    return other;
}

bool ThumbDown(hand_joints const &Joints, bool const Before)
{
    auto const tip{Joints[hand_joint::fingers[0].tip]};
    auto const nearest{std::min({glm::distance(tip, Joints[hand_joint::middleFinger + 2]), glm::distance(tip, Joints[hand_joint::middleFinger + 3]), glm::distance(tip, Joints[hand_joint::indexFinger + 2])})};
    constexpr float down{0.028f}; // m
    constexpr float up{0.040f};
    return nearest < (Before ? up : down);
}
