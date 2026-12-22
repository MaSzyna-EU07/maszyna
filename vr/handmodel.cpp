#include "stdafx.h"
#include "vr/handmodel.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>

namespace
{

// a finger of an open right hand: where it leaves the palm, the lengths of its bones past there, how thick it is (m)
struct finger
{
    std::size_t joint;
    glm::vec3 root; // by the wrist
    glm::vec3 knuckle;
    std::array<float, 3> bones;
    float radius;
};

std::array<finger, 4> const fingers{{
    {hand_joint::indexFinger, {0.030f, 0.045f, -0.016f}, {0.028f, -0.020f, -0.027f}, {0.040f, 0.024f, 0.020f}, 0.0095f},
    {hand_joint::middleFinger, {0.031f, 0.045f, -0.005f}, {0.030f, -0.022f, -0.006f}, {0.044f, 0.028f, 0.021f}, 0.0095f},
    {hand_joint::ringFinger, {0.030f, 0.045f, 0.006f}, {0.029f, -0.018f, 0.014f}, {0.040f, 0.026f, 0.021f}, 0.009f},
    {hand_joint::littleFinger, {0.028f, 0.045f, 0.016f}, {0.026f, -0.012f, 0.032f}, {0.032f, 0.019f, 0.018f}, 0.008f},
}};
constexpr float palmRadius{0.0125f};
constexpr float thumbRadius{0.0105f};

// a bone along -z from the origin, rounded at both ends
void makeCapsule(float const Radius, float const Length, gfx::vertex_array &Vertices, gfx::index_array &Indices)
{
    constexpr int sides{10};
    constexpr int rings{3}; // of each end
    auto const addring = [&Vertices, Radius](float const Tilt, float const Along) {
        for (auto side{0}; side < sides; ++side)
        {
            auto const turn{2.f * std::numbers::pi_v<float> * static_cast<float>(side) / static_cast<float>(sides)};
            glm::vec3 const normal{std::cos(Tilt) * std::cos(turn), std::cos(Tilt) * std::sin(turn), std::sin(Tilt)};
            Vertices.emplace_back(normal * Radius + glm::vec3{0.f, 0.f, Along}, normal, glm::vec2{0.f});
        }
    };
    constexpr auto quarter{std::numbers::pi_v<float> * 0.5f};
    for (auto ring{0}; ring <= rings; ++ring)
        addring(quarter * (1.f - static_cast<float>(ring) / static_cast<float>(rings)), 0.f);
    for (auto ring{0}; ring <= rings; ++ring)
        addring(-quarter * static_cast<float>(ring) / static_cast<float>(rings), -Length);
    auto const strips{static_cast<unsigned int>(2 * rings + 1)};
    for (auto strip{0u}; strip < strips; ++strip)
    {
        for (auto side{0u}; side < static_cast<unsigned int>(sides); ++side)
        {
            auto const next{(side + 1) % sides};
            auto const above{strip * sides};
            auto const below{above + sides};
            for (auto const index : {above + side, below + side, below + next, above + side, below + next, above + next})
                Indices.push_back(index);
        }
    }
}

// the axes of a bone which goes along Direction (-z)
glm::mat3 axesAlong(glm::vec3 const &Direction)
{
    auto const back{-Direction};
    auto const aside{glm::normalize(glm::cross(std::abs(back.y) < 0.9f ? glm::vec3{0.f, 1.f, 0.f} : glm::vec3{1.f, 0.f, 0.f}, back))};
    return {aside, glm::cross(back, aside), back};
}

} // namespace

hand_joints PoseHand(bool const Left, float const Index, float const Others)
{
    hand_joints joints;
    joints[hand_joint::palm] = {0.029f, 0.010f, 0.f};
    joints[hand_joint::wrist] = {0.029f, 0.065f, 0.f};
    for (auto const &finger : fingers)
    {
        auto const closed{std::clamp(finger.joint == hand_joint::indexFinger ? Index : Others, 0.f, 1.f)};
        joints[finger.joint] = finger.root;
        auto place{finger.knuckle};
        joints[finger.joint + 1] = place;
        // each bone bends further towards the palm (-x) than the one before
        constexpr std::array<float, 3> bends{62.f, 88.f, 52.f};
        auto bend{0.f};
        for (std::size_t bone = 0; bone < finger.bones.size(); ++bone)
        {
            bend += glm::radians(6.f + bends[bone] * closed);
            place += finger.bones[bone] * glm::vec3{-std::sin(bend), -std::cos(bend), 0.f};
            joints[finger.joint + 2 + bone] = place;
        }
    }
    // the thumb lies along the index finger, and closes over the fingers
    auto const closed{std::clamp(Others, 0.f, 1.f)};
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
    for (auto const &finger : fingers)
    {
        // how far the tip is from the knuckle, of the length of the finger
        auto length{0.f};
        for (auto joint{finger.joint + 1}; joint < finger.joint + 4; ++joint)
            length += glm::distance(Joints[joint], Joints[joint + 1]);
        reach += length > 0.f ? glm::distance(Joints[finger.joint + 1], Joints[finger.joint + 4]) / length : 1.f;
    }
    reach /= static_cast<float>(fingers.size());
    constexpr float open{0.95f};
    constexpr float shut{0.55f};
    return std::clamp((open - reach) / (open - shut), 0.f, 1.f);
}

hand_model::hand_model() : model{std::make_unique<TModel3d>()}
{
    model->AppendChildFromGeometry("__root", "none", gfx::vertex_array(), gfx::index_array());
    auto const rest{PoseHand(false, 0.f, 0.f)};
    auto const add = [this, &rest](std::size_t const From, std::size_t const To, float const Radius) {
        gfx::vertex_array vertices;
        gfx::index_array indices;
        auto const length{glm::distance(rest[From], rest[To])};
        makeCapsule(Radius, length, vertices, indices);
        auto *part{model->AppendChildFromGeometry("__bone" + std::to_string(bones.size()), "__root", vertices, indices)};
        // the leather of a glove
        part->f4Diffuse = glm::vec4{0.52f, 0.40f, 0.27f, 1.f};
        bones.emplace_back(From, To, part, length);
    };
    for (auto const &finger : fingers)
    {
        add(finger.joint, finger.joint + 1, palmRadius);
        for (auto joint{finger.joint + 1}; joint < finger.joint + 4; ++joint)
            add(joint, joint + 1, finger.radius);
    }
    for (auto joint{hand_joint::thumb}; joint < hand_joint::thumb + 3; ++joint)
        add(joint, joint + 1, thumbRadius);
    model->Init();
    // Init() turned the root over, from the axes of the files of models to those of the game; the bones are placed in the latter
    model->GetSMRoot()->ReplaceMatrix(glm::mat4{1.f});
}

void hand_model::Place(hand_joints const &Joints)
{
    for (auto const &bone : bones)
    {
        auto const along{Joints[bone.to] - Joints[bone.from]};
        auto const length{glm::length(along)};
        if (length < 1e-4f)
            continue;
        glm::mat4 place{axesAlong(along / length)};
        // the hand of the player isn't of the size of this one
        place[2] *= length / bone.length;
        place[3] = glm::vec4{Joints[bone.from], 1.f};
        bone.part->ReplaceMatrix(place);
    }
}
