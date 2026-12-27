#include "stdafx.h"
#include "vr/handmodel.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <string>

namespace
{

constexpr float palmRadius{0.0125f};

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

hand_model::hand_model() : model{std::make_unique<TModel3d>()}
{
    model->AppendChildFromGeometry("__root", "none", gfx::vertex_array(), gfx::index_array());
    auto const rest{PoseHand(false, finger_bends{})};
    auto const add = [this, &rest](std::size_t const From, std::size_t const To, float const Radius) {
        gfx::vertex_array vertices;
        gfx::index_array indices;
        auto const length{glm::distance(rest[From], rest[To])};
        makeCapsule(Radius, length, vertices, indices);
        auto *part{model->AppendChildFromGeometry(std::format("__bone{}", bones.size()), "__root", vertices, indices)};
        // the leather of a glove
        part->f4Diffuse = glm::vec4{0.52f, 0.40f, 0.27f, 1.f};
        bones.emplace_back(From, To, part, length);
    };
    for (std::size_t finger = 0; finger < hand_joint::fingers.size(); ++finger)
    {
        // the first bone of a finger is in the palm, all of those of the thumb are out of it
        auto const &[first, last]{hand_joint::fingers[finger]};
        for (auto joint{first}; joint < last; ++joint)
            add(joint, joint + 1, (joint == first) && (finger > 0) ? palmRadius : fingerRadii[finger]);
    }
    model->Init();
    // Init() turned the root over, from the axes of the files of models to those of the game; the bones are placed in the latter
    model->GetSMRoot()->ReplaceMatrix(glm::mat4{1.f});
}

void hand_model::Place(hand_joints const &Joints) const
{
    for (auto const &bone : bones)
    {
        auto const along{Joints[bone.to] - Joints[bone.from]};
        auto const length{glm::length(along)};
        if ((false == std::isfinite(length)) || (length < 1e-4f))
            continue;
        glm::mat4 place{axesAlong(along / length)};
        // the hand of the player isn't of the size of this one
        place[2] *= length / bone.length;
        place[3] = glm::vec4{Joints[bone.from], 1.f};
        bone.part->ReplaceMatrix(place);
    }
}
