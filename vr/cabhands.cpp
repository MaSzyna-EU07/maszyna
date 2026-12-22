#include "stdafx.h"
#include "vr/cabhands.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "utilities/utilities.h"
#include "vehicle/Train.h"

#include <algorithm>
#include <cmath>

namespace
{

constexpr float closing{0.6f}; // a hand closed this much takes a lever
constexpr float opening{0.35f}; // and lets it go when it's closed less than this
constexpr float grasp{0.07f}; // m, how near a lever has to be
constexpr float slip{0.45f}; // m, a hand this far from its lever lost it
constexpr double retry{0.2}; // s, a lever which didn't go where it was asked to is asked again

glm::mat4 matrixOf(TSubModel const &Part)
{
    float4x4 matrix;
    Part.ParentMatrix(&matrix);
    return glm::make_mat4(matrix.readArray());
}

// what the gauge does to the submodel of the lever when it shows Shown (TGauge::UpdateAnimation())
glm::mat4 motion(TGauge const &Gauge, float const Shown)
{
    return Gauge.turns() ? glm::rotate(glm::mat4{1.f}, glm::radians(360.f * Shown), glm::vec3{0.f, 1.f, 0.f}) : glm::translate(glm::mat4{1.f}, glm::vec3{0.f, 0.f, Shown});
}

// the triangles of a submodel and of those under it, in the frame of Frame times theirs
void gather(TSubModel &Part, glm::mat4 const &Frame, std::vector<glm::vec3> &Triangles)
{
    if (auto const &geometry{Part.m_geometry.handle}; (Part.eType == GL_TRIANGLES) && (geometry != null_handle))
    {
        auto const positions{GfxRenderer->Positions(geometry)};
        auto const &indices{GfxRenderer->Indices(geometry)};
        auto const add = [&Triangles, &Frame, &positions](std::size_t const Index) { Triangles.push_back(glm::vec3{Frame * glm::vec4{glm::vec3{positions[Index]}, 1.f}}); };
        for (auto const index : indices)
            add(index);
        if (indices.empty())
        {
            for (std::size_t index = 0; index < positions.size(); ++index)
                add(index);
        }
    }
    for (auto *child{Part.ChildGet()}; child != nullptr; child = child->NextGet())
        gather(*child, child->GetMatrix() != nullptr ? Frame * glm::make_mat4(child->GetMatrix()->readArray()) : Frame, Triangles);
}

float scaleOf(glm::mat4 const &Frame)
{
    return std::max(1e-6f, glm::length(glm::vec3{Frame[2]}));
}

} // namespace

// the place of the cab around the player in this frame; false when there's none
bool cab_hands::enterCab()
{
    auto const *train{simulation::Train};
    auto const *vehicle{train != nullptr ? train->Dynamic() : nullptr};
    if ((vehicle == nullptr) || (vehicle->mdKabina == nullptr) || FreeFlyModeFlag || (false == Global.render_cab))
        return false;
    if (cab != vehicle->mdKabina)
    {
        cab = vehicle->mdKabina;
        shapes.clear();
        hands = {};
    }
    // the camera as the renderers draw the eyes with it: level, the headset turns the view
    auto camera{Global.pCamera};
    camera.Angle.x = 0.0;
    camera.Angle.z = 0.0;
    glm::dmat4 view{1.0};
    camera.SetMatrix(view);
    auto place{glm::dmat4{glm::transpose(glm::dmat3{view})}};
    place[3] = glm::dvec4{camera.Pos - vehicle->GetPosition(), 1.0};
    toCab = glm::mat4{glm::inverse(vehicle->mMatrix) * place};
    return true;
}

glm::mat4 cab_hands::restFrame(cab_lever const &Lever) const
{
    return matrixOf(*Lever.gauge->SubModel);
}

std::vector<glm::vec3> const &cab_hands::shape(TSubModel *Part)
{
    auto const [found, added]{shapes.try_emplace(Part)};
    if (added)
        gather(*Part, glm::mat4{1.f}, found->second);
    return found->second;
}

// the lever within the reach of a hand at Hand (in the cab), the nearest one
std::optional<cab_hands::reach> cab_hands::nearest(std::vector<cab_lever> const &Levers, glm::vec3 const &Hand)
{
    std::optional<reach> found;
    for (std::size_t i = 0; i < Levers.size(); ++i)
    {
        auto const &gauge{*Levers[i].gauge};
        if (gauge.SubModel->iVisible == 0)
            continue;
        auto const frame{restFrame(Levers[i]) * motion(gauge, gauge.ScaledValue(gauge.GetValue()))};
        auto const scale{scaleOf(frame)};
        glm::vec3 const point{glm::inverse(frame) * glm::vec4{Hand, 1.f}};
        auto const &triangles{shape(gauge.SubModel)};
        for (std::size_t corner = 0; corner + 2 < triangles.size(); corner += 3)
        {
            auto const place{lever_grip::Nearest(point, triangles[corner], triangles[corner + 1], triangles[corner + 2])};
            auto const distance{glm::distance(place, point) * scale};
            if ((distance < grasp) && ((false == found.has_value()) || (distance < found->distance)))
                found = reach{i, distance, place};
        }
    }
    return found;
}

void cab_hands::take(hand_state &Hand, cab_lever const &Lever, reach const &Reach, glm::mat4 const &Pose) const
{
    auto const frame{restFrame(Lever)};
    auto const inlever{glm::inverse(frame) * Pose};
    auto const value{Lever.gauge->GetDesiredValue()};
    Hand.grip.emplace(held{Lever, lever_grip::drag{Lever.gauge->turns(), glm::vec3{inlever[3]}, glm::mat3{inlever}, scaleOf(frame)}, Reach.place, Lever.gauge->ScaledValue(value), value, 0.0});
    if (Lever.command != user_command::none)
        set(*Hand.grip, value, 0);
}

// asks for Value of the gauge, Steps from the present one
void cab_hands::set(held &Held, float const Value, int const Steps)
{
    command_relay const relay;
    if (Held.lever.command != user_command::none)
    {
        relay.post(Held.lever.command, Held.lever.Parameter(Value), 0, GLFW_PRESS, 0);
    }
    else
    {
        for (auto step{0}; step < std::abs(Steps); ++step)
        {
            auto const command{Steps > 0 ? Held.lever.up : Held.lever.down};
            relay.post(command, 0, 0, GLFW_PRESS, 0);
            relay.post(command, 0, 0, GLFW_RELEASE, 0);
        }
    }
    Held.value = Value;
    Held.asked = Timer::GetRenderTime();
}

// takes the lever after the hand; true when it went to another step
bool cab_hands::move(held &Held, glm::mat4 const &Pose) const
{
    auto const &gauge{*Held.lever.gauge};
    auto const inlever{glm::inverse(restFrame(Held.lever)) * Pose};
    auto const travel{Held.drag.Move(glm::vec3{inlever[3]}, glm::mat3{inlever})};
    Held.drag.Limit(gauge.ScaledValue(Held.lever.low) - Held.start, gauge.ScaledValue(Held.lever.high) - Held.start);
    auto const scale = [&gauge](auto const Value) { return gauge.ScaledValue(static_cast<float>(Value)); };
    if (false == Held.lever.steps)
    {
        auto const value{lever_grip::Value(scale, Held.lever.low, Held.lever.high, Held.start + travel)};
        if (constexpr float smallest{0.002f}; std::abs(value - Held.value) > smallest * (Held.lever.high - Held.lever.low))
            set(Held, value, 0);
        return false;
    }
    // where the lever really is once it had the time to go there: the vehicle may not have let it
    if (Timer::GetRenderTime() - Held.asked > retry)
        Held.value = gauge.GetDesiredValue();
    auto const current{static_cast<int>(std::lround(Held.value))};
    auto const step{lever_grip::Step(scale, current, static_cast<int>(std::lround(Held.lever.low)), static_cast<int>(std::lround(Held.lever.high)), Held.start + travel)};
    if (step == current)
        return false;
    set(Held, static_cast<float>(step), step - current);
    return true;
}

void cab_hands::letGo(hand_state &Hand)
{
    if (Hand.grip && (Hand.grip->lever.command != user_command::none))
    {
        command_relay const relay;
        relay.post(Hand.grip->lever.command, 0, 0, GLFW_RELEASE, 0);
    }
    Hand.grip.reset();
}

std::array<cab_hands::state, 2> cab_hands::Update(std::array<hand, 2> const &Hands)
{
    std::array<state, 2> result;
    if (false == enterCab())
    {
        // the levers went with the cab, there's nothing to let go of
        hands = {};
        cab = nullptr;
        return result;
    }
    auto const levers{simulation::Train->Levers()};
    for (std::size_t i = 0; i < Hands.size(); ++i)
    {
        auto const &input{Hands[i]};
        auto &hand{hands[i]};
        auto &output{result[i]};
        auto const wasclosed{hand.closed};
        hand.closed = input.tracked && (input.closed > (wasclosed ? opening : closing));
        auto const pose{toCab * input.pose};
        glm::vec3 const place{pose[3]};

        // the other hand may have taken the lever over, and the cab may have been made anew
        if (hand.grip && ((false == hand.closed) || std::ranges::none_of(levers, [&hand](cab_lever const &Lever) { return Lever.gauge == hand.grip->lever.gauge; })))
            letGo(hand);
        if (false == input.tracked)
        {
            hand.reached = nullptr;
            continue;
        }
        if (false == hand.grip.has_value())
        {
            auto const found{nearest(levers, place)};
            auto const *part{found ? levers[found->lever].gauge->SubModel : nullptr};
            output.atLever = found.has_value();
            if (found && (part != hand.reached))
                output.buzz = 0.15f;
            hand.reached = part;
            if (found && hand.closed && (false == wasclosed))
            {
                auto &other{hands[1 - i]};
                if (other.grip && (other.grip->lever.gauge == levers[found->lever].gauge))
                    other.grip.reset();
                take(hand, levers[found->lever], *found, pose);
                output.buzz = 0.4f;
            }
        }
        if (hand.grip)
        {
            if (move(*hand.grip, pose))
                output.buzz = 0.6f;
            auto const &gauge{*hand.grip->lever.gauge};
            glm::vec3 const atlever{restFrame(hand.grip->lever) * motion(gauge, gauge.ScaledValue(gauge.GetValue())) * glm::vec4{hand.grip->place, 1.f}};
            if (glm::distance(atlever, place) > slip)
            {
                letGo(hand);
                continue;
            }
            output.holds = true;
            output.atLever = true;
            output.shift = glm::inverse(glm::mat3{toCab}) * (atlever - place);
        }
    }
    return result;
}
