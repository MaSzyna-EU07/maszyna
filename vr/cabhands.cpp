#include "stdafx.h"
#include "vr/cabhands.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "utilities/utilities.h"
#include "vehicle/Train.h"
#include "vr/cabbindings.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace
{

constexpr float closing{0.6f}; // a hand closed this much takes a lever
constexpr float opening{0.35f}; // and lets it go when it's closed less than this
constexpr float grasp{0.07f}; // m, how near a lever has to be
constexpr float smallGrasp{0.025f}; // the same for a knob or a switch, among others like it
constexpr float slip{0.45f}; // m, a hand this far from its lever lost it
constexpr float pressDepth{0.003f}; // m, how far a finger goes to press a button
constexpr float throwDepth{0.006f}; // and to throw a switch over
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

// the submodel of the control which is seen now, null when none is
TSubModel *partOf(TGauge const &Gauge)
{
    for (auto *part : {Gauge.SubModel, Gauge.SubModelOn})
    {
        if ((part != nullptr) && (part->iVisible != 0))
            return part;
    }
    return nullptr;
}

// the parts of a hand which push, with how thick they are (m): the tips of the fingers, the knuckles and the middle joints, for a
// fist, and the palm
struct pushing_part
{
    std::size_t joint;
    float radius;
};
constexpr std::array<pushing_part, 14> pushingParts{{{hand_joint::indexFinger + 4, 0.009f}, {hand_joint::middleFinger + 4, 0.009f}, {hand_joint::ringFinger + 4, 0.009f}, {hand_joint::littleFinger + 4, 0.008f},
                                                     {hand_joint::thumb + 3, 0.010f}, {hand_joint::indexFinger + 1, 0.012f}, {hand_joint::middleFinger + 1, 0.012f}, {hand_joint::ringFinger + 1, 0.012f},
                                                     {hand_joint::littleFinger + 1, 0.012f}, {hand_joint::indexFinger + 2, 0.010f}, {hand_joint::middleFinger + 2, 0.010f}, {hand_joint::ringFinger + 2, 0.010f},
                                                     {hand_joint::littleFinger + 2, 0.009f}, {hand_joint::palm, 0.018f}}};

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

// the controls of the cab, for this frame
void cab_hands::listControls()
{
    graspables.clear();
    pushables.clear();
    for (auto const &lever : simulation::Train->Levers())
        graspables.emplace_back(lever, false);
    auto const levers{graspables.size()};
    for (auto const &[label, gauge] : simulation::Train->Controls())
    {
        auto const *binding{CabBindings(label)};
        auto const islever{std::ranges::any_of(graspables.begin(), graspables.begin() + static_cast<std::ptrdiff_t>(levers), [gauge](graspable const &Entry) { return Entry.lever.gauge == gauge; })};
        if ((binding == nullptr) || islever || (partOf(*gauge) == nullptr))
            continue;
        auto const &shape{shapeOf(*gauge)};
        auto const frame{frameOf(*gauge)};
        pushables.push_back(pushable{gauge, binding, frame, glm::vec3{frame * glm::vec4{shape.centre, 1.f}}, shape.radius * scaleOf(frame)});
        if ((false == gauge->turns()) || gauge->is_push())
            continue;
        // a knob is turned a position at a time, a switch over and back by the same command
        auto const back{binding->secondary != user_command::none};
        auto const value{gauge->GetDesiredValue()};
        cab_lever knob;
        knob.gauge = gauge;
        knob.low = back ? value - 1.f : 0.f;
        knob.high = back ? value + 1.f : 1.f;
        knob.steps = true;
        knob.up = binding->primary;
        knob.down = back ? binding->secondary : binding->primary;
        graspables.emplace_back(knob, true);
    }
}

cab_hands::shape const &cab_hands::shapeOf(TGauge const &Gauge)
{
    auto *part{partOf(Gauge) != nullptr ? partOf(Gauge) : Gauge.SubModel};
    auto const [found, added]{shapes.try_emplace(part)};
    auto &shape{found->second};
    if (added)
    {
        shape.rest = matrixOf(*part);
        gather(*part, glm::mat4{1.f}, shape.triangles);
        if (false == shape.triangles.empty())
        {
            auto low{shape.triangles.front()};
            auto high{low};
            for (auto const &corner : shape.triangles)
            {
                low = glm::min(low, corner);
                high = glm::max(high, corner);
            }
            shape.centre = (low + high) * 0.5f;
            shape.radius = glm::distance(low, high) * 0.5f;
        }
    }
    return shape;
}

// where the control is now
glm::mat4 cab_hands::frameOf(TGauge const &Gauge)
{
    return shapeOf(Gauge).rest * motion(Gauge, Gauge.ScaledValue(Gauge.GetValue()));
}

// the lever within the reach of a hand at Hand (in the cab), the nearest one; a small control only where there's no lever
std::optional<cab_hands::reach> cab_hands::nearest(glm::vec3 const &Hand)
{
    std::optional<reach> found;
    for (std::size_t i = 0; i < graspables.size(); ++i)
    {
        auto const &[lever, tight]{graspables[i]};
        if ((partOf(*lever.gauge) == nullptr) || (tight && found && (false == graspables[found->lever].tight)))
            continue;
        auto const &shape{shapeOf(*lever.gauge)};
        auto const frame{frameOf(*lever.gauge)};
        auto const scale{scaleOf(frame)};
        auto const within{tight ? smallGrasp : grasp};
        glm::vec3 const point{glm::inverse(frame) * glm::vec4{Hand, 1.f}};
        if ((glm::distance(point, shape.centre) - shape.radius) * scale > within)
            continue;
        for (std::size_t corner = 0; corner + 2 < shape.triangles.size(); corner += 3)
        {
            auto const place{lever_grip::Nearest(point, shape.triangles[corner], shape.triangles[corner + 1], shape.triangles[corner + 2])};
            auto const distance{glm::distance(place, point) * scale};
            if ((distance < within) && ((false == found.has_value()) || (distance < found->distance)))
                found = reach{i, distance, place};
        }
    }
    return found;
}

void cab_hands::take(hand_state &Hand, cab_lever const &Lever, reach const &Reach, glm::mat4 const &Pose)
{
    auto const frame{shapeOf(*Lever.gauge).rest};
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
bool cab_hands::move(held &Held, glm::mat4 const &Pose)
{
    auto const &gauge{*Held.lever.gauge};
    auto const inlever{glm::inverse(shapeOf(gauge).rest) * Pose};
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
    // where the lever really is once it had the time to go there: the vehicle may not have let it. a switch with one command for both
    // ways isn't asked again, it could go back
    if ((Timer::GetRenderTime() - Held.asked > retry) && ((Held.lever.command != user_command::none) || (Held.lever.up != Held.lever.down)))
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

// the lever in the hand, or the one the hand can take
void cab_hands::updateGrip(std::size_t const Hand, hand const &Input, bool const WasClosed, state &Output)
{
    auto &hand{hands[Hand]};
    auto const pose{toCab * Input.pose};
    glm::vec3 const place{pose[3]};
    if (hand.grip)
    {
        // the ends of a knob are a position from where it is
        auto const entry{std::ranges::find_if(graspables, [&hand](graspable const &Entry) { return Entry.lever.gauge == hand.grip->lever.gauge; })};
        if ((false == hand.closed) || (entry == graspables.end()))
        {
            letGo(hand);
        }
        else
        {
            hand.grip->lever.low = entry->lever.low;
            hand.grip->lever.high = entry->lever.high;
        }
    }
    if (false == hand.grip.has_value())
    {
        auto const found{nearest(place)};
        Output.atLever = found && (false == graspables[found->lever].tight);
        auto const *part{Output.atLever ? graspables[found->lever].lever.gauge->SubModel : nullptr};
        if ((part != nullptr) && (part != hand.reached))
            Output.buzz = 0.15f;
        hand.reached = part;
        if ((false == found.has_value()) || (false == hand.closed) || WasClosed)
            return;
        auto const &lever{graspables[found->lever].lever};
        if (auto &other{hands[1 - Hand]}; other.grip && (other.grip->lever.gauge == lever.gauge))
            other.grip.reset();
        take(hand, lever, *found, pose);
        Output.buzz = 0.4f;
    }
    if (move(*hand.grip, pose))
        Output.buzz = 0.6f;
    glm::vec3 const atlever{frameOf(*hand.grip->lever.gauge) * glm::vec4{hand.grip->place, 1.f}};
    if (glm::distance(atlever, place) > slip)
    {
        letGo(hand);
        return;
    }
    Output.holds = true;
    Output.atLever = true;
    Output.shift = glm::inverse(glm::mat3{toCab}) * (atlever - place);
}

// the way a control goes from where a part of the hand touched it: Place the middle of that part, Surface the nearest point of the
// control in its moving frame
cab_hands::touch cab_hands::touched(pushable const &Control, std::size_t const Part, glm::vec3 const &Place, glm::vec3 const &Surface)
{
    auto const &gauge{*Control.gauge};
    auto const &frame{Control.frame};
    auto const inwards{glm::vec3{frame * glm::vec4{Surface, 1.f}} - Place};
    auto const growth{gauge.ScaledValue(gauge.GetDesiredValue() + 1.f) - gauge.ScaledValue(gauge.GetDesiredValue())};
    auto axis{glm::vec3{0.f}};
    if ((growth != 0.f) && gauge.turns())
        axis = glm::mat3{frame} * glm::cross(glm::vec3{0.f, 1.f, 0.f}, Surface);
    else if ((growth != 0.f) && gauge.slides())
        axis = glm::mat3{frame}[2];
    auto grows{growth > 0.f};
    auto const throws{gauge.turns() && (glm::length(axis) > 1e-5f)};
    if (glm::length(axis) <= 1e-5f)
    {
        // it doesn't move: pushed from where it's touched
        axis = glm::length(inwards) > 1e-5f ? inwards : glm::vec3{0.f, -1.f, 0.f};
        grows = true;
    }
    else if ((false == throws) && (glm::dot(axis, inwards) < 0.f))
    {
        axis = -axis;
        grows = false == grows;
    }
    return {Control, Part, grows, hand_push::way{Place, glm::normalize(axis), throws, throws ? throwDepth : pressDepth}};
}

// whether the part of the hand at Place touches a control, the nearest one is then touched
bool cab_hands::touches(hand_state &Hand, std::size_t const Part, glm::vec3 const &Place)
{
    auto nearest{pushingParts[Part].radius};
    for (auto const &control : pushables)
    {
        if (glm::distance(Place, control.centre) - control.radius > nearest)
            continue;
        auto const &shape{shapeOf(*control.gauge)};
        auto const scale{scaleOf(control.frame)};
        glm::vec3 const point{glm::inverse(control.frame) * glm::vec4{Place, 1.f}};
        for (std::size_t corner = 0; corner + 2 < shape.triangles.size(); corner += 3)
        {
            auto const surface{lever_grip::Nearest(point, shape.triangles[corner], shape.triangles[corner + 1], shape.triangles[corner + 2])};
            if (auto const distance{glm::distance(surface, point) * scale}; distance < nearest)
            {
                nearest = distance;
                Hand.pushed.emplace(touched(control, Part, Place, surface));
            }
        }
    }
    return Hand.pushed.has_value();
}

// the control touched is worked, or let go
void cab_hands::push(touch &Touch)
{
    command_relay const relay;
    if (Touch.command != user_command::none)
    {
        relay.post(Touch.command, 0, 0, GLFW_RELEASE, 0);
        Touch.command = user_command::none;
    }
    if (Touch.way.Pushed() == 0)
        return;
    auto const *gauge{Touch.control.gauge};
    auto const *binding{Touch.control.binding};
    hand_push::control const control{gauge->is_push(), (gauge->is_push() && gauge->is_toggle()) || (binding->secondary != user_command::none), gauge->slides(), gauge->GetDesiredValue() > 0.5f};
    using enum hand_push::outcome;
    switch (hand_push::Push(control, Touch.grows == (Touch.way.Pushed() > 0)))
    {
    case first:
        Touch.command = binding->primary;
        break;
    case second:
        Touch.command = binding->secondary;
        break;
    default:
        break;
    }
    if (Touch.command != user_command::none)
        relay.post(Touch.command, 0, 0, GLFW_PRESS, 0);
}

void cab_hands::endPush(hand_state &Hand)
{
    if (Hand.pushed && (Hand.pushed->command != user_command::none))
    {
        command_relay const relay;
        relay.post(Hand.pushed->command, 0, 0, GLFW_RELEASE, 0);
    }
    Hand.pushed.reset();
}

void cab_hands::updatePush(hand_state &Hand, hand const &Input, state &Output)
{
    static_assert(pushingParts.size() == partCount);
    hand_parts parts;
    for (std::size_t part = 0; part < parts.size(); ++part)
        parts[part] = glm::vec3{toCab * glm::vec4{Input.joints[pushingParts[part].joint], 1.f}};
    auto const before{std::exchange(Hand.parts, parts)};

    if (false == Hand.pushed.has_value())
    {
        // a quick finger is through a button within a frame: looked for along its way
        constexpr std::size_t samples{4};
        auto const &from{before ? *before : parts};
        auto found{false};
        for (std::size_t i = 0; (i < parts.size() * samples) && (false == found); ++i)
        {
            auto const part{i / samples};
            found = touches(Hand, part, glm::mix(from[part], parts[part], static_cast<float>(i % samples + 1) / static_cast<float>(samples)));
        }
        if (false == found)
            return;
    }

    auto &touch{*Hand.pushed};
    auto const place{parts[touch.part]};
    auto const control{std::ranges::find(pushables, touch.control.gauge, &pushable::gauge)};
    constexpr float around{0.03f}; // m
    auto const gone{(control == pushables.end()) || (glm::distance(control->centre, place) > control->radius + around)};
    if (touch.way.Move(place))
    {
        push(touch);
        if (touch.command != user_command::none)
            Output.buzz = 0.5f;
    }
    if (gone || touch.way.Away())
    {
        endPush(Hand);
        return;
    }
    Output.shift = glm::inverse(glm::mat3{toCab}) * touch.way.Stop();
}

std::array<cab_hands::state, 2> cab_hands::Update(std::array<hand, 2> const &Hands)
{
    std::array<state, 2> result;
    if (false == enterCab())
    {
        // the controls went with the cab, there's nothing to let go of
        hands = {};
        cab = nullptr;
        return result;
    }
    listControls();
    for (std::size_t i = 0; i < Hands.size(); ++i)
    {
        auto const &input{Hands[i]};
        auto &hand{hands[i]};
        auto const wasclosed{hand.closed};
        hand.closed = input.tracked && (input.closed > (wasclosed ? opening : closing));
        if (false == input.tracked)
        {
            letGo(hand);
            endPush(hand);
            hand.reached = nullptr;
            hand.parts.reset();
            continue;
        }
        updateGrip(i, input, wasclosed, result[i]);
        if (hand.grip)
        {
            // it's busy with the lever
            endPush(hand);
            hand.parts.reset();
            continue;
        }
        updatePush(hand, input, result[i]);
    }
    return result;
}
