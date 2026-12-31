#include "stdafx.h"
#include "vr/cabhands.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "simulation/simulation.h"
#include "utilities/globalsession.h"
#include "utilities/Timer.h"
#include "utilities/utilities.h"
#include "vehicle/Train.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace
{

constexpr float closing{0.6f}; // a hand closed this much takes a lever
constexpr float opening{0.35f}; // and lets it go when it's closed less than this
constexpr float grasp{0.07f}; // m, how near a lever has to be
constexpr float tightGrasp{0.035f}; // the same for a knob, a switch or a blind, and for what the fingers alone take
constexpr float slip{0.45f}; // m, a hand this far from its lever lost it
constexpr float tightSlip{0.12f}; // m, and this far from what went to its next position by itself
constexpr float turnEnough{0.05f}; // turns, a knob turned this much goes on to its next position
constexpr float pullEnough{0.06f}; // m, and a blind pulled this much
constexpr float buttonTravel{0.02f}; // m, what slides farther isn't a button, it's pulled
constexpr double screensAgain{1.0}; // s, how often the cab is looked through for its screens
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

// a triangle of a control or a screen, in the cab
std::array<glm::vec3, 3> inCab(glm::mat4 const &Frame, std::vector<glm::vec3> const &Triangles, std::size_t const Corner)
{
    auto const place = [&Frame, &Triangles](std::size_t const Index) { return glm::vec3{Frame * glm::vec4{Triangles[Index], 1.f}}; };
    return {place(Corner), place(Corner + 1), place(Corner + 2)};
}

// a quick finger is through a button within a frame: it's looked for at so many places of its way
constexpr std::size_t samples{4};

glm::vec3 onWay(glm::vec3 const &From, glm::vec3 const &To, std::size_t const Sample)
{
    return glm::mix(From, To, static_cast<float>(Sample + 1) / static_cast<float>(samples));
}

// what a hand of this shape pushes with: a pointing one with its index finger, a fist with its knuckles, an open one with the tips and
// the palm. the rest of it only goes along
bool pushes(std::size_t const Part, hand_shape const Shape)
{
    constexpr std::size_t knuckles{5}; // after the tips
    constexpr std::size_t palm{13};
    using enum hand_shape;
    switch (Shape)
    {
    case pointing:
        return Part == 0;
    case fist:
        return (Part >= knuckles) && (Part < palm);
    case open:
        return (Part < knuckles) || (Part == palm);
    default:
        return true;
    }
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

void collectScreens(TSubModel *Part, std::vector<TSubModel *> &Screens)
{
    for (; Part != nullptr; Part = Part->NextGet())
    {
        if (Part->screen_touch_list)
            Screens.push_back(Part);
        collectScreens(Part->ChildGet(), Screens);
    }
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
        screens.clear();
        screensListed = -1.0;
        Release();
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
    for (auto const &[label, gauge] : simulation::Train->Controls())
    {
        auto const binding{CabBindings(label)};
        if (binding.primary == user_command::none)
            continue;
        listControl(*gauge, binding);
        for (auto const &mirror : gauge->mirrors())
            listControl(mirror, binding);
    }
}

void cab_hands::listControl(TGauge const &Gauge, cab_binding const &Binding)
{
    if (auto const listed{std::ranges::any_of(graspables, [&Gauge](graspable const &Entry) { return Entry.lever.gauge == &Gauge; })};
        listed || (partOf(Gauge) == nullptr))
        return;
    auto const &shape{shapeOf(Gauge)};
    auto const frame{frameOf(Gauge)};
    pushables.emplace_back(&Gauge, Binding, frame, glm::vec3{frame * glm::vec4{shape.centre, 1.f}}, shape.radius * scaleOf(frame));
    if (Gauge.is_push() || (false == (Gauge.turns() || longSlide(Gauge))))
        return;
    // a knob goes a position at a time, a switch or a blind there and back by the same command
    auto const back{Binding.secondary != user_command::none};
    auto const value{Gauge.GetDesiredValue()};
    cab_lever knob;
    knob.gauge = &Gauge;
    knob.low = back ? value - 1.f : 0.f;
    knob.high = back ? value + 1.f : 1.f;
    knob.steps = true;
    knob.up = Binding.primary;
    knob.down = back ? Binding.secondary : Binding.primary;
    graspables.emplace_back(knob, true);
}

// whether the control slides too far for a button: a blind, a window
bool cab_hands::longSlide(TGauge const &Gauge)
{
    return Gauge.slides() && (std::abs(Gauge.ScaledValue(1.f) - Gauge.ScaledValue(0.f)) * scaleOf(shapeOf(Gauge).rest) > buttonTravel);
}

// the screens of the cab which take touches: they come and go with the scripts, so the cab is looked through now and then
void cab_hands::listScreens()
{
    auto const now{Timer::GetRenderTime()};
    if ((screensListed >= 0.0) && (now - screensListed < screensAgain))
        return;
    screensListed = now;
    std::vector<TSubModel *> parts;
    collectScreens(simulation::Train->Dynamic()->mdKabina->Root, parts);
    if ((parts.size() == screens.size()) && std::ranges::equal(parts, screens, {}, &TSubModel::screen_touch_list, &screen::touches))
        return;
    screens.clear();
    for (auto const *part : parts)
    {
        auto const &geometry{part->m_geometry.handle};
        if (geometry == null_handle)
            continue;
        screen entry;
        entry.frame = matrixOf(*part);
        entry.touches = part->screen_touch_list;
        auto const &vertices{GfxRenderer->Vertices(geometry)};
        auto const &indices{GfxRenderer->Indices(geometry)};
        auto const corners{indices.empty() ? vertices.size() : indices.size()};
        for (std::size_t i = 0; i < corners; ++i)
        {
            auto const &vertex{vertices[indices.empty() ? i : indices[i]]};
            entry.triangles.push_back(vertex.position);
            entry.places.push_back(vertex.texture);
        }
        screens.push_back(std::move(entry));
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
            auto reach{0.f};
            for (auto const &corner : shape.triangles)
                reach = std::max(reach, std::hypot(corner.x, corner.z));
            constexpr float even{0.3f};
            shape.aboutAxis = std::hypot(shape.centre.x, shape.centre.z) < even * reach;
        }
    }
    return shape;
}

// where the control is now
glm::mat4 cab_hands::frameOf(TGauge const &Gauge)
{
    return shapeOf(Gauge).rest * motion(Gauge, Gauge.ScaledValue(Gauge.GetValue()));
}

namespace
{
// the place on the triangles nearest to the point, with how far it is times Scale; the first of those as near
std::pair<glm::vec3, float> nearestPlace(std::vector<glm::vec3> const &Triangles, glm::vec3 const &Point, float const Scale)
{
    std::pair<glm::vec3, float> nearest{Point, std::numeric_limits<float>::max()};
    for (std::size_t corner = 0; corner + 2 < Triangles.size(); corner += 3)
    {
        auto const place{lever_grip::Nearest(Point, Triangles[corner], Triangles[corner + 1], Triangles[corner + 2])};
        if (auto const distance{glm::distance(place, Point) * Scale}; distance < nearest.second)
            nearest = {place, distance};
    }
    return nearest;
}
} // namespace

// what's within the reach of a hand at Hand, whose fingers meet at Fingers (in the cab): the nearest lever, or a tight control where
// there's no lever
std::optional<cab_hands::reach> cab_hands::nearest(glm::vec3 const &Hand, glm::vec3 const &Fingers)
{
    std::optional<reach> found;
    for (std::size_t i = 0; i < graspables.size(); ++i)
    {
        auto const &[lever, tight]{graspables[i]};
        if ((partOf(*lever.gauge) == nullptr) || (tight && found && (false == graspables[found->lever].tight)))
            continue;
        auto const &shape{shapeOf(*lever.gauge)};
        auto const frame{frameOf(*lever.gauge)};
        auto const inverse{glm::inverse(frame)};
        auto const scale{scaleOf(frame)};
        for (auto const fingers : {false, true})
        {
            auto const within{(tight || fingers) ? tightGrasp : grasp};
            glm::vec3 const point{inverse * glm::vec4{fingers ? Fingers : Hand, 1.f}};
            if ((glm::distance(point, shape.centre) - shape.radius) * scale > within)
                continue;
            auto const [place, distance]{nearestPlace(shape.triangles, point, scale)};
            if ((distance < within) && ((false == found.has_value()) || (distance < found->distance)))
                found = reach{i, distance, place, fingers};
        }
    }
    return found;
}

void cab_hands::take(std::size_t const Hand, reach const &Reach, glm::mat4 const &Pose, glm::vec3 const &Fingers)
{
    auto &grip{hands[Hand].grip};
    auto const &[lever, tight]{graspables[Reach.lever]};
    auto const frame{shapeOf(*lever.gauge).rest};
    auto const at{Reach.byFingers ? glm::vec3{glm::inverse(Pose) * glm::vec4{Fingers, 1.f}} : glm::vec3{0.f}};
    auto const inlever{glm::inverse(frame) * Pose * glm::translate(glm::mat4{1.f}, at)};
    auto const value{lever.gauge->GetDesiredValue()};
    grip.emplace(held{lever, tight, at, lever_grip::drag{lever.gauge->turns(), glm::vec3{inlever[3]}, glm::mat3{inlever}, scaleOf(frame)}, Reach.place, lever.gauge->ScaledValue(value), {}, value, 0.0});
    grip->around = wrap(Hand, *grip, Pose);
    if (lever.command != user_command::none)
        set(*grip, value, 0);
}

// how the fingers of a hand at Pose lie around what it holds, with the hand where it's drawn: at the place it holds it by
finger_bends cab_hands::wrap(std::size_t const Hand, held const &Held, glm::mat4 const &Pose)
{
    auto const &gauge{*Held.lever.gauge};
    auto const frame{frameOf(gauge)};
    auto drawn{Pose};
    drawn[3] = glm::vec4{glm::vec3{frame * glm::vec4{Held.place, 1.f}} - glm::mat3{Pose} * Held.at, 1.f};
    return WrapFingers(Hand == 0, glm::inverse(frame) * drawn, scaleOf(frame), shapeOf(gauge).triangles);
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

// takes a tight control to its next position when it's pulled enough; true when it went there
bool cab_hands::pull(held &Held, float const Travel, float const Enough)
{
    auto const &gauge{*Held.lever.gauge};
    // one with a command for each way is where the vehicle let it go. one with the same command for both may only be thought to be
    // where it was asked to: asked again it could go back
    if ((Held.lever.up != Held.lever.down) && (Timer::GetRenderTime() - Held.asked > retry))
        Held.value = gauge.GetDesiredValue();
    auto const scale = [&gauge](int const Value) { return gauge.ScaledValue(static_cast<float>(Value)); };
    auto const current{static_cast<int>(std::lround(Held.value))};
    auto const next{lever_grip::Pulled(scale, current, static_cast<int>(std::lround(Held.lever.low)), static_cast<int>(std::lround(Held.lever.high)), Travel, Enough)};
    if (next == current)
        return false;
    set(Held, static_cast<float>(next), next - current);
    Held.drag.Restart();
    return true;
}

// takes the lever after the hand; true when it went to another step
bool cab_hands::move(held &Held, glm::mat4 const &Pose)
{
    auto const &gauge{*Held.lever.gauge};
    auto const rest{shapeOf(gauge).rest};
    auto const inlever{glm::inverse(rest) * Pose * glm::translate(glm::mat4{1.f}, Held.at)};
    auto const travel{Held.drag.Move(glm::vec3{inlever[3]}, glm::mat3{inlever})};
    if (Held.tight)
        return pull(Held, travel, gauge.turns() ? turnEnough : pullEnough / scaleOf(rest));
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

// the lever stays in the hand while the hand is closed and the control is in the cab, with the ends it has now
void cab_hands::keepGrip(hand_state &Hand)
{
    // the ends of a knob are a position from where it is
    auto const entry{std::ranges::find_if(graspables, [&Hand](graspable const &Entry) { return Entry.lever.gauge == Hand.grip->lever.gauge; })};
    if ((false == (Hand.closed || (Hand.grip->tight && Hand.pinched))) || (entry == graspables.end()))
    {
        letGo(Hand);
        return;
    }
    Hand.grip->lever.low = entry->lever.low;
    Hand.grip->lever.high = entry->lever.high;
}

// the lever in the hand, or the one the hand can take
// Closes, Pinches: it closed, or its thumb and index finger did, in this frame
void cab_hands::updateGrip(std::size_t const Hand, hand const &Input, bool const Closes, bool const Pinches, state &Output)
{
    auto &hand{hands[Hand]};
    auto const pose{toCab * Input.pose};
    glm::vec3 const fingers{toCab * glm::vec4{Input.fingers, 1.f}};
    if (hand.grip)
        keepGrip(hand);
    if (false == hand.grip.has_value())
    {
        auto const found{nearest(glm::vec3{pose[3]}, fingers)};
        Output.atLever = found && (false == graspables[found->lever].tight);
        auto const *part{Output.atLever ? graspables[found->lever].lever.gauge->SubModel : nullptr};
        if ((part != nullptr) && (part != hand.reached))
            Output.buzz = 0.15f;
        hand.reached = part;
        if ((false == found.has_value()) || (false == (Closes || (Pinches && graspables[found->lever].tight))))
            return;
        auto const &lever{graspables[found->lever].lever};
        if (auto &other{hands[1 - Hand]}; other.grip && (other.grip->lever.gauge == lever.gauge))
            other.grip.reset();
        take(Hand, *found, pose, fingers);
        Output.buzz = 0.4f;
    }
    if (move(*hand.grip, pose))
    {
        Output.buzz = 0.6f;
        hand.grip->around = wrap(Hand, *hand.grip, pose);
    }
    glm::vec3 const atlever{frameOf(*hand.grip->lever.gauge) * glm::vec4{hand.grip->place, 1.f}};
    glm::vec3 const place{pose * glm::vec4{hand.grip->at, 1.f}};
    if (glm::distance(atlever, place) > (hand.grip->tight ? tightSlip : slip))
    {
        letGo(hand);
        return;
    }
    Output.holds = true;
    Output.atLever = true;
    Output.around = hand.grip->around;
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
    auto const throws{(gauge.turns() || longSlide(gauge)) && (glm::length(axis) > 1e-5f)};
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
    return {Control, Part, grows, throws, hand_push::way{Place, glm::normalize(axis), throws, throws ? throwDepth : pressDepth}};
}

// whether what touches the control at Surface, from the side Inwards goes away from (in its frame), can push it. a knob is pushed only
// by its arm from the side, and a blind by its edge: a finger which goes over them doesn't take them along
bool cab_hands::pushedAside(pushable const &Control, shape const &Shape, glm::vec3 const &Surface, glm::vec3 const &Inwards)
{
    auto const slides{longSlide(*Control.gauge)};
    if ((false == slides) && (false == (Control.gauge->turns() && Shape.aboutAxis)))
        return true;
    auto const along{slides ? glm::vec3{0.f, 0.f, 1.f} : glm::cross(glm::vec3{0.f, 1.f, 0.f}, Surface)};
    auto const length{glm::length(along) * glm::length(Inwards)};
    constexpr float straight{0.7f};
    return (length > 0.f) && (std::abs(glm::dot(along, Inwards)) > straight * length);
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
            auto const distance{glm::distance(surface, point) * scale};
            if ((distance >= nearest) || (false == pushedAside(control, shape, surface, surface - point)))
                continue;
            if (auto const [a, b, c]{inCab(control.frame, shape.triangles, corner)}; false == hand_push::InFront(Place, a, b, c))
                continue;
            nearest = distance;
            Hand.pushed.emplace(touched(control, Part, Place, surface));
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
    auto const &binding{Touch.control.binding};
    hand_push::control const control{gauge->is_push(), (gauge->is_push() && gauge->is_toggle()) || (binding.secondary != user_command::none), false == Touch.overs, gauge->GetDesiredValue() > 0.5f};
    using enum hand_push::outcome;
    switch (hand_push::Push(control, Touch.grows == (Touch.way.Pushed() > 0)))
    {
    case first:
        Touch.command = binding.primary;
        break;
    case second:
        Touch.command = binding.secondary;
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

// whether a finger stopped at Place is still at the screen it touched, rather than beside it
bool cab_hands::atScreen(screen_touch const &Touch, glm::vec3 const &Place) const
{
    auto const screen{std::ranges::find(screens, Touch.touches, &screen::touches)};
    if (screen == screens.end())
        return false;
    constexpr float around{0.03f}; // m
    auto const scale{scaleOf(screen->frame)};
    glm::vec3 const point{glm::inverse(screen->frame) * glm::vec4{Place, 1.f}};
    auto const &triangles{screen->triangles};
    for (std::size_t corner = 0; corner + 2 < triangles.size(); corner += 3)
    {
        if (glm::distance(lever_grip::Nearest(point, triangles[corner], triangles[corner + 1], triangles[corner + 2]), point) * scale < around)
            return true;
    }
    return false;
}

// the screen under a finger at Place, with the place touched in its texture
std::optional<cab_hands::screen_touch> cab_hands::screenAt(std::size_t const Part, glm::vec3 const &Place) const
{
    auto closest{pushingParts[Part].radius};
    std::optional<screen_touch> found;
    for (auto const &screen : screens)
    {
        auto const scale{scaleOf(screen.frame)};
        glm::vec3 const point{glm::inverse(screen.frame) * glm::vec4{Place, 1.f}};
        for (std::size_t corner = 0; corner + 2 < screen.triangles.size(); corner += 3)
        {
            auto const &a{screen.triangles[corner]};
            auto const &b{screen.triangles[corner + 1]};
            auto const &c{screen.triangles[corner + 2]};
            auto const surface{lever_grip::Nearest(point, a, b, c)};
            auto const normal{glm::cross(b - a, c - a)};
            auto const area{glm::dot(normal, normal)};
            auto const distance{glm::distance(surface, point) * scale};
            if ((distance >= closest) || (area <= 0.f))
                continue;
            auto const [first, next, last]{inCab(screen.frame, screen.triangles, corner)};
            if (false == hand_push::InFront(Place, first, next, last))
                continue;
            closest = distance;
            // the shares of the corners at the place
            auto const second{glm::dot(glm::cross(surface - a, c - a), normal) / area};
            auto const third{glm::dot(glm::cross(b - a, surface - a), normal) / area};
            auto const &places{screen.places};
            auto const inwards{-glm::normalize(hand_push::Outwards(first, next, last))};
            constexpr float tapDepth{0.002f}; // m
            found.emplace(screen.touches, Part, places[corner] * (1.f - second - third) + places[corner + 1] * second + places[corner + 2] * third,
                          hand_push::way{Place, inwards, false, tapDepth});
        }
    }
    return found;
}

// a finger at a screen: true when there's one. a tap is a touch, the finger has to go away before the next one
bool cab_hands::updateScreen(hand_state &Hand, hand_parts const &Before, hand_parts const &Parts, hand_shape const Shape, state &Output) const
{
    for (std::size_t i = 0; (i < tipCount * samples) && (false == Hand.onScreen.has_value()); ++i)
    {
        if (auto const tip{i / samples}; pushes(tip, Shape))
            Hand.onScreen = screenAt(tip, onWay(Before[tip], Parts[tip], i % samples));
    }
    if (false == Hand.onScreen.has_value())
        return false;
    auto &touch{*Hand.onScreen};
    if (touch.way.Move(Parts[touch.part]) && (touch.way.Pushed() != 0))
    {
        touch.touches->push_back(touch.place);
        Output.buzz = 0.3f;
    }
    if (touch.way.Away() || (false == atScreen(touch, Parts[touch.part] + touch.way.Stop())))
        Hand.onScreen.reset();
    else
        Output.shift = glm::inverse(glm::mat3{toCab}) * touch.way.Stop();
    return true;
}

void cab_hands::updatePush(hand_state &Hand, hand const &Input, state &Output)
{
    static_assert(pushingParts.size() == partCount);
    hand_parts parts;
    for (std::size_t part = 0; part < parts.size(); ++part)
        parts[part] = glm::vec3{toCab * glm::vec4{Input.joints[pushingParts[part].joint], 1.f}};
    auto const before{std::exchange(Hand.parts, parts).value_or(parts)};
    if ((false == Hand.pushed.has_value()) && updateScreen(Hand, before, parts, Input.shape, Output))
        return;

    if (false == Hand.pushed.has_value())
    {
        auto found{false};
        for (std::size_t i = 0; i < parts.size() * samples; ++i)
        {
            auto const part{i / samples};
            found = pushes(part, Input.shape) && touches(Hand, part, onWay(before[part], parts[part], i % samples));
            if (found)
                break;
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

void cab_hands::Release()
{
    for (auto &hand : hands)
    {
        letGo(hand);
        endPush(hand);
        hand = {};
    }
}

std::array<cab_hands::state, 2> cab_hands::Update(std::array<hand, 2> const &Hands)
{
    std::array<state, 2> result;
    if (false == enterCab())
    {
        // what works while it's held, such as the horn, would go on without the hand
        Release();
        cab = nullptr;
        return result;
    }
    listControls();
    listScreens();
    for (std::size_t i = 0; i < Hands.size(); ++i)
    {
        auto const &input{Hands[i]};
        auto &hand{hands[i]};
        auto const wasclosed{hand.closed};
        auto const waspinched{hand.pinched};
        hand.closed = input.tracked && (input.closed > (wasclosed ? opening : closing));
        hand.pinched = input.tracked && (input.pinched > (waspinched ? opening : closing));
        if (false == input.tracked)
        {
            letGo(hand);
            endPush(hand);
            hand.reached = nullptr;
            hand.parts.reset();
            hand.onScreen.reset();
            continue;
        }
        updateGrip(i, input, hand.closed && (false == wasclosed), hand.pinched && (false == waspinched), result[i]);
        if (hand.grip)
        {
            // it's busy with the lever
            endPush(hand);
            hand.parts.reset();
            hand.onScreen.reset();
            continue;
        }
        updatePush(hand, input, result[i]);
    }
    return result;
}
