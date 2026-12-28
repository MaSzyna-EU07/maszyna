#pragma once

#include "vehicle/cablever.h"
#include "vehicle/handpush.h"
#include "vehicle/levergrip.h"
#include "vr/cabbindings.h"
#include "vr/handpose.h"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <array>
#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>

class TSubModel;
class TModel3d;
class TGauge;

// the hands of the player at the controls of the cab (vr): a hand which closes at a lever takes it, the lever goes after it, through its
// steps, till the hand opens. the buttons and the switches are worked by what touches them and goes on: a finger, a palm or a fist
class cab_hands
{
public:
    // a hand, in the space of the headset
    struct hand
    {
        bool tracked{false};
        glm::mat4 pose{1.f}; // the middle of the closed hand
        float closed{0.f}; // from 0 to 1
        float pinched{0.f}; // the same for the thumb and the index finger alone
        glm::vec3 fingers{0.f}; // where they meet
        hand_joints joints{};
        hand_shape shape{hand_shape::other};
    };
    struct state
    {
        bool holds{false};
        bool atLever{false}; // a lever is within its reach
        // where the hand is drawn, from where it is: a lever doesn't let go of it between its steps, nor past its ends
        glm::vec3 shift{0.f};
        float buzz{0.f}; // the controller shakes this much for a moment, from 0 to 1
        std::optional<finger_bends> around; // how the fingers lie around what it holds
    };

    std::array<state, 2> Update(std::array<hand, 2> const &Hands);
    // lets go of everything the hands hold and push
    void Release();

private:
    // a lever in the hand
    struct held
    {
        cab_lever lever;
        bool tight; // a knob, a switch or a blind (graspable)
        glm::vec3 at; // where the hand holds it, in the axes of the hand
        lever_grip::drag drag;
        glm::vec3 place; // the place it's held by, in its moving frame
        float start; // what it showed when it was taken
        finger_bends around; // how the fingers lie on it
        float value; // of its gauge, as asked for last
        double asked; // when
    };
    struct reach
    {
        std::size_t lever{0};
        float distance{0.f}; // m
        glm::vec3 place{0.f};
        bool byFingers{false};
    };
    // a control which can be taken. tight: a knob, a switch or a blind, taken from close by and pulled to its next position
    struct graspable
    {
        cab_lever lever;
        bool tight{false};
    };
    // a control which can be pushed
    struct pushable
    {
        TGauge const *gauge;
        cab_binding binding;
        // where it is in this frame, and the ball around it in the cab
        glm::mat4 frame{1.f};
        glm::vec3 centre{0.f};
        float radius{0.f};
    };
    // a control a part of the hand touches
    struct touch
    {
        pushable control;
        std::size_t part;
        bool grows; // the axis of the way is the one its value grows along
        bool overs; // it goes over to its other side, rather than in and out
        hand_push::way way;
        user_command command{user_command::none}; // worked by it now
    };
    // of a submodel: its triangles in its moving frame, a ball around them, and where the frame is at rest
    struct shape
    {
        glm::mat4 rest{1.f};
        std::vector<glm::vec3> triangles;
        glm::vec3 centre{0.f};
        float radius{0.f};
        bool aboutAxis{false}; // it lies around its y axis, as a knob does, rather than sticks out from it
    };
    // a screen of a script which takes touches, with the places of its corners in its texture
    struct screen
    {
        glm::mat4 frame{1.f};
        std::vector<glm::vec3> triangles;
        std::vector<glm::vec2> places;
        std::shared_ptr<std::vector<glm::vec2>> touches;
    };
    struct screen_touch
    {
        std::shared_ptr<std::vector<glm::vec2>> touches;
        std::size_t part;
        glm::vec2 place;
        hand_push::way way;
    };
    static constexpr std::size_t partCount{14};
    static constexpr std::size_t tipCount{5}; // the first of them
    using hand_parts = std::array<glm::vec3, partCount>;
    struct hand_state
    {
        std::optional<held> grip;
        std::optional<touch> pushed;
        std::optional<hand_parts> parts; // where they were
        std::optional<screen_touch> onScreen;
        bool closed{false};
        bool pinched{false};
        TSubModel const *reached{nullptr};
    };

    bool enterCab();
    void listControls();
    void listControl(TGauge const &Gauge, cab_binding const &Binding);
    shape const &shapeOf(TGauge const &Gauge);
    glm::mat4 frameOf(TGauge const &Gauge);
    void listScreens();
    bool longSlide(TGauge const &Gauge);
    std::optional<reach> nearest(glm::vec3 const &Hand, glm::vec3 const &Fingers);
    void take(std::size_t Hand, reach const &Reach, glm::mat4 const &Pose, glm::vec3 const &Fingers);
    finger_bends wrap(std::size_t Hand, held const &Held, glm::mat4 const &Pose);
    bool move(held &Held, glm::mat4 const &Pose);
    void keepGrip(hand_state &Hand);
    void updateGrip(std::size_t Hand, hand const &Input, bool Closes, bool Pinches, state &Output);
    bool updateScreen(hand_state &Hand, hand_parts const &Before, hand_parts const &Parts, hand_shape Shape, state &Output) const;
    bool atScreen(screen_touch const &Touch, glm::vec3 const &Place) const;
    std::optional<screen_touch> screenAt(std::size_t Part, glm::vec3 const &Place) const;
    void updatePush(hand_state &Hand, hand const &Input, state &Output);
    bool touches(hand_state &Hand, std::size_t Part, glm::vec3 const &Place);
    touch touched(pushable const &Control, std::size_t Part, glm::vec3 const &Place, glm::vec3 const &Surface);
    static bool pull(held &Held, float Travel, float Enough);
    bool pushedAside(pushable const &Control, shape const &Shape, glm::vec3 const &Surface, glm::vec3 const &Inwards);
    static void push(touch &Touch);
    static void endPush(hand_state &Hand);
    static void set(held &Held, float Value, int Steps);
    static void letGo(hand_state &Hand);

    std::array<hand_state, 2> hands;
    glm::mat4 toCab{1.f}; // from the space of the headset to that of the model of the cab
    TModel3d const *cab{nullptr};
    std::unordered_map<TSubModel const *, shape> shapes;
    std::vector<graspable> graspables;
    std::vector<pushable> pushables;
    std::vector<screen> screens;
    double screensListed{-1.0};
};
