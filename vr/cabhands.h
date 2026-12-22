#pragma once

#include "vehicle/cablever.h"
#include "vehicle/handpush.h"
#include "vehicle/levergrip.h"
#include "vr/handmodel.h"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <array>
#include <optional>
#include <unordered_map>
#include <vector>

class TSubModel;
class TModel3d;
class TGauge;
struct cab_binding;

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
        hand_joints joints{};
    };
    struct state
    {
        bool holds{false};
        bool atLever{false}; // a lever is within its reach
        // where the hand is drawn, from where it is: a lever doesn't let go of it between its steps, nor past its ends
        glm::vec3 shift{0.f};
        float buzz{0.f}; // the controller shakes this much for a moment, from 0 to 1
    };

    std::array<state, 2> Update(std::array<hand, 2> const &Hands);

private:
    // a lever in the hand
    struct held
    {
        cab_lever lever;
        lever_grip::drag drag;
        glm::vec3 place; // the place it's held by, in its moving frame
        float start; // what it showed when it was taken
        float value; // of its gauge, as asked for last
        double asked; // when
    };
    struct reach
    {
        std::size_t lever{0};
        float distance{0.f}; // m
        glm::vec3 place{0.f};
    };
    // a control which can be taken; a knob or a switch only from close by
    struct graspable
    {
        cab_lever lever;
        bool tight{false};
    };
    // a control which can be pushed
    struct pushable
    {
        TGauge const *gauge;
        cab_binding const *binding;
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
    };
    static constexpr std::size_t partCount{14};
    using hand_parts = std::array<glm::vec3, partCount>;
    struct hand_state
    {
        std::optional<held> grip;
        std::optional<touch> pushed;
        std::optional<hand_parts> parts; // where they were
        bool closed{false};
        TSubModel const *reached{nullptr};
    };

    bool enterCab();
    void listControls();
    shape const &shapeOf(TGauge const &Gauge);
    glm::mat4 frameOf(TGauge const &Gauge);
    std::optional<reach> nearest(glm::vec3 const &Hand);
    void take(hand_state &Hand, cab_lever const &Lever, reach const &Reach, glm::mat4 const &Pose);
    bool move(held &Held, glm::mat4 const &Pose);
    void updateGrip(std::size_t Hand, hand const &Input, bool WasClosed, state &Output);
    void updatePush(hand_state &Hand, hand const &Input, state &Output);
    bool touches(hand_state &Hand, std::size_t Part, glm::vec3 const &Place);
    static touch touched(pushable const &Control, std::size_t Part, glm::vec3 const &Place, glm::vec3 const &Surface);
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
};
