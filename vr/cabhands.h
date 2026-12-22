#pragma once

#include "vehicle/cablever.h"
#include "vehicle/levergrip.h"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <array>
#include <optional>
#include <unordered_map>
#include <vector>

class TSubModel;
class TModel3d;

// the hands of the player at the levers of the cab (vr): a hand which closes at a lever takes it, the lever goes after it, through its
// steps, till the hand opens
class cab_hands
{
public:
    // a hand, in the space of the headset
    struct hand
    {
        bool tracked{false};
        glm::mat4 pose{1.f}; // the middle of the closed hand
        float closed{0.f}; // from 0 to 1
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
    struct hand_state
    {
        std::optional<held> grip;
        bool closed{false};
        TSubModel const *reached{nullptr};
    };

    bool enterCab();
    glm::mat4 restFrame(cab_lever const &Lever) const;
    std::vector<glm::vec3> const &shape(TSubModel *Part);
    std::optional<reach> nearest(std::vector<cab_lever> const &Levers, glm::vec3 const &Hand);
    void take(hand_state &Hand, cab_lever const &Lever, reach const &Reach, glm::mat4 const &Pose) const;
    bool move(held &Held, glm::mat4 const &Pose) const;
    static void set(held &Held, float Value, int Steps);
    static void letGo(hand_state &Hand);

    std::array<hand_state, 2> hands;
    glm::mat4 toCab{1.f}; // from the space of the headset to that of the model of the cab
    TModel3d const *cab{nullptr};
    // the triangles of the levers, in their moving frames
    std::unordered_map<TSubModel const *, std::vector<glm::vec3>> shapes;
};
