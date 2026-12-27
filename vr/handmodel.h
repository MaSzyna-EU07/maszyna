#pragma once

#include "model/Model3d.h"
#include "vr/handpose.h"

#include <memory>
#include <vector>

// the hand drawn: a capsule for each bone
class hand_model
{
public:
    hand_model();
    // puts the bones at the joints
    void Place(hand_joints const &Joints) const;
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
