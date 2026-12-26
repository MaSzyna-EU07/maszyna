#pragma once
#include <span>

class headtrack
{
    int joy_id = -1;

    void find_joy();
    float get_axis(std::span<float const> data, int axis, float mul) const;

public:
    headtrack();

    void update();
};
