#pragma once
#include <span>
#include <string>

class headtrack
{
    int joy_id = -1;
    std::string reported; // the joysticks there when none was the one of the settings, logged once until others are plugged in

    void find_joy();
    float get_axis(std::span<float const> data, int axis, float mul) const;

public:
    headtrack();

    void update();
};
