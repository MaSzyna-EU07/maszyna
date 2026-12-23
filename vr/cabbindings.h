#pragma once

#include "input/command.h"

#include <string>

// what a control of the cab does when it's worked in vr: the first way (the trigger, or pushed the way its value grows) and the second.
// none where it has no such command
struct cab_binding
{
    user_command primary{user_command::none};
    user_command secondary{user_command::none};
};

// by the label of the control in the definition of the cab: what the mouse does with it (drivermouse_input::bindings())
cab_binding CabBindings(std::string const &Label);
