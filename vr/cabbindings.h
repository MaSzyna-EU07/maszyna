#pragma once

#include "input/command.h"

#include <string>

// what a control of the cab does when it's worked in vr: the first way (the trigger, or pushed the way its value grows) and the second
struct cab_binding
{
    user_command primary;
    user_command secondary;
};

// by the label of the control in the definition of the cab, null for one without
cab_binding const *CabBindings(std::string const &Label);
