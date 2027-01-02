#include "stdafx.h"
#include "vr/cabbindings.h"
#include "input/drivermouseinput.h"

cab_binding CabBindings(std::string const &Label)
{
    using enum user_command;
    auto const [first, second]{drivermouse_input::bindings(Label)};
    // the mouse drags the controllers to a position, here they go a step at a time. the hands take them as levers (TTrain::Levers())
    switch (first)
    {
    case jointcontrollerset:
        return {};
    case mastercontrollerset:
        return {mastercontrollerincrease, mastercontrollerdecrease};
    case secondcontrollerset:
        return {secondcontrollerincrease, secondcontrollerdecrease};
    case dynamicbrakecontrollerset:
        return {dynamicbrakecontrollerincrease, dynamicbrakecontrollerdecrease};
    case trainbrakeset:
        return {trainbrakeincrease, trainbrakedecrease};
    case independentbrakeset:
        return {independentbrakeincrease, independentbrakedecrease};
    // the blinds are only for the mouse
    case blindset:
    case blindroll:
        return {};
    default:
        return {first, second};
    }
}
