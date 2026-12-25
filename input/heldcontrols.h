/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the controls of a cab which their commands hold: a control which springs back (physics/components/springreturn.h) does so
// once no command holds it. A key and a lever dragged with the mouse hold theirs from the press to the release; a notch of
// the mouse wheel is a press which no release follows, and says so

#pragma once

#include "input/command.h"

namespace input
{

// param2 of the press of a notch of the mouse wheel, for the commands of HeldControlOf() only, none of which reads its
// param2: the control is moved and let go at once
inline constexpr double pressWithoutRelease{1.0};

enum class HeldControl
{
	none,
	masterController,
	trainBrake,
	independentBrake
};

// the control the command holds while it is pressed
constexpr HeldControl HeldControlOf(user_command const command)
{
	switch (command)
	{
		using enum user_command;
	case mastercontrollerincrease:
	case mastercontrollerincreasefast:
	case mastercontrollerdecrease:
	case mastercontrollerdecreasefast:
	case mastercontrollerset:
		return HeldControl::masterController;
	case trainbrakeincrease:
	case trainbrakedecrease:
	case trainbrakeset:
	case trainbrakecharging:
	case trainbrakerelease:
	case trainbrakefirstservice:
	case trainbrakeservice:
	case trainbrakefullservice:
	case trainbrakehandleoff:
	case trainbrakeemergency:
		return HeldControl::trainBrake;
	case independentbrakeincrease:
	case independentbrakeincreasefast:
	case independentbrakedecrease:
	case independentbrakedecreasefast:
	case independentbrakeset:
		return HeldControl::independentBrake;
	default:
		return HeldControl::none;
	}
}

// what a command does to the hold of its control
enum class Hold
{
	held, // pressed or repeated: held until the command is let go
	letGo, // the command let go
	notch // moved by a press no release follows: let go from now, unless another command holds the control
};

// that of a command of one of the controls of HeldControlOf(), by its action (GLFW_PRESS, GLFW_REPEAT or GLFW_RELEASE) and
// its param2
constexpr Hold HoldOf(int const action, double const param2)
{
	if (action == GLFW_RELEASE)
	{
		return Hold::letGo;
	}
	return action == GLFW_PRESS && param2 == pressWithoutRelease ? Hold::notch : Hold::held;
}

// the hold of a control after a command of its own: whether a command holds it, and whether it was let go just now, its
// time to spring back counting from here
struct HoldAfter
{
	bool held;
	bool letGoNow;
};

constexpr HoldAfter AfterCommand(Hold const hold, bool const wasHeld)
{
	switch (hold)
	{
	case Hold::held:
		return {true, false};
	case Hold::letGo:
		return {false, false};
	case Hold::notch:
		// a notch while a key holds the control leaves it to the key
		return {wasHeld, false == wasHeld};
	}
	return {wasHeld, false};
}

// param2 of the press of a notch of the mouse wheel bound to the command
constexpr double NotchParam2(user_command const command)
{
	return HeldControlOf(command) != HeldControl::none ? pressWithoutRelease : 0.0;
}

} // namespace input
