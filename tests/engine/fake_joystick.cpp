// stand-ins for what glfw tells of the joysticks

#include "stdafx.h"
#include "fake_joystick.h"

test::Joystick &test::joystick()
{
	static Joystick joystick;
	return joystick;
}

char const *glfwGetJoystickName(int const)
{
	return test::joystick().name.empty() ? nullptr : test::joystick().name.c_str();
}

float const *glfwGetJoystickAxes(int const, int *count)
{
	*count = static_cast<int>(test::joystick().axes.size());
	return test::joystick().axes.data();
}

unsigned char const *glfwGetJoystickButtons(int const, int *count)
{
	*count = static_cast<int>(test::joystick().buttons.size());
	return test::joystick().buttons.data();
}
