#pragma once

#include <string>
#include <vector>

namespace test {

// the joystick glfw tells of: none without a name, and one which was pulled out has no axes and no buttons
struct Joystick
{
	std::string name;
	std::vector<float> axes;
	std::vector<unsigned char> buttons;
};
Joystick &joystick();

} // namespace test
