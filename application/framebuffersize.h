/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/Globals.h"

#include <GLFW/glfw3.h>

// the size of the framebuffer of a window. on macOS with gfx.retina no it is the size in points: the window is made without
// GLFW_SCALE_FRAMEBUFFER, so its layer has the scale 1, but glfwGetFramebufferSize() reports the pixels of the screen whatever the
// hint (_glfwGetFramebufferSizeCocoa() takes the backing size of the view)
inline void GetFramebufferSize(GLFWwindow *Window, int *Width, int *Height)
{
#ifdef __APPLE__
	if (false == Global.gfxRetina)
	{
		glfwGetWindowSize(Window, Width, Height);
		return;
	}
#endif
	glfwGetFramebufferSize(Window, Width, Height);
}
