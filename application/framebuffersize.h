/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#ifdef __APPLE__
#include "application/macoswindow.h"
#endif

#include <GLFW/glfw3.h>

// the size of the framebuffer of a window. on macOS the game may set the scale of its layer (gfx.retina no, a resolution of its
// own in full screen), which glfwGetFramebufferSize() doesn't report: it gives the pixels of the screen whatever the scale
inline void GetFramebufferSize(GLFWwindow *Window, int *Width, int *Height)
{
#ifdef __APPLE__
	macos::GetFramebufferSize(Window, Width, Height);
#else
	glfwGetFramebufferSize(Window, Width, Height);
#endif
}
