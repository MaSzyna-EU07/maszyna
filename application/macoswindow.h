/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

struct GLFWwindow;

namespace macos
{

// the system's full screen (toggleFullScreen:, a Space of its own), which Game Mode and direct-to-display need: glfw's full screen
// is a window over the menu bar, which the system doesn't take for one
void EnterFullScreen(GLFWwindow *Window);

// the pixels the layers of the windows have for a point of the screen, set before they are made: the size the game draws at,
// which the system scales to the screen. 0, the default, leaves it to glfw: the backing scale of the screen
void SetFramebufferScale(float Scale);
// the scale is the game's (SetFramebufferScale()): the windows are made without GLFW_SCALE_FRAMEBUFFER, so that glfw keeps off it
bool HasFramebufferScale();
// the scale put on the layer of the window. after each glfwCreateWindowSurface(), which makes the layer anew
void ApplyFramebufferScale(GLFWwindow *Window);
// the size of the framebuffer of the window, as MoltenVK takes it from the layer (the bounds times the scale, rounded half to
// even). glfwGetFramebufferSize() reports the pixels of the screen whatever the scale of the layer
void GetFramebufferSize(GLFWwindow *Window, int *Width, int *Height);

} // namespace macos
