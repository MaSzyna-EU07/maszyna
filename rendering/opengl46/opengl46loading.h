/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main window lent to the thread of the loading screen (gfx::loading_canvas): the thread draws in it with a context of its own,
// that of a hidden window, and the context of the renderer draws to the hidden window meanwhile. glfw ties a context to its window,
// so the two are put together with the functions of the system it uses itself (wgl, glx, egl)

#pragma once

#include "rendering/common/loadingcanvas.h"

#include <memory>

struct GLFWwindow;

namespace gl46
{

// main thread. returns: nothing where the window can't be lent
std::unique_ptr<gfx::loading_canvas> LendWindow(GLFWwindow *Window);
// whether the window is lent now; main thread
bool IsLent(GLFWwindow const *Window);
// glfwMakeContextCurrent() for the renderer: the context of a window lent draws to the hidden window; main thread
void MakeContextCurrent(GLFWwindow *Window);
// whether MakeContextCurrent() of the window would change nothing; glfw doesn't know of the context of a window lent; main thread
bool IsCurrent(GLFWwindow const *Window);

} // namespace gl46
