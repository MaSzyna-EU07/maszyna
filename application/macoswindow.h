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

} // namespace macos
