/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what the files of opengl46_renderer share and nothing outside it needs

#pragma once

struct GLFWwindow;

// size of the square target of the picking of controls and nodes, in pixels
int constexpr EU07_PICKBUFFERSIZE{ 1024 };

namespace gl46
{

// makes the context of a window current. what is bound is tracked for the thread while each context has bindings of its own: with the
// ones of the last context taken for those of this one the binds would be left out, and the first draw in it would read from nowhere
void SwitchContext(GLFWwindow *Window);

} // namespace gl46
