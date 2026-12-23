/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>

namespace ui
{

// the text typed in the window below
using SessionPassword = std::array<char, 129>;

// the window asking for the password of the multiplayer session (--host), while the client waits for it; over the loading screen
// and over the simulation. Password: what's typed, kept by the caller between the frames and wiped once it's given
void RenderSessionLogin(SessionPassword &Password);

} // namespace ui
