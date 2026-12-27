/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the program as the server of the multiplayer sessions (--host): no window, no scenery, only the console

#pragma once

#include <span>
#include <string>

namespace network::mp_server
{

// runs until it's told to end; returns the exit code of the program
int RunServerProgram(std::span<std::string const> arguments);

} // namespace network::mp_server
