/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>

// another process of this program: the compiler the editor starts after a save (EditorSourceCompile), and the pass of --build-caches
// with world.terrain which writes the packages of the source (--world-source-only)
#ifdef _WIN32
using SelfProcess = void *;
#else
using SelfProcess = std::int64_t;
#endif

// starts this program with the arguments (after the program), with no window and with none of the files and sockets of this process;
// at a low priority with Lowpriority. nothing when it couldn't be started, with what the system said of it in Error, if anything
std::optional<SelfProcess> StartSelf(std::span<std::string const> Arguments, bool Lowpriority, std::string &Error);
// the exit code of the process once it ended, -1 when the system doesn't say it; nothing while it goes on, unless Wait, which waits
// for its end. the process is let go once its code is given
std::optional<int> SelfProcessEnded(SelfProcess Process, bool Wait);
// lets the process go on by itself
void ReleaseSelfProcess(SelfProcess Process);
