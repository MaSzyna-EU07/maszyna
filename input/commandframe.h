/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "input/messaging.h"

#include <cstddef>
#include <optional>
#include <span>
#include <string>

// The messages of the controlling program as they come: MessageFrame, sent only as far as it is filled. Kept apart from what the
// commands do (messaging.cpp), so it can be tested without a window and without the simulation.
namespace multiplayer {

// the bytes of a message before its content: the signature and the code of the command
inline constexpr std::size_t commandHeaderSize{offsetof(MessageFrame, cString)};

// the message put into a whole frame, zeros where it ended earlier; none if it hasn't even the header
std::optional<MessageFrame> ReadCommandFrame(std::span<char const> Message);

// the text at Offset of the content of a message (what follows the header): a byte with its length, then its characters; none if
// the length or the characters go beyond the content
std::optional<std::string> ReadCommandText(std::span<char const> Content, std::size_t Offset);

} // namespace multiplayer
