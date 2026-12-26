/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "input/commandframe.h"

#include <algorithm>
#include <cstring>

namespace multiplayer {

std::optional<MessageFrame> ReadCommandFrame(std::span<char const> const Message)
{
	if (Message.size() < commandHeaderSize)
		return std::nullopt;

	MessageFrame frame{};
	std::memcpy(&frame, Message.data(), std::min(Message.size(), sizeof(frame)));
	return frame;
}

std::optional<std::string> ReadCommandText(std::span<char const> const Content, std::size_t const Offset)
{
	if (Offset >= Content.size())
		return std::nullopt;

	auto const text{Content.subspan(Offset + 1)};
	// unsigned: char is signed with some compilers
	std::size_t const length{static_cast<unsigned char>(Content[Offset])};
	if (length > text.size())
		return std::nullopt;

	return std::string(text.data(), length);
}

} // namespace multiplayer
