/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what the server says, in the language of the player: the texts the game, its lobby and the panel of the administrators share

#pragma once

#include <format>
#include <string>
#include <string_view>

#include "network/mp_protocol.h"
#include "utilities/translation.h"

namespace network
{

// the translated text with the values put in. a translation with a placeholder the text doesn't have leaves the English one
template <typename... Values> std::string FormatText(char const *english, Values const &...values)
{
	try
	{
		return std::vformat(STR(english), std::make_format_args(values...));
	}
	catch (std::format_error const &)
	{
		return std::vformat(english, std::make_format_args(values...));
	}
}

// the text for the code of a message; empty for one not known here
std::string CodeText(std::string_view code);
// the text for the code of the message, else the one the server sent, else the fallback
std::string ReasonText(mp_server_message const &msg, std::string const &fallback);
// why the server refused a message, for the player
std::string RefusalText(mp_server_message const &msg);

} // namespace network
