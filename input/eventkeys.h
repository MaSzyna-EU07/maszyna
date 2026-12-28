/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the commands of the event keys (eventkey0..eventkey9, Shift with the digit unless the player binds them otherwise), which run the
// events keyctrl00..keyctrl09 of the scenery. The commands stay with the player who gave them: where one is given (command_relay::post())
// it's turned into the queueevent of its event, and only that goes on, to the other machines of a network game too. So the numbers of
// these commands never reach a game which may not know them, and one coming from another machine does nothing

#pragma once

#include "input/command.h"

#include <format>
#include <optional>
#include <string>

namespace input
{

// which of the event keys the Command is
constexpr std::optional<int> event_key(user_command const Command)
{
	auto const number{static_cast<int>(Command) - static_cast<int>(user_command::eventkey0)};
	return number >= 0 && number <= 9 ? std::optional{number} : std::nullopt;
}

// posts the event of the Key, with the arguments of command_relay::post(). Find gives a pointer to the name of an event the scenery has.
// nothing is posted for an event it doesn't have, for a key let go, nor while the simulation is paused
template <typename Find_, typename Post_> void press_event_key(int const Key, int const Action, bool const Paused, Find_ const &Find, Post_ const &Post)
{
	if (Action == GLFW_RELEASE || Paused)
	{
		return;
	}
	if (std::string const *name{Find(std::format("keyctrl{:02}", Key))}; name != nullptr)
	{
		Post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), name);
	}
}

} // namespace input
