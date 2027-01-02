/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <array>

#include "input/command.h"

// who may give a command in a network game. the host (the server) looks here before it takes the commands of a player who joined, so it
// holds whatever the command came from: a key, a window, a device or a screen of the cab. outside a network game nothing is asked
namespace command_rights
{

enum class giver
{
	unassigned, // left out of the table below: taken as the host's, and test_command_rights.cpp fails
	everyone, // driving the vehicles and working on the train
	host, // the weather, the date and time, the events of the scenery, the debug mode, the end of the game
	local // of the player's own machine (the camera), never sent to another one
};

// the pause is left to everyone for now: this is the one place to change that
inline constexpr giver pause{giver::everyone};

// commands next to each other in user_command, from the first to the last one
struct run
{
	user_command first;
	user_command last;
	giver who;
};

// every command, in the order of user_command. a new one goes at the end of both
inline constexpr std::array runs{
    run{user_command::aidriverenable, user_command::modernlightdimmerincrease, giver::everyone},
    run{user_command::viewturn, user_command::movedown, giver::local},
    run{user_command::nearestcarcouplingincrease, user_command::globalradiostop, giver::everyone},
    run{user_command::timejump, user_command::settemperature, giver::host},
    run{user_command::vehiclemoveforwards, user_command::vehicleboost, giver::everyone},
    run{user_command::debugtoggle, user_command::debugtoggle, giver::host},
    run{user_command::focuspauseset, user_command::pausetoggle, pause},
    run{user_command::entervehicle, user_command::consistreleaser, giver::everyone},
    // the events, and with them what else changes the scenery: the lamps of the signals and the obstacles of the map
    run{user_command::queueevent, user_command::deletemodel, giver::host},
    run{user_command::dynamicmove, user_command::pullalarmchain, giver::everyone},
    // the orders to the drivers of the AI, the trainsets put in and taken out, and the end of the game
    run{user_command::sendaicommand, user_command::quitsimulation, giver::host},
    run{user_command::wiperswitchincrease, user_command::gensetdisable, giver::everyone},
    run{user_command::flashlighttoggle, user_command::flashlighttoggle, giver::local},
    run{user_command::snapshotsave, user_command::snapshotsave, giver::host},
    run{user_command::etcsdmi, user_command::tempomatdisable, giver::everyone},
    run{user_command::eventkey0, user_command::eventkey9, giver::local},
    run{user_command::blindset, user_command::blindroll, giver::everyone},
    run{user_command::controllerpoweroff, user_command::controllerpoweroff, giver::everyone},
};

constexpr giver given_by(user_command const Command)
{
	auto const found{std::ranges::find_if(runs, [Command](run const &Run) { return Command >= Run.first && Command <= Run.last; })};
	return found != runs.end() ? found->who : giver::unassigned;
}

// whether the host takes the Command from a player who joined
constexpr bool taken_from_joined(user_command const Command)
{
	return given_by(Command) == giver::everyone;
}

} // namespace command_rights
