/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "input/command.h"
#include "input/eventkeys.h"

#include "utilities/globalsimulation.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "simulation/simulation.h"
#include "vehicle/Train.h"
#include "world/Event.h"

namespace simulation {

command_queue Commands;

} // namespace simulation

void command_queue::update()
{
	double delta = Timer::GetDeltaTime();
	for (auto [activecommand, activerecipient] : m_active_continuous)
	{
		auto [queueiterator, queueinserted] = m_commands.try_emplace( activerecipient );
		// recipient stack was either located or created, so we can add to it quite safely
		queueiterator->second.emplace_back( activecommand, GLFW_REPEAT, 0.0, 0.0, delta, false, glm::vec3() ); // todo: improve
	}
}

// posts specified command for specified recipient
void
command_queue::push( command_data const &Command, uint32_t const Recipient ) {
	if (is_network_target(Recipient)) {
		auto [queueiterator, queueinserted] = m_intercept_queue.try_emplace(Recipient);
		queueiterator->second.emplace_back(Command);
	} else {
		push_direct(Command, Recipient);
	}
}

void command_queue::push_direct(const command_data &Command, const uint32_t Recipient) {
	if (auto const &desc = simulation::Commands_descriptions[ static_cast<std::size_t>( Command.command ) ]; desc.mode == command_mode::continuous)
	{
		if (Command.action == GLFW_PRESS)
			m_active_continuous.emplace(std::make_pair(Command.command, Recipient));
		else if (Command.action == GLFW_RELEASE)
			m_active_continuous.erase(std::make_pair(Command.command, Recipient));
		else if (Command.action == GLFW_REPEAT)
			return;
	}

	auto [queueiterator, queueinserted] = m_commands.try_emplace( Recipient );
	// recipient stack was either located or created, so we can add to it quite safely
	queueiterator->second.emplace_back( Command );
}

// retrieves oldest posted command for specified recipient, if any. returns: true on retrieval, false if there's nothing to retrieve
bool
command_queue::pop( command_data &Command, uint32_t const Recipient ) {

    auto lookup = m_commands.find( Recipient );
    if( lookup == m_commands.end() ) {
        // no command stack for this recipient, so no commands
        return false;
    }
    auto &commands = lookup->second;
    if( true == commands.empty() ) {

        return false;
    }
    // we have command stack with command(s) on it, retrieve and pop the first one
    Command = commands.front();
    commands.pop_front();

    return true;
}

bool command_queue::is_network_target(uint32_t const Recipient) const {

	if (const auto target = (command_target)(Recipient & ~0xffff); target == command_target::entity)
		return false;

	return true;
}

command_queue::commands_map command_queue::pop_intercept_queue() {
	commands_map map(m_intercept_queue);
	m_intercept_queue.clear();
	return map;
}

void command_queue::push_commands(const commands_map &commands) {
	for (auto const &[recipient, sequence] : commands)
		for (command_data const &data : sequence)
			push_direct(data, recipient);
}

void
command_relay::post(user_command const Command, double const Param1, double const Param2,
                     int const Action, uint16_t Recipient, glm::vec3 Position, const std::string *Payload) const {

    if( auto const eventkey { input::event_key( Command ) }; eventkey.has_value() ) {
        input::press_event_key(
            *eventkey, Action, Global.iPause != 0,
            []( std::string const &Name ) {
                auto const *event { simulation::Events.FindEvent( Name ) };
                return event != nullptr ? &event->name() : nullptr; },
            [this]( auto const &...Arguments ) { post( Arguments... ); } );
        return;
    }

    auto const &command = simulation::Commands_descriptions[ static_cast<std::size_t>( Command ) ];

	if (command.target == command_target::vehicle && Recipient == 0) {
		// default 0 recipient is currently controlled train
		if (simulation::Train == nullptr)
			return;
		Recipient = simulation::Train->id();
	}

    if( command.target == command_target::vehicle
     && true == FreeFlyModeFlag
     && false == DebugModeFlag && true == Global.RealisticControlMode ) {
        // in realistic control mode don't pass vehicle commands if the user isn't in one, unless we're in debug mode
        return;
    }

	if (Position == glm::vec3(0.0f))
		Position = Global.pCamera.Pos;

	uint32_t combined_recipient = static_cast<uint32_t>( command.target ) | Recipient;
	command_data commanddata({Command, Action, Param1, Param2, Timer::GetDeltaTime(), FreeFlyModeFlag, Position });
	if (Payload)
		commanddata.payload = *Payload;

	simulation::Commands.push(commanddata, combined_recipient);
}
