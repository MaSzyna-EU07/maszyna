/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "hardware/registry/command_registry.h"

#include "audio/fmradio.h"
#include "physics/vehicle.h"
#include "simulation/simulation.h"
#include "vehicle/Train.h"

#include <algorithm>
#include <array>

namespace hardware
{

namespace
{

struct command_metadata
{
	user_command first;
	user_command last;
	std::optional<double> minimum;
	std::optional<double> maximum;
	bool released_with_device;
};

// the commands which carry an analogue value, one or a run of them; everything else is an event command
constexpr auto continuous_commands = std::to_array<command_metadata>( {
    // the last position is the one of the vehicle, see command_range()
    { user_command::mastercontrollerset, user_command::mastercontrollerset, 0.0, std::nullopt, false },
    { user_command::secondcontrollerset, user_command::secondcontrollerset, 0.0, std::nullopt, false },
    { user_command::jointcontrollerset, user_command::jointcontrollerset, 0.0, 1.0, false },
    { user_command::trainbrakeset, user_command::trainbrakeset, 0.0, 1.0, false },
    { user_command::independentbrakeset, user_command::independentbrakeset, 0.0, 1.0, false },
    { user_command::dynamicbrakecontrollerset, user_command::dynamicbrakecontrollerset, 0.0, 1.0, false },
    { user_command::radiovolumeset, user_command::radiovolumeset, 0.0, 1.0, false },
    { user_command::radiochannelset, user_command::radiochannelset, 1.0, 10.0, false },
    { user_command::fmradiovolumeset, user_command::fmradiovolumeset, 0.0, 1.0, true },
    { user_command::fmradiotuneset, user_command::fmradiotuneset, audio::EU07_FMRADIO_BANDSTART, audio::EU07_FMRADIO_BANDEND, true },
    { user_command::wiper1handleset, user_command::wiper4handleset, 0.0, 1.0, true },
    { user_command::wiper1reducerset, user_command::wiper4reducerset, 0.0, 1.0, true },
    { user_command::genericset0, user_command::genericset29, 0.0, 1.0, true },
} );

// what a cab has, commands next to each other in user_command. a new command isn't one of them until it's put here. left out are those of
// the simulator and the camera, and of the ones for a vehicle: the AI driver, the couplings, the pushing of the debug mode, and lightsset
// and etcsdmi, which take two values
struct command_run
{
	user_command first;
	user_command last;
};

constexpr auto cab_controls = std::to_array<command_run>( {
    { user_command::jointcontrollerset, user_command::modernlightdimmerincrease },
    { user_command::doortoggleleft, user_command::invertertoggle12 },
    { user_command::wiperswitchincrease, user_command::wiper4reducerset },
    { user_command::fmradiotoggle, user_command::gensetdisable },
    { user_command::emergencymotorstoggle, user_command::tempomatdisable },
} );

template <typename Run_>
bool holds( Run_ const &Run, user_command const Command )
{
	return ( Command >= Run.first ) && ( Command <= Run.last );
}

} // anonymous namespace

command_registry const &command_registry::instance()
{
	static command_registry const registry;
	return registry;
}

command_descriptor const *command_registry::find( std::string_view const Name ) const
{
	auto const lookup = m_index.find( Name );
	return ( lookup != m_index.end() ? &m_entries[ lookup->second ] : nullptr );
}

command_registry::command_registry()
{
	std::size_t commandid = 0;
	for( auto const &description : simulation::Commands_descriptions )
	{
		command_descriptor descriptor;
		descriptor.name = description.name;
		descriptor.command = static_cast<user_command>( commandid );
		descriptor.cab_control = ( description.target == command_target::vehicle )
		    && std::ranges::any_of( cab_controls, [ &descriptor ]( command_run const &Run ) { return holds( Run, descriptor.command ); } );
		if( auto const metadata = std::ranges::find_if( continuous_commands, [ &descriptor ]( command_metadata const &Entry ) { return holds( Entry, descriptor.command ); } );
		    metadata != continuous_commands.end() )
		{
			descriptor.continuous = true;
			descriptor.minimum = metadata->minimum;
			descriptor.maximum = metadata->maximum;
			descriptor.released_with_device = metadata->released_with_device;
		}
		m_index.try_emplace( descriptor.name, m_entries.size() );
		m_entries.emplace_back( std::move( descriptor ) );
		++commandid;
	}

	// protocol level alias: master controller driven with a 0...1 fraction of its range, the way
	// uart v1 does it in percentage mode. it maps onto the regular mastercontrollerset command
	auto const mastercontroller = m_index.find( "mastercontrollerset" );
	if( mastercontroller != m_index.end() )
	{
		command_descriptor descriptor;
		descriptor.name = "mastercontrollersetpercent";
		descriptor.command = m_entries[ mastercontroller->second ].command;
		descriptor.continuous = true;
		descriptor.released_with_device = false;
		descriptor.minimum = 0.0;
		descriptor.maximum = 1.0;
		descriptor.transform = command_transform::mastercontroller_percent;
		m_index.try_emplace( descriptor.name, m_entries.size() );
		m_entries.emplace_back( std::move( descriptor ) );
	}
}

value_range command_range( command_descriptor const &Command )
{
	value_range range { Command.minimum, Command.maximum };
	auto const *controlled = ( simulation::Train != nullptr ? simulation::Train->Controlled() : nullptr );
	if( ( controlled == nullptr ) || ( Command.transform != command_transform::none ) )
	{
		return range;
	}
	// the cab puts the controller at its end for what is over it, so a wrong number would be full power
	if( Command.command == user_command::mastercontrollerset )
	{
		range.maximum = controlled->MainCtrlPosNo + ( controlled->CoupledCtrl ? controlled->ScndCtrlPosNo() : 0 );
	}
	else if( Command.command == user_command::secondcontrollerset )
	{
		range.maximum = controlled->ScndCtrlPosNo();
	}
	return range;
}

} // namespace hardware
