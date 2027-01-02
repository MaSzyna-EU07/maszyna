/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "hardware/protocol/protocol_defs.h"
#include "input/command.h"
#include "utilities/transparenthash.h"

// command namespace of the hardware api
// the list is generated from simulation::Commands_descriptions, with hardware metadata added on top,
// so that external devices never depend on the numeric values of the user_command enumeration

namespace hardware
{

// optional conversion applied to the value received from the device before the command is posted
enum class command_transform : std::uint8_t
{
	none = 0,
	// 0...1 fraction of the master controller range of the occupied vehicle
	mastercontroller_percent = 1
};

// what a value can be, both ends included; an end which isn't given isn't limited
struct value_range
{
	std::optional<double> minimum;
	std::optional<double> maximum;

	bool contains( double const Value ) const { return ( Value >= minimum.value_or( Value ) ) && ( Value <= maximum.value_or( Value ) ); }
};

struct command_descriptor
{
	// registry name without namespace prefix, i.e. "trainbrakeset" rather than "command.trainbrakeset"
	std::string name;
	user_command command = user_command::none;
	// true for the controls set to a value (CONTROL_SET), false for the ones pressed and let go
	bool continuous = false;
	// true for what a cab has, false for the commands of the simulator, the camera, the couplings and the like
	bool cab_control = false;
	// the protocol v2 lets it go when the device which pressed or set it is lost
	bool released_with_device = true;
	value_type parameter_type = value_type::float32;
	std::optional<double> minimum;
	std::optional<double> maximum;
	command_transform transform = command_transform::none;
};

class command_registry
{

public:
// methods
	static command_registry const &instance();

	std::vector<command_descriptor> const &entries() const { return m_entries; }
	command_descriptor const *find( std::string_view const Name ) const;

private:
// methods
	command_registry();

// members
	std::vector<command_descriptor> m_entries;
	std::unordered_map<std::string, std::size_t, transparent_string_hash, std::equal_to<>> m_index;
};

// the range of the command in the vehicle the player drives: the one of the registry, with the last position of its controllers
value_range command_range( command_descriptor const &Command );

} // namespace hardware
