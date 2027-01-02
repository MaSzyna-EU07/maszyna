/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "hardware/registry/hardware_symbol_registry.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace hardware
{

symbol_registry const &symbol_registry::instance()
{
	static symbol_registry const registry;
	return registry;
}

std::size_t symbol_registry::find( std::string_view const Name ) const
{
	auto const lookup = m_index.find( Name );
	return ( lookup != m_index.end() ? lookup->second : npos );
}

symbol_registry::symbol_registry()
{
	auto const &states = state_registry::instance().entries();
	m_entries.reserve( states.size() + command_registry::instance().entries().size() );

	for( std::size_t index = 0; index < states.size(); ++index )
	{
		auto const &state = states[ index ];
		symbol_descriptor descriptor;
		descriptor.name = "state." + state.name;
		descriptor.kind = symbol_kind::state;
		descriptor.type = state.type;
		descriptor.access = access_read;
		descriptor.unit = state.unit;
		descriptor.minimum = state.minimum;
		descriptor.maximum = state.maximum;
		descriptor.source_index = index;
		m_index.try_emplace( descriptor.name, m_entries.size() );
		m_entries.emplace_back( std::move( descriptor ) );
	}

	auto const &commands = command_registry::instance().entries();
	for( std::size_t index = 0; index < commands.size(); ++index )
	{
		auto const &command = commands[ index ];
		symbol_descriptor descriptor;
		descriptor.name = "command." + command.name;
		descriptor.kind = symbol_kind::command;
		descriptor.type = command.parameter_type;
		descriptor.access = access_write;
		descriptor.minimum = command.minimum;
		descriptor.maximum = command.maximum;
		descriptor.source_index = index;
		m_index.try_emplace( descriptor.name, m_entries.size() );
		m_entries.emplace_back( std::move( descriptor ) );
	}
}

symbol_value to_symbol_value( state_value const &Value )
{
	using enum value_type;
	switch( Value.type )
	{
		case boolean:
			return Value.numeric != 0.0;
		case float32:
		case float64:
			return static_cast<float>( Value.numeric );
		case utf8_string:
			return Value.text;
		default:
			return static_cast<std::int32_t>( std::clamp<double>( Value.numeric, std::numeric_limits<std::int32_t>::min(), std::numeric_limits<std::int32_t>::max() ) );
	}
}

std::optional<double> command_parameter( command_descriptor const &Command, symbol_value const &Value )
{
	// all of the commands take a float so far
	auto const *number = std::get_if<float>( &Value );
	if( ( number == nullptr ) || ( false == std::isfinite( *number ) ) || ( Command.continuous && ( false == command_range( Command ).contains( *number ) ) ) )
	{
		return std::nullopt;
	}
	return *number;
}

std::string_view type_name( value_type const Type )
{
	return type_name( to_symbol_value( { .type = Type } ) );
}

std::string_view type_name( symbol_value const &Value )
{
	constexpr std::array<std::string_view, std::variant_size_v<symbol_value>> names { "boolean", "integer", "float", "string" };
	return names[ Value.index() ];
}

} // namespace hardware
