/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <variant>
#include <vector>

#include "hardware/protocol/protocol_defs.h"
#include "hardware/registry/command_registry.h"
#include "hardware/registry/state_registry.h"
#include "utilities/transparenthash.h"

// public symbol table of the hardware api
// merges the state and command registries into one namespace-prefixed list; devices refer to symbols
// by these names and receive short, session scoped handles in return

namespace hardware
{

struct symbol_descriptor
{
	// full public name, i.e. "state.velocity" or "command.trainbrakeset"
	std::string name;
	symbol_kind kind = symbol_kind::state;
	value_type type = value_type::float32;
	std::uint8_t access = access_read;
	std::string unit;
	std::optional<double> minimum;
	std::optional<double> maximum;
	// index into the registry the symbol originates from
	std::size_t source_index = 0;
};

class symbol_registry
{

public:
// types
	static constexpr std::size_t npos = std::numeric_limits<std::size_t>::max();

// methods
	static symbol_registry const &instance();

	std::vector<symbol_descriptor> const &entries() const { return m_entries; }
	// returns index of the symbol, or npos if the name isn't known
	std::size_t find( std::string_view const Name ) const;

private:
// methods
	symbol_registry();

// members
	std::vector<symbol_descriptor> m_entries;
	std::unordered_map<std::string, std::size_t, transparent_string_hash, std::equal_to<>> m_index;
};

// a value in the type of its symbol, for the interfaces which send it with the type: boolean, whole number, float, text
using symbol_value = std::variant<bool, std::int32_t, float, std::string>;

symbol_value to_symbol_value( state_value const &Value );
// what the command is posted with, none when the value is of another type than the command takes or is out of its range
std::optional<double> command_parameter( command_descriptor const &Command, symbol_value const &Value );
// the name of the type, as docs/hardware-symbols.md and the interfaces give it: boolean, integer, float, string
std::string_view type_name( value_type const Type );
std::string_view type_name( symbol_value const &Value );

} // namespace hardware
