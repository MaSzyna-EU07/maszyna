// the names, types and ranges of the hardware interfaces (hardware/registry/) are the ones published in docs/hardware-symbols.md

#include "stdafx.h"
#include "doctest.h"

#ifdef WITH_HARDWARE_PROTOCOL_V2

#include "hardware/registry/command_registry.h"
#include "hardware/registry/hardware_symbol_registry.h"

#include <algorithm>
#include <cstdint>
#include <format>
#include <fstream>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace
{

using hardware::symbol_kind;
using hardware::symbol_value;
using hardware::value_type;

std::string rangeOf(hardware::symbol_descriptor const &Symbol)
{
	if (Symbol.minimum.has_value() && Symbol.maximum.has_value())
	{
		return std::format("{} to {}", *Symbol.minimum, *Symbol.maximum);
	}
	return Symbol.minimum.has_value() ? std::format("from {}", *Symbol.minimum) : std::string{};
}

// the direction, the kind and whether MQTT offers it
std::string useOf(hardware::symbol_descriptor const &Symbol)
{
	if (Symbol.kind == symbol_kind::state)
	{
		return "from | state | yes";
	}
	auto const &command{hardware::command_registry::instance().entries()[Symbol.source_index]};
	auto const isOverMqtt{command.cab_control && command.transform == hardware::command_transform::none};
	return std::format("to | {} | {}", command.continuous ? "value" : "button", isOverMqtt ? "yes" : "no");
}

std::string rowOf(hardware::symbol_descriptor const &Symbol)
{
	return std::format("| `{}` | {} | {} | {} | {} |", Symbol.name, hardware::type_name(Symbol.type), Symbol.unit, rangeOf(Symbol), useOf(Symbol));
}

} // namespace

TEST_CASE("hardware symbols: the published table is the registry")
{
	std::vector<std::string> published;
	std::ifstream document{EU07_ENGINE_TESTS_DOCS "/hardware-symbols.md"};
	for (std::string line; std::getline(document, line);)
	{
		if (line.ends_with('\r'))
		{
			line.pop_back();
		}
		if (line.starts_with("| `"))
		{
			published.push_back(line);
		}
	}
	std::vector<std::string> made;
	// the rows as they should be, to be put into the document
	std::ofstream rows{EU07_ENGINE_TESTS_SCRATCH "/hardware-symbols.txt"};
	for (auto const &symbol : hardware::symbol_registry::instance().entries())
	{
		made.push_back(rowOf(symbol));
		rows << made.back() << '\n';
	}
	INFO("a name removed or changed, or another type, raises interface/version of MQTT; the rows as they are now: " EU07_ENGINE_TESTS_SCRATCH "/hardware-symbols.txt");
	CHECK(published.size() == made.size());
	for (std::size_t i = 0; i < std::min(published.size(), made.size()); ++i)
	{
		REQUIRE(published[i] == made[i]);
	}
}

TEST_CASE("hardware symbols: a value in the type of its symbol and back")
{
	CHECK(hardware::to_symbol_value({.type = value_type::boolean, .numeric = 1.0}) == symbol_value{true});
	CHECK(hardware::to_symbol_value({.type = value_type::uint32, .numeric = 86399999.0}) == symbol_value{86399999});
	CHECK(hardware::to_symbol_value({.type = value_type::uint32, .numeric = 4.0e9}) == symbol_value{std::numeric_limits<std::int32_t>::max()});
	CHECK(hardware::to_symbol_value({.type = value_type::float32, .numeric = 0.5}) == symbol_value{0.5f});
	CHECK(hardware::to_symbol_value({.type = value_type::utf8_string, .text = "x"}) == symbol_value{std::string{"x"}});

	auto const &brake{*hardware::command_registry::instance().find("trainbrakeset")};
	CHECK(hardware::command_parameter(brake, 0.5f) == 0.5);
	CHECK_FALSE(hardware::command_parameter(brake, 1.5f).has_value());
	CHECK_FALSE(hardware::command_parameter(brake, std::numeric_limits<float>::quiet_NaN()).has_value());
	CHECK_FALSE(hardware::command_parameter(brake, 1).has_value());
	CHECK_FALSE(hardware::command_parameter(brake, true).has_value());
	CHECK_FALSE(hardware::command_parameter(brake, std::string{"0.5"}).has_value());
}

#endif
