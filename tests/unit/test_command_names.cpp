#include "stdafx.h"
#include "doctest.h"
#include "input/command.h"

// the names the screens of the cab and the diagnostic channel find the commands by (simulation::commandMap). a command left out
// of them can't be sent from a screen, and nothing but the error log tells of it

TEST_CASE("commands: each one with a name is found by it") {
	auto const &descriptions{simulation::Commands_descriptions};
	REQUIRE_FALSE(descriptions.empty());
	for (std::size_t index = 0; index < descriptions.size(); ++index) {
		auto const &name{descriptions[index].name};
		CAPTURE(name);
		CHECK_FALSE(name.empty());
		auto const found{simulation::commandMap.find(name)};
		REQUIRE(found != simulation::commandMap.end());
		// a name given twice leads to the first command with it
		CHECK(static_cast<std::size_t>(found->second) == index);
	}
}

TEST_CASE("commands: the names which aren't in the list of the descriptions") {
	// the only one: trainsetmove under the name of its command
	CHECK(simulation::commandMap.size() == simulation::Commands_descriptions.size() + 1);
	CHECK(simulation::commandMap.at("dynamicmove") == user_command::dynamicmove);
	CHECK(simulation::commandMap.at("trainsetmove") == user_command::dynamicmove);
	// no command at all, nothing to send
	CHECK(simulation::commandMap.find("none") == simulation::commandMap.end());
}

TEST_CASE("commands: the descriptions stand in the order of the commands") {
	CHECK(simulation::commandMap.at("aidriverenable") == user_command::aidriverenable);
	CHECK(simulation::commandMap.at("aidriverdisable") == user_command::aidriverdisable);
	CHECK(simulation::commandMap.at("modernlightdimmerdecrease") == user_command::modernlightdimmerdecrease);
	CHECK(simulation::commandMap.at("modernlightdimmerincrease") == user_command::modernlightdimmerincrease);
	CHECK(simulation::commandMap.at("tempomatdisable") == user_command::tempomatdisable);
}
