// who may give each command in a network game (input/commandrights.h). a new command has to be put there, or this fails

#include "stdafx.h"
#include "doctest.h"

#include "input/command.h"
#include "input/commandrights.h"

#include <cstddef>

namespace {

std::size_t number_of(command_rights::giver const Who) {
	std::size_t number{0};
	for (std::size_t index{0}; index < simulation::Commands_descriptions.size(); ++index)
		if (command_rights::given_by(static_cast<user_command>(index)) == Who)
			++number;
	return number;
}

} // namespace

TEST_CASE("command rights: each command is given to someone") {
	auto const &descriptions{simulation::Commands_descriptions};
	REQUIRE_FALSE(descriptions.empty());
	for (std::size_t index{0}; index < descriptions.size(); ++index) {
		CAPTURE(descriptions[index].name);
		CHECK(command_rights::given_by(static_cast<user_command>(index)) != command_rights::giver::unassigned);
	}
	CHECK(command_rights::given_by(user_command::none) == command_rights::giver::unassigned);
	CHECK_FALSE(command_rights::taken_from_joined(user_command::none));
}

TEST_CASE("command rights: the runs follow one another, with no command between them") {
	auto next{0};
	for (auto const &[first, last, who] : command_rights::runs) {
		CHECK(static_cast<int>(first) == next);
		CHECK(first <= last);
		next = static_cast<int>(last) + 1;
	}
	CHECK(static_cast<std::size_t>(next) == simulation::Commands_descriptions.size());
}

TEST_CASE("command rights: a command put between the others is noticed") {
	// it would belong to the run around it without a word. when this fails, see that the new command is where it should be in
	// input/commandrights.h, and only then change the number
	CHECK(number_of(command_rights::giver::everyone) == 450);
	CHECK(number_of(command_rights::giver::host) == 16);
	CHECK(number_of(command_rights::giver::local) == 22);
}

TEST_CASE("command rights: what is given to whom") {
	using enum user_command;
	for (auto const command : {setweather, settemperature, setdatetime, timejump, timejumpsmall, timejumplarge, queueevent, setlight, insertmodel, deletemodel, sendaicommand, spawntrainset, destroytrainset, debugtoggle, snapshotsave, quitsimulation}) {
		CAPTURE(static_cast<int>(command));
		CHECK(command_rights::given_by(command) == command_rights::giver::host);
		CHECK_FALSE(command_rights::taken_from_joined(command));
	}
	for (auto const command : {aidriverenable, aidriverdisable, mastercontrollerincrease, trainbrakeset, hornlowactivate, radiostopsend, nearestcarcouplingincrease, dooropenleft, entervehicle, resetconsist, repaircoupler, consistreleaser, dynamicmove, genericset29, gensetdisable, etcsdmi, tempomatdisable}) {
		CAPTURE(static_cast<int>(command));
		CHECK(command_rights::taken_from_joined(command));
	}
	// the pause goes one way for both of its commands
	CHECK(command_rights::given_by(pausetoggle) == command_rights::pause);
	CHECK(command_rights::given_by(focuspauseset) == command_rights::pause);
}

TEST_CASE("command rights: the commands of the camera stay on the machine of the player, the vehicle's are everyone's") {
	auto const &descriptions{simulation::Commands_descriptions};
	for (std::size_t index{0}; index < descriptions.size(); ++index) {
		CAPTURE(descriptions[index].name);
		auto const who{command_rights::given_by(static_cast<user_command>(index))};
		CHECK((descriptions[index].target == command_target::entity) == (who == command_rights::giver::local));
		if (descriptions[index].target == command_target::vehicle)
			CHECK(who == command_rights::giver::everyone);
	}
}
