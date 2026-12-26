#include "stdafx.h"
#include "doctest.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

// the ignition key of a cab with a starter and a stop button (the SN61) turns by itself while the engine runs, and the turned key
// counts as the starter held down. the stop button left it turned, so the engine started again a moment after it was stopped. the
// file is read as text, as the commands of the cab need the whole of the simulator to link

TEST_CASE("cab: the command stopping the engine turns the ignition key back")
{
	std::ifstream input{(std::filesystem::path{EU07_GAME_DATA} / ".." / "vehicle/cab/powercommands.cpp").lexically_normal(), std::ios::binary};
	REQUIRE(input.is_open());
	std::string const text{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
	auto const begin{text.find("void TTrain::OnCommand_linebreakeropen(")};
	auto const end{text.find("void TTrain::OnCommand_linebreakerclose(")};
	REQUIRE(begin != std::string::npos);
	REQUIRE(end != std::string::npos);
	auto const command{text.substr(begin, end - begin)};
	auto const key{command.find("ggIgnitionKey.UpdateValue(0.0)")};
	REQUIRE(key != std::string::npos);
	// also when the state of the line breaker is open already, ahead of the return
	CHECK(key < command.find("m_linebreakerstate == linebreaker::state::open"));
}
