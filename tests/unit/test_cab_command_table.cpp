#include "stdafx.h"
#include "doctest.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <regex>
#include <set>
#include <string>
#include <string_view>

// the table of the commands of the cab (vehicle/cab/commandtable.cpp): a command which has its handler in the cab but no entry in
// the table does nothing, with no word of it anywhere. occupiedcarcouplingdisconnectback was left out, so the rear coupler switch
// of a cab did nothing. the files are read as text, as the handlers need the whole of the simulator to link

namespace
{

namespace fs = std::filesystem;

std::string textOf(std::string const &File)
{
	std::ifstream input{(fs::path{EU07_GAME_DATA} / ".." / File).lexically_normal(), std::ios::binary};
	REQUIRE(input.is_open());
	return {std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
}

// the first group of the expression, of each place of the text it matches
std::set<std::string, std::less<>> namesIn(std::string_view const Text, std::string_view const Expression)
{
	std::regex const expression{Expression.begin(), Expression.end()};
	std::set<std::string, std::less<>> names;
	for (std::cregex_iterator match{Text.data(), Text.data() + Text.size(), expression}, end; match != end; ++match)
		names.insert((*match)[1].str());
	return names;
}

} // namespace

TEST_CASE("cab: each command with a handler in the cab is in the table of the commands")
{
	auto const handlers{namesIn(textOf("vehicle/Train.h"), R"(OnCommand_([a-z0-9_]+)\()")};
	// the names of the enumeration, one in a line. a handler of no command of its own is a helper of the others
	auto const commands{namesIn(textOf("input/command.h"), R"(\n\s*([a-z0-9_]+)\s*(?:=[^,\n]*)?,)")};
	auto const bound{namesIn(textOf("vehicle/cab/commandtable.cpp"), R"(\{\s*user_command::([a-z0-9_]+)\s*,)")};
	// the texts are read as they're meant to be
	REQUIRE(handlers.size() > 250);
	REQUIRE(commands.size() > 250);
	REQUIRE(bound.size() > 250);
	for (auto const &handler : handlers)
	{
		if (false == commands.contains(handler))
			continue;
		CAPTURE(handler);
		CHECK(bound.contains(handler));
	}
}
