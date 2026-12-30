#include "stdafx.h"
#include "doctest.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <regex>
#include <string>

// the sounds of the cab with no place of their own in the .mmd get one in the cab (TTrain::placeCabSounds()); a sound left out of
// its list is heard from the middle of the vehicle, as the four of the ETCS were. the files are read as text, as the function
// needs the whole of the simulator to link

namespace
{

namespace fs = std::filesystem;

std::string textOf(std::string const &File)
{
	std::ifstream input{(fs::path{EU07_GAME_DATA} / ".." / File).lexically_normal(), std::ios::binary};
	REQUIRE(input.is_open());
	return {std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
}

} // namespace

TEST_CASE("cab: each sound of the cab gets a place in it")
{
	auto const header{textOf("vehicle/Train.h")};
	auto const setup{textOf("vehicle/cab/setup.cpp")};
	auto const from{setup.find("void TTrain::placeCabSounds(")};
	REQUIRE(from != std::string::npos);
	auto const to{setup.find("\n}", from)};
	REQUIRE(to != std::string::npos);
	auto const places{setup.substr(from, to - from)};

	std::regex const sound{R"(std::optional<sound_source>\s+(\w+)\s*;)"};
	auto count{0};
	for (std::sregex_iterator match{header.begin(), header.end(), sound}, end; match != end; ++match)
	{
		auto const name{(*match)[1].str()};
		++count;
		if (name == "rsBrake")
			continue; // the brake blocks are under the vehicle, not in the cab
		CAPTURE(name);
		CHECK(places.find("{" + name + ",") != std::string::npos);
	}
	REQUIRE(count > 20); // the header is read as it's meant to be
}
