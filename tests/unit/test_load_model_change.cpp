#include "stdafx.h"
#include "doctest.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

// the model of the load changed with the kind of it (TDynamicObject::LoadUpdate()): the pieces of the new one are shown for the load
// the vehicle has. the file is read as text, as the function needs the models and the renderer to link

TEST_CASE("load: the pieces of a new load model are shown at once")
{
	std::ifstream input{(std::filesystem::path{EU07_GAME_DATA} / ".." / "vehicle/dynamic/load.cpp").lexically_normal(), std::ios::binary};
	REQUIRE(input.is_open());
	std::string const text{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
	auto const from{text.find("void TDynamicObject::LoadUpdate()")};
	REQUIRE(from != std::string::npos);
	auto const body{text.substr(from, text.find("\n}", from) - from)};
	auto const sections{body.find("update_load_sections();")};
	REQUIRE(sections != std::string::npos);
	CHECK(body.find("update_load_visibility();", sections) != std::string::npos);
}
