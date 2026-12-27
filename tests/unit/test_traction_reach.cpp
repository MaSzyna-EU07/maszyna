#include "stdafx.h"
#include "doctest.h"

#include "world/tractionreach.h"
#include "world/worldsourcebinary.h"

#include <cmath>
#include <cstring>
#include <filesystem>
#include <limits>
#include <random>
#include <string>
#include <system_error>
#include <vector>

// the file of the reach of the cells of the catenary of a scenario (world/tractionreach.h): the cells back as written, and a file with a
// value no load writes, of a newer layout, of another kind or broken refused, as a file of the folder may come from anywhere

namespace {

std::vector<traction_reach::Cell> const cells{{{-1234.5, 6.25, 98765.125}, 176.776695f}, {{0.0, -0.0, 1e-3}, 427.598f}, {{5e5, 0.0, -5e5}, 0.f}, {{-125.0, 0.0, -4875.0}, 2957220.75f}};
// the last as baltyk_km's text load has a cell reach: thousands of kilometres, from what the cell holds

// the fields of a file of the reach as written, to be broken by the test
std::string fields_of(std::string const &bytes)
{
	std::string fields;
	REQUIRE(world_source_binary::Unpack(bytes, world_cache::four_cc('E', 'S', 'T', 'R'), fields).empty());
	return fields;
}

std::string packed(std::string const &fields) { return world_source_binary::Pack(world_cache::four_cc('E', 'S', 'T', 'R'), {fields}); }

} // namespace

TEST_CASE("traction reach file: the cells come back as written, bit for bit")
{
	std::vector<traction_reach::Cell> back;
	CHECK(traction_reach::Decode(traction_reach::Bytes(cells), back).empty());
	CHECK(back == cells);
	CHECK(std::signbit(back[1].centre.y));
	CHECK(traction_reach::Decode(traction_reach::Bytes({}), back).empty());
	CHECK(back.empty());
	CHECK(traction_reach::FileName("scenery/", "baltyk_km.scn") == "scenery/source/baltyk_km.reach.eu07");
	// the copy a launcher starts reads the file of the scenario it was made of
	CHECK(traction_reach::FileName("scenery/", "$baltyk_km.scn") == "scenery/source/baltyk_km.reach.eu07");
	CHECK(traction_reach::FileName("scenery/", "maps/$baltyk_km.scn") == "scenery/source/maps/baltyk_km.reach.eu07");
}

TEST_CASE("traction reach file: written and read")
{
	// a folder of its own for each run, so that two builds testing at once don't share the file
	struct folder {
		std::filesystem::path root{std::filesystem::temp_directory_path() / ("eu07_traction_reach_" + std::to_string(std::random_device{}()))}; // NOSONAR: a folder of a random name, for the file of the test only and removed after it
		folder() = default;
		folder(folder const &) = delete;
		folder &operator=(folder const &) = delete;
		~folder() {
			std::error_code error;
			std::filesystem::remove_all(root, error);
		}
	};
	folder const temporary;
	auto const path{temporary.root / "source" / "main.reach.eu07"};
	std::vector<traction_reach::Cell> back;
	CHECK_FALSE(traction_reach::Read(path, back).empty());
	REQUIRE(traction_reach::Write(path, cells).empty());
	CHECK(traction_reach::Read(path, back).empty());
	CHECK(back == cells);
}

TEST_CASE("traction reach file: a file no load writes is refused, and nothing of it is kept")
{
	std::vector<traction_reach::Cell> back;
	auto const refused = [&back](std::string const &bytes) {
		back = cells;
		auto const failure{traction_reach::Decode(bytes, back)};
		return false == failure.empty() && back.empty();
	};
	for (auto const &cell : std::vector<traction_reach::Cell>{{{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, 1.f},
	                                                          {{0.0, std::numeric_limits<double>::infinity(), 0.0}, 1.f},
	                                                          {{0.0, 0.0, 0.0}, -1.f},
	                                                          {{0.0, 0.0, 0.0}, 2e8f},
	                                                          {{2e8, 0.0, 0.0}, 1.f},
	                                                          {{0.0, 0.0, -1e300}, 1.f},
	                                                          {{0.0, 0.0, 0.0}, std::numeric_limits<float>::quiet_NaN()}})
	{
		CHECK(refused(traction_reach::Bytes({cells.front(), cell})));
	}
	auto const good{fields_of(traction_reach::Bytes(cells))};
	// a newer layout
	auto newer{good};
	newer[0] = static_cast<char>(traction_reach::layoutVersion + 1);
	CHECK(refused(packed(newer)));
	// a count larger than the fields hold, a cell cut short, bytes left over
	auto counted{good};
	std::memset(counted.data() + 4, 0xff, 4);
	CHECK(refused(packed(counted)));
	CHECK(refused(packed(good.substr(0, good.size() - 1))));
	CHECK(refused(packed(good + std::string(1, '\0'))));
	// another kind of file, and no file of the binary form
	CHECK(refused(world_source_binary::Pack(world_source_binary::index_type, {good})));
	CHECK(refused("not a file"));
}
