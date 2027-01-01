#include "stdafx.h"
#include "doctest.h"

#include "world/tractionreach.h"
#include "world/worldgeometry.h"
#include "world/worldimport.h"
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

constexpr auto plane_type{world_cache::four_cc('E', 'S', 'T', 'R')};
constexpr auto planet_type{world_cache::four_cc('E', 'S', 'P', 'R')};

// the fields of a file of the reach as written, to be broken by the test
std::string fields_of(std::string const &bytes, std::uint32_t const type = plane_type)
{
	std::string fields;
	REQUIRE(world_source_binary::Unpack(bytes, type, fields).empty());
	return fields;
}

std::string packed(std::string const &fields, std::uint32_t const type = plane_type) { return world_source_binary::Pack(type, {fields}); }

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

TEST_CASE("traction reach file: that of the plane is written byte for byte as before the one of the planet")
{
	// the layout of the packages already built, written out by hand
	world_source_binary::FieldWriter fields;
	fields.U32(1);
	fields.U32(static_cast<std::uint32_t>(cells.size()));
	for (auto const &cell : cells)
	{
		fields.F64(cell.centre.x);
		fields.F64(cell.centre.y);
		fields.F64(cell.centre.z);
		fields.F32(cell.radius);
	}
	CHECK(traction_reach::Bytes(cells) == packed(fields.Bytes()));
}

TEST_CASE("traction reach file of the planet: read back only at the placement it was made at")
{
	using world_geometry::SceneryGrid;
	using world_geometry::body;
	world_geometry::SceneryGeoreference const georeference{SceneryGrid::puwg1992, 488'000.0, 320'000.0};
	auto const placement{world_geometry::PlacementKey(body::fictional_planet(), georeference)};

	CHECK(traction_reach::FileName("scenery/", "baltyk_km.scn", true) == "scenery/source/baltyk_km.reach.planet.eu07");
	CHECK(traction_reach::FileName("scenery/", "maps/$baltyk_km.scn", true) == "scenery/source/maps/baltyk_km.reach.planet.eu07");
	folder const temporary;
	auto const path{temporary.root / "source" / "main.reach.planet.eu07"};
	std::vector<traction_reach::Cell> back;
	REQUIRE(traction_reach::Write(path, cells, placement).empty());
	CHECK(traction_reach::Read(path, back, placement).empty());
	CHECK(back == cells);
	// the scenery moved, a planet of another radius, the coordinates of the planet itself (world.planet.ecef)
	for (auto const &other : {world_geometry::PlacementKey(body::fictional_planet(), {SceneryGrid::puwg1992, 489'000.0, 320'000.0}),
	                          world_geometry::PlacementKey(body::fictional_planet(), {}),
	                          world_geometry::PlacementKey(body::fictional_planet(6'000'000.0), georeference), std::string{"ecef 0x1p+0 0x1p+0"}})
	{
		CAPTURE(other);
		back = cells;
		CHECK_FALSE(traction_reach::Read(path, back, other).empty());
		CHECK(back.empty());
	}
	// neither file is taken for the other
	CHECK_FALSE(traction_reach::Read(path, back).empty());
	CHECK_FALSE(traction_reach::Decode(traction_reach::Bytes(cells), back, placement).empty());
}

TEST_CASE("traction reach file of the planet: a file no load writes is refused, and nothing of it is kept")
{
	std::string const placement{"anchor 1"};
	std::vector<traction_reach::Cell> back;
	auto const refused = [&back, &placement](std::string const &bytes) {
		back = cells;
		auto const failure{traction_reach::Decode(bytes, back, placement)};
		return false == failure.empty() && back.empty();
	};
	auto const good{fields_of(traction_reach::Bytes(cells, placement), planet_type)};
	REQUIRE_FALSE(refused(packed(good, planet_type)));
	CHECK(refused(traction_reach::Bytes({cells.front(), {{0.0, 0.0, 0.0}, std::numeric_limits<float>::quiet_NaN()}}, placement)));
	CHECK(refused(traction_reach::Bytes({cells.front(), {{2e8, 0.0, 0.0}, 1.f}}, placement)));
	auto newer{good};
	newer[0] = static_cast<char>(traction_reach::layoutVersion + 1);
	CHECK(refused(packed(newer, planet_type)));
	// a length of the placement and a count of the cells larger than the fields hold
	auto longer{good};
	std::memset(longer.data() + 4, 0xff, 8);
	CHECK(refused(packed(longer, planet_type)));
	auto counted{good};
	std::memset(counted.data() + 12 + placement.size(), 0xff, 4);
	CHECK(refused(packed(counted, planet_type)));
	for (auto const size : {std::size_t{0}, std::size_t{3}, std::size_t{9}, 12 + placement.size(), good.size() - 1})
	{
		CAPTURE(size);
		CHECK(refused(packed(good.substr(0, size), planet_type)));
	}
	CHECK(refused(packed(good + std::string(1, '\0'), planet_type)));
	CHECK(refused("not a file"));
}
