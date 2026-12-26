#include "stdafx.h"
#include "doctest.h"
#include "scene/scenerychunks.h"
#include "scratch.h"
#include "world/worldimport.h"

#include <cmath>
#include <optional>
#include <vector>

// the chunks of the scenery (docs/world-format-eu07.md, section 13, step 3): the tiles of the surroundings an instance goes into, the
// records read back from the cache file the same as they went in, and the tiles the camera asks for by the ranges of their instances
using scene::chunk_instance;
using scene::chunk_store;

namespace {

chunk_instance tree(chunk_store &Store, glm::dvec3 const &Location, float const Range) {
	chunk_instance instance;
	instance.model = Store.name("tree.t3d");
	instance.skin = Store.name("l61_plants/krzak4");
	instance.location = Location;
	instance.angles = {0.f, 109.09f, 0.f};
	instance.scale = {0.1582f, 0.2207f, 0.1582f};
	instance.range_max = Range;
	instance.transition = false;
	return instance;
}

void check_same(chunk_instance const &Back, chunk_instance const &Given) {
	CHECK(Back.model == Given.model);
	CHECK(Back.skin == Given.skin);
	// the tile keeps the location in micrometres
	CHECK(std::abs(Back.location.x - Given.location.x) <= 0.5e-6);
	CHECK(std::abs(Back.location.y - Given.location.y) <= 0.5e-6);
	CHECK(std::abs(Back.location.z - Given.location.z) <= 0.5e-6);
	CHECK(Back.angles == Given.angles);
	CHECK(Back.scale == Given.scale);
	CHECK(Back.range_max == Given.range_max);
	CHECK(Back.range_min == Given.range_min);
	CHECK(Back.transition == Given.transition);
}

} // namespace

TEST_CASE("the instances go into the tiles of 1024 m of the plane, and come back the same") {
	chunk_store store;
	auto const first{tree(store, {-7887.97, 109.9, 4496.48}, 2000.f)};
	auto const second{tree(store, {-7885.07, 109.692, 4495.67}, 500.f)};
	auto const elsewhere{tree(store, {150'000.0, 0.0, -11'943.4663}, 2000.f)};
	REQUIRE(store.add(first));
	REQUIRE(store.add(second));
	REQUIRE(store.add(elsewhere));
	CHECK(store.instances() == 3);
	REQUIRE(store.chunks() == 2);
	CHECK(store.instances(0) == 2);
	CHECK(store.tile(0).level() == chunk_store::level);
	auto const back{store.instances_of(0)};
	REQUIRE(back.size() == 2);
	check_same(back[0], first);
	check_same(back[1], second);
	// the same name is one entry
	CHECK(store.name("tree.t3d") == first.model);
	CHECK(store.name(first.skin) == "l61_plants/krzak4");
}

TEST_CASE("an instance no tile keeps stays out of the store") {
	chunk_store store;
	// higher above the middle of its tile than micrometres in 32 bits reach
	CHECK_FALSE(store.add(tree(store, {0.0, 2500.0, 0.0}, 1000.f)));
	// beyond the square of the plane, 8192 km
	CHECK_FALSE(store.add(tree(store, {5'000'000.0, 0.0, 0.0}, 1000.f)));
	CHECK(store.chunks() == 0);
	CHECK(store.instances() == 0);
}

TEST_CASE("the tiles read back from the cache file of the surroundings") {
	test::scratch_folder folder{"scenery_chunks"};
	chunk_store store;
	auto const first{tree(store, {100.25, 3.5, 200.75}, 1500.f)};
	auto const distant{tree(store, {-40'000.0, 12.0, 90'000.0}, 800.f)};
	REQUIRE(store.add(first));
	REQUIRE(store.add(distant));
	auto const before{store.memory()};
	CHECK(before > 0);
	auto const file{folder.path("country.surroundings.eu07")};
	REQUIRE(store.spill(file).empty());
	CHECK(store.spilled());
	CHECK(store.memory() < before);
	auto const back{store.instances_of(1)};
	REQUIRE(back.size() == 1);
	check_same(back[0], distant);
	REQUIRE(store.instances_of(0).size() == 1);
	check_same(store.instances_of(0)[0], first);
	// the file is a cache file of the layer of the surroundings
	std::ifstream input{file, std::ios::binary};
	world_cache::reader reader;
	REQUIRE(reader.open(input).empty());
	CHECK(reader.header().layer == world_cache::layer_kind::surroundings);
	CHECK(reader.header().tile_level == chunk_store::level);
	CHECK(reader.directory().size() == 2);
}

TEST_CASE("the camera asks for the tiles within the range of their instances, and lets them go beyond it") {
	chunk_store store;
	// a tile with a tree seen from 1000 m, and one 20 km away
	REQUIRE(store.add(tree(store, {500.0, 0.0, 500.0}, 1000.f)));
	REQUIRE(store.add(tree(store, {20'500.0, 0.0, 500.0}, 1000.f)));
	auto const close{store.update({500.0, 0.0, 500.0}, 1.0, 250.0, 10)};
	REQUIRE(close.load.size() == 1);
	CHECK(close.load[0] == 0);
	CHECK(close.drop.empty());
	store.loaded(0, true);
	CHECK(store.loaded_chunks() == 1);
	// within the range and the margin it stays; beyond them it goes
	CHECK(store.update({500.0, 0.0, 1200.0}, 1.0, 250.0, 10).drop.empty());
	auto const away{store.update({500.0, 0.0, 5000.0}, 1.0, 250.0, 10)};
	REQUIRE(away.drop.size() == 1);
	CHECK(away.drop[0] == 0);
	CHECK(away.load.empty());
	// a larger scale (zoom, distance factor) reaches farther
	CHECK(store.update({20'500.0, 0.0, 2200.0}, 1.0, 250.0, 10).load.empty());
	CHECK(store.update({20'500.0, 0.0, 2200.0}, 2.0, 250.0, 10).load.size() == 1);
	// at most the budget, the deepest within first
	store.loaded(0, false);
	auto const both{store.update({10'500.0, 0.0, 500.0}, 20.0, 250.0, 1)};
	REQUIRE(both.load.size() == 1);
}

TEST_CASE("the cache file of the surroundings lies next to the cache of the logic") {
	CHECK(scene::surroundings_file_name("scenery/", "country.scn") == "scenery/country.surroundings.eu07");
	CHECK(scene::surroundings_file_name("scenery/", "$$wrzosy.scn") == "scenery/wrzosy.surroundings.eu07");
}

TEST_CASE("the camera asks for the tiles of version 8 within its reach, the ones ahead first, and lets them go a margin beyond it") {
	// a row of tiles of 1024 m along x, the camera in the middle of the first, looking towards +x
	std::vector<glm::dvec3> const middles{{0.0, 0.0, 0.0}, {1024.0, 0.0, 0.0}, {-1024.0, 0.0, 0.0}, {3072.0, 0.0, 0.0}, {6144.0, 0.0, 0.0}};
	std::vector<bool> loaded(middles.size(), false);
	std::vector<double> const sides(middles.size(), 1024.0);
	glm::dvec3 const camera{0.0, 0.0, 0.0};
	glm::dvec3 const ahead{1024.0, 0.0, 0.0};
	// reach 2000 m: the square of the tile at 3072 m begins 2560 m away, out of it
	auto const asked{scene::ask_tiles(middles, loaded, sides, camera, ahead, 2000.0, 1024.0)};
	REQUIRE(asked.load.size() == 3);
	CHECK(asked.load[0] == 0);
	// the one ahead before the one behind at the same distance
	CHECK(asked.load[1] == 1);
	CHECK(asked.load[2] == 2);
	CHECK(asked.drop.empty());

	// loaded: kept to the reach and the margin, let go of beyond it
	loaded = {true, true, true, true, true};
	auto const kept{scene::ask_tiles(middles, loaded, sides, camera, ahead, 2000.0, 1024.0)};
	CHECK(kept.load.empty());
	// 2560 m is within 2000 + 1024 m, 5632 m isn't
	CHECK(kept.drop == std::vector<std::size_t>{4});
}

TEST_CASE("a tile let go of and wanted again while its file is read is read once, and made once") {
	scene::tile_request tile;
	CHECK(tile.Want());
	// the camera leaves it while its file is read, and comes back: the read under way brings it
	tile.loaded = false;
	CHECK_FALSE(tile.Want());
	CHECK(tile.Read());
	CHECK_FALSE(tile.asked);
	// let go of later and wanted anew: read again
	tile.loaded = false;
	CHECK(tile.Want());
}

TEST_CASE("the file of a tile the camera left while it was read isn't made") {
	scene::tile_request tile;
	CHECK(tile.Want());
	tile.loaded = false;
	CHECK_FALSE(tile.Read());
	CHECK(tile.Want());
}

TEST_CASE("a region of the logic of 8192 m is asked for by the nearest point of its square, as a tile is") {
	// a tile of 1024 m and a region of 8192 m whose square begins 3000 m from the camera, then one that begins 6000 m from it
	std::vector<glm::dvec3> const middles{{0.0, 0.0, 0.0}, {7096.0, 0.0, 0.0}, {10096.0, 0.0, 0.0}};
	std::vector<bool> const loaded(middles.size(), false);
	std::vector<double> const sides{1024.0, 8192.0, 8192.0};
	glm::dvec3 const camera{0.0, 0.0, 0.0};
	auto const asked{scene::ask_tiles(middles, loaded, sides, camera, camera, 3500.0, 1024.0)};
	CHECK(asked.load == std::vector<std::size_t>{0, 1});
}

TEST_CASE("the ring before the first frame is made where the player's vehicle stands on the plane, or the first camera with none") {
	// a scenery put onto the planet (world.planet): the points of the world go back onto its plane, where the tiles are
	world_geometry::scenery_placement const placement{world_geometry::body::fictional_planet(), world_geometry::DefaultAnchor()};
	glm::dvec3 const vehicle{3500.0, 12.0, -2200.0};
	glm::dvec3 const camera{-800.0, 5.0, 400.0};
	auto const onVehicle{scene::stream_start(placement.place(vehicle), placement.place(camera), &placement)};
	CHECK(glm::length(onVehicle - vehicle) < 1e-3);
	auto const onCamera{scene::stream_start(std::nullopt, placement.place(camera), &placement)};
	CHECK(glm::length(onCamera - camera) < 1e-3);
	// on the plane the points are of the plane already
	CHECK(scene::stream_start(vehicle, camera, nullptr) == vehicle);
	// and the tile of the start is the first asked for: not the one around the centre of the planet, where the camera was at the load
	std::vector<glm::dvec3> const middles{{3584.0, 0.0, -2048.0}, {0.0, 0.0, 0.0}};
	std::vector<bool> const loaded(middles.size(), false);
	std::vector<double> const sides(middles.size(), 1024.0);
	auto const asked{scene::ask_tiles(middles, loaded, sides, onVehicle, onVehicle, 2000.0, 1024.0)};
	CHECK(asked.load == std::vector<std::size_t>{0});
}
