#include "stdafx.h"
#include "doctest.h"
#include "scene/nodeends.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <utility>
#include <vector>

// the ends of the paths in the lookup directories of the cells of the region (scene/nodeends.h): a turntable turned leaves its ends
// registered where they are, so that a track taken out of the region at its ends as they are (basic_region::erase_and_unregister())
// leaves no entry behind, for the next lookup in the cell to read after the track is deleted

namespace {

struct point {
	double x{0.0};
	double z{0.0};
};

// a turntable: its two ends on a line through its centre, turned by its heading, as TTrack::RaAnimate() sets them
struct table {
	point centre;
	double half{12.0}; // m, half the length of the bridge
	double heading{0.0}; // rad: 0 along x, pi/2 along z

	std::vector<point> endpoints() const {
		auto const dx{half * std::cos(heading)};
		auto const dz{half * std::sin(heading)};
		return {{centre.x - dx, centre.z - dz}, {centre.x + dx, centre.z + dz}};
	}
};

double constexpr cellsize{250.0}; // m, EU07_CELLSIZE

using cell_key = std::pair<int, int>;

cell_key key_of(point const &Point) {
	return {static_cast<int>(std::floor(Point.x / cellsize)), static_cast<int>(std::floor(Point.z / cellsize))};
}

// the region with the lookup directories of its cells, as basic_cell keeps them: a node registered is appended and a duplicate
// right after the same node dropped (basic_cell::register_end()), a node unregistered goes out wherever it is in the directory
// (basic_cell::unregister_end()). section() gives the region itself, as the cell of the point is all that matters here
struct region {
	std::map<cell_key, std::vector<table const *>> directories;

	bool point_inside(point const &) const { return true; }
	region &section(point const &) { return *this; }

	void register_node(table const *Node, point const &Point) {
		auto &paths{directories[key_of(Point)]};
		paths.emplace_back(Node);
		paths.erase(std::unique(paths.begin(), paths.end()), paths.end());
	}
	void unregister_node(table const *Node, point const &Point) {
		auto &paths{directories[key_of(Point)]};
		paths.erase(std::remove(paths.begin(), paths.end(), Node), paths.end());
	}

	// how many times the directory of the cell holds the node
	std::ptrdiff_t count(cell_key const &Cell, table const *Node) const {
		auto const lookup{directories.find(Cell)};
		return lookup == directories.end() ? 0 : std::count(lookup->second.begin(), lookup->second.end(), Node);
	}
	// how many entries of the node there are in all the directories
	std::ptrdiff_t total(table const *Node) const {
		std::ptrdiff_t result{0};
		for (auto const &[cell, paths] : directories)
			result += std::count(paths.begin(), paths.end(), Node);
		return result;
	}
};

double constexpr along_x{0.0};
double const along_z{std::acos(-1.0) / 2.0};

// a turntable next to the edge between the cells (0, 0) and (1, 0) at x = 250 m: along x its ends lie on both sides of the edge,
// along z both in (0, 0)
table near_edge() {
	return table{{245.0, 100.0}, 12.0, along_x};
}

} // namespace

TEST_CASE("node ends: the turntable of the test lies across the edge of two cells along x, in one cell along z") {
	auto bridge{near_edge()};
	auto ends{bridge.endpoints()};
	REQUIRE(key_of(ends[0]) == cell_key{0, 0});
	REQUIRE(key_of(ends[1]) == cell_key{1, 0});
	bridge.heading = along_z;
	ends = bridge.endpoints();
	REQUIRE(key_of(ends[0]) == cell_key{0, 0});
	REQUIRE(key_of(ends[1]) == cell_key{0, 0});
}

TEST_CASE("node ends: a turntable turned out of a cell without its ends following it stays in that cell when taken out") {
	// the way it was before: registered at the load, turned, taken out at its ends as they are then
	region scene;
	auto bridge{near_edge()};
	node_ends::Register(scene, &bridge);
	REQUIRE(scene.count({1, 0}, &bridge) == 1);
	bridge.heading = along_z;
	node_ends::Unregister(scene, &bridge);
	// the cell of the end it turned away from keeps it: a track deleted afterwards would be read there
	CHECK(scene.count({1, 0}, &bridge) == 1);
}

TEST_CASE("node ends: a turntable released, turned and locked is registered where its ends are, and taken out leaves nothing") {
	region scene;
	auto bridge{near_edge()};
	node_ends::Register(scene, &bridge); // the load (insert_and_register())
	// released to turn: in no directory while its ends move
	node_ends::TableReleased(scene, &bridge);
	CHECK(scene.total(&bridge) == 0);
	bridge.heading = along_z;
	// locked: in the cell of the ends it's locked at, no more in the one it turned away from
	node_ends::TableLocked(scene, &bridge);
	CHECK(scene.count({0, 0}, &bridge) == 1);
	CHECK(scene.count({1, 0}, &bridge) == 0);
	// taken out (erase_and_unregister()): no entry left anywhere
	node_ends::Unregister(scene, &bridge);
	CHECK(scene.total(&bridge) == 0);
}

TEST_CASE("node ends: a turntable turned back into the other cell is registered there again") {
	region scene;
	auto bridge{near_edge()};
	bridge.heading = along_z;
	node_ends::Register(scene, &bridge);
	node_ends::TableReleased(scene, &bridge);
	bridge.heading = along_x;
	node_ends::TableLocked(scene, &bridge);
	CHECK(scene.count({0, 0}, &bridge) == 1);
	CHECK(scene.count({1, 0}, &bridge) == 1);
	node_ends::Unregister(scene, &bridge);
	CHECK(scene.total(&bridge) == 0);
}

TEST_CASE("node ends: a turntable locked again where it stands keeps one entry in the directory") {
	region scene;
	auto bridge{near_edge()};
	bridge.heading = along_z; // both ends in (0, 0)
	node_ends::Register(scene, &bridge);
	// another path registered in the same cell after it: a second registration wouldn't follow the first one
	table other{{100.0, 100.0}, 10.0, along_x};
	node_ends::Register(scene, &other);
	node_ends::TableLocked(scene, &bridge);
	node_ends::TableLocked(scene, &bridge);
	CHECK(scene.count({0, 0}, &bridge) == 1);
	CHECK(scene.count({0, 0}, &other) == 1);
}

TEST_CASE("node ends: a turntable released twice or taken out while released leaves no entry and takes out no other path") {
	region scene;
	auto bridge{near_edge()};
	table other{{240.0, 60.0}, 10.0, along_x};
	node_ends::Register(scene, &bridge);
	node_ends::Register(scene, &other);
	node_ends::TableReleased(scene, &bridge);
	bridge.heading = along_z / 2.0; // half way round
	node_ends::TableReleased(scene, &bridge);
	node_ends::Unregister(scene, &bridge);
	CHECK(scene.total(&bridge) == 0);
	CHECK(scene.count({0, 0}, &other) == 1);
}
