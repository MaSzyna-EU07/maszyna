#include "stdafx.h"
#include "doctest.h"
#include "scene/ownednodes.h"

#include <cstdint>
#include <vector>

// the shapes and lines of a tile of the streaming (world.load.tiles, scene/ownednodes.h): given from the owner of the statement being
// made to that of its tile, each merges into the first of the tile it would have merged into on its insert, never into one whose geometry
// is made, nor into one of another owner; those of a tile let go of go alone, their geometry with them
namespace {

struct node_data {
	std::uint64_t geometry{0};
	int material{0};
	int place{0};
	int vertices{0};
};

// as shape_node::merge(): the owners kept apart, nothing into the geometry of a tile made already, the same look alone
struct node {
	std::uint32_t owner{0};
	node_data values;

	std::uint32_t Owner() const { return owner; }
	void Owner(std::uint32_t const Value) { owner = Value; }
	node_data const &data() const { return values; }
	bool merge(node const &Other) {
		if (owner != Other.owner || (owner != 0 && values.geometry != 0) || values.material != Other.values.material)
			return false;
		values.vertices += Other.values.vertices;
		return true;
	}
};

node make(std::uint32_t const Owner, int const Material, int const Place, int const Vertices, std::uint64_t const Geometry = 0) {
	return node{Owner, node_data{Geometry, Material, Place, Vertices}};
}

bool samePlace(node_data const &Target, node_data const &Node) {
	return Target.place == Node.place;
}

constexpr std::uint32_t statement{0xffff'ffff};

} // namespace

TEST_CASE("owned nodes: the nodes of a statement merge into the first of the tile they would have merged into, the rest go to the tile") {
	std::vector nodes{make(0, 1, 0, 3), make(7, 1, 0, 6), make(7, 1, 0, 9), make(statement, 1, 0, 12), make(statement, 2, 0, 15), make(statement, 1, 5, 18)};
	scene::owned_nodes::Adopt(nodes, statement, 7, samePlace);
	REQUIRE(nodes.size() == 5);
	// not into the scenery's own, which comes first
	CHECK(nodes[0].owner == 0);
	CHECK(nodes[0].values.vertices == 3);
	CHECK(nodes[1].values.vertices == 6 + 12);
	CHECK(nodes[2].values.vertices == 9);
	// another look, another place: in the list as they were, the tile's
	CHECK(nodes[3].owner == 7);
	CHECK(nodes[3].values.material == 2);
	CHECK(nodes[4].owner == 7);
	CHECK(nodes[4].values.place == 5);
}

TEST_CASE("owned nodes: nothing goes into a node whose geometry is made, and the nodes of the statement merge among themselves") {
	std::vector nodes{make(7, 1, 0, 3, 42), make(statement, 1, 0, 6), make(statement, 1, 0, 9)};
	scene::owned_nodes::Adopt(nodes, statement, 7, samePlace);
	REQUIRE(nodes.size() == 2);
	CHECK(nodes[0].values.vertices == 3);
	CHECK(nodes[1].owner == 7);
	CHECK(nodes[1].values.vertices == 6 + 9);
}

TEST_CASE("owned nodes: given to the scenery, the nodes of a statement don't go into its geometry made already") {
	std::vector nodes{make(0, 1, 0, 3, 42), make(0, 1, 0, 4), make(statement, 1, 0, 6)};
	scene::owned_nodes::Adopt(nodes, statement, 0, samePlace);
	REQUIRE(nodes.size() == 2);
	CHECK(nodes[0].values.vertices == 3);
	CHECK(nodes[1].values.vertices == 4 + 6);
}

TEST_CASE("owned nodes: the nodes of a tile let go of go alone, the geometry made of them erased") {
	std::vector nodes{make(0, 1, 0, 3, 40), make(7, 1, 0, 6, 41), make(8, 1, 0, 9, 42), make(7, 2, 0, 12)};
	std::vector<std::uint64_t> erased;
	auto const dropped{scene::owned_nodes::Drop(nodes, 7, [&erased](std::uint64_t const Geometry) { erased.push_back(Geometry); })};
	CHECK(dropped == 2);
	REQUIRE(nodes.size() == 2);
	CHECK(nodes[0].owner == 0);
	CHECK(nodes[1].owner == 8);
	CHECK(erased == std::vector<std::uint64_t>{41});
}
