// which model instances the tiles of the surroundings of version 8 keep (simulation/tileinstances.cpp): in a package a model in a tile is
// one nothing refers to, its name kept or not (the trees and the grass of the editor, editor_<uuid>), so it goes with the tile and its name
// into no table; what a record can't keep (lights, smoke, a platform) stays as an instance of the scenery file does

#include "stdafx.h"
#include "doctest.h"
#include "fake_models.h"

#include "model/AnimModel.h"
#include "scene/scenenode.h"
#include "simulation/scenerychunks.h"

#include <string>

namespace {

// a node seen up to 500 m
scene::node_data ranged(std::string const &Name)
{
	scene::node_data node;
	node.name = Name;
	node.range_max = 500.0;
	return node;
}

} // namespace

TEST_CASE("a model of a tile goes with the tile whether it has a name or not")
{
	test::Model tree{"drzewa/sosna1", {}};
	TAnimModel unnamed{ranged("")};
	unnamed.pModel = &tree.model();
	TAnimModel named{ranged("editor_0b6f4a2c-6f0e-4c4e-9a3e-5d1c2b7a8e91")};
	named.pModel = &tree.model();
	CHECK(simulation::tile_instance(unnamed));
	CHECK(simulation::tile_instance(named));
	// the source of the world format puts only the unnamed ones into the tiles by the rules of world.chunks
	CHECK(simulation::surroundings_instance(unnamed));
	CHECK_FALSE(simulation::surroundings_instance(named));
}

TEST_CASE("a model a record of a tile can't keep stays")
{
	test::Model platform{"peronowe/peron_krawedz", {}};
	TAnimModel onPlatform{ranged("")};
	onPlatform.pModel = &platform.model();
	CHECK_FALSE(simulation::tile_instance(onPlatform));

	test::Model tree{"drzewa/sosna1", {}};
	// lights
	TAnimModel lit{ranged("editor_1")};
	lit.pModel = &tree.model();
	lit.iNumLights = 1;
	CHECK_FALSE(simulation::tile_instance(lit));
	// no range: seen from everywhere
	scene::node_data node;
	TAnimModel everywhere{node};
	everywhere.pModel = &tree.model();
	CHECK_FALSE(simulation::tile_instance(everywhere));
	// no model
	TAnimModel const empty{node};
	CHECK_FALSE(simulation::tile_instance(empty));
}
