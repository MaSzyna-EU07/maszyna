// the description of a heightmap terrain (terrain.yaml): what's written reads back, and a description which can't be read whole says so,
// as the editor doesn't write over such a file

#include <filesystem>
#include <fstream>
#include <string>

#include "stdafx.h"
#include "doctest.h"

#include "scene/heightmapterrain.h"
#include "scratch.h"

namespace {

heightmap::manifest makeManifest() {
	heightmap::manifest manifest;
	manifest.layers = {{"grass", 0.f}, {"gravel", 4.f}};
	heightmap::water_body pond;
	pond.name = "pond";
	pond.level = 101.5;
	pond.outline = {{0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}};
	manifest.water.push_back(pond);
	heightmap::surface_patch field;
	field.name = "field";
	field.material = "wheat";
	field.follow = true;
	field.outline = {{0.0, 0.0}, {20.0, 0.0}, {20.0, 20.0}};
	manifest.patches.push_back(field);
	manifest.patches_file = "patches.txt";
	return manifest;
}

} // namespace

TEST_CASE("terrain description: what's written reads back") {
	test::scratch_folder const folder{"manifest_whole"};
	REQUIRE(heightmap::save_manifest(folder.root() / "terrain.yaml", makeManifest()));

	heightmap::manifest read;
	std::string error;
	CHECK(heightmap::load_manifest(folder.root() / "terrain.yaml", read, &error));
	CHECK(error.empty());
	CHECK(read.layers.size() == 2);
	CHECK(read.water.size() == 1);
	CHECK(read.patches.size() == 1);
}

TEST_CASE("terrain description: without the file of its patches it isn't read whole") {
	test::scratch_folder const folder{"manifest_patches"};
	REQUIRE(heightmap::save_manifest(folder.root() / "terrain.yaml", makeManifest()));
	REQUIRE(std::filesystem::remove(folder.root() / "patches.txt"));

	heightmap::manifest read;
	std::string error;
	CHECK_FALSE(heightmap::load_manifest(folder.root() / "terrain.yaml", read, &error));
	CHECK(error.find("patches.txt") != std::string::npos);
	// the rest is there for the terrain to be drawn
	CHECK(read.layers.size() == 2);
	CHECK(read.water.size() == 1);
	CHECK(read.patches.empty());
}

TEST_CASE("terrain description: a damaged one changes nothing") {
	test::scratch_folder const folder{"manifest_damaged"};
	{
		std::ofstream file{folder.root() / "terrain.yaml"};
		file << "version: 1\nlayers: [grass, gravel\nwater: {";
	}
	heightmap::manifest read;
	std::string error;
	CHECK_FALSE(heightmap::load_manifest(folder.root() / "terrain.yaml", read, &error));
	CHECK_FALSE(error.empty());
	CHECK(read.layers.size() == 1);
}

TEST_CASE("terrain description: a new file of patches doesn't take the name of one there") {
	test::scratch_folder const folder{"manifest_unused"};
	CHECK(heightmap::UnusedPatchesFile(folder.root()) == "patches.txt");
	std::ofstream{folder.root() / "patches.txt"} << "kept";
	CHECK(heightmap::UnusedPatchesFile(folder.root()) == "patches_2.txt");
	std::ofstream{folder.root() / "patches_2.txt"} << "kept";
	CHECK(heightmap::UnusedPatchesFile(folder.root()) == "patches_3.txt");
}
