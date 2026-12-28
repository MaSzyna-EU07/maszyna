// the description of a heightmap terrain (terrain.yaml): what's written reads back, and a description which can't be read whole says so,
// as the editor doesn't write over such a file

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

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

TEST_CASE("terrain description: an entry which isn't whole is told of, the others are there") {
	test::scratch_folder const folder{"manifest_entries"};
	struct Case {
		std::string text;
		std::string told;
	};
	std::vector<Case> const cases{
	    {"layers: [grass, {size: 4}]", "entry 2 of \"layers\""},
	    {"water: [{name: pond, outline: [[0, 0], [1, 0]]}]", "entry 1 of \"water\""},
	    {"water: [{name: pond, outline: [[0, 0], [1, 0], [1, 1], 7]}]", "entry 1 of \"water\""},
	    {"water: {name: pond}", "\"water\" isn't a list"},
	    {"modifiers: [{name: bank, points: [[0, 0, 1, 2]]}]", "entry 1 of \"modifiers\""},
	    {"modifiers: [{name: bank, points: [[0, 0, 1, 2], [9, 0, 1, 2], [9, 9]]}]", "entry 1 of \"modifiers\""},
	    {"patches: [{name: a, follow: true, outline: [[0, 0], [1, 0], [1, 1]]}, {name: b, outline: [[0, 0], [1, 0], [1, 1]], grid: [0, 0, 1, 2, 2], heights: [1, 2, 3]}]", "entry 2 of \"patches\""},
	};
	for (auto const &item : cases) {
		CAPTURE(item.text);
		std::ofstream{folder.root() / "terrain.yaml"} << "version: 1\nspacing: 1\n" << item.text << '\n';
		heightmap::manifest read;
		std::string error;
		CHECK_FALSE(heightmap::load_manifest(folder.root() / "terrain.yaml", read, &error));
		CHECK(error.find(item.told) != std::string::npos);
		CHECK(read.spacing == 1.f);
	}
	// a list with nothing in it isn't damaged
	std::ofstream{folder.root() / "terrain.yaml"} << "version: 1\nwater:\npatches: []\n";
	heightmap::manifest read;
	CHECK(heightmap::load_manifest(folder.root() / "terrain.yaml", read));
}

TEST_CASE("terrain description: an empty file isn't one") {
	test::scratch_folder const folder{"manifest_empty"};
	std::ofstream{folder.root() / "terrain.yaml"} << "";
	heightmap::manifest read;
	std::string error;
	CHECK_FALSE(heightmap::load_manifest(folder.root() / "terrain.yaml", read, &error));
	CHECK_FALSE(error.empty());
}

TEST_CASE("terrain description: a line of the file of patches which isn't a whole patch is told of") {
	test::scratch_folder const folder{"manifest_lines"};
	auto const path{(folder.root() / "patches.txt").string()};
	std::string const patch{"field\twheat\t0\t0\t0\t2\tsurface\t0\t0\t8\t0 0 20 0 20 20"};
	auto const read = [&](std::string const &Text, std::string &Told) {
		std::ofstream{path, std::ios::binary} << Text;
		std::vector<heightmap::surface_patch> patches;
		Told.clear();
		auto const whole{heightmap::load_patches(path, patches, &Told)};
		CHECK(whole == Told.empty());
		return patches.size();
	};
	std::string told;
	CHECK(read("# a comment\r\n" + patch + "\r\n\r\n" + patch + " \n\n", told) == 2);
	CHECK(told.empty());
	// both sides of a conflict
	CHECK(read("<<<<<<< HEAD\n" + patch + "\n=======\n" + patch + "\n>>>>>>> other\n", told) == 2);
	CHECK(told.find("line 1 of patches.txt") != std::string::npos);
	// what can be drawn of an outline with something else in it stays
	CHECK(read(patch + "\n" + patch + " 30\n", told) == 2);
	CHECK(told.find("line 2 of patches.txt") != std::string::npos);
	CHECK(read(patch + "\n" + patch + " x 30\n", told) == 2);
	CHECK(told.find("line 2 of patches.txt") != std::string::npos);
	CHECK(read("field\twheat\t0\t0\t0\t2\t0 0 20 0\n" + patch + "\n", told) == 1);
	CHECK(told.find("line 1 of patches.txt") != std::string::npos);
}

TEST_CASE("terrain description: what couldn't be read back isn't written") {
	test::scratch_folder const folder{"manifest_degenerate"};
	auto manifest{makeManifest()};
	manifest.water.emplace_back();
	manifest.modifiers.emplace_back();
	manifest.patches.emplace_back();
	manifest.patches.push_back(manifest.patches.front());
	manifest.patches.back().outline.resize(2);
	REQUIRE(heightmap::save_manifest(folder.root() / "terrain.yaml", manifest));

	heightmap::manifest read;
	CHECK(heightmap::load_manifest(folder.root() / "terrain.yaml", read));
	CHECK(read.water.size() == 1);
	CHECK(read.modifiers.empty());
	CHECK(read.patches.size() == 1);
}

TEST_CASE("terrain description: a new file of patches doesn't take the name of one there") {
	test::scratch_folder const folder{"manifest_unused"};
	CHECK(heightmap::UnusedPatchesFile(folder.root()) == "patches.txt");
	std::ofstream{folder.root() / "patches.txt"} << "kept";
	CHECK(heightmap::UnusedPatchesFile(folder.root()) == "patches_2.txt");
	std::ofstream{folder.root() / "patches_2.txt"} << "kept";
	CHECK(heightmap::UnusedPatchesFile(folder.root()) == "patches_3.txt");
}
