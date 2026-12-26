// the description of a heightmap terrain (terrain.yaml): what's written reads back, and a description which can't be read whole says so,
// as the editor doesn't write over such a file

#include <filesystem>
#include <fstream>
#include <string>

#include "stdafx.h"
#include "doctest.h"

#include "scene/heightmapterrain.h"

namespace {

// a folder of its own for each test, gone after it
class TerrainFolder {
public:
	explicit TerrainFolder(std::string const &Name) : m_path{std::filesystem::temp_directory_path() / ("eu07_manifest_" + Name)} {
		std::filesystem::remove_all(m_path);
		std::filesystem::create_directories(m_path);
	}
	~TerrainFolder() {
		std::error_code error;
		std::filesystem::remove_all(m_path, error);
	}
	TerrainFolder(TerrainFolder const &) = delete;
	TerrainFolder &operator=(TerrainFolder const &) = delete;
	std::filesystem::path file(std::string const &Name) const { return m_path / Name; }

private:
	std::filesystem::path m_path;
};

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
	TerrainFolder const folder{"whole"};
	REQUIRE(heightmap::save_manifest(folder.file("terrain.yaml"), makeManifest()));

	heightmap::manifest read;
	std::string error;
	CHECK(heightmap::load_manifest(folder.file("terrain.yaml"), read, &error));
	CHECK(error.empty());
	CHECK(read.layers.size() == 2);
	CHECK(read.water.size() == 1);
	CHECK(read.patches.size() == 1);
}

TEST_CASE("terrain description: without the file of its patches it isn't read whole") {
	TerrainFolder const folder{"patches"};
	REQUIRE(heightmap::save_manifest(folder.file("terrain.yaml"), makeManifest()));
	REQUIRE(std::filesystem::remove(folder.file("patches.txt")));

	heightmap::manifest read;
	std::string error;
	CHECK_FALSE(heightmap::load_manifest(folder.file("terrain.yaml"), read, &error));
	CHECK(error.find("patches.txt") != std::string::npos);
	// the rest is there for the terrain to be drawn
	CHECK(read.layers.size() == 2);
	CHECK(read.water.size() == 1);
	CHECK(read.patches.empty());
}

TEST_CASE("terrain description: a damaged one changes nothing") {
	TerrainFolder const folder{"damaged"};
	{
		std::ofstream file{folder.file("terrain.yaml")};
		file << "version: 1\nlayers: [grass, gravel\nwater: {";
	}
	heightmap::manifest read;
	std::string error;
	CHECK_FALSE(heightmap::load_manifest(folder.file("terrain.yaml"), read, &error));
	CHECK_FALSE(error.empty());
	CHECK(read.layers.size() == 1);
}

TEST_CASE("terrain description: a new file of patches doesn't take the name of one there") {
	TerrainFolder const folder{"unused"};
	CHECK(heightmap::UnusedPatchesFile(folder.file("")) == "patches.txt");
	std::ofstream{folder.file("patches.txt")} << "kept";
	CHECK(heightmap::UnusedPatchesFile(folder.file("")) == "patches_2.txt");
	std::ofstream{folder.file("patches_2.txt")} << "kept";
	CHECK(heightmap::UnusedPatchesFile(folder.file("")) == "patches_3.txt");
}
