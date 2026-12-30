// characterisation of the files of a heightmap terrain as they are now: the description (terrain.yaml), the file of the surfaces
// next to it and the packs of the chunks (.tch), whole and damaged. the files go into a folder of the test

#include "stdafx.h"
#include "doctest.h"

#include "logcapture.h"
#include "scratch.h"

#include "scene/heightmapterrain.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using heightmap::chunk_data;
using heightmap::manifest;
using heightmap::no_layer;
using heightmap::pack_file;
using heightmap::surface_patch;

std::string content(std::string const &Path) {
	std::ifstream file{Path, std::ios::binary};
	return {std::istreambuf_iterator<char>{file}, {}};
}

std::vector<glm::dvec2> const square{{0.0, 0.0}, {10.0, 0.0}, {10.0, 10.5}, {0.0, 10.0}};

// Unread: what the description is told to have lost, empty for one read whole
manifest loaded(test::scratch_folder const &Folder, std::string_view const Text, std::string_view const Unread = {}) {
	manifest read;
	std::string error;
	auto const done{heightmap::load_manifest(Folder.write("terrain.yaml", Text), read, &error)};
	CHECK(done == Unread.empty());
	CHECK(error == Unread);
	return read;
}

// the description written and read again
manifest again(test::scratch_folder const &Folder, manifest const &Manifest) {
	std::string error;
	REQUIRE(heightmap::save_manifest(Folder.root() / "terrain.yaml", Manifest, &error));
	manifest read;
	REQUIRE(heightmap::load_manifest(Folder.root() / "terrain.yaml", read, &error));
	CHECK(error == "");
	return read;
}

std::vector<surface_patch> patchesOf(test::scratch_folder const &Folder, std::string_view const Text, std::string_view const Unread = {}) {
	std::vector<surface_patch> patches;
	std::string error;
	auto const done{heightmap::load_patches(Folder.write("patches.txt", Text), patches, &error)};
	CHECK(done == Unread.empty());
	CHECK(error == Unread);
	return patches;
}

// a chunk with everything a pack can hold
std::shared_ptr<chunk_data> full(heightmap::chunk_key const &Key) {
	auto chunk{chunk_data::make_flat(Key, 5.f, 0.f)};
	for (std::size_t i = 0; i < chunk->heights.size(); ++i)
		chunk->heights[i] = static_cast<float>(i % 40) * 0.25f;
	chunk->base = std::vector<float>(chunk->heights.size(), 2.5f);
	chunk->adjust = std::vector<float>(chunk->heights.size(), -0.5f);
	chunk->layers[0] = 3;
	chunk->layers[1] = 1;
	chunk->paint = 1;
	chunk->weights = {255, 0, 200, 5, 0, 255, 55, 250};
	chunk->ensure_holes();
	chunk->hole_mask[1234] = 255;
	chunk->grass = 1;
	chunk->grass_kinds[0] = 2;
	chunk->grass_density = {1, 2, 3, 4};
	return chunk;
}

void checkSame(chunk_data const &Read, chunk_data const &Written) {
	CHECK(Read.key == Written.key);
	CHECK(Read.cells == Written.cells);
	CHECK(Read.heights == Written.heights);
	CHECK(Read.base == Written.base);
	CHECK(Read.adjust == Written.adjust);
	CHECK(Read.paint == Written.paint);
	CHECK(Read.layers == Written.layers);
	CHECK(Read.weights == Written.weights);
	CHECK(Read.holes == Written.holes);
	CHECK(Read.hole_mask == Written.hole_mask);
	CHECK(Read.grass == Written.grass);
	CHECK(Read.grass_kinds == Written.grass_kinds);
	CHECK(Read.grass_density == Written.grass_density);
}

template <typename Type_> Type_ valueAt(std::string_view const Data, std::size_t const Offset) {
	Type_ value{};
	REQUIRE(Offset + sizeof(Type_) <= Data.size());
	std::memcpy(&value, Data.data() + Offset, sizeof(Type_));
	return value;
}

template <typename Type_> void putAt(std::string &Data, std::size_t const Offset, Type_ const Value) {
	REQUIRE(Offset + sizeof(Type_) <= Data.size());
	std::memcpy(Data.data() + Offset, &Value, sizeof(Type_));
}

// why the pack isn't opened, without the name of the file; empty when it is
std::string openError(test::scratch_folder const &Folder, std::string_view const Data) {
	auto const path{Folder.write("damaged.tch", Data)};
	pack_file pack;
	std::string error;
	if (pack.open(path, &error))
		return {};
	REQUIRE(error.starts_with(path + ": "));
	return error.substr(path.size() + 2);
}

// why the chunk (0, 0) isn't read, without the name of the file; empty when it is
std::string readError(test::scratch_folder const &Folder, std::string_view const Data) {
	auto const path{Folder.write("damaged.tch", Data)};
	pack_file pack;
	std::string error;
	REQUIRE(pack.open(path, &error));
	if (pack.read({0, 0}, &error) != nullptr)
		return {};
	auto const lead{path + ": chunk 0,0: "};
	REQUIRE(error.starts_with(lead));
	return error.substr(lead.size());
}

} // namespace

TEST_CASE("terrain description: an empty one has the defaults") {
	test::scratch_folder const folder{"terrain_empty"};
	auto const read{loaded(folder, "version: 1\n")};
	REQUIRE(read.layers.size() == 1);
	CHECK(read.layers[0].material == "grass");
	CHECK(read.water_material == "water");
	CHECK(read.compress);
	CHECK(read.spacing == 2.f);
	CHECK(read.water.empty());
	CHECK(read.patches.empty());
	CHECK(read.modifiers.empty());
	CHECK(read.grass.empty());
	CHECK(read.patches_file == "");
}

TEST_CASE("terrain description: the values are kept within what they can be, the entries of no use left out and told of") {
	test::scratch_folder const folder{"terrain_limits"};
	auto const read{loaded(folder, R"(spacing: 1.4
layers:
  - gravel
  - {material: sand, size: -3, rotation: 30}
  - {size: 4}
water:
  - {name: puddle, outline: [[0, 0], [1, 0]]}
  - {name: pond, level: 101.5, size: -1, outline: [[0, 0], [1, 0], [2], [1, 1]]}
patches:
  - {name: no outline, follow: true}
  - {name: short of heights, outline: [[0, 0], [1, 0], [1, 1]], grid: [0, 0, 1, 2, 2], heights: [1, 2, 3]}
  - {name: own heights, outline: [[0, 0], [1, 0], [1, 1]], grid: [5, 6, 0.01, 2, 2], heights: [1, 2, 3, 4]}
  - {name: follows, outline: [[0, 0], [1, 0], [1, 1]], follow: true}
  - {name: painted, outline: [[0, 0], [1, 0], [1, 1]], paint: true, feather: -1, noise: -1, noise_scale: 0, grass: -9}
modifiers:
  - {name: a point, points: [[0, 0, 1, 2]]}
  - {name: bank, points: [[0, 0, 1, 2], [9, 9, 9], [10, 0, 1, 2]], natural: {wander: -1, scale: 0}}
grass:
  - {name: odd, base: [2, -1, 0.5], tip: [1, 1], height: 0, variation: 3, width: 0, density: -5, bend: -1, seasonal: 7,
     archetype: tree, head_length: 5, head_width: 5, head_droop: 5, awns: 5, translucency: 5, sheen: 5, reach: 5000}
)", "entry 3 of \"layers\" isn't whole")};
	CHECK(read.spacing == 1.f);

	REQUIRE(read.layers.size() == 2);
	CHECK(read.layers[0].material == "gravel");
	CHECK(read.layers[1].material == "sand");
	CHECK(read.layers[1].size == 0.f);
	CHECK(read.layers[1].rotation == 30.f);

	REQUIRE(read.water.size() == 1);
	CHECK(read.water[0].name == "pond");
	CHECK(read.water[0].level == 101.5);
	CHECK(read.water[0].size == 0.f);
	CHECK(read.water[0].outline.size() == 3);

	REQUIRE(read.patches.size() == 3);
	CHECK(read.patches[0].name == "own heights");
	CHECK_FALSE(read.patches[0].follow);
	CHECK(read.patches[0].origin == glm::dvec2{5.0, 6.0});
	CHECK(read.patches[0].spacing == 0.1);
	CHECK(read.patches[0].heights == std::vector<float>{1.f, 2.f, 3.f, 4.f});
	CHECK(read.patches[1].name == "follows");
	CHECK(read.patches[1].spacing == 2.0);
	CHECK(read.patches[1].grass == -2);
	CHECK(read.patches[2].paint);
	CHECK(read.patches[2].follow);
	CHECK(read.patches[2].feather == 0.f);
	CHECK(read.patches[2].noise == 0.f);
	CHECK(read.patches[2].noise_scale == 0.5f);
	CHECK(read.patches[2].grass == -2);

	REQUIRE(read.modifiers.size() == 1);
	CHECK(read.modifiers[0].points.size() == 2);
	CHECK(read.modifiers[0].slope == 1.5);
	CHECK(read.modifiers[0].natural.wander == 0.0);
	CHECK(read.modifiers[0].natural.scale == 0.5);

	REQUIRE(read.grass.size() == 1);
	auto const &grass{read.grass[0]};
	CHECK(grass.base == glm::vec3{1.f, 0.f, 0.5f});
	CHECK(grass.tip == heightmap::grass_def{}.tip); // two numbers aren't a colour
	CHECK(grass.height == 0.01f);
	CHECK(grass.variation == 1.f);
	CHECK(grass.width == 0.001f);
	CHECK(grass.density == 0.f);
	CHECK(grass.bend == 0.f);
	CHECK(grass.seasonal == 1.f);
	CHECK(grass.archetype == heightmap::grass_archetype::blade);
	CHECK(grass.head_length == 1.f);
	CHECK(grass.head_width == 0.2f);
	CHECK(grass.head_droop == 1.f);
	CHECK(grass.awns == 0.5f);
	CHECK(grass.translucency == 1.f);
	CHECK(grass.sheen == 1.f);
	CHECK(grass.reach == 1000.f);
}

TEST_CASE("terrain description: one which can't be read changes nothing and says why") {
	test::scratch_folder const folder{"terrain_bad"};
	manifest read;
	read.spacing = 5.f;
	std::string error;
	for (auto const *text : {"layers: [grass\nwater: {", "version: one\n", "patches:\n  - {name: a, size: wide}\n"})
	{
		CAPTURE(text);
		error.clear();
		CHECK_FALSE(heightmap::load_manifest(folder.write("terrain.yaml", text), read, &error));
		CHECK_FALSE(error.empty());
		CHECK_FALSE(heightmap::load_manifest(folder.path("terrain.yaml"), read));
	}
	CHECK_FALSE(heightmap::load_manifest(folder.path("none.yaml"), read, &error));
	CHECK(read.spacing == 5.f);
	CHECK(read.layers.size() == 1);
}

TEST_CASE("terrain description: what is written reads back") {
	test::scratch_folder const folder{"terrain_again"};
	manifest written;
	written.version = 3;
	written.compress = false;
	written.spacing = 5.f;
	written.water_material = "river";
	written.layers = {{"grass", 0.f, 0.f}, {"gravel", 4.5f, 0.f}, {"sand", 0.f, 45.f}};
	heightmap::water_body pond;
	pond.name = "pond";
	pond.level = -1.125;
	pond.material = "mud";
	pond.size = 3.f;
	pond.outline = square;
	written.water = {pond};

	surface_patch own;
	own.name = "yard";
	own.material = "concrete";
	own.size = 6.f;
	own.rotation = -12.5f;
	own.lift = 0.02f;
	own.outline = square;
	own.origin = {-1.0, -2.0};
	own.spacing = 2.5;
	own.columns = 2;
	own.rows = 2;
	own.heights = {1.0004f, 2.f, 3.f, 4.f};
	own.shape = "curve 1 2";
	surface_patch follows;
	follows.name = "platform";
	follows.follow = true;
	follows.spacing = 0.5;
	follows.outline = square;
	follows.grass = 1;
	surface_patch painted;
	painted.name = "field";
	painted.follow = true;
	painted.paint = true;
	painted.spacing = 0.5;
	painted.feather = 3.f;
	painted.noise = 0.25f;
	painted.noise_scale = 7.f;
	painted.outline = square;
	painted.field = "tram=24 angle=12.5";
	written.patches = {own, follows, painted};

	heightmap::modifier bank;
	bank.name = "bank";
	bank.slope = 1.75;
	bank.reach = 30.0;
	bank.rounding = 0.5;
	bank.open_end = true;
	bank.natural.wander = 1.5;
	bank.points = {{{0.0, 1.0}, 2.0, 3.0}, {{100.0, 1.0}, 2.5, 3.5}};
	written.modifiers = {bank};
	written.grass = heightmap::grass_presets();
	written.grass[1].archetype = heightmap::grass_archetype::cereal;
	written.grass[1].head = {0.5f, 0.25f, 0.125f};
	written.grass[1].head_length = 0.5f;

	auto const read{again(folder, written)};
	CHECK(read.version == 3);
	CHECK_FALSE(read.compress);
	CHECK(read.spacing == 5.f);
	CHECK(read.water_material == "river");
	REQUIRE(read.layers.size() == 3);
	CHECK(read.layers[1].size == 4.5f);
	CHECK(read.layers[2].material == "sand");
	CHECK(read.layers[2].rotation == 45.f);
	REQUIRE(read.water.size() == 1);
	CHECK(read.water[0].level == -1.125);
	CHECK(read.water[0].material == "mud");
	CHECK(read.water[0].size == 3.f);
	CHECK(read.water[0].outline == square);

	REQUIRE(read.patches.size() == 3);
	CHECK(read.patches[0].material == "concrete");
	CHECK(read.patches[0].size == 6.f);
	CHECK(read.patches[0].rotation == -12.5f);
	CHECK(read.patches[0].lift == 0.02f);
	CHECK(read.patches[0].outline == square);
	CHECK(read.patches[0].origin == own.origin);
	CHECK(read.patches[0].spacing == 2.5);
	CHECK(read.patches[0].heights == std::vector<float>{1.f, 2.f, 3.f, 4.f}); // to the millimetre
	CHECK(read.patches[0].shape == "curve 1 2");
	CHECK_FALSE(read.patches[0].follow);
	CHECK(read.patches[1].follow);
	CHECK_FALSE(read.patches[1].paint);
	CHECK(read.patches[1].spacing == 0.5);
	CHECK(read.patches[1].grass == 1);
	CHECK(read.patches[2].paint);
	CHECK(read.patches[2].feather == 3.f);
	CHECK(read.patches[2].noise == 0.25f);
	CHECK(read.patches[2].noise_scale == 7.f);
	CHECK(read.patches[2].field == "tram=24 angle=12.5");
	CHECK(read.patches[2].spacing == 2.0); // not written for a painted one, which has no grid

	REQUIRE(read.modifiers.size() == 1);
	CHECK(read.modifiers[0].slope == 1.75);
	CHECK(read.modifiers[0].reach == 30.0);
	CHECK(read.modifiers[0].rounding == 0.5);
	CHECK_FALSE(read.modifiers[0].open_start);
	CHECK(read.modifiers[0].open_end);
	CHECK(read.modifiers[0].natural.wander == 1.5);
	CHECK(read.modifiers[0].natural.scale == 15.0);
	REQUIRE(read.modifiers[0].points.size() == 2);
	CHECK(read.modifiers[0].points[1].position == glm::dvec2{100.0, 1.0});
	CHECK(read.modifiers[0].points[1].formation == 2.5);
	CHECK(read.modifiers[0].points[1].half_width == 3.5);

	REQUIRE(read.grass.size() == heightmap::grass_presets().size());
	CHECK(read.grass[0].name == "meadow");
	CHECK(read.grass[0].tip == written.grass[0].tip);
	CHECK(read.grass[1].archetype == heightmap::grass_archetype::cereal);
	CHECK(read.grass[1].head == written.grass[1].head);
	CHECK(read.grass[1].head_length == 0.5f);
	CHECK(read.grass[4].width == written.grass[4].width);
	CHECK_FALSE(std::filesystem::exists(folder.path("patches.txt")));
}

TEST_CASE("terrain description: more than 200 surfaces go to a file of their own, those with own heights stay") {
	test::scratch_folder const folder{"terrain_many"};
	surface_patch follows;
	follows.follow = true;
	follows.outline = square;
	manifest written;
	written.patches.assign(heightmap::patches_inline, follows);
	CHECK(again(folder, written).patches_file == "");
	CHECK_FALSE(std::filesystem::exists(folder.path("patches.txt")));

	surface_patch own;
	own.name = "own";
	own.outline = square;
	own.columns = 2;
	own.rows = 2;
	own.heights = {0.f, 0.f, 0.f, 0.f};
	written.patches.push_back(own);
	auto const read{again(folder, written)};
	CHECK(read.patches_file == "patches.txt");
	CHECK(std::filesystem::exists(folder.path("patches.txt")));
	REQUIRE(read.patches.size() == heightmap::patches_inline + 1);
	// the ones of the description come first
	CHECK(read.patches[0].name == "own");
	CHECK(read.patches[1].follow);
}

TEST_CASE("terrain description: the file of the surfaces can only be one of its own folder") {
	test::scratch_folder const folder{"terrain_sidecar"};
	folder.write("patches.txt", "default\t\t0\t0\t0\t1\t0 0 1 0 1 1\n");
	folder.write("mine.txt", "mine\t\t0\t0\t0\t1\t0 0 1 0 1 1\n");
	folder.write("sub/mine.txt", "sub\t\t0\t0\t0\t1\t0 0 1 0 1 1\n");
	auto const named{loaded(folder, "patches_file: mine.txt\n")};
	CHECK(named.patches_file == "mine.txt");
	REQUIRE(named.patches.size() == 1);
	CHECK(named.patches[0].name == "mine");
	for (auto const *name : {"sub/mine.txt", "../mine.txt", "..", ".", "\"\""})
	{
		CAPTURE(name);
		test::log_capture const log;
		auto const read{loaded(folder, std::format("patches_file: {}\n", name))};
		CHECK(read.patches_file == "patches.txt");
		REQUIRE(read.patches.size() == 1);
		CHECK(read.patches[0].name == "default");
		auto const lines{log.lines()};
		REQUIRE(lines.size() == 1);
		CHECK(lines[0].find("isn't a plain file name, patches.txt used instead") != std::string::npos);
	}
}

TEST_CASE("terrain surfaces: the lines of their file") {
	test::scratch_folder const folder{"terrain_lines"};
	auto const patches{patchesOf(folder, "# a comment\n"
	                                     "\n"
	                                     "old\tsand\t4\t30\t0.1\t0.01\t0 0 5 0 5 5 7\r\n"
	                                     "too few fields\tsand\t4\t30\t0.1\t1\n"
	                                     "two points\tsand\t4\t30\t0.1\t1\t0 0 5 0\n"
	                                     "painted\t\t-4\t0\t0\t1\tpaint\t-2\t0.5\t0.1\t0 0 5 0 5 5\n"
	                                     "surface\tsand\t0\t0\t0\t1\tsurface\t1\t0\t4\t0 0 5 0 5 5\tcurve\t-7\ttram=24\n", "line 3 of patches.txt isn't a whole patch")};
	REQUIRE(patches.size() == 3);
	CHECK(patches[0].name == "old");
	CHECK(patches[0].material == "sand");
	CHECK(patches[0].size == 4.f);
	CHECK(patches[0].rotation == 30.f);
	CHECK(patches[0].lift == 0.1f);
	CHECK(patches[0].spacing == 0.1);
	CHECK(patches[0].follow);
	CHECK_FALSE(patches[0].paint);
	CHECK(patches[0].outline == std::vector<glm::dvec2>{{0.0, 0.0}, {5.0, 0.0}, {5.0, 5.0}}); // the odd number left out
	CHECK(patches[1].paint);
	CHECK(patches[1].size == 0.f);
	CHECK(patches[1].feather == 0.f);
	CHECK(patches[1].noise == 0.5f);
	CHECK(patches[1].noise_scale == 0.5f);
	CHECK(patches[1].grass == -2);
	CHECK_FALSE(patches[2].paint);
	CHECK(patches[2].shape == "curve");
	CHECK(patches[2].grass == -2);
	CHECK(patches[2].field == "tram=24");

	// added to those there; a file which isn't there gives none
	std::vector<surface_patch> kept(1);
	CHECK_FALSE(heightmap::load_patches(folder.path("patches.txt"), kept));
	CHECK(kept.size() == 4);
	CHECK_FALSE(heightmap::load_patches(folder.path("none.txt"), kept));
	CHECK(kept.size() == 4);
}

TEST_CASE("terrain surfaces: written with their outline to the centimetre, the last fields only where there is something in them") {
	test::scratch_folder const folder{"terrain_surfaces"};
	surface_patch plain;
	plain.name = "plain";
	plain.material = "sand";
	plain.follow = true;
	plain.outline = {{0.004, 0.0}, {5.126, 0.0}, {5.0, -5.5}};
	auto shaped{plain};
	shaped.name = "shaped";
	shaped.shape = "curve";
	auto grassy{plain};
	grassy.name = "grassy";
	grassy.paint = true;
	grassy.grass = 0;
	auto field{plain};
	field.name = "field";
	field.field = "tram=24";
	auto own{plain};
	own.follow = false;
	REQUIRE(heightmap::save_patches(folder.path("patches.txt"), {plain, shaped, own, grassy, field}));
	auto text{content(folder.path("patches.txt"))};
	std::erase(text, '\r'); // the line ends are those of the system
	auto const start{text.find('\n') + 1};
	CHECK(text[0] == '#');
	std::string const outline{"0.00 0.00 5.13 0.00 5.00 -5.50"};
	CHECK(text.substr(start) == "plain\tsand\t0\t0\t0\t1\tsurface\t1\t0\t4\t" + outline +
	                                "\n"
	                                "shaped\tsand\t0\t0\t0\t1\tsurface\t1\t0\t4\t" + outline +
	                                "\tcurve\n"
	                                "grassy\tsand\t0\t0\t0\t1\tpaint\t1\t0\t4\t" + outline +
	                                "\t\t0\n"
	                                "field\tsand\t0\t0\t0\t1\tsurface\t1\t0\t4\t" + outline + "\t\t-2\ttram=24\n");

	std::vector<surface_patch> read;
	REQUIRE(heightmap::load_patches(folder.path("patches.txt"), read));
	REQUIRE(read.size() == 4);
	CHECK(read[1].shape == "curve");
	CHECK(read[2].paint);
	CHECK(read[2].grass == 0);
	CHECK(read[3].field == "tram=24");
	CHECK(read[3].grass == -2);
}

TEST_CASE("terrain grass: the kinds of plants by their names, a blade for a name not known") {
	using enum heightmap::grass_archetype;
	for (auto const &[archetype, name] : std::vector<std::pair<heightmap::grass_archetype, std::string_view>>{
	         {blade, "blade"}, {cereal, "cereal"}, {awned, "awned"}, {panicle, "panicle"}, {rape, "rape"}, {stubble, "stubble"}, {straw, "straw"}})
	{
		CHECK(heightmap::grass_archetype_name(archetype) == name);
		CHECK(heightmap::grass_archetype_of(name) == archetype);
	}
	CHECK(heightmap::grass_archetype_name(count) == "blade");
	CHECK(heightmap::grass_archetype_of("Cereal") == blade);
	CHECK(heightmap::grass_archetype_of("") == blade);
}

TEST_CASE("terrain grass: the stems and the dead blades of the sward (gfx.grass.natural)") {
	// worked out for a kind which doesn't give them: a meadow flowers, a lawn is mown before it does
	heightmap::grass_def meadow;
	auto const worked{heightmap::GrassKind(meadow)};
	CHECK(worked.stems > 0.f);
	CHECK(worked.stemHeight > meadow.height);
	CHECK(worked.head_length > 0.f);
	CHECK(worked.head_width > 0.f);
	heightmap::grass_def lawn;
	lawn.height = 0.07f;
	CHECK(heightmap::GrassKind(lawn).stems == 0.f);
	// given, they are taken as they are, none too
	meadow.stems = 0.f;
	meadow.stemHeight = 0.8f;
	meadow.dead = 0.5f;
	auto const given{heightmap::GrassKind(meadow)};
	CHECK(given.stems == 0.f);
	CHECK(given.stemHeight == 0.8f);
	CHECK(given.dead == 0.5f);
	// a head set upright stays so, also through terrain.yaml, and isn't taken for one which isn't given
	CHECK(worked.head_droop > 0.f);
	meadow.head_droop = 0.f;
	CHECK(heightmap::GrassKind(meadow).head_droop == 0.f);
	heightmap::manifest written;
	written.grass = {meadow, lawn};
	test::scratch_folder const folder{"terrain_droop"};
	auto const read{again(folder, written)};
	REQUIRE(read.grass.size() == 2);
	CHECK(read.grass[0].head_droop == 0.f);
	CHECK(read.grass[1].head_droop < 0.f);
	// a crop has none of them, and its head is its own
	heightmap::grass_def crop;
	crop.archetype = heightmap::grass_archetype::cereal;
	auto const sown{heightmap::GrassKind(crop)};
	CHECK(sown.stems == 0.f);
	CHECK(sown.head_droop == 0.f);
	CHECK(sown.head_length == 0.f);
}

TEST_CASE("terrain grass: the presets of the line side keep their stems through terrain.yaml") {
	auto const &presets{heightmap::grass_presets()};
	heightmap::manifest written;
	written.grass = presets;
	test::scratch_folder const folder{"terrain_presets"};
	auto const read{again(folder, written)};
	REQUIRE(read.grass.size() == presets.size());
	for (std::size_t i = 0; i < presets.size(); ++i) {
		CAPTURE(presets[i].name);
		CHECK(read.grass[i].stems == doctest::Approx(presets[i].stems));
		CHECK(read.grass[i].stemHeight == doctest::Approx(presets[i].stemHeight));
		CHECK(read.grass[i].dead == doctest::Approx(presets[i].dead));
		CHECK(read.grass[i].head_width == doctest::Approx(presets[i].head_width));
		CHECK(read.grass[i].archetype == presets[i].archetype);
	}
}

TEST_CASE("terrain grass: the renderer takes the colours in linear rgb, the rest as it is") {
	heightmap::grass_def kind;
	kind.base = {0.f, 1.f, 2.f};
	kind.tip = {0.5f, -1.f, 0.25f};
	kind.archetype = heightmap::grass_archetype::awned;
	kind.awns = 0.125f;
	kind.reach = 40.f;
	auto const taken{heightmap::GrassKind(kind)};
	CHECK(taken.base == glm::vec3{0.f, 1.f, 1.f});
	CHECK(taken.tip.r == doctest::Approx(0.2176376f)); // 0.5 ^ 2.2
	CHECK(taken.tip.g == 0.f);
	CHECK(taken.tip.b == doctest::Approx(0.0473661f)); // 0.25 ^ 2.2
	CHECK(taken.archetype == 2);
	CHECK(taken.awns == 0.125f);
	CHECK(taken.reach == 40.f);
	CHECK(taken.height == kind.height);
	CHECK(taken.density == kind.density);
	CHECK(taken.seasonal == kind.seasonal);
}

TEST_CASE("terrain pack: the chunks written read back, packed or not") {
	test::scratch_folder const folder{"pack_again"};
	auto const first{full({-16, 31})}; // the corners of the pack (-1, 1)
	auto const last{chunk_data::make_flat({-1, 16}, 2.f, 7.5f)};
	for (auto const packed : {false, true})
	{
		CAPTURE(packed);
		auto const path{folder.path(packed ? "sub/packed.tch" : "stored.tch")};
		std::string error;
		// one of another pack, one which isn't valid and none at all are left out
		REQUIRE(heightmap::write_pack(path, {-1, 1}, {first, nullptr, chunk_data::make_flat({0, 16}, 5.f, 0.f), std::make_shared<chunk_data>(), last}, packed, &error));
		CHECK(error == "");
		CHECK_FALSE(std::filesystem::exists(path + ".tmp"));

		pack_file pack;
		REQUIRE(pack.open(path, &error));
		CHECK(pack.key() == heightmap::pack_key{-1, 1});
		CHECK(pack.chunks() == std::vector<heightmap::chunk_key>{{-1, 16}, {-16, 31}}); // rows of growing z
		CHECK(pack.chunk_cells() == std::vector<std::pair<heightmap::chunk_key, int>>{{{-1, 16}, 125}, {{-16, 31}, 50}});
		CHECK(pack.has({-16, 31}));
		CHECK_FALSE(pack.has({-15, 31}));
		CHECK_FALSE(pack.has({0, 16}));
		auto const readfirst{pack.read({-16, 31}, &error)};
		REQUIRE(readfirst != nullptr);
		checkSame(*readfirst, *first);
		auto const readlast{pack.read({-1, 16}, &error)};
		REQUIRE(readlast != nullptr);
		checkSame(*readlast, *last);
		CHECK(pack.read({-15, 31}, &error) == nullptr);
		CHECK(error == path + ": chunk -15,31: not in the file");
		CHECK(pack.read({-15, 31}) == nullptr);
	}
	CHECK(std::filesystem::file_size(folder.path("sub/packed.tch")) < std::filesystem::file_size(folder.path("stored.tch")));
}

TEST_CASE("terrain pack: what a chunk has without use isn't written") {
	test::scratch_folder const folder{"pack_useless"};
	auto chunk{full({0, 0})};
	chunk->layers[1] = no_layer; // paint of a single material
	chunk->base.pop_back(); // not of the grid: the touch-ups go with it
	chunk->hole_mask.pop_back();
	chunk->grass_density.pop_back();
	REQUIRE(heightmap::write_pack(folder.path("a.tch"), {0, 0}, {chunk}, true));
	pack_file pack;
	REQUIRE(pack.open(folder.path("a.tch")));
	auto const read{pack.read({0, 0})};
	REQUIRE(read != nullptr);
	CHECK(read->heights == chunk->heights);
	CHECK(read->paint == 0);
	CHECK(read->layers[0] == 3);
	CHECK(read->weights.empty());
	CHECK(read->base.empty());
	CHECK(read->adjust.empty());
	CHECK(read->holes == 0);
	CHECK(read->grass == 0);
}

TEST_CASE("terrain pack: a chunk given twice is the last of the two") {
	test::scratch_folder const folder{"pack_twice"};
	REQUIRE(heightmap::write_pack(folder.path("a.tch"), {0, 0}, {chunk_data::make_flat({3, 4}, 5.f, 1.f), chunk_data::make_flat({3, 4}, 5.f, 2.f)}, false));
	pack_file pack;
	REQUIRE(pack.open(folder.path("a.tch")));
	REQUIRE(pack.chunks().size() == 1);
	CHECK(pack.read({3, 4})->heights[0] == 2.f);
}

TEST_CASE("terrain pack: a file which isn't a pack isn't opened, and it's told why") {
	test::scratch_folder const folder{"pack_header"};
	REQUIRE(heightmap::write_pack(folder.path("good.tch"), {0, 0}, {chunk_data::make_flat({0, 0}, 5.f, 1.f)}, false));
	auto const good{content(folder.path("good.tch"))};
	REQUIRE(openError(folder, good) == "");
	// the header as the description of the file gives it
	CHECK(good.substr(0, 4) == "TCH1");
	CHECK(valueAt<std::uint32_t>(good, 4) == 1);
	CHECK(valueAt<std::uint32_t>(good, 16) == 16);
	CHECK(valueAt<float>(good, 20) == 250.f);
	auto const index{valueAt<std::uint64_t>(good, 24)};
	CHECK(good.size() == index + 256u * 16u);

	pack_file pack;
	std::string error;
	CHECK_FALSE(pack.open(folder.path("none.tch"), &error));
	CHECK(error == folder.path("none.tch") + ": can't open the file");
	CHECK(pack.chunks().empty());

	CHECK(openError(folder, good.substr(0, 63)) == "the file is too short");
	auto damaged{good};
	damaged[0] = 'X';
	CHECK(openError(folder, damaged) == "not a terrain chunks file");
	damaged = good;
	putAt<std::uint32_t>(damaged, 4, 2);
	CHECK(openError(folder, damaged) == "unsupported version 2");
	damaged = good;
	putAt<std::uint32_t>(damaged, 16, 8);
	CHECK(openError(folder, damaged) == "unsupported chunk layout");
	damaged = good;
	putAt<float>(damaged, 20, 500.f);
	CHECK(openError(folder, damaged) == "unsupported chunk layout");
	CHECK(openError(folder, good.substr(0, good.size() - 1)) == "damaged chunk index");
	damaged = good;
	putAt<std::uint32_t>(damaged, index + 8, 65); // slices of the first chunk
	CHECK(openError(folder, damaged) == "damaged chunk index");
	damaged = good;
	putAt<std::uint64_t>(damaged, index, good.size() - 10); // the place of its table
	CHECK(openError(folder, damaged) == "damaged slice table");
	damaged = good;
	putAt<std::uint32_t>(damaged, valueAt<std::uint64_t>(good, index) + 16, 0x7fffffffu); // the size of its first slice
	CHECK(openError(folder, damaged) == "damaged slice table");
}

TEST_CASE("terrain pack: a damaged slice is told of by its kind") {
	test::scratch_folder const folder{"pack_slices"};
	REQUIRE(heightmap::write_pack(folder.path("good.tch"), {0, 0}, {full({0, 0})}, true));
	auto const good{content(folder.path("good.tch"))};
	REQUIRE(readError(folder, good) == "");
	auto const table{static_cast<std::size_t>(valueAt<std::uint64_t>(good, valueAt<std::uint64_t>(good, 24)))};
	// the slices in the order they're written
	std::vector<std::pair<std::string, std::string>> const slices{
	    {"CHNK", "damaged chunk header"}, {"HGHT", "damaged heights"}, {"HBAS", "damaged base heights"}, {"HADJ", "damaged touch-ups"},
	    {"SPLT", "damaged paint"},        {"HOLE", "damaged holes"},   {"GRAS", "damaged grass"},
	};
	REQUIRE(valueAt<std::uint32_t>(good, static_cast<std::size_t>(valueAt<std::uint64_t>(good, 24)) + 8) == slices.size());
	for (std::size_t i = 0; i < slices.size(); ++i)
	{
		auto const &[tag, message] = slices[i];
		CAPTURE(tag);
		auto const entry{table + i * 32};
		CHECK(good.substr(entry, 4) == tag);
		auto damaged{good};
		putAt<std::uint32_t>(damaged, entry + 24, valueAt<std::uint32_t>(good, entry + 24) + 1); // the checksum
		CHECK(readError(folder, damaged) == message);
		damaged = good;
		putAt<std::uint32_t>(damaged, entry + 4, 2); // an unknown way of packing
		CHECK(readError(folder, damaged) == message);
		damaged = good;
		putAt<std::uint64_t>(damaged, entry + 8, good.size()); // data past the end of the file
		CHECK(readError(folder, damaged) == message);
	}

	// the slices of a kind which isn't known are passed over
	auto unknown{good};
	unknown.replace(table + 3 * 32, 4, "HNEW"); // the touch-ups
	CHECK(readError(folder, unknown) == "");
	unknown = good;
	unknown.replace(table + 32, 4, "HNEW"); // the heights
	CHECK(readError(folder, unknown) == "incomplete chunk");
	unknown = good;
	unknown.replace(table + 4 * 32, 4, "HNEW"); // the paint the header tells of
	CHECK(readError(folder, unknown) == "damaged paint");
	unknown = good;
	unknown.replace(table, 4, "HNEW"); // the header
	CHECK(readError(folder, unknown) == "incomplete chunk");
}

TEST_CASE("terrain pack: the cells of a chunk whose header can't be read are 0") {
	test::scratch_folder const folder{"pack_cells"};
	REQUIRE(heightmap::write_pack(folder.path("good.tch"), {0, 0}, {chunk_data::make_flat({0, 0}, 5.f, 1.f), chunk_data::make_flat({1, 0}, 1.f, 1.f)}, false));
	auto data{content(folder.path("good.tch"))};
	auto const table{static_cast<std::size_t>(valueAt<std::uint64_t>(data, valueAt<std::uint64_t>(data, 24)))};
	putAt<std::uint32_t>(data, table + 24, valueAt<std::uint32_t>(data, table + 24) + 1);
	pack_file pack;
	REQUIRE(pack.open(folder.write("damaged.tch", data)));
	CHECK(pack.chunk_cells() == std::vector<std::pair<heightmap::chunk_key, int>>{{{0, 0}, 0}, {{1, 0}, 250}});
}
