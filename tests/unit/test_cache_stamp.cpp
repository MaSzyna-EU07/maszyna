#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "scene/cachestamp.h"
#include "world/worldcache.h"

#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

// the cache of the shapes and the height layer given the source hash of the logic cache the editor patched after a save, when the
// edits leave them as a full build would make them (docs/world-format-eu07.md, section 10, E2)
using namespace scene;
using cache_stamp::Outcome;

namespace {

SaveEdit edit(SaveEditKind const Kind, std::string Text, instance_handle const Instance = 0) {
	SaveEdit result;
	result.file = "td.scn";
	result.begin = 100;
	result.end = 140;
	result.text = std::move(Text);
	result.kind = Kind;
	result.instance = Instance;
	return result;
}

// the templates of the scenery, by their names
std::function<std::optional<std::string>(std::string_view)> templates(std::map<std::string, std::string, std::less<>> const &Files) {
	return [&Files](std::string_view const File) -> std::optional<std::string> {
		if (auto const found{Files.find(File)}; found != Files.end())
			return found->second;
		return std::nullopt;
	};
}

std::string refusal(std::vector<SaveEdit> const &Edits, std::map<std::string, std::string, std::less<>> const &Files = {}) {
	return cache_stamp::Refusal(Edits, templates(Files));
}

constexpr std::uint64_t oldSource{0x0123'4567'89AB'CDEFULL};
constexpr std::uint64_t newSource{0xFEDC'BA98'7654'3210ULL};
constexpr std::uint64_t engine{0x1122'3344'5566'7788ULL};

// a cache file of the source hash, with a block and a package block, as a cache of the shapes or a height layer holds them
std::string cacheBytes(std::uint64_t const Source, world_cache::layer_kind const Layer) {
	world_cache::file_contents contents;
	contents.header.body = world_geometry::body::plane();
	contents.header.layer = Layer;
	contents.header.engine_hash = engine;
	contents.header.source_hash = Source;
	contents.names = {"", "grass"};
	world_cache::chunk chunk;
	chunk.tag = world_cache::four_cc('S', 'H', 'P', 'S');
	for (int index = 0; index < 5000; ++index)
		chunk.data.push_back(static_cast<std::byte>(index * 7 % 251));
	contents.tiles.push_back({world_geometry::plane_tile_at({}, 13), 0, 0, -1.0f, 1.0f, {chunk}});
	world_cache::package_block block;
	block.tag = world_cache::four_cc('S', 'E', 'C', 'R');
	block.data = {std::byte{1}, std::byte{2}, std::byte{3}};
	contents.package.push_back(block);
	std::ostringstream output;
	REQUIRE(world_cache::write(output, contents).empty());
	return output.str();
}

std::string read(std::string const &File) {
	std::ifstream input{File, std::ios::binary};
	return {std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
}

// the bytes the re-stamp writes: the source hash, little-endian, at its offset in the header
std::string stamped(std::string Bytes, std::uint64_t const Source) {
	for (std::size_t index = 0; index < 8; ++index)
		Bytes[world_cache::source_hash_offset + index] = static_cast<char>((Source >> (8 * index)) & 0xFF);
	return Bytes;
}

// the caches tied to a logic cache with world.terrain and the height layer, in the folder, of a scenery with terrain
cache_stamp::TiedCaches tiedCaches(test::scratch_folder const &Folder) {
	cache_stamp::TiedCaches caches;
	caches.shapes = true;
	caches.heights = true;
	caches.terrain = true;
	caches.files = {Folder.path("td.shapes.eu07"), engine, Folder.path("td.heights.eu07"), engine};
	caches.oldSource = oldSource;
	caches.newSource = newSource;
	return caches;
}

world_cache::file_header header(std::string const &File) {
	std::ifstream input{File, std::ios::binary};
	world_cache::reader reader;
	REQUIRE(reader.open(input).empty());
	return reader.header();
}

} // namespace

TEST_SUITE("cache stamp") {

TEST_CASE("cache stamp: moves of nodes which make no shapes leave the shapes and the heights as they were") {
	CHECK(refusal({edit(SaveEditKind::node, "node 1000 0 dom model 10.5 0 -20 90 dom.t3d none endmodel")}).empty());
	CHECK(refusal({edit(SaveEditKind::node, "node -1 0 memcell1 memcell 1 2 3 text 0 0 track1 endmemcell")}).empty());
	CHECK(refusal({edit(SaveEditKind::node, "node -1 0 t1 track normal 100 1.435 0.25 25 20 0 1.5 vis\n"
	                                        "rail_screw_used1 4 tpbps-new2 0.2 0.5 1.1\n0 0 0 0 0 0 0 0 0 0 100 0 0 endtrack")})
	          .empty());
	CHECK(refusal({edit(SaveEditKind::node, "node 500 0 lamp traction none 0 0 0 0 0 0 endtraction")}).empty());
	CHECK(refusal({edit(SaveEditKind::node, "node -1 0 ev1 eventlauncher 1 2 3 10 none 0 ev endeventlauncher")}).empty());
	CHECK(refusal({edit(SaveEditKind::node, "node 300 0 bell sound 1 2 3 bell.wav endsound")}).empty());
	// the comment lines of editor data, written or rewritten
	CHECK(refusal({edit(SaveEditKind::mark, "//$c 1 2 3 0 0 0\r\n"), edit(SaveEditKind::mark, "")}).empty());
	// a model written with a comment inside, and its name in quotes
	CHECK(refusal({edit(SaveEditKind::node, "node 2000 0 \"dom 2\" model /* moved */ 1 2 3 0 dom.t3d none endmodel // here")}).empty());
}

TEST_CASE("cache stamp: an include of a template of models only, moved, leaves them as they were") {
	std::map<std::string, std::string, std::less<>> const files{
	    {"tree.inc", "// a tree\r\nnode 3000 0 none model 0 0 0 (p4) (p1) (p2) endmodel\r\nnode 1500 0 none model 0 0 0 0 trunk.t3d none endmodel\r\n"}};
	CHECK(refusal({edit(SaveEditKind::include, "include tree.inc sosna1.t3d sosna1 1.2 45 end", 3)}, files).empty());
	CHECK(refusal({edit(SaveEditKind::mark, "//$c 0 0 0 0 0 0\n"), edit(SaveEditKind::include, "include tree.inc a b 1 2 end", 3),
	               edit(SaveEditKind::node, "node 1000 0 dom model 1 2 3 0 dom.t3d none endmodel")},
	              files)
	          .empty());
}

TEST_CASE("cache stamp: an edit of a shape, of 3d terrain or of what isn't seen refuses the re-stamp") {
	CHECK(refusal({}) == "the save listed no edits");
	CHECK(refusal({edit(SaveEditKind::shape, "")}) == "a shape removed in td.scn");
	CHECK(refusal({edit(SaveEditKind::node, "")}) == "a node removed in td.scn");
	CHECK(refusal({edit(SaveEditKind::node, "node -1 0 none triangles material grass endmaterial 0 0 0 0 1 0 0 0 end endtri")}) ==
	      "the edit of td.scn holds a node of the kind triangles");
	CHECK(refusal({edit(SaveEditKind::node, "node -1 0 none triangle_strip grass 0 0 0 0 1 0 0 0 endtri")}) ==
	      "the edit of td.scn holds a node of the kind triangle_strip");
	CHECK(refusal({edit(SaveEditKind::node, "node 1000 -1 teren model 0 0 0 0 teren.t3d none endmodel")}) ==
	      "the edit of td.scn holds a model of 3d terrain");
	// the roads, the sweeps and the lines aren't among the kinds known to make no shape before the cache
	CHECK(refusal({edit(SaveEditKind::node, "node -1 0 r1 road 1 2 3 endroad")}) == "the edit of td.scn holds a node of the kind road");
	CHECK(refusal({edit(SaveEditKind::node, "node -1 0 s1 sweep 1 2 3 endsweep")}) == "the edit of td.scn holds a node of the kind sweep");
	CHECK(refusal({edit(SaveEditKind::node, "node -1 0 none lines grass 0 0 0 1 1 1 endline")}) ==
	      "the edit of td.scn holds a node of the kind lines");
	CHECK(refusal({edit(SaveEditKind::node, "node 1000 0 dom")}) == "the edit of td.scn holds a node definition cut short");
	CHECK(refusal({edit(SaveEditKind::addition, "include budynek.inc 1 2 3 end\r\n")}) == "the edit of td.scn holds an include");
	// one refusing edit refuses the save
	CHECK(refusal({edit(SaveEditKind::mark, "//$c 0 0 0 0 0 0\n"), edit(SaveEditKind::shape, "")}) == "a shape removed in td.scn");
}

TEST_CASE("cache stamp: an include of a template which may make shapes, or isn't seen, refuses the re-stamp") {
	std::map<std::string, std::string, std::less<>> const files{
	    {"tree.inc", "node 3000 0 none model 0 0 0 0 (p1) none endmodel\r\n"},
	    {"skarpa.inc", "node 3000 0 none model 0 0 0 0 dom.t3d none endmodel\r\nnode -1 0 none triangles grass\r\n0 0 0 0 1 0 0 0 endtri\r\n"},
	    {"teren.inc", "node (p1) (p2) none model 0 0 0 0 teren.t3d none endmodel\r\n"},
	    {"stacja.inc", "include peron.inc (p1) end\r\n"},
	    {"rodzaj.inc", "node 100 0 none (p1) 0 0 0 end(p1)\r\n"}};
	CHECK(refusal({edit(SaveEditKind::include, "include skarpa.inc 1 end", 2)}, files) ==
	      "the template skarpa.inc included in td.scn holds a node of the kind triangles");
	CHECK(refusal({edit(SaveEditKind::include, "include teren.inc -1 0 end", 2)}, files) ==
	      "the template teren.inc included in td.scn holds a model of the range (p2)");
	CHECK(refusal({edit(SaveEditKind::include, "include stacja.inc 1 end", 2)}, files) ==
	      "the template stacja.inc included in td.scn holds an include");
	CHECK(refusal({edit(SaveEditKind::include, "include rodzaj.inc model end", 2)}, files) ==
	      "the template rodzaj.inc included in td.scn holds a node of the kind (p1)");
	CHECK(refusal({edit(SaveEditKind::include, "include brak.inc 1 end", 2)}, files) == "the template brak.inc included in td.scn can't be read");
	// an include of a layer, or the text of a merged layer in its place, isn't followed
	CHECK(refusal({edit(SaveEditKind::include, "include tree.inc 1 end", 0)}, files) == "an include of a layer, or one removed, in td.scn");
	CHECK(refusal({edit(SaveEditKind::include, "", 2)}, files) == "an include of a layer, or one removed, in td.scn");
}

TEST_CASE("cache stamp: the re-stamp writes the 8 bytes of the source hash and nothing else") {
	test::scratch_folder folder{"cache_stamp_bytes"};
	auto const before{cacheBytes(oldSource, world_cache::layer_kind::surroundings)};
	auto const file{folder.write("td.shapes.eu07", before)};
	auto const result{cache_stamp::Restamp(file, engine, oldSource, newSource)};
	CHECK(result.outcome == Outcome::restamped);
	CHECK(result.reason.empty());
	auto const after{read(file)};
	REQUIRE(after.size() == before.size());
	CHECK(after == stamped(before, newSource));
	// the very bytes the writer writes for a header of the new source hash
	CHECK(after == cacheBytes(newSource, world_cache::layer_kind::surroundings));
	auto const written{header(file)};
	CHECK(written.source_hash == newSource);
	CHECK(written.engine_hash == engine);
	CHECK_FALSE(std::filesystem::exists(file + ".tmp"));
	// once more: it holds the new source hash already
	CHECK(cache_stamp::Restamp(file, engine, oldSource, newSource).outcome == Outcome::restamped);
	CHECK(read(file) == after);
}

TEST_CASE("cache stamp: a file not made with the logic cache replaced, or none, is left as it is") {
	test::scratch_folder folder{"cache_stamp_foreign"};
	auto const other{cacheBytes(oldSource + 1, world_cache::layer_kind::terrain_heights)};
	std::filesystem::path const stale{folder.write("stale.heights.eu07", other)};
	auto const result{cache_stamp::Restamp(stale, engine, oldSource, newSource)};
	CHECK(result.outcome == Outcome::foreign);
	CHECK(result.reason == "it wasn't made with the logic cache replaced");
	CHECK(read(stale.string()) == other);
	auto const text{folder.write("text.shapes.eu07", std::string(100, 'x'))};
	CHECK(cache_stamp::Restamp(text, engine, oldSource, newSource).outcome == Outcome::foreign);
	CHECK(read(text) == std::string(100, 'x'));
	auto const cut{folder.write("cut.shapes.eu07", std::string_view(cacheBytes(oldSource, world_cache::layer_kind::surroundings)).substr(0, 50))};
	CHECK(cache_stamp::Restamp(cut, engine, oldSource, newSource).outcome == Outcome::foreign);
	CHECK(cache_stamp::Restamp(folder.path("none.shapes.eu07"), engine, oldSource, newSource).outcome == Outcome::absent);
	CHECK_FALSE(std::filesystem::exists(folder.path("none.shapes.eu07")));
}

TEST_CASE("cache stamp: the height layer and the cache of the shapes are re-stamped together, the heights first") {
	test::scratch_folder folder{"cache_stamp_tied"};
	auto const shapes{folder.write("td.shapes.eu07", cacheBytes(oldSource, world_cache::layer_kind::surroundings))};
	auto const heights{folder.write("td.heights.eu07", cacheBytes(oldSource, world_cache::layer_kind::terrain_heights))};
	auto const result{cache_stamp::RestampTied({shapes, engine, heights, engine}, oldSource, newSource)};
	CHECK(result.heights.outcome == Outcome::restamped);
	CHECK(result.shapes.outcome == Outcome::restamped);
	CHECK(header(shapes).source_hash == newSource);
	CHECK(header(heights).source_hash == newSource);
	// no height layer: the cache of the shapes alone
	std::filesystem::remove(heights);
	auto const shapesonly{cache_stamp::RestampTied({shapes, engine, heights, engine}, newSource, oldSource)};
	CHECK(shapesonly.heights.outcome == Outcome::absent);
	CHECK(shapesonly.shapes.outcome == Outcome::restamped);
	CHECK(header(shapes).source_hash == oldSource);
}

TEST_CASE("cache stamp: a cache file of another build is left as it is, whatever its source hash") {
	test::scratch_folder folder{"cache_stamp_engine"};
	auto const before{cacheBytes(oldSource, world_cache::layer_kind::surroundings)};
	std::filesystem::path const file{folder.write("td.shapes.eu07", before)};
	auto const result{cache_stamp::Restamp(file, engine + 1, oldSource, newSource)};
	CHECK(result.outcome == Outcome::foreign);
	CHECK(result.reason == "it was made by another build");
	CHECK(read(file.string()) == before);
}

TEST_CASE("cache stamp: after the patch of the logic cache, the caches tied to it are current only when given its new source hash") {
	test::scratch_folder folder{"cache_stamp_after_patch"};
	auto caches{tiedCaches(folder)};
	auto const shapesbefore{cacheBytes(oldSource, world_cache::layer_kind::surroundings)};
	auto const heightsbefore{cacheBytes(oldSource, world_cache::layer_kind::terrain_heights)};
	folder.write("td.shapes.eu07", shapesbefore);
	folder.write("td.heights.eu07", heightsbefore);
	std::vector edits{edit(SaveEditKind::node, "node 1000 0 dom model 10.5 0 -20 90 dom.t3d none endmodel")};
	auto const untouched{[&folder, &shapesbefore, &heightsbefore]() {
		CHECK(read(folder.path("td.shapes.eu07")) == shapesbefore);
		CHECK(read(folder.path("td.heights.eu07")) == heightsbefore);
	}};
	SUBCASE("both given it") {
		auto const after{cache_stamp::RestampAfterPatch(caches, edits, templates({}))};
		CHECK(after.stale.empty());
		REQUIRE(after.files.has_value());
		CHECK(header(caches.files.shapes).source_hash == newSource);
		CHECK(header(caches.files.heights).source_hash == newSource);
	}
	SUBCASE("none tied: the logic cache written without world.terrain") {
		caches.shapes = false;
		edits.push_back(edit(SaveEditKind::shape, ""));
		auto const after{cache_stamp::RestampAfterPatch(caches, edits, templates({}))};
		CHECK(after.stale.empty());
		CHECK_FALSE(after.files.has_value());
		untouched();
	}
	SUBCASE("the edits make shapes") {
		edits.push_back(edit(SaveEditKind::shape, ""));
		auto const after{cache_stamp::RestampAfterPatch(caches, edits, templates({}))};
		CHECK(after.stale == "the caches of the shapes and the heights aren't given the new source hash: a shape removed in td.scn");
		CHECK_FALSE(after.files.has_value());
		untouched();
	}
	SUBCASE("the cache of the shapes of another build") {
		caches.files.shapesEngine = engine + 1;
		auto const after{cache_stamp::RestampAfterPatch(caches, edits, templates({}))};
		CHECK(after.stale == "the cache of the shapes isn't current");
		REQUIRE(after.files.has_value());
		CHECK(after.files->shapes.outcome == Outcome::foreign);
		CHECK(read(caches.files.shapes) == shapesbefore);
	}
	SUBCASE("no cache of the shapes") {
		std::filesystem::remove(caches.files.shapes);
		auto const after{cache_stamp::RestampAfterPatch(caches, edits, templates({}))};
		CHECK(after.stale == "the cache of the shapes isn't current");
		REQUIRE(after.files.has_value());
		CHECK(after.files->shapes.outcome == Outcome::absent);
	}
	SUBCASE("a height layer made with another logic cache") {
		folder.write("td.heights.eu07", cacheBytes(oldSource + 1, world_cache::layer_kind::terrain_heights));
		auto const after{cache_stamp::RestampAfterPatch(caches, edits, templates({}))};
		CHECK(after.stale == "the height layer isn't current");
		REQUIRE(after.files.has_value());
		CHECK(after.files->heights.outcome == Outcome::foreign);
		CHECK(after.files->shapes.outcome == Outcome::restamped);
	}
	SUBCASE("no height layer, of a scenery with terrain") {
		std::filesystem::remove(caches.files.heights);
		CHECK(cache_stamp::RestampAfterPatch(caches, edits, templates({})).stale == "the height layer isn't current");
	}
	SUBCASE("no height layer, of a scenery with no terrain to make one of") {
		std::filesystem::remove(caches.files.heights);
		caches.terrain = false;
		CHECK(cache_stamp::RestampAfterPatch(caches, edits, templates({})).stale.empty());
	}
	SUBCASE("a height layer left from before, of a scenery with no terrain: a full build makes none, and leaves the file") {
		auto const foreign{cacheBytes(oldSource + 1, world_cache::layer_kind::terrain_heights)};
		folder.write("td.heights.eu07", foreign);
		caches.terrain = false;
		auto const after{cache_stamp::RestampAfterPatch(caches, edits, templates({}))};
		CHECK(after.stale.empty());
		REQUIRE(after.files.has_value());
		CHECK(after.files->heights.outcome == Outcome::foreign);
		CHECK(after.files->shapes.outcome == Outcome::restamped);
		CHECK(read(caches.files.heights) == foreign);
	}
	SUBCASE("no height layer made with the cache of the shapes") {
		folder.write("td.heights.eu07", cacheBytes(oldSource + 1, world_cache::layer_kind::terrain_heights));
		caches.heights = false;
		CHECK(cache_stamp::RestampAfterPatch(caches, edits, templates({})).stale.empty());
	}
}

#ifdef _WIN32
// the game reads the caches with std::ifstream, which shares the file for reading and writing but not for deleting
TEST_CASE("cache stamp: a file the game holds open is re-stamped in place, and the game reads the new source hash") {
	test::scratch_folder folder{"cache_stamp_held"};
	auto const before{cacheBytes(oldSource, world_cache::layer_kind::surroundings)};
	auto const file{folder.write("td.shapes.eu07", before)};
	std::ifstream game{file, std::ios::binary};
	REQUIRE(game.is_open());
	CHECK(cache_stamp::Restamp(file, engine, oldSource, newSource).outcome == Outcome::restamped);
	game.seekg(0);
	std::string const seen{std::istreambuf_iterator<char>{game}, std::istreambuf_iterator<char>{}};
	CHECK(seen == stamped(before, newSource));
}

TEST_CASE("cache stamp: a file which can be neither written nor replaced is left as it was, with the shapes after the heights") {
	test::scratch_folder folder{"cache_stamp_locked"};
	auto const shapesbefore{cacheBytes(oldSource, world_cache::layer_kind::surroundings)};
	auto const heightsbefore{cacheBytes(oldSource, world_cache::layer_kind::terrain_heights)};
	auto const shapes{folder.write("td.shapes.eu07", shapesbefore)};
	auto const heights{folder.write("td.heights.eu07", heightsbefore)};
	// another process reads the height layer and lets nobody write or remove it
	auto const wide{std::filesystem::path{heights}.wstring()};
	auto *handle{::CreateFileW(wide.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr)};
	REQUIRE(handle != INVALID_HANDLE_VALUE);
	auto const result{cache_stamp::RestampTied({shapes, engine, heights, engine}, oldSource, newSource)};
	::CloseHandle(handle);
	CHECK(result.heights.outcome == Outcome::failed);
	CHECK(result.heights.reason.ends_with("it's left as it was"));
	CHECK(result.shapes.outcome == Outcome::failed);
	CHECK(read(heights) == heightsbefore);
	CHECK(read(shapes) == shapesbefore);
	CHECK_FALSE(std::filesystem::exists(heights + ".tmp"));
}

TEST_CASE("cache stamp: after the patch of the logic cache, a height layer which can't be written leaves the caches stale") {
	test::scratch_folder folder{"cache_stamp_after_patch_locked"};
	auto const caches{tiedCaches(folder)};
	folder.write("td.shapes.eu07", cacheBytes(oldSource, world_cache::layer_kind::surroundings));
	folder.write("td.heights.eu07", cacheBytes(oldSource, world_cache::layer_kind::terrain_heights));
	auto const wide{std::filesystem::path{caches.files.heights}.wstring()};
	auto *handle{::CreateFileW(wide.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr)};
	REQUIRE(handle != INVALID_HANDLE_VALUE);
	auto const after{cache_stamp::RestampAfterPatch(caches, std::vector{edit(SaveEditKind::mark, "//$c 0 0 0 0 0 0\n")}, templates({}))};
	::CloseHandle(handle);
	CHECK(after.stale == "the cache of the shapes isn't current");
	REQUIRE(after.files.has_value());
	CHECK(after.files->heights.outcome == Outcome::failed);
	CHECK(after.files->shapes.outcome == Outcome::failed);
}
#endif

// a file that can't be opened for writing: on Windows it can't be replaced either, elsewhere the folder lets a copy replace it
TEST_CASE("cache stamp: a read-only file is replaced by a copy re-stamped where it can be, and is left as it was where it can't") {
	test::scratch_folder folder{"cache_stamp_readonly"};
	auto const before{cacheBytes(oldSource, world_cache::layer_kind::surroundings)};
	std::filesystem::path const file{folder.write("td.shapes.eu07", before)};
	using enum std::filesystem::perms;
	std::filesystem::permissions(file, owner_read | group_read | others_read, std::filesystem::perm_options::replace);
	auto const result{cache_stamp::Restamp(file, engine, oldSource, newSource)};
	std::filesystem::permissions(file, owner_read | owner_write, std::filesystem::perm_options::add);
#ifdef _WIN32
	CHECK(result.outcome == Outcome::failed);
	CHECK(result.reason.ends_with("it's left as it was"));
	CHECK(read(file.string()) == before);
#else
	CHECK(result.outcome == Outcome::restamped);
	CHECK(read(file.string()) == stamped(before, newSource));
#endif
	CHECK_FALSE(std::filesystem::exists(folder.path("td.shapes.eu07.tmp")));
}

} // TEST_SUITE
