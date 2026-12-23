#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/mappedfile.h"
#include "utilities/parser.h"
#include "world/worldimport.h"
#include "world/worldlogiccache.h"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <ranges>
#include <set>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// the cache of the logic of a scenery (world/worldlogiccache.h): the tape of the parser, in package blocks of a cache file, read
// back only while the build, the files and the settings are those it was made from

namespace {

// read_split() with the tapes of its shared segments read, which it leaves in their files (world_logic_cache::ReadSegment())
std::string readSplitTapes(std::string const &cacheFile, std::string const &sceneryFolder, std::uint64_t const engine, world_logic_cache::load_settings const &settings,
                           std::vector<world_logic_cache::segment> &segments, world_logic_cache::statement_table &table, bool const absentStamped = false) {
	if (auto const reason{world_logic_cache::read_split(cacheFile, sceneryFolder, engine, settings, segments, table, absentStamped)}; !reason.empty())
		return reason;
	for (auto &part : segments)
		if (auto const reason{world_logic_cache::ReadSegment(part, engine, false)}; !reason.empty())
			return reason;
	return {};
}

} // namespace

TEST_CASE("the logic cache is named after the scenario file, with the Rainsted marks") {
	CHECK(world_logic_cache::file_name("scenery/", "linia053_wrzosy.scn") == "scenery/linia053_wrzosy.logic.eu07");
	// a scenario written by the starter with other trainsets and time has a cache of its own
	CHECK(world_logic_cache::file_name("scenery/", "$$wrzosy.scn") == "scenery/$$wrzosy.logic.eu07");
	CHECK(world_logic_cache::file_name("scenery/", "noextension") == "scenery/noextension.logic.eu07");
	// the trainsets chosen in the launcher have a cache of their own, which leaves the one of the scenario as it comes
	CHECK(world_logic_cache::file_name("scenery/", "linia053_wrzosy.scn", true) == "scenery/linia053_wrzosy.trainsets.logic.eu07");
}

TEST_CASE("the FNV-1a hash is the standard one") {
	CHECK(world_logic_cache::fnv1a("") == 0xCBF2'9CE4'8422'2325ULL);
	CHECK(world_logic_cache::fnv1a("a") == 0xAF63'DC4C'8601'EC8CULL);
}

TEST_CASE("a cache file holds package blocks next to the tiles") {
	world_cache::file_contents contents;
	contents.header.layer = world_cache::layer_kind::logic;
	contents.package.emplace_back(world_logic_cache::tape_tag, std::vector<std::byte>(100'000, std::byte{7}));
	contents.package.emplace_back(world_logic_cache::tape_tag, std::vector<std::byte>(10, std::byte{9}));
	std::ostringstream output;
	REQUIRE(world_cache::write(output, contents).empty());
	std::istringstream input{output.str()};
	world_cache::reader cache;
	REQUIRE(cache.open(input).empty());
	REQUIRE(cache.package().size() == 2);
	std::vector<std::byte> data;
	for (std::size_t k = 0; k < 2; ++k) {
		REQUIRE(cache.read_package_block(input, cache.package()[k], data).empty());
		CHECK(data == contents.package[k].data);
	}
}

TEST_CASE("a package block referring to its bytes is written as one holding them") {
	std::vector<std::byte> bytes(200'000);
	for (std::size_t index = 0; index < bytes.size(); ++index)
		bytes[index] = static_cast<std::byte>((index * 7) % 251);
	world_cache::file_contents held;
	held.header.layer = world_cache::layer_kind::logic;
	auto referring{held};
	held.package.emplace_back(world_logic_cache::tape_tag, bytes);
	held.package.emplace_back(world_logic_cache::tape_tag, std::vector<std::byte>(10, std::byte{9}));
	world_cache::package_block block;
	block.tag = world_logic_cache::tape_tag;
	block.view = bytes;
	referring.package.push_back(block);
	referring.package.push_back(held.package[1]);
	std::ostringstream heldoutput;
	std::ostringstream referringoutput;
	REQUIRE(world_cache::write(heldoutput, held).empty());
	REQUIRE(world_cache::write(referringoutput, referring).empty());
	CHECK(referringoutput.str() == heldoutput.str());
}

TEST_CASE("the logic cache is read back while it's current, and refused when the build, a file or a setting changed") {
	test::scratch_folder const folder{"logic_cache"};
	folder.write("main.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\n");
	folder.write("part.inc", "node 2 0 b model 0 0 0 none 2 endmodel\n");
	parser_tape::writer recorder;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path()};
		input.startRecording(recorder);
		while (!input.getToken<std::string>().empty()) {
			// reading the tokens is what the recorder needs
		}
	}
	auto const files{recorder.files()};
	REQUIRE(files.size() >= 2);
	auto const tape{recorder.finish()};
	world_logic_cache::load_settings settings;
	auto const cachefile{folder.path("main.logic.eu07")};
	constexpr std::uint64_t engine{0x1234};
	REQUIRE(world_logic_cache::write(cachefile, tape, files, engine, settings).empty());

	std::string back;
	CHECK(world_logic_cache::read(cachefile, engine, settings, back).empty());
	CHECK(back == tape);

	CHECK_FALSE(world_logic_cache::read(cachefile, engine + 1, settings, back).empty());
	auto other{settings};
	other.load_traction = false;
	CHECK_FALSE(world_logic_cache::read(cachefile, engine, other, back).empty());
	other = settings;
	other.trainset_overrides = "3=trainset x endtrainset;";
	CHECK_FALSE(world_logic_cache::read(cachefile, engine, other, back).empty());
	other = settings;
	other.file_binary_terrain = true;
	CHECK_FALSE(world_logic_cache::read(cachefile, engine, other, back).empty());
	other = settings;
	other.planet = true;
	CHECK_FALSE(world_logic_cache::read(cachefile, engine, other, back).empty());
	// an included file changed
	folder.write("part.inc", "node 2 0 b model 0 0 0 none 22 endmodel\n");
	CHECK_FALSE(world_logic_cache::read(cachefile, engine, settings, back).empty());
	CHECK_FALSE(world_logic_cache::read(folder.path("missing.logic.eu07"), engine, settings, back).empty());
}

TEST_CASE("with world.terrain a cache recorded where an included SBT file gave the geometry reads only as such") {
	test::scratch_folder const folder{"logic_cache_sbt"};
	folder.write("main.scn", "terrain part.sbt endterrain\nnode 1 0 a model 0 0 0 none 1 endmodel\n");
	auto const included{folder.write("part.unbounded.sbt", "the geometry")};
	parser_tape::writer recorder;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path()};
		input.startRecording(recorder);
		// the load watches the file the terrain directive names, as deserialize_terrain() does
		input.recordFile(included);
		while (!input.getToken<std::string>().empty()) {
			// the tokens only go onto the tape
		}
	}
	auto const files{recorder.files()};
	auto const tape{recorder.finish()};
	world_logic_cache::load_settings terrain;
	terrain.terrain = true;
	auto sbt{terrain};
	sbt.includedSbt = true;
	auto const cachefile{folder.path("main.logic.eu07")};
	constexpr std::uint64_t engine{0x1234};
	REQUIRE(world_logic_cache::write(cachefile, tape, files, engine, sbt).empty());

	std::string back;
	CHECK(world_logic_cache::read(cachefile, engine, sbt, back).empty());
	CHECK(back == tape);
	// the load of world.terrain, which wants a cache of the shapes with it, and the one without the key don't take it
	CHECK_FALSE(world_logic_cache::read(cachefile, engine, terrain, back).empty());
	CHECK_FALSE(world_logic_cache::read(cachefile, engine, world_logic_cache::load_settings{}, back).empty());
	// without world.terrain the mark changes nothing
	world_logic_cache::load_settings plain;
	auto marked{plain};
	marked.includedSbt = true;
	CHECK(world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), marked) == world_logic_cache::source_hash(files, world_logic_cache::stamp_files(files), plain));
	// the load went on as without the key: whether the default binary terrain file of the scenario was there is a part of what the
	// cache stands for, as it is without the key
	auto withdefault{sbt};
	withdefault.binary_terrain = true;
	CHECK_FALSE(world_logic_cache::read(cachefile, engine, withdefault, back).empty());
	// the included file changed: the cache is out of date
	folder.write("part.unbounded.sbt", "the geometry, changed");
	CHECK_FALSE(world_logic_cache::read(cachefile, engine, sbt, back).empty());
}

TEST_CASE("the logic cache checks its files by their bytes when their times are others, as in a release package installed") {
	test::scratch_folder const folder{"logic_cache_stamps"};
	folder.write("main.scn", "include part.inc end\n");
	auto const part{folder.write("part.inc", "node 2 0 b model 0 0 0 none 2 endmodel\n")};
	parser_tape::writer recorder;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path()};
		input.startRecording(recorder);
		while (!input.getToken<std::string>().empty()) {
			// reading the tokens is what the recorder needs
		}
	}
	auto const files{recorder.files()};
	auto const tape{recorder.finish()};
	world_logic_cache::load_settings const settings{};
	auto const cachefile{folder.path("main.logic.eu07")};
	REQUIRE(world_logic_cache::write(cachefile, tape, files, 1, settings).empty());
	std::string back;
	REQUIRE(world_logic_cache::read(cachefile, 1, settings, back).empty());
	auto const stamped{std::filesystem::last_write_time(part)};

	SUBCASE("another time, the same bytes: current") {
		std::filesystem::last_write_time(part, stamped - std::chrono::hours{24 * 400});
		CHECK(world_logic_cache::read(cachefile, 1, settings, back).empty());
		CHECK(back == tape);
	}
	SUBCASE("other bytes of the same size: out of date") {
		folder.write("part.inc", "node 2 0 b model 0 0 0 none 3 endmodel\n");
		std::filesystem::last_write_time(part, stamped + std::chrono::seconds{10});
		auto const reason{world_logic_cache::read(cachefile, 1, settings, back)};
		CHECK(reason.starts_with("the file \""));
		CHECK(reason.ends_with("part.inc\" changed"));
	}
	SUBCASE("the file gone: out of date") {
		std::filesystem::remove(part);
		CHECK_FALSE(world_logic_cache::read(cachefile, 1, settings, back).empty());
	}
	SUBCASE("a stamp: the same size and time decide without the bytes, another time or size reads them") {
		auto const stamp{world_logic_cache::stamp_files({part}).front()};
		CHECK(world_logic_cache::stamp_current(part, stamp));
		auto other{stamp};
		other.content ^= 1;
		CHECK(world_logic_cache::stamp_current(part, other));
		other.time ^= 1;
		CHECK_FALSE(world_logic_cache::stamp_current(part, other));
		other = stamp;
		other.time ^= 1;
		CHECK(world_logic_cache::stamp_current(part, other));
		// the same text at another size, as with the line ends of another checkout
		other.size += 1;
		CHECK(world_logic_cache::stamp_current(part, other));
		other.content ^= 1;
		CHECK_FALSE(world_logic_cache::stamp_current(part, other));
		// a file that isn't there, stamped so
		auto const absent{world_logic_cache::stamp_files({folder.path("absent.inc")}).front()};
		CHECK(absent.size == ~std::uint64_t{0});
		CHECK(world_logic_cache::stamp_current(folder.path("absent.inc"), absent));
		CHECK_FALSE(world_logic_cache::stamp_current(part, absent));
	}
}

TEST_CASE("a stamp is of the text of its file: the line ends of another checkout don't count, a stamp of the bytes made before is taken") {
	CHECK(world_logic_cache::text_hash("") == world_logic_cache::fnv1a(""));
	CHECK(world_logic_cache::text_hash("a\r\nb\r\n") == world_logic_cache::fnv1a("a\nb\n"));
	// a "\r" not ahead of a "\n" stays, as world_source::LfLineEnds() leaves it
	CHECK(world_logic_cache::text_hash("a\rb\r\r\n\r") == world_logic_cache::fnv1a("a\rb\r\n\r"));
	test::scratch_folder const folder{"stamp_line_ends"};
	std::string_view const crlf{"node 1 0 a model 0 0 0 none 1 endmodel\r\n// end\r\n"};
	std::string_view const lf{"node 1 0 a model 0 0 0 none 1 endmodel\n// end\n"};
	auto const crlfFile{folder.write("crlf/part.inc", crlf)};
	auto const lfFile{folder.write("lf/part.inc", lf)};
	auto const crlfStamp{world_logic_cache::stamp_files({crlfFile}).front()};
	auto const lfStamp{world_logic_cache::stamp_files({lfFile}).front()};
	CHECK(crlfStamp.size == crlf.size());
	CHECK(crlfStamp.content == lfStamp.content);
	CHECK(crlfStamp.content == world_logic_cache::fnv1a(lf));
	// made on a checkout of one line ends (svn:eol-style native), current on one of the other: another size, another time
	CHECK(world_logic_cache::stamp_current(lfFile, crlfStamp));
	CHECK(world_logic_cache::stamp_current(crlfFile, lfStamp));
	// the patches of the editor replace bytes where the stamp had them: only the bytes of its size are its own
	CHECK(world_logic_cache::stamp_of(crlfStamp, crlf));
	CHECK_FALSE(world_logic_cache::stamp_of(crlfStamp, lf));
	// a stamp of the bytes, as made before: taken at its size with another time, as before; on the other line ends not
	world_logic_cache::file_stamp const bytes{crlfStamp.size, crlfStamp.time ^ 1, world_logic_cache::fnv1a(crlf)};
	CHECK(bytes.content != crlfStamp.content);
	CHECK(world_logic_cache::stamp_current(crlfFile, bytes));
	CHECK(world_logic_cache::stamp_of(bytes, crlf));
	CHECK_FALSE(world_logic_cache::stamp_current(lfFile, bytes));
	// the text changed
	folder.write("lf/part.inc", "node 2 0 a model 0 0 0 none 1 endmodel\n// end\n");
	CHECK_FALSE(world_logic_cache::stamp_current(lfFile, crlfStamp));
}

TEST_CASE("a file is stamped in parts of 1 MiB: a line end across two parts is one, a carriage return alone at the end of one stays") {
	test::scratch_folder const folder{"stamp_parts"};
	std::string across(std::size_t{1} << 20, 'a');
	across.back() = '\r';
	auto alone{across};
	across += "\nb\r";
	alone += "b\n";
	auto const acrossFile{folder.write("across.inc", across)};
	auto const aloneFile{folder.write("alone.inc", alone)};
	auto const stamps{world_logic_cache::stamp_files({acrossFile, aloneFile})};
	REQUIRE(stamps.size() == 2);
	CHECK(stamps[0].content == world_logic_cache::text_hash(across));
	CHECK(stamps[0].content == world_logic_cache::fnv1a(std::string(across.size() - 4, 'a') + "\nb\r"));
	CHECK(stamps[1].content == world_logic_cache::text_hash(alone));
	CHECK(stamps[1].content == world_logic_cache::fnv1a(alone));
}

namespace {

// whether the files are as their stamps say, by the check of a cache made from them with the default settings
bool stamps_current(std::vector<std::string> const &Files, std::vector<world_logic_cache::file_stamp> const &Stamps) {
	world_logic_cache::load_settings const settings{};
	return world_logic_cache::sources_current(Files, Stamps, settings, world_logic_cache::source_hash(Files, Stamps, settings)).empty();
}

// writes part.inc of the folder anew with the bytes, and gives it the time back
void rewrite_keeping_time(test::scratch_folder const &Folder, std::string_view const Content, std::filesystem::file_time_type const Time) {
	std::filesystem::last_write_time(Folder.write("part.inc", Content), Time);
}

} // namespace

TEST_CASE("the memo of the stamps: a file found the same by its bytes with another time is taken by that time next, without reading it") {
	test::scratch_folder const folder{"stamp_memo"};
	auto const part{folder.write("part.inc", "node 1 0 a model 0 0 0 none 1 endmodel\n")};
	auto const memofile{folder.root() / "profile" / "file_stamps.txt"};
	std::vector<std::string> const files{part};
	auto const stamps{world_logic_cache::stamp_files(files)};
	REQUIRE(stamps.size() == 1);
	// as installed by Steam or GOG: the same bytes with another time
	auto const installed{std::filesystem::last_write_time(part) - std::chrono::hours{24 * 400}};
	std::filesystem::last_write_time(part, installed);
	// other bytes of the same size with the same time: only a check that takes the hash from the memo still finds the file current
	std::string_view const other{"node 2 0 a model 0 0 0 none 1 endmodel\n"};
	// the line of the file in the memo as a check writes it: the hash of its stamp at its size and time now
	auto const memo_line{std::format("{:x} {:x} {:x} {:x} {}\n", stamps.front().size, static_cast<std::uint64_t>(installed.time_since_epoch().count()), stamps.front().content,
	                                 stamps.front().content, std::filesystem::absolute(part).generic_string())};
	world_logic_cache::use_stamp_memo(memofile);

	SUBCASE("the time changed, the bytes the same: read once, then taken from the memo of the next load") {
		CHECK(stamps_current(files, stamps));
		CHECK(std::filesystem::exists(memofile));
		world_logic_cache::use_stamp_memo(memofile);
		rewrite_keeping_time(folder, other, installed);
		CHECK(stamps_current(files, stamps));
	}
	SUBCASE("the bytes changed with a new time: out of date, as without the memo") {
		CHECK(stamps_current(files, stamps));
		folder.write("part.inc", other);
		std::filesystem::last_write_time(part, installed + std::chrono::seconds{10});
		CHECK_FALSE(stamps_current(files, stamps));
		world_logic_cache::use_stamp_memo(memofile);
		CHECK_FALSE(stamps_current(files, stamps));
	}
	SUBCASE("no memo file: the bytes are read") {
		rewrite_keeping_time(folder, other, installed);
		CHECK_FALSE(stamps_current(files, stamps));
	}
	SUBCASE("no memo kept: the bytes are read every time, and nothing is written") {
		world_logic_cache::use_stamp_memo({});
		CHECK(stamps_current(files, stamps));
		rewrite_keeping_time(folder, other, installed);
		CHECK_FALSE(stamps_current(files, stamps));
		CHECK_FALSE(std::filesystem::exists(memofile));
	}
	SUBCASE("a memo file that doesn't read whole is as none: the bytes are read") {
		rewrite_keeping_time(folder, other, installed);
		folder.write("profile/file_stamps.txt", "eu07 file stamps 2\n" + memo_line);
		world_logic_cache::use_stamp_memo(memofile);
		CHECK(stamps_current(files, stamps));
		folder.write("profile/file_stamps.txt", "eu07 file stamps 2\n" + memo_line + "1a 2b\n");
		world_logic_cache::use_stamp_memo(memofile);
		CHECK_FALSE(stamps_current(files, stamps));
		// one of version 1, of the hash of the bytes alone
		folder.write("profile/file_stamps.txt", "eu07 file stamps 1\n" + memo_line);
		world_logic_cache::use_stamp_memo(memofile);
		CHECK_FALSE(stamps_current(files, stamps));
	}
	world_logic_cache::use_stamp_memo({});
}

TEST_CASE("the statements of the logic cache: their regions of 8192 m, their transformations and their table as bytes") {
	// a region of the logic is a tile of level 10 of the plane, 8192 m from the zero of .scn
	auto const at_zero{world_logic_cache::statement_region(0.0, 0.0)};
	CHECK(at_zero != 0);
	CHECK(world_logic_cache::statement_region(8191.999, 8191.999) == at_zero);
	CHECK(world_logic_cache::statement_region(8192.0, 0.0) != at_zero);
	CHECK(world_logic_cache::statement_region(-0.001, 0.0) != at_zero);
	CHECK(world_geometry::tile_id::from_raw(at_zero).level() == world_geometry::logic_region_level);
	world_logic_cache::statement_table table;
	world_logic_cache::context plain;
	world_logic_cache::context moved;
	moved.has_offset = true;
	moved.offset_x = 24000.123456789;
	moved.offset_z = -48000.5;
	moved.rotation_y = 37.5f;
	moved.has_scale = true;
	moved.scale_x = 1.5f;
	CHECK(table.context_index(plain) == 0);
	CHECK(table.context_index(plain) == 0);
	CHECK(table.context_index(moved) == 1);
	CHECK(table.context_index(plain) == 2);
	table.statements = {{0, 0, 0}, {17, at_zero, 1}, {17'000'000'000ULL, world_logic_cache::statement_region(400'000.0, -3.5), 1}, {17'000'000'123ULL, 0, 2}};
	auto const far_east{world_logic_cache::statement_region(400'000.0, -3.5)};
	world_logic_cache::bind_regions(table, far_east, at_zero);
	world_logic_cache::bind_regions(table, at_zero, far_east);
	world_logic_cache::bind_regions(table, at_zero, at_zero);
	world_logic_cache::bind_regions(table, 0, at_zero);
	REQUIRE(table.bindings.size() == 1);
	CHECK(table.bindings.front().first == std::min(at_zero, far_east));
	table.start_regions = {at_zero, far_east};
	// a statement of a consist standing with no driver, placed in the region of its track
	table.statements[1].vehicles = true;
	// the events of regions which events of the whole package set off
	table.deferred_events = {{"lt_log", at_zero}, {"lt_log2", far_east}};
	// the vehicles of the consists standing with no driver, by the name, with the regions of their consists
	table.parked_vehicles = {{"et22-001", far_east}, {"sm42-002", at_zero}, {"sm42-003", at_zero}};
	// the events of a repeated name, with the statement of the first of them
	table.repeated_events = {{"przejazd_on", 1}, {"semafor_s1", 3}};
	CHECK(world_logic_cache::parked_vehicle_region(table, "sm42-002") == at_zero);
	CHECK(world_logic_cache::parked_vehicle_region(table, "et22-001") == far_east);
	CHECK(world_logic_cache::parked_vehicle_region(table, "sm42") == 0);
	CHECK(world_logic_cache::parked_vehicle_region(table, "ghostview") == 0);
	CHECK(world_logic_cache::parked_vehicle_region(table, "") == 0);
	auto const bytes{world_logic_cache::encode_statements(table)};
	world_logic_cache::statement_table back;
	REQUIRE(world_logic_cache::decode_statements(bytes, back));
	CHECK(back == table);
	for (std::size_t length = 0; length < bytes.size(); ++length)
		CHECK_FALSE(world_logic_cache::decode_statements(std::string_view{bytes}.substr(0, length), back));
	CHECK_FALSE(world_logic_cache::decode_statements(bytes + "x", back));
}

namespace {

struct named_item {
	std::string label;
	glm::dvec3 place{0.0};
	std::string const &name() const { return label; }
	glm::dvec3 const &location() const { return place; }
};

struct named_table {
	std::map<std::string, named_item *, std::less<>> items;
	named_item *find(std::string const &Name) const {
		auto const lookup{items.find(Name)};
		return lookup != items.end() ? lookup->second : nullptr;
	}
	bool insert(named_item *Item) { return items.try_emplace(Item->name(), Item).second; }
};

} // namespace

TEST_CASE("a repeated name is noted with the item that keeps it while noting, and only then") {
	named_table table;
	named_item first{"cell", {100.0, 0.0, 100.0}};
	named_item distant{"cell", {50'000.0, 0.0, 100.0}};
	named_item other{"other", {50'000.0, 0.0, 100.0}};
	std::vector<std::pair<named_item const *, named_item const *>> noted;
	auto const note = [&noted](named_item const &Earlier, named_item const &Later) { noted.emplace_back(&Earlier, &Later); };
	CHECK(world_logic_cache::insert_noting(table, &first, true, note));
	CHECK(world_logic_cache::insert_noting(table, &other, true, note));
	CHECK(noted.empty());
	// the first item keeps the name, and the two are noted
	CHECK_FALSE(world_logic_cache::insert_noting(table, &distant, true, note));
	REQUIRE(noted.size() == 1);
	CHECK(noted.front().first == &first);
	CHECK(noted.front().second == &distant);
	CHECK(table.find("cell") == &first);
	// not noting: the plain insert
	named_table plain;
	CHECK(world_logic_cache::insert_noting(plain, &first, false, note));
	CHECK_FALSE(world_logic_cache::insert_noting(plain, &distant, false, note));
	CHECK(noted.size() == 1);
	CHECK(plain.find("cell") == &first);
}

TEST_CASE("the regions bound by repeated names load in groups") {
	world_logic_cache::statement_table table;
	CHECK(world_logic_cache::bound_regions(table).empty());
	// 5-9, 9-3 and 7-12: two groups, joined through 9 and on their own
	world_logic_cache::bind_regions(table, 5, 9);
	world_logic_cache::bind_regions(table, 12, 7);
	world_logic_cache::bind_regions(table, 9, 3);
	using groups = std::vector<std::vector<std::uint64_t>>;
	CHECK(world_logic_cache::bound_regions(table) == groups{{3, 5, 9}, {7, 12}});
	// 12-5 joins them
	world_logic_cache::bind_regions(table, 12, 5);
	CHECK(world_logic_cache::bound_regions(table) == groups{{3, 5, 7, 9, 12}});
	CHECK(table.bindings.size() == 4);
	// the regions with those bound to them: 3 brings its whole group, 20 is on its own, none is left out
	using regions = std::vector<std::uint64_t>;
	CHECK(world_logic_cache::with_bound_regions(table, {20, 3, 0, 20}) == regions{3, 5, 7, 9, 12, 20});
	CHECK(world_logic_cache::with_bound_regions(world_logic_cache::statement_table{}, {4, 2}) == regions{2, 4});
}

TEST_CASE("a launch kept for a region which waits loads it with the regions bound to it, whatever the vehicles are near") {
	world_logic_cache::statement_table table;
	world_logic_cache::bind_regions(table, 5, 9);
	using regions = std::vector<std::uint64_t>;
	// 5, 9 and 20 wait, 7 is loaded. an event of the whole package launched an event of 9, a region no vehicle may come near for long:
	// 9 loads with 5, bound to it
	std::map<std::uint64_t, std::vector<std::size_t>> waiting{{5, {0}}, {9, {1}}, {20, {2}}};
	CHECK(world_logic_cache::LaunchRegions(table, {}, waiting).empty());
	CHECK(world_logic_cache::LaunchRegions(table, {9}, waiting) == regions{5, 9});
	CHECK(world_logic_cache::LaunchRegions(table, {20, 9}, waiting) == regions{5, 9, 20});
	CHECK(world_logic_cache::LaunchRegions(table, {7}, waiting).empty());
	// a bound region loaded already doesn't load again
	waiting.erase(5);
	CHECK(world_logic_cache::LaunchRegions(table, {9}, waiting) == regions{9});
}

namespace {

// records the scenario as the loader does: a statement at each node, from the place and the state before its keyword
struct recorded_scenario {
	std::string tape;
	std::vector<std::string> files;
	std::vector<std::size_t> includes;
	world_logic_cache::statement_table table;
	// the tokens of each statement
	std::vector<std::vector<std::string>> tokens;
};

recorded_scenario record_scenario(test::scratch_folder const &Folder, std::string const &File) {
	recorded_scenario result;
	parser_tape::writer recorder;
	{
		cParser input{File, cParser::buffer_FILE, Folder.path()};
		input.startRecording(recorder);
		while (true) {
			auto const position{recorder.position()};
			auto const state{recorder.last_state()};
			auto token{input.getToken<std::string>()};
			if (token.empty())
				break;
			world_logic_cache::statement item;
			item.offset = position;
			item.start = state;
			item.context = result.table.context_index({});
			result.table.statements.push_back(item);
			result.tokens.emplace_back();
			while (true) {
				result.tokens.back().push_back(token);
				if (token == "endmodel")
					break;
				token = input.getToken<std::string>();
			}
		}
	}
	result.files = recorder.files();
	result.includes = recorder.includes();
	result.tape = recorder.finish();
	return result;
}

// the tokens of the statement replayed from its segment, and the line of the scenario file of its first token
std::vector<std::string> replayed_tokens(std::vector<world_logic_cache::segment> const &Segments, world_logic_cache::statement_table const &Table, std::size_t const Index, int &Mainline) {
	auto const &item{Table.statements[Index]};
	auto const &part{Segments[item.segment]};
	auto const next{Index + 1 < Table.statements.size() && Table.statements[Index + 1].segment == item.segment};
	parser_tape::reader reader{part.bytes()};
	reader.seek(static_cast<std::size_t>(item.offset), next ? static_cast<std::size_t>(Table.statements[Index + 1].offset) : part.bytes().size() - 1, item.start, part.files);
	cParser input{reader};
	std::vector<std::string> result;
	for (auto token{input.getToken<std::string>()}; !token.empty(); token = input.getToken<std::string>()) {
		if (result.empty())
			Mainline = input.LineMain();
		result.push_back(token);
	}
	return result;
}

} // namespace

TEST_CASE("a split cache stands for its source files which aren't there only when asked to (world.binary.standalone)") {
	test::scratch_folder const folder{"logic_standalone"};
	std::string map;
	for (int index = 0; index < 2000; ++index)
		map += std::format("node {} 0 m{} model {} 0 0 none {} endmodel\n", index, index, index * 10, index);
	folder.write("part.inc", map);
	folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\n");
	auto a{record_scenario(folder, "a.scn")};
	std::vector<world_logic_cache::segment> segments;
	REQUIRE(world_logic_cache::split_tape(a.tape, a.files, a.includes, a.table, segments).empty());
	world_logic_cache::load_settings const settings{};
	constexpr std::uint64_t engine{0x5678};
	auto const scenery{folder.path()};
	REQUIRE(world_logic_cache::write_split(folder.path("a.logic.eu07"), scenery, segments, a.files, engine, settings, a.table).empty());
	std::vector<world_logic_cache::segment> back;
	world_logic_cache::statement_table table;
	REQUIRE(readSplitTapes(folder.path("a.logic.eu07"), scenery, engine, settings, back, table, true).empty());

	REQUIRE(std::filesystem::remove(folder.path("part.inc")));
	// as before: a file of the sources that isn't there makes the cache out of date
	CHECK_FALSE(readSplitTapes(folder.path("a.logic.eu07"), scenery, engine, settings, back, table).empty());
	// asked to, the cache stands for it, and gives the same statements
	auto const reason{readSplitTapes(folder.path("a.logic.eu07"), scenery, engine, settings, back, table, true)};
	INFO(reason);
	REQUIRE(reason.empty());
	CHECK(table == a.table);
	for (std::size_t index = 0; index < table.statements.size(); ++index) {
		int mainline{0};
		CHECK(replayed_tokens(back, table, index, mainline) == a.tokens[index]);
	}
	// another engine, other settings, or a file that is there and changed: out of date all the same
	CHECK_FALSE(readSplitTapes(folder.path("a.logic.eu07"), scenery, engine + 1, settings, back, table, true).empty());
	auto other{settings};
	other.load_traction = false;
	CHECK_FALSE(readSplitTapes(folder.path("a.logic.eu07"), scenery, engine, other, back, table, true).empty());
	folder.write("a.scn", "node 22 0 b model 0 0 0 none 22 endmodel\ninclude part.inc end\n");
	CHECK_FALSE(readSplitTapes(folder.path("a.logic.eu07"), scenery, engine, settings, back, table, true).empty());
	// something there in place of the file which can't be read, a folder for one, isn't a file that isn't there
	folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\n");
	REQUIRE(readSplitTapes(folder.path("a.logic.eu07"), scenery, engine, settings, back, table, true).empty());
	REQUIRE(std::filesystem::create_directory(folder.path("part.inc")));
	CHECK_FALSE(readSplitTapes(folder.path("a.logic.eu07"), scenery, engine, settings, back, table, true).empty());
}

TEST_CASE("the tape splits into the segments of the map, shared by the scenarios, and those of each scenario") {
	test::scratch_folder const folder{"logic_split"};
	// the map, large enough for a file of its own (world_logic_cache::shared_segment_minimum)
	std::string map;
	for (int index = 0; index < 2000; ++index)
		map += std::format("node {} 0 m{} model {} 0 0 none {} endmodel\n", index, index, index * 10, index);
	folder.write("part.inc", map);
	folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\nnode 3 0 c model 0 0 0 none 3 endmodel\n");
	folder.write("b.scn", "// another scenario of the map\n\nnode 5 0 e model 0 0 0 none 5 endmodel\ninclude part.inc end\n");
	auto a{record_scenario(folder, "a.scn")};
	auto b{record_scenario(folder, "b.scn")};
	REQUIRE(a.table.statements.size() == 2002);
	REQUIRE(b.table.statements.size() == 2001);
	std::vector<world_logic_cache::segment> segmentsa;
	std::vector<world_logic_cache::segment> segmentsb;
	REQUIRE(world_logic_cache::split_tape(a.tape, a.files, a.includes, a.table, segmentsa).empty());
	REQUIRE(world_logic_cache::split_tape(b.tape, b.files, b.includes, b.table, segmentsb).empty());
	// a: its node, those of the include, its node; b: its node, those of the include
	REQUIRE(segmentsa.size() == 3);
	REQUIRE(segmentsb.size() == 2);
	CHECK(segmentsa[0].shared == 0);
	CHECK(segmentsa[1].shared != 0);
	CHECK(segmentsa[2].shared == 0);
	// the include sits at another line of each scenario file, after other statements, and still its segment is the same
	CHECK(segmentsb[1].shared == segmentsa[1].shared);
	CHECK(segmentsb[1].tape == segmentsa[1].tape);
	// every statement replays as it was read; the tokens of the include know no line of the scenario file
	for (std::size_t index = 0; index < a.table.statements.size(); ++index) {
		int mainline{0};
		CHECK(replayed_tokens(segmentsa, a.table, index, mainline) == a.tokens[index]);
		if (index >= 1 && index <= 2000)
			CHECK(mainline == -1);
	}
	int mainline{0};
	CHECK(replayed_tokens(segmentsb, b.table, 1, mainline) == b.tokens[1]);
	CHECK(mainline == -1);

	// written and read back: the shared segment once, in its own file
	world_logic_cache::load_settings settings;
	constexpr std::uint64_t engine{0x5678};
	auto const scenery{folder.path()};
	REQUIRE(world_logic_cache::write_split(folder.path("a.logic.eu07"), scenery, segmentsa, a.files, engine, settings, a.table).empty());
	REQUIRE(world_logic_cache::write_split(folder.path("b.logic.eu07"), scenery, segmentsb, b.files, engine, settings, b.table).empty());
	std::size_t sharedfiles{0};
	for (auto const &entry : std::filesystem::directory_iterator{std::filesystem::path{scenery} / "logic"}) {
		sharedfiles += entry.is_regular_file() ? 1 : 0;
	}
	CHECK(sharedfiles == 1);
	std::vector<world_logic_cache::segment> back;
	world_logic_cache::statement_table table;
	auto const reason{readSplitTapes(folder.path("a.logic.eu07"), scenery, engine, settings, back, table)};
	INFO(reason);
	REQUIRE(reason.empty());
	CHECK(table == a.table);
	REQUIRE(back.size() == segmentsa.size());
	for (std::size_t index = 0; index < back.size(); ++index) {
		CHECK(back[index].tape == segmentsa[index].tape);
		CHECK(back[index].shared == segmentsa[index].shared);
		CHECK(back[index].files == segmentsa[index].files);
	}
	CHECK_FALSE(readSplitTapes(folder.path("a.logic.eu07"), scenery, engine + 1, settings, back, table).empty());
	// the shared file gone: the cache of the scenario isn't current
	std::filesystem::remove(world_logic_cache::segment_file_name(scenery, segmentsa[1].shared));
	CHECK_FALSE(readSplitTapes(folder.path("b.logic.eu07"), scenery, engine, settings, back, table).empty());

	// the map and the events of the scenario included one after the other: the map is still the same segment
	folder.write("events_d.inc", "node 7 0 g model 0 0 0 none 7 endmodel\n");
	folder.write("d.scn", "include part.inc end\ninclude events_d.inc end\n");
	auto d{record_scenario(folder, "d.scn")};
	std::vector<world_logic_cache::segment> segmentsd;
	REQUIRE(world_logic_cache::split_tape(d.tape, d.files, d.includes, d.table, segmentsd).empty());
	REQUIRE(segmentsd.size() == 2);
	CHECK(segmentsd[0].shared == segmentsa[1].shared);
	CHECK(segmentsd[1].shared == 0);
	for (std::size_t index = 0; index < d.table.statements.size(); ++index) {
		int line{0};
		CHECK(replayed_tokens(segmentsd, d.table, index, line) == d.tokens[index]);
	}

	// a small run of an include stays with the scenario
	folder.write("small.inc", "node 9 0 s model 0 0 0 none 9 endmodel\n");
	folder.write("c.scn", "include small.inc end\nnode 3 0 c model 0 0 0 none 3 endmodel\n");
	auto c{record_scenario(folder, "c.scn")};
	std::vector<world_logic_cache::segment> segmentsc;
	REQUIRE(world_logic_cache::split_tape(c.tape, c.files, c.includes, c.table, segmentsc).empty());
	REQUIRE(segmentsc.size() == 2);
	CHECK(segmentsc[0].shared == 0);
}

namespace {

// a scenario with a map large enough for a file of its own, and a small include which stays with the scenario, recorded
recorded_scenario record_map_scenario(test::scratch_folder const &Folder) {
	std::string map;
	for (int index = 0; index < 2000; ++index)
		map += std::format("node {} 0 m{} model {} 0 0 none {} endmodel\n", index, index, index * 10, index);
	Folder.write("part.inc", map);
	Folder.write("small.inc", "node 9 0 s model 0 0 0 none 9 endmodel\n");
	Folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\ninclude small.inc end\nnode 3 0 c model 0 0 0 none 3 endmodel\n");
	return record_scenario(Folder, "a.scn");
}

// the scenario of record_map_scenario() split, and its cache written into a.logic.eu07 of the folder with the default settings
struct WrittenMapSplit {
	world_logic_cache::statement_table table;
	std::vector<world_logic_cache::segment> segments;
};

WrittenMapSplit writeMapSplit(test::scratch_folder const &folder, std::uint64_t const engine) {
	auto const recorded{record_map_scenario(folder)};
	WrittenMapSplit written{recorded.table, {}};
	REQUIRE(world_logic_cache::split_tape(recorded.tape, recorded.files, recorded.includes, written.table, written.segments).empty());
	REQUIRE(world_logic_cache::write_split(folder.path("a.logic.eu07"), folder.path(), written.segments, recorded.files, engine, world_logic_cache::load_settings {}, written.table).empty());
	return written;
}

} // namespace

TEST_CASE("a tape split from its file into files of the shared segments writes the cache a tape held in memory writes") {
	test::scratch_folder const folder{"logic_spill"};
	auto const recorded{record_map_scenario(folder)};
	folder.write("a.tape", recorded.tape);
	auto kepttable{recorded.table};
	auto spilledtable{recorded.table};
	std::vector<world_logic_cache::segment> kept;
	std::vector<world_logic_cache::segment> spilled;
	REQUIRE(world_logic_cache::split_tape(recorded.tape, recorded.files, recorded.includes, kepttable, kept).empty());
	{
		MappedFile const tape{std::filesystem::path{folder.path("a.tape")}};
		REQUIRE(tape.IsMapped());
		REQUIRE(tape.Bytes() == recorded.tape);
		REQUIRE(world_logic_cache::split_tape(tape.Bytes(), recorded.files, recorded.includes, spilledtable, spilled, folder.path("a.segment")).empty());
	}
	CHECK(spilledtable == kepttable);
	REQUIRE(kept.size() == 4);
	REQUIRE(spilled.size() == kept.size());
	for (std::size_t index = 0; index < kept.size(); ++index) {
		CHECK(spilled[index].shared == kept[index].shared);
		CHECK(spilled[index].files == kept[index].files);
		CHECK(kept[index].file.empty());
	}
	// the map is in its file, not in memory; the small include was read back, as it isn't shared
	REQUIRE(kept[1].shared != 0);
	CHECK(spilled[1].tape.empty());
	REQUIRE(spilled[1].file == folder.path("a.segment1"));
	{
		MappedFile const part{std::filesystem::path{spilled[1].file}};
		CHECK(part.Bytes() == kept[1].tape);
	}
	CHECK(kept[2].shared == 0);
	CHECK(spilled[2].file.empty());
	CHECK(spilled[2].tape == kept[2].tape);
	CHECK_FALSE(std::filesystem::exists(folder.path("a.segment2")));

	// written from the files, the cache and the file of the shared segment are byte for byte those written from memory
	world_logic_cache::load_settings settings;
	constexpr std::uint64_t engine{0x5678};
	std::filesystem::create_directories(folder.path("kept"));
	REQUIRE(world_logic_cache::write_split(folder.path("kept/a.logic.eu07"), folder.path("kept/"), kept, recorded.files, engine, settings, kepttable).empty());
	std::filesystem::create_directories(folder.path("spilled"));
	REQUIRE(world_logic_cache::write_split(folder.path("spilled/a.logic.eu07"), folder.path("spilled/"), spilled, recorded.files, engine, settings, spilledtable).empty());
	auto const bytes_of{[](std::string const &Name) {
		std::ifstream file{std::filesystem::path{Name}, std::ios::binary};
		return std::string{std::istreambuf_iterator<char>{file}, {}};
	}};
	auto const sharedname{std::filesystem::path{world_logic_cache::segment_file_name("", kept[1].shared)}.filename().string()};
	CHECK(bytes_of(folder.path("spilled/a.logic.eu07")) == bytes_of(folder.path("kept/a.logic.eu07")));
	CHECK(bytes_of(folder.path("spilled/logic/" + sharedname)) == bytes_of(folder.path("kept/logic/" + sharedname)));
	std::vector<world_logic_cache::segment> back;
	world_logic_cache::statement_table table;
	REQUIRE(readSplitTapes(folder.path("spilled/a.logic.eu07"), folder.path("spilled/"), engine, settings, back, table).empty());
	CHECK(table == kepttable);
	REQUIRE(back.size() == kept.size());
	for (std::size_t index = 0; index < back.size(); ++index)
		CHECK(back[index].tape == kept[index].tape);
}

TEST_CASE("a split whose files can't be written, or are gone before the cache is written, fails and leaves no file of a segment") {
	test::scratch_folder const folder{"logic_spill_failed"};
	auto const recorded{record_map_scenario(folder)};
	auto table{recorded.table};
	std::vector<world_logic_cache::segment> segments;
	// the file of the shared segment can't be made in a folder which isn't there
	CHECK_FALSE(world_logic_cache::split_tape(recorded.tape, recorded.files, recorded.includes, table, segments, folder.path("absent/a.segment")).empty());
	CHECK_FALSE(std::filesystem::exists(folder.path("absent")));
	// the file of the shared segment gone: the cache isn't written
	table = recorded.table;
	REQUIRE(world_logic_cache::split_tape(recorded.tape, recorded.files, recorded.includes, table, segments, folder.path("a.segment")).empty());
	REQUIRE(segments.size() == 4);
	REQUIRE_FALSE(segments[1].file.empty());
	std::filesystem::remove(std::filesystem::path{segments[1].file});
	world_logic_cache::load_settings settings;
	auto const error{world_logic_cache::write_split(folder.path("a.logic.eu07"), folder.path(), segments, recorded.files, 0x5678, settings, table)};
	CHECK(error == std::format("can't read file \"{}\"", segments[1].file));
	CHECK_FALSE(std::filesystem::exists(folder.path("a.logic.eu07")));
}

namespace {

std::string file_bytes(std::string const &Name) {
	std::ifstream file{std::filesystem::path{Name}, std::ios::binary};
	return std::string{std::istreambuf_iterator<char>{file}, {}};
}

// the map, large enough for a file of its own, and a scenario around it with a comment ahead (the mark of the camera the editor writes)
void write_edited_scenario(test::scratch_folder const &Folder, std::string_view const Comment, std::string_view const Last) {
	Folder.write("a.scn", std::format("// {}\nnode 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\n{}\ninclude small.inc end\n", Comment, Last));
}

} // namespace

TEST_CASE("after an edit of the scenario the split takes the shared segments over from the cache written before, and writes what a split with no cache before it writes") {
	test::scratch_folder const folder{"logic_split_earlier"};
	std::string map;
	for (int index = 0; index < 2000; ++index)
		map += std::format("node {} 0 m{} model {} 0 0 none {} endmodel\n", index, index, index * 10, index);
	folder.write("part.inc", map);
	folder.write("small.inc", "node 9 0 s model 0 0 0 none 9 endmodel\n");
	write_edited_scenario(folder, "camera 1", "node 3 0 c model 0 0 0 none 3 endmodel");
	world_logic_cache::load_settings settings;
	constexpr std::uint64_t engine{0x5678};
	auto const first{record_scenario(folder, "a.scn")};
	auto firsttable{first.table};
	std::vector<world_logic_cache::segment> firstsegments;
	REQUIRE(world_logic_cache::split_tape(first.tape, first.files, first.includes, firsttable, firstsegments).empty());
	REQUIRE(firstsegments.size() == 4);
	REQUIRE(firstsegments[1].shared != 0);
	CHECK(firstsegments[1].key != 0);
	CHECK(firstsegments[1].taken == 0);
	// a segment of the scenario has no key
	CHECK(firstsegments[0].key == 0);
	CHECK(firstsegments[2].key == 0);
	REQUIRE(world_logic_cache::write_split(folder.path("a.logic.eu07"), folder.path(), firstsegments, first.files, engine, settings, firsttable).empty());
	world_logic_cache::earlier_cache earlier;
	REQUIRE(world_logic_cache::read_earlier(folder.path("a.logic.eu07"), folder.path(), engine, earlier).empty());
	REQUIRE(earlier.segments.size() == 1);
	CHECK(earlier.segments.begin()->first == firstsegments[1].key);
	CHECK(earlier.segments.begin()->second.size == firstsegments[1].tape.size());
	CHECK(earlier.segments.begin()->second.statements.size() == 2000);
	// made by another build, nothing is taken over
	world_logic_cache::earlier_cache other;
	CHECK_FALSE(world_logic_cache::read_earlier(folder.path("a.logic.eu07"), folder.path(), engine + 1, other).empty());
	CHECK(other.segments.empty());

	// the scenario edited around the map: its comment and the statement after the map longer, so every place in the file moves
	write_edited_scenario(folder, "camera 1234.5 6789.25", "node 3 0 c model 10.5 0 0 none 3 endmodel");
	auto const edited{record_scenario(folder, "a.scn")};
	auto fulltable{edited.table};
	auto takentable{edited.table};
	std::vector<world_logic_cache::segment> full;
	std::vector<world_logic_cache::segment> taken;
	REQUIRE(world_logic_cache::split_tape(edited.tape, edited.files, edited.includes, fulltable, full).empty());
	REQUIRE(world_logic_cache::split_tape(edited.tape, edited.files, edited.includes, takentable, taken, folder.path("a.segment"), &earlier).empty());
	CHECK(takentable == fulltable);
	REQUIRE(taken.size() == full.size());
	for (std::size_t index = 0; index < taken.size(); ++index) {
		CHECK(taken[index].shared == full[index].shared);
		CHECK(taken[index].key == full[index].key);
	}
	// the map isn't copied nor written out again
	CHECK(taken[1].taken == full[1].tape.size());
	CHECK(taken[1].tape.empty());
	CHECK(taken[1].file.empty());
	CHECK_FALSE(std::filesystem::exists(folder.path("a.segment1")));
	CHECK(taken[2].tape == full[2].tape);
	// written, the cache is the one a split with no cache before it writes, into a folder with no file of a segment
	REQUIRE(world_logic_cache::write_split(folder.path("a.logic.eu07"), folder.path(), taken, edited.files, engine, settings, takentable).empty());
	std::filesystem::create_directories(folder.path("full"));
	REQUIRE(world_logic_cache::write_split(folder.path("full/a.logic.eu07"), folder.path("full/"), full, edited.files, engine, settings, fulltable).empty());
	CHECK(file_bytes(folder.path("a.logic.eu07")) == file_bytes(folder.path("full/a.logic.eu07")));
	auto const sharedname{std::filesystem::path{world_logic_cache::segment_file_name("", full[1].shared)}.filename().string()};
	CHECK(file_bytes(folder.path("logic/" + sharedname)) == file_bytes(folder.path("full/logic/" + sharedname)));
	std::vector<world_logic_cache::segment> back;
	world_logic_cache::statement_table table;
	REQUIRE(readSplitTapes(folder.path("a.logic.eu07"), folder.path(), engine, settings, back, table).empty());
	CHECK(table == fulltable);
	for (std::size_t index = 0; index < edited.table.statements.size(); ++index) {
		int mainline{0};
		CHECK(replayed_tokens(back, table, index, mainline) == edited.tokens[index]);
	}

	// a node of the map edited: its segment is made anew
	REQUIRE(world_logic_cache::read_earlier(folder.path("a.logic.eu07"), folder.path(), engine, earlier).empty());
	REQUIRE(earlier.segments.size() == 1);
	folder.write("part.inc", map + "node 1 0 x model 1 0 0 none 1 endmodel\n");
	auto const mapedited{record_scenario(folder, "a.scn")};
	auto mapeditedtable{mapedited.table};
	std::vector<world_logic_cache::segment> remade;
	REQUIRE(world_logic_cache::split_tape(mapedited.tape, mapedited.files, mapedited.includes, mapeditedtable, remade, {}, &earlier).empty());
	REQUIRE(remade.size() == 4);
	CHECK(remade[1].taken == 0);
	CHECK(remade[1].shared != full[1].shared);
	CHECK(remade[1].key != full[1].key);

	// the file of the segment gone: nothing to take over
	std::filesystem::remove(folder.path("logic/" + sharedname));
	REQUIRE(world_logic_cache::read_earlier(folder.path("a.logic.eu07"), folder.path(), engine, earlier).empty());
	CHECK(earlier.segments.empty());
}

TEST_CASE("a segment taken over from the cache written before holds an include whole only when the cache named the include it held") {
	test::scratch_folder const folder{"logic_split_earlier_include"};
	std::string map;
	for (int index = 0; index < 2000; ++index)
		map += std::format("node {} 0 m{} model {} 0 0 none {} endmodel\n", index, index, index * 10, index);
	folder.write("part.inc", map);
	folder.write("small.inc", "node 9 0 s model 0 0 0 none 9 endmodel\n");
	write_edited_scenario(folder, "camera 1", "node 3 0 c model 0 0 0 none 3 endmodel");
	world_logic_cache::load_settings settings;
	constexpr std::uint64_t engine{0x5678};
	constexpr auto none{static_cast<std::size_t>(-1)};
	auto const first{record_scenario(folder, "a.scn")};
	auto firsttable{first.table};
	std::vector<world_logic_cache::segment> firstsegments;
	REQUIRE(world_logic_cache::split_tape(first.tape, first.files, first.includes, firsttable, firstsegments).empty());
	REQUIRE(firstsegments.size() == 4);
	REQUIRE(firstsegments[1].opening != none);
	write_edited_scenario(folder, "camera 1234.5 6789.25", "node 3 0 c model 10.5 0 0 none 3 endmodel");
	auto const edited{record_scenario(folder, "a.scn")};
	auto fulltable{edited.table};
	std::vector<world_logic_cache::segment> full;
	REQUIRE(world_logic_cache::split_tape(edited.tape, edited.files, edited.includes, fulltable, full).empty());
	REQUIRE(full[1].opening != none);
	auto const take{[&edited, &folder](std::vector<world_logic_cache::segment> &Taken) {
		world_logic_cache::earlier_cache earlier;
		REQUIRE(world_logic_cache::read_earlier(folder.path("a.logic.eu07"), folder.path(), engine, earlier).empty());
		auto table{edited.table};
		REQUIRE(world_logic_cache::split_tape(edited.tape, edited.files, edited.includes, table, Taken, {}, &earlier).empty());
		REQUIRE(Taken.size() == 4);
		REQUIRE(Taken[1].taken != 0);
		return earlier.segments.begin()->second.whole;
	}};

	// the cache names no include: whether the segment has a token of the scenario file isn't known, so it holds none whole
	REQUIRE(world_logic_cache::write_split(folder.path("a.logic.eu07"), folder.path(), firstsegments, first.files, engine, settings, firsttable).empty());
	std::vector<world_logic_cache::segment> unnamed;
	CHECK_FALSE(take(unnamed));
	CHECK(unnamed[1].opening == none);

	// the cache names the include the segment held whole: it holds the include of the scenario edited whole as well
	world_logic_cache::name_includes(firstsegments, {{firstsegments[1].opening, 0x1235}});
	REQUIRE(firstsegments[1].include == 0x1235);
	REQUIRE(world_logic_cache::write_split(folder.path("a.logic.eu07"), folder.path(), firstsegments, first.files, engine, settings, firsttable).empty());
	std::vector<world_logic_cache::segment> named;
	CHECK(take(named));
	CHECK(named[1].opening == full[1].opening);
}

TEST_CASE("a segment taken over whose file is gone before the cache is written fails the write") {
	test::scratch_folder const folder{"logic_split_earlier_gone"};
	auto const recorded{record_map_scenario(folder)};
	auto table{recorded.table};
	std::vector<world_logic_cache::segment> segments;
	REQUIRE(world_logic_cache::split_tape(recorded.tape, recorded.files, recorded.includes, table, segments).empty());
	world_logic_cache::load_settings settings;
	REQUIRE(world_logic_cache::write_split(folder.path("a.logic.eu07"), folder.path(), segments, recorded.files, 0x5678, settings, table).empty());
	world_logic_cache::earlier_cache earlier;
	REQUIRE(world_logic_cache::read_earlier(folder.path("a.logic.eu07"), folder.path(), 0x5678, earlier).empty());
	table = recorded.table;
	REQUIRE(world_logic_cache::split_tape(recorded.tape, recorded.files, recorded.includes, table, segments, {}, &earlier).empty());
	REQUIRE(segments[1].taken != 0);
	auto const name{world_logic_cache::segment_file_name(folder.path(), segments[1].shared)};
	std::filesystem::remove(std::filesystem::path{name});
	CHECK(world_logic_cache::write_split(folder.path("a.logic.eu07"), folder.path(), segments, recorded.files, 0x5678, settings, table) == std::format("the shared segment \"{}\" taken over is gone", name));
	// the cache before stays as it was, and the next compile makes the segment again, as its file is gone
	REQUIRE(world_logic_cache::read_earlier(folder.path("a.logic.eu07"), folder.path(), 0x5678, earlier).empty());
	CHECK(earlier.segments.empty());
	table = recorded.table;
	REQUIRE(world_logic_cache::split_tape(recorded.tape, recorded.files, recorded.includes, table, segments, {}, &earlier).empty());
	CHECK(segments[1].taken == 0);
	REQUIRE(world_logic_cache::write_split(folder.path("a.logic.eu07"), folder.path(), segments, recorded.files, 0x5678, settings, table).empty());
	CHECK(std::filesystem::exists(std::filesystem::path{name}));
}

TEST_CASE("the tapes of the shared segments stay in their files until a statement of them is replayed, and are read again once let go of") {
	test::scratch_folder const folder{"logic_split_unread"};
	constexpr std::uint64_t engine{0x5678};
	auto const [table, segments]{writeMapSplit(folder, engine)};
	std::vector<world_logic_cache::segment> back;
	world_logic_cache::statement_table backtable;
	REQUIRE(world_logic_cache::read_split(folder.path("a.logic.eu07"), folder.path(), engine, world_logic_cache::load_settings {}, back, backtable).empty());
	CHECK(backtable == table);
	REQUIRE(back.size() == segments.size());
	for (std::size_t index = 0; index < back.size(); ++index) {
		auto &part{back[index]};
		CHECK(part.Size() == segments[index].tape.size());
		// the names of the files of the tape, from the cache, are those its entries give
		CHECK(part.files == segments[index].files);
		if (part.shared == 0) {
			// a segment of the scenario is in its cache, read with it, and stays
			CHECK(part.bytes() == segments[index].tape);
			world_logic_cache::LetGoOfSegment(part);
			CHECK(part.bytes() == segments[index].tape);
			continue;
		}
		CHECK(part.bytes().empty());
		CHECK(part.stored == world_logic_cache::segment_file_name(folder.path(), part.shared));
		REQUIRE(world_logic_cache::ReadSegment(part, engine, false).empty());
		CHECK(part.bytes() == segments[index].tape);
		world_logic_cache::LetGoOfSegment(part);
		CHECK(part.bytes().empty());
		CHECK(part.Size() == segments[index].tape.size());
		// read again, mapped from a temporary file this time
		REQUIRE(world_logic_cache::ReadSegment(part, engine, true).empty());
		CHECK(part.mapped != nullptr);
		CHECK(part.bytes() == segments[index].tape);
		world_logic_cache::LetGoOfSegment(part);
		// the file gone after the cache was read: the tape can't be read, and nothing of it is held
		std::filesystem::remove(std::filesystem::path{part.stored});
		CHECK_FALSE(world_logic_cache::ReadSegment(part, engine, false).empty());
		CHECK(part.bytes().empty());
		CHECK(part.Size() == segments[index].tape.size());
	}
}

TEST_CASE("a shared segment whose file holds other bytes than its blocks say is turned down by read_split, unpacked or not") {
	test::scratch_folder const folder{"logic_split_crc"};
	constexpr std::uint64_t engine{0x5678};
	auto const segments{writeMapSplit(folder, engine).segments};
	REQUIRE(segments[1].shared != 0);
	auto const name{world_logic_cache::segment_file_name(folder.path(), segments[1].shared)};
	{
		// a byte in the middle of the packed tape
		std::streamoff middle{0};
		{
			std::ifstream input{std::filesystem::path{name}, std::ios::binary};
			world_cache::reader cache;
			REQUIRE(cache.open(input).empty());
			auto const tape{std::ranges::find(cache.package(), world_logic_cache::tape_tag, &world_cache::package_entry::tag)};
			REQUIRE(tape != cache.package().end());
			middle = static_cast<std::streamoff>(tape->offset + tape->stored_size / 2);
		}
		std::fstream file{std::filesystem::path{name}, std::ios::binary | std::ios::in | std::ios::out};
		file.seekg(middle);
		auto const byte{static_cast<char>(file.get())};
		file.seekp(middle);
		file.put(static_cast<char>(~byte));
		REQUIRE(file.good());
	}
	std::vector<world_logic_cache::segment> back;
	world_logic_cache::statement_table backtable;
	auto const reason{world_logic_cache::read_split(folder.path("a.logic.eu07"), folder.path(), engine, world_logic_cache::load_settings {}, back, backtable)};
	CHECK(reason.find("CRC") != std::string::npos);
	CHECK(back.empty());
}

TEST_CASE("the cache of a test run without the assets has a name and a source hash of its own") {
	CHECK(world_logic_cache::file_name("scenery/", "linia053_wrzosy.scn", false, true) == "scenery/linia053_wrzosy.noassets.logic.eu07");
	CHECK(world_logic_cache::file_name("scenery/", "linia053_wrzosy.scn", true, true) == "scenery/linia053_wrzosy.trainsets.noassets.logic.eu07");
	world_logic_cache::load_settings settings;
	auto noassets{settings};
	noassets.noAssets = true;
	CHECK(world_logic_cache::file_name("scenery/", "a.scn", settings) == "scenery/a.logic.eu07");
	CHECK(world_logic_cache::file_name("scenery/", "a.scn", noassets) == "scenery/a.noassets.logic.eu07");
	CHECK(world_logic_cache::settings_hash(noassets) != world_logic_cache::settings_hash(settings));
	std::vector<std::string> const files{"a.scn"};
	std::vector const stamps{world_logic_cache::file_stamp{1, 2, 3}};
	CHECK(world_logic_cache::source_hash(files, stamps, noassets) != world_logic_cache::source_hash(files, stamps, settings));
}

namespace {

constexpr std::uint64_t incremental_engine{0x5678};

// the map, large enough for a file of its own, with the name of the node after each line
std::string map_text(std::string_view const Name, int const Count = 2000) {
	std::string map;
	for (int index = 0; index < Count; ++index)
		map += std::format("node {} 0 {}{} model {} 0 0 none {} endmodel\n", index, Name, index, index * 10, index);
	return map;
}

// the cache of the scenario written by a split with the cache written before, against the one a split with none writes into a
// folder of its own: the same table, segments and keys, the same bytes of the cache and of its shared segments, and every statement
// replays as it was read. the first is left as the cache before the next compile. returns how many shared segments were taken over
std::size_t check_incremental(test::scratch_folder const &Folder, std::string const &Scenario, world_logic_cache::earlier_cache const &Earlier) {
	auto const recorded{record_scenario(Folder, Scenario)};
	world_logic_cache::load_settings const settings{};
	auto fulltable{recorded.table};
	auto takentable{recorded.table};
	std::vector<world_logic_cache::segment> full;
	std::vector<world_logic_cache::segment> taken;
	REQUIRE(world_logic_cache::split_tape(recorded.tape, recorded.files, recorded.includes, fulltable, full).empty());
	REQUIRE(world_logic_cache::split_tape(recorded.tape, recorded.files, recorded.includes, takentable, taken, {}, &Earlier).empty());
	CHECK(takentable == fulltable);
	REQUIRE(taken.size() == full.size());
	for (std::size_t index = 0; index < taken.size(); ++index) {
		CHECK(taken[index].shared == full[index].shared);
		CHECK(taken[index].key == full[index].key);
	}
	auto const cache{world_logic_cache::file_name(Folder.path(), Scenario)};
	REQUIRE(world_logic_cache::write_split(cache, Folder.path(), taken, recorded.files, incremental_engine, settings, takentable).empty());
	std::filesystem::remove_all(Folder.path("full"));
	std::filesystem::create_directories(Folder.path("full"));
	auto const fullcache{world_logic_cache::file_name(Folder.path("full/"), Scenario)};
	REQUIRE(world_logic_cache::write_split(fullcache, Folder.path("full/"), full, recorded.files, incremental_engine, settings, fulltable).empty());
	CHECK(file_bytes(cache) == file_bytes(fullcache));
	for (auto const &part : full) {
		if (part.shared != 0)
			CHECK(file_bytes(world_logic_cache::segment_file_name(Folder.path(), part.shared)) == file_bytes(world_logic_cache::segment_file_name(Folder.path("full/"), part.shared)));
	}
	std::vector<world_logic_cache::segment> back;
	world_logic_cache::statement_table table;
	REQUIRE(readSplitTapes(cache, Folder.path(), incremental_engine, settings, back, table).empty());
	for (std::size_t index = 0; index < recorded.table.statements.size(); ++index) {
		int mainline{0};
		CHECK(replayed_tokens(back, table, index, mainline) == recorded.tokens[index]);
	}
	return static_cast<std::size_t>(std::ranges::count_if(taken, [](world_logic_cache::segment const &Part) { return Part.taken != 0; }));
}

// the shared segments of the cache of the scenario written before which can be taken over
world_logic_cache::earlier_cache earlier_of(test::scratch_folder const &Folder, std::string const &Scenario) {
	world_logic_cache::earlier_cache earlier;
	world_logic_cache::read_earlier(world_logic_cache::file_name(Folder.path(), Scenario), Folder.path(), incremental_engine, earlier);
	return earlier;
}

std::size_t check_incremental(test::scratch_folder const &Folder, std::string const &Scenario) {
	return check_incremental(Folder, Scenario, earlier_of(Folder, Scenario));
}

// the hashes of the shared segments of the cache of the scenario, in their order
std::vector<std::uint64_t> shared_of(test::scratch_folder const &Folder, std::string const &Scenario) {
	world_logic_cache::load_settings const settings{};
	std::vector<world_logic_cache::segment> segments;
	world_logic_cache::statement_table table;
	REQUIRE(readSplitTapes(world_logic_cache::file_name(Folder.path(), Scenario), Folder.path(), incremental_engine, settings, segments, table).empty());
	std::vector<std::uint64_t> result;
	for (auto const &part : segments) {
		if (part.shared != 0)
			result.push_back(part.shared);
	}
	return result;
}

} // namespace

TEST_CASE("a split takes a shared segment over only when nothing it is made of changed") {
	test::scratch_folder const folder{"logic_split_earlier_key"};
	auto const map{map_text("m")};
	folder.write("part.inc", map);
	folder.write("small.inc", "node 9 0 s model 0 0 0 none 9 endmodel\n");
	folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\ninclude small.inc end\nnode 3 0 c model 0 0 0 none 3 endmodel\n");
	// no cache before: nothing to take over
	REQUIRE(check_incremental(folder, "a.scn") == 0);
	auto const first{shared_of(folder, "a.scn")};
	REQUIRE(first.size() == 1);
	// nothing changed: taken over
	CHECK(check_incremental(folder, "a.scn") == 1);

	SUBCASE("the include renamed, its content the same: the segment names its file, so it's made again") {
		folder.write("renamed.inc", map);
		folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude renamed.inc end\ninclude small.inc end\nnode 3 0 c model 0 0 0 none 3 endmodel\n");
		CHECK(check_incremental(folder, "a.scn") == 0);
		CHECK(shared_of(folder, "a.scn") != first);
	}
	SUBCASE("an include added ahead of the map: the files of the tape move, so the segment is made again, the same as before") {
		folder.write("ahead.inc", "node 8 0 h model 0 0 0 none 8 endmodel\n");
		folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude ahead.inc end\ninclude part.inc end\ninclude small.inc end\nnode 3 0 c model 0 0 0 none 3 endmodel\n");
		CHECK(check_incremental(folder, "a.scn") == 0);
		CHECK(shared_of(folder, "a.scn") == first);
	}
	SUBCASE("the first token of the run on another line: made again") {
		folder.write("part.inc", "\n" + map);
		CHECK(check_incremental(folder, "a.scn") == 0);
		CHECK(shared_of(folder, "a.scn") != first);
	}
	SUBCASE("the run followed by a statement of the scenario rather than by another include: its end is told otherwise, made again") {
		folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\nnode 3 0 c model 0 0 0 none 3 endmodel\ninclude small.inc end\n");
		CHECK(check_incremental(folder, "a.scn") == 0);
	}
	SUBCASE("the run ending in a nested include, whose group closes after it: a change of the nested one makes it again") {
		folder.write("part.inc", map + "include tail.inc end\n");
		folder.write("tail.inc", "node 7 0 t model 0 0 0 none 7 endmodel\n");
		CHECK(check_incremental(folder, "a.scn") == 0);
		CHECK(check_incremental(folder, "a.scn") == 1);
		auto const nested{shared_of(folder, "a.scn")};
		folder.write("tail.inc", "node 7 0 t model 0 0 0 none 77 endmodel\n");
		CHECK(check_incremental(folder, "a.scn") == 0);
		CHECK(shared_of(folder, "a.scn") != nested);
		// the scenario edited after it: taken over
		folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\nnode 3 0 c model 10.5 0 0 none 3 endmodel\n");
		CHECK(check_incremental(folder, "a.scn") == 0);
		folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\nnode 3 0 c model 20.25 0 0 none 3 endmodel\n");
		CHECK(check_incremental(folder, "a.scn") == 1);
	}
	SUBCASE("two large includes side by side: the one edited is made again, the other taken over") {
		folder.write("other.inc", map_text("o"));
		folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\ninclude other.inc end\nnode 3 0 c model 0 0 0 none 3 endmodel\n");
		CHECK(check_incremental(folder, "a.scn") == 0);
		CHECK(check_incremental(folder, "a.scn") == 2);
		auto const both{shared_of(folder, "a.scn")};
		REQUIRE(both.size() == 2);
		folder.write("other.inc", map_text("o") + "node 5 0 x model 5 0 0 none 5 endmodel\n");
		CHECK(check_incremental(folder, "a.scn") == 1);
		auto const edited{shared_of(folder, "a.scn")};
		REQUIRE(edited.size() == 2);
		CHECK(edited[0] == both[0]);
		CHECK(edited[1] != both[1]);
		// swapped: the end of each run is another opening
		folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude other.inc end\ninclude part.inc end\nnode 3 0 c model 0 0 0 none 3 endmodel\n");
		CHECK(check_incremental(folder, "a.scn") == 0);
	}
	SUBCASE("three compiles in a row, the scenario edited each time: the cache written by a takeover is the one taken from next") {
		folder.write("a.scn", "// camera 1\nnode 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\ninclude small.inc end\nnode 3 0 c model 0 0 0 none 3 endmodel\n");
		CHECK(check_incremental(folder, "a.scn") == 1);
		folder.write("a.scn", "// camera 1234.5\nnode 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\ninclude small.inc end\nnode 3 0 c model 10.5 0 0 none 3 endmodel\n");
		CHECK(check_incremental(folder, "a.scn") == 1);
		folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\nnode 2 0 b model 0 0 0 none 2 endmodel\ninclude part.inc end\ninclude small.inc end\n");
		CHECK(check_incremental(folder, "a.scn") == 1);
		CHECK(shared_of(folder, "a.scn") == first);
	}
	SUBCASE("a segment of the cache before with another count of statements than the run: made again") {
		auto earlier{earlier_of(folder, "a.scn")};
		REQUIRE(earlier.segments.size() == 1);
		earlier.segments.begin()->second.statements.pop_back();
		CHECK(check_incremental(folder, "a.scn", earlier) == 0);
	}
}

namespace {

void put_number(std::string &Output, std::uint64_t Value) {
	while (Value >= 0x80) {
		Output.push_back(static_cast<char>((Value & 0x7F) | 0x80));
		Value >>= 7;
	}
	Output.push_back(static_cast<char>(Value));
}

std::uint64_t get_number(std::string_view const Bytes, std::size_t &Position) {
	std::uint64_t value{0};
	int shift{0};
	while (Position < Bytes.size()) {
		auto const byte{static_cast<std::byte>(Bytes[Position++])};
		value |= std::to_integer<std::uint64_t>(byte & std::byte{0x7F}) << shift;
		if ((byte & std::byte{0x80}) == std::byte{0})
			break;
		shift += 7;
	}
	return value;
}

// the package blocks of the tag in the cache file, joined
std::string cache_block(std::string const &Name, std::uint32_t const Tag) {
	std::ifstream input{std::filesystem::path{Name}, std::ios::binary};
	world_cache::reader cache;
	REQUIRE(cache.open(input).empty());
	std::string result;
	for (auto const &entry : cache.package()) {
		if (entry.tag != Tag)
			continue;
		std::vector<std::byte> data;
		REQUIRE(cache.read_package_block(input, entry, data).empty());
		result.append(reinterpret_cast<char const *>(data.data()), data.size());
	}
	return result;
}

// the cache file with the blocks of the tag replaced by one of these bytes
void replace_cache_block(std::string const &Name, std::uint32_t const Tag, std::string_view const Bytes) {
	world_cache::file_contents contents;
	{
		std::ifstream input{std::filesystem::path{Name}, std::ios::binary};
		world_cache::reader cache;
		REQUIRE(cache.open(input).empty());
		contents.header = cache.header();
		contents.names = cache.names();
		auto replaced{false};
		for (auto const &entry : cache.package()) {
			std::vector<std::byte> data;
			REQUIRE(cache.read_package_block(input, entry, data).empty());
			if (entry.tag != Tag) {
				contents.package.emplace_back(entry.tag, std::move(data));
				continue;
			}
			if (replaced)
				continue;
			replaced = true;
			auto const bytes{std::as_bytes(std::span{Bytes.data(), Bytes.size()})};
			contents.package.emplace_back(Tag, std::vector<std::byte>{bytes.begin(), bytes.end()});
		}
	}
	std::ofstream output{std::filesystem::path{Name}, std::ios::binary | std::ios::trunc};
	REQUIRE(world_cache::write(output, contents).empty());
}

// the list of the segments of a cache: the hash and the size of each
std::vector<std::pair<std::uint64_t, std::uint64_t>> segment_list(std::string_view const Bytes) {
	std::size_t position{0};
	std::vector<std::pair<std::uint64_t, std::uint64_t>> result(static_cast<std::size_t>(get_number(Bytes, position)));
	for (auto &[shared, size] : result) {
		shared = get_number(Bytes, position);
		size = get_number(Bytes, position);
	}
	return result;
}

std::string segment_list_bytes(std::vector<std::pair<std::uint64_t, std::uint64_t>> const &List) {
	std::string result;
	put_number(result, List.size());
	for (auto const &[shared, size] : List) {
		put_number(result, shared);
		put_number(result, size);
	}
	return result;
}

} // namespace

TEST_CASE("a cache before whose list of segments or table doesn't hold together offers nothing to take over") {
	test::scratch_folder const folder{"logic_split_earlier_damaged"};
	REQUIRE(record_map_scenario(folder).table.statements.size() == 2003);
	REQUIRE(check_incremental(folder, "a.scn") == 0);
	auto const cache{world_logic_cache::file_name(folder.path(), "a.scn")};
	auto const list{cache_block(cache, world_logic_cache::segments_tag)};
	auto const keys{cache_block(cache, world_logic_cache::keys_tag)};
	REQUIRE(earlier_of(folder, "a.scn").segments.size() == 1);
	world_logic_cache::earlier_cache earlier;

	SUBCASE("the list cut short") {
		replace_cache_block(cache, world_logic_cache::segments_tag, std::string_view{list}.substr(0, list.size() - 1));
		CHECK_FALSE(world_logic_cache::read_earlier(cache, folder.path(), incremental_engine, earlier).empty());
		CHECK(earlier.segments.empty());
	}
	SUBCASE("more keys than segments") {
		std::size_t position{0};
		auto const count{get_number(keys, position)};
		std::string more;
		put_number(more, count + 1);
		more += keys.substr(position);
		put_number(more, 12345);
		replace_cache_block(cache, world_logic_cache::keys_tag, more);
		CHECK_FALSE(world_logic_cache::read_earlier(cache, folder.path(), incremental_engine, earlier).empty());
		CHECK(earlier.segments.empty());
	}
	SUBCASE("the shared segment of size 0") {
		auto entries{segment_list(list)};
		REQUIRE(entries.size() == 4);
		REQUIRE(entries[1].first != 0);
		entries[1].second = 0;
		replace_cache_block(cache, world_logic_cache::segments_tag, segment_list_bytes(entries));
		CHECK(world_logic_cache::read_earlier(cache, folder.path(), incremental_engine, earlier).empty());
		CHECK(earlier.segments.empty());
		CHECK(check_incremental(folder, "a.scn", earlier) == 0);
	}
	SUBCASE("a statement of the shared segment past its end") {
		auto const entries{segment_list(list)};
		world_logic_cache::statement_table table;
		REQUIRE(world_logic_cache::decode_statements(cache_block(cache, world_logic_cache::statements_tag), table));
		auto const last{std::ranges::find_if(table.statements | std::views::reverse, [](world_logic_cache::statement const &Item) { return Item.segment == 1; })};
		REQUIRE(last != (table.statements | std::views::reverse).end());
		last->offset = entries[1].second + 10;
		replace_cache_block(cache, world_logic_cache::statements_tag, world_logic_cache::encode_statements(table));
		CHECK(world_logic_cache::read_earlier(cache, folder.path(), incremental_engine, earlier).empty());
		CHECK(earlier.segments.empty());
		CHECK(check_incremental(folder, "a.scn", earlier) == 0);
	}
}

namespace {

// a node of a shape of the terrain, as a scenery has it
std::string triangles_node() {
	return "node -1 0 none triangles grass 0 0 0 0 1 0 0 0 1 0 0 0 1 0 1 0 0 1 0 1 0 1 0 0 endtri\n";
}

// a scenario with models and the shapes of the terrain: a map of both, a template of shapes only, and both in the scenario file
void write_shapes_scenario(test::scratch_folder const &Folder) {
	std::string map;
	for (int index = 0; index < 2000; ++index)
		map += (index % 10 == 5) ? triangles_node() : std::format("node {} 0 m{} model {} 0 0 none {} endmodel\n", index, index, index * 10, index);
	Folder.write("part.inc", map);
	std::string terrain;
	for (int index = 0; index < 1500; ++index)
		terrain += triangles_node();
	Folder.write("terrain.inc", terrain);
	Folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\ninclude terrain.inc end\n" + triangles_node() + triangles_node()
	                          + "node 3 0 c model 0 0 0 none 3 endmodel\n" + triangles_node());
}

// records the scenario as the loader does, the header of a node through headerText(); with Cached (world.terrain) the shapes are
// read unrecorded, as the cache of the shapes holds them, and their statements are marked so
recorded_scenario record_shapes_scenario(test::scratch_folder const &Folder, std::string const &File, bool const Cached) {
	recorded_scenario result;
	parser_tape::writer recorder;
	{
		cParser input{File, cParser::buffer_FILE, Folder.path()};
		input.startRecording(recorder);
		while (true) {
			auto const position{recorder.position()};
			auto const state{recorder.last_state()};
			if (input.getToken<std::string>().empty())
				break;
			world_logic_cache::statement item;
			item.offset = position;
			item.start = state;
			item.context = result.table.context_index({});
			static_cast<void>(input.headerText(4));
			std::string type;
			for (int word = 0; word < 4; ++word)
				type = input.getToken<std::string>();
			auto const end{type == "triangles" ? "endtri" : "endmodel"};
			auto const read{[&input, end] {
				auto token{input.getToken<std::string>()};
				while (!token.empty() && token != end)
					token = input.getToken<std::string>();
			}};
			item.cachedShapes = Cached && type == "triangles";
			if (item.cachedShapes)
				input.ReadUnrecorded(end, read);
			else
				read();
			result.table.statements.push_back(item);
		}
	}
	result.files = recorder.files();
	result.includes = recorder.includes();
	result.tape = recorder.finish();
	return result;
}

// the entries the reader gives up to its end, as text: their kinds and texts, and the states of the tokens
std::vector<std::string> entries_of(parser_tape::reader &Reader) {
	std::vector<std::string> result;
	while (Reader.next_kind() != parser_tape::entry_kind::end) {
		auto const kind{Reader.next_kind()};
		auto entry{std::format("{} {}", static_cast<int>(kind), Reader.next_text())};
		Reader.pop();
		if (kind == parser_tape::entry_kind::token) {
			auto const &state{Reader.current()};
			entry += std::format(" {} {} {} {} {} {}", Reader.file_name(state.file), state.line, state.line_main, state.begin, state.end, state.layer_file);
		}
		result.push_back(std::move(entry));
	}
	return result;
}

// the entries of the tape from Begin to End, as entries_of() gives them
std::vector<std::string> tape_entries(std::string_view const Tape, std::vector<std::string> const &Files, std::size_t const Begin, std::size_t const End, parser_tape::state const &Start) {
	parser_tape::reader reader{Tape};
	reader.seek(Begin, End, Start, Files);
	return entries_of(reader);
}

// the entries of the statements of the table one after another, as they replay; of a node of a shape only what isn't a token nor a
// text, which is all a statement left out of the tape keeps
std::vector<std::string> replayed_entries(std::vector<world_logic_cache::segment> const &Segments, world_logic_cache::statement_table const &Table) {
	std::vector<std::string> result;
	for (std::size_t index = 0; index < Table.statements.size(); ++index) {
		auto const &item{Table.statements[index]};
		auto const tape{Segments[item.segment].bytes()};
		auto const next{index + 1 < Table.statements.size() && Table.statements[index + 1].segment == item.segment};
		auto const entries{tape_entries(tape, Segments[item.segment].files, static_cast<std::size_t>(item.offset), next ? static_cast<std::size_t>(Table.statements[index + 1].offset) : tape.size() - 1, item.start)};
		auto const shape{std::ranges::any_of(entries, [](std::string_view const Entry) { return Entry.starts_with("0 triangles "); })};
		std::ranges::copy_if(entries, std::back_inserter(result), [shape](std::string_view const Entry) { return !shape || !(Entry.starts_with("0 ") || Entry.starts_with("4 ")); });
	}
	return result;
}

// the tape recorded whole as one segment of the scenario, for replayed_entries()
std::vector<world_logic_cache::segment> whole_tape(recorded_scenario const &Recorded) {
	std::vector<world_logic_cache::segment> result(1);
	result[0].tape = Recorded.tape;
	result[0].files = Recorded.files;
	return result;
}

} // namespace

TEST_CASE("a tape with no statement of the shapes of the cache splits as before") {
	test::scratch_folder const folder{"logic_split_unchanged"};
	// a tape of the scenario file alone is its one segment, byte for byte
	folder.write("alone.scn", "node 1 0 a model 0 0 0 none 1 endmodel\n" + triangles_node() + "node 3 0 c model 0 0 0 none 3 endmodel\n");
	auto alone{record_shapes_scenario(folder, "alone.scn", false)};
	auto const alonetable{alone.table};
	std::vector<world_logic_cache::segment> segments;
	REQUIRE(world_logic_cache::split_tape(alone.tape, alone.files, alone.includes, alone.table, segments).empty());
	REQUIRE(segments.size() == 1);
	CHECK(segments[0].tape == alone.tape);
	CHECK(alone.table == alonetable);
	// with the includes: every statement stays, and replays as it was recorded, the shapes too
	write_shapes_scenario(folder);
	auto recorded{record_shapes_scenario(folder, "a.scn", false)};
	REQUIRE(recorded.table.statements.size() == 1 + 2000 + 1500 + 4);
	auto const before{replayed_entries(whole_tape(recorded), recorded.table)};
	REQUIRE(world_logic_cache::split_tape(recorded.tape, recorded.files, recorded.includes, recorded.table, segments).empty());
	REQUIRE(segments.size() == 4);
	CHECK(recorded.table.statements.size() == 1 + 2000 + 1500 + 4);
	CHECK(std::ranges::none_of(recorded.table.statements, &world_logic_cache::statement::cachedShapes));
	CHECK(replayed_entries(segments, recorded.table) == before);
}

TEST_CASE("with world.terrain the nodes of the shapes of the cache are left off the tapes of the segments, and the rest replays as it was recorded") {
	test::scratch_folder const folder{"logic_split_shapes"};
	write_shapes_scenario(folder);
	auto full{record_shapes_scenario(folder, "a.scn", false)};
	auto cached{record_shapes_scenario(folder, "a.scn", true)};
	// recorded with the shapes unrecorded, the tape holds their headers and end marks, as the loader leaves them
	REQUIRE(cached.table.statements.size() == 1 + 2000 + 1500 + 4);
	REQUIRE(cached.tape.size() < full.tape.size());
	auto const before{replayed_entries(whole_tape(cached), cached.table)};
	std::vector<world_logic_cache::segment> fullsegments;
	std::vector<world_logic_cache::segment> segments;
	REQUIRE(world_logic_cache::split_tape(full.tape, full.files, full.includes, full.table, fullsegments).empty());
	REQUIRE(world_logic_cache::split_tape(cached.tape, cached.files, cached.includes, cached.table, segments).empty());
	// the runs are those of the tape with the shapes: the scenario, the map, the template of the shapes alone, the scenario
	REQUIRE(segments.size() == 4);
	// the models stay, and of the shapes only the last of the template, which holds alone what the template did on the way (the
	// group it opened and closed)
	CHECK(cached.table.statements.size() == 1 + 1800 + 1 + 1);
	CHECK(std::ranges::none_of(cached.table.statements, &world_logic_cache::statement::cachedShapes));
	CHECK(replayed_entries(segments, cached.table) == before);
	std::size_t headers{0};
	std::size_t groups{0};
	for (auto const &part : segments) {
		parser_tape::reader reader{part.bytes()};
		auto const entries{entries_of(reader)};
		headers += static_cast<std::size_t>(std::ranges::count_if(entries, [](std::string_view const Entry) { return Entry.starts_with("0 triangles "); }));
		groups += static_cast<std::size_t>(std::ranges::count_if(entries, [](std::string_view const Entry) { return Entry.starts_with("1 ") || Entry.starts_with("2 "); }));
	}
	CHECK(headers == 1);
	// the groups of the two templates, opened and closed
	CHECK(groups == 4);
	// the map is smaller, still shared; the template of the shapes is too small to be shared now
	CHECK(segments[1].shared != 0);
	CHECK(segments[1].shared != fullsegments[1].shared);
	CHECK(segments[1].tape.size() < fullsegments[1].tape.size());
	CHECK(segments[2].shared == 0);
	CHECK(segments[2].tape.size() < world_logic_cache::shared_segment_minimum);
	CHECK(segments[3].tape.size() < fullsegments[3].tape.size());

	// written and read back, with no statement of the shapes in the table
	world_logic_cache::load_settings settings;
	settings.terrain = true;
	constexpr std::uint64_t engine{0x5678};
	REQUIRE(world_logic_cache::write_split(folder.path("a.logic.eu07"), folder.path(), segments, cached.files, engine, settings, cached.table).empty());
	std::vector<world_logic_cache::segment> back;
	world_logic_cache::statement_table table;
	auto const reason{readSplitTapes(folder.path("a.logic.eu07"), folder.path(), engine, settings, back, table)};
	INFO(reason);
	REQUIRE(reason.empty());
	CHECK(table == cached.table);
	CHECK(replayed_entries(back, table) == before);
	// the files of the shapes left out are still those of the cache: a change of the template makes it out of date
	CHECK(std::ranges::find(cached.files, folder.path("terrain.inc")) != cached.files.end());
	folder.write("terrain.inc", triangles_node());
	CHECK_FALSE(readSplitTapes(folder.path("a.logic.eu07"), folder.path(), engine, settings, back, table).empty());
}

TEST_CASE("with world.terrain the statements the repeated events name are renumbered as the shapes before them are left out") {
	test::scratch_folder const folder{"logic_split_shapes_repeated"};
	write_shapes_scenario(folder);
	auto cached{record_shapes_scenario(folder, "a.scn", true)};
	// the tokens a statement replays, which are its own wherever its entries begin after the shapes left out
	auto const tokens_of{[](std::vector<world_logic_cache::segment> const &Segments, world_logic_cache::statement_table const &Table, std::size_t const Index) {
		auto const &item{Table.statements[Index]};
		auto const tape{Segments[item.segment].bytes()};
		auto const next{Index + 1 < Table.statements.size() && Table.statements[Index + 1].segment == item.segment};
		auto entries{tape_entries(tape, Segments[item.segment].files, static_cast<std::size_t>(item.offset), next ? static_cast<std::size_t>(Table.statements[Index + 1].offset) : tape.size() - 1, item.start)};
		std::erase_if(entries, [](std::string_view const Entry) { return !Entry.starts_with("0 "); });
		return entries;
	}};
	// the first model of the scenario, two of the map (after one and after two hundred shapes of it), and the model of the scenario
	// after the template of the shapes and two shapes of the scenario
	std::vector<std::size_t> const models{0, 1 + 7, 1 + 1999, 1 + 2000 + 1500 + 2};
	std::vector<std::vector<std::string>> before;
	for (auto const index : models) {
		REQUIRE_FALSE(cached.table.statements[index].cachedShapes);
		before.push_back(tokens_of(whole_tape(cached), cached.table, index));
		REQUIRE_FALSE(before.back().empty());
		cached.table.repeated_events.emplace_back(std::format("ev{}", index), index);
	}
	std::vector<world_logic_cache::segment> segments;
	REQUIRE(world_logic_cache::split_tape(cached.tape, cached.files, cached.includes, cached.table, segments).empty());
	REQUIRE(cached.table.repeated_events.size() == models.size());
	// the template of the shapes keeps its last one
	CHECK(cached.table.repeated_events[0].second == 0);
	CHECK(cached.table.repeated_events[1].second == 1 + 6);
	CHECK(cached.table.repeated_events[2].second == 1 + 1799);
	CHECK(cached.table.repeated_events[3].second == 1 + 1800 + 1);
	for (std::size_t event = 0; event < models.size(); ++event) {
		CHECK(cached.table.repeated_events[event].first == std::format("ev{}", models[event]));
		CHECK(tokens_of(segments, cached.table, static_cast<std::size_t>(cached.table.repeated_events[event].second)) == before[event]);
	}
}

TEST_CASE("with world.terrain the shapes of a nested template which end a shared run are left off, and the run replays as it was recorded") {
	test::scratch_folder const folder{"logic_split_shapes_trailing"};
	// the map ends in the include of a template of shapes only: the statements left out end the run of the map, and the group of
	// the template closes on the tape ahead of the first token of the scenario file after it
	std::string map;
	for (int index = 0; index < 2000; ++index)
		map += (index % 10 == 5) ? triangles_node() : std::format("node {} 0 m{} model {} 0 0 none {} endmodel\n", index, index, index * 10, index);
	folder.write("part.inc", map + "include tail.inc end\n");
	std::string tail;
	for (int index = 0; index < 30; ++index)
		tail += triangles_node();
	folder.write("tail.inc", tail);
	folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.inc end\nnode 3 0 c model 0 0 0 none 3 endmodel\n");
	auto full{record_shapes_scenario(folder, "a.scn", false)};
	auto cached{record_shapes_scenario(folder, "a.scn", true)};
	REQUIRE(cached.table.statements.size() == 1 + 2000 + 30 + 1);
	auto const before{replayed_entries(whole_tape(cached), cached.table)};
	std::vector<world_logic_cache::segment> fullsegments;
	std::vector<world_logic_cache::segment> segments;
	REQUIRE(world_logic_cache::split_tape(full.tape, full.files, full.includes, full.table, fullsegments).empty());
	REQUIRE(world_logic_cache::split_tape(cached.tape, cached.files, cached.includes, cached.table, segments).empty());
	// the scenario, the map with its nested template, the scenario
	REQUIRE(segments.size() == 3);
	CHECK(segments[1].shared != 0);
	// the models stay; the shapes of the map and all those of the template go, as the run isn't of shapes alone
	CHECK(cached.table.statements.size() == 1 + 1800 + 1);
	CHECK(std::ranges::none_of(cached.table.statements, &world_logic_cache::statement::cachedShapes));
	CHECK(replayed_entries(segments, cached.table) == before);
	auto const groups{[](std::vector<world_logic_cache::segment> const &Segments) {
		std::size_t result{0};
		for (auto const &part : Segments) {
			parser_tape::reader reader{part.bytes()};
			auto const entries{entries_of(reader)};
			result += static_cast<std::size_t>(std::ranges::count_if(entries, [](std::string_view const Entry) { return Entry.starts_with("1 ") || Entry.starts_with("2 "); }));
		}
		return result;
	}};
	// the groups of the two templates, opened and closed, as on the tapes with the shapes
	CHECK(groups(segments) == 4);
	CHECK(groups(segments) == groups(fullsegments));
}


TEST_CASE("the files of the tapes a load the game ended during left go as the next one records, and no others") {
	// a tape of gigabytes recorded into a file of a name of its own each time: nothing else would ever remove it
	test::scratch_folder const folder{"logic_stale_tapes"};
	auto const cache{folder.write("a.logic.eu07", "cache")};
	auto const tape{std::filesystem::path{world_logic_cache::TapeFileName(cache)}.filename().string()};
	REQUIRE(tape.starts_with("a.logic.eu07."));
	REQUIRE(tape.ends_with(".tape.tmp"));
	std::vector<std::string> const stale{tape, tape + ".segment1", "a.logic.eu07.1f.tape.tmp.segment12", "a.logic.eu07.0.tape.tmp"};
	std::vector<std::string> const kept{"a.logic.eu07", "b.logic.eu07.1f.tape.tmp", "xa.logic.eu07.1f.tape.tmp", "a.logic.eu07.tape.tmp", "a.logic.eu07.1g.tape.tmp",
	                                    "a.logic.eu07.1f.tape.tmp.segment", "a.logic.eu07.1f.tape.tmp.segmentx", "a.logic.eu07.1f.tape.tmp.old", "a.logic.eu07.1f.tmp"};
	for (auto const &name : stale)
		folder.write(name, "tape");
	for (auto const &name : kept)
		folder.write(name, "kept");
	world_logic_cache::RemoveStaleTapeFiles(cache);
	for (auto const &name : stale) {
		INFO(name);
		CHECK_FALSE(std::filesystem::exists(folder.path(name)));
	}
	for (auto const &name : kept) {
		INFO(name);
		CHECK(std::filesystem::exists(folder.path(name)));
	}
}

TEST_CASE("the tape file opens next to the cache, and not where the folder can't be written") {
	// a folder which can't be written (here one that isn't there) gives no tape file: the scenery isn't recorded for nothing
	test::scratch_folder const folder{"logic_tape_file"};
	auto const stale{folder.write("a.logic.eu07.1f.tape.tmp", "tape")};
	std::ofstream output;
	auto const tape{world_logic_cache::OpenTapeFile(folder.path("a.logic.eu07"), output)};
	REQUIRE_FALSE(tape.empty());
	CHECK(output.is_open());
	CHECK(std::filesystem::exists(tape));
	CHECK(tape.filename().string().starts_with("a.logic.eu07."));
	CHECK_FALSE(std::filesystem::exists(stale));
	output.close();
	std::ofstream refused;
	CHECK(world_logic_cache::OpenTapeFile(folder.path("missing/a.logic.eu07"), refused).empty());
	CHECK_FALSE(refused.is_open());
}

TEST_CASE("a mapped temporary file goes with the mapping") {
	test::scratch_folder const folder{"mapped_temporary"};
	auto const name{folder.write("bytes.tmp", "the bytes of a tape")};
	{
		MappedFile const kept{std::filesystem::path{name}};
		REQUIRE(kept.IsMapped());
		CHECK(kept.Bytes() == "the bytes of a tape");
	}
	CHECK(std::filesystem::exists(name));
	{
		MappedFile const temporary{std::filesystem::path{name}, true};
		REQUIRE(temporary.IsMapped());
		CHECK(temporary.Bytes() == "the bytes of a tape");
	}
	CHECK_FALSE(std::filesystem::exists(name));
}

TEST_CASE("an empty file is mapped with no bytes, a missing one isn't mapped") {
	test::scratch_folder const folder{"mapped_empty"};
	auto const name{folder.write("empty.tmp", "")};
	{
		MappedFile const empty{std::filesystem::path{name}, true};
		CHECK(empty.IsMapped());
		CHECK(empty.Bytes().empty());
	}
	CHECK_FALSE(std::filesystem::exists(name));
	MappedFile const missing{std::filesystem::path{name}};
	CHECK_FALSE(missing.IsMapped());
	CHECK(missing.Bytes().empty());
}

TEST_CASE("a large shared segment is replayed mapped from a temporary file, with the bytes it had in memory") {
	// the replay held the whole tape in memory: 3 GB for line 107 with world.binary alone
	test::scratch_folder const folder{"logic_mapped"};
	parser_tape::writer writer;
	writer.begin(folder.path("part.inc"), {});
	parser_tape::state state;
	std::size_t index{0};
	while (writer.position() <= world_logic_cache::mapped_segment_minimum) {
		state.line = index / 8;
		writer.token(std::format("{:016x}{:048x}", index * 0x9E37'79B9'7F4A'7C15ULL, index), folder.path("part.inc"), state);
		++index;
	}
	world_logic_cache::segment part;
	part.files = writer.files();
	part.tape = writer.finish();
	part.shared = world_logic_cache::fnv1a(part.tape) | 1u;
	world_logic_cache::statement_table table;
	table.statements.emplace_back().context = table.context_index({});
	world_logic_cache::load_settings settings;
	constexpr std::uint64_t engine{0x5678};
	REQUIRE(world_logic_cache::write_split(folder.path("a.logic.eu07"), folder.path(), {part}, part.files, engine, settings, table).empty());
	std::vector<world_logic_cache::segment> back;
	world_logic_cache::statement_table backtable;
	auto const reason{readSplitTapes(folder.path("a.logic.eu07"), folder.path(), engine, settings, back, backtable)};
	INFO(reason);
	REQUIRE(reason.empty());
	REQUIRE(back.size() == 1);
	CHECK(back[0].tape.empty());
	REQUIRE(back[0].mapped != nullptr);
	CHECK(back[0].bytes() == part.tape);
	CHECK(back[0].files == part.files);
	auto const temporaries{[&folder] {
		std::size_t count{0};
		for (auto const &entry : std::filesystem::directory_iterator{std::filesystem::path{folder.path("logic")}})
			count += entry.path().extension() == ".tmp" ? 1 : 0;
		return count;
	}};
	CHECK(temporaries() <= 1);
	back.clear();
	CHECK(temporaries() == 0);
	// a byte of the file of the segment changed: it's turned down, and its temporary file goes too
	{
		std::filesystem::path const name{world_logic_cache::segment_file_name(folder.path(), part.shared)};
		std::fstream file{name, std::ios::binary | std::ios::in | std::ios::out};
		auto const middle{static_cast<std::streamoff>(std::filesystem::file_size(name) / 2)};
		file.seekg(middle);
		auto const byte{static_cast<char>(file.get())};
		file.seekp(middle);
		file.put(static_cast<char>(~byte));
		REQUIRE(file.good());
	}
	CHECK_FALSE(readSplitTapes(folder.path("a.logic.eu07"), folder.path(), engine, settings, back, backtable).empty());
	CHECK(back.empty());
	CHECK(temporaries() == 0);
}

TEST_CASE("the files which give no token count for the cache too: an include of includes, an empty one, a missing one") {
	test::scratch_folder const folder{"logic_cache_files"};
	folder.write("main.scn", "include outer.scm end\ninclude empty.scm end\ninclude absent.scm end\n");
	folder.write("outer.scm", "include inner.scm end\n");
	folder.write("inner.scm", "node 1 0 a model 0 0 0 none 1 endmodel\n");
	folder.write("empty.scm", "// nothing here yet\n");
	parser_tape::writer recorder;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path()};
		input.startRecording(recorder);
		while (!input.getToken<std::string>().empty()) {
			// reading the tokens is what the recorder needs
		}
	}
	auto const files{recorder.files()};
	auto const listed = [&files](std::string_view const Name) {
		return std::ranges::any_of(files, [Name](std::string_view const File) { return File.ends_with(Name); });
	};
	CHECK(listed("outer.scm"));
	CHECK(listed("inner.scm"));
	CHECK(listed("empty.scm"));
	CHECK(listed("absent.scm"));
	auto const tape{recorder.finish()};
	world_logic_cache::load_settings const settings{};
	auto const cachefile{folder.path("main.logic.eu07")};
	REQUIRE(world_logic_cache::write(cachefile, tape, files, 1, settings).empty());
	std::string back;
	CHECK(world_logic_cache::read(cachefile, 1, settings, back).empty());
	// a new include in the file of includes, a line in the empty one, the missing one made: each makes the cache old
	folder.write("outer.scm", "include inner.scm end\ninclude more.scm end\n");
	CHECK_FALSE(world_logic_cache::read(cachefile, 1, settings, back).empty());
	REQUIRE(world_logic_cache::write(cachefile, tape, files, 1, settings).empty());
	folder.write("empty.scm", "node 2 0 b model 0 0 0 none 2 endmodel\n");
	CHECK_FALSE(world_logic_cache::read(cachefile, 1, settings, back).empty());
	REQUIRE(world_logic_cache::write(cachefile, tape, files, 1, settings).empty());
	folder.write("absent.scm", "node 3 0 c model 0 0 0 none 3 endmodel\n");
	CHECK_FALSE(world_logic_cache::read(cachefile, 1, settings, back).empty());
}

namespace {

// a statement of the table in the region, none (0) for one of the whole package
world_logic_cache::statement statement_in(std::uint64_t const Region, bool const Vehicles = false) {
	world_logic_cache::statement item;
	item.region = Region;
	item.vehicles = Vehicles;
	return item;
}

world_logic_cache::event_references event_of(std::string Name, std::size_t const Statement, std::vector<std::uint64_t> Regions, std::vector<std::size_t> Children = {}) {
	world_logic_cache::event_references item;
	item.name = std::move(Name);
	item.statement = Statement;
	item.regions = std::move(Regions);
	item.children = std::move(Children);
	return item;
}

} // namespace

TEST_CASE("an event goes with the regions of the statements that made what it refers to, and what no statement of a region made doesn't place it") {
	auto const west{world_logic_cache::statement_region(0.0, 0.0)};
	auto const east{world_logic_cache::statement_region(20000.0, 0.0)};
	auto const low{std::min(west, east)};
	auto const high{std::max(west, east)};
	CHECK(world_logic_cache::event_regions({}).empty());
	CHECK(world_logic_cache::event_regions({0, 0}).empty());
	CHECK(world_logic_cache::event_regions({high, 0, low, high}) == std::vector<std::uint64_t>{low, high});

	world_logic_cache::statement_table table;
	// 0, 1: cells of the two regions; 2-7: the events, of the whole package as recorded; 8: an event put into a region already
	table.statements = {statement_in(west), statement_in(east), statement_in(0), statement_in(0), statement_in(0), statement_in(0), statement_in(0), statement_in(0), statement_in(east)};
	std::vector const events{
		event_of("sem_west", 2, {west}, {1}),
		event_of("both", 3, {west, east}, {2}),
		// the cell of a test, built into the simulation, made by no statement
		event_of("test_pass", 4, {0}),
		// a cell of a region and the time of the simulation
		event_of("by_time", 5, {west, 0}),
		// an event of the whole package which sets off events in the regions and in the package
		event_of("line_multi", 6, {}, {0, 2, 6}),
		// a name more than one statement gives
		event_of("repeated", std::string::npos, {east}),
		event_of("sem_east", 7, {east}),
		event_of("placed", 8, {west}),
	};
	auto const placement{world_logic_cache::place_events(table, events, {6, 2, 1, 9})};
	CHECK(placement.placed == 4);
	CHECK(table.statements[2].region == west);
	CHECK(table.statements[3].region == low);
	CHECK(table.statements[4].region == 0);
	CHECK(table.statements[5].region == west);
	CHECK(table.statements[6].region == 0);
	CHECK(table.statements[7].region == east);
	// an event in a region already stays there
	CHECK(table.statements[8].region == east);
	// "both" binds the two regions by what it refers to; "sem_west" sets off "both", bound already, and "both" sets off "test_pass",
	// of the whole package, which binds nothing
	REQUIRE(placement.bindings.size() == 1);
	CHECK(placement.bindings.front() == world_logic_cache::event_placement::binding{1, false, low, high});
	CHECK(table.bindings == std::vector<world_logic_cache::region_binding>{{low, high}});
	// what the event of the whole package sets off in regions waits for them, so does what a launcher of the whole package sets off
	// ("both", launched); "line_multi" and "test_pass" are of the whole package, and index 9 is no event
	std::vector<std::pair<std::string, std::uint64_t>> const deferred{{"both", low}, {"sem_east", east}, {"sem_west", west}};
	CHECK(table.deferred_events == deferred);
}

TEST_CASE("a load by regions starts with the statements of its start regions, then those of the package with the consists among them") {
	auto const west{world_logic_cache::statement_region(0.0, 0.0)};
	auto const east{world_logic_cache::statement_region(20000.0, 0.0)};
	world_logic_cache::statement_table table;
	table.statements = {statement_in(west), statement_in(0), statement_in(east), statement_in(west, true), statement_in(0), statement_in(east, true), statement_in(west)};
	CHECK(world_logic_cache::start_statements(table).empty());
	table.start_regions = {west};
	CHECK(world_logic_cache::start_statements(table) == std::vector<std::size_t>{0, 6, 1, 3, 4});
	table.start_regions = {std::min(west, east), std::max(west, east)};
	CHECK(world_logic_cache::start_statements(table) == std::vector<std::size_t>{0, 2, 6, 1, 3, 4, 5});
}

TEST_CASE("the statements of a trainset with a driver stay together when its vehicle made a track at the free end of its own") {
	auto const west{world_logic_cache::statement_region(0.0, 0.0)};
	world_logic_cache::statement_table table;
	// 0: a cell; 1-3: trainset, the vehicle, whose track made at the free end of its own (TTrack::NullCreate()) gave its statement the
	// region, and endtrainset
	table.statements = {statement_in(west), statement_in(0), statement_in(west), statement_in(0)};
	table.start_regions = {west};
	CHECK_FALSE(world_logic_cache::StatementsTogether(table, 1, 3));
	// split, the vehicle is replayed ahead of its trainset, with none open
	CHECK(world_logic_cache::start_statements(table) == std::vector<std::size_t>{0, 2, 1, 3});

	CHECK(world_logic_cache::KeepTogether(table, 1, 3));
	CHECK(world_logic_cache::StatementsTogether(table, 1, 3));
	CHECK(world_logic_cache::region_of_statement(table, 2) == 0);
	CHECK(world_logic_cache::start_statements(table) == std::vector<std::size_t>{0, 1, 2, 3});
	CHECK_FALSE(world_logic_cache::KeepTogether(table, 1, 3));
}

TEST_CASE("a trainset whose statements have one region and one vehicles flag is together and stays as it is") {
	auto const west{world_logic_cache::statement_region(0.0, 0.0)};
	world_logic_cache::statement_table table;
	// 0-2: a consist standing with no driver, placed in its region; 3-5: one of the whole package; 6-8: one split by the vehicles flag
	table.statements = {statement_in(west, true), statement_in(west, true), statement_in(west, true), statement_in(0), statement_in(0), statement_in(0), statement_in(west, true), statement_in(west), statement_in(west, true)};
	auto const before{table.statements};
	CHECK_FALSE(world_logic_cache::KeepTogether(table, 0, 2));
	CHECK_FALSE(world_logic_cache::KeepTogether(table, 3, 5));
	// past the table, or the wrong way round: nothing to keep together
	CHECK_FALSE(world_logic_cache::KeepTogether(table, 7, 9));
	CHECK_FALSE(world_logic_cache::KeepTogether(table, 2, 1));
	CHECK(table.statements == before);

	CHECK(world_logic_cache::KeepTogether(table, 6, 8));
	for (std::size_t index = 6; index <= 8; ++index) {
		CHECK(table.statements[index].region == 0);
		CHECK_FALSE(table.statements[index].vehicles);
	}
}

TEST_CASE("a load by regions keeps the segments of the statements it can still replay, the others go") {
	world_logic_cache::statement_table table;
	table.statements = {statement_in(1), statement_in(0), statement_in(2), statement_in(3)};
	table.statements[0].segment = 0;
	table.statements[1].segment = 1;
	table.statements[2].segment = 1;
	table.statements[3].segment = 2;
	CHECK(world_logic_cache::SegmentsInUse(table, 4, {0, 3}) == std::vector<bool>{true, false, true, false});
	CHECK(world_logic_cache::SegmentsInUse(table, 4, {2}) == std::vector<bool>{false, true, false, false});
	// an index past the table, or a statement of a segment past those given, uses none
	CHECK(world_logic_cache::SegmentsInUse(table, 2, {3, 7}) == std::vector<bool>{false, false});
	CHECK(world_logic_cache::SegmentsInUse(table, 3, {}) == std::vector<bool>{false, false, false});
}

TEST_CASE("the statements kept for the regions loaded later end where they did in the whole table, with their contexts renumbered") {
	world_logic_cache::statement_table table;
	table.statements = {statement_in(1), statement_in(1), statement_in(2), statement_in(2), statement_in(3)};
	std::vector<std::uint64_t> const offsets{0, 10, 0, 25, 40};
	std::vector<std::uint32_t> const segments{0, 0, 1, 1, 1};
	std::vector<std::uint32_t> const contexts{0, 1, 1, 2, 0};
	for (std::size_t index = 0; index < table.statements.size(); ++index) {
		table.statements[index].offset = offsets[index];
		table.statements[index].segment = segments[index];
		table.statements[index].context = contexts[index];
	}
	for (auto const x : {1.0, 2.0, 3.0}) {
		world_logic_cache::context item;
		item.has_offset = true;
		item.offset_x = x;
		table.contexts.push_back(item);
	}
	// each once, in any order; an index past the table is left out
	auto const kept{world_logic_cache::KeepStatements(table, {4, 2, 0, 4, 9}, {30, 60})};
	CHECK(kept.indices == std::vector<std::size_t>{0, 2, 4});
	REQUIRE(kept.statements.size() == 3);
	// the next statement of the whole table on the segment, left out or not, ends it; the last of a segment ends ahead of the end mark
	CHECK(kept.ends == std::vector<std::uint64_t>{10, 25, 59});
	CHECK(kept.statements[1].region == table.statements[2].region);
	CHECK(kept.statements[1].offset == 0);
	REQUIRE(kept.contexts.size() == 2);
	CHECK(kept.contexts[kept.statements[0].context].offset_x == 1.0);
	CHECK(kept.contexts[kept.statements[1].context].offset_x == 2.0);
	CHECK(kept.contexts[kept.statements[2].context].offset_x == 1.0);
	CHECK(kept.Find(2) == 1);
	CHECK(kept.Find(4) == 2);
	CHECK(kept.Find(3) == std::string::npos);
	CHECK(kept.Find(10) == std::string::npos);
}

TEST_CASE("the tapes kept for the regions loaded later are mapped from temporary files with the same bytes, the others let go of") {
	test::scratch_folder const folder{"kept_segments"};
	std::vector<world_logic_cache::segment> segments(4);
	segments[0].tape = "the tape of a region still waiting";
	segments[1].tape = "the tape of the whole package, replayed already";
	segments[2].tape = "";
	segments[3].tape = "another tape still needed";
	auto const name{folder.path("scenario.logic.eu07")};
	auto const kept{world_logic_cache::KeepSegments(segments, {true, false, true, true}, name)};
	CHECK(kept.held == 0);
	CHECK(kept.dropped >= std::string_view{"the tape of the whole package, replayed already"}.size());
	CHECK(kept.mapped >= std::string_view{"the tape of a region still waiting"}.size() + std::string_view{"another tape still needed"}.size());
	REQUIRE(segments[0].mapped != nullptr);
	CHECK(segments[0].tape.empty());
	CHECK(segments[0].bytes() == "the tape of a region still waiting");
	CHECK(segments[3].bytes() == "another tape still needed");
	// let go of: no bytes left
	CHECK(segments[1].mapped == nullptr);
	CHECK(segments[1].bytes().empty());
	// an empty tape stays as it is
	CHECK(segments[2].mapped == nullptr);
	CHECK(segments[2].bytes().empty());
	// the files go with the mappings
	segments.clear();
	CHECK(std::filesystem::is_empty(folder.root()));
}

TEST_CASE("an include is named by its file, its parameters, the transformations and the settings in force at it") {
	world_logic_cache::context const plain;
	auto const key{world_logic_cache::include_key("part.inc", {"5"}, plain, 1, false)};
	CHECK(key != 0);
	CHECK(world_logic_cache::include_key("part.inc", {"5"}, plain, 1, false) == key);
	CHECK(world_logic_cache::include_key("other.inc", {"5"}, plain, 1, false) != key);
	CHECK(world_logic_cache::include_key("part.inc", {"7"}, plain, 1, false) != key);
	CHECK(world_logic_cache::include_key("part.inc", {"5", "end"}, plain, 1, false) != key);
	auto moved{plain};
	moved.has_offset = true;
	moved.offset_x = 100.0;
	CHECK(world_logic_cache::include_key("part.inc", {"5"}, moved, 1, false) != key);
	CHECK(world_logic_cache::include_key("part.inc", {"5"}, plain, 2, false) != key);
	CHECK(world_logic_cache::include_key("part.inc", {"5"}, plain, 1, true) != key);
	// the settings of the includes: not the text put ahead of the scenario nor the trainsets put in place of its own
	world_logic_cache::load_settings settings;
	auto const maps{world_logic_cache::settings_hash(settings)};
	settings.prepend = "time 12:00 endtime";
	settings.trainset_overrides = "12=trainset none t1 0 0 endtrainset;";
	CHECK(world_logic_cache::settings_hash(settings) == maps);
	settings.load_traction = false;
	CHECK(world_logic_cache::settings_hash(settings) != maps);
	// treegenx.classic gives other tokens to the includes of the trees; off, the caches made before it stay current
	world_logic_cache::load_settings trees;
	CHECK(world_logic_cache::settings_hash(trees) == world_logic_cache::settings_hash(world_logic_cache::load_settings{}));
	trees.classicTrees = true;
	CHECK(world_logic_cache::settings_hash(trees) != world_logic_cache::settings_hash(world_logic_cache::load_settings{}));
}

namespace {

// a trainset of the statements from first to last, one of each vehicle between trainset and endtrainset, its vehicles standing in the
// regions given
world_logic_cache::RecordedTrainset trainset_of(std::size_t const First, std::size_t const Last, std::vector<std::uint64_t> Regions, bool const Keeps) {
	world_logic_cache::RecordedTrainset trainset;
	trainset.first = First;
	trainset.last = Last;
	trainset.regions = std::move(Regions);
	for (auto index{First + 1}; index < Last; ++index) {
		trainset.vehicleStatements.push_back(index);
		trainset.vehicles.push_back(std::format("vehicle{}", index));
	}
	trainset.keeps = Keeps;
	return trainset;
}

// a recording which takes over the includes a cache of another version of the scenario holds, as the loader makes it: the includes
// noted where they open, and the runs of statements taken over
struct reusing_recording {
	recorded_scenario recorded;
	std::map<std::size_t, std::uint64_t> keys;
	std::vector<world_logic_cache::reused_run> runs;
};

reusing_recording record_reusing(test::scratch_folder const &Folder, std::string const &File, world_logic_cache::reusable_cache const *Cache) {
	reusing_recording result;
	auto &recorded{result.recorded};
	parser_tape::writer recorder;
	{
		cParser input{File, cParser::buffer_FILE, Folder.path()};
		input.startRecording(recorder);
		input.tapeIncludes([&result, &recorder, Cache](std::string const &Include, std::vector<std::string> const &Parameters) -> std::shared_ptr<parser_tape::reader> {
			auto const key{world_logic_cache::include_key(Include, Parameters, {}, 0, false)};
			if (Cache != nullptr) {
				if (auto const lookup{Cache->includes.find(key)}; lookup != Cache->includes.end()) {
					result.runs.emplace_back( result.recorded.table.statements.size(), 0, lookup->second, Cache->first[lookup->second] );
					return std::make_shared<parser_tape::reader>(Cache->segments[lookup->second].bytes());
				}
			}
			result.keys.insert_or_assign(recorder.position(), key);
			return nullptr;
		});
		while (true) {
			auto const position{recorder.position()};
			auto const state{recorder.last_state()};
			auto token{input.getToken<std::string>()};
			if (token.empty())
				break;
			auto const reused{input.tapeIncluded()};
			world_logic_cache::statement item;
			item.offset = position;
			item.start = state;
			item.context = recorded.table.context_index({});
			recorded.table.statements.push_back(item);
			recorded.tokens.emplace_back();
			while (true) {
				recorded.tokens.back().push_back(token);
				if (token == "endmodel")
					break;
				token = input.getToken<std::string>();
			}
			if (reused)
				++result.runs.back().count;
		}
	}
	recorded.files = recorder.files();
	recorded.includes = recorder.includes();
	recorded.tape = recorder.finish();
	return result;
}

// a map and a template, each large enough for a file of its own (world_logic_cache::shared_segment_minimum)
void write_reused_map(test::scratch_folder const &Folder) {
	std::string map;
	std::string templated;
	for (int index = 0; index < 2000; ++index) {
		map += std::format("node {} 0 m{} model {} 0 0 none {} endmodel\n", index, index, index * 10, index);
		templated += std::format("node (p1) 0 t(p1)_{} model {} 0 0 none {} endmodel\n", index, index * 5, index);
	}
	Folder.write("part.scm", map);
	Folder.write("tpl.inc", templated);
}

// a.scn recorded whole and written to a.logic.eu07 by its segments, the cache then read back for its includes to be taken over
struct reusable_scenario {
	reusing_recording first;
	std::vector<world_logic_cache::segment> segments;
	world_logic_cache::reusable_cache cache;
};

reusable_scenario cache_for_reuse(test::scratch_folder const &Folder, std::uint64_t const Engine, world_logic_cache::load_settings const &Settings) {
	auto const cachefile{Folder.path("a.logic.eu07")};
	reusable_scenario result{record_reusing(Folder, "a.scn", nullptr), {}, {}};
	auto &recorded{result.first.recorded};
	REQUIRE(world_logic_cache::split_tape(recorded.tape, recorded.files, recorded.includes, recorded.table, result.segments).empty());
	world_logic_cache::name_includes(result.segments, result.first.keys);
	REQUIRE(world_logic_cache::write_split(cachefile, Folder.path(), result.segments, recorded.files, Engine, Settings, recorded.table).empty());
	REQUIRE(world_logic_cache::read_reusable(cachefile, Folder.path(), Engine, Settings, result.cache).empty());
	return result;
}

} // namespace

TEST_CASE("a trainset is placed with all its statements: in the region of a consist standing with no driver, with the whole package otherwise") {
	auto const west{world_logic_cache::statement_region(0.0, 0.0)};
	auto const east{world_logic_cache::statement_region(20000.0, 0.0)};
	auto const north{world_logic_cache::statement_region(0.0, 20000.0)};
	world_logic_cache::statement_table table;
	// 0: a cell of the start region; 1-3: trainset, a vehicle, endtrainset. the vehicle stands on a track of the east at its free end,
	// and the track it made there (TTrack::NullCreate()) gave its statement the region of the north
	table.statements = {statement_in(west), statement_in(0), statement_in(north), statement_in(0)};
	table.start_regions = {west};

	SUBCASE("a driver: all of it with the whole package, replayed at the start in its order") {
		CHECK(world_logic_cache::PlaceTrainset(table, trainset_of(1, 3, {east}, true)).empty());
		CHECK(world_logic_cache::StatementsTogether(table, 1, 3));
		CHECK(world_logic_cache::region_of_statement(table, 2) == 0);
		CHECK(world_logic_cache::start_statements(table) == std::vector<std::size_t>{0, 1, 2, 3});
	}
	SUBCASE("no driver: all of it in the first of its regions, its vehicles parked there, its regions returned to be bound to it, and not replayed at the start") {
		auto const regions{world_logic_cache::PlaceTrainset(table, trainset_of(1, 3, {east, east}, false))};
		auto expected{std::vector<std::uint64_t>{east, north}};
		std::ranges::sort(expected);
		CHECK(regions == expected);
		for (std::size_t index = 1; index <= 3; ++index) {
			CHECK(table.statements[index].region == expected.front());
			CHECK(table.statements[index].vehicles);
		}
		CHECK(table.parked_vehicles == std::vector<std::pair<std::string, std::uint64_t>>{{"vehicle2", expected.front()}});
		CHECK(world_logic_cache::start_statements(table) == std::vector<std::size_t>{0});
	}
	SUBCASE("no driver, a statement of another region among its own: all of it with the whole package") {
		// 1-4: trainset, a vehicle, a node of the north, endtrainset
		table.statements = {statement_in(west), statement_in(0), statement_in(0), statement_in(north), statement_in(0)};
		auto trainset{trainset_of(1, 4, {east}, false)};
		trainset.vehicles.pop_back();
		trainset.vehicleStatements.pop_back();
		CHECK(world_logic_cache::PlaceTrainset(table, trainset).empty());
		CHECK(world_logic_cache::StatementsTogether(table, 1, 4));
		CHECK(world_logic_cache::region_of_statement(table, 3) == 0);
	}
	SUBCASE("no driver, statements of its own besides its vehicles: all of it in the first of its regions") {
		auto expected{std::vector<std::uint64_t>{east, north}};
		std::ranges::sort(expected);
		auto trainset{trainset_of(1, 3, {east}, false)};
		std::vector<std::size_t> started{0};
		SUBCASE("reversed ahead of its vehicles") {
			// 1-4: trainset, reversed, the vehicle, endtrainset
			table.statements = {statement_in(west), statement_in(0), statement_in(0), statement_in(north), statement_in(0)};
			trainset.last = 4;
			trainset.vehicleStatements = {3};
		}
		SUBCASE("left open: no endtrainset ahead of the next trainset") {
			// 1-2: trainset, the vehicle; 3: the trainset statement of the next one
			trainset.last = 2;
			started = {0, 3};
		}
		SUBCASE("a vehicle read but not made, as of a missing .fiz") {
			// 1-4: trainset, the vehicle not made, the vehicle, endtrainset
			table.statements = {statement_in(west), statement_in(0), statement_in(0), statement_in(north), statement_in(0)};
			trainset.last = 4;
			trainset.vehicleStatements = {2, 3};
			trainset.vehicles = {"vehicle3"};
		}
		CHECK(world_logic_cache::PlaceTrainset(table, trainset) == expected);
		for (auto index{trainset.first}; index <= trainset.last; ++index) {
			CHECK(table.statements[index].region == expected.front());
			CHECK(table.statements[index].vehicles);
		}
		CHECK(world_logic_cache::start_statements(table) == started);
	}
	SUBCASE("no regions recorded: with the whole package") {
		CHECK(world_logic_cache::PlaceTrainset(table, trainset_of(1, 3, {}, false)).empty());
		CHECK(world_logic_cache::StatementsTogether(table, 1, 3));
		CHECK(world_logic_cache::region_of_statement(table, 2) == 0);
	}
	SUBCASE("a range past the table: nothing changes") {
		auto const before{table.statements};
		CHECK(world_logic_cache::PlaceTrainset(table, trainset_of(2, 4, {east}, false)).empty());
		CHECK(table.statements == before);
	}
}

TEST_CASE("the recording of the trainsets: one left open ends with the statement ahead of the next, each with the statements of its vehicles") {
	world_logic_cache::TrainsetRecording recording;
	// 0: trainset, 1-2: its vehicles, no endtrainset; 3: trainset, which closes the one before as it opens (open_trainset()); 4: its
	// vehicle; 5: endtrainset
	recording.Open(0, false);
	recording.AddVehicle(1);
	recording.AddVehicle(2);
	recording.Close(3, {});
	recording.Open(3, true);
	recording.AddVehicle(4);
	recording.Close(5, {});
	auto const &trainsets{recording.Trainsets()};
	REQUIRE(trainsets.size() == 2);
	CHECK(trainsets[0].first == 0);
	CHECK(trainsets[0].last == 2);
	CHECK(trainsets[0].vehicleStatements == std::vector<std::size_t>{1, 2});
	CHECK(trainsets[1].first == 3);
	CHECK(trainsets[1].last == 5);
	CHECK(trainsets[1].vehicleStatements == std::vector<std::size_t>{4});
}

TEST_CASE("the recording of the trainsets: one left open with no vehicles isn't recorded, and the record ahead of it stays as it was") {
	world_logic_cache::TrainsetRecording recording;
	// 0-2: trainset, a vehicle, endtrainset; 3: trainset with no vehicles, left open (its endtrainset finds it empty and records
	// nothing); 4: trainset; 5: a vehicle; 6: endtrainset
	recording.Open(0, false);
	recording.AddVehicle(1);
	recording.Close(2, {});
	recording.Open(3, false);
	recording.Open(4, true);
	recording.AddVehicle(5);
	recording.Close(6, {});
	auto const &trainsets{recording.Trainsets()};
	REQUIRE(trainsets.size() == 2);
	CHECK(trainsets[0].first == 0);
	CHECK(trainsets[0].last == 2);
	CHECK(trainsets[1].first == 4);
	CHECK(trainsets[1].last == 6);
	CHECK(trainsets[1].vehicleStatements == std::vector<std::size_t>{5});
}

TEST_CASE("the check of the trainsets puts one split by the placement with the whole package, and leaves those together alone") {
	auto const west{world_logic_cache::statement_region(0.0, 0.0)};
	auto const east{world_logic_cache::statement_region(20000.0, 0.0)};
	world_logic_cache::statement_table table;
	// 0-3: a consist standing with no driver; 3-5 a consist with a driver, whose range takes the last statement of the one before, as
	// that of a trainset left open without endtrainset was recorded before: its trainset statement alone
	table.statements = {statement_in(0), statement_in(0), statement_in(0), statement_in(0), statement_in(0), statement_in(0)};
	std::vector const trainsets{trainset_of(0, 3, {east}, false), trainset_of(3, 5, {west}, true)};
	for (auto const &trainset : trainsets)
		world_logic_cache::PlaceTrainset(table, trainset);
	CHECK_FALSE(world_logic_cache::StatementsTogether(table, 0, 3));
	CHECK(world_logic_cache::CheckTrainsets(table, trainsets) == std::vector<std::string>{"vehicle1"});
	CHECK(world_logic_cache::StatementsTogether(table, 0, 3));
	CHECK(world_logic_cache::StatementsTogether(table, 3, 5));
	CHECK(world_logic_cache::CheckTrainsets(table, trainsets).empty());
}


namespace {

// what a statement replays: where it begins and ends, its start state, its transformations and its bytes on the tape of its segment
struct replayed_statement {
	std::uint64_t offset{0};
	std::size_t end{0};
	std::size_t line{0};
	double offsetx{0.0};
	std::string bytes;

	friend bool operator==(replayed_statement const &, replayed_statement const &) = default;
};

std::optional<replayed_statement> replayed_of(world_logic_cache::statement_table const &Table, world_logic_cache::KeptStatements const &Kept, std::vector<world_logic_cache::segment> const &Segments, std::size_t const Index) {
	auto const replayed{world_logic_cache::ToReplay(Table, Kept, Segments, Index)};
	if (!replayed.has_value())
		return std::nullopt;
	auto const &item{*replayed->item};
	auto const bytes{Segments[item.segment].bytes()};
	return replayed_statement{item.offset, replayed->end, item.start.line, replayed->transformations->offset_x, std::string{bytes.substr(static_cast<std::size_t>(item.offset), replayed->end - static_cast<std::size_t>(item.offset))}};
}

} // namespace

TEST_CASE("a region replayed from the statements and the tapes kept replays what it replayed from the whole table") {
	test::scratch_folder const folder{"kept_round_trip"};
	auto const a{world_logic_cache::statement_region(0.0, 0.0)};
	auto const b{world_logic_cache::statement_region(20000.0, 0.0)};
	auto const c{world_logic_cache::statement_region(0.0, 20000.0)};
	// three regions on two segments; the last statement of the first segment is one of b, followed by one of c on the second
	world_logic_cache::statement_table table;
	table.statements = {statement_in(a), statement_in(b), statement_in(c), statement_in(a), statement_in(b)};
	std::vector<std::uint64_t> const offsets{0, 10, 0, 7, 20};
	std::vector<std::uint32_t> const segments{0, 0, 1, 1, 1};
	std::vector<std::uint32_t> const contexts{0, 1, 1, 2, 0};
	for (std::size_t index = 0; index < table.statements.size(); ++index) {
		table.statements[index].offset = offsets[index];
		table.statements[index].segment = segments[index];
		table.statements[index].context = contexts[index];
		table.statements[index].start.line = 100 + index;
	}
	for (auto const x : {1.0, 2.0, 3.0}) {
		world_logic_cache::context item;
		item.has_offset = true;
		item.offset_x = x;
		table.contexts.push_back(item);
	}
	std::vector<world_logic_cache::segment> tapes(2);
	tapes[0].tape = "statement of a.statement of b.";
	tapes[1].tape = "of c.. of a ...... of b, to the end of the tape.";
	// the statements of b, which waits, and of c, which can be let go of and loaded anew; a was replayed at the start
	std::vector<std::size_t> const kept{4, 2, 1};
	std::vector<std::optional<replayed_statement>> before;
	world_logic_cache::KeptStatements const none{};
	for (std::size_t index = 0; index < table.statements.size(); ++index)
		before.push_back(replayed_of(table, none, tapes, index));
	REQUIRE(before[1].has_value());
	// the last statement of the first segment ends ahead of its end mark, as the next one is on the second
	CHECK(before[1]->end == tapes[0].tape.size() - 1);
	CHECK_FALSE(replayed_of(table, none, tapes, 5).has_value());

	auto const used{world_logic_cache::SegmentsInUse(table, tapes.size(), kept)};
	std::vector const sizes{tapes[0].tape.size(), tapes[1].tape.size()};
	auto const keptstatements{world_logic_cache::KeepStatements(table, kept, sizes)};
	// the table goes, as state_serializer::trimRegions() lets it go
	world_logic_cache::statement_table emptied;
	auto const tapesheld{world_logic_cache::KeepSegments(tapes, used, folder.path("a.logic.eu07"))};
	CHECK(tapesheld.held == 0);
	REQUIRE(tapes[0].mapped != nullptr);
	REQUIRE(tapes[1].mapped != nullptr);
	// named as the next recording of the cache, which removes those a crash left, knows them
	for (auto const &entry : std::filesystem::directory_iterator{folder.root()}) {
		auto const name{entry.path().filename().string()};
		CHECK(name.starts_with("a.logic.eu07."));
		CHECK(name.ends_with(".tape.tmp"));
	}
	for (auto const index : kept)
		CHECK(replayed_of(emptied, keptstatements, tapes, index) == before[index]);
	// a statement not kept, or past the table, is refused
	CHECK_FALSE(world_logic_cache::ToReplay(emptied, keptstatements, tapes, 0).has_value());
	CHECK_FALSE(world_logic_cache::ToReplay(emptied, keptstatements, tapes, 3).has_value());
	CHECK_FALSE(world_logic_cache::ToReplay(emptied, keptstatements, tapes, 9).has_value());
	tapes.clear();
	CHECK(std::filesystem::is_empty(folder.root()));
}

TEST_CASE("a tape whose temporary file can't be written stays in memory as it was, and no file is left") {
	test::scratch_folder const folder{"kept_segments_unwritable"};
	std::vector<world_logic_cache::segment> segments(1);
	segments[0].tape = "the tape of a region still waiting";
	auto const kept{world_logic_cache::KeepSegments(segments, {true}, folder.path("missing/scenario.logic.eu07"))};
	CHECK(kept.mapped == 0);
	CHECK(kept.held >= segments[0].tape.size());
	CHECK(segments[0].mapped == nullptr);
	CHECK(segments[0].bytes() == "the tape of a region still waiting");
	CHECK(std::filesystem::is_empty(folder.root()));
}

TEST_CASE("the tapes kept for the regions with trainsets chosen in the launcher are named after the cache of those trainsets") {
	test::scratch_folder const folder{"kept_segments_trainsets"};
	world_logic_cache::load_settings settings;
	CHECK(world_logic_cache::file_name(folder.path(), "a.scn", settings) == world_logic_cache::file_name(folder.path(), "a.scn"));
	settings.trainset_overrides = "12=trainset none t1 0 0 endtrainset;";
	auto const cache{world_logic_cache::file_name(folder.path(), "a.scn", settings)};
	CHECK(cache == world_logic_cache::file_name(folder.path(), "a.scn", true));
	std::vector<world_logic_cache::segment> segments(1);
	segments[0].tape = "the tape of a region still waiting";
	REQUIRE(world_logic_cache::KeepSegments(segments, {true}, cache).mapped > 0);
	// on Windows the file stays while it is mapped; on Linux it is unlinked once mapped, so its name is also checked as given
	for (auto const &entry : std::filesystem::directory_iterator{folder.root()})
		CHECK(entry.path().filename().string().starts_with("a.trainsets.logic.eu07."));
	auto const tape{std::filesystem::path{world_logic_cache::TapeFileName(cache)}.filename().string()};
	CHECK(tape.starts_with("a.trainsets.logic.eu07."));
	segments.clear();
	CHECK(std::filesystem::is_empty(folder.root()));
	// the file a crash would have left goes as the cache of the trainsets records
	folder.write(tape, "tape");
	world_logic_cache::RemoveStaleTapeFiles(cache);
	CHECK(std::filesystem::is_empty(folder.root()));
}

TEST_CASE("a scenario file changed with its includes as they were takes over their shared segments, and replays as recorded whole") {
	test::scratch_folder const folder{"logic_reuse"};
	write_reused_map(folder);
	folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.scm end\ninclude tpl.inc 5 end\nnode 3 0 c model 0 0 0 none 3 endmodel\n");
	world_logic_cache::load_settings const settings;
	constexpr std::uint64_t engine{0x5678};
	auto const scenery{folder.path()};
	auto const cachefile{folder.path("a.logic.eu07")};
	{
		auto first{record_reusing(folder, "a.scn", nullptr)};
		std::vector<world_logic_cache::segment> segments;
		REQUIRE(world_logic_cache::split_tape(first.recorded.tape, first.recorded.files, first.recorded.includes, first.recorded.table, segments).empty());
		world_logic_cache::name_includes(segments, first.keys);
		REQUIRE(segments.size() == 4);
		// the map and the template are named by their includes, the scenario isn't
		CHECK(segments[0].include == 0);
		CHECK(segments[1].include == world_logic_cache::include_key("part.scm", {}, {}, 0, false));
		CHECK(segments[2].include == world_logic_cache::include_key("tpl.inc", {"5"}, {}, 0, false));
		CHECK(segments[3].include == 0);
		REQUIRE(world_logic_cache::write_split(cachefile, scenery, segments, first.recorded.files, engine, settings, first.recorded.table).empty());
	}

	// as the launcher writes it with another time and other trainsets: the includes in another order, and one with other parameters
	folder.write("a.scn", "// another time\nnode 2 0 b model 0 0 0 none 2 endmodel\ninclude tpl.inc 5 end\ninclude part.scm end\nnode 4 0 d model 0 0 0 none 4 endmodel\ninclude tpl.inc 7 end\n");
	std::vector<world_logic_cache::segment> back;
	world_logic_cache::statement_table backtable;
	CHECK_FALSE(readSplitTapes(cachefile, scenery, engine, settings, back, backtable).empty());
	world_logic_cache::reusable_cache cache;
	auto const reason{world_logic_cache::read_reusable(cachefile, scenery, engine, settings, cache)};
	INFO(reason);
	REQUIRE(reason.empty());
	CHECK(cache.includes.size() == 2);
	auto const files{cache.files};

	auto whole{record_reusing(folder, "a.scn", nullptr)};
	auto reusing{record_reusing(folder, "a.scn", &cache)};
	// the reader gets the very same tokens, the tape recorded holds none of the includes taken over
	CHECK(reusing.recorded.tokens == whole.recorded.tokens);
	REQUIRE(reusing.runs.size() == 2);
	CHECK(reusing.runs[0].first == 1);
	CHECK(reusing.runs[0].count == 2000);
	CHECK(reusing.runs[1].first == 2001);
	CHECK(reusing.runs[1].count == 2000);
	CHECK(reusing.recorded.tape.size() * 2 < whole.recorded.tape.size());

	std::vector<world_logic_cache::segment> wholesegments;
	REQUIRE(world_logic_cache::split_tape(whole.recorded.tape, whole.recorded.files, whole.recorded.includes, whole.recorded.table, wholesegments).empty());
	std::vector<world_logic_cache::segment> segments;
	auto error{world_logic_cache::split_reused(reusing.recorded.tape, reusing.recorded.files, reusing.recorded.includes, reusing.runs, cache.segments, cache.statements, reusing.recorded.table, segments)};
	INFO(error);
	REQUIRE(error.empty());
	world_logic_cache::name_includes(segments, reusing.keys);
	// the scenario, the template and the map taken over, the scenario, the template with other parameters recorded
	REQUIRE(segments.size() == 5);
	REQUIRE(wholesegments.size() == 5);
	for (std::size_t index = 0; index < segments.size(); ++index) {
		CHECK(segments[index].shared == wholesegments[index].shared);
		CHECK((segments[index].include != 0) == (segments[index].shared != 0));
	}
	CHECK(segments[1].include == world_logic_cache::include_key("tpl.inc", {"5"}, {}, 0, false));
	CHECK(segments[4].include == world_logic_cache::include_key("tpl.inc", {"7"}, {}, 0, false));
	for (std::size_t index = 0; index < reusing.recorded.table.statements.size(); ++index) {
		int mainline{0};
		CHECK(replayed_tokens(segments, reusing.recorded.table, index, mainline) == whole.recorded.tokens[index]);
		if (index >= 1 && index <= 4000)
			CHECK(mainline == -1);
	}

	// written with the files of the cache it took over from, and replayed while they are as they were
	auto sources{reusing.recorded.files};
	for (auto const &name : std::span{files}.subspan(1))
		if (std::ranges::find(sources, name) == sources.end())
			sources.push_back(name);
	REQUIRE(world_logic_cache::write_split(cachefile, scenery, segments, sources, engine, settings, reusing.recorded.table).empty());
	auto const current{readSplitTapes(cachefile, scenery, engine, settings, back, backtable)};
	INFO(current);
	REQUIRE(current.empty());
	CHECK(backtable == reusing.recorded.table);
	REQUIRE(back.size() == segments.size());
	for (std::size_t index = 0; index < reusing.recorded.table.statements.size(); ++index) {
		int mainline{0};
		CHECK(replayed_tokens(back, backtable, index, mainline) == whole.recorded.tokens[index]);
	}
}

TEST_CASE("an include changed, or a setting which decides the tokens of the includes, leaves nothing to take over") {
	test::scratch_folder const folder{"logic_reuse_changed"};
	write_reused_map(folder);
	folder.write("a.scn", "include part.scm end\nnode 3 0 c model 0 0 0 none 3 endmodel\n");
	world_logic_cache::load_settings settings;
	constexpr std::uint64_t engine{0x5678};
	auto const scenery{folder.path()};
	auto const cachefile{folder.path("a.logic.eu07")};
	auto reused{cache_for_reuse(folder, engine, settings)};
	auto &cache{reused.cache};
	// another build, another setting of the includes
	CHECK_FALSE(world_logic_cache::read_reusable(cachefile, scenery, engine + 1, settings, cache).empty());
	auto other{settings};
	other.load_traction = false;
	CHECK(world_logic_cache::read_reusable(cachefile, scenery, engine, other, cache) == "the settings changed");
	// the text put ahead of the scenario concerns the scenario file only
	other = settings;
	other.prepend = "time 12:00 endtime";
	CHECK(world_logic_cache::read_reusable(cachefile, scenery, engine, other, cache).empty());
	// the map changed: recorded whole again
	folder.write("part.scm", "node 1 0 m1 model 0 0 0 none 1 endmodel\n");
	auto const reason{world_logic_cache::read_reusable(cachefile, scenery, engine, settings, cache)};
	CHECK(reason.find("part.scm") != std::string::npos);
}

TEST_CASE("a run taken over which isn't the whole of its segment can't be split") {
	test::scratch_folder const folder{"logic_reuse_runs"};
	write_reused_map(folder);
	folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.scm end\n");
	world_logic_cache::load_settings const settings;
	auto reused{cache_for_reuse(folder, 1, settings)};
	auto &cache{reused.cache};
	folder.write("a.scn", "include part.scm end\nnode 2 0 b model 0 0 0 none 2 endmodel\n");
	auto reusing{record_reusing(folder, "a.scn", &cache)};
	REQUIRE(reusing.runs.size() == 1);
	auto runs{reusing.runs};
	--runs[0].count;
	std::vector<world_logic_cache::segment> split;
	CHECK_FALSE(world_logic_cache::split_reused(reusing.recorded.tape, reusing.recorded.files, reusing.recorded.includes, runs, cache.segments, cache.statements, reusing.recorded.table, split).empty());
	runs = reusing.runs;
	runs[0].first = reusing.recorded.table.statements.size();
	CHECK_FALSE(world_logic_cache::split_reused(reusing.recorded.tape, reusing.recorded.files, reusing.recorded.includes, runs, cache.segments, cache.statements, reusing.recorded.table, split).empty());
	CHECK(world_logic_cache::split_reused(reusing.recorded.tape, reusing.recorded.files, reusing.recorded.includes, reusing.runs, cache.segments, cache.statements, reusing.recorded.table, split).empty());
	REQUIRE(split.size() == 2);
	CHECK(split[0].shared == reused.segments[1].shared);
}

TEST_CASE("the repeated events of a recording which takes over includes keep their statements, and no shape of the cache is left out of it") {
	test::scratch_folder const folder{"logic_reuse_events"};
	write_reused_map(folder);
	folder.write("a.scn", "node 1 0 a model 0 0 0 none 1 endmodel\ninclude part.scm end\n");
	world_logic_cache::load_settings const settings;
	auto const scenery{folder.path()};
	auto const cachefile{folder.path("a.logic.eu07")};
	auto reused{cache_for_reuse(folder, 1, settings)};
	auto &cache{reused.cache};
	folder.write("a.scn", "node 2 0 b model 0 0 0 none 2 endmodel\nnode 4 0 d model 0 0 0 none 4 endmodel\ninclude part.scm end\nnode 3 0 c model 0 0 0 none 3 endmodel\n");
	auto whole{record_reusing(folder, "a.scn", nullptr)};
	auto reusing{record_reusing(folder, "a.scn", &cache)};
	REQUIRE(reusing.runs.size() == 1);
	CHECK(reusing.runs[0].first == 2);
	// the events the loader notes as repeated: in the include taken over, and in the scenario after it
	auto const last{reusing.recorded.table.statements.size() - 1};
	reusing.recorded.table.repeated_events = {{"ev_map", 1500}, {"ev_after", last}};
	auto const events{reusing.recorded.table.repeated_events};

	// a statement of the shapes of the cache ahead of another of the scenario would be left out, and the numbers of those after it
	// would change
	auto shapes{reusing.recorded.table};
	shapes.statements.front().cachedShapes = true;
	std::vector<world_logic_cache::segment> split;
	CHECK_FALSE(world_logic_cache::split_reused(reusing.recorded.tape, reusing.recorded.files, reusing.recorded.includes, reusing.runs, cache.segments, cache.statements, shapes, split).empty());

	auto const error{world_logic_cache::split_reused(reusing.recorded.tape, reusing.recorded.files, reusing.recorded.includes, reusing.runs, cache.segments, cache.statements, reusing.recorded.table, split)};
	INFO(error);
	REQUIRE(error.empty());
	CHECK(reusing.recorded.table.repeated_events == events);
	REQUIRE(world_logic_cache::write_split(cachefile, scenery, split, reused.first.recorded.files, 1, settings, reusing.recorded.table).empty());
	std::vector<world_logic_cache::segment> back;
	world_logic_cache::statement_table backtable;
	REQUIRE(readSplitTapes(cachefile, scenery, 1, settings, back, backtable).empty());
	CHECK(backtable.repeated_events == events);
	for (auto const &[name, statement] : backtable.repeated_events) {
		int mainline{0};
		CHECK(replayed_tokens(back, backtable, static_cast<std::size_t>(statement), mainline) == whole.recorded.tokens[static_cast<std::size_t>(statement)]);
	}
}

TEST_CASE("the place of the scenery on the planet is a part of the key of its caches, and only on the planet") {
	using namespace world_geometry;
	auto const planet{body::fictional_planet()};
	// on the plane the key changes nothing, so the caches of the plane stay current
	world_logic_cache::load_settings plane;
	auto keyed{plane};
	keyed.planetPlacement = PlacementKey(planet, {});
	CHECK(world_logic_cache::source_hash({}, {}, plane) == world_logic_cache::source_hash({}, {}, keyed));
	// on the planet a cache made before the place was a part of the key (latitude 0, longitude 0) isn't current, nor one of another
	// //$g line, nor of another body
	world_logic_cache::load_settings before;
	before.planet = true;
	auto centre{before};
	centre.planetPlacement = PlacementKey(planet, {});
	auto puwg{before};
	puwg.planetPlacement = PlacementKey(planet, {SceneryGrid::puwg1992, 488'000.0, 320'000.0});
	auto moved{before};
	moved.planetPlacement = PlacementKey(planet, {SceneryGrid::puwg1992, 464'000.0, 368'000.0});
	auto sphere{before};
	sphere.planetPlacement = PlacementKey(body::fictional_planet(6'371'000.0), {});
	std::set<std::uint64_t> const hashes{world_logic_cache::source_hash({}, {}, before), world_logic_cache::source_hash({}, {}, centre), world_logic_cache::source_hash({}, {}, puwg),
	                                     world_logic_cache::source_hash({}, {}, moved), world_logic_cache::source_hash({}, {}, sphere)};
	CHECK(hashes.size() == 5);
	// and the includes, whose segments are shared between the sceneries, are keyed by it too
	CHECK(world_logic_cache::settings_hash(puwg) != world_logic_cache::settings_hash(moved));
	CHECK(world_logic_cache::settings_hash(puwg) == world_logic_cache::settings_hash(puwg));
}
