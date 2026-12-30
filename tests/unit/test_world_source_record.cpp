#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/parser.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourceevents.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourcerecord.h"
#include "world_source_records.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <optional>
#include <regex>
#include <set>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// the records of the source packages (world/worldsourcerecord.h): a statement of a type of records kept as the fields of its form, made
// only where the game reads the statement made again of them as it reads the one written, and given back as that statement
// (docs/world-format-eu07.md, section 13, "Records")

namespace {

using world_source_events::EventType;
using world_source_events::MemoryCellType;

// the words of the statement as the game's parser gives them, the case kept
std::vector<std::string> words_of(std::string const &Statement) {
	cParser parser{Statement, cParser::buffer_TEXT, "", false};
	std::vector<std::string> result;
	for (auto word{parser.getToken<std::string>(false)}; false == word.empty(); word = parser.getToken<std::string>(false))
		result.push_back(word);
	return result;
}

using test::made;
using test::refused;

} // namespace

TEST_CASE("every form of an event becomes a record, which gives back a statement the game reads as the one written") {
	std::vector<std::string> const statements{
	    "event e_update updatevalues 0.5 Cell1 Text_A 1 2.25 endevent",
	    "event e_update2 updatevalues 0 cell1 * * 7 condition memcompare text * 3 endevent",
	    "event e_add addvalues 0 cell1 * 1 * endevent",
	    "event e_copy copyvalues 0 cell1 cell2 3 endevent",
	    "event e_copy2 copyvalues 0 cell1 endevent",
	    "event e_get getvalues 0 cell1 endevent",
	    "event e_put putvalues 0 track1 10 0 -20.5 SetVelocity 40 none endevent",
	    "event e_whois whois 0 cell1 1 endevent",
	    "event e_log logvalues 0 none endevent",
	    "event e_multiple multiple 0 none ev1 ev2 else ev3 condition trackoccupied endevent",
	    "event e_multiple2 multiple 2.5 none ev1 condition probability 0.25 endevent",
	    "event e_switch switch 0 sw1 1 endevent",
	    "event e_switch2 switch 0 sw1 0 0.5 0.125 endevent",
	    "event e_vel trackvel 0 tr1 40 endevent",
	    "event e_buckle trackbuckle 0 tr1 0.02 1 2 endevent",
	    "event e_disc disconnector 0 d1 open endevent",
	    "event e_sound sound 0 snd1 1 endevent",
	    "event e_sound2 sound 0 snd1 -1 2 endevent",
	    "event e_texture texture 0 model1 1 Skin_A.dds none endevent",
	    "event e_rotate animation 0 model1 rotate Sub1 0 90 0 10 endevent",
	    "event e_translate animation 0 model1 translate sub1 0 0.5 0 1 endevent",
	    "event e_digital animation 0 model1 digital sub1 1 2 3 0 endevent",
	    "event e_file animation 0 model1 Doors.vmd sub1 0 0 0 0 endevent",
	    "event e_lights lights 0 model1 1 0 -1 0.5 endevent",
	    "event e_voltage voltage 0 ps1 3000 endevent",
	    "event e_visible visible 0 model1 0 endevent",
	    "event e_friction friction 0 none 0.5 endevent",
	    "event e_message message 0 none Hello there endevent",
	    "event e_options updatevalues 0 cell1 a 1 2 randomdelay 5 departuredelay 10 endevent",
	    "event e_targets multiple 0 a|b,c ev1 endevent"};
	for (auto const &statement : statements)
		static_cast<void>(made(EventType(), statement));
}

TEST_CASE("a memory cell becomes a record, its track optional") {
	auto const record{made(MemoryCellType(), "node -1 0 Cell_1 memcell 10.5 0 -3 Text 1 2 Track_1 endmemcell")};
	CHECK(world_source_record::Statement(record) == "node -1 0 Cell_1 memcell 10.5 0 -3 Text 1 2 Track_1 endmemcell");
	static_cast<void>(made(MemoryCellType(), "node 1000 0 c2 memcell 0 0 0 * 0 0 none endmemcell"));
	auto const references{world_source_record::References(record)};
	CHECK(std::ranges::any_of(references, [](auto const &Reference) { return Reference.second == "Track_1"; }));
}

TEST_CASE("a record keeps the case, the quotes the game needs and the numbers by their values") {
	auto const record{made(EventType(), "event E1 updatevalues 0.50 Cell1 \"two words\" 1.250 -0 endevent")};
	auto const statement{world_source_record::Statement(record)};
	CHECK(statement == "event E1 updatevalues 0.5 Cell1 \"two words\" 1.25 -0 endevent");
	// a number the game reads otherwise as a whole number (1 as an int, 1000 as a double) isn't written in another form
	CHECK_FALSE(refused(EventType(), "event E1 updatevalues 0 Cell1 t 1e3 0 endevent").empty());
	CHECK(words_of(statement).front() == "event");
}

TEST_CASE("the comments inside a statement go ahead of its record, the words the game passes over are left out") {
	world_source_checks::Register();
	world_source_record::Record record;
	std::size_t moved{0};
	REQUIRE(world_source_record::Make(EventType(), "event e1 /* inside */ getvalues 0 cell1 // a note\n endevent", "// ahead\n", record, &moved).empty());
	CHECK(moved == 2);
	CHECK(record.lead == "// ahead\n/* inside */\n// a note\n");
	auto const dropped{made(EventType(), "event e2 copyvalues 0 cell1 cell2 3 4 5 endevent")};
	CHECK(world_source_record::Statement(dropped) == "// words of the statement which the game reads to no effect, left out of its record: 4 5\n"
	                                                 "event e2 copyvalues 0 cell1 cell2 3 endevent");
}

TEST_CASE("a statement the game wouldn't read the same from the fields stays text, with the reason") {
	CHECK_FALSE(refused(EventType(), "event e1 nosuchtype 0 none endevent").empty());
	CHECK_FALSE(refused(EventType(), "event e1 updatevalues 0 cell1 endevent").empty());
	CHECK_FALSE(refused(EventType(), "event e1 getvalues 0 cell1 include x.inc end endevent").empty());
	CHECK_FALSE(refused(EventType(), "event e1 lights 0 m 1 1 1 1 1 1 1 1 1 endevent").empty());
	CHECK_FALSE(refused(MemoryCellType(), "node 1 0 c memcell 0 0 0 t 1 endmemcell").empty());
	CHECK_FALSE(refused(EventType(), "event e1 animation 0 m spin s 0 0 0 0 endevent").empty());
	// a number the compact decimals can't hold
	CHECK(refused(EventType(), "event e1 updatevalues 0 c t 1e999 0 endevent").find("isn't finite") != std::string::npos);
	// read apart by the libraries of C++ (infinity or the largest double; denormals): refused alike on every system
	CHECK(refused(EventType(), "event e1 updatevalues 0 c t -1e999 0 endevent").find("isn't finite") != std::string::npos);
	CHECK(refused(EventType(), "event e1 updatevalues 0 c t +1e999 0 endevent").find("isn't finite") != std::string::npos);
	CHECK(refused(EventType(), "event e1 updatevalues 0 c t 1e-320 0 endevent").find("isn't finite") != std::string::npos);
	CHECK(refused(EventType(), "event e1 updatevalues 0 c t 1e-999 0 endevent").find("isn't finite") != std::string::npos);
	CHECK(world_source_record::ReadReal("1e308") == 1e308);
	CHECK(world_source_record::ReadReal("2.2250738585072014e-308") == 2.2250738585072014e-308);
}

TEST_CASE("the words cParser::parseNumber() takes for a double or a float are the same on every library") {
	struct Case {
		std::string_view word;
		std::optional<double> number;
	};
	for (auto const &[word, number] : std::vector<Case>{
	         {"0.5", 0.5},         {"0.50", 0.5},       {"-0.5", -0.5},           {".5", 0.5},         {"-.5", -0.5},           {"5.", 5.},
	         {"7", 7.},            {"-0", -0.},         {"1e5", 1e5},             {"1E-3", 1e-3},      {"-7.62939e-005", -7.62939e-005},
	         {"+1", std::nullopt}, {"+.5", std::nullopt}, {" 1", std::nullopt},  {"1 ", std::nullopt}, {"", std::nullopt},     {"-", std::nullopt},
	         {".", std::nullopt},  {"-.", std::nullopt}, {"e5", std::nullopt},   {"inf", std::nullopt}, {"-inf", std::nullopt}, {"nan", std::nullopt},
	         {"INF", std::nullopt}, {"0x10", std::nullopt}, {"1,5", std::nullopt}, {"1.5.2", std::nullopt}, {"1e", std::nullopt}, {"1e999", std::nullopt},
	         {"-1e999", std::nullopt}, {"undefined", std::nullopt}}) {
		INFO(word);
		double value{0.};
		CHECK(cParser::parseNumber(word, value) == number.has_value());
		CHECK(world_source_record::PlainNumber(word, value) == number.has_value());
		float single{0.f};
		CHECK(cParser::parseNumber(word, single) == number.has_value());
		if (false == number.has_value())
			continue;
		CHECK(cParser::parseNumber(word, value));
		CHECK(std::bit_cast<std::uint64_t>(value) == std::bit_cast<std::uint64_t>(*number));
		CHECK(cParser::parseNumber(word, single));
		CHECK(std::bit_cast<std::uint32_t>(single) == std::bit_cast<std::uint32_t>(static_cast<float>(*number)));
	}
	// two writings of a number read to the same, so that a record is made of either
	auto const record{made(EventType(), "event e1 updatevalues 0.50 c t 1 2 endevent")};
	CHECK(world_source_record::Statement(record) == "event e1 updatevalues 0.5 c t 1 2 endevent");
}

TEST_CASE("the fields of a record of a type or a layout this build doesn't know are refused") {
	world_source_record::Record record{made(EventType(), "event e1 getvalues 0 cell1 endevent")};
	{
		auto unknown{record};
		unknown.type = 0x5858'5858u;
		world_source_binary::FieldWriter fields;
		world_source_record::Write(fields, unknown);
		world_source_binary::FieldReader reader{fields.Bytes()};
		world_source_record::Record read;
		CHECK(world_source_record::Read(reader, read).find("which this build doesn't know") != std::string::npos);
	}
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, record);
	auto bytes{std::string{fields.Bytes()}};
	// the version of the layout of the type, after its tag
	bytes[4] = static_cast<char>(EventType().version + 1);
	world_source_binary::FieldReader reader{bytes};
	world_source_record::Record read;
	CHECK_FALSE(world_source_record::Read(reader, read).empty());
}

TEST_CASE("the members of a group its choice takes are those its statement has, and the needed ones make a statement the game reads") {
	using world_source_record::MemberUse;
	auto const conditionsOf{[](world_source_record::Record &record) -> std::pair<world_source_record::Field const &, world_source_record::Value &> {
		auto const fields{world_source_record::FormOf(record)->fields};
		auto const found{std::ranges::find(fields, "conditions", &world_source_record::Field::name)};
		REQUIRE(found != fields.end());
		return {*found, record.values[static_cast<std::size_t>(found - fields.begin())]};
	}};
	for (auto const *const condition : {"trackoccupied", "trackfree", "probability 0.5", "propability 0.5", "memcompare text 1 *", "memcompareex all == text * > 2"}) {
		CAPTURE(condition);
		auto record{made(EventType(), std::format("event e1 multiple 0 none e2 condition {} endevent", condition))};
		auto const &[field, value]{conditionsOf(record)};
		REQUIRE(value.groups.size() == 1);
		auto const &group{value.groups.front()};
		for (std::size_t member = 1; member < group.size(); ++member) {
			CAPTURE(member);
			auto const use{world_source_record::UseOf(field, group, member)};
			if (group[member].present)
				CHECK(use != MemberUse::unused);
			else
				CHECK(use != MemberUse::needed);
		}
	}
	// another test chosen: its needed members are told, before a statement can be made
	auto record{made(EventType(), "event e1 multiple 0 none e2 condition trackfree endevent")};
	auto const &[field, value]{conditionsOf(record)};
	auto &group{value.groups.front()};
	group[0] = world_source_record::WholeValue(2);
	CHECK(world_source_record::UseOf(field, group, 1) == MemberUse::needed);
	CHECK(world_source_record::UseOf(field, group, 3) == MemberUse::unused);
	group[1] = world_source_record::RealValue(0.25);
	CHECK(world_source_record::Check(record).empty());
	// any other group: as its fields say
	CHECK(world_source_record::UseOf(field, {}, 1) == MemberUse::optional);
}

TEST_CASE("the fault of a field is told of the field alone, as the check of its record tells it") {
	auto record{made(EventType(), "event e1 updatevalues 0 cell1 text 1 2 endevent")};
	auto const fields{world_source_record::FormOf(record)->fields};
	record.values[0].items.front() = std::string{};
	auto const fault{world_source_record::CheckField(fields[0], record.values[0])};
	CHECK_FALSE(fault.empty());
	CHECK(fault == world_source_record::Check(record));
	for (std::size_t index = 1; index < fields.size(); ++index)
		CHECK(world_source_record::CheckField(fields[index], record.values[index]).empty());
}

TEST_CASE("a record's slots of a prefab give their parameters back in its statement") {
	auto record{made(EventType(), "event e1 updatevalues 0 cell1 text 1 2 endevent")};
	record.values[0].items.front() = world_source_record::TextTemplate{{std::string{"ev_"}, world_source_record::Parameter{1}}};
	record.values[2].items.front() = world_source_record::Parameter{2};
	CHECK(world_source_record::Statement(record) == "event ev_(p1) updatevalues 0 (p2) text 1 2 endevent");
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, record);
	world_source_binary::FieldReader reader{fields.Bytes()};
	world_source_record::Record read;
	REQUIRE(world_source_record::Read(reader, read).empty());
	CHECK(read == record);
}

TEST_CASE("a run's events and memory cells become records only where the writes make them, the rest of its text kept as it is") {
	std::string const text{"// the logic\n"
	                       "node -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell\n"
	                       "event e1 updatevalues 0 c1 a 1 2 endevent\n"
	                       "/$n Odd\n"
	                       "event e2 bogus 0 none endevent\n"};
	world_source_checks::Register();
	static_cast<void>(world_source_record::TakeCensus());
	CHECK(world_source_record::Pieces(text).size() == 1);
	world_source_record::MakeRecords(true);
	auto const pieces{world_source_record::Pieces(text)};
	world_source_record::MakeRecords(false);
	CHECK(std::ranges::count_if(pieces, [](world_source_record::Piece const &Piece) { return Piece.record.has_value(); }) == 2);
	auto const census{world_source_record::TakeCensus()};
	CHECK(census.records.at("event") == 1);
	CHECK(census.records.at("memory cell") == 1);
	CHECK(census.kept.size() == 1);
	// words the loader passes over, which no type of records will take
	CHECK(census.untyped.at("a word no statement begins with") == 2);
	// the text the parser reads: the records' statements with their leads, in the same words
	CHECK(words_of(world_source_record::Text(pieces)) == words_of(text));
}

TEST_CASE("a region file of version 7 holds the same fields on any machine, reads back to the same words, and a newer one is refused") {
	test::scratch_folder const folder{"world_source_record_fields"};
	std::string const run{"// cells\nnode -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell\n//$o a mark\nevent e1 updatevalues 0.5 c1 a 1 2 endevent\nnode 900 0 A1 model 1 2 3 none 3 endmodel\n"};
	auto region{test::written_region(folder, run)};
	CHECK(region.version == world_source_binary::record_version);
	// integers little-endian, floats by their bits, whatever the compiler and the system
	CHECK(world_source_prefab::Hash(region.fields) == 0xCED8'39B7'545B'6433ull);
	std::string text;
	REQUIRE(world_source::read(folder.path("package"), text).empty());
	CHECK(words_of(text) == words_of(run));
	CHECK(text.find("//$o a mark\n") != std::string::npos);

	// a build of version 6 refuses it as a newer version than it reads, as this one refuses the next
	auto newer{region.packed};
	newer[8] = static_cast<char>(world_source_binary::version + 1);
	CHECK(world_source_binary::Unpack(newer, world_source_binary::region_type, region.fields).find(std::format("newer than this build reads ({})", world_source_binary::version)) != std::string::npos);
}

TEST_CASE("a package asked for in the newest version is of it whole, the regions an older version left too, and reads to the same words") {
	constexpr std::uint64_t otherRegion{0x0123456789abcdefULL};
	std::string const logic{"// cells\nnode -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell\narea 1 endarea\n"};
	std::string const other{"event e1 updatevalues 0.5 c1 a 1 2 endevent // the last\n"};
	std::set<std::pair<bool, std::uint64_t>> const logicOnly{{false, 0}};
	world_source_checks::Register();
	for (auto const binary : {true, false}) {
		CAPTURE(binary);
		test::scratch_folder const folder{"world_source_record_newest"};
		auto const path{folder.path("package")};
		world_source::package package;
		package.file = "map/a.scm";
		package.stands_for = "include map/a.scm end";
		package.runs.emplace_back(0, logic, false, "map/a.scm");
		package.runs.emplace_back(otherRegion, other, false, "map/a.scm");
		package.binary = binary;
		REQUIRE(world_source::write(path, package).empty());
		// one region asked for: the other isn't there in the newest version, and is written with it
		package.binary = true;
		package.newest = true;
		world_source::write_counts counts;
		REQUIRE(world_source::write(path, package, &counts, &logicOnly).empty());
		CHECK(counts.kept == 0);
		using namespace world_source_binary;
		std::vector<std::pair<std::string, std::uint32_t>> const written{
		    {"package.eu07", package_type}, {world_source::region_file_name(0, true), region_type}, {world_source::region_file_name(otherRegion, true), region_type}};
		for (auto const &[name, type] : written) {
			CAPTURE(name);
			std::string bytes;
			REQUIRE(world_source::ReadBytes(folder.path("package/" + name), bytes));
			CHECK(static_cast<std::uint32_t>(bytes[8]) == NewestVersion(type));
		}
		CHECK_FALSE(std::filesystem::exists(folder.path("package/" + world_source::region_file_name(otherRegion, false))));
		world_source::package read;
		REQUIRE(world_source::ReadPackage(path, read).empty());
		REQUIRE(read.runs.size() == 2);
		CHECK(words_of(read.runs[0].text) == words_of(logic));
		CHECK(words_of(read.runs[1].text) == words_of(other));
		CHECK(read.runs[0].text.starts_with("// cells\n"));
		CHECK(read.runs[1].text.ends_with("// the last\n"));
		// all of it there in the newest version: the other region is left as it is, though the package holds another text of it
		package.runs[1].text = "event e2 updatevalues 0.5 c1 a 1 2 endevent\n";
		REQUIRE(world_source::write(path, package, &counts, &logicOnly).empty());
		world_source::package again;
		REQUIRE(world_source::ReadPackage(path, again).empty());
		CHECK(words_of(again.runs[1].text) == words_of(other));
	}
	static_cast<void>(world_source_record::TakeCensus());
}

TEST_CASE("the pieces given of a run are written as they are") {
	test::scratch_folder const folder{"world_source_record_pieces"};
	world_source_checks::Register();
	world_source::package package;
	package.file = "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, std::string{}, false, "map/a.scm");
	package.binary = true;
	package.newest = true;
	auto &run{package.runs.front()};
	run.pieces = world_source_record::RecordPieces("node -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell\n");
	REQUIRE(run.pieces.front().record.has_value());
	// a statement left as a piece of text stays one: nothing is made of the text of the run
	run.pieces.emplace_back().text = "event e1 updatevalues 0.5 c1 a 1 2 endevent\n";
	run.text = world_source_record::Text(run.pieces);
	static_cast<void>(world_source_record::TakeCensus());
	REQUIRE(world_source::write(folder.path("package"), package).empty());
	CHECK(world_source_record::TakeCensus().records.empty());
	world_source::package read;
	REQUIRE(world_source::ReadPackage(folder.path("package"), read).empty());
	CHECK(words_of(read.runs.front().text) == words_of(run.text));
}

TEST_CASE("a package without statements of the types of records is written as before though the writes make records") {
	test::scratch_folder const folder{"world_source_record_none"};
	world_source::package package;
	package.file = "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, "/$n Odd\n", false, "map/a.scm");
	package.binary = true;
	world_source_checks::Register();
	world_source_record::MakeRecords(true);
	REQUIRE(world_source::write(folder.path("with"), package).empty());
	world_source_record::MakeRecords(false);
	REQUIRE(world_source::write(folder.path("without"), package).empty());
	static_cast<void>(world_source_record::TakeCensus());
	std::string with;
	std::string without;
	REQUIRE(world_source::ReadBytes(folder.path("with/logic/package.eu07"), with));
	REQUIRE(world_source::ReadBytes(folder.path("without/logic/package.eu07"), without));
	CHECK(with == without);
	// the package file holds the text it stands for as the record of its include directive (world/worldsourcescenario.h), and gives
	// back the same text
	REQUIRE(world_source::ReadBytes(folder.path("with/package.eu07"), with));
	REQUIRE(world_source::ReadBytes(folder.path("without/package.eu07"), without));
	world_source::PackageFile withFile;
	world_source::PackageFile withoutFile;
	REQUIRE(world_source::ReadPackageFile(with, withFile).empty());
	REQUIRE(world_source::ReadPackageFile(without, withoutFile).empty());
	CHECK(withFile.header.stands_for == withoutFile.header.stands_for);
	CHECK(withFile.version == static_cast<int>(world_source_binary::record_version));
	CHECK(withoutFile.version == static_cast<int>(world_source_binary::first_version));
}

TEST_CASE("a comment glued to the end word of an event or a memory cell stays after its record, with its line end") {
	std::string const text{"event e1 updatevalues 0 c1 a 1 2 endevent//glued\n"
	                       "node -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell/* glued */\n"
	                       "rotate 0 90 0\n"};
	world_source_checks::Register();
	world_source_record::MakeRecords(true);
	auto const pieces{world_source_record::Pieces(text)};
	world_source_record::MakeRecords(false);
	static_cast<void>(world_source_record::TakeCensus());
	CHECK(std::ranges::count_if(pieces, [](world_source_record::Piece const &Piece) { return Piece.record.has_value(); }) == 3); // the rotate a placement
	auto const again{world_source_record::Text(pieces)};
	CHECK(again.find("endevent//glued\n") != std::string::npos);
	CHECK(again.find("endmemcell/* glued */\n") != std::string::npos);
	CHECK(words_of(again) == words_of(text));
}

TEST_CASE("a census put back keeps its notes, and the words left out and replaced") {
	std::string const text{"event mac_wyjazdA_tor3_wruchu multiple 0.0 none mac_wyjazdA_tor3 condition porpbaility 0.9 randomdelay 15 endevent\n"};
	world_source_checks::Register();
	static_cast<void>(world_source_record::TakeCensus());
	world_source_record::MakeRecords(true);
	static_cast<void>(world_source_record::Pieces(text, "scenery/calkowo_v2/v2_eventy.scm"));
	world_source_record::MakeRecords(false);
	auto const taken{world_source_record::TakeCensus()};
	REQUIRE(taken.notes.size() == 2);
	// counted apart and put back, as the compile does around the stored scenario and the templates
	world_source_record::AddToCensus(taken);
	auto const back{world_source_record::TakeCensus()};
	CHECK(back.notes == taken.notes);
	CHECK(back.dropped == 2);
	CHECK(back.replaced == taken.replaced);
}

TEST_CASE("the census names each word a record leaves out, and each statement kept as text, with its statement and its file") {
	// calkowo_v2, v2_eventy.scm: the game logs the two words it passes over in the condition, which a binary scenery no longer holds
	std::string const text{"event mac_wyjazdA_tor3_wruchu multiple 0.0 none mac_wyjazdA_tor3 condition porpbaility 0.9 randomdelay 15 endevent\n"
	                       "event e1 lights 0 m 1 1 1 1 1 1 1 1 1 endevent\n"};
	world_source_checks::Register();
	static_cast<void>(world_source_record::TakeCensus());
	world_source_record::MakeRecords(true);
	auto const pieces{world_source_record::Pieces(text, "scenery/calkowo_v2/v2_eventy.scm")};
	world_source_record::MakeRecords(false);
	auto const census{world_source_record::TakeCensus()};
	CHECK(std::ranges::count_if(pieces, [](world_source_record::Piece const &Piece) { return Piece.record.has_value(); }) == 1);
	REQUIRE(census.notes.size() == 3);
	CHECK(census.notes[0] == R"(event "mac_wyjazdA_tor3_wruchu" in "scenery/calkowo_v2/v2_eventy.scm" has the word "porpbaility", which the game reads to no effect; its record leaves it out, writing it in a comment ahead)");
	CHECK(census.notes[1] == R"(event "mac_wyjazdA_tor3_wruchu" in "scenery/calkowo_v2/v2_eventy.scm" has the word "0.9", which the game reads to no effect; its record leaves it out, writing it in a comment ahead)");
	CHECK(census.notes[2].starts_with(R"(event "e1" in "scenery/calkowo_v2/v2_eventy.scm" stays text, )"));
	CHECK(census.dropped == 2);
	// the author still sees the words, in a comment ahead of the statement
	auto const record{std::ranges::find_if(pieces, [](world_source_record::Piece const &Piece) { return Piece.record.has_value(); })};
	REQUIRE(record != pieces.end());
	CHECK(record->record->lead == "// words of the statement which the game reads to no effect, left out of its record: porpbaility 0.9\n");
}

TEST_CASE("an else of multiple after its last event, which makes the event run when its conditions fail, is kept in its record") {
	// linia_107_poludnie: else with no event after it, before the condition
	auto const trailing{made(EventType(), "event ust_t2073_1 multiple 0 Ustrzyki_Dolne_1 Os741_Ud_wjazd_1 else condition memcompare Os7923 * * endevent")};
	CHECK(world_source_record::Statement(trailing) == "event ust_t2073_1 multiple 0 Ustrzyki_Dolne_1 Os741_Ud_wjazd_1 else condition memcompare Os7923 * * endevent");
	auto const back{made(EventType(), "event e1 multiple 0 none a else b else endevent")};
	CHECK(world_source_record::Statement(back) == "event e1 multiple 0 none a else b else endevent");
	// two which cancel each other, and three which make one: the game reads them as the record writes them
	auto const twice{made(EventType(), "event e1 multiple 0 none a else else b endevent")};
	CHECK(world_source_record::Statement(twice) == "// words of the statement which the game reads to no effect, left out of its record: else else\n"
	                                               "event e1 multiple 0 none a b endevent");
	auto const thrice{made(EventType(), "event e1 multiple 0 none a else else else b condition trackfree endevent")};
	CHECK(world_source_record::Statement(thrice) == "// words of the statement which the game reads to no effect, left out of its record: else else\n"
	                                                "event e1 multiple 0 none a else b condition trackfree endevent");
	auto const alone{made(EventType(), "event e1 multiple 0 none else endevent")};
	CHECK(world_source_record::Statement(alone) == "event e1 multiple 0 none else endevent");
}

TEST_CASE("a comment glued to a word inside a statement goes ahead of its record") {
	auto const plain{made(EventType(), "event e1 updatevalues 0 c1 a 40// speed limit\n 2 endevent")};
	CHECK(world_source_record::Statement(plain) == "// speed limit\nevent e1 updatevalues 0 c1 a 40 2 endevent");
	auto const quoted{made(EventType(), "event e1 updatevalues 0 c1 \"a b\"// note\n 40 2 endevent")};
	CHECK(world_source_record::Statement(quoted) == "// note\nevent e1 updatevalues 0 c1 \"a b\" 40 2 endevent");
	auto const block{made(EventType(), "event e1 updatevalues 0 c1 a/* block */ 40 2 endevent")};
	CHECK(world_source_record::Statement(block) == "/* block */\nevent e1 updatevalues 0 c1 a 40 2 endevent");
}

namespace {

// the reason why the record, written as it is, is refused as it is read back
std::string readBack(world_source_record::Record const &Record) {
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, Record);
	world_source_binary::FieldReader reader{fields.Bytes()};
	world_source_record::Record read;
	return world_source_record::Read(reader, read);
}

// the index of the field of the record's form
std::size_t fieldIndex(world_source_record::Record const &Record, std::string_view const Name) {
	auto const *form{world_source_record::FormOf(Record)};
	REQUIRE(form != nullptr);
	auto const found{std::ranges::find_if(form->fields, [Name](world_source_record::Field const &Field) { return Field.name == Name; })};
	REQUIRE(found != form->fields.end());
	return static_cast<std::size_t>(found - form->fields.begin());
}

} // namespace

TEST_CASE("a record read whose fields a writer of this build doesn't make is refused with the reason") {
	using world_source_record::Parameter;
	auto const conditions{[](world_source_record::Record const &Record) { return fieldIndex(Record, "conditions"); }};
	// a choice none of its words
	auto choice{made(EventType(), "event e1 multiple 0 none a condition trackfree endevent")};
	choice.values[conditions(choice)].groups[0][0].items[0] = std::int64_t{99};
	CHECK(readBack(choice).find("none of its choices") != std::string::npos);
	// probability without its chance
	auto chance{made(EventType(), "event e1 multiple 0 none a condition probability 0.25 endevent")};
	chance.values[conditions(chance)].groups[0][1] = world_source_record::AbsentValue();
	CHECK(readBack(chance).find("without its chance") != std::string::npos);
	// memcompareex with a value and no operator
	auto compared{made(EventType(), "event e1 multiple 0 none a condition memcompareex all == t * * endevent")};
	compared.values[conditions(compared)].groups[0][4] = world_source_record::AbsentValue();
	CHECK(readBack(compared).find("an operator apart") != std::string::npos);
	// a flag holding a parameter
	auto flag{made(EventType(), "event e_visible visible 0 model1 0 endevent")};
	flag.values[fieldIndex(flag, "visible")].items[0] = Parameter{1};
	CHECK(readBack(flag).find("can't hold a parameter") != std::string::npos);
	// a real number whose exponent is out of the range of the doubles: 9e307 written, 9e319 read
	auto number{made(EventType(), "event e1 trackvel 0 t1 40 endevent")};
	number.values[fieldIndex(number, "delay")].items[0] = 9e307;
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, number);
	auto bytes{fields.Bytes()};
	auto const at{bytes.find(std::string{"\x12\xE6\x04"})};
	REQUIRE(at != std::string::npos);
	bytes[at + 1] = '\xFE';
	world_source_binary::FieldReader reader{bytes};
	world_source_record::Record read;
	CHECK(world_source_record::Read(reader, read).find("isn't finite") != std::string::npos);
}

TEST_CASE("a value of a memory cell written * becomes a record, as the game reads it into a double as 0") {
	// calkowo/events_lotos.ctr
	auto const cell{made(MemoryCellType(), "node -1 0 mac_br285_stat memcell 1.0 1.0 1.0 a 0 * none endmemcell")};
	CHECK(world_source_record::Statement(cell) == "node -1 0 mac_br285_stat memcell 1 1 1 a 0 0 none endmemcell");
}

TEST_CASE("an event whose delay is written none becomes a record, as the game reads it into a double as 0") {
	// linia053/scenariusz_os/l053_poludnie_events.ctr
	auto const event{made(EventType(), "event cos_tks202376_6zwr multiple none andebtow03bc debtow_zwr1+ endevent")};
	CHECK(world_source_record::Statement(event) == "event cos_tks202376_6zwr multiple 0 andebtow03bc debtow_zwr1+ endevent");
}

TEST_CASE("an event whose word holds quotes inside it becomes a record which writes the word as it is") {
	// baltyk/mod/events_sdm.ctr: the parser keeps the quoted parts in their case, where the event lowers the rest
	auto const event{made(EventType(), R"(event bal_lcd_45141 texture 0 monitor1a|monitor3a 1 make:scripts/tablica_pti?peron=3&tor=1&do="Wejherowo"&godzina="9:12"&numer="45151" none endevent)")};
	CHECK(world_source_record::Statement(event)
	      == R"(event bal_lcd_45141 texture 0 monitor1a|monitor3a 1 make:scripts/tablica_pti?peron=3&tor=1&do="Wejherowo"&godzina="9:12"&numer="45151" none endevent)");
	// quotes not in pairs, or a glued comment where the word's own text can't be told: text
	CHECK_FALSE(refused(EventType(), R"(event e1 texture 0 m 1 a"b none endevent)").empty());
	CHECK_FALSE(refused(EventType(), "event e1 texture 0 m 1 a\"b\"c//x\n none endevent").empty());
}

TEST_CASE("a sound event whose mode is written as a name becomes a record, as the game reads it into an int as 0") {
	// calkowo/events_turkol.ctr
	auto const event{made(EventType(), "event ctk_g23 sound 1 1 ctk_g23 1 endevent")};
	// a name where a number goes is a mistake of the data: noted ahead of the record
	CHECK(world_source_record::Statement(event) == "// words of the statement which the game reads as others, written in its record as it reads them: ctk_g23 (read as 0)\nevent ctk_g23 sound 1 1 0 1 endevent");
}

TEST_CASE("a list of events written with commas becomes a record which writes it with |, and isn't noted as a word read as another") {
	// drawinowo/drawinowo.ctr
	auto const event{made(EventType(), "event Drw_It2]Gra1 updatevalues 0 Drw_Ig32,Drw_Ig31 It2-Gra1 1 1 condition memcompare * * 0 endevent")};
	CHECK(world_source_record::Statement(event).starts_with("event "));
}

TEST_CASE("a cond of the old builds is a record up to its endcond, and the scan goes on after it") {
	std::string const text{"cond !renamedevents endcond //a comment\ninclude a.ctr end\ncond 1 endcond\nevent e1 multiple 0 none a endevent\n"};
	world_source_checks::Register();
	static_cast<void>(world_source_record::TakeCensus());
	world_source_record::MakeRecords(true);
	auto const pieces{world_source_record::Pieces(text)};
	world_source_record::MakeRecords(false);
	auto const census{world_source_record::TakeCensus()};
	// the two conds, the include and the event
	CHECK(std::ranges::count_if(pieces, [](world_source_record::Piece const &Piece) { return Piece.record.has_value(); }) == 4);
	CHECK_FALSE(census.untyped.contains("cond"));
	CHECK(world_source_record::Text(pieces) == text);
}

TEST_CASE("a word with quotes inside it and a comment outside them is no word a record holds") {
	CHECK(world_source_record::QuotedInside(R"(do="a//b"&x)"));
	CHECK_FALSE(world_source_record::QuotedInside(R"(do="a"//x)"));
	CHECK_FALSE(world_source_record::QuotedInside(R"(do="a"/*x*/)"));
	CHECK_FALSE(world_source_record::QuotedInside(R"(a//"b")"));
	// a record of another tool holding one is refused as it is read, so its statement never gets a comment in its middle
	auto event{made(EventType(), R"(event e1 texture 0 m 1 make:x?do="a"&y none endevent)")};
	auto &text{event.values[fieldIndex(event, "skin")].items[0]};
	REQUIRE(std::holds_alternative<std::string>(text));
	text = std::string{R"(make:x?do="a"//y)"};
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, event);
	world_source_binary::FieldReader reader{fields.Bytes()};
	world_source_record::Record read;
	CHECK(world_source_record::Read(reader, read).find("can't hold a quote") != std::string::npos);
}

TEST_CASE("every word the loader begins a statement with is one the scan knows, as the table of the loader has them") {
	// the table of state_serializer::deserialize_statement() and the words it reads apart, read from its source, as the simulation
	// can't be built for a test
	auto const source{std::filesystem::path{EU07_UNIT_TESTS_DATA} / ".." / ".." / ".." / "simulation" / "simulationstateserializer.cpp"};
	std::ifstream stream{source, std::ios::binary};
	REQUIRE(stream.good());
	std::string const text{std::istreambuf_iterator<char>{stream}, std::istreambuf_iterator<char>{}};
	std::set<std::string, std::less<>> words;
	std::regex const key{R"re(\{\s*"([a-z_]+)",\s*&state_serializer::deserialize_)re"};
	for (std::sregex_iterator found{text.begin(), text.end(), key}, end; found != end; ++found)
		words.insert((*found)[1].str());
	REQUIRE(words.size() > 25);
	auto const begin{text.find("state_serializer::deserialize_statement(")};
	REQUIRE(begin != std::string::npos);
	auto const body{text.substr(begin, text.find("\n}", begin) - begin)};
	std::regex const apart{R"re(Token == "([a-z_]+)")re"};
	for (std::sregex_iterator found{body.begin(), body.end(), apart}, end; found != end; ++found)
		words.insert((*found)[1].str());
	CHECK(words.contains("heightmap_terrain"));
	CHECK(words.contains("catenary"));
	for (auto const &word : words) {
		INFO(word);
		CHECK(world_source_record::LoaderReads(word));
	}
	// the parser reads the include itself, and the scan a cond of the old builds
	CHECK(world_source_record::LoaderReads("include"));
	CHECK(world_source_record::LoaderReads("cond"));
	CHECK_FALSE(world_source_record::LoaderReads("endevent"));
}

namespace {

// whether the fields (of a group too) came in with a layout of the type no later than its own, those added later optional
bool layoutsHold(std::span<world_source_record::Field const> const fields, std::uint32_t const version) {
	return std::ranges::all_of(fields, [version](world_source_record::Field const &field) {
		return field.since >= 1 && field.since <= version && (field.since == 1 || field.optional) && layoutsHold(field.Group(), version);
	});
}

} // namespace

TEST_CASE("a record of an older layout of its type is read without the fields added later") {
	using namespace world_source_record;
	// a type of two layouts: the second added a count, and a mark to the members of its group
	static constexpr std::array members{MakeField("word", FieldKind::text, "a word"), Since(MakeField("mark", FieldKind::flag, "a mark"), 2)};
	static constexpr std::array fields{MakeField("name", FieldKind::text, "a name"), Since(MakeField("count", FieldKind::integer, "a count"), 2),
		                                   Listed(Grouping("pairs", members, "pairs"))};
	world_source_binary::FieldWriter older;
	older.U8(0);
	older.Text("a");
	older.U32(1);
	older.U8(0);
	older.Text("b");
	auto const &olderBytes{older.Bytes()};
	world_source_binary::FieldWriter newer;
	newer.U8(0);
	newer.Text("a");
	newer.U8(1);
	newer.U8(0);
	newer.U64(5);
	newer.U32(1);
	newer.U8(0);
	newer.Text("b");
	newer.U8(1);
	newer.U8(0);
	newer.U8(1);
	auto const &newerBytes{newer.Bytes()};

	std::vector<Value> values;
	REQUIRE(ReadValues(olderBytes, fields, 1, values));
	REQUIRE(values.size() == 3);
	CHECK(std::get<std::string>(values[0].items.at(0)) == "a");
	CHECK_FALSE(values[1].present);
	REQUIRE(values[2].groups.size() == 1);
	CHECK(std::get<std::string>(values[2].groups[0][0].items.at(0)) == "b");
	CHECK_FALSE(values[2].groups[0][1].present);

	REQUIRE(ReadValues(newerBytes, fields, 2, values));
	REQUIRE(values[1].present);
	CHECK(std::get<std::int64_t>(values[1].items.at(0)) == 5);
	REQUIRE(values[2].groups[0][1].present);
	CHECK(std::get<std::int64_t>(values[2].groups[0][1].items.at(0)) == 1);

	// the bytes of one layout aren't read as the other
	CHECK_FALSE(ReadValues(olderBytes, fields, 2, values));
	CHECK_FALSE(ReadValues(newerBytes, fields, 1, values));
}

TEST_CASE("the fields of every type came in with a layout no later than its own, those added later optional") {
	for (auto const *type : world_source_record::Types()) {
		INFO(type->name);
		for (auto const &form : type->forms)
			CHECK(layoutsHold(form.fields, type->version));
	}
}

TEST_CASE("every kind of a node the loader reads has its end word known to the scan, and a type of records") {
	// the kinds state_serializer::deserialize_node() reads, from the table of its readers in the source, and the kinds
	// of the points of the roads (roadpoint_node::is_keyword())
	auto const root{std::filesystem::path{EU07_UNIT_TESTS_DATA} / ".." / ".." / ".."};
	auto const read{[](std::filesystem::path const &file) {
		std::ifstream stream{file, std::ios::binary};
		REQUIRE(stream.good());
		return std::string{std::istreambuf_iterator<char>{stream}, std::istreambuf_iterator<char>{}};
	}};
	auto const text{read(root / "simulation" / "simulationstateserializer.cpp")};
	auto const begin{text.find("state_serializer::deserialize_node( cParser")};
	REQUIRE(begin != std::string::npos);
	auto const body{text.substr(begin, text.find("\n}", begin) - begin)};
	std::set<std::string, std::less<>> kinds;
	std::regex const kind{R"re(\{ "([a-z_]+)", &state_serializer::read_)re"};
	for (std::sregex_iterator found{body.begin(), body.end(), kind}, end; found != end; ++found)
		kinds.insert((*found)[1].str());
	auto const points{read(root / "world" / "RoadPoint.cpp")};
	auto const keyword{points.find("roadpoint_node::is_keyword(")};
	REQUIRE(keyword != std::string::npos);
	auto const test{points.substr(keyword, points.find('}', keyword) - keyword)};
	std::regex const point{R"re(Type == "([a-z_]+)")re"};
	for (std::sregex_iterator found{test.begin(), test.end(), point}, end; found != end; ++found)
		kinds.insert((*found)[1].str());
	REQUIRE(kinds.size() > 25);
	CHECK(kinds.contains("sweep"));
	CHECK(kinds.contains("crosswalk"));
	auto const typed{[](std::string_view const node) {
		return std::ranges::any_of(world_source_record::Types(), [node](world_source_record::Type const *type) {
			std::istringstream words{std::string{type->node}};
			for (std::string word; words >> word;) {
				if (word == node)
					return true;
			}
			return false;
		});
	}};
	for (auto const &node : kinds) {
		INFO(node);
		CHECK_FALSE(world_source_prefab::NodeEnd(node).empty());
		CHECK(typed(node));
	}
}
