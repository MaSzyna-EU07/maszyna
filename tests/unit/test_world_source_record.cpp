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

#include <algorithm>
#include <cstdint>
#include <format>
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

// the record of the statement, which has to be made; its statement read back gives the same record, and so do its fields
world_source_record::Record made(world_source_record::Type const &Type, std::string const &Statement) {
	world_source_checks::Register();
	world_source_record::Record record;
	auto const failure{world_source_record::Make(Type, Statement, "", record)};
	INFO(Statement);
	INFO(failure);
	REQUIRE(failure.empty());
	auto const checked{world_source_record::Check(record)};
	INFO(checked);
	CHECK(checked.empty());
	auto const again{world_source_record::Statement(record)};
	INFO(again);
	world_source_record::Record remade;
	REQUIRE(world_source_record::Make(Type, again, "", remade).empty());
	CHECK(remade == record);
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, record);
	world_source_binary::FieldReader reader{fields.Bytes()};
	world_source_record::Record read;
	REQUIRE(world_source_record::Read(reader, read).empty());
	CHECK(reader.Done());
	CHECK(read == record);
	return record;
}

std::string refused(world_source_record::Type const &Type, std::string const &Statement) {
	world_source_checks::Register();
	world_source_record::Record record;
	return world_source_record::Make(Type, Statement, "", record);
}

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
	CHECK(world_source_record::Statement(dropped) == "event e2 copyvalues 0 cell1 cell2 3 endevent");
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
	                       "node 900 0 m model 1 2 3 none 3 endmodel\n"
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
	CHECK(census.untyped.at("node model") == 1);
	// the text the parser reads: the records' statements with their leads, in the same words
	CHECK(words_of(world_source_record::Text(pieces)) == words_of(text));
}

TEST_CASE("a region file of version 7 holds the same fields on any machine, reads back to the same words, and a newer one is refused") {
	test::scratch_folder const folder{"world_source_record_fields"};
	world_source::package package;
	package.file = "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, "// cells\nnode -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell\n//$o a mark\nevent e1 updatevalues 0.5 c1 a 1 2 endevent\nnode 900 0 A1 model 1 2 3 none 3 endmodel\n", false, "map/a.scm");
	package.binary = true;
	world_source_checks::Register();
	world_source_record::MakeRecords(true);
	auto const written{world_source::write(folder.path("package"), package)};
	world_source_record::MakeRecords(false);
	static_cast<void>(world_source_record::TakeCensus());
	REQUIRE(written.empty());
	std::string packed;
	REQUIRE(world_source::ReadBytes(folder.path("package/logic/package.eu07"), packed));
	std::string fields;
	std::uint32_t version{0};
	REQUIRE(world_source_binary::Unpack(packed, world_source_binary::region_type, fields, &version).empty());
	CHECK(version == world_source_binary::record_version);
	// integers little-endian, floats by their bits, whatever the compiler and the system
	CHECK(world_source_prefab::Hash(fields) == 0xCED8'39B7'545B'6433ull);
	std::string text;
	REQUIRE(world_source::read(folder.path("package"), text).empty());
	CHECK(words_of(text) == words_of(package.runs.front().text));
	CHECK(text.find("//$o a mark\n") != std::string::npos);

	// a build of version 6 refuses it as a newer version than it reads, as this one refuses the next
	auto newer{packed};
	newer[8] = static_cast<char>(world_source_binary::version + 1);
	CHECK(world_source_binary::Unpack(newer, world_source_binary::region_type, fields).find("newer than this build reads (7)") != std::string::npos);
}

TEST_CASE("a package without events and memory cells is written as before though the writes make records") {
	test::scratch_folder const folder{"world_source_record_none"};
	world_source::package package;
	package.file = "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, "node 900 0 A1 model 1 2 3 none 3 endmodel\n", false, "map/a.scm");
	package.binary = true;
	world_source_checks::Register();
	world_source_record::MakeRecords(true);
	REQUIRE(world_source::write(folder.path("with"), package).empty());
	world_source_record::MakeRecords(false);
	REQUIRE(world_source::write(folder.path("without"), package).empty());
	static_cast<void>(world_source_record::TakeCensus());
	for (auto const *name : {"package.eu07", "logic/package.eu07"}) {
		std::string with;
		std::string without;
		REQUIRE(world_source::ReadBytes(folder.path(std::string{"with/"} + name), with));
		REQUIRE(world_source::ReadBytes(folder.path(std::string{"without/"} + name), without));
		CHECK(with == without);
	}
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
	CHECK(std::ranges::count_if(pieces, [](world_source_record::Piece const &Piece) { return Piece.record.has_value(); }) == 2);
	auto const again{world_source_record::Text(pieces)};
	CHECK(again.find("endevent//glued\n") != std::string::npos);
	CHECK(again.find("endmemcell/* glued */\n") != std::string::npos);
	CHECK(words_of(again) == words_of(text));
}
