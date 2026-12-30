#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/parser.h"
#include "world/scenarioindex.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenario.h"

#include <algorithm>
#include <cstdint>
#include <format>
#include <fstream>
#include <iterator>
#include <optional>
#include <ranges>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

// the records of the statements of a scenario (world/worldsourcescenario.h): config, atmo, time, sky, FirstInit, lua, camera, the
// sections of old, the trainsets with their vehicles, a vehicle alone and the include directives, made only where the game reads the
// statement made again of them as the one written; the stored scenario, the text a package stands for and the index of a scenario of
// the binary form (docs/world-format-eu07.md, section 13, "Records")

namespace {

using namespace world_source_scenario;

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

std::string bytes_of(std::string const &Path) {
	std::ifstream file{Path, std::ios_base::binary};
	return {std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
}

// a scenario with a statement of each type, a trainset laid out over its lines with the marks among them, and the include of a map
constexpr std::string_view scenario{"//$n The test\r\n"
                                    "config movelight 200 scenario.weather.temperature -5 hiddenevents 1 endconfig\r\n"
                                    "atmo 0 0 0 500 3000\r\n"
                                    "  0.5 0.5 0.5 1 endatmo\r\n"
                                    "time 08:05 0:00 0:00 endtime\r\n"
                                    "sky cumulus endsky\r\n"
                                    "camera 1 2 3 0 90 0 1 endcamera\r\n"
                                    "include map/a.scm end\r\n"
                                    "include tpl/pole.inc pole_1 10 \"two words\" end\r\n"
                                    "lua scripts/Main.lua\r\n"
                                    "FirstInit\r\n"
                                    "trainset Ex1 Tor_1 25 0 \r\n"
                                    "//$o A train of the test, \"quoted\"\r\n"
                                    "  node -1 0 EU07-1 dynamic pkp\\eu07 eu07a eu07 0 headdriver 3.a=1 0 enddynamic\r\n"
                                    "//node -1 0 Old dynamic pkp\\x x x 0 nobody 3 0 enddynamic\r\n"
                                    "  node -1 0 W1 dynamic pkp\\w w w -1 nobody -3 40 coal enddynamic\r\n"
                                    "endtrainset\r\n"
                                    "node -1 0 Alone dynamic pkp\\w w w Tor_2 5 nobody 0 0 enddynamic\r\n"};

} // namespace

TEST_CASE("each statement of a scenario becomes a record, which gives back a statement the game reads as the one written") {
	static_cast<void>(made(ConfigType(), "config movelight 200 scenario.weather.temperature -5 hiddenevents 1 endconfig"));
	static_cast<void>(made(AtmoType(), "atmo 0 0 0 500 3000 0.5 0.5 0.5 endatmo"));
	static_cast<void>(made(AtmoType(), "atmo 0 0 0 500 3000 0.5 0.5 0.5 -1.5 endatmo"));
	static_cast<void>(made(TimeType(), "time 8:05 0:00 0:00 endtime"));
	static_cast<void>(made(SkyType(), "sky cumulus endsky"));
	static_cast<void>(made(FirstInitType(), "FirstInit"));
	static_cast<void>(made(TrainsetEndType(), "endtrainset"));
	static_cast<void>(made(LuaType(), "lua scripts/Main.lua"));
	static_cast<void>(made(CameraType(), "camera 1 2 3 0 90 0 endcamera"));
	static_cast<void>(made(CameraType(), "camera 1 2 3 0 90 0 4 endcamera"));
	static_cast<void>(made(LightType(), "light -5 5 2 0.43 endlight"));
	static_cast<void>(made(DescriptionType(), "description a b c enddescription"));
	static_cast<void>(made(DescriptionType(), "description the first node of the line, a group of trainsets enddescription"));
	// the ';' of the author's prose stay where they are written
	auto const prose{made(DescriptionType(), "description Take the train; then stop enddescription")};
	REQUIRE(prose.values.at(0).items.size() == 5);
	CHECK(std::get<std::string>(prose.values[0].items[2]) == "train;");
	CHECK(world_source_record::Statement(prose) == "description Take the train; then stop enddescription");
	static_cast<void>(made(LightType(), "light 1;2;3 endlight"));
	static_cast<void>(made(TestType(), "test a ; b endtest"));
	// the game ends the section at a part of a word between ';': no record
	CHECK_FALSE(refused(DescriptionType(), "description a;enddescription b enddescription").empty());
	static_cast<void>(made(TestType(), "test endtest"));
	static_cast<void>(made(IncludeType(), "include tpl/pole.inc pole_1 10 \"two words\" end"));
	static_cast<void>(made(IncludeType(), "include map/a.scm end"));
	// the parameters may be any word, those which begin statements too
	static_cast<void>(made(IncludeType(), "include tpl/pole.inc node group firstinit end"));
	static_cast<void>(made(VehicleType(), "node -1 0 Alone dynamic pkp\\w w w Tor_2 5 nobody 0 0 enddynamic"));
	static_cast<void>(made(VehicleType(), "node -1 0 Alone dynamic pkp\\w w w Tor_2 5 nobody 0 2 coal enddynamic"));
	static_cast<void>(made(VehicleType(), "node -1 0 Alone dynamic pkp\\w w w Tor_2 5 nobody 0 0 to Krakow enddynamic"));
	static_cast<void>(made(TrainsetType(), "trainset Ex1 Tor_1 25 0 node -1 0 A dynamic f s m 0 headdriver 3 0 enddynamic endtrainset"));
	static_cast<void>(made(TrainsetType(), "trainset none Tor_1 25 0 reversed node -1 0 A dynamic f s m 0 headdriver 3.x 0 enddynamic assignment pl \"Jedz\" endassignment endtrainset"));
}

TEST_CASE("the records of the statements of a scenario keep what the game reads and leave out what it reads past") {
	// the time as the game reads it
	auto const time{made(TimeType(), "time 08:05 0:00 0:00 endtime")};
	CHECK(world_source_record::Statement(time) == "time 8:05 0:00 0:00 endtime");
	// the words after the overcast, the model of the sky and the number of a camera
	auto const atmo{made(AtmoType(), "atmo 0 0 0 500 3000 0.5 0.5 0.5 1 extra words endatmo")};
	CHECK(world_source_record::Statement(atmo) == "// words of the statement which the game reads to no effect, left out of its record: extra words\n"
	                                               "atmo 0 0 0 500 3000 0.5 0.5 0.5 1 endatmo");
	auto const sky{made(SkyType(), "sky cumulus old endsky")};
	CHECK(world_source_record::Statement(sky) == "// words of the statement which the game reads to no effect, left out of its record: old\nsky cumulus endsky");
	// the settings split at their keys
	auto const config{made(ConfigType(), "config movelight 200 joinduplicatedevents true endconfig")};
	REQUIRE(config.values[0].groups.size() == 2);
	CHECK(std::get<std::string>(config.values[0].groups[1][1].items.front()) == "true");
	// what stays text
	CHECK_FALSE(refused(TimeType(), "time noon endtime").empty());
	CHECK_FALSE(refused(AtmoType(), "atmo 0 0 0 500 endatmo").empty());
	CHECK_FALSE(refused(CameraType(), "camera 1 2 3 endcamera").empty());
	CHECK_FALSE(refused(IncludeType(), "include a.inc 1 END").empty());
	CHECK_FALSE(refused(IncludeType(), "include [a.inc b.inc] end").empty());
	CHECK_FALSE(refused(VehicleType(), "node -1 0 A dynamic f s m Tor 5 nobody 0 0").empty());
	CHECK_FALSE(refused(TrainsetType(), "trainset a t 0 0 event e1 getvalues 0 c endevent endtrainset").empty());
	CHECK_FALSE(refused(TrainsetType(), "trainset a t 0 0 node -1 0 A dynamic f s m 0 headdriver 3 0 // a comment\n enddynamic endtrainset").empty());
	CHECK_FALSE(refused(TrainsetType(), "trainset a t 0 0 include v.scm end endtrainset").empty());
	// the references the editors list
	auto const vehicle{made(VehicleType(), "node -1 0 Alone dynamic pkp\\w w w Tor_2 5 nobody 0 0 enddynamic")};
	auto const references{world_source_record::References(vehicle)};
	CHECK(std::ranges::any_of(references, [](auto const &Reference) { return Reference.first == "track" && Reference.second == "Tor_2"; }));
	// edited fields the game would read otherwise: a destination after a count of the load without its type, which the game takes for
	// the type, and a type without a count
	// the line ends of its statement, each the place of the word it follows, walked along in their order
	auto const skyLines{made(SkyType(), "sky cumulus endsky")};
	std::vector<std::uint32_t> const ends{0, 0};
	CHECK(world_source_record::Statement(skyLines, ends) == "sky\n\ncumulus endsky");
	CHECK(world_source_record::LineEndsFit(ends));
	CHECK(world_source_record::LineEndsFit(std::vector<std::uint32_t>{0, 1}));
	CHECK_FALSE(world_source_record::LineEndsFit(std::vector<std::uint32_t>{1, 0}));
	auto destined{made(VehicleType(), "node -1 0 Alone dynamic pkp\\w w w Tor_2 5 nobody 0 2 coal to Krakow enddynamic")};
	destined.values[11] = world_source_record::AbsentValue();
	CHECK_FALSE(world_source_record::Check(destined).empty());
	auto typed{made(VehicleType(), "node -1 0 Alone dynamic pkp\\w w w Tor_2 5 nobody 0 2 coal enddynamic")};
	typed.values[10] = world_source_record::WholeValue(0);
	CHECK_FALSE(world_source_record::Check(typed).empty());
	auto trainset{made(TrainsetType(), "trainset a t 0 0 node -1 0 A dynamic f s m 0 headdriver 3 2 coal to Krakow enddynamic endtrainset")};
	trainset.values[static_cast<std::size_t>(TrainsetField::vehicles)].groups[0][static_cast<std::size_t>(VehicleField::loadType)] = world_source_record::AbsentValue();
	CHECK_FALSE(world_source_record::Check(trainset).empty());
}

TEST_CASE("a trainset is laid out as written: its vehicles each with what is ahead of it, the marks and its lines where they were") {
	std::string const statement{"trainset Ex1 Tor_1 25 0 \n"
	                            "//$o A train of the test, \"quoted\"\n"
	                            "  node -1 0 EU07-1 dynamic pkp\\eu07 eu07a eu07 0 headdriver 3.a=1 0 enddynamic\n"
	                            "//node -1 0 Old dynamic pkp\\x x x 0 nobody 3 0 enddynamic\n"
	                            "  node -1 0 W1 dynamic pkp\\w w w -1 nobody -3 40 coal enddynamic\n"
	                            "endtrainset"};
	auto const record{made(TrainsetType(), statement)};
	CHECK(world_source_record::Statement(record) == statement);
	auto const &vehicles{record.values[static_cast<std::size_t>(TrainsetField::vehicles)].groups};
	REQUIRE(vehicles.size() == 2);
	CHECK(std::get<std::string>(vehicles[0][static_cast<std::size_t>(VehicleField::name)].items.front()) == "EU07-1");
	CHECK(std::get<std::int64_t>(vehicles[0][static_cast<std::size_t>(VehicleField::coupling)].items.front()) == 3);
	CHECK(std::get<std::string>(vehicles[0][static_cast<std::size_t>(VehicleField::parameters)].items.front()) == "a=1");
	CHECK(std::get<std::int64_t>(vehicles[1][static_cast<std::size_t>(VehicleField::coupling)].items.front()) == -3);
	CHECK(std::get<std::string>(vehicles[1][static_cast<std::size_t>(VehicleField::loadType)].items.front()) == "coal");
	CHECK(std::get<std::string>(vehicles[1][static_cast<std::size_t>(VehicleField::lead)].items.front()).starts_with("\n//node"));

	SUBCASE("what is ahead of a vehicle holds only comments, marks and line ends: a word the game reads is refused") {
		auto edited{record};
		auto &lead{edited.values[static_cast<std::size_t>(TrainsetField::vehicles)].groups[0][static_cast<std::size_t>(VehicleField::lead)]};
		lead = world_source_record::TextValue("\n// a comment\n/* another */ ");
		CHECK(world_source_record::Check(edited).empty());
		lead = world_source_record::TextValue("\nnode -1 0 Hidden dynamic pkp\\w w w -1 nobody 3 0 enddynamic\n");
		CHECK_FALSE(world_source_record::Check(edited).empty());
		lead = world_source_record::TextValue("\n  coal ");
		CHECK_FALSE(world_source_record::Check(edited).empty());
		// nor one that would take the vehicle after it in: a line comment without its line end, a block comment left open
		lead = world_source_record::TextValue("\n// a note");
		CHECK_FALSE(world_source_record::Check(edited).empty());
		lead = world_source_record::TextValue("\n/* open ");
		CHECK_FALSE(world_source_record::Check(edited).empty());
		lead = world_source_record::TextValue("\n\"open ");
		CHECK_FALSE(world_source_record::Check(edited).empty());
	}
	SUBCASE("a vehicle added to its list, the statement is read as the game reads one written so") {
		auto edited{record};
		auto &list{edited.values[static_cast<std::size_t>(TrainsetField::vehicles)].groups};
		list.push_back(list.back());
		list.back()[static_cast<std::size_t>(VehicleField::lead)] = world_source_record::Value{true, {std::string{"\n  "}}, {}};
		list.back()[static_cast<std::size_t>(VehicleField::name)] = world_source_record::Value{true, {std::string{"W2"}}, {}};
		CHECK(world_source_record::Check(edited).empty());
		auto const text{world_source_record::Statement(edited)};
		CHECK(text.find("\n  node -1 0 W2 dynamic pkp\\w w w -1 nobody -3 40 coal enddynamic\nendtrainset") != std::string::npos);
		world_source_record::Record remade;
		REQUIRE(world_source_record::Make(TrainsetType(), text, "", remade).empty());
		CHECK(remade == edited);
	}
}

TEST_CASE("what pctga writes oddly still makes records: a coupling with an empty parameters, an endtrainset alone, values past the usual ranges") {
	// "3." the game reads as 3 with no parameters
	auto const trainset{made(TrainsetType(), "trainset a Tor 0 0 node -1 0 A dynamic f s m 0 headdriver 3. 0 enddynamic endtrainset")};
	CHECK_FALSE(trainset.values[static_cast<std::size_t>(TrainsetField::vehicles)].groups[0][static_cast<std::size_t>(VehicleField::parameters)].present);
	// the game reads these as they are: a hard range would keep them text
	static_cast<void>(made(AtmoType(), "atmo 0 0 0 500 40000 0.5 0.5 0.5 3 endatmo"));
	static_cast<void>(made(TimeType(), "time 25:70 0:00 0:00 endtime"));
	static_cast<void>(made(CameraType(), "camera 1 2 3 0 90 0 12 endcamera"));
	static_cast<void>(made(VehicleType(), "node -1 0 A dynamic f s m Tor 5 nobody 0 -1 coal enddynamic"));
	// an endtrainset without its trainset is a record of its own; the words no statement begins with (a mark written "/$n"), which the
	// loader passes over, go into a comment ahead of the record after them, where they are alone on their line, and the scan goes on
	world_source_checks::Register();
	world_source_record::MakeRecords(true);
	auto const pieces{world_source_record::RecordPieces("endtrainset\n/$n The name\nsky cumulus endsky\n")};
	world_source_record::MakeRecords(false);
	auto const census{world_source_record::TakeCensus()};
	CHECK(census.records.contains("sky"));
	CHECK(census.records.contains("endtrainset"));
	CHECK(world_source_record::Text(pieces) == "endtrainset\n// /$n The name\nsky cumulus endsky\n");
	CHECK(std::ranges::count_if(pieces, [](world_source_record::Piece const &Piece) { return Piece.record.has_value(); }) == 2);
	CHECK(pieces.back().text == "\n");
}

TEST_CASE("what the loader passes over goes into a comment, and an include the file ends is a record with its end word") {
	world_source_checks::Register();
	auto const piecesOf{[](std::string_view const text, world_source_record::TextEnd const end, world_source_record::TextStart const start = world_source_record::TextStart::file) {
		world_source_record::MakeRecords(true);
		auto pieces{world_source_record::RecordPieces(text, {}, end, start)};
		world_source_record::MakeRecords(false);
		static_cast<void>(world_source_record::TakeCensus());
		return pieces;
	}};
	auto const texts{[](std::vector<world_source_record::Piece> const &pieces) {
		return std::ranges::count_if(pieces, [](world_source_record::Piece const &Piece) { return false == Piece.record.has_value(); });
	}};
	// words passed over at the end of the text: a piece of text which is a comment only
	auto pieces{piecesOf("time 8:05 0:00 0:00 endtime\r\n/$n Odd /$d words\r\n", world_source_record::TextEnd::part)};
	CHECK(world_source_record::Text(pieces) == "time 8:05 0:00 0:00 endtime\r\n// /$n Odd /$d words\r\n");
	// a statement on their line after them: they stay as they are, so that it is read
	pieces = piecesOf("/$n Odd sky cumulus endsky\n", world_source_record::TextEnd::part);
	CHECK(world_source_record::Text(pieces) == "/$n Odd sky cumulus endsky\n");
	// after a statement on their line: so too
	pieces = piecesOf("sky cumulus endsky /$n Odd\nFirstInit\n", world_source_record::TextEnd::part);
	CHECK(world_source_record::Text(pieces) == "sky cumulus endsky /$n Odd\nFirstInit\n");
	CHECK(texts(pieces) == 2);
	// a text which doesn't start its file may start in the middle of a line (between two packages, include map/a.scm end end include
	// map/b.scm end), and one which doesn't end it may end there, the next package on its line: they stay as they are
	pieces = piecesOf(" end ", world_source_record::TextEnd::part, world_source_record::TextStart::part);
	CHECK(world_source_record::Text(pieces) == " end ");
	pieces = piecesOf("FirstInit\n end ", world_source_record::TextEnd::part, world_source_record::TextStart::part);
	CHECK(world_source_record::Text(pieces) == "FirstInit\n end ");
	pieces = piecesOf("end\nFirstInit\n", world_source_record::TextEnd::part, world_source_record::TextStart::part);
	CHECK(world_source_record::Text(pieces) == "end\nFirstInit\n");
	// a block comment opening on their line: "// " would hide it, and what it holds would be read
	std::string_view const block{"foo /*\ntrainset t Tor 0 0\nnode -1 0 A dynamic f s m 0 headdriver 3 0 enddynamic\nendtrainset\n*/\nFirstInit\n"};
	pieces = piecesOf(block, world_source_record::TextEnd::file);
	CHECK(world_source_record::Text(pieces) == block);
	// a quoted word with a line end in it (a stray quote): "// " would comment out its first line only
	std::string_view const quoted{"\"odd\nFirstInit\"\nsky cumulus endsky\n"};
	pieces = piecesOf(quoted, world_source_record::TextEnd::file);
	CHECK(world_source_record::Text(pieces) == quoted);
	// the words alone on a line which the text holds whole still go into a comment, at the end of its file without a line end too
	pieces = piecesOf("FirstInit\n/$n Odd", world_source_record::TextEnd::file);
	CHECK(world_source_record::Text(pieces) == "FirstInit\n// /$n Odd");
	pieces = piecesOf("FirstInit\n/$n Odd", world_source_record::TextEnd::part);
	CHECK(world_source_record::Text(pieces) == "FirstInit\n/$n Odd");

	// the last include of a file without its end word (baltyk_km.scn), which the parser reads to the end of the file: at the end of a
	// file a record, written with its end word, the comment after it kept; in a part of a file, which more of it follows, text
	std::string_view const unended{"FirstInit\r\ninclude a/b.scm //the decorations"};
	pieces = piecesOf(unended, world_source_record::TextEnd::file);
	CHECK(world_source_record::Text(pieces) == "FirstInit\r\ninclude a/b.scm end //the decorations");
	CHECK(texts(pieces) == 1);
	CHECK(pieces.back().text == " //the decorations");
	pieces = piecesOf(unended, world_source_record::TextEnd::part);
	CHECK(world_source_record::Text(pieces) == unended);
	CHECK_FALSE(pieces.back().record.has_value());
	// with its parameters, which the parser reads to the end of the file too
	pieces = piecesOf("include tpl/a.inc 1 2", world_source_record::TextEnd::file);
	CHECK(world_source_record::Text(pieces) == "include tpl/a.inc 1 2 end");
	// the word include alone isn't
	pieces = piecesOf("include", world_source_record::TextEnd::file);
	CHECK_FALSE(pieces.back().record.has_value());
}

TEST_CASE("a comment glued to a word of a trainset is kept: ahead of the next vehicle, or after the end of the trainset") {
	world_source_checks::Register();
	world_source_record::MakeRecords(true);
	std::string const text{"trainset Ex1 Tor_1 25 0\n"
	                       "node -1 0 A dynamic f s m 0 headdriver 3 0 enddynamic//the first\n"
	                       "node -1 0 B dynamic f s m 0 nobody 3 0 enddynamic\n"
	                       "endtrainset//x\n"
	                       "FirstInit\n"};
	auto const pieces{world_source_record::RecordPieces(text)};
	world_source_record::MakeRecords(false);
	static_cast<void>(world_source_record::TakeCensus());
	REQUIRE_FALSE(pieces.empty());
	REQUIRE(pieces.front().record.has_value());
	CHECK(pieces.front().record->type == trainset_tag);
	CHECK(world_source_record::Text(pieces) == text);
}

TEST_CASE("a record of a statement over many lines keeps its lines where they matter, its comments ahead of it") {
	world_source_checks::Register();
	world_source_record::MakeRecords(true);
	std::string const text{"// ahead\natmo 0 0 0\n500 3000 // the fog\n0.5 0.5 0.5\nendatmo\nFirstInit\n"};
	auto const pieces{world_source_record::RecordPieces(text)};
	world_source_record::MakeRecords(false);
	static_cast<void>(world_source_record::TakeCensus());
	REQUIRE(pieces.size() >= 2);
	REQUIRE(pieces[0].record.has_value());
	auto const again{world_source_record::Text(pieces)};
	INFO(again);
	CHECK(std::ranges::count(again, '\n') == std::ranges::count(text, '\n'));
	auto const lineOf{[](std::string_view const Text) { return std::ranges::count(Text.substr(0, Text.find("FirstInit")), '\n'); }};
	CHECK(lineOf(again) == lineOf(text));
	CHECK(again.starts_with("// ahead\n// the fog\natmo 0 0 0\n"));
	// a block comment on a line of the words goes ahead of the statement on its line; one over two lines, whose line end isn't there to take,
	// keeps the statement text
	world_source_record::Record record;
	std::vector<std::uint32_t> lineEnds;
	REQUIRE(world_source_record::Make(AtmoType(), "atmo 0 0 0 /* x */ 500 3000\n0.5 0.5 0.5 endatmo", "", record, nullptr, nullptr, nullptr, &lineEnds).empty());
	CHECK(world_source_record::Statement(record, lineEnds) == "/* x */ atmo 0 0 0 500 3000\n0.5 0.5 0.5 endatmo");
	CHECK_FALSE(world_source_record::Make(AtmoType(), "atmo 0 0 0 /* x\ny */ 500 3000 0.5 0.5 0.5 endatmo", "", record, nullptr, nullptr, nullptr, &lineEnds).empty());
	CHECK(world_source_record::Make(AtmoType(), "atmo 0 0 0 /* x */ 500 3000 0.5 0.5 0.5 endatmo", "", record).empty());
}

TEST_CASE("the stored scenario holds the statements of the scenario as records, and gives back its text with its lines") {
	test::scratch_folder const folder{"world_source_scenario_records"};
	world_source_checks::Register();
	auto const stored{folder.path("source/files/main.scn.eu07")};
	world_source::write_counts counts;
	// without the records, as before
	REQUIRE(world_source::StoreScenario(stored, "main.scn", scenario, {}, counts).empty());
	auto const plain{bytes_of(stored)};
	std::string fields;
	std::uint32_t version{0};
	REQUIRE(world_source_binary::Unpack(plain, world_source_binary::scenario_type, fields, &version).empty());
	CHECK(version == world_source_binary::first_version);

	world_source_record::MakeRecords(true);
	REQUIRE(world_source::StoreScenario(stored, "main.scn", scenario, {}, counts, world_source::StoredRecords::made).empty());
	world_source_record::MakeRecords(false);
	auto const census{world_source_record::TakeCensus()};
	auto const packed{bytes_of(stored)};
	REQUIRE(world_source_binary::Unpack(packed, world_source_binary::scenario_type, fields, &version).empty());
	CHECK(version == world_source_binary::record_version);
	// no statement is kept as text
	CHECK(fields.find("trainset") == std::string::npos);
	CHECK(fields.find("endatmo") == std::string::npos);
	CHECK(census.kept.empty());
	CHECK(census.untyped.empty());
	for (auto const *name : {"config", "atmo", "time", "sky", "camera", "include", "lua", "FirstInit", "trainset", "vehicle"})
		CHECK(census.records.contains(name));

	std::string text;
	REQUIRE(world_source::ReadStoredFile(stored, text));
	auto const original{world_source::LfLineEnds(scenario)};
	INFO(text);
	CHECK(std::ranges::count(text, '\n') == std::ranges::count(original, '\n'));
	// each statement on the line it was written on, which the log names (cParser::Place()): a line which opens with a word opens with
	// the same one in the text written
	auto const lines{[](std::string_view const Text) {
		std::vector<std::string> result;
		for (auto const line : std::views::split(Text, '\n')) {
			std::string_view const whole{line.begin(), line.end()};
			auto const start{whole.find_first_not_of(" \t")};
			auto const word{start == std::string_view::npos ? std::string_view{} : whole.substr(start)};
			result.emplace_back(word.substr(0, word.find_first_of(" \t\r")));
		}
		return result;
	}};
	auto const written{lines(text)};
	auto const originalLines{lines(original)};
	REQUIRE(written.size() == originalLines.size());
	for (std::size_t line = 0; line < written.size(); ++line) {
		if (written[line].empty() || written[line].starts_with("//"))
			continue;
		auto const lineNumber{line + 1};
		INFO(lineNumber);
		CHECK(written[line] == originalLines[line]);
	}
	// the starters read the same of it
	auto const fromRecords{scenario_index::ReadText(text, "main.scn")};
	auto const fromText{scenario_index::ReadText(original, "main.scn")};
	CHECK(fromRecords.trainsets == fromText.trainsets);
	CHECK(fromRecords.marks == fromText.marks);
	// and the game reads the same words
	auto const words{[](std::string const &Text) {
		cParser parser{Text, cParser::buffer_TEXT, "", false};
		parser.expandIncludes = false;
		std::vector<std::string> result;
		for (auto word{parser.getToken<std::string>()}; false == word.empty(); word = parser.getToken<std::string>())
			result.push_back(word == "08:05" ? "8:05" : word);
		return result;
	}};
	CHECK(words(text) == words(original));
}

namespace {

// the definition of the one template the stored scenario of the test below includes
std::optional<std::uint64_t> make_pole(std::string const &File) {
	if (File != "tpl/pole.inc")
		return std::nullopt;
	world_source_prefab::Definition definition;
	if (false == world_source_prefab::MakeDefinition("node 300 0 (p1) model (p2) 0 0 Pole.dds 1 endmodel\n", &make_pole, definition).empty())
		return std::nullopt;
	return world_source_prefab::Name(definition);
}

} // namespace

TEST_CASE("the include directives of templates in the stored scenario become instance records of version 8, a directive over two lines "
          "stays text, and the text read back is the same") {
	test::scratch_folder const folder{"world_source_scenario_instances"};
	world_source_checks::Register();
	auto const stored{folder.path("source/files/main.scn.eu07")};
	std::string const text{"// the scenario\ninclude tpl/pole.inc P1 5 end\ntrainset T1 Track_A 0 0\nendtrainset\ninclude tpl/pole.inc\nP2 6 end\n"
	                       "include tpl/pole.inc P3 7 end\nFirstInit\n"};
	world_source::write_counts counts;
	world_source_prefab::Forget();
	world_source_prefab::MakeDefinitions(&make_pole);
	world_source_record::MakeRecords(true);
	REQUIRE(world_source::StoreScenario(stored, "main.scn", text, {}, counts).empty());
	world_source_record::MakeRecords(false);
	world_source_prefab::MakeDefinitions(nullptr);
	static_cast<void>(world_source_record::TakeCensus());
	static_cast<void>(world_source_prefab::TakeCensus());
	std::string fields;
	std::uint32_t version{0};
	REQUIRE(world_source_binary::Unpack(bytes_of(stored), world_source_binary::scenario_type, fields, &version).empty());
	CHECK(version == world_source_binary::prefab_record_version);
	CHECK(fields.find("P1 5") == std::string::npos);
	CHECK(fields.find("P3 7") == std::string::npos);
	std::string back;
	REQUIRE(world_source::ReadStoredFile(stored, back));
	CHECK(back == text);
	// the starters read the same of it
	CHECK(scenario_index::ReadText(back, "main.scn").trainsets == scenario_index::ReadText(text, "main.scn").trainsets);
	world_source_prefab::Forget();
}

TEST_CASE("an editor save of a stored scenario of version 8 without a maker keeps its instance records, so their templates stay noted") {
	test::scratch_folder const folder{"world_source_scenario_instances_saved"};
	world_source_checks::Register();
	auto const stored{folder.path("source/files/main.scn.eu07")};
	std::string const text{"// the scenario\ninclude tpl/pole.inc P1 5 end\nFirstInit\n"};
	world_source::write_counts counts;
	world_source_prefab::Forget();
	world_source_prefab::MakeDefinitions(&make_pole);
	REQUIRE(world_source::StoreScenario(stored, "main.scn", text, {}, counts, world_source::StoredRecords::made).empty());
	world_source_prefab::MakeDefinitions(nullptr);
	// the editor reads it, with the default settings (no maker), and saves it changed in the newest version
	world_source_prefab::Forget();
	std::string back;
	REQUIRE(world_source::ReadStoredFile(stored, back));
	REQUIRE(world_source_prefab::Noted("tpl/pole.inc").has_value());
	REQUIRE(world_source::StoreScenario(stored, "main.scn", back + "// changed\n", {}, counts, world_source::StoredRecords::newest).empty());
	static_cast<void>(world_source_record::TakeCensus());
	static_cast<void>(world_source_prefab::TakeCensus());
	// the next load knows the template only from the instance record of the scenario
	world_source_prefab::Forget();
	REQUIRE(world_source::ReadStoredFile(stored, back));
	CHECK(back == text + "// changed\n");
	CHECK(world_source_prefab::Noted("tpl/pole.inc").has_value());
	world_source_prefab::Forget();
}

TEST_CASE("the text a package stands for is kept as the records of its include directives where they give it back byte for byte") {
	world_source_checks::Register();
	std::vector<world_source_record::Record> records;
	std::string const text{"include map/a.scm end\n// between\ninclude map/b.scm 1 end"};
	REQUIRE(IncludeRecords(text, records));
	CHECK(records.size() == 2);
	CHECK(IncludesText(records) == text);
	CHECK_FALSE(IncludeRecords("include  map/a.scm end", records));
	CHECK_FALSE(IncludeRecords("include map/a.scm end\nnode -1 0 a memcell 0 0 0 t 0 0 none endmemcell\ninclude map/b.scm end", records));

	test::scratch_folder const folder{"world_source_stands_for_records"};
	world_source::package package;
	package.file = "map/a.scm";
	package.stands_for = text;
	package.binary = true;
	package.runs.emplace_back(0, "node -1 0 t1 track normal endtrack\n", false, "map/a.scm");
	world_source_record::MakeRecords(true);
	REQUIRE(world_source::write(folder.path("p.eu07"), package).empty());
	world_source_record::MakeRecords(false);
	static_cast<void>(world_source_record::TakeCensus());
	world_source::PackageFile file;
	REQUIRE(world_source::ReadPackageFile(bytes_of(folder.path("p.eu07/package.eu07")), file).empty());
	CHECK(file.version == static_cast<int>(world_source_binary::record_version));
	CHECK(file.header.stands_for == text);
	std::string fields;
	REQUIRE(world_source_binary::Unpack(bytes_of(folder.path("p.eu07/package.eu07")), world_source_binary::package_type, fields).empty());
	CHECK(fields.find("include map") == std::string::npos);
}

TEST_CASE("the index of a scenario is a file of the binary form of fields, read back the same, and the one of the text form is read too") {
	test::scratch_folder const folder{"scenario_index_binary"};
	scenario_index::Index index;
	index.scenario = "main.scn";
	index.marks = {{1, "n The test"}, {14, "o A train"}};
	index.held = {"map/a.scm"};
	index.stored = std::vector<std::string>{"tpl/pole.inc"};
	auto &trainset{index.trainsets.emplace_back()};
	trainset.file = "main.scn";
	trainset.firstLine = 12;
	trainset.lastLine = 17;
	trainset.name = "ex1";
	trainset.track = "tor_1";
	trainset.offset = 25.5f;
	trainset.description = "A train";
	auto &vehicle{trainset.vehicles.emplace_back()};
	vehicle.name = "EU07-1";
	vehicle.folder = "pkp\\eu07";
	vehicle.coupling = 3;
	vehicle.parameters = "a=1";
	vehicle.loadCount = 40;
	vehicle.loadType = "coal";
	auto &stored{index.trainsets.emplace_back()};
	stored.file = "sklady.scm";
	stored.firstLine = 1;
	stored.lastLine = 2;
	stored.name = "a";
	stored.track = "b";
	std::filesystem::path const path{folder.path("source/main.scenario.eu07")};
	REQUIRE(scenario_index::Write(path, index).empty());
	auto const bytes{bytes_of(path.string())};
	CHECK(world_source_binary::IsKind(bytes, world_source_binary::index_type));
	scenario_index::Index read;
	REQUIRE(scenario_index::Read(path, read).empty());
	CHECK(read == index);
	// the text form, of the indexes written before
	folder.write("source/main.scenario.eu07", scenario_index::Text(index));
	REQUIRE(scenario_index::Read(path, read).empty());
	CHECK(read == index);

	// as eu07 -scenario-index gives it to a starter: the statements of the scenario and the file of its trainsets put back from the
	// files, here the scenario from the disk and the file of consists from its stored file
	std::string const consists{"trainset a b 0 0\r\nendtrainset\r\n"};
	folder.write("main.scn", "//$n The test\nconfig movelight 200 endconfig\n\n\ntime 8:05 0:00 0:00 endtime\n");
	world_source::write_counts counts;
	REQUIRE(world_source::StoreFile(world_source::StoredFileName(folder.path(), folder.path("sklady.scm")), "sklady.scm", consists, counts).empty());
	auto const starter{scenario_index::StarterText(index, scenario_index::SceneryFiles(folder.path(), [](std::string const &file) { return file; }))};
	CHECK(starter.find("statement\t2\tconfig movelight 200 endconfig\nstatement\t5\ttime 8:05 0:00 0:00 endtime\n") != std::string::npos);
	CHECK(starter.ends_with(std::format("text\tsklady.scm\t{}\n{}\n", consists.size(), consists)));
	REQUIRE(scenario_index::Parse(starter, read).empty());
	CHECK(read == index);
	// the file of the index holds none of these texts
	std::string fields;
	REQUIRE(world_source_binary::Unpack(bytes, world_source_binary::index_type, fields).empty());
	CHECK(fields.find("endtrainset") == std::string::npos);
	CHECK(fields.find("movelight") == std::string::npos);
	// a newer layout is refused
	world_source_binary::FieldWriter newer;
	newer.U32(scenario_index::layoutVersion + 1);
	CHECK_FALSE(scenario_index::Decode(world_source_binary::Pack(world_source_binary::index_type, {newer.Bytes()}), read).empty());
}

TEST_CASE("a vehicle of a trainset without its enddynamic, another statement after it on its line, stays text") {
	// the game reads node -1 as the destination of the first and passes over the second up to its enddynamic: a record would keep the
	// second only in a comment
	auto const reason{refused(TrainsetType(), "trainset t tor 0 0\nnode -1 0 v1 dynamic a b c 0 headdriver 3 0 node -1 0 v2 dynamic a b c 0 nobody 3 0 enddynamic\nendtrainset")};
	CHECK(reason.find("enddynamic is missing") != std::string::npos);
	// a destination which is a word of its own still makes a record
	static_cast<void>(made(TrainsetType(), "trainset t tor 0 0\nnode -1 0 v1 dynamic a b c 0 headdriver 3 0 to Krakow enddynamic\nendtrainset"));
}
