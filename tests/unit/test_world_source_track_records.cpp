#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/parser.h"
#include "world/RailProfileFile.h"
#include "world/SweepReading.h"
#include "world/TrackReading.h"
#include "world/TractionReading.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourceevents.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcetracks.h"
#include "world_source_records.h"

#include <algorithm>
#include <cstdint>
#include <format>
#include <string>
#include <utility>
#include <vector>

// the records of the tracks, the spans of the catenary and their power sources (world/worldsourcetracks.h): every kind and attribute
// made a record whose statement the game's reading (world/TrackReading.h, world/TractionReading.h) takes as the one written

namespace {

using world_source_tracks::PowerSourceType;
using world_source_tracks::RailProfileType;
using world_source_tracks::TractionType;
using world_source_tracks::TrackType;

using test::made;
using test::refused;

std::string const path{"0 0 0 0 0 0 0 0 0 0 0 100 0 0 0"};
std::string const curve{"10.5 1.25 -3 2.5 0 0 33.3 0 0 -33.3 20 1.5 97 0 300"};

} // namespace

TEST_CASE("every kind of a track becomes a record, which gives back a statement the game reads as the one written") {
	std::vector const statements{
	    "node -1 0 Track_1 track normal 100 1.435 0.25 20 25 0 flat vis Rail_Screw.dds 4 TpB-New.dds 0.2 0.5 1.1 " + path + " endtrack",
	    "node 1500 0 t2 track normal 100 1.435 0.25 20 25 0 mountains unvis " + curve + " velocity 80 endtrack",
	    "node -1 0 sw1 track switch 0 1.435 0.25 15 2 0 flat vis rail 4 ballast 0.2 0.5 1.1 " + path + ' ' + curve +
	        " velocity 40 velocitystraight 100 trackbed sw/bed.dds frogs movablenose blades 7.5 0.16 endtrack",
	    "node -1 0 road1 track road 50 6 0.5 -1 20 0 flat vis asfalt 10 pobocze 0.2 0.5 1 " + path + " velocity 50 endtrack",
	    "node -1 0 cross1 track cross 0 6 0.5 -1 20 0 flat vis asfalt 10 pobocze 0.2 0.5 1 " + path + ' ' + curve + " endtrack",
	    "node -1 0 river1 track river 0 20 0.5 -1 20 0 flat vis woda 10 brzeg 0.5 2 1 " + path + " endtrack",
	    "node -1 0 trib1 track tributary 0 20 0.5 -1 20 0 flat vis woda 10 brzeg 0.5 2 1 " + path + ' ' + curve + " endtrack",
	    "node -1 0 turn1 track turn 0 1.435 0.25 20 25 0 flat unvis " + path + " endtrack",
	    "node -1 0 table1 track table 0 1.435 0.25 20 25 0 bridge unvis " + path + " endtrack",
	    "node -1 0 t3 track normal 0 1.435 0.25 20 25 128 tunnel unvis " + path +
	        " event0 ev_a event1 Ev_B event2 ev_c eventall0 ev_d eventall1 ev_e eventall2 ev_f isolated Iso_1 isolated iso_2 angle1 0.5"
	        " angle2 -0.5 fouling1 Fouling.t3d fouling2 none overhead 0 vradius 2000 railprofile s49 friction cell_f"
	        " timbermodel Rozjazdy/Timber.e3d none blendrails 1 10 blendballast 2 5.5 blend 3 0 uneven 3 buckle 20 cwr 0"
	        " bufferstop1 hydraulic bufferstop2 none sleepermodel 0.6 Sleepers/S.e3d none 0 0 -0.1 -0.05 pieces1 2 " + path + ' ' + curve +
	        " endtrack"};
	for (auto const &statement : statements)
		static_cast<void>(made(TrackType(), statement));
}

TEST_CASE("a track record keeps the case, the numbers by their values, and leaves out the words the game passes over") {
	auto const record{made(TrackType(), "node -1 0 Tor_A track Normal 100.0 1.4350 0.25 20 25 0 Flat VIS Rail 4.00 Ballast 0.2 0.5 1.1 " + path +
	                                        " strange velocity 060 endtrack")};
	// the word left out written in a comment ahead, so that the author still sees it
	CHECK(world_source_record::Statement(record).starts_with("// words of the statement which the game reads to no effect, left out of its record: strange\n"));
	CHECK(world_source_record::Statement(record).ends_with("\nnode -1 0 Tor_A track normal 100 1.435 0.25 20 25 0 flat vis Rail 4 Ballast 0.2 0.5 1.1 " +
	                                                       path + " velocity 60 endtrack"));
	// where the line ends are kept (a stored file, a stored scenario), a word left out on a line of its own takes no line with it: the
	// statements after it stay on their lines
	world_source_record::MakeRecords(true);
	for (auto const &text : {"node -1 0 Tor_A track normal 100.0 1.4350 0.25 20 25 0 flat vis Rail 4.00 Ballast 0.2 0.5 1.1 " + path +
	                             "\nstrange\nvelocity 060 endtrack\nFirstInit\n",
	                         std::string{"atmo 0 0 0 500 3000 0.5 0.5 0.5 0.3\nextra\nendatmo\nFirstInit\n"}}) {
		CAPTURE(text);
		auto const pieces{world_source_record::RecordPieces(text, {}, world_source_record::TextEnd::file, world_source_record::TextStart::file)};
		REQUIRE(pieces.front().record.has_value());
		auto const again{world_source_record::Text(pieces)};
		CHECK(std::ranges::count(again, '\n') == std::ranges::count(text, '\n'));
		CHECK(again.ends_with("\nendatmo\nFirstInit\n") == text.ends_with("\nendatmo\nFirstInit\n"));
		CHECK(again.ends_with("\nvelocity 60 endtrack\nFirstInit\n") == text.ends_with("endtrack\nFirstInit\n"));
	}
	// the note of a word left out, on the line of the statement, ends at */: a word which holds it keeps the statement text there
	auto const ended{world_source_record::RecordPieces("node -1 0 Tor_A track normal 100.0 1.4350 0.25 20 25 0 flat vis Rail 4.00 Ballast 0.2 0.5 1.1 " + path +
	                                                       "\nx*/\nvelocity 060 endtrack\n",
	                                                   {}, world_source_record::TextEnd::file, world_source_record::TextStart::file)};
	CHECK_FALSE(ended.front().record.has_value());
	world_source_record::MakeRecords(false);
	static_cast<void>(world_source_record::TakeCensus());
	// an invisible track keeps its look out, whatever the word other than vis was
	auto const hidden{made(TrackType(), "node -1 0 t track normal 0 1.435 0.25 20 25 0 flat invis " + path + " endtrack")};
	CHECK(world_source_record::Statement(hidden).find(" unvis ") != std::string::npos);
	auto const references{world_source_record::References(made(TrackType(), "node -1 0 t track normal 0 1.435 0.25 20 25 0 flat unvis " + path +
	                                                                             " event1 ev1 isolated iso1 railprofile s49 friction c1 endtrack"))};
	for (auto const &[refers, name] : std::vector<std::pair<std::string_view, std::string>>{{"event", "ev1"}, {"isolated circuit", "iso1"}, {"rail profile", "s49"}, {"memory cell", "c1"}})
		CHECK(std::ranges::find(references, std::pair{refers, name}) != references.end());
}

TEST_CASE("a track the game reads otherwise stays text") {
	CHECK_FALSE(refused(TrackType(), "node -1 0 t track monorail 0 1.435 0.25 20 25 0 flat unvis " + path + " endtrack").empty());
	CHECK_FALSE(refused(TrackType(), "node -1 0 t track normal 0 1.435 0.25 20 25 0 desert unvis " + path + " endtrack").empty());
	CHECK_FALSE(refused(TrackType(), "node -1 0 t track normal 0 1.435 0.25 20 25 0 flat unvis " + path + " velocity endtrack").empty());
	CHECK_FALSE(refused(TrackType(), "node -1 0 t track normal 0 1.435 0.25 20 25 0 flat unvis 0 0 0 endtrack").empty());
}

TEST_CASE("an attribute of a track or an entry of a span without a value it takes is refused, as its statement would read on past it") {
	auto track{made(TrackType(), "node -1 0 t track normal 0 1.435 0.25 20 25 0 flat unvis " + path + " velocity 40 railprofile s49 endtrack")};
	CHECK(world_source_record::Check(track).empty());
	track.values.back().groups[1][4] = world_source_record::AbsentValue();
	CHECK(world_source_record::Check(track) == "railprofile without a value it takes");
	auto span{made(TractionType(), "node -1 0 Span_1 traction Zasilacz_1 3000 1000 0.01 cu 1.5 0 0 5.6 0 0 5.6 50 0 7 0 0 7 50 1.4 5 2 0 vis"
	                                   " tension 1000 1200 noy endtraction")};
	CHECK(world_source_record::Check(span).empty());
	span.values.back().groups[0][6] = world_source_record::AbsentValue();
	CHECK(world_source_record::Check(span) == "tension without a value it takes");
	// noy goes without its end where none is written
	span.values.back().groups.erase(span.values.back().groups.begin());
	CHECK(world_source_record::Check(span).empty());
	// a record of a file of another tool, so made, is refused as it is read
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, track);
	world_source_binary::FieldReader reader{fields.Bytes()};
	world_source_record::Record read;
	CHECK(world_source_record::Read(reader, read).ends_with("railprofile without a value it takes"));
}

TEST_CASE("the reading of a track stops at its endtrack, and says where the words end before it") {
	cParser parser{"switch 0 1.435 0.25 15 2 0 flat unvis " + path + ' ' + curve + " velocity 40 pieces2 1 " + path + " endtrack next", cParser::buffer_TEXT};
	track_reading::Statement statement;
	CHECK(track_reading::Read(parser, statement));
	CHECK(statement.paths.size() == 2);
	REQUIRE(statement.attributes.size() == 2);
	CHECK(statement.attributes[1].pieces.size() == 1);
	CHECK(parser.getToken<std::string>() == "next");
	cParser cut{"normal 0 1.435 0.25 20 25 0 flat unvis " + path + " velocity endtrack", cParser::buffer_TEXT};
	track_reading::Statement unfinished;
	CHECK_FALSE(track_reading::Read(cut, unfinished));
}

TEST_CASE("a number the game reads through a stream is kept as the number it reads") {
	// calkowo_v2/v2_drogi.scm: a width written "undefined", which the game reads as 0
	auto const record{made(TrackType(), "node 800 0 emi_droga18b track road 100.0 undefined 0.85 -1 15 0 Flat vis roadcobblestonegray1 6.0 road-side1 0.2 0.2 0.5 " + path +
	                                        " velocity 20.0 endtrack")};
	CHECK(world_source_record::Statement(record).find("road 100 0 0.85 -1 15 0 flat") != std::string::npos);
}

TEST_CASE("a comment glued to the end word of a statement stays after its record, with its line end") {
	// as in linia61/v2_tory.scm, where a note on the rolling stock is glued to the end word. the statement after it is in another
	// region, so the run of the track ends with the line
	std::string const text{"node -1 0 none_null_17 track normal 0 1.435 0.15 -1 20 0 flat unvis " + path + " velocity 50 endtrack//tabor\n"};
	world_source_checks::Register();
	static_cast<void>(world_source_record::TakeCensus());
	world_source_record::MakeRecords(true);
	auto const pieces{world_source_record::Pieces(text)};
	world_source_record::MakeRecords(false);
	static_cast<void>(world_source_record::TakeCensus());
	REQUIRE(pieces.size() == 2);
	CHECK(pieces.front().record.has_value());
	CHECK(pieces.back().text == "//tabor\n");
	CHECK(world_source_record::Text(pieces).ends_with("velocity 50 endtrack//tabor\n"));
}

TEST_CASE("a value the track reads whole with ';' in it is a word of its record, and a statement split by ';' is read as before") {
	auto const record{made(TrackType(), "node -1 0 t track normal 0 1.435 0.25 20 25 0 flat unvis " + path + " uneven 1;2;3 buckle 0.5;1 endtrack")};
	CHECK(world_source_record::Statement(record).ends_with(R"(uneven "1;2;3" buckle "0.5;1" endtrack)"));
	// where the game splits the words at ';', the record is the one of the words split by spaces
	auto const split{made(world_source_events::EventType(), "event e1 multiple 0 none;ev1;ev2 endevent")};
	auto const spaced{made(world_source_events::EventType(), "event e1 multiple 0 none ev1 ev2 endevent")};
	CHECK(split == spaced);
	// and where a ';' ends each word, the words split by spaces alone would be as many as the game reads, but not its words
	auto const ended{made(world_source_events::EventType(), "event e1 multiple 0 none; ev1; ev2; endevent")};
	CHECK(ended == spaced);
}

TEST_CASE("how deep a track has sunk is a part of its look, in the second layout of the record alone") {
	std::string const start{"node -1 0 t track normal 100 1.435 0.25 20 25 0 flat vis rail 4 ballast 0.2 0.5 1.1 " + path};
	auto const layout{[](world_source_record::Record const &record) {
		world_source_binary::FieldWriter fields;
		world_source_record::Write(fields, record);
		auto const bytes{fields.Bytes()};
		world_source_binary::FieldReader reader{bytes};
		static_cast<void>(reader.U32());
		return reader.U32();
	}};
	// without it the record is as it was, for the builds before
	CHECK(layout(made(TrackType(), start + " velocity 40 endtrack")) == 1);
	auto const one{made(TrackType(), start + " velocity 40 sunken 0.25 endtrack")};
	CHECK(layout(one) == 2);
	CHECK(world_source_record::Statement(one).ends_with(" velocity 40 sunken 0.25 endtrack"));
	auto const four{made(TrackType(), start + " sunken 0.8;1.2;0.4;0.5 endtrack")};
	CHECK(world_source_record::Statement(four).ends_with(R"( sunken "0.8;1.2;0.4;0.5" endtrack)"));
	// kept as text where the record couldn't give the statement back
	CHECK_FALSE(refused(TrackType(), start + " sunken 0.25 velocity 40 endtrack").empty());
	CHECK_FALSE(refused(TrackType(), start + " sunken 0.25;0.5 endtrack").empty());
	CHECK_FALSE(refused(TrackType(), start + " sunken deep endtrack").empty());
	CHECK_FALSE(refused(TrackType(), "node -1 0 t track normal 100 1.435 0.25 20 25 0 flat unvis " + path + " sunken 0.25 endtrack").empty());
}

TEST_CASE("a span of the catenary becomes a record, its entries in their order") {
	std::string const head{"node -1 0 Span_1 traction Zasilacz_1 3000 1000 0.01 cu 1.5 0 0 5.6 0 0 5.6 50 0 7 0 0 7 50 1.4 5 2 0 vis"};
	static_cast<void>(made(TractionType(), head + " endtraction"));
	auto const record{made(TractionType(), head + " parallel Span_2 type YwsC120-2C rope2 end 1 7.5 50 tension 1500 1000 spread start 0.4 pull 0.25 1"
	                                              " noy start noy gap messenger 10 12.5 unknown endtraction")};
	CHECK(world_source_record::Statement(record).ends_with("gap messenger 10 12.5 endtraction"));
	static_cast<void>(made(TractionType(), "node -1 0 s2 traction none 3000 1000 0.075 al 1 0 0 5.6 0 0 5.6 50 0 7 0 0 7 50 1.4 5 1 0 unvis endtraction"));
	CHECK_FALSE(refused(TractionType(), head + " rope2 begin 1 2 3 endtraction").empty());
	CHECK_FALSE(refused(TractionType(), head + " parallel endtraction").empty());
}

TEST_CASE("a power source becomes a record, its mode optional and the words after it passed over") {
	static_cast<void>(made(PowerSourceType(), "node -1 0 Zasilacz_1 tractionpowersource 0 0 0 3000 0 0.2 4000 1 3 60 end"));
	static_cast<void>(made(PowerSourceType(), "node -1 0 z2 tractionpowersource 10 0 -5 3000 0 0.2 4000 1 3 60 recuperation end"));
	auto const section{made(PowerSourceType(), "node -1 0 z3 tractionpowersource 10 0 -5 3000 0 0.2 4000 1 3 60 Section some more words end")};
	CHECK(world_source_record::Statement(section).ends_with("60 section end"));
	CHECK_FALSE(refused(PowerSourceType(), "node -1 0 z4 tractionpowersource 10 0 -5 3000 0 0.2 4000 1 3 end").empty());
	cParser parser{"0 0 0 3000 0 0.2 4000 1 3 60 recuperation end", cParser::buffer_TEXT};
	traction_reading::PowerSource source;
	CHECK(traction_reading::ReadPowerSource(parser, source));
	CHECK(source.mode == "recuperation");
	CHECK(source.fastFuseRepetition == 3);
}

TEST_CASE("a parameter of a prefab where a record holds a choice, a flag or a number stays text, not read as the word it stands in for") {
	std::string const track{"node -1 0 t_(p1) track normal 100 1.435 0.25 20 25 0 "};
	// the environment, a choice
	CHECK_FALSE(refused(TrackType(), track + "(p2) unvis " + path + " endtrack").empty());
	// vis or unvis: the game takes any word but vis for unvis, the include may put vis in its place
	CHECK_FALSE(refused(TrackType(), track + "flat (p2) " + path + " endtrack").empty());
	// a number, which the game reads as 0 as it stands
	CHECK_FALSE(refused(TrackType(), "node -1 0 t1 track normal (p2) 1.435 0.25 20 25 0 flat unvis " + path + " endtrack").empty());
	CHECK_FALSE(refused(TrackType(), track + "flat unvis " + path + " velocity (p3) endtrack").empty());
	// an attribute the game passes over as it stands
	CHECK_FALSE(refused(TrackType(), track + "flat unvis " + path + " (p3) 40 endtrack").empty());
	std::string const span{"node -1 0 Span_1 traction Zasilacz_1 3000 1000 0.01 cu 1.5 0 0 5.6 0 0 5.6 50 0 7 0 0 7 50 1.4 5 2 0 "};
	// the flag of a visible span
	CHECK_FALSE(refused(TractionType(), span + "(p1) endtraction").empty());
	// the end of a rope2, a choice, and an entry the game passes over as it stands
	CHECK_FALSE(refused(TractionType(), span + "vis rope2 (p1) 1 7.5 50 endtraction").empty());
	CHECK_FALSE(refused(TractionType(), span + "vis noy (p1) endtraction").empty());
	// the mode of a power source, a choice the game passes over as it stands
	CHECK_FALSE(refused(PowerSourceType(), "node -1 0 z2 tractionpowersource 10 0 -5 3000 0 0.2 4000 1 3 60 (p1) end").empty());
	// in a name the parameter is a part of the word, which a record holds as it is
	static_cast<void>(made(TrackType(), track + "flat unvis " + path + " endtrack"));
	static_cast<void>(made(TractionType(), span + "vis parallel Span_(p1) endtraction"));
}

// the statements of a template as the definitions of the prefabs read them into records: each (pN) as its sentinel
std::string sentinels(std::string text) {
	for (std::uint32_t number = 1; number < 10; ++number) {
		auto const name{std::format("(p{})", number)};
		auto place{text.find(name)};
		while (place != std::string::npos) {
			text.replace(place, name.size(), world_source_record::SentinelWord(number));
			place = text.find(name, place);
		}
	}
	return text;
}

// the record of a statement of a template, its parameters as sentinels: checked, its statement (the text of parameters as (pN)) with
// the sentinels again makes the same record, and its fields read back the same
world_source_record::Record madeOfTemplate(world_source_record::Type const &Type, std::string const &Statement) {
	world_source_checks::Register();
	world_source_record::Record record;
	auto const failure{world_source_record::Make(Type, sentinels(Statement), "", record)};
	INFO(Statement);
	INFO(failure);
	REQUIRE(failure.empty());
	CHECK(world_source_record::Check(record).empty());
	world_source_record::Record remade;
	REQUIRE(world_source_record::Make(Type, sentinels(world_source_record::Statement(record)), "", remade).empty());
	CHECK(remade == record);
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, record);
	world_source_binary::FieldReader reader{fields.Bytes()};
	world_source_record::Record read;
	REQUIRE(world_source_record::Read(reader, read).empty());
	CHECK(read == record);
	return record;
}

TEST_CASE("a template's track, span and power source with sentinels become records holding them where a slot can be") {
	using world_source_record::Parameter;
	using world_source_record::TextTemplate;
	// a sentinel alone in a number, a name, a text: the number or the word it is, which the definition makes a slot
	auto const track{madeOfTemplate(TrackType(), "node -1 0 t_(p1) track normal (p2) 1.435 0.25 20 25 0 flat vis (p3) 4 none 0.2 0.5 1.1 "
	                                                 "-(p4) 0 0 0 0 0 0 0 0 0 0 100 0 0 0 velocity (p5) event1 ev_(p6) endtrack")};
	CHECK(track.values[2].items.front() == world_source_record::Scalar{std::string{"t_-987600001"}});
	CHECK(track.values[3].items.front() == world_source_record::Scalar{-987600002.0});
	// a number put together of a parameter and words: its text of parameters, written as the template has it
	auto const &start{track.values[11].groups.front()[0]};
	CHECK(start.items.front() == world_source_record::Scalar{TextTemplate{{std::string{"-"}, Parameter{4}}}});
	CHECK(world_source_record::Statement(track).find(" -(p4) 0 0 ") != std::string::npos);
	auto const span{madeOfTemplate(TractionType(), "node -1 0 Span_(p1) traction (p2) 3000 (p3) 0.01 cu 1.5 0 0 5.6 0 0 5.6 50 0 7 0 0 7 50 1.4 5 2 -(p4) "
	                                                "vis parallel Span_(p5) tension (p6) 1200 endtraction")};
	CHECK(span.values[17].items.front() == world_source_record::Scalar{TextTemplate{{std::string{"-"}, Parameter{4}}}});
	static_cast<void>(madeOfTemplate(PowerSourceType(), "node -1 0 z_(p1) tractionpowersource 10 0 -5 (p2) 0 0.2 (p3) 1 3 60 recuperation end"));
}

TEST_CASE("a sentinel of a template where a record holds a choice or a flag, or among the words the game passes over, stays text") {
	std::string const track{"node -1 0 t_(p1) track normal 100 1.435 0.25 20 25 0 "};
	CHECK(refused(TrackType(), sentinels(track + "flat (p2) " + path + " endtrack"))
	      == "a parameter of a prefab where the game reads whether it is visible, which its record holds as a flag");
	CHECK_FALSE(refused(TrackType(), sentinels(track + "(p2) unvis " + path + " endtrack")).empty());
	CHECK_FALSE(refused(TrackType(), sentinels(track + "flat unvis " + path + " (p3) 40 endtrack")).empty());
	std::string const span{"node -1 0 Span_1 traction Zasilacz_1 3000 1000 0.01 cu 1.5 0 0 5.6 0 0 5.6 50 0 7 0 0 7 50 1.4 5 2 0 "};
	CHECK(refused(TractionType(), sentinels(span + "(p1) endtraction"))
	      == "a parameter of a prefab where the game reads whether it is visible, which its record holds as a flag");
	CHECK_FALSE(refused(TractionType(), sentinels(span + "vis rope2 (p1) 1 7.5 50 endtraction")).empty());
	CHECK_FALSE(refused(PowerSourceType(), sentinels("node -1 0 z2 tractionpowersource 10 0 -5 3000 0 0.2 4000 1 3 60 (p1) end")).empty());
}

TEST_CASE("a word of a track or a span the game reads as a number is written as that number, the word in a comment ahead") {
	world_source_checks::Register();
	world_source_record::Record record;
	std::vector<std::pair<std::string, std::string>> replaced;
	// calkowo_v2/v2_drogi.scm: a width written "undefined", which the game reads as 0
	REQUIRE(world_source_record::Make(TrackType(), "node 800 0 d track road 100 undefined 0.85 -1 15 0 flat unvis " + path + " endtrack", "", record, nullptr,
	                                  nullptr, &replaced)
	            .empty());
	CHECK(replaced == std::vector<std::pair<std::string, std::string>>{{"undefined", "0"}});
	CHECK(record.lead.find("undefined (read as 0)") != std::string::npos);
	replaced.clear();
	REQUIRE(world_source_record::Make(TractionType(),
	                                  "node -1 0 Span_1 traction Zasilacz_1 3000 1000 0.01 cu undefined 0 0 5.6 0 0 5.6 50 0 7 0 0 7 50 1.4 5 2 0 vis endtraction",
	                                  "", record, nullptr, nullptr, &replaced)
	            .empty());
	CHECK(replaced == std::vector<std::pair<std::string, std::string>>{{"undefined", "0"}});
	// * and none are the usual way to write nothing, not a mistake
	replaced.clear();
	REQUIRE(world_source_record::Make(TrackType(), "node 800 0 d track road 100 * 0.85 -1 15 0 flat unvis " + path + " endtrack", "", record, nullptr, nullptr,
	                                  &replaced)
	            .empty());
	CHECK(replaced.empty());
}

TEST_CASE("a number of a track written with an exponent becomes the number the game reads, in its fixed form") {
	// linia053/tory-s3.scm and many more: a control vector of an exponent, which the record writes in its fixed form
	auto const record{made(TrackType(), "node 1000 0 none track normal 0.0 1.435 0.25 35.0 20 0 flat vis\n rail_screw_used1 4 tpb-old2 0.2 0.5 1.1\n"
	                                    "-52.9962 0.2 704.854 0.0 //point 1\n-7.62939e-005 0.0 0.666809 //control vector 1\n"
	                                    "7.62939e-005 0.0 -0.666809 //control vector 2\n-52.9962 0.2 706.854 0.0 //point 2\n0\nendtrack")};
	CHECK(world_source_record::Statement(record).find(" -0.0000762939 0 0.666809 0.0000762939 ") != std::string::npos);
	// where the game reads a whole number, the number of an exponent is read otherwise than its value: it stays text
	CHECK_FALSE(refused(TrackType(), "node -1 0 t1 track normal 100 1.435 0.25 20 2e1 0 flat unvis " + path + " endtrack").empty());
}

TEST_CASE("an end of a blend the track hasn't is the game's error in the log, as it was, not a reason to keep the statement text") {
	static_cast<void>(made(TrackType(), "node -1 0 t1 track normal 100 1.435 0.25 20 25 0 flat unvis " + path + " blend 5 2 endtrack"));
}

TEST_CASE("a profile of the rails is read from its text as before, and its file of the binary form gives back the same points") {
	std::string const text{"// S49\n{\n    {{ 0.0975, -0.1490}, { 1.000,  0.000}, {0.00}},\n    {{-0.0275, -0.1490}, {-0.707,  0.707}, {1.00}},\n}\n"
	                       "{\n    {{ 0.0080, -0.1403}, { 1.000,  0.000}, {0.00}},\n    {{-0.0001, -0.0398}, { 1.000,  0.000}, {1.00}},\n}\n"};
	cParser input{text, cParser::buffer_TEXT};
	auto const points{rail_profile::ReadText(input)};
	REQUIRE(points.size() == 4);
	CHECK(points[0].x == doctest::Approx(0.0975));
	CHECK(points[1].normalX == doctest::Approx(-0.707));
	CHECK(points[3].u == doctest::Approx(1.0));
	// the text of the points reads back to the very same floats
	cParser again{rail_profile::Text(points), cParser::buffer_TEXT};
	CHECK(rail_profile::ReadText(again) == points);
	// the record of the points, as the game reads the five numbers of each
	auto const record{made(RailProfileType(), rail_profile::Text(points))};
	std::vector<rail_profile::Point> fromRecord;
	REQUIRE(rail_profile::PointsOf(record, fromRecord).empty());
	CHECK(fromRecord == points);
	CHECK_FALSE(refused(RailProfileType(), "0 0 1 0 0 0.1 0 1 0").empty());
	// the file of the binary form
	auto const bytes{rail_profile::Pack(points)};
	std::vector<rail_profile::Point> unpacked;
	REQUIRE(rail_profile::Unpack(bytes, unpacked).empty());
	CHECK(unpacked == points);
	CHECK(rail_profile::Pack(unpacked) == bytes);
	CHECK_FALSE(rail_profile::Unpack(bytes.substr(0, bytes.size() - 1), unpacked).empty());
	CHECK(rail_profile::StoredName("scenery/", "s49") == "scenery/source/railprofiles/railprofile_s49.eu07");
}

TEST_CASE("a record of a profile of the rails in a region file is refused, its statement being bare numbers") {
	test::scratch_folder const folder{"world_source_rail_profile_region"};
	std::string const cell{"node -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell"};
	auto region{test::written_region(folder, cell + "\n")};
	// the record of the memory cell swapped for one of a profile
	auto const bytesOf{[](world_source_record::Record const &Record) {
		world_source_binary::FieldWriter writer;
		world_source_record::Write(writer, Record);
		return std::string{writer.Bytes()};
	}};
	auto const cellBytes{bytesOf(made(world_source_events::MemoryCellType(), cell))};
	auto const at{region.fields.find(cellBytes)};
	REQUIRE(at != std::string::npos);
	region.fields.replace(at, cellBytes.size(), bytesOf(made(RailProfileType(), "0 0 1 0 0 0.1 0 1 0 0.5")));
	auto const bytes{world_source_binary::Pack(world_source_binary::region_type, {region.fields}, region.version)};
	static_cast<void>(folder.write("package/logic/package.eu07", bytes));
	std::string text;
	CHECK(world_source::read(folder.path("package"), text).find("a record of rail profile, which is no statement") != std::string::npos);
}

TEST_CASE("a record of a profile of the rails in a stored scenario is refused too") {
	test::scratch_folder const folder{"world_source_rail_profile_scenario"};
	std::string const cell{"node -1 0 c1 memcell 0 0 0 t 1 2 none endmemcell"};
	world_source_checks::Register();
	world_source::write_counts counts;
	auto const stored{folder.path("source/files/main.scn.eu07")};
	world_source_record::MakeRecords(true);
	auto const written{world_source::StoreScenario(stored, "main.scn", "FirstInit\n" + cell + "\n", {}, counts, world_source::StoredRecords::made)};
	world_source_record::MakeRecords(false);
	static_cast<void>(world_source_record::TakeCensus());
	REQUIRE(written.empty());
	std::string packed;
	REQUIRE(world_source::ReadBytes(stored, packed));
	std::string fields;
	std::uint32_t version{0};
	REQUIRE(world_source_binary::Unpack(packed, world_source_binary::scenario_type, fields, &version).empty());
	auto const bytesOf{[](world_source_record::Record const &Record) {
		world_source_binary::FieldWriter writer;
		world_source_record::Write(writer, Record);
		return std::string{writer.Bytes()};
	}};
	auto const profileBytes{bytesOf(made(RailProfileType(), "0 0 1 0 0 0.1 0 1 0 0.5"))};
	std::string text;
	REQUIRE(world_source::ReadStoredFile(stored, text));
	// the parts written again, the record of the memory cell swapped for one of a profile
	world_source_binary::FieldReader reader{fields};
	world_source_binary::FieldWriter again;
	again.Text(reader.Text());
	auto const count{reader.U64()};
	again.U64(count);
	// the record of the memory cell, the last record part (2): one of a profile in its place, with no line ends
	std::vector<std::pair<std::uint8_t, std::string>> parts;
	for (std::uint64_t index = 0; index < count; ++index) {
		auto const kind{reader.U8()};
		parts.emplace_back(kind, reader.Text());
	}
	REQUIRE(std::ranges::count_if(parts, [](auto const &Part) { return Part.first == 2; }) == 2);
	auto const last{std::ranges::find_if(parts.rbegin(), parts.rend(), [](auto const &Part) { return Part.first == 2; })};
	world_source_binary::FieldWriter value;
	value.Bytes() = profileBytes;
	value.U32(0);
	last->second = value.Bytes();
	for (auto const &[kind, bytes] : parts) {
		again.U8(kind);
		again.Text(bytes);
	}
	REQUIRE(reader.Done());
	static_cast<void>(folder.write("source/files/main.scn.eu07", world_source_binary::Pack(world_source_binary::scenario_type, {again.Bytes()}, version)));
	CHECK_FALSE(world_source::ReadStoredFile(stored, text));
}

namespace {

std::string const sweep_piece{"piece -96711.46 0.3 -24495.8 0 0 0 0 0 0 0 -96729.46 0.3 -24464.6 0 0"};
std::string const point_model{"model przytorowe/etcs_balisa none offset 0 -0.17 0 rotation 0 0 -0 scale 1 1 1 endmodel"};

} // namespace

TEST_CASE("a sweep becomes a record with every property in its order, which gives back a statement the game reads as the one written") {
	using world_source_tracks::SweepType;
	std::vector<std::string> const statements{
	    "node -1 0 sweep_1 sweep mieszkalne/kamienicapom.t3d mieszkalne/kamienicapom_tex1 mode bend range 30.4663 52.933 offset 11.0909 -0.300244 noface\n" +
	        sweep_piece + "\n" + sweep_piece + "\nendsweep",
	    "node -1 0 sweep_8 sweep eng/wiadukt.t3d none mode bend range 31.9355 68.0624 offset 2.76 0.24184 axis x flip noface anchor point edge point 0 0 0 " +
	        sweep_piece + " endsweep",
	    "node 500 0 Sweep_3 sweep Eng/Most.t3d none mode Repeat step 12.5 axis z mirror tilt widen platform scale 1.59 1.15 1 anchor near top " + sweep_piece +
	        " endsweep",
	    "node -1 0 s4 sweep szablony/plot.inc none parameters 3 A (p1) none " + sweep_piece + " endsweep",
	    "node -1 0 s5 sweep szablony/plot.inc none parameters 0 endsweep"};
	for (auto const &statement : statements)
		static_cast<void>(made(SweepType(), statement));
	// a word the game passes over is left out, and stays in a comment ahead
	auto const record{made(SweepType(), "node -1 0 s sweep m.t3d none strange mode bend " + sweep_piece + " endsweep")};
	CHECK(world_source_record::Statement(record).starts_with("// words of the statement which the game reads to no effect, left out of its record: strange\n"));
}

TEST_CASE("a sweep the game reads otherwise than its record would stays text") {
	using world_source_tracks::SweepType;
	// a word of a choice the game reads as another (a mode other than repeat is bend, an anchor it doesn't know the origin)
	CHECK_FALSE(refused(SweepType(), "node -1 0 s sweep m.t3d none mode wave " + sweep_piece + " endsweep").empty());
	CHECK_FALSE(refused(SweepType(), "node -1 0 s sweep m.t3d none anchor left top " + sweep_piece + " endsweep").empty());
	CHECK_FALSE(refused(SweepType(), "node -1 0 s sweep m.t3d none axis y endsweep").empty());
	CHECK_FALSE(refused(SweepType(), "node -1 0 s sweep m.t3d none parameters two a b endsweep").empty());
	// a value missing: the game reads endsweep for it, and the words after the statement
	CHECK_FALSE(refused(SweepType(), "node -1 0 s sweep m.t3d none range 5 endsweep").empty());
	CHECK_FALSE(refused(SweepType(), "node -1 0 s sweep m.t3d none piece 0 0 0 endsweep").empty());
}

TEST_CASE("a sweep is read by the loader's own reading, which its check shares") {
	cParser parser{"Eng/Most.T3D none mode repeat step 12.5 axis x flip noface strange anchor point edge point 1 2 3 scale 2 1 1 parameters 2 A b range 1 -1 offset 2 0.3 " +
	                   sweep_piece + " endsweep",
	               cParser::buffer_TEXT};
	sweep_reading::Statement read;
	REQUIRE(sweep_reading::Read(parser, read));
	CHECK(read.model == "eng/most.t3d");
	CHECK_FALSE(read.bend);
	CHECK(read.step == 12.5);
	CHECK(read.alongX);
	CHECK(read.flip);
	CHECK_FALSE(read.face);
	CHECK(read.sideAnchor == 4);
	CHECK(read.heightAnchor == 3);
	CHECK(read.point == glm::dvec3{1.0, 2.0, 3.0});
	CHECK(read.scale == glm::dvec3{2.0, 1.0, 1.0});
	CHECK(read.parameters == std::vector<std::string>{"A", "b"});
	CHECK(read.from == 1.0);
	CHECK(read.to == -1.0);
	CHECK(read.lateral == 2.0);
	CHECK(read.height == 0.3);
	REQUIRE(read.pieces.size() == 1);
	CHECK(read.pieces.front().end == glm::dvec3{-96729.46, 0.3, -24464.6});
	CHECK(read.unknown == std::vector<std::string>{"strange"});
	cParser cut{"m none mode", cParser::buffer_TEXT};
	CHECK_FALSE(sweep_reading::Read(cut, read));
}

TEST_CASE("a point of the train protection becomes a record with every property in its order") {
	using world_source_tracks::TrackPointType;
	std::vector const statements{
	    "node -1 0 etcs_40 trackpoint -74361.2 0.38 -1799.15 track tor_kz229 facing against system etcs kind signal signal kz_r data release 20 data overlap 100 " +
	        point_model + " endtrackpoint",
	    "node -1 0 etcs_44 trackpoint -75968.93801652893 0.38 -1604.293223140496 track 2tor_kz053 facing along system etcs kind signal signal 2807 data condition "
	    "main_switch_off:622:211 data text W18 " +
	        point_model + " endtrackpoint",
	    std::string{"node -1 0 Shp_1 trackpoint 10 0 5 track none facing both system shp memcell Cell_1 event ev_a eventalong ev_b eventagainst none eventif read "
	                "model pkp/rezonator.t3d none endmodel endtrackpoint"},
	    std::string{"node -1 0 p trackpoint 0 0 0 eventif any endtrackpoint"}};
	for (auto const &statement : statements)
		static_cast<void>(made(TrackPointType(), statement));
	auto const references{world_source_record::References(made(TrackPointType(), "node -1 0 p trackpoint 0 0 0 track t1 memcell c1 event e1 endtrackpoint"))};
	for (auto const &[refers, name] : std::vector<std::pair<std::string_view, std::string>>{{"track", "t1"}, {"memory cell", "c1"}, {"event", "e1"}})
		CHECK(std::ranges::find(references, std::pair{refers, name}) != references.end());
	// the words the game passes over, of the point and of its model, are left out
	auto const record{made(TrackPointType(), "node -1 0 p trackpoint 0 0 0 strange model m.t3d none tilt offset 1 2 3 endmodel endtrackpoint")};
	CHECK(world_source_record::Statement(record).ends_with("\nnode -1 0 p trackpoint 0 0 0 model m.t3d none offset 1 2 3 endmodel endtrackpoint"));
}

TEST_CASE("a point of the train protection the game reads otherwise than its record would stays text") {
	using world_source_tracks::TrackPointType;
	// a model the end of the point closes, without its endmodel
	CHECK_FALSE(refused(TrackPointType(), "node -1 0 p trackpoint 0 0 0 model m.t3d none offset 1 2 3 endtrackpoint").empty());
	// a facing or a condition of the events the game doesn't know, which it reads as the default
	CHECK_FALSE(refused(TrackPointType(), "node -1 0 p trackpoint 0 0 0 facing sideways endtrackpoint").empty());
	CHECK_FALSE(refused(TrackPointType(), "node -1 0 p trackpoint 0 0 0 eventif never endtrackpoint").empty());
	// a value missing: the game reads endtrackpoint for it
	CHECK_FALSE(refused(TrackPointType(), "node -1 0 p trackpoint 0 0 0 data key endtrackpoint").empty());
	CHECK_FALSE(refused(TrackPointType(), "node -1 0 p trackpoint 0 0 endtrackpoint").empty());
	// without its endtrackpoint the point reads on through the statements after it to the end of the next point: they stay text, not
	// words of a record. event, a property of the point, is no such word
	auto const track{"node -1 0 t track normal 0 1.435 0.25 20 25 0 flat unvis " + path + " endtrack"};
	CHECK(refused(TrackPointType(), "node -1 0 p1 trackpoint 0 0 0 track t1 " + track + " node -1 0 p2 trackpoint 0 0 0 event e1 endtrackpoint")
	      == "a word which begins or ends another statement inside it: its end word is missing");
	world_source_checks::Register();
	auto const text{"node -1 0 p1 trackpoint 0 0 0 track t1\n" + track + "\nnode -1 0 p2 trackpoint 0 0 0 event e1 endtrackpoint\n"};
	auto const pieces{world_source_record::RecordPieces(text)};
	CHECK(std::ranges::none_of(pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value(); }));
	CHECK(world_source_record::Text(pieces) == text);
	static_cast<void>(world_source_record::TakeCensus());
}

TEST_CASE("sweeps and points of the train protection among other statements are records, and so is what follows them") {
	world_source_checks::Register();
	auto const text{"node -1 0 s sweep m.t3d none mode bend\n" + sweep_piece + "\nendsweep\nnode -1 0 p trackpoint 0 0 0 track t1 " + point_model +
	                " endtrackpoint\nnode -1 0 m memcell 0 0 0 a 0 0 none endmemcell\n"};
	auto const pieces{world_source_record::RecordPieces(text)};
	CHECK(std::ranges::count_if(pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value(); }) == 3);
	CHECK(world_source_record::Text(pieces) == text);
	static_cast<void>(world_source_record::TakeCensus());
}

TEST_CASE("a stored file written by a build without the types of the sweeps and the points holds them as text, and reads as it did") {
	// as such a build wrote it: the sweep and the point text pieces, the memory cell after them a record
	auto const sweep{"node -1 0 s sweep m.t3d none mode bend\n" + sweep_piece + "\nendsweep\n"};
	auto const point{"node -1 0 p trackpoint 0 0 0 track t1 " + point_model + " endtrackpoint\n"};
	auto const cell{made(world_source_events::MemoryCellType(), "node -1 0 m memcell 0 0 0 a 0 0 none endmemcell")};
	world_source_binary::FieldWriter head;
	head.Text("a.inc");
	head.U64(4);
	for (auto const &text : {sweep, point}) {
		head.U8(0);
		head.Text(text);
	}
	head.U8(world_source_record::record_piece);
	world_source_record::Write(head, cell);
	head.U8(0);
	head.Text("\n");
	auto const packed{world_source_binary::Pack(world_source_binary::file_type, {head.Bytes()}, world_source_binary::record_version)};
	std::string name;
	std::string bytes;
	REQUIRE(world_source::UnpackStoredFile(packed, name, bytes).empty());
	CHECK(name == "a.inc");
	CHECK(bytes == sweep + point + world_source_record::Statement(cell) + "\n");
}

namespace {

std::string const conductor{"conductor AsXSn-4x25 diameter 22.5 mass 400 cores 4 section 25 modulus 60000 expansion 0.000023 stress 20 temperature -5 load 1.5"};

} // namespace

TEST_CASE("a power line and a pole become records with every part in its order, a broken one the game reads to its end too") {
	using world_source_tracks::PowerLineType;
	using world_source_tracks::PowerPoleType;
	static_cast<void>(made(PowerLineType(), "node -1 0 Linia_1 powerline " + conductor +
	                                            " colour 40 40.5 300 point 0 6 0 pole Slup_1 point 30 6.5 2 ANCHOR point 60 6 4 Pole p3 anchor endpowerline"));
	static_cast<void>(made(PowerLineType(), "node 500 0 l2 powerline Conductor X diameter 10 point 0 0 0 endpowerline"));
	static_cast<void>(made(PowerPoleType(), "node -1 0 Slup_1 powerpole 100.5 0 -20.25 45 family spun code ZN-10 depth 1.8 fitting clamp ES1500 lamp W-1 LED_50 "
	                                        "90 tilt 5 roll -2 turn 3 lamp W-1 LED_50 270 material Concrete.dds lean 1.5 -0.5 lights 3 endpowerpole"));
	static_cast<void>(made(PowerPoleType(), "node -1 0 p2 powerpole 0 0 0 0 Family Steel code S1 model models/old.t3d fitting CrossArm C1 endpowerpole"));
	static_cast<void>(made(PowerPoleType(), "node -1 0 p3 powerpole 0 0 0 0 family zn endpowerpole"));
	static_cast<void>(made(PowerPoleType(), "node -1 0 p4 powerpole 0 0 0 0 family lattice code B2 endpowerpole"));
}

TEST_CASE("a power line or a pole whose reading the game gives up at a part stays text") {
	using world_source_tracks::PowerLineType;
	using world_source_tracks::PowerPoleType;
	// a part the game doesn't know, a word of a choice it doesn't take, a word it reads as no number, a value missing
	CHECK_FALSE(refused(PowerPoleType(), "node -1 0 p powerpole 0 0 0 0 code a strange endpowerpole").empty());
	CHECK_FALSE(refused(PowerPoleType(), "node -1 0 p powerpole 0 0 0 0 family wood code a endpowerpole").empty());
	CHECK_FALSE(refused(PowerPoleType(), "node -1 0 p powerpole 0 0 0 0 code a depth deep endpowerpole").empty());
	CHECK_FALSE(refused(PowerPoleType(), "node -1 0 p powerpole 0 0 0 endpowerpole").empty());
	CHECK_FALSE(refused(PowerPoleType(), "node -1 0 p powerpole 0 0 0 0 code a lamp arm lum endpowerpole").empty());
	CHECK_FALSE(refused(PowerLineType(), "node -1 0 l powerline point 0 0 x endpowerline").empty());
	CHECK_FALSE(refused(PowerLineType(), "node -1 0 l powerline point 0 0 0 pole endpowerline").empty());
	CHECK_FALSE(refused(PowerLineType(), "node -1 0 l powerline conductor c diameter ten endpowerline").empty());
}

TEST_CASE("a point of the roads of each kind becomes a record with its properties and its vehicles in their order") {
	using world_source_tracks::RoadPointType;
	static_cast<void>(made(RoadPointType(), "node -1 0 Przejazd_1 crossing 10.5 0 -3 clearance 7.5 warning 900 stoplines No memcell Cell_1 endcrossing"));
	static_cast<void>(made(RoadPointType(), "node -1 0 sp1 spawn 0 0 0 interval 15 variation 0.3 velocity 60 count 4 node -1 0 car1 dynamic Cars/Osobowe skin1 "
	                                        "Fiat126p 0 0 nobody 0 0 enddynamic copies 2 NODE -1 0 car2 dynamic cars/dostawcze none Zuk 0 0 nobody 0 5 Paleta "
	                                        "enddynamic endspawn"));
	static_cast<void>(made(RoadPointType(), "node -1 0 dsp despawn 1 2 3 radius 3.5 enddespawn"));
	static_cast<void>(made(RoadPointType(), "node -1 0 cw crosswalk 1 2 3 length 6 endcrosswalk"));
	// a word the game passes over with an error in the log is left out
	auto const record{made(RoadPointType(), "node -1 0 c crossing 0 0 0 strange clearance 7 endcrossing")};
	CHECK(world_source_record::Statement(record).starts_with("// words of the statement which the game reads to no effect, left out of its record: strange\n"));
}

TEST_CASE("a point of the roads the game reads otherwise than its record would stays text") {
	using world_source_tracks::RoadPointType;
	// a node which isn't a vehicle, a vehicle without its enddynamic, a value missing
	CHECK_FALSE(refused(RoadPointType(), "node -1 0 s spawn 0 0 0 node -1 0 m model a.t3d none enddynamic endspawn").empty());
	CHECK_FALSE(refused(RoadPointType(), "node -1 0 s spawn 0 0 0 node -1 0 c dynamic a b c 0 0 endspawn").empty());
	CHECK_FALSE(refused(RoadPointType(), "node -1 0 c crossing 0 0 0 clearance endcrossing").empty());
	CHECK_FALSE(refused(RoadPointType(), "node -1 0 c crossing 0 0 endcrossing").empty());
	// without its endcrossing the point reads on through the statements after it to the end of the next one: they stay text
	CHECK(refused(RoadPointType(), "node -1 0 c1 crossing 0 0 0 clearance 7 event e1 multiple 0 none endevent node -1 0 c2 crossing 0 0 0 endcrossing")
	      == "a word which begins or ends another statement inside it: its end word is missing");
}

TEST_CASE("a junction becomes a record with its arms and its properties in their order") {
	using world_source_tracks::JunctionType;
	static_cast<void>(made(JunctionType(), "node -1 0 Skrzyzowanie_1 junction 10 0 20 arm 10 0 30 0 1 2 1 3.5 arm 20 0 20 1 0 1 1 3.25 arm 0 0 20 -1 0 2 2 3.5 surface Asfalt/Dark "
	                                       "texlength 5 texangle 30 markings White side sidewalk 2.5 chodnik kerb 0.12 slope 1 0.4 kerbs 0.15 Kraweznik stopline 1 priority 2 main "
	                                       "crosswalk 3 4 cornerbank 1 1.5 0.3 2 0.4 bankmaterial trawa median island wysepka armmedian 1 0.5 turns 1 1 ls velocity 40 friction 0.8 "
	                                       "environment flat signs lights 25 endjunction"));
	static_cast<void>(made(JunctionType(), "node 500 0 j2 junction 0 0 0 endjunction"));
	// a word the game passes over with an error in the log is left out
	auto const record{made(JunctionType(), "node -1 0 j junction 0 0 0 strange velocity 30 endjunction")};
	CHECK(world_source_record::Statement(record).starts_with("// words of the statement which the game reads to no effect, left out of its record: strange\n"));
	// a value missing: the game reads endjunction for it, and the words after the statement
	CHECK_FALSE(refused(JunctionType(), "node -1 0 j junction 0 0 0 arm 1 2 3 endjunction").empty());
	CHECK_FALSE(refused(JunctionType(), "node -1 0 j junction 0 0 endjunction").empty());
}

TEST_CASE("a road becomes a record with its axis and its properties in their order") {
	using world_source_tracks::RoadType;
	static_cast<void>(made(RoadType(), "node 600 0 Droga_1 road 0 0 0 0 0 0 0 0 0 0 100 0 0 0 0 lanes 2 1 lanesto 1 1 width 3.25 velocity 50 taper 1 0.8 lane f1 velocity 40 "
	                                   "change f1 b1 none surface Asfalt/Dark surfacetype paved texlength 5 texangle 15 side both sidewalk 2 chodnik kerb 0.12 slope 1 0.4 "
	                                   "markings white friction 0.8 environment flat weight 50 median island 1 1.5 wysepka medianround 2 2 kerbs left 0.15 kraweznik "
	                                   "bank right 1 0.5 1 0.5 bankmaterial trawa roundabout crossing rough 0.02 6 barrier L:steel:0.5:0:100:end:2:end:2:metal endroad"));
	static_cast<void>(made(RoadType(), "node -1 0 r2 road 0 0 0 0 0 0 0 0 0 0 10 0 0 0 0 endroad"));
	// a word the game passes over with an error in the log is left out
	auto const record{made(RoadType(), "node -1 0 r road 0 0 0 0 0 0 0 0 0 0 10 0 0 0 0 strange lanes 1 1 endroad")};
	CHECK(world_source_record::Statement(record).starts_with("// words of the statement which the game reads to no effect, left out of its record: strange\n"));
	// the axis short of its numbers, a value missing
	CHECK_FALSE(refused(RoadType(), "node -1 0 r road 0 0 0 0 0 0 0 endroad").empty());
	CHECK_FALSE(refused(RoadType(), "node -1 0 r road 0 0 0 0 0 0 0 0 0 0 10 0 0 0 0 lanes 1 endroad").empty());
}
