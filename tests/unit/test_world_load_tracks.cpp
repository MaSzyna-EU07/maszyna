#include "stdafx.h"
#include "doctest.h"
#include "world_source_records.h"

#include "utilities/parser.h"
#include "world/worldload.h"
#include "world/worldloadtracks.h"
#include "world/worldsourcecatenary.h"
#include "world/worldsourcescenery.h"
#include "world/worldsourcetracks.h"

#include <array>
#include <string>
#include <string_view>
#include <vector>

// the records of the tracks, the spans, the power sources, the sweeps, the points of the train protection, the isolated circuits and the
// catenary read for the load from records (world/worldloadtracks.h) give what the game's reader reads of the statement of the record:
// the same values, which the loader makes the same object of (state_serializer::LoadTrack() and the rest)

namespace {

using world_source_record::Record;

std::string const path{"0 0 0 0 0 0 0 0 0 0 0 100 0 0 0"};
std::string const curve{"10.5 1.25 -3 2.5 0 0 33.3 0 0 -33.3 20 1.5 97 0 300"};
std::string const piece{"piece -96711.46 0.3 -24495.8 0 0 0 0 0 0 0 -96729.46 0.3 -24464.6 0 0"};
std::string const point_model{"model Przytorowe/ETCS_balisa none offset 0 -0.17 0 rotation 0 0 -0 scale 1 1 1 endmodel"};

// the bytes of the values of the record, as a region file holds them
std::string valuesOf(Record const &record) {
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, record);
	auto const bytes{fields.Bytes()};
	world_source_binary::FieldReader reader{bytes};
	static_cast<void>(reader.U32());
	static_cast<void>(reader.U32());
	static_cast<void>(reader.U32());
	static_cast<void>(reader.Text());
	return std::string{reader.Text()};
}

// the parser of the statement of the record, past the head of its node as deserialize_node() reads it
struct text_read {
	explicit text_read(Record const &record) : parser{world_source_record::Statement(record), cParser::buffer_TEXT} {
		parser.getTokens(5);
		std::string word;
		parser >> word >> head.rangeMax >> head.rangeMin >> head.name >> word;
		if (head.name == "none")
			head.name.clear();
	}
	cParser parser;
	world_load::NodeHead head;
};

void sameHead(world_load::NodeHead const &read, world_load::NodeHead const &text) {
	CHECK(read.rangeMax == text.rangeMax);
	CHECK(read.rangeMin == text.rangeMin);
	CHECK(read.name == text.name);
}

} // namespace

TEST_CASE("a track read from its record is the track the game reads of its statement, with every attribute") {
	std::vector<std::string> const statements{
	    "node -1 0 Track_1 track normal 100 1.435 0.25 20 25 0 flat vis Rail_Screw.dds 4 TpB-New.dds 0.2 0.5 1.1 " + path + " endtrack",
	    "node 1500.5 0.1 t2 track normal 100.3 1.435 0.15 20 25 0 Mountains unvis " + curve + " velocity 80.5 endtrack",
	    "node -1 0 sw1 track switch 0 1.435 0.25 15 2 0 flat vis rail 4 ballast 0.2 0.5 1.1 " + path + ' ' + curve +
	        " velocity 40 velocitystraight 100.1 trackbed SW/bed.dds frogs movablenose blades 7.5 0.16 endtrack",
	    "node -1 0 cross1 track cross 0 6 0.5 -1 20 0 flat vis asfalt 10 pobocze 0.2 0.5 1 " + path + ' ' + curve + " endtrack",
	    "node -1 0 none track tributary 0 20 0.5 -1 20 0 flat vis woda 10 brzeg 0.5 2 1 " + path + ' ' + curve + " endtrack",
	    "node 800 0 emi_droga18b track road 100.0 undefined 0.85 -1 15 0 Flat vis roadcobblestonegray1 6.0 road-side1 0.2 0.2 0.5 " + path + " endtrack",
	    "node -1 0 t3 track normal 0 1.435 0.25 20 25 128 tunnel unvis " + path +
	        " event0 ev_a event1 Ev_B event2 ev_c eventall0 ev_d eventall1 ev_e eventall2 ev_f isolated Iso_1 isolated iso_2 angle1 0.5"
	        " angle2 -0.5 fouling1 Fouling.t3d fouling2 none overhead 0.3 vradius 2000 railprofile S49 friction Cell_F"
	        " timbermodel Rozjazdy/Timber.e3d None blendrails 1 10 blendballast 2 5.5 blend 3 0.25 uneven 3;A buckle 20 cwr 0"
	        " bufferstop1 Hydraulic bufferstop2 none sleepermodel 0.6 Sleepers/S.e3d none 0.1 0.2 -0.1 -0.05 pieces1 2 " + path + ' ' + curve +
	        " pieces2 1 " + curve + " endtrack"};
	for (auto const &statement : statements) {
		auto const record{test::made(world_source_tracks::TrackType(), statement)};
		auto const bytes{valuesOf(record)};
		world_load::Fields fields{bytes};
		auto const head{world_load::ReadNodeHead(fields)};
		track_reading::Statement read;
		REQUIRE(world_load::ReadTrack(fields, record.form, read));
		CHECK_FALSE(fields.Failed());
		text_read text{record};
		track_reading::Statement written;
		CHECK(track_reading::Read(text.parser, written));
		INFO(statement);
		sameHead(head, text.head);
		read.file = written.file;
		read.line = written.line;
		CHECK(read == written);
	}
}

TEST_CASE("a span read from its record is the span the game reads of its statement, the ends of its second messenger in the origin as it reads them") {
	std::vector<std::string> const statements{
	    "node -1 0 Span_1 traction Zasilacz_1 3000 1000 0.01 Cu 1.5 0 0 5.6 0 0 5.6 50 0 7 0 0 7 50 1.4 5 2 0 vis"
	    " parallel Span_2 type YwsC120-2C rope2 start 1 2 3 rope2 end 4.5 5 6 tension 1000 1200 spread end 0.4 pull 10 60 noy start gap messenger 3 4"
	    " gap contact 1 2 noy endtraction",
	    "node 1000 0 s2 traction none 3000 1000 0.075 al 1 0 0 5.6 0 0 5.6 50 0 7 0 0 7 50 1.4 5 1 0 unvis endtraction"};
	glm::dvec3 const origin{10.0, 0.0, -20.0};
	for (auto const &statement : statements) {
		auto const record{test::made(world_source_tracks::TractionType(), statement)};
		auto const bytes{valuesOf(record)};
		world_load::Fields fields{bytes};
		auto const head{world_load::ReadNodeHead(fields)};
		traction_reading::Statement read;
		std::array<glm::dvec3, 2> rope2{};
		REQUIRE(world_load::ReadTraction(fields, read, rope2));
		CHECK_FALSE(fields.Failed());
		for (std::size_t end = 0; end < rope2.size(); ++end) {
			if (read.tail.rope2set[end])
				read.tail.rope2[end] = traction_tail_detail::Rope2Point(rope2[end], origin);
		}
		text_read text{record};
		traction_reading::Statement written;
		CHECK(traction_reading::Read(text.parser, origin, written));
		INFO(statement);
		sameHead(head, text.head);
		CHECK(read == written);
	}
}

TEST_CASE("a power source read from its record is the power source the game reads of its statement") {
	for (auto const *statement : {"node -1 0 Zasilacz_1 tractionpowersource 0 0 0 3000 0 0.2 4000 1 3 60 end",
	                              "node -1 0 z2 tractionpowersource 10.5 0 -5 3000 50 0.05 4000 1.5 3 60 recuperation end",
	                              "node -1 0 z3 tractionpowersource 10 0 -5 3000 0 0.2 4000 1 3 60 Section some more words end"}) {
		auto const record{test::made(world_source_tracks::PowerSourceType(), statement)};
		auto const bytes{valuesOf(record)};
		world_load::Fields fields{bytes};
		auto const head{world_load::ReadNodeHead(fields)};
		traction_reading::PowerSource read;
		REQUIRE(world_load::ReadPowerSource(fields, read));
		CHECK_FALSE(fields.Failed());
		text_read text{record};
		traction_reading::PowerSource written;
		CHECK(traction_reading::ReadPowerSource(text.parser, written));
		// the word after the numbers is a mode only as recuperation or section; the loader takes any other for a plain source
		if (written.mode != "recuperation" && written.mode != "section")
			written.mode.clear();
		INFO(statement);
		sameHead(head, text.head);
		CHECK(read == written);
	}
}

TEST_CASE("a sweep read from its record is the sweep the game reads of its statement, with every property") {
	std::vector<std::string> const statements{
	    "node -1 0 sweep_1 sweep Mieszkalne/kamienicapom.t3d mieszkalne/kamienicapom_tex1 mode bend range 30.4663 52.933 offset 11.0909 -0.300244 noface\n" +
	        piece + "\n" + piece + "\nendsweep",
	    "node -1 0 sweep_8 sweep eng/wiadukt.t3d none mode bend range 31.9355 68.0624 offset 2.76 0.24184 axis x flip noface anchor point edge point 0.5 1 -2 " +
	        piece + " endsweep",
	    "node 500 0 Sweep_3 sweep Eng/Most.t3d none mode Repeat step 12.5 axis z mirror tilt widen platform scale 1.59 1.15 1 anchor near top " + piece +
	        " endsweep",
	    "node -1 0 s4 sweep szablony/plot.inc none parameters 3 A (p1) None " + piece + " endsweep",
	    "node -1 0 s5 sweep szablony/plot.inc none parameters 0 endsweep"};
	for (auto const &statement : statements) {
		auto const record{test::made(world_source_tracks::SweepType(), statement)};
		auto const bytes{valuesOf(record)};
		world_load::Fields fields{bytes};
		auto const head{world_load::ReadNodeHead(fields)};
		sweep_reading::Statement read;
		REQUIRE(world_load::ReadSweep(fields, read));
		CHECK_FALSE(fields.Failed());
		text_read text{record};
		sweep_reading::Statement written;
		CHECK(sweep_reading::Read(text.parser, written));
		INFO(statement);
		sameHead(head, text.head);
		CHECK(read == written);
	}
}

TEST_CASE("a point of the train protection read from its record is the point the game reads of its statement, what it can't take told alike") {
	std::vector<std::string> const statements{
	    "node -1 0 etcs_40 trackpoint -74361.2 0.38 -1799.15 track tor_kz229 facing against system etcs kind Signal signal kz_r data release 20 data overlap 100 " +
	        point_model + " endtrackpoint",
	    "node -1 0 etcs_44 trackpoint -75968.93801652893 0.38 -1604.293223140496 track 2tor_kz053 facing along system etcs kind signal signal 2807 data Condition "
	    "main_switch_off:622:211 data text W18 " +
	        point_model + " endtrackpoint",
	    "node -1 0 Shp_1 trackpoint 10 0 5 track none facing both system shp memcell Cell_1 event ev_a eventalong ev_b eventagainst none eventif read "
	    "model pkp/rezonator.t3d none endmodel endtrackpoint",
	    "node -1 0 p trackpoint 0 0 0 system Morse eventif any endtrackpoint"};
	for (auto const &statement : statements) {
		auto const record{test::made(world_source_tracks::TrackPointType(), statement)};
		auto const bytes{valuesOf(record)};
		world_load::Fields fields{bytes};
		auto const head{world_load::ReadNodeHead(fields)};
		TrackPointDefinition read;
		std::vector<std::string> problems;
		REQUIRE(world_load::ReadTrackPoint(fields, read, problems));
		CHECK_FALSE(fields.Failed());
		text_read text{record};
		std::vector<std::string> told;
		auto const written{ReadTrackPoint(text.parser, told)};
		INFO(statement);
		sameHead(head, text.head);
		CHECK(read == written);
		CHECK(problems == told);
	}
}

TEST_CASE("an isolated circuit read from its record is the circuit the game reads of its statement") {
	auto const record{test::made(world_source_scenery::IsolatedType(), "isolated Iso_1 Tor_1 tor_2 t3 endisolated")};
	auto const bytes{valuesOf(record)};
	world_load::Fields fields{bytes};
	std::string name;
	std::vector<std::string> tracks;
	REQUIRE(world_load::ReadIsolated(fields, name, tracks));
	CHECK_FALSE(fields.Failed());
	CHECK(name == "iso_1");
	CHECK(tracks == std::vector<std::string>{"tor_1", "tor_2", "t3"});
}

TEST_CASE("an entry of the catenary read from its record gives the words the reader of the catenary takes of its statement") {
	for (std::string const entry :
	     {"node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 2 0.06 anchor_start l_k1 anchor_end l_k2 suspensions l_s1 l_s2 endchain",
	      "node 1000 0 line_g1 gantry beam E100 level high side 1 skin siec_trakcyjna/bramki_new1 mast 3113 -4.900 0.000 60.000 mast 3113 4.900 0.000 60.000 endgantry",
	      "node 1000 0 Line_S4 suspension scheme 1121 1 at 0.000 5.600 180.000 rope 0.000 7.300 180.000 pole 1611-11 3.000 0.000 180.000 endsuspension",
	      "node 1000 0 l_k2 anchor device 0461 network C120-2C pole 1611-11 0.000 0.000 200.000 toward 0.000 5.600 120.000 distance 100.0 endanchor",
	      "node -1 0 line_pt1 substation at 0.000 5.600 60.000 voltage 3400.0 internal 0.200 outlet o1 trip 2000.0 endsubstation",
	      "node -1 0 d1 disconnector state open from a s1 to b s2 card 0662 from_at -1.25 to_at 2 other_side enddisconnector"}) {
		auto const record{test::made(world_source_catenary::CatenaryType(), entry)};
		auto const bytes{valuesOf(record)};
		world_load::Fields fields{bytes};
		std::vector<std::string> read;
		REQUIRE(world_load::ReadCatenary(fields, record.form, read));
		CHECK_FALSE(fields.Failed());
		// the words as catenary_scene_node() takes them of the statement of the record: the head as the loader read it, the rest with
		// their case, the end word in lower case
		cParser parser{world_source_record::Statement(record), cParser::buffer_TEXT};
		parser.getTokens(3);
		std::string word;
		double rangeMax{0.};
		double rangeMin{0.};
		parser >> word >> rangeMax >> rangeMin;
		auto const name{parser.getToken<std::string>(false)};
		auto const type{parser.getToken<std::string>()};
		std::vector<std::string> written{"node", std::to_string(rangeMax), std::to_string(rangeMin), world_load::Lower(name) == "none" ? "none" : name, type};
		auto const closing{"end" + type};
		for (auto token{parser.getToken<std::string>(false)}; false == token.empty(); token = parser.getToken<std::string>(false)) {
			if (world_load::Lower(token) == closing) {
				written.push_back(closing);
				break;
			}
			written.push_back(token);
		}
		INFO(entry);
		CHECK(read == written);
	}
}
