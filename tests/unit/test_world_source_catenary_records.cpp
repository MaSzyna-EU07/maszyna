#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/parser.h"
#include "world/catenary_suspension.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcecatenary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourcerecord.h"
#include "world_source_records.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <regex>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// the records of the catenary (world/worldsourcecatenary.h): every key of every entry the editor writes (catenary::write_suspension()
// and the others) made a record whose statement the reader of the catenary (catenary::parse_suspensions()) reads to the very entry;
// the default skin of a file and the directive of a file; a whole file of the catenary as records, and its stored file of version 7

namespace {

using world_source_catenary::CatenaryFileType;
using world_source_catenary::CatenarySkinType;
using world_source_catenary::CatenaryType;

// the words of a text as the game reads a file of the catenary (catenary_scene_load())
std::vector<std::string> tokensOf(std::string const &Text) {
	cParser parser{Text, cParser::buffer_TEXT};
	std::vector<std::string> tokens;
	for (auto token{parser.getToken<std::string>(false)}; false == token.empty(); token = parser.getToken<std::string>(false))
		tokens.push_back(token);
	return tokens;
}

// what the reader of the catenary makes of a text, as the editor writes it again, with its reports
std::string parsed(std::string const &Text) {
	catenary::suspension_file file;
	std::vector<std::string> errors;
	catenary::parse_suspensions(tokensOf(Text), "test", file, errors, false);
	auto text{std::format("skin {}\n{}", file.skin, world_source_catenary::WrittenEntries(file))};
	for (auto const &error : errors)
		text += error + "\n";
	return text;
}

// the record of the statement, which has to be made (test::made()), whose statement the reader of the catenary reads to the very entry
world_source_record::Record made(world_source_record::Type const &Type, std::string const &Statement) {
	auto record{test::made(Type, Statement)};
	auto const again{world_source_record::Statement(record)};
	INFO(again);
	CHECK(parsed(again) == parsed(Statement));
	return record;
}

std::string refused(std::string const &Statement) {
	return test::refused(CatenaryType(), Statement);
}

catenary::suspension fullSuspension() {
	catenary::suspension entry;
	entry.name = "s_1";
	entry.range_max = 1000.0;
	entry.support = "Konstrukcja_1";
	entry.card = 1121;
	entry.execution = 2;
	entry.messenger = {"p_1", "p_2"};
	entry.contact = {"p_1"};
	entry.insulators = "kompozyt";
	entry.overrides = {{"strut", "4010-1"}, {"stay", "4020"}};
	entry.skin = "siec/wysiegnik_a";
	entry.pole_skin = "siec/slup_b";
	entry.has_at = true;
	std::ranges::copy(std::array{1.25, 5.6, -180.5}, entry.at);
	entry.has_rope = true;
	std::ranges::copy(std::array{1.25, 7.3, -180.5}, entry.rope);
	entry.has_pole = true;
	entry.pole_type = "1611-11";
	std::ranges::copy(std::array{3.125, 0.0, -180.5}, entry.pole);
	entry.umbrella = "par_1";
	entry.has_spread = true;
	entry.spread = {3.0, 0.0, -180.25};
	entry.shared_pole = true;
	entry.above_pole = true;
	entry.no_y = true;
	entry.stay_shift = 0.25;
	entry.strut_shift = -0.5;
	entry.turn_by_hand = 3.5;
	entry.lean = 1.25;
	entry.pole_lift = 0.5;
	entry.guys = {catenary::pole_guy{45.0, 8.1, 0.2, 35, true, 2}, catenary::pole_guy{225.5, 7.25, -0.5, 22, false, 0}};
	entry.foundation_variant = 2;
	entry.foundation_skin = 3;
	entry.arrester = true;
	entry.arrester_drop = 1.5;
	entry.arrester_away = true;
	entry.arrester_earth = true;
	entry.arrester_earth_at = 0.5;
	entry.arrester_lead_at = -2.5;
	entry.dismantled = 2;
	entry.dismantled_steady = 1;
	entry.dismantled_insulators = 3;
	entry.has_dismantled_turn = true;
	entry.dismantled_turn = 12.5;
	entry.has_dismantled_tilt = true;
	entry.dismantled_tilt = -20.0;
	entry.stay_gap = 0.2;
	entry.arms_spread = 0.13;
	entry.rope_shift = 0.1;
	entry.cord_shift = -0.2;
	entry.stay_hole = 3;
	entry.cord_band = "4110";
	entry.cord_band_at = -0.5;
	entry.pull_from = "s_0";
	entry.sign = "we9a";
	entry.sign_skin = 2;
	entry.sign_back = true;
	entry.sign_above = true;
	entry.sign2 = "we8b";
	entry.sign2_skin = 2;
	entry.sign2_above = true;
	entry.foundation_lift = 0.25;
	entry.number = catenary::pole_number{12, 34, true};
	return entry;
}

catenary::chain fullChain() {
	catenary::chain line;
	line.name = "c_1";
	line.power = "Pt_1";
	line.voltage = 3000.0;
	line.current = 2500.5;
	line.resistivity = 0.0125;
	line.material = "al";
	line.thickness = 1.5;
	line.state = 2;
	line.type = "YwsC120-2C";
	line.hangers = {5.6, 10.0, 2.0, 0.06};
	line.parallel = "c_2";
	line.anchor_start = "k_1";
	line.anchor_end = "k_2";
	line.anchor_start_contact = "k_3";
	line.anchor_end_contact = "k_4";
	line.dismantled = 5;
	line.dismantled_hangers = false;
	line.middle = "s_2";
	line.middle_device = "0408";
	line.middle_heights = {6.5, 6.75};
	line.middle_dismantled = 3;
	line.middle_skin = "siec/srodek";
	line.middle_ground = {std::vector{0.25, -0.5, 1.0}, std::vector<double>{}};
	line.messenger_from = {{"s_2", "s_3"}};
	line.second_net = {"s_3", "s_4"};
	line.isolated = {true, true};
	line.isolated_at = {12.25, -1.0};
	line.isolated_hidden = {false, true};
	line.shared = {{"start", true}, {"s_3", false}};
	line.insulators = {catenary::chain::section_insulator{"s_2", "ceramic", "", 10.5, "siec/izolator", "iz_1"},
	                   catenary::chain::section_insulator{"s_3", "resin", "Pt_2", -1.0, "", ""}};
	line.connections = {catenary::chain::connection{"s_2", "0642", "c_2", 3.25}, catenary::chain::connection{"s_3", "0652", "c_3", -1.0}};
	line.free_wires = {{"s_3", true}, {"s_4", false}};
	line.pairs = {catenary::chain::wire_pair{2, true, "s_3"}, catenary::chain::wire_pair{1, false, "s_2"}};
	line.suspensions = {"s_1", "s_2", "s_3", "s_4"};
	return line;
}

catenary::gantry fullGantry() {
	catenary::gantry line;
	line.name = "g_1";
	line.beam = "E100";
	line.high = true;
	line.side = -1;
	line.skin = "siec_trakcyjna/bramki_new1";
	line.masts = {"3113", "3114"};
	line.points[0][0] = -4.9;
	line.points[0][2] = 60.0;
	line.points[1][0] = 4.9;
	line.points[1][2] = 60.125;
	line.guys[0] = {catenary::pole_guy{90.0, 8.1, 0.0, 35, false, 1}};
	line.guys[1] = {catenary::pole_guy{270.0, 9.0, 0.5, 22, true, 0}, catenary::pole_guy{0.0, 8.1, 0.0, 35, false, 0}};
	line.reversed = true;
	line.number = catenary::pole_number{7, 2, false};
	return line;
}

catenary::anchor fullAnchor() {
	catenary::anchor line;
	line.name = "k_2";
	line.device = "0461";
	line.network = "C120-2C";
	line.pole_type = "1611-11";
	std::ranges::copy(std::array{0.0, 0.0, 200.0}, line.pole);
	line.on = "s_4";
	line.gantry = "g_1";
	line.mast = 1;
	line.toward = {0.0, 5.6, 120.0};
	line.distance = 750.5;
	line.color = "red";
	line.top_color = "white";
	line.elongation = 0.125;
	line.missing = 2;
	line.ground = -0.75;
	line.height = 6.7;
	line.rope_height = 7.25;
	line.insulators = "messenger";
	line.old_guide = true;
	line.dismantled = 0;
	line.dismantled_weights = 2;
	line.dismantled_lift = -0.5;
	line.skin = "siec/kotwienie";
	line.pole_lift = -1.0;
	line.guys = {catenary::pole_guy{180.0, 8.1, 0.0, 35, false, 3}};
	line.foundation_variant = 1;
	line.foundation_skin = 4;
	line.file = "kotwienia.txt";
	line.shift = 1.5;
	line.safety_up = true;
	line.limiter = "contact";
	line.number = catenary::pole_number{7, 1, true};
	line.foundation_lift = -0.5;
	return line;
}

catenary::earthing fullEarthing(bool const Section) {
	catenary::earthing line;
	line.name = Section ? "u_1" : "u_2";
	line.skin = "siec/uszynienie";
	line.line = "AFL120";
	line.wires = 2;
	if (Section) {
		line.from = "s_1";
		line.to = "s_4";
		line.start = "anchor";
		line.end = "split";
	}
	else
		line.poles = {"s_1", "s_2", "s_3"};
	catenary::earthing_holder holder;
	holder.pole = "s_2";
	holder.arm = true;
	holder.longer = true;
	holder.away = true;
	holder.raise = 0.25;
	holder.shift = -0.125;
	holder.nojumper = true;
	holder.bare = true;
	holder.jumper_shift = 0.5;
	holder.limiter = 2;
	holder.feeder_arm = "ramie_1";
	holder.lpn_model = "lpn/odporowy";
	holder.skin = "siec/lpn";
	holder.fresh = true;
	line.holders = {holder};
	holder = catenary::earthing_holder{};
	holder.pole = "s_3";
	holder.limiter = 1;
	line.holders.push_back(holder);
	return line;
}

catenary::disconnector fullDisconnector() {
	catenary::disconnector line;
	line.name = "d_1";
	line.number = "19";
	line.state = 2;
	line.from_chain = "c_1";
	line.from_point = "s_2";
	line.to_chain = "c_2";
	line.to_point = "-";
	line.card = "0662";
	line.on = "s_2";
	line.height = 7.5;
	line.from_at = -1.25;
	line.to_at = 2.0;
	line.other_side = true;
	return line;
}

catenary::substation fullSubstation(bool const Cabin) {
	catenary::substation line;
	line.name = Cabin ? "Kab_1" : "Pt_1";
	line.cabin = Cabin;
	std::ranges::copy(std::array{0.0, 5.6, 60.0}, line.at);
	line.voltage = 3400.0;
	line.internal = 0.25;
	line.recuperation = true;
	line.outlets = {catenary::substation_outlet{"o1", "d_1", 2000.0, 2.5, 2, 90.0, "Pt_2:o2"}, catenary::substation_outlet{"o2", "", 0.0, 1.0, 3, 60.0, ""}};
	return line;
}

std::vector<std::string> allEntries() {
	catenary::suspension plain;
	plain.name = "s_2";
	plain.range_max = -1.0;
	plain.card = 1110;
	plain.messenger = {"p_3"};
	plain.has_at = true;
	std::ranges::copy(std::array{0.0, 5.6, 0.0}, plain.at);
	// attach, which the reader takes without a pole
	plain.has_attach = true;
	std::ranges::copy(std::array{3.0, 0.0, 0.0}, plain.attach);
	auto single{fullGantry()};
	single.masts[1].clear();
	single.guys[1].clear();
	return {catenary::write_suspension(fullSuspension()), catenary::write_suspension(plain),  catenary::write_chain(fullChain()),
	        catenary::write_gantry(fullGantry()),         catenary::write_gantry(single),     catenary::write_anchor(fullAnchor()),
	        catenary::write_earthing(fullEarthing(true)), catenary::write_earthing(fullEarthing(false)),
	        catenary::write_disconnector(fullDisconnector()), catenary::write_substation(fullSubstation(false)), catenary::write_substation(fullSubstation(true))};
}

} // namespace

TEST_CASE("every entry of the catenary the editor writes, with every key, becomes a record the reader of the catenary reads to the same entry") {
	// the entries are ones the reader of the catenary takes without a fault
	for (auto const &entry : allEntries()) {
		catenary::suspension_file file;
		std::vector<std::string> errors;
		catenary::parse_suspensions(tokensOf(entry), "test", file, errors, false);
		INFO(entry);
		CHECK(errors.empty());
	}
	for (auto const &entry : allEntries()) {
		auto const record{made(CatenaryType(), entry)};
		// the record writes the words of the editor, its numbers in their shortest form
		CHECK(tokensOf(world_source_record::Statement(record)).size() == tokensOf(entry).size());
	}
	// the entries of the samples of the tests of the catenary, as hand-written
	for (std::string const entry :
	     {"node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 2 0.06 anchor_start l_k1 anchor_end l_k2 suspensions l_s1 l_s2 endchain",
	      "node 1000 0 line_g1 gantry beam E100 level high side 1 skin siec_trakcyjna/bramki_new1 mast 3113 -4.900 0.000 60.000 mast 3113 4.900 0.000 60.000 endgantry",
	      "node 1000 0 line_s4 suspension scheme 1121 1 at 0.000 5.600 180.000 rope 0.000 7.300 180.000 pole 1611-11 3.000 0.000 180.000 endsuspension",
	      "node 1000 0 l_k2 anchor device 0461 network C120-2C pole 1611-11 0.000 0.000 200.000 toward 0.000 5.600 120.000 distance 100.0 endanchor",
	      "node -1 0 line_pt1 substation at 0.000 5.600 60.000 voltage 3400.0 internal 0.200 outlet o1 trip 2000.0 endsubstation",
	      "node -1 0 d1 disconnector state open from a s1 to b s2 card 0662 from_at -1.25 to_at 2 other_side enddisconnector"})
		static_cast<void>(made(CatenaryType(), entry));
}

TEST_CASE("the keys #1050 added to the reader of the catenary become fields of the records") {
	for (std::string const entry :
	     {"node 1000 0 s_1 suspension support Konstrukcja_1 messenger p_1 pole_lift 0.5 number 12 34 endsuspension", "node 1000 0 s_1 suspension support Konstrukcja_1 messenger p_1 number 0 999 manual guy 45 8.1 0.2 35 1 2 endsuspension",
	      "node 1000 0 s_1 suspension support Konstrukcja_1 messenger p_1 foundation 1 2 foundation_lift -3 arrester 0.5 endsuspension",
	      "node 1000 0 s_1 suspension support Konstrukcja_1 messenger p_1 sign we9a 2 back above sign2 we1 endsuspension", "node 1000 0 s_1 suspension support Konstrukcja_1 messenger p_1 sign2 we8b above endsuspension",
	      "node 1000 0 s_1 suspension support Konstrukcja_1 messenger p_1 dismantled bare endsuspension", "node -1 0 c_1 chain power pwr dismantled bare suspensions s_1 s_2 endchain",
	      "node 1000 0 g_1 gantry beam E100 level high side 1 reversed skin b mast 3113 -4.9 0 60 tip 4.9 0 60 number 7 2 endgantry",
	      "node 1000 0 g_1 gantry beam E100 mast 3113 -4.9 0 60 mast 3113 4.9 0 60 number 9999 1 manual endgantry",
	      "node 1000 0 k_1 anchor device 0461 pole 1611-11 0 0 200 on s_1 file kotwienia.txt toward 0 5.6 120 distance 100 endanchor",
	      "node 1000 0 k_1 anchor device 0461 pole 1611-11 0 0 200 toward 0 5.6 120 rope_height 7.25 shift -1.5 insulators messenger endanchor",
	      "node 1000 0 k_1 anchor device 0461 pole 1611-11 0 0 200 toward 0 5.6 120 guide old safety up dismantled cut endanchor", "node 1000 0 k_1 anchor device 0461 pole 1611-11 0 0 200 toward 0 5.6 120 safety down endanchor",
	      "node 1000 0 k_1 anchor device 0461 pole 1611-11 0 0 200 toward 0 5.6 120 pole_lift -1 number 7 1 manual guy 180 8.1 0 35 0 3 foundation 1 4 foundation_lift 0.5 endanchor"}) {
		INFO(entry);
		auto const record{made(CatenaryType(), entry)};
		CHECK(world_source_record::Check(record).empty());
	}
	// the values the reader of the catenary refuses stay text: a number of a support out of its range, a manual which isn't one, a lift
	// over 3 m, a safety neither up nor down, a second indicator turned back
	CHECK(false == refused("node 1000 0 s_1 suspension support Konstrukcja_1 messenger p_1 number 12 0 endsuspension").empty());
	CHECK(false == refused("node 1000 0 s_1 suspension support Konstrukcja_1 messenger p_1 number 12 3 by_hand endsuspension").empty());
	CHECK(false == refused("node 1000 0 k_1 anchor device 0461 pole 1611-11 0 0 200 toward 0 5.6 120 foundation_lift 3.5 endanchor").empty());
	CHECK(false == refused("node 1000 0 k_1 anchor device 0461 pole 1611-11 0 0 200 toward 0 5.6 120 safety sideways endanchor").empty());
	CHECK(false == refused("node 1000 0 s_1 suspension support Konstrukcja_1 messenger p_1 sign2 we1 back endsuspension").empty());
}

TEST_CASE("a chain kept as a record of an older layout is read without the wires let go of, the pairs and the section breaks") {
	auto const record{made(CatenaryType(), "node -1 0 c_1 chain power pwr suspensions s_1 s_2 endchain")};
	world_source_binary::FieldWriter written;
	world_source_record::Write(written, record);
	world_source_binary::FieldReader reader{written.Bytes()};
	auto const type{reader.U32()};
	CHECK(reader.U32() == 3);
	auto const form{reader.U32()};
	std::string const lead{reader.Text()};
	std::string const values{reader.Text()};
	// the three absent lists, ahead of the suspensions (there, and two names); the layout 1 has none of them, the layout 2 not the last one
	using namespace std::string_view_literals;
	auto const lists{values.rfind("\0\0\0\1\2\0\0\0"sv)};
	REQUIRE(lists != std::string::npos);
	for (std::uint32_t const layout : {1, 2}) {
		CAPTURE(layout);
		auto kept{values};
		kept.erase(lists, layout == 1 ? 3 : 1);
		world_source_binary::FieldWriter older;
		older.U32(type);
		older.U32(layout);
		older.U32(form);
		older.Text(lead);
		older.Text(kept);
		world_source_binary::FieldReader olderReader{older.Bytes()};
		world_source_record::Record read;
		CHECK(world_source_record::Read(olderReader, read) == "");
		CHECK(olderReader.Done());
		CHECK(world_source_record::Statement(read) == world_source_record::Statement(record));
	}
}

TEST_CASE("the section breaks of a chain are fields of its record") {
	auto const record{made(CatenaryType(), "node -1 0 c_1 chain power pwr free s_3 messenger section_break start s_2 c_0 section_break end s_4 c_2 suspensions s_1 s_2 s_3 s_4 endchain")};
	CHECK(world_source_record::Check(record).empty());
	CHECK(world_source_record::Statement(record).find("section_break start s_2 c_0 section_break end s_4 c_2 suspensions") != std::string::npos);
}

TEST_CASE("an entry of the catenary stays text where its record wouldn't be read as it is") {
	// keys out of the order of the editor, which the words of the fields would put back otherwise
	CHECK(refused("node 1000 0 s_1 suspension lean 1 support k_1 endsuspension") == "its keys aren't in the order the editor writes them");
	// a word the reader of the suspensions doesn't take
	CHECK(refused("node 1000 0 s_1 suspension support k_1 color red endsuspension").starts_with("a word \"color\""));
	// a choice of a word of its own
	CHECK(false == refused("node 1000 0 d1 disconnector state ajar from a s1 to b s2 enddisconnector").empty());
	// a number the reader takes as a word: the mast of a guy of a gantry is 1 or 2, written so
	CHECK(false == refused("node 1000 0 g gantry beam E100 mast 3113 0 0 0 tip 1 0 0 guy 1.0 0 8.1 0 35 0 0 endgantry").empty());
	// a value out of the range the game takes
	CHECK(false == refused("node 1000 0 s_1 suspension support Konstrukcja_1 messenger p_1 lean 20 endsuspension").empty());
	// an entry the reader of the catenary reports a fault of: the sign we1 has one variant of its texture
	CHECK(refused("node 1000 0 s_1 suspension support Konstrukcja_1 messenger p_1 sign we1 2 endsuspension").starts_with("the reader of the catenary reports: "));
	// an end word the reader of a file doesn't take
	CHECK(false == refused("node 1000 0 s_1 suspension support k_1 ENDSUSPENSION").empty());
}

TEST_CASE("an edited field of an entry of the catenary is checked by its range and read by the reader of the catenary") {
	auto record{made(CatenaryType(), catenary::write_suspension(fullSuspension()))};
	auto const lean{std::ranges::find(world_source_record::FormOf(record)->fields, std::string_view{"lean"}, &world_source_record::Field::name)
	                - world_source_record::FormOf(record)->fields.begin()};
	record.values[static_cast<std::size_t>(lean)] = world_source_record::RealValue(2.75);
	CHECK(world_source_record::Check(record).empty());
	CHECK(parsed(world_source_record::Statement(record)).find(" lean 2.75 ") != std::string::npos);
	record.values[static_cast<std::size_t>(lean)] = world_source_record::RealValue(12.0);
	CHECK(false == world_source_record::Check(record).empty());
	record.values[static_cast<std::size_t>(lean)] = world_source_record::RealValue(2.75);
	// a fault between fields, which the reader of the catenary reports: a variant of the texture the sign hasn't
	auto const sign{std::ranges::find(world_source_record::FormOf(record)->fields, std::string_view{"sign"}, &world_source_record::Field::name)
	                - world_source_record::FormOf(record)->fields.begin()};
	auto &group{record.values[static_cast<std::size_t>(sign)].groups.front()};
	group[0] = world_source_record::TextValue("we1");
	CHECK(world_source_record::Check(record).find("\"sign\" needs an indicator") != std::string::npos);
	group[0] = world_source_record::TextValue("we9b");
	CHECK(world_source_record::Check(record).empty());
	// what the fields name, for the editors' lists of references
	auto const references{world_source_record::References(made(CatenaryType(), catenary::write_chain(fullChain())))};
	CHECK(std::ranges::find(references, std::pair<std::string_view, std::string>{"power source", "Pt_1"}) != references.end());
	CHECK(std::ranges::find(references, std::pair<std::string_view, std::string>{"suspension", "s_4"}) != references.end());
}

TEST_CASE("an edited list of an entry of the catenary with a name which is also a key is refused") {
	auto record{made(CatenaryType(), catenary::write_suspension(fullSuspension()))};
	auto const contact{std::ranges::find(world_source_record::FormOf(record)->fields, std::string_view{"contact"}, &world_source_record::Field::name)
	                   - world_source_record::FormOf(record)->fields.begin()};
	auto names{world_source_record::TextValue("t_1")};
	names.items.push_back(world_source_record::TextValue("t_2").items.front());
	record.values[static_cast<std::size_t>(contact)] = names;
	CHECK(world_source_record::Check(record).empty());
	// skin among them: the reader of the catenary takes it for its key, and t_2 for the texture
	names.items.insert(names.items.begin() + 1, world_source_record::TextValue("skin").items.front());
	record.values[static_cast<std::size_t>(contact)] = names;
	CHECK(world_source_record::Check(record).find("a name in a list which is also a key") != std::string::npos);
}

TEST_CASE("every key the reader of the catenary takes of an entry is one its record holds") {
	// the words of the reader (world/catenary_suspension.cpp) which may be keys: every word in quotes in its source, each tried as a key of
	// each type of entries; one the reader takes, without "unexpected token", has to be in the keys of the record, or an entry with it
	// would silently stay text
	// found from the data of the tests, an absolute path (__FILE__ may be relative to the build folder)
	auto const source{std::filesystem::path{EU07_UNIT_TESTS_DATA} / ".." / ".." / ".." / "world" / "catenary_suspension.cpp"};
	std::ifstream stream{source, std::ios_base::binary};
	REQUIRE(stream.good());
	std::string const text{std::istreambuf_iterator<char>{stream}, std::istreambuf_iterator<char>{}};
	std::regex const quoted{R"re("([a-z][a-z0-9_]*)")re"};
	std::set<std::string, std::less<>> words;
	for (std::sregex_iterator found{text.begin(), text.end(), quoted}, end; found != end; ++found)
		if (auto const word{(*found)[1].str()}; word != "node" && false == word.starts_with("end"))
			words.insert(word);
	REQUIRE(words.size() > 100);
	for (std::string const kind : {"suspension", "chain", "gantry", "anchor", "earthing", "disconnector", "substation"}) {
		auto const keys{world_source_catenary::EntryKeys(kind)};
		REQUIRE(false == keys.empty());
		for (auto const &word : words) {
			catenary::suspension_file file;
			std::vector<std::string> errors;
			catenary::parse_suspensions(tokensOf(std::format("node -1 0 n {} {} 1 1 1 1 1 1 1 1 end{}", kind, word, kind)), "test", file, errors, false);
			if (auto const unexpected{std::format("unexpected token \"{}\"", word)}; std::ranges::any_of(errors, [&unexpected](std::string_view const error) { return error.find(unexpected) != std::string_view::npos; }))
				continue;
			INFO(kind, " ", word);
			CHECK(std::ranges::find(keys, std::string_view{word}) != keys.end());
		}
	}
}

TEST_CASE("the skin of a file of the catenary and the directive of a file become records") {
	auto const skin{made(CatenarySkinType(), "skin siec_trakcyjna/siec_new1")};
	CHECK(world_source_record::Statement(skin) == "skin siec_trakcyjna/siec_new1");
	auto const file{made(CatenaryFileType(), "catenary tr/sie\xe6_3kv.txt endcatenary")};
	CHECK(world_source_record::Statement(file) == "catenary tr/sie\xe6_3kv.txt endcatenary");
	world_source_checks::Register();
	world_source_record::Record record;
	CHECK(world_source_record::Make(CatenaryFileType(), "catenary tr/a.txt endcatenary", "", record).empty());
}

TEST_CASE("a file of the catenary is made of records, its stored file of version 7 reads back to the same entries, and the text files stay of version 5") {
	world_source_checks::Register();
	std::string text{"// the catenary of the station\r\n// made by the editor\r\nskin siec_trakcyjna/siec_new1\r\n"};
	for (auto const &entry : allEntries())
		text += entry + "\r\n";
	auto const pieces{world_source_record::RecordPieces(text)};
	CHECK(std::ranges::count_if(pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value(); }) == static_cast<std::ptrdiff_t>(allEntries().size() + 1));
	CHECK(std::ranges::none_of(pieces, [](world_source_record::Piece const &piece) { return false == piece.record.has_value() && false == tokensOf(piece.text).empty(); }));
	auto const again{world_source_record::Text(pieces)};
	CHECK(parsed(again) == parsed(text));
	// the comments at the head, which the editor keeps for its save, stay at the head
	CHECK(again.starts_with("// the catenary of the station\r\n// made by the editor\r\n"));
	static_cast<void>(world_source_record::TakeCensus());

	test::scratch_folder const folder{"world_source_catenary_records"};
	auto const stored{folder.path("source/files/tr/siec.txt.eu07")};
	world_source::write_counts counts;
	REQUIRE(world_source::StoreFile(stored, "tr/siec.txt", text, counts, world_source::StoredRecords::made).empty());
	std::string read;
	REQUIRE(world_source::ReadStoredFile(stored, read));
	// the stored file has its line ends as "\n"
	CHECK(read == world_source::LfLineEnds(again));
	std::string packed;
	REQUIRE(world_source::ReadBytes(stored, packed));
	std::string fields;
	std::uint32_t version{0};
	REQUIRE(world_source_binary::Unpack(packed, world_source_binary::file_type, fields, &version).empty());
	CHECK(version == world_source_binary::record_version);
	std::string name;
	std::string bytes;
	auto records{world_source::StoredRecords::none};
	REQUIRE(world_source::UnpackStoredFile(packed, name, bytes, &records).empty());
	CHECK(name == "tr/siec.txt");
	CHECK(bytes == world_source::LfLineEnds(again));
	CHECK(records == world_source::StoredRecords::made);
	// stored again: the same bytes, kept
	world_source::write_counts kept;
	REQUIRE(world_source::StoreFile(stored, "tr/siec.txt", text, kept, world_source::StoredRecords::made).empty());
	CHECK(kept.kept == 1);
	// a template, or the same file where the writes make no records: its bytes as they are, version 5
	REQUIRE(world_source::StoreFile(stored, "tr/siec.txt", text, counts).empty());
	REQUIRE(world_source::ReadBytes(stored, packed));
	REQUIRE(world_source_binary::Unpack(packed, world_source_binary::file_type, fields, &version).empty());
	CHECK(version == world_source_binary::first_version);
	REQUIRE(world_source::UnpackStoredFile(packed, name, bytes, &records).empty());
	CHECK(bytes == text);
	CHECK(records == world_source::StoredRecords::none);
	// a file with no record in it stays of version 5 with the records asked for
	REQUIRE(world_source::StoreFile(stored, "tr/siec.txt", "// nothing\r\n", counts, world_source::StoredRecords::made).empty());
	REQUIRE(world_source::ReadBytes(stored, packed));
	REQUIRE(world_source_binary::Unpack(packed, world_source_binary::file_type, fields, &version).empty());
	CHECK(version == world_source_binary::first_version);
	static_cast<void>(world_source_record::TakeCensus());
}

TEST_CASE("an entry of the catenary in a scenery is a record among the other statements") {
	world_source_checks::Register();
	auto const text{std::string{"node -1 0 t1 track normal 100 1.435 0.25 20 25 0 flat unvis 0 0 0 0 0 0 0 0 0 0 0 100 0 0 0 endtrack\n"} + catenary::write_chain(fullChain()) +
	                "\nskin siec/x\n" + catenary::write_suspension(fullSuspension()) + "\nnode -1 0 m memcell 0 0 0 a 0 0 none endmemcell\n"};
	auto const pieces{world_source_record::RecordPieces(text)};
	CHECK(std::ranges::count_if(pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value(); }) == 5);
	auto const census{world_source_record::TakeCensus()};
	CHECK(census.records.at("catenary") == 2);
	CHECK(census.records.at("catenary skin") == 1);
	CHECK(census.untyped.empty());
}
