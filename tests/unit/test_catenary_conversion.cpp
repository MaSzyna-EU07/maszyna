#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_conversion.h"
#include "world/catenary_suspension.h"

#include <algorithm>
#include <cctype>
#include <format>
#include <map>
#include <sstream>
#include <stop_token>
#include <string>
#include <vector>

// the old catenary of a scenery turned into the entries of the new one (world/catenary_conversion.h), on a scenery held in memory:
// a straight wire along z with a steel pole every 60 m, and anchors and a gantry where a case needs them

namespace {

using namespace catenary::conversion;

std::string lowered(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](unsigned char const C) { return static_cast<char>(std::tolower(C)); });
	return Text;
}

// a pole include as the old tr/ templates are made: the origin at the wire, the pole 3 m to the side
std::string const kPoleTemplate{"// pole with a cantilever\r\n"
                                "origin (p1) (p2) (p3)\r\n"
                                "rotate 0 (p4) 0\r\n"
                                "node -1 0 slup model 3.0 0.0 0.0 0 tr/sts1.t3d none\r\n"
                                "endrotate\r\nendorigin\r\n"};
// an anchor include: its origin at the free end of the wire
std::string const kAnchorTemplate{"origin (p1) (p2) (p3)\r\nrotate 0 (p4) 0\r\nnode -1 0 kotwa model 3.0 0.0 0.0 0 tr/kotwa.t3d none\r\nendrotate\r\nendorigin\r\n"};
// a gantry: its origin at the foot of the first mast, the beam (p5) m along its x
std::string const kGantryTemplate{"origin (p1) (p2) (p3)\r\nrotate 0 (p4) 0\r\nnode -1 0 belka model (p5) 0.0 0.0 0 bramka/belka.t3d none\r\nendrotate\r\nendorigin\r\n"};
// a drop: its origin at the wire, the drop up on the beam over it
std::string const kDropTemplate{"origin (p1) (p2) (p3)\r\nrotate 0 (p4) 0\r\nnode -1 0 zwis model 0.0 8.1 0.0 0 tr/zwis1.t3d none\r\nendrotate\r\nendorigin\r\n"};

// a half-gantry: its origin at the foot of its mast
std::string const kHalfGantryTemplate{"origin (p1) (p2) (p3)\r\nrotate 0 (p4) 0\r\nnode -1 0 none model 0 0 0 0 tr/est-polbramka-2t-770.t3d none endmodel\r\nendorigin\r\n"};
// an include of siec_trakcyjna_ph: its origin at the pole, the wire 2.8 m from it
std::string const kPhTemplate{"//rainsted,h0=-2.8,v0=0,h1=-2.8,v1=1.65\r\norigin (p2) (p3) (p4)\r\nrotate 0 (p5) 0\r\n"
                              "node 1000 0 none model -0.2 0 0 180 siec_trakcyjna_ph/sts160.t3d (p1) endmodel\r\nrotate 0 0 0\r\nendorigin\r\n"};

std::string span(int const Number, double const From, double const To, std::string_view const Power = "pwr")
{
	return std::format("node 1000 0 tr{} traction {} 3000 500 0.01 cu 100 0 0 5.6 {} 0 5.6 {} 0 7.3 {} 0 7.3 {} 5.6 10 3 0.06 vis endtraction\r\n", Number, Power, From, To,
	    From, To);
}

std::string pole(double const Z)
{
	return std::format("include tr/p-sts1-3d.inc 0 0 {} 0 end\r\n", Z);
}

std::string anchor(double const Z)
{
	// its pole is 4.95 m beyond the end of the wire: turned round at the start of it
	return std::format("include tr/sts1-kotwak-napr14.inc 0 0 {} {} end\r\n", Z, Z > 0 ? 0 : 180);
}

Catalogue catalogue()
{
	Catalogue result;
	// the old tee sections, straight: arms towards the pole and away from it, one contact wire, led off to an anchor
	result.schemes.emplace_back(131, 3, 1.5, 3.0, 0.4);
	result.schemes.emplace_back(132, 3, 2.5, 3.0, 0.4);
	result.schemes.emplace_back(142, 5, 3.0, 3.5, 0.4);
	result.schemes.emplace_back(132, 1, -0.5, 0.5, 0.4);
	result.schemes.emplace_back(972, 3, 2.5, 3.0, 0.4);
	result.schemes.emplace_back(120, 3, 2.5, 3.0, 0.4);
	result.schemes.emplace_back(936, 3, 2.5, 3.0, 0.1);
	// the tubes
	result.schemes.emplace_back(1121, 1, 2.5, 3.0, 0.4);
	result.schemes.emplace_back(1202, 1, 2.5, 3.0, 0.4);
	result.poles.try_emplace("1611-15", 10.0, 10.0, 0.3, 0.5);
	result.poles.try_emplace("1611-11", 10.0, 10.0, 0.3, 0.5);
	result.beams.try_emplace("E100", 9.8);
	result.singles.try_emplace("3020", 7.6);
	result.masts.try_emplace("3113", 7.0, 7.5, 0.0);
	result.masts.try_emplace("3112", 7.0, 7.5, 0.0);
	return result;
}

std::map<std::string, SceneryFile, std::less<>> templates()
{
	return {{"tr/p-sts1-3d.inc", SceneryFile{"tr/p-sts1-3d.inc", kPoleTemplate}}, {"tr/sts1-kotwak-napr14.inc", SceneryFile{"tr/sts1-kotwak-napr14.inc", kAnchorTemplate}},
	    {"tr/p-sts1-3d160.inc", SceneryFile{"tr/p-sts1-3d160.inc", kPoleTemplate}}, {"tr/sts160-kotwa-napr160.inc", SceneryFile{"tr/sts160-kotwa-napr160.inc", kAnchorTemplate}},
	    {"tr/-kotwak-napr14.inc", SceneryFile{"tr/-kotwak-napr14.inc", kAnchorTemplate}},
	    {"tr/est-bramka770.inc", SceneryFile{"tr/est-bramka770.inc", kGantryTemplate}}, {"tr/zwis-3d.inc", SceneryFile{"tr/zwis-3d.inc", kDropTemplate}},
	    {"tr/est-polbramka-2t-770.inc", SceneryFile{"tr/est-polbramka-2t-770.inc", kHalfGantryTemplate}},
	    {"siec_trakcyjna_ph/sts2+2-7_3d.inc", SceneryFile{"siec_trakcyjna_ph/sts2+2-7_3d.inc", kPhTemplate}}};
}

FileReader readerOf(std::map<std::string, SceneryFile, std::less<>> Files)
{
	return [files = std::move(Files)](std::string const &Relative) -> std::optional<SceneryFile> {
		auto const found{files.find(lowered(Relative))};
		if (found == files.end())
			return std::nullopt;
		return found->second;
	};
}

Result convert(std::string const &Scenery, std::map<Source, Override> const &Overrides = {})
{
	auto files{templates()};
	files.try_emplace("line.scn", "line.scn", Scenery);
	return Convert("line.scn", catalogue(), readerOf(files), Settings{PrefixOf("line.scn"), std::nullopt, Overrides, {}});
}

int problem(Result const &Outcome, std::string_view const Text)
{
	auto const found{std::ranges::find(Outcome.problems, Text, &std::pair<std::string, int>::first)};
	return found == Outcome.problems.end() ? 0 : found->second;
}

std::string straight()
{
	return span(1, 0, 60) + span(2, 60, 120) + span(3, 120, 180) + pole(0) + pole(60) + pole(120) + pole(180);
}

// the pole at Z put 1 m off the wire: A = 3.8 m, beyond the cards
std::string withoutCard(std::string Scenery, double const Z)
{
	auto const from{std::format("include tr/p-sts1-3d.inc 0 0 {} ", Z)};
	Scenery.replace(Scenery.find(from), from.size(), std::format("include tr/p-sts1-3d.inc 1 0 {} ", Z));
	return Scenery;
}

// the entries as the catenary reads them, together as in one file: the errors it gives
std::vector<std::string> readErrors(Result const &Outcome)
{
	std::vector<std::string> tokens;
	for (auto const &line : Outcome.lines)
	{
		std::istringstream words{line};
		for (std::string word; words >> word;)
			tokens.push_back(word);
	}
	catenary::suspension_file file;
	std::vector<std::string> errors;
	catenary::parse_suspensions(tokens, "conversion", file, errors, true);
	return errors;
}

// the include of the pole at Z, as an override finds it
Source poleAt(std::string_view const Scenery, double const Z)
{
	return Source{"line.scn", Scenery.find(std::format("include tr/p-sts1-3d.inc 0 0 {} ", Z))};
}

std::vector<Item> itemsOf(Result const &Outcome, ItemKind const Kind)
{
	std::vector<Item> result;
	std::ranges::copy_if(Outcome.items, std::back_inserter(result), [Kind](Item const &I) { return I.kind == Kind; });
	return result;
}

} // namespace

TEST_CASE("catenary conversion: the prefix of the names is made of the name of the scenery")
{
	CHECK(PrefixOf("$td.scn") == "td_");
	CHECK(PrefixOf("scenery/Tomaszewo_eie1411.scn") == "tomaszew_");
	CHECK(PrefixOf("a-b c.scm") == "abc_");
}

TEST_CASE("catenary conversion: a straight wire on poles becomes one chain of suspensions")
{
	auto const result{convert(straight())};
	REQUIRE(result.lines.size() == 5);
	// the reach to the face of the pole: 3 m to its axis less half its depth at the wire (0.5 * (0.3 + 0.2 * 4.4 / 10) = 0.194)
	CHECK(result.lines[0] == "node 1000 0 line_s1 suspension scheme 132 3 at 0.000 5.600 0.000 rope 0.000 7.300 0.000 pole 1611-15 3.000 0.000 0.000 pole_skin siec_trakcyjna/161x_old_gray skin siec_trakcyjna/siec_old endsuspension");
	CHECK(result.lines[3] == "node 1000 0 line_s4 suspension scheme 132 3 at 0.000 5.600 180.000 rope 0.000 7.300 180.000 pole 1611-15 3.000 0.000 180.000 pole_skin siec_trakcyjna/161x_old_gray skin siec_trakcyjna/siec_old endsuspension");
	CHECK(result.lines[4] == "node -1 0 line_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 "
	                         "suspensions line_s1 line_s2 line_s3 line_s4 endchain");
	CHECK(result.spans == 3);
	CHECK(result.poles == 4);
	CHECK(result.convertedSpans == 3);
	// the three spans and the four includes go out of the file
	CHECK(result.removed.size() == 7);
	CHECK(std::ranges::all_of(result.removed, [](Removal const &R) { return R.file == "line.scn" && R.begin < R.end; }));
	CHECK(result.problems.empty());
	CHECK(readErrors(result).empty());
}

TEST_CASE("catenary conversion: what is taken out is the whole definition")
{
	auto const scenery{straight()};
	auto const result{convert(scenery)};
	REQUIRE_FALSE(result.removed.empty());
	auto const &first{result.removed.front()};
	CHECK(scenery.substr(first.begin, first.end - first.begin).starts_with("node 1000 0 tr1 traction"));
	CHECK(scenery.substr(first.begin, first.end - first.begin).ends_with("endtraction"));
	auto const &include{result.removed[3]};
	CHECK(scenery.substr(include.begin, include.end - include.begin) == "include tr/p-sts1-3d.inc 0 0 0 0 end");
}

TEST_CASE("catenary conversion: the free end of a wire gets a pole with an anchor")
{
	auto const result{convert(span(1, 0, 60) + span(2, 60, 120) + span(3, 120, 180) + pole(0) + pole(60) + pole(120))};
	CHECK(problem(result, "free end of a wire: a pole with an anchor put") == 1);
	CHECK(result.convertedSpans == 3);
	REQUIRE_FALSE(result.lines.empty());
	CHECK(result.lines.back().ends_with("anchor_end line_k1 suspensions line_s1 line_s2 line_s3 endchain"));
	CHECK(readErrors(result).empty());
}

TEST_CASE("catenary conversion: a joint without a support gets a pole clear of the tracks")
{
	// the track under the wire and another one 5 m to the right of it
	auto const track{[](double const X) {
		return std::format("node -1 0 t track normal 200 1.435 0.25 25 20 0 flat vis rail 4 ballast 0.2 0.5 1.1 {0} 0 -10 0 0 0 0 0 0 0 {0} 0 190 0 0 endtrack\r\n", X);
	}};
	auto const result{convert(span(1, 0, 60) + span(2, 60, 120) + pole(0) + pole(120) + track(0) + track(5) + track(9))};
	CHECK(problem(result, "joint without a support: a pole put") == 1);
	CHECK(result.convertedSpans == 2);
	auto const suspensions{itemsOf(result, ItemKind::suspension)};
	REQUIRE(suspensions.size() == 3);
	// the second joint, between the two poles of the scenery: on the side with no track, 2.5 m from the axis (2.6: A in the band of the card)
	CHECK(suspensions[1].source.file == "made at 0.00 60.00");
	CHECK(result.lines[1].find(" pole 1611-15 -2.") != std::string::npos);
	CHECK(readErrors(result).empty());
}

TEST_CASE("catenary conversion: a support put where there was none is a place of its own, and can be not wanted")
{
	auto const scenery{span(1, 0, 60) + span(2, 60, 120) + pole(0) + pole(120)};
	auto const made{convert(scenery)};
	auto const suspensions{itemsOf(made, ItemKind::suspension)};
	REQUIRE(suspensions.size() == 3);
	CHECK(suspensions[1].doubts == std::vector<std::string>{"joint without a support: a pole put"});
	CHECK(made.poles == 2);
	auto const result{convert(scenery, {{suspensions[1].source, Override{true, 0, 0, {}}}})};
	CHECK(result.convertedSpans == 0);
	auto const kept{itemsOf(result, ItemKind::kept)};
	CHECK(std::ranges::any_of(kept, [&suspensions](Item const &I) { return I.source == suspensions[1].source; }));
}

TEST_CASE("catenary conversion: the network follows the cantilevers, the anchors and the number of the wires")
{
	auto const type{[](Result const &Outcome) {
		auto const &line{Outcome.lines.back()};
		auto const at{line.find(" type ") + 6};
		return line.substr(at, line.find(' ', at) - at);
	}};
	auto tubes{straight()};
	auto at{tubes.find("sts1-3d.inc")};
	while (at != std::string::npos)
	{
		tubes.replace(at, 11, "sts1-3d160.inc");
		at = tubes.find("sts1-3d.inc");
	}
	CHECK(type(convert(straight())) == "C120-2C");
	// the silver tubes, for 160 km/h
	CHECK(type(convert(tubes)) == "YwsC120-2C");
	// ... with the weights of the rope and of the contact wires apart
	auto const apart{convert(tubes.substr(0, tubes.rfind("include")) + "include tr/sts160-kotwa-napr160.inc 0 0 180 0 end\r\n")};
	CHECK(type(apart) == "YwsC120-2C-M");
	CHECK(std::ranges::any_of(apart.lines, [](std::string const &L) { return L.find(" anchor device 0482 network YwsC120-2C-M ") != std::string::npos; }));
	auto one{straight()};
	at = one.find("10 3 0.06");
	while (at != std::string::npos)
	{
		one.replace(at, 9, "10 2 0.06");
		at = one.find("10 3 0.06");
	}
	CHECK(type(convert(one)) == "C95-C");
}

TEST_CASE("catenary conversion: wires side by side without supports get a gantry")
{
	std::string scenery;
	for (auto const x : {0.0, 2.9, 5.8})
		for (auto const &[from, to] : {std::pair{0, 60}, std::pair{60, 120}})
			scenery += std::format("node 1000 0 w traction pwr 3000 500 0.01 cu 100 0 {0} 5.6 {1} {0} 5.6 {2} {0} 7.3 {1} {0} 7.3 {2} 5.6 10 3 0.06 vis endtraction\r\n", x, from, to);
	auto const result{convert(scenery)};
	CHECK(problem(result, "joints without a support in a row: a gantry put over them") == 1);
	CHECK(problem(result, "free end of a wire: a pole with an anchor put") == 6);
	auto const gantries{itemsOf(result, ItemKind::gantry)};
	REQUIRE(gantries.size() == 1);
	CHECK(result.lines[*gantries.front().line].starts_with("node 1000 0 line_g1 gantry beam E100 "));
	CHECK(std::ranges::all_of(result.removed, [](Removal const &R) { return R.file == "line.scn"; }));
	CHECK(readErrors(result).empty());
}

TEST_CASE("catenary conversion: an anchor with no pole of its own hangs on the one that is there")
{
	// the pole stands 4.95 m beyond the end of the wire
	auto const result{convert(span(1, 0, 60) + span(2, 60, 120) + "include tr/-kotwak-napr14.inc 0 0 0 180 end\r\n" + "include tr/p-sts1-3d.inc -3 5.6 -4.95 0 end\r\n" + pole(60) + pole(120))};
	auto const anchors{itemsOf(result, ItemKind::anchor)};
	REQUIRE(anchors.size() == 1);
	auto const &line{result.lines[*anchors.front().line]};
	CHECK(line.find("pole 1611-15 0.000 0.000 -4.950 on line_s3 toward 0.000 5.600 60.000") != std::string::npos);
	// the guy goes to the entry of the pole
	CHECK(line.find(" guy ") == std::string::npos);
	CHECK(result.lines[2].ends_with(" guy 270.0 8.1 0 35 0 0 endsuspension"));
	CHECK(readErrors(result).empty());
}

TEST_CASE("catenary conversion: a half-gantry is one with its arm")
{
	auto const result{convert(span(1, 0, 60) + span(2, 60, 120) + pole(0) + pole(120) + "include tr/est-polbramka-2t-770.inc 4 0 60 0 end\r\n" +
	                          "include tr/zwis-3d.inc 0 0 60 0 end\r\n")};
	REQUIRE_FALSE(result.lines.empty());
	CHECK(result.lines[0] == "node 1000 0 line_g1 gantry beam polbramka_1901-01_7-3m level low side 1 skin siec_trakcyjna/bramki_new1 mast polbramka_1901-01_7-3m 4.000 0.000 60.000 "
	                         "tip -3.600 0.000 60.000 endgantry");
	CHECK(result.lines[2].find(" pole 4840-2 0.000 7.835 60.000 ") != std::string::npos);
	CHECK(readErrors(result).empty());
}

TEST_CASE("catenary conversion: the includes of siec_trakcyjna_ph are placed at the pole, their header says where the wire is")
{
	std::string scenery{span(1, 0, 60)};
	for (auto const z : {0, 60})
		scenery += std::format("include siec_trakcyjna_ph/sts2+2-7_3d.inc skin -2.8 5.6 {} 0 0 0 0 0 end\r\n", z);
	auto const result{convert(scenery)};
	REQUIRE(result.lines.size() == 3);
	// the pole 0.2 m behind the origin, the slim one with the light skin; the cantilevers there are the old ones of tee sections
	CHECK(result.lines[0].find(" suspension scheme 132 3 at 0.000 5.600 0.000 ") != std::string::npos);
	CHECK(result.lines[0].find(" pole 1611-11 -3.000 0.000 0.000 pole_skin siec_trakcyjna/161x_new_gray skin siec_trakcyjna/siec_old ") != std::string::npos);
	CHECK(result.convertedSpans == 1);
	CHECK(readErrors(result).empty());
}

TEST_CASE("catenary conversion: the points of a switch written in one line are read")
{
	auto const points{std::string{"node -1 0 r1 track switch 40 1.435 0.25 25 20 0 flat vis rail 4 ballast 0.2 0.5 1.1 20 0 0 0 0 0 0 0 0 0 20 0 40 0 0 "
	                              "20 0 0 0 0 0 0 0 0 0 22 0 40 0 300 endtrack\r\n"}};
	auto const result{convert(straight() + points)};
	REQUIRE(result.lines.size() == 5);
	// a switch within 50 m makes the place a station
	CHECK(result.lines[0].find(" pole 1613-15 ") != std::string::npos);
	CHECK(result.lines[3].find(" pole 1611-15 ") != std::string::npos);
}

TEST_CASE("catenary conversion: the bindings of the editor to what is taken out go with it")
{
	std::string const kept{"//$b model 2 5 0 5 house.t3d 0 1 0 0 0 0 0 0 9\r\n"};
	auto const scenery{straight() + "//$b traction 3 0 5.6 60 - 0 1 0 0 0 0 0 0 9\r\n" + "//$b include 3 0 0 60 tr/p-sts1-3d.inc 0 1 0 0 0 0 0 0 9\r\n" + kept};
	auto const result{convert(scenery)};
	CHECK(problem(result, "binding of the editor (//$b) to an old span or pole taken out") == 2);
	CHECK(result.removed.size() == 9);
	CHECK(std::ranges::none_of(result.removed, [at = scenery.find(kept)](Removal const &R) { return R.begin == at; }));
}

TEST_CASE("catenary conversion: the cards follow the look of the old cantilever, its wires and the height of the rope")
{
	CHECK(CardsOf(false, false, false, false, true, 1.7) == std::vector{131, 141});
	CHECK(CardsOf(false, false, false, true, false, 1.7) == std::vector{134, 144});
	CHECK(CardsOf(false, true, false, false, false, 1.7) == std::vector{972, 976});
	CHECK(CardsOf(false, false, true, false, false, 1.7) == std::vector{120});
	CHECK(CardsOf(false, true, true, false, false, 1.7) == std::vector{970});
	CHECK(CardsOf(true, false, true, false, false, 1.7).front() == 1201);
	CHECK(CardsOf(true, false, false, true, true, 1.7).front() == 1130);
	CHECK(CardsOf(true, false, false, false, false, 1.7).size() == 10);
	CHECK(CardsOf(false, false, false, false, false, 1.0) == std::vector{936});
	CHECK(CardsOf(true, true, false, false, true, 0.4) == std::vector{961});
}

TEST_CASE("catenary conversion: the spans at an end joint whose cantilever can't be made stay old")
{
	auto const scenery{withoutCard(straight(), 180)};
	auto const result{convert(scenery)};
	CHECK(problem(result, "no card for A = 3.81 m") == 1);
	CHECK(problem(result, "span kept as old traction (no suspension could be made at a joint of it)") == 1);
	CHECK(result.convertedSpans == 2);
	CHECK(result.lines.back().ends_with("suspensions line_s1 line_s2 line_s3 endchain"));
	// the span to it and the pole at it stay in the file
	CHECK(std::ranges::none_of(result.removed, [&scenery](Removal const &R) { return R.begin == scenery.find("node 1000 0 tr3 "); }));
	CHECK(readErrors(result).empty());
}

TEST_CASE("catenary conversion: a joint in the middle whose cantilever can't be made splits the chain there")
{
	auto const scenery{withoutCard(straight(), 60)};
	auto const result{convert(scenery)};
	// 0-60 and 60-120 stay old; the suspension made at 0 goes to no chain, so it isn't written and its pole stays
	CHECK(problem(result, "span kept as old traction (no suspension could be made at a joint of it)") == 2);
	CHECK(result.convertedSpans == 1);
	REQUIRE(result.lines.size() == 3);
	CHECK(result.lines[0].starts_with("node 1000 0 line_s2 suspension scheme 132 3 at 0.000 5.600 120.000 "));
	CHECK(result.lines[2].ends_with("suspensions line_s2 line_s3 endchain"));
	CHECK(problem(result, "pole include left: no chain written goes through it: tr/p-sts1-3d.inc") == 1);
	CHECK(std::ranges::none_of(result.removed, [&scenery](Removal const &R) { return R.begin == poleAt(scenery, 0).begin; }));
	CHECK(readErrors(result).empty());
}

TEST_CASE("catenary conversion: a span between two anchors is too short to be a chain")
{
	auto const result{convert(span(1, 0, 60) + anchor(0) + anchor(60))};
	CHECK(problem(result, "chain too short to write (left as old spans)") == 1);
	CHECK(result.lines.empty());
	CHECK(result.removed.empty());
}

TEST_CASE("catenary conversion: an anchor at the free end of the wire")
{
	auto const result{convert(span(1, 0, 60) + span(2, 60, 120) + anchor(0) + pole(60) + pole(120))};
	REQUIRE(result.lines.size() == 4);
	// the steel anchor include gets a steel pole; the distance to the fixed point is the whole chain, one anchor only
	CHECK(result.lines[2] == "node 1000 0 line_k1 anchor device 0461 network C120-2C pole 1611-15 0.000 0.000 -4.950 toward 0.000 5.600 60.000 distance 120.0 guy 270.0 8.1 0 35 0 0 endanchor");
	CHECK(result.lines[3].ends_with("anchor_start line_k1 suspensions line_s1 line_s2 endchain"));
	CHECK(result.convertedSpans == 2);
	CHECK(result.removed.size() == 5);
	CHECK(readErrors(result).empty());
}

TEST_CASE("catenary conversion: a gantry with a drop over the wire")
{
	auto const scenery{span(1, 0, 60) + span(2, 60, 120) + pole(0) + "include tr/est-bramka770.inc -4.9 0 60 0 9.8 end\r\n" + "include tr/zwis-3d.inc 0 0 60 0 end\r\n" +
	                   pole(120)};
	auto const result{convert(scenery)};
	REQUIRE(result.lines.size() == 5);
	// the beam from mast to mast at the rail head under the wire
	CHECK(result.lines[0] == "node 1000 0 line_g1 gantry beam E100 level high side 1 skin siec_trakcyjna/bramki_old2 mast 3113 -4.900 0.000 60.000 mast 3113 4.900 0.000 60.000 endgantry");
	// the drop as long as the cantilever needs it under the beam: 7.5 - (5.6 + 0.4) + 0.05 = 1.55 m, the shortest is 1.8 m
	CHECK(result.lines[2] == "node 1000 0 line_s2 suspension scheme 132 1 at 0.000 5.600 60.000 rope 0.000 7.300 60.000 pole 4850-1 0.000 7.500 60.000 pole_skin siec_trakcyjna/bramki_old2 skin siec_trakcyjna/siec_old endsuspension");
	CHECK(result.lines[4].ends_with("suspensions line_s1 line_s2 line_s3 endchain"));
	auto const gantries{itemsOf(result, ItemKind::gantry)};
	REQUIRE(gantries.size() == 1);
	CHECK(gantries.front().at == std::array{0.0, 0.0, 60.0});
	auto const drops{itemsOf(result, ItemKind::suspension)};
	CHECK(std::ranges::count_if(drops, [](Item const &I) { return I.drop; }) == 1);
	CHECK(result.removed.size() == 6);
	CHECK(readErrors(result).empty());
}

TEST_CASE("catenary conversion: a section cabin with no rectifier gets a substation for its chains")
{
	auto const result{convert(straight() + "node -1 0 pwr tractionpowersource 0 0 0 3400 0 0.01 2000 1.0 3 60.0 section end\r\n")};
	REQUIRE(result.lines.size() == 6);
	// no place given: the end of a span nearest the middle of them all
	CHECK(result.lines[4] == "node -1 0 line_pt1 substation at 0.000 5.600 60.000 voltage 3400.0 internal 0.200 outlet o1 trip 2000.0 endsubstation");
	CHECK(result.lines[5].starts_with("node -1 0 line_c1 chain power line_pt1 voltage 3000"));
	CHECK(problem(result, "power source pwr is a section cabin with no rectifier: substation line_pt1 written for its chains") == 1);
	CHECK(readErrors(result).empty());
}

TEST_CASE("catenary conversion: the case of the letters of a power source doesn't matter")
{
	auto const result{convert(straight() + "node -1 0 PWR tractionpowersource 0 0 0 3400 0 0.01 2000 1.0 3 60.0 section end\r\n")};
	REQUIRE(result.lines.size() == 6);
	CHECK(result.lines[5].starts_with("node -1 0 line_c1 chain power line_pt1 voltage 3000"));
	// spans of one source written in two ways are of one source
	auto const mixed{convert(span(1, 0, 60, "Section_A") + span(2, 60, 120, "section_a") + pole(0) + pole(60) + pole(120))};
	REQUIRE_FALSE(mixed.lines.empty());
	CHECK(mixed.lines.back().starts_with("node -1 0 line_c1 chain power section_a "));
	CHECK(problem(mixed, "chain over spans of different power sources (the first one taken)") == 0);
}

TEST_CASE("catenary conversion: a power source with a rectifier stays as it is")
{
	auto const result{convert(straight() + "node -1 0 pwr tractionpowersource 0 0 0 3400 0 0.2 2000 1.0 3 60.0 end\r\n")};
	REQUIRE(result.lines.size() == 5);
	CHECK(result.lines[4].starts_with("node -1 0 line_c1 chain power pwr voltage 3000"));
}

TEST_CASE("catenary conversion: a wire over two power sources takes the first one and says so")
{
	auto const result{convert(span(1, 0, 60) + span(2, 60, 120) + span(3, 120, 180, "other") + span(4, 180, 240, "other") + pole(0) + pole(60) + pole(120) + pole(180) + pole(240))};
	REQUIRE_FALSE(result.lines.empty());
	CHECK(result.lines.back().starts_with("node -1 0 line_c1 chain power pwr "));
	CHECK(problem(result, "chain over spans of different power sources (the first one taken)") == 1);
}

TEST_CASE("catenary conversion: the files the scenery includes are read, missing ones and ones not looked into noted")
{
	auto files{templates()};
	files.try_emplace("main.scn", "main.scn", "include Line.scm end\r\ninclude gone.scm end\r\ninclude line.scm end\r\ninclude other.scm 1 2 end\r\n");
	files.try_emplace("line.scm", "line.scm", straight());
	auto const result{Convert("main.scn", catalogue(), readerOf(files), Settings{"m_", std::nullopt, {}, {}})};
	CHECK(result.files == 2);
	CHECK(result.lines.size() == 5);
	CHECK(problem(result, "included file missing: gone.scm") == 1);
	CHECK(problem(result, "file included more than once, converted only where it is first included: line.scm") == 1);
	CHECK(problem(result, "include with parameters not looked into (its old catenary, if any, isn't converted)") == 1);
	CHECK(std::ranges::all_of(result.removed, [](Removal const &R) { return R.file == "line.scm"; }));
}

TEST_CASE("catenary conversion: the file is read as the simulator's parser reads it")
{
	// a byte order mark at the start, a comment glued to the end of a token: the span ends where its keyword does
	auto const scenery{"\xEF\xBB\xBF" + span(1, 0, 60) + span(2, 60, 120) + span(3, 120, 180) + pole(0) + pole(60) + pole(120) + pole(180)};
	auto glued{scenery};
	glued.replace(glued.find("endtraction"), std::string_view{"endtraction"}.size(), "endtraction//the first span");
	auto const result{convert(glued)};
	CHECK(result.spans == 3);
	CHECK(result.convertedSpans == 3);
	auto const &first{result.removed.front()};
	CHECK(glued.substr(first.begin, first.end - first.begin).ends_with("endtraction"));
	CHECK(glued.substr(first.begin, 4) == "node");
}

TEST_CASE("catenary conversion: rotate doesn't turn the spans, as in the simulator")
{
	auto const result{convert("rotate 0 90 0\r\n" + straight())};
	REQUIRE(result.lines.size() == 5);
	CHECK(result.lines[3].starts_with("node 1000 0 line_s4 suspension scheme 132 3 at 0.000 5.600 180.000 "));
}

TEST_CASE("catenary conversion: stopped before it ends, the result is empty")
{
	std::stop_source stop;
	stop.request_stop();
	auto files{templates()};
	files.try_emplace("line.scn", "line.scn", straight());
	auto const result{Convert("line.scn", catalogue(), readerOf(files), Settings{"l_", std::nullopt, {}, stop.get_token()})};
	CHECK(result.stopped);
	CHECK(result.lines.empty());
}

TEST_CASE("catenary conversion: each suspension made says where it is and what its card was picked by")
{
	auto const scenery{straight()};
	auto const result{convert(scenery)};
	auto const suspensions{itemsOf(result, ItemKind::suspension)};
	REQUIRE(suspensions.size() == 4);
	auto const &second{suspensions[1]};
	CHECK(second.name == "line_s2");
	CHECK(second.include == "tr/p-sts1-3d.inc");
	CHECK(second.source == poleAt(scenery, 60));
	CHECK(second.at == std::array{0.0, 5.6, 60.0});
	CHECK(second.reach == doctest::Approx(2.806));
	CHECK_FALSE(second.curve);
	CHECK_FALSE(second.toward);
	CHECK_FALSE(second.drop);
	CHECK(second.card == 132);
	CHECK(second.cardExecution == 3);
	CHECK(second.cards == std::vector{132, 142});
	CHECK(second.pole == "1611-15");
	REQUIRE(second.line.has_value());
	CHECK(result.lines[*second.line].starts_with("node 1000 0 line_s2 suspension"));
	CHECK(second.doubts.empty());
	auto const chains{itemsOf(result, ItemKind::chain)};
	REQUIRE(chains.size() == 1);
	CHECK(chains.front().name == "line_c1");
	CHECK(result.lines[*chains.front().line].starts_with("node -1 0 line_c1 chain"));
}

TEST_CASE("catenary conversion: an include whose cantilever couldn't be made is listed with what it was picked by")
{
	auto const result{convert(withoutCard(straight(), 180))};
	auto const kept{itemsOf(result, ItemKind::kept)};
	REQUIRE(kept.size() == 1);
	CHECK(kept.front().at == std::array{1.0, 0.0, 180.0});
	CHECK(kept.front().doubts == std::vector<std::string>{"no card for A = 3.81 m"});
	// the family and the reach for a card chosen by hand
	CHECK(kept.front().reach == doctest::Approx(3.806));
	CHECK_FALSE(kept.front().toward);
	CHECK_FALSE(kept.front().curve);
	CHECK(kept.front().execution == 1);
}

TEST_CASE("catenary conversion: an include kept by hand keeps the wires hanging on it old")
{
	auto const scenery{straight()};
	auto const result{convert(scenery, {{poleAt(scenery, 180), Override{true, 0, 0, {}}}})};
	CHECK(problem(result, "span kept as old traction (a joint of it without a pole: tunnel, bridge, half-gantry, free end)") == 1);
	CHECK(problem(result, "include kept as it was (by hand): tr/p-sts1-3d.inc") == 1);
	CHECK(problem(result, "pole include not converted (no wire joint at it): tr/p-sts1-3d.inc") == 0);
	CHECK(result.convertedSpans == 2);
	CHECK(result.lines.back().ends_with("suspensions line_s1 line_s2 line_s3 endchain"));
	// it stays in the file
	CHECK(std::ranges::none_of(result.removed, [&scenery](Removal const &R) { return R.begin == poleAt(scenery, 180).begin; }));
}

TEST_CASE("catenary conversion: the card and the pole chosen by hand")
{
	auto const scenery{straight()};
	auto const result{convert(scenery, {{poleAt(scenery, 60), Override{false, 142, 5, "1613-11"}}})};
	REQUIRE(result.lines.size() == 5);
	CHECK(result.lines[1] == "node 1000 0 line_s2 suspension scheme 142 5 at 0.000 5.600 60.000 rope 0.000 7.300 60.000 pole 1613-11 3.000 0.000 60.000 pole_skin siec_trakcyjna/161x_old_gray skin siec_trakcyjna/siec_old endsuspension");
	// the others as they were picked
	CHECK(result.lines[0].starts_with("node 1000 0 line_s1 suspension scheme 132 3 "));
	// the pole has no size in the catalogue of the test: A = 3 - 0.1 m, outside the band of the card chosen
	CHECK(problem(result, "card chosen by hand for A = 2.90 m outside its band 3.00 - 3.50 m") == 1);
}
