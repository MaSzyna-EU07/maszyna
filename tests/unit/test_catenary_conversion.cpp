#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_conversion.h"

#include <algorithm>
#include <cctype>
#include <format>
#include <map>
#include <string>
#include <vector>

// the old catenary of a scenery turned into the entries of the new one (world/catenary_conversion.h), on a scenery held in memory:
// a straight wire along z with a steel pole every 60 m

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

std::string span(int const Number, double const From, double const To, std::string_view const Power = "pwr")
{
	return std::format("node 1000 0 tr{} traction {} 3000 500 0.01 cu 100 0 0 5.6 {} 0 5.6 {} 0 7.3 {} 0 7.3 {} 5.6 10 2 0.06 vis endtraction\r\n", Number, Power, From, To,
	    From, To);
}

std::string pole(double const Z)
{
	return std::format("include tr/p-sts1-3d.inc 0 0 {} 0 end\r\n", Z);
}

Catalogue catalogue()
{
	Catalogue result;
	result.schemes.push_back(Scheme{1121, 1, 2.5, 3.0, 0.4});
	result.schemes.push_back(Scheme{1122, 1, 3.0, 3.5, 0.4});
	result.poles.try_emplace("1611-11", PoleSize{10.0, 10.0, 0.3, 0.5});
	return result;
}

Result convert(std::string const &Scenery, std::map<Source, Override> const &Overrides = {})
{
	std::map<std::string, SceneryFile, std::less<>> files{
	    {"line.scn", SceneryFile{"line.scn", Scenery}}, {"tr/p-sts1-3d.inc", SceneryFile{"tr/p-sts1-3d.inc", kPoleTemplate}}};
	auto const reader{[&files](std::string const &Relative) -> std::optional<SceneryFile> {
		auto const found{files.find(lowered(Relative))};
		if (found == files.end())
			return std::nullopt;
		return found->second;
	}};
	return Convert("line.scn", catalogue(), reader, Settings{PrefixOf("line.scn"), std::nullopt, Overrides});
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
	CHECK(result.lines[0] == "node 1000 0 line_s1 suspension scheme 1121 1 at 0.000 5.600 0.000 rope 0.000 7.300 0.000 pole 1611-11 3.000 0.000 0.000 endsuspension");
	CHECK(result.lines[3] == "node 1000 0 line_s4 suspension scheme 1121 1 at 0.000 5.600 180.000 rope 0.000 7.300 180.000 pole 1611-11 3.000 0.000 180.000 endsuspension");
	CHECK(result.lines[4] == "node -1 0 line_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 2 0.06 "
	                         "suspensions line_s1 line_s2 line_s3 line_s4 endchain");
	CHECK(result.spans == 3);
	CHECK(result.poles == 4);
	CHECK(result.convertedSpans == 3);
	// the three spans and the four includes go out of the file
	CHECK(result.removed.size() == 7);
	CHECK(std::ranges::all_of(result.removed, [](Removal const &R) { return R.file == "line.scn" && R.begin < R.end; }));
	CHECK(result.problems.empty());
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

TEST_CASE("catenary conversion: a span with a joint without a pole stays old")
{
	auto const result{convert(span(1, 0, 60) + span(2, 60, 120) + span(3, 120, 180) + pole(0) + pole(60) + pole(120))};
	CHECK(problem(result, "span kept as old traction (a joint of it without a pole: tunnel, bridge, half-gantry, free end)") == 1);
	CHECK(result.convertedSpans == 2);
	REQUIRE_FALSE(result.lines.empty());
	CHECK(result.lines.back().ends_with("suspensions line_s1 line_s2 line_s3 endchain"));
}

TEST_CASE("catenary conversion: a reach no card covers leaves the joint out")
{
	auto scenery{straight()};
	// the last pole 4 m from the wire: A = 3.8 m, beyond the cards
	scenery.replace(scenery.rfind("include tr/p-sts1-3d.inc 0 0 180"), std::string_view{"include tr/p-sts1-3d.inc 0 0 180"}.size(), "include tr/p-sts1-3d.inc 1 0 180");
	auto const result{convert(scenery)};
	CHECK(problem(result, "no card for A = 3.81 m") == 1);
	CHECK(result.lines.back().ends_with("suspensions line_s1 line_s2 line_s3 endchain"));
}

TEST_CASE("catenary conversion: a section cabin with no rectifier gets a substation for its chains")
{
	auto const result{convert(straight() + "node -1 0 pwr tractionpowersource 0 0 0 3400 0 0.01 2000 1.0 3 60.0 section end\r\n")};
	REQUIRE(result.lines.size() == 6);
	// no place given: the end of a span nearest the middle of them all
	CHECK(result.lines[4] == "node -1 0 line_pt1 substation at 0.000 5.600 60.000 voltage 3400.0 internal 0.200 outlet o1 trip 2000.0 endsubstation");
	CHECK(result.lines[5].starts_with("node -1 0 line_c1 chain power line_pt1 voltage 3000"));
	CHECK(problem(result, "power source pwr is a section cabin with no rectifier: substation line_pt1 written for its chains") == 1);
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

TEST_CASE("catenary conversion: the files the scenery includes are read, missing ones noted")
{
	std::map<std::string, SceneryFile, std::less<>> files{{"main.scn", SceneryFile{"main.scn", "include Line.scm end\r\ninclude gone.scm end\r\n"}},
	    {"line.scm", SceneryFile{"line.scm", straight()}}, {"tr/p-sts1-3d.inc", SceneryFile{"tr/p-sts1-3d.inc", kPoleTemplate}}};
	auto const reader{[&files](std::string const &Relative) -> std::optional<SceneryFile> {
		auto const found{files.find(lowered(Relative))};
		if (found == files.end())
			return std::nullopt;
		return found->second;
	}};
	auto const result{Convert("main.scn", catalogue(), reader, Settings{"m_", std::nullopt, {}})};
	CHECK(result.files == 2);
	CHECK(result.lines.size() == 5);
	CHECK(problem(result, "included file missing: gone.scm") == 1);
	CHECK(std::ranges::all_of(result.removed, [](Removal const &R) { return R.file == "line.scm"; }));
}

namespace {

// the include of the pole at Z, as an override finds it
Source poleAt(std::string const &Scenery, double const Z)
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
	CHECK(second.card == 1121);
	CHECK(second.cardExecution == 1);
	CHECK(second.pole == "1611-11");
	REQUIRE(second.line.has_value());
	CHECK(result.lines[*second.line].starts_with("node 1000 0 line_s2 suspension"));
	CHECK(second.doubts.empty());
	auto const chains{itemsOf(result, ItemKind::chain)};
	REQUIRE(chains.size() == 1);
	CHECK(chains.front().name == "line_c1");
	CHECK(result.lines[*chains.front().line].starts_with("node -1 0 line_c1 chain"));
}

TEST_CASE("catenary conversion: an include with a doubt left old is listed with it")
{
	auto scenery{straight()};
	scenery.replace(scenery.rfind("include tr/p-sts1-3d.inc 0 0 180"), std::string_view{"include tr/p-sts1-3d.inc 0 0 180"}.size(), "include tr/p-sts1-3d.inc 1 0 180");
	auto const result{convert(scenery)};
	auto const kept{itemsOf(result, ItemKind::kept)};
	REQUIRE(kept.size() == 1);
	CHECK(kept.front().at == std::array{1.0, 0.0, 180.0});
	CHECK(kept.front().doubts == std::vector<std::string>{"no card for A = 3.81 m", "pole include not converted (no wire joint at it): tr/p-sts1-3d.inc"});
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
	auto const result{convert(scenery, {{poleAt(scenery, 60), Override{false, 1122, 0, "1613-11"}}})};
	REQUIRE(result.lines.size() == 5);
	CHECK(result.lines[1] == "node 1000 0 line_s2 suspension scheme 1122 1 at 0.000 5.600 60.000 rope 0.000 7.300 60.000 pole 1613-11 3.000 0.000 60.000 endsuspension");
	// the others as they were picked
	CHECK(result.lines[0].starts_with("node 1000 0 line_s1 suspension scheme 1121 1 "));
}
