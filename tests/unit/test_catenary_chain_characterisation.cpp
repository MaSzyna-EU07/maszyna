// characterisation of the chain written for a run of old spans (Converter::makeChain, world/catenary_conversion.cpp): its text for the
// materials, the anchors at either end, the suspensions and the hangers, and what is doubtful about it

#include <array>
#include <cstddef>
#include <format>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_conversion.h"

namespace {

using namespace catenary::conversion;

struct Wire {
	std::string_view power{"pwr"};
	std::string_view material{"cu"};
	std::string_view hangers{"5.6 10 3 0.06"};
	std::string_view additions{};
};

std::string span(int const number, double const from, double const to, Wire const &wire = {}) {
	return std::format("node 1000 0 tr{} traction {} 3000 500 0.01 {} 100 0 0 5.6 {} 0 5.6 {} 0 7.3 {} 0 7.3 {} {} vis {}endtraction\n", number, wire.power, wire.material, from, to, from, to, wire.hangers,
	                   wire.additions);
}

std::string pole(double const z) {
	return std::format("include tr/p-sts1-3d.inc 0 0 {} 0 end\n", z);
}

// its pole stands 4.95 m beyond the end of the wire: turned round at the start of it
std::string anchor(double const z) {
	return std::format("include tr/sts1-kotwak-napr14.inc 0 0 {} {} end\n", z, z > 0.0 ? 0 : 180);
}

Result convert(std::string const &scenery) {
	Catalogue catalogue;
	catalogue.schemes.emplace_back(132, 3, 2.5, 3.0, 0.4);
	catalogue.poles.try_emplace("1611-15", 10.0, 10.0, 0.3, 0.5);
	std::map<std::string, std::string, std::less<>> const files{
	    {"line.scn", scenery},
	    {"tr/p-sts1-3d.inc", "origin (p1) (p2) (p3)\nrotate 0 (p4) 0\nnode -1 0 slup model 3.0 0.0 0.0 0 tr/sts1.t3d none\nendrotate\nendorigin\n"},
	    {"tr/sts1-kotwak-napr14.inc", "origin (p1) (p2) (p3)\nrotate 0 (p4) 0\nnode -1 0 kotwa model 3.0 0.0 0.0 0 tr/kotwa.t3d none\nendrotate\nendorigin\n"}};
	auto const reader{[&files](std::string const &relative) -> std::optional<SceneryFile> {
		auto const found{files.find(relative)};
		if (found == files.end())
			return std::nullopt;
		return SceneryFile{found->first, found->second};
	}};
	return Convert("line.scn", catalogue, reader, Settings{"l_", std::nullopt, {}, {}});
}

// the chains with the anchors ahead of them, what is doubtful about each chain, the problems and the counts, a line for each
std::string chains(std::string const &scenery) {
	auto const result{convert(scenery)};
	std::string text;
	for (auto const &line : result.lines)
		if (line.find(" chain ") != std::string::npos || line.find(" anchor ") != std::string::npos)
			text += line + "\n";
	for (auto const &item : result.items) {
		if (item.kind != ItemKind::chain)
			continue;
		text += std::format("item {} at {:.1f} {:.1f} {:.1f} from {}\n", item.name, item.at[0], item.at[1], item.at[2], item.source.begin);
		for (auto const &doubt : item.doubts)
			text += "doubt " + doubt + "\n";
	}
	for (auto const &[problem, count] : result.problems)
		text += std::format("{}x {}\n", count, problem);
	text += std::format("spans {} removed {}\n", result.convertedSpans, result.removed.size());
	return text;
}

} // namespace

TEST_CASE("catenary chain: the material of the wire is carried over when the chain knows it, copper otherwise") {
	auto const of{[](std::string_view const material) { return chains(span(1, 0, 60, Wire{.material = material}) + pole(0) + pole(60)); }};
	CHECK(of("cu") ==
	      "node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 suspensions l_s1 l_s2 endchain\n"
	      "item l_c1 at 0.0 5.6 0.0 from 0\n"
	      "spans 1 removed 3\n");
	CHECK(of("al") ==
	      "node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material al thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 suspensions l_s1 l_s2 endchain\n"
	      "item l_c1 at 0.0 5.6 0.0 from 0\n"
	      "spans 1 removed 3\n");
	CHECK(of("none") ==
	      "node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material none thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 suspensions l_s1 l_s2 endchain\n"
	      "item l_c1 at 0.0 5.6 0.0 from 0\n"
	      "spans 1 removed 3\n");
	CHECK(of("steel") ==
	      "node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 suspensions l_s1 l_s2 endchain\n"
	      "item l_c1 at 0.0 5.6 0.0 from 0\n"
	      "spans 1 removed 3\n");
}

TEST_CASE("catenary chain: an anchor at the start, at the end and at both ends") {
	auto const spans{span(1, 0, 60) + span(2, 60, 120) + span(3, 120, 200)};
	CHECK(chains(spans + anchor(0) + pole(60) + pole(120) + pole(200)) ==
	      "node 1000 0 l_k1 anchor device 0461 network C120-2C pole 1611-15 0.000 0.000 -4.950 toward 0.000 5.600 60.000 distance 200.0 guy 270.0 8.1 0 35 0 0 endanchor\n"
	      "node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 anchor_start l_k1 suspensions l_s1 l_s2 l_s3 endchain\n"
	      "item l_c1 at 0.0 5.6 0.0 from 0\n"
	      "spans 3 removed 7\n");
	CHECK(chains(spans + pole(0) + pole(60) + pole(120) + anchor(200)) ==
	      "node 1000 0 l_k1 anchor device 0461 network C120-2C pole 1611-15 0.000 0.000 204.950 toward 0.000 5.600 120.000 distance 200.0 guy 90.0 8.1 0 35 0 0 endanchor\n"
	      "node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 anchor_end l_k1 suspensions l_s1 l_s2 l_s3 endchain\n"
	      "item l_c1 at 0.0 5.6 0.0 from 0\n"
	      "spans 3 removed 7\n");
	// the fixed point is in the middle of a chain with two anchors
	CHECK(chains(spans + anchor(0) + pole(60) + pole(120) + anchor(200)) ==
	      "node 1000 0 l_k1 anchor device 0461 network C120-2C pole 1611-15 0.000 0.000 -4.950 toward 0.000 5.600 60.000 distance 100.0 guy 270.0 8.1 0 35 0 0 endanchor\n"
	      "node 1000 0 l_k2 anchor device 0461 network C120-2C pole 1611-15 0.000 0.000 204.950 toward 0.000 5.600 120.000 distance 100.0 guy 90.0 8.1 0 35 0 0 endanchor\n"
	      "node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 anchor_start l_k1 anchor_end l_k2 suspensions l_s1 l_s2 endchain\n"
	      "item l_c1 at 0.0 5.6 0.0 from 0\n"
	      "spans 3 removed 7\n");
}

TEST_CASE("catenary chain: one suspension is enough with an anchor, none isn't") {
	CHECK(chains(span(1, 0, 60) + anchor(0) + pole(60)) ==
	      "node 1000 0 l_k1 anchor device 0461 network C120-2C pole 1611-15 0.000 0.000 -4.950 toward 0.000 5.600 60.000 distance 60.0 guy 270.0 8.1 0 35 0 0 endanchor\n"
	      "node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 anchor_start l_k1 suspensions l_s1 endchain\n"
	      "item l_c1 at 0.0 5.6 0.0 from 0\n"
	      "spans 1 removed 3\n");
	CHECK(chains(span(1, 0, 60) + span(2, 60, 120) + anchor(0) + pole(60) + anchor(120)) ==
	      "node 1000 0 l_k1 anchor device 0461 network C120-2C pole 1611-15 0.000 0.000 -4.950 toward 0.000 5.600 60.000 distance 60.0 guy 270.0 8.1 0 35 0 0 endanchor\n"
	      "node 1000 0 l_k2 anchor device 0461 network C120-2C pole 1611-15 0.000 0.000 124.950 toward 0.000 5.600 60.000 distance 60.0 guy 90.0 8.1 0 35 0 0 endanchor\n"
	      "node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 anchor_start l_k1 anchor_end l_k2 suspensions l_s1 endchain\n"
	      "item l_c1 at 0.0 5.6 0.0 from 0\n"
	      "spans 2 removed 5\n");
	CHECK(chains(span(1, 0, 60) + anchor(0) + anchor(60)) ==
	      "2x include kept as it was: tr/sts1-kotwak-napr14.inc\n"
	      "1x chain too short to write (left as old spans)\n"
	      "spans 0 removed 0\n");
}

TEST_CASE("catenary chain: spans of several power sources, with additions, and with other hangers") {
	auto const poles{pole(0) + pole(60) + pole(120) + pole(180)};
	CHECK(chains(span(1, 0, 60) + span(2, 60, 120, Wire{.power = "other"}) + span(3, 120, 180) + poles) ==
	      "node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 suspensions l_s1 l_s2 l_s3 l_s4 endchain\n"
	      "item l_c1 at 0.0 5.6 0.0 from 0\n"
	      "doubt chain over spans of different power sources (the first one taken)\n"
	      "1x chain over spans of different power sources (the first one taken)\n"
	      "spans 3 removed 7\n");
	CHECK(chains(span(1, 0, 60) + span(2, 60, 120, Wire{.additions = "parallel tr1 "}) + span(3, 120, 180) + poles) ==
	      "node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 suspensions l_s1 l_s2 l_s3 l_s4 endchain\n"
	      "item l_c1 at 0.0 5.6 0.0 from 0\n"
	      "doubt span with additions after its values (parallel, type...) not carried over\n"
	      "1x span with additions after its values (parallel, type...) not carried over\n"
	      "spans 3 removed 7\n");
	CHECK(chains(span(1, 0, 60) + span(2, 60, 120, Wire{.power = "other", .additions = "parallel tr1 "}) + span(3, 120, 180) + poles) ==
	      "node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 suspensions l_s1 l_s2 l_s3 l_s4 endchain\n"
	      "item l_c1 at 0.0 5.6 0.0 from 0\n"
	      "doubt chain over spans of different power sources (the first one taken)\n"
	      "doubt span with additions after its values (parallel, type...) not carried over\n"
	      "1x chain over spans of different power sources (the first one taken)\n"
	      "1x span with additions after its values (parallel, type...) not carried over\n"
	      "spans 3 removed 7\n");
	CHECK(chains(span(1, 0, 60, Wire{.hangers = "5.6 12 3 0.06"}) + span(2, 60, 120) + span(3, 120, 180) + poles) ==
	      "node -1 0 l_c1 chain power pwr voltage 3000 current 500 resistivity 0.01 material cu thickness 100 state 0 type C120-2C hangers 5.6 10 3 0.06 suspensions l_s1 l_s2 l_s3 l_s4 endchain\n"
	      "item l_c1 at 0.0 5.6 0.0 from 0\n"
	      "spans 3 removed 7\n");
}
