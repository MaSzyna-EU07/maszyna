// a cable between two disconnectors of the catenary ("to cable <disconnector>"), a bypass cable: a line with no feeder of its own takes the
// current from the track beside it while both disconnectors are closed, through no breaker. The entry, the pairing in the scene and the
// link with a resistance in the circuit
#include "stdafx.h"

#include "catenary_scene_world.h"
#include "doctest.h"
#include "world/catenary_power.h"
#include "world/catenary_scene.h"
#include "world/catenary_suspension.h"

#include <cstddef>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace {

catenary::disconnector cabled(std::string_view const Name, std::string_view const To) {
	catenary::disconnector item;
	item.name = Name;
	item.from_chain = "c";
	item.from_point = "s1";
	item.to_chain = "cable";
	item.to_point = To;
	return item;
}

// a span of the chain Chain, 60 m, Aside metres from the first one
catenary_power::span_input span(std::string_view const Power, int const Chain, double const Aside) {
	catenary_power::span_input item;
	item.power = Power;
	item.chain = Chain;
	item.ends[0] = {0.0, 6.0, Aside};
	item.ends[1] = {60.0, 6.0, Aside};
	return item;
}

// a track fed from the substation "S" and a line with no feeder of its own, a cable of 0.02 ohm between them in the state State
catenary_power::mapping bypassed(int const State) {
	std::vector const spans{span("S", 0, 0.0), span("none", 1, 20.0)};
	catenary_power::source_input source;
	source.parameters.name = "S";
	source.parameters.internal = 0.2;
	catenary_power::link_input link;
	link.name = "211-212";
	link.a = 0;
	link.a_end = 1;
	link.b = 1;
	link.b_end = 0;
	link.state = State;
	link.resistance = 0.02;
	catenary_power::mapping result;
	catenary_power::build(spans, {source}, result, {}, {link});
	return result;
}

} // namespace

TEST_CASE("catenary cable: a disconnector with the cable to another one survives a load and a save") {
	std::string const text{"node -1 0 k211 disconnector number 211 state closed from c s1 to cable k212 card 0661 enddisconnector"};
	std::istringstream stream{text};
	std::vector<std::string> tokens;
	for (std::string token; stream >> token;) {
		tokens.push_back(token);
	}
	catenary::suspension_file file;
	std::vector<std::string> errors;
	catenary::parse_suspensions(tokens, "test", file, errors, false);
	CHECK(errors.empty());
	REQUIRE(file.disconnectors.size() == 1);
	CHECK(file.disconnectors.front().to_point == "k212");
	CHECK(catenary::write_disconnector(file.disconnectors.front()) == text);
}

TEST_CASE("catenary cable: a cable has two ends, written in either of the disconnectors") {
	test::catenary_world::session const session{test::catenary_world::fittings::none};
	auto const first{catenary_disconnector_add("a.txt", cabled("k211", "k212"))};
	auto const second{catenary_disconnector_add("a.txt", cabled("k212", "-"))};
	auto const feeder{catenary_disconnector_add("a.txt", cabled("k10", "-"))};
	auto const late{catenary_disconnector_add("a.txt", cabled("k213", "k212"))};
	auto const lost{catenary_disconnector_add("a.txt", cabled("k214", "nowhere"))};
	auto const none{catenary_disconnector_size()};
	CHECK(catenary_disconnector_cable_end(first) == second);
	CHECK(catenary_disconnector_cable_end(second) == first);
	CHECK(catenary_disconnector_cable_end(feeder) == none);
	// the end is taken already, and there is no such disconnector
	CHECK(catenary_disconnector_cable_end(late) == none);
	CHECK(catenary_disconnector_cable_end(lost) == none);

	SUBCASE("a new name of one is followed by the other") {
		REQUIRE(catenary_disconnector_rename(second, "k300"));
		CHECK(catenary_disconnector_get(first)->to_point == "k300");
		CHECK(catenary_disconnector_cable_end(first) == second);
	}
	SUBCASE("one taken away leaves the other with no end") {
		catenary_disconnector_remove(second);
		CHECK(catenary_disconnector_cable_end(first) == none);
	}
	SUBCASE("the one of the same file goes before one of that name in another") {
		auto const beside{catenary_disconnector_add("b.txt", cabled("k212", "-"))};
		auto const from{catenary_disconnector_add("b.txt", cabled("k400", "k212"))};
		CHECK(catenary_disconnector_cable_end(from) == beside);
		CHECK(catenary_disconnector_cable_end(first) == second);
	}
}

TEST_CASE("catenary cable: closed it feeds the line beside, through the resistance of the cable") {
	auto result{bypassed(0)};
	int branch{-1};
	double position{0.0};
	REQUIRE(result.locate(1, 0.5, branch, position));
	result.network.add_load(branch, 1000.0, position);
	result.network.solve(0.1);
	int track{-1};
	double there{0.0};
	REQUIRE(result.locate(0, 1.0, track, there));
	auto const before{result.network.branch_voltage_at(track, there, 0.0)};
	auto const after{result.network.voltage(result.network.branches()[static_cast<std::size_t>(branch)].a)};
	// 1000 A over the 0.02 ohm of the cable and the contacts
	CHECK(before - after == doctest::Approx(20.5).epsilon(0.02));
}

TEST_CASE("catenary cable: open it leaves the line beside without current") {
	auto const result{bypassed(1)};
	CHECK(result.branch[0] >= 0);
	CHECK(result.branch[1] < 0);
}
