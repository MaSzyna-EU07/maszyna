// a chain turned round, joined with another one and cut in the editor (world/catenary_chain_edit.h): the section insulators, the
// connections and the shared contact wire stay in the spans they stood in
#include "stdafx.h"

#include "doctest.h"
#include "world/catenary_chain_edit.h"

#include <algorithm>
#include <array>
#include <string>
#include <utility>
#include <vector>

namespace {

using catenary::chain;

// p0 - p1 - p2 - p3, an insulator 10 m past p1 with another supply behind it, a connection 5 m past p2
chain line() {
	chain made;
	made.name = "a";
	made.power = "west";
	made.suspensions = {"p0", "p1", "p2", "p3"};
	made.insulators.push_back({.after = "p1", .power = "east", .at = 10.0});
	made.connections.push_back({.after = "p2", .card = "0642", .other = "x", .at = 5.0});
	made.shared = {{"p0", true}};
	return made;
}

std::array<double, 3> const lengths{50.0, 60.0, 40.0};

} // namespace

TEST_CASE("catenary chain: turned round, what stands in a span stays in it") {
	auto turned{line()};
	catenary::reverse_chain(turned, lengths);
	CHECK(turned.suspensions == std::vector<std::string>{"p3", "p2", "p1", "p0"});
	CHECK(turned.power == "east");
	REQUIRE(turned.insulators.size() == 1);
	CHECK(turned.insulators.front().after == "p2");
	CHECK(turned.insulators.front().at == doctest::Approx(50.0));
	CHECK(turned.insulators.front().power == "west");
	REQUIRE(turned.connections.size() == 1);
	CHECK(turned.connections.front().after == "p3");
	CHECK(turned.connections.front().at == doctest::Approx(35.0));
	CHECK(turned.shared == std::vector<std::pair<std::string, bool>>{{"p1", true}});

	// twice: as it was
	std::array<double, 3> const back{40.0, 60.0, 50.0};
	catenary::reverse_chain(turned, back);
	CHECK(turned.suspensions == line().suspensions);
	CHECK(turned.power == "west");
	REQUIRE(turned.insulators.size() == 1);
	CHECK(turned.insulators.front().after == "p1");
	CHECK(turned.insulators.front().at == doctest::Approx(10.0));
	CHECK(turned.insulators.front().power == "east");
	CHECK(turned.connections.front().after == "p2");
	CHECK(turned.connections.front().at == doctest::Approx(5.0));
}

TEST_CASE("catenary chain: past an insulator which gives no supply there is the one of its chain, also turned round, joined and cut") {
	// west | east | west
	auto whole{line()};
	whole.insulators.push_back({.after = "p2", .at = 8.0});
	CHECK(catenary::chain_power_past(whole, 0) == "west");
	CHECK(catenary::chain_power_past(whole, 1) == "east");
	CHECK(catenary::chain_power_past(whole, 2) == "west");

	auto turned{whole};
	catenary::reverse_chain(turned, lengths);
	CHECK(turned.power == "west");
	REQUIRE(turned.insulators.size() == 2);
	CHECK(turned.insulators.front().after == "p3");
	CHECK(turned.insulators.front().power == "east");
	CHECK(turned.insulators.back().after == "p2");
	CHECK(turned.insulators.back().power.empty());

	chain first;
	first.name = "b";
	first.power = "south";
	first.suspensions = {"q0", "q1"};
	catenary::append_chain(first, whole);
	REQUIRE(first.insulators.size() == 2);
	// the source of the chain joined goes, no insulator is given one it didn't have
	CHECK(first.insulators.front().power == "east");
	CHECK(first.insulators.back().power.empty());
	CHECK(catenary::chain_power_past(first, first.suspensions.size() - 1) == "south");

	auto const second{catenary::chain_part(whole, 2, 4, false)};
	CHECK(second.power == "east");
	REQUIRE(second.insulators.size() == 1);
	CHECK(second.insulators.front().power == "west");
}

TEST_CASE("catenary chain: joined, the lead of a disconnector stays in its span") {
	auto const chain{line()};
	// in the middle the sign says the span: the one past the pole, or the one before it
	CHECK(catenary::lead_distance(chain, "p1", 1.5, false) == doctest::Approx(1.5));
	CHECK(catenary::lead_distance(chain, "p1", -2.0, false) == doctest::Approx(-2.0));
	CHECK(catenary::lead_distance(chain, "p1", 1.5, true) == doctest::Approx(-1.5));
	CHECK(catenary::lead_distance(chain, "p1", -2.0, true) == doctest::Approx(2.0));
	// at the ends there is one span, whatever the sign, and the chain joined there brings another one
	CHECK(catenary::lead_distance(chain, "p3", 1.5, false) == doctest::Approx(-1.5));
	CHECK(catenary::lead_distance(chain, "p3", 1.5, true) == doctest::Approx(1.5));
	CHECK(catenary::lead_distance(chain, "p0", -1.5, false) == doctest::Approx(1.5));
	CHECK(catenary::lead_distance(chain, "p0", 1.5, true) == doctest::Approx(-1.5));
	// the span to an anchor counts as well
	auto anchored{chain};
	anchored.anchor_end = "k";
	CHECK(catenary::lead_distance(anchored, "p3", 1.5, false) == doctest::Approx(1.5));
	CHECK(catenary::lead_distance(anchored, "p3", 1.5, true) == doctest::Approx(-1.5));
	// a zero has no sign, a pole of another chain is left as it is
	CHECK(catenary::lead_distance(chain, "p1", 0.0, true) < 0.0);
	CHECK(catenary::lead_distance(chain, "x", 1.5, true) == doctest::Approx(1.5));
}

TEST_CASE("catenary chain: turned round, a distance which isn't given") {
	auto turned{line()};
	turned.insulators.front().at = -1.0;
	turned.connections.front().at = -1.0;
	catenary::reverse_chain(turned, lengths);
	// the insulator in the middle of the span, the connection 1.5 m from the pole it was by
	CHECK(turned.insulators.front().at < 0.0);
	CHECK(turned.connections.front().at == doctest::Approx(38.5));
}

TEST_CASE("catenary chain: turned round, the span to the anchor at the beginning is the one at the end") {
	auto turned{line()};
	turned.anchor_start = "k";
	turned.shared = {{"start", false}, {"p3", true}};
	turned.isolated = {true, false};
	catenary::reverse_chain(turned, lengths);
	CHECK(turned.anchor_start.empty());
	CHECK(turned.anchor_end == "k");
	CHECK(turned.isolated == std::array<bool, 2>{false, true});
	CHECK(turned.shared == std::vector<std::pair<std::string, bool>>{{"p0", false}, {"start", true}});
}

TEST_CASE("catenary chain: joined with another one, it takes over what stands in its spans") {
	auto joined{line()};
	joined.anchor_end = "k1";
	chain second;
	second.name = "b";
	second.power = "south";
	second.suspensions = {"q0", "q1", "q2"};
	second.anchor_end = "k2";
	second.middle = "q1";
	second.insulators.push_back({.after = "q0", .power = "north", .at = 3.0});
	second.insulators.push_back({.after = "q1", .power = "south", .at = 9.0});
	second.connections.push_back({.after = "q1", .card = "0642", .other = "a", .at = 5.0});
	second.connections.push_back({.after = "q1", .card = "0650", .other = "feeder", .at = 7.0});
	second.shared = {{"start", true}, {"q1", true}};
	catenary::append_chain(joined, second);
	CHECK(joined.name == "a");
	CHECK(joined.suspensions == std::vector<std::string>{"p0", "p1", "p2", "p3", "q0", "q1", "q2"});
	CHECK(joined.anchor_end == "k2");
	CHECK(joined.middle == "q1");
	REQUIRE(joined.insulators.size() == 3);
	CHECK(joined.insulators[1].after == "q0");
	CHECK(joined.insulators[1].power == "north");
	// written with the source of its own chain, it takes that of the chain it's in now
	CHECK(joined.insulators.back().after == "q1");
	CHECK(joined.insulators.back().power.empty());
	// the connection of the two parts is gone, the one to the feeder stays
	REQUIRE(joined.connections.size() == 2);
	CHECK(joined.connections.back().other == "feeder");
	CHECK(joined.shared == std::vector<std::pair<std::string, bool>>{{"p0", true}, {"q1", true}});
}

TEST_CASE("catenary chain: cut in two, each part keeps what stands in its spans and its supply") {
	auto const whole{line()};
	auto const first{catenary::chain_part(whole, 0, 2, true)};
	auto const second{catenary::chain_part(whole, 2, 4, false)};
	CHECK(first.power == "west");
	CHECK(first.insulators.empty());
	CHECK(first.connections.empty());
	CHECK(first.shared.size() == 1);
	// past the insulator, which went with the wires of its span
	CHECK(second.power == "east");
	CHECK(second.insulators.empty());
	REQUIRE(second.connections.size() == 1);
	CHECK(second.connections.front().after == "p2");
	CHECK(second.shared.empty());
}

TEST_CASE("catenary chain: the fittings of the span to the anchor are counted before they go") {
	auto anchored{line()};
	anchored.anchor_end = "k1";
	CHECK(catenary::loose_fittings(anchored, false) == 0);
	anchored.insulators.push_back({.after = "p3", .power = "", .at = 3.0});
	anchored.connections.push_back({.after = "p3", .card = "0642", .other = "x", .at = 5.0});
	CHECK(catenary::loose_fittings(anchored, true) == 0);
	CHECK(catenary::loose_fittings(anchored, false) == 2);

	catenary::reverse_chain(anchored, lengths);
	CHECK(anchored.insulators.size() == 1);
	CHECK(anchored.connections.size() == 1);
}

TEST_CASE("catenary chain: turned round, the single pair still goes to the same anchor") {
	auto turned{line()};
	turned.pairs = {{.number = 1, .end = true, .from = "p2"}};
	catenary::reverse_chain(turned, lengths);
	REQUIRE(turned.pairs.size() == 1);
	CHECK(turned.pairs.front().number == 1);
	CHECK(turned.pairs.front().from == "p2");
	CHECK_FALSE(turned.pairs.front().end);
}

TEST_CASE("catenary chain: joined with another one, it takes over its free wires, pairs and section break") {
	chain first;
	first.name = "a";
	first.suspensions = {"p0", "p1"};
	first.free_wires = {{"p0", true}};
	first.pairs = {{.number = 1, .end = false, .from = "p0"}, {.number = 2, .end = true, .from = "p1"}};
	first.section_break[1] = {.pole = "p0", .other = "gone"};
	chain second;
	second.name = "b";
	second.suspensions = {"q0", "q1", "q2", "q3", "q4"};
	second.free_wires = {{"q3", false}};
	second.pairs = {{.number = 1, .end = false, .from = "q0"}, {.number = 2, .end = true, .from = "q2"}};
	second.section_break[1] = {.pole = "q1", .other = "c"};
	catenary::append_chain(first, second);
	CHECK(first.free_wires == std::vector<std::pair<std::string, bool>>{{"p0", true}, {"q3", false}});
	// the single pairs towards the joined ends are gone
	REQUIRE(first.pairs.size() == 2);
	CHECK(first.pairs[0].from == "p0");
	CHECK(first.pairs[1].from == "q2");
	CHECK(first.section_break[1].pole == "q1");
	CHECK(first.section_break[1].other == "c");
}

TEST_CASE("catenary chain: cut in two, the free wires, pairs and section break go with their part") {
	chain whole;
	whole.name = "a";
	whole.suspensions = {"p0", "p1", "p2", "p3", "p4", "p5"};
	whole.free_wires = {{"p0", true}, {"p4", true}};
	whole.section_break[1] = {.pole = "p2", .other = "b"};
	auto const first{catenary::chain_part(whole, 0, 2, true)};
	auto const second{catenary::chain_part(whole, 2, 6, false)};
	CHECK(first.free_wires == std::vector<std::pair<std::string, bool>>{{"p0", true}});
	CHECK(second.free_wires == std::vector<std::pair<std::string, bool>>{{"p4", true}});
	CHECK_FALSE(catenary::has_section_break(first));
	CHECK(second.section_break[1].pole == "p2");
	// cut between its poles there is no section break left
	CHECK_FALSE(catenary::has_section_break(catenary::chain_part(whole, 0, 4, true)));
	CHECK_FALSE(catenary::has_section_break(catenary::chain_part(whole, 4, 6, false)));

	// a single pair from p1 to the end: through the whole second part
	whole.pairs = {{.number = 2, .end = true, .from = "p1"}};
	auto const before{catenary::chain_part(whole, 0, 3, true)};
	auto const after{catenary::chain_part(whole, 3, 6, false)};
	REQUIRE(before.pairs.size() == 1);
	CHECK(before.pairs.front().from == "p1");
	REQUIRE(after.pairs.size() == 1);
	CHECK(after.pairs.front().from == "p3");
	CHECK(after.pairs.front().number == 2);
	CHECK(catenary::chain_part(whole, 0, 1, true).pairs.empty());

	// and one from p4 to the start: through the whole first part
	whole.pairs = {{.number = 1, .end = false, .from = "p4"}};
	auto const start{catenary::chain_part(whole, 0, 3, true)};
	REQUIRE(start.pairs.size() == 1);
	CHECK(start.pairs.front().from == "p2");
	CHECK(catenary::chain_part(whole, 5, 6, false).pairs.empty());
}

TEST_CASE("catenary chain: a section break keeps its end from being joined and its chain from being turned round") {
	using enum catenary::join_obstacle;
	auto met{line()};
	met.section_break[1] = {.pole = "p0", .other = "b"};
	CHECK(catenary::joining_obstacle(met, 3, false) == clamped_end);
	CHECK(catenary::joining_obstacle(met, 0, true) == turned_break);
	CHECK(catenary::joining_obstacle(met, 0, false) == none);
	CHECK(catenary::joining_obstacle(line(), 0, true) == none);
}

TEST_CASE("catenary chain: nothing is put among the points of a section break") {
	chain made;
	made.suspensions = {"clamp", "p1", "middle", "p2", "p3", "p4", "q1", "between", "q2", "end"};
	CHECK_FALSE(catenary::inside_section_break(made, 0));
	CHECK_FALSE(catenary::inside_section_break(made, 10));
	made.section_break[0] = {.pole = "p1", .other = "b"};
	made.section_break[1] = {.pole = "q1", .other = "c"};
	for (std::size_t place = 0; place <= made.suspensions.size(); ++place)
		CHECK(catenary::inside_section_break(made, place) == (place < 4 || place > 6));
	// a pole which isn't in the chain: there is no break to keep
	made.section_break = {};
	made.section_break[1] = {.pole = "gone", .other = "c"};
	CHECK_FALSE(catenary::inside_section_break(made, 10));
}

TEST_CASE("catenary chain: a section break follows the name of the other chain, joined and cut") {
	auto met{line()};
	met.section_break[1] = {.pole = "p0", .other = "b"};
	CHECK_FALSE(catenary::repoint_section_breaks(met, "x", "c", nullptr));
	CHECK(catenary::repoint_section_breaks(met, "b", "c", nullptr));
	CHECK(met.section_break[1].other == "c");
	// cut in two: with the part which has the pole
	chain part;
	part.suspensions = {"r0", "r1"};
	CHECK_FALSE(catenary::repoint_section_breaks(met, "c", "d", &part));
	part.suspensions = {"p0", "r1"};
	CHECK(catenary::repoint_section_breaks(met, "c", "d", &part));
	CHECK(met.section_break[1].other == "d");
}
