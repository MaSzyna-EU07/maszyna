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
