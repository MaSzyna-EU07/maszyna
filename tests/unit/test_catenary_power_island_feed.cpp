#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_power.h"

#include <vector>

// the colour of a part of the circuit in the editor comes from the source that feeds it, not from the order of the parts (the user
// 2026-12-13: a track cut off by a disconnector shifted the colours of half the scenery)

namespace {

catenary_power::source feeding(char const *Name, int const Node) {
	catenary_power::source item;
	item.name = Name;
	item.node = Node;
	return item;
}

} // namespace

TEST_CASE("catenary power: a part of the circuit keeps its source when another part is cut off") {
	catenary_power::circuit circuit;
	// 0 - 1 - 2 - 3, fed from "A" at 0 and "B" at 3; the middle branch 1-2 is the disconnector
	for (int node = 0; node < 4; ++node)
		circuit.add_node();
	auto const disconnector{circuit.add_breaker(catenary_power::breaker{})};
	circuit.add_branch(0, 1, 0.1);
	circuit.add_branch(1, 2, 0.1, disconnector);
	circuit.add_branch(2, 3, 0.1);
	circuit.add_source(feeding("B", 3));
	circuit.add_source(feeding("A", 0));
	circuit.prepare();
	// joined: one part, the smallest of its sources
	CHECK(circuit.island_feed(0) == "A");
	CHECK(circuit.island_feed(3) == "A");
	// cut in the middle: each side keeps its own source, whatever number its part got
	circuit.breakers()[static_cast<std::size_t>(disconnector)].tripped = true;
	circuit.invalidate();
	circuit.prepare();
	CHECK(circuit.island_feed(0) == "A");
	CHECK(circuit.island_feed(3) == "B");
}

TEST_CASE("catenary power: a part with no source and one only shorted to the rails have no source") {
	catenary_power::circuit circuit;
	circuit.add_node();
	circuit.add_node();
	auto earth{feeding("E", 1)};
	earth.earth = true;
	circuit.add_source(earth);
	circuit.prepare();
	CHECK(circuit.island_feed(0).empty());
	CHECK(circuit.island_feed(1).empty());
}

// a source of the scenery with no disconnector of its own fed only the nearest of the chains which name it, the other track was left
// without a voltage (the review of #1463)
TEST_CASE("catenary power: a source of the scenery feeds each separate part which names it, not one behind an open disconnector") {
	auto const span = [](int const Chain, double const From, double const Aside) {
		catenary_power::span_input item;
		item.power = "S";
		item.chain = Chain;
		item.ends = {{{From, 0.0, Aside}, {From + 60.0, 0.0, Aside}}};
		return item;
	};
	// two tracks beside each other, and a part of the first one behind an open disconnector
	std::vector const spans{span(0, 0.0, 0.0), span(1, 0.0, 4.0), span(2, 60.0, 0.0)};
	catenary_power::link_input disconnector;
	disconnector.a = 0;
	disconnector.a_end = 1;
	disconnector.b = 2;
	disconnector.state = 1;
	catenary_power::source_input source;
	source.parameters.name = "S";
	catenary_power::mapping one;
	catenary_power::build(spans, {source}, one, {}, {disconnector});
	CHECK(one.branch[0] >= 0);
	CHECK(one.branch[1] < 0);
	CHECK(one.branch[2] < 0);
	source.each_part = true;
	catenary_power::mapping all;
	catenary_power::build(spans, {source}, all, {}, {disconnector});
	CHECK(all.branch[0] >= 0);
	CHECK(all.branch[1] >= 0);
	CHECK(all.branch[2] < 0);
}
