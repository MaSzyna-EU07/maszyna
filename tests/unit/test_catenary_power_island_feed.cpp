#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_power.h"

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
