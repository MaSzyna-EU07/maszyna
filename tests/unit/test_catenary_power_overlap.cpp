#include "stdafx.h"
#include "doctest.h"

#include <vector>

#include "world/catenary_power.h"

// a shorted tension overlap of two chains whose poles are staggered: no end of one span lies within 3 m of an end of the
// other, yet the connector 0640 shorts them, so the circuit joins their nearest ends (the user 2026-12-13: the connector was
// drawn, the current didn't go)

namespace {

catenary_power::span_input span(int const Chain, double const From, double const To) {
	catenary_power::span_input input;
	input.power = "S";
	input.chain = Chain;
	input.ends[0][0] = From;
	input.ends[1][0] = To;
	input.ends[0][2] = Chain * 0.3;
	input.ends[1][2] = Chain * 0.3;
	return input;
}

std::vector<catenary_power::source_input> source() {
	catenary_power::source_input item;
	item.parameters.name = "S";
	std::vector<catenary_power::source_input> sources;
	sources.push_back(item);
	return sources;
}

} // namespace

TEST_CASE("catenary power: a shorted overlap on staggered poles joins the chains") {
	// chain 0 fed at x = 0, spans 0-60-120; chain 1 starts 23 m further, spans 83-143-203, side by side from 83 to 120
	std::vector spans{span(0, 0.0, 60.0), span(0, 60.0, 120.0), span(1, 83.0, 143.0), span(1, 143.0, 203.0)};
	spans[0].next[1] = 1;
	spans[1].next[0] = 0;
	spans[1].nextend[0] = 1;
	spans[2].next[1] = 3;
	spans[3].next[0] = 2;
	spans[3].nextend[0] = 1;
	spans[1].parallel.push_back(2);
	spans[2].parallel.push_back(1);
	catenary_power::mapping result;
	catenary_power::build(spans, source(), result);
	CHECK(result.branch[0] >= 0);
	CHECK(result.branch[2] >= 0);
	CHECK(result.branch[3] >= 0);
}

TEST_CASE("catenary power: chains side by side without a parallel entry stay apart") {
	std::vector spans{span(0, 0.0, 60.0), span(0, 60.0, 120.0), span(1, 83.0, 143.0)};
	spans[0].next[1] = 1;
	spans[1].next[0] = 0;
	spans[1].nextend[0] = 1;
	catenary_power::mapping result;
	catenary_power::build(spans, source(), result);
	CHECK(result.branch[0] >= 0);
	CHECK(result.branch[2] < 0);
}
