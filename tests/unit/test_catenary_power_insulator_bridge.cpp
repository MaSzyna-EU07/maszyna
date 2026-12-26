#include "stdafx.h"
#include "doctest.h"

#include <vector>

#include "world/catenary_power.h"

// a disconnector with "from" and "to" at the same point bridges the section insulator there: the circuit gets a branch from
// end 0 to end 1 of the span with the gap (catenary_disconnector_ends), in parallel with the two halves around the gap. Closed it
// carries the current past the insulator, open it adds nothing, earthed it earths the side after the insulator (the review of #789)

namespace {

// one span 0-60 m with a section insulator in its middle, fed from the substation "S" at its end 0
catenary_power::mapping bridged(int const State) {
	catenary_power::span_input span;
	span.power = "S";
	span.chain = 0;
	span.ends[1][0] = 60.0;
	span.gap[0] = 0.45;
	span.gap[1] = 0.55;
	std::vector spans{span};
	catenary_power::source_input source;
	source.parameters.name = "S";
	std::vector sources{source};
	catenary_power::link_input link;
	link.name = "od1";
	link.a = 0;
	link.a_end = 0;
	link.b = 0;
	link.b_end = 1;
	link.state = State;
	std::vector links{link};
	catenary_power::mapping result;
	catenary_power::build(spans, sources, result, {}, links);
	result.network.prepare();
	return result;
}

// the node of the side after the insulator
int after(catenary_power::mapping const &Result) {
	REQUIRE(Result.branch_after.size() == 1);
	REQUIRE(Result.branch_after[0] >= 0);
	return Result.network.branches()[static_cast<std::size_t>(Result.branch_after[0])].b;
}

} // namespace

TEST_CASE("catenary power: a closed disconnector across a section insulator feeds the side after it") {
	auto const result{bridged(0)};
	CHECK(result.network.island_fed(after(result)));
	CHECK_FALSE(result.network.island_earthed(after(result)));
}

TEST_CASE("catenary power: an open disconnector across a section insulator leaves the side after it without current") {
	auto const result{bridged(1)};
	// the side after the insulator has no source: it stays out of the circuit, no branch (mapping::branch_after -1)
	REQUIRE(result.branch_after.size() == 1);
	CHECK(result.branch_after[0] < 0);
	CHECK(result.branch[0] >= 0);
}

TEST_CASE("catenary power: an earthed disconnector across a section insulator earths the side after it") {
	auto const result{bridged(2)};
	CHECK(result.network.island_earthed(after(result)));
}
