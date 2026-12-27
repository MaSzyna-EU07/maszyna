#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <vector>

#include "world/catenary_network.h"
#include "world/catenary_solver.h"

// a long span of low system height: the messenger sank to the contact wires and was drawn flat just over them

namespace {

catenary::network_definition c1202c() {
	catenary::network_definition definition;
	definition.type.symbol = "C120-2C";
	definition.type.messenger_tension = 13480.0;
	return definition;
}

// the hangers of a span drawn between suspensions of these system heights
std::vector<double> hangers(std::vector<double> const &Gaps, double const Start, double const End) {
	auto length{0.0};
	for (auto const gap : Gaps) {
		length += gap;
	}
	catenary::span_points points;
	points.contact_start = {0.0, 5.5, 0.0};
	points.contact_end = {length, 5.5, 0.0};
	points.messenger_start = {0.0, 5.5 + Start, 0.0};
	points.messenger_end = {length, 5.5 + End, 0.0};
	catenary::span_solution solution;
	std::string error;
	REQUIRE(catenary::solve_span_points(c1202c(), Gaps, points, true, true, solution, error));
	std::vector<double> lengths;
	for (auto const &hanger : solution.result.hangers) {
		lengths.push_back(hanger.length);
	}
	return lengths;
}

// card 0010, table 1
std::vector<double> const span58{2, 3.5, 3.5, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3.5, 3.5, 2};
std::vector<double> const span62{2, 3.5, 3.5, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3.5, 3.5, 2};

} // namespace

TEST_CASE("catenary: the messenger of a long span of low system height keeps its curve over the contact wires") {
	for (auto const &lengths : {hangers(span58, 0.6, 0.6), hangers(span58, 0.8, 0.8), hangers(span62, 0.6, 1.7)}) {
		auto const lowest{std::ranges::min_element(lengths)};
		CHECK(*lowest == doctest::Approx(0.3).epsilon(0.01));
		// one lowest place, up from it to both ends: no flat piece
		for (auto it = std::next(lengths.begin()); it != lengths.end(); ++it) {
			CHECK((it <= lowest ? *it < *std::prev(it) + 1e-6 : *it > *std::prev(it) - 1e-6));
		}
		CHECK(std::ranges::count_if(lengths, [&lowest](double const Length) { return Length < *lowest + 1e-3; }) <= 2);
	}
	CHECK(std::ranges::min(hangers(span58, 0.4, 0.4)) == doctest::Approx(0.2).epsilon(0.01)); // half of a lower one
}

TEST_CASE("catenary: a span with room for its sag stays as it was") {
	catenary::span_input input;
	input.length = 58.0;
	input.hanger_gaps = span58;
	input.height_start = 1.3;
	input.height_end = 1.3;
	auto const plain{catenary::solve_span(c1202c().type, input, 4.0)};
	auto const above{catenary::SolveSpanAbove(c1202c().type, input, 4.0)};
	CHECK(above.sag == plain.sag);
	CHECK(std::ranges::min(hangers(span58, 1.3, 1.3)) == doctest::Approx(0.43).epsilon(0.02));
}
