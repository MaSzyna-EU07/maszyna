#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <sstream>
#include <string>
#include <vector>

#include "utilities/parser.h"
#include "world/TractionTail.h"
#include "world/catenary_solver.h"

// the Y rope at a suspension of low system height and at a suspension marked to have none: below 1 m the shortest Y of
// the table of the type (card 23-0587, execution 7 for messenger 120), and "noy start|end" of a span, which the editor
// writes for a suspension with "no_y"

namespace {

// a net like YwsC120-2C: Y 16 m in the spans from 42 m, 7 m in the shorter ones
catenary::network_type yws() {
	catenary::network_type type;
	type.symbol = "YwsC120-2C";
	type.messenger_tension = 15760.0;
	type.hanger_mass = 0.35;
	type.y_tension = 2000.0;
	type.y_mass = 0.23;
	type.y_length_by_span = {{42.0, 16.0}, {0.0, 7.0}};
	return type;
}

catenary::span_input span60() {
	catenary::span_input input;
	input.length = 60.0;
	input.hanger_gaps = {3.0, 3.0, 8.0, 8.0, 8.0, 8.0, 8.0, 8.0, 3.0, 3.0};
	return input;
}

} // namespace

TEST_CASE("catenary Y: below 1 m of system height the shortest Y of the type") {
	auto const type{yws()};
	CHECK(type.y_length(60.0, 1.70) == doctest::Approx(16.0));
	CHECK(type.y_length(60.0, 1.00) == doctest::Approx(16.0));
	CHECK(type.y_length(60.0, 0.95) == doctest::Approx(7.0));
	CHECK(type.y_length(30.0, 0.80) == doctest::Approx(7.0));
	// without the height: as before, by the span alone
	CHECK(type.y_length(60.0) == doctest::Approx(16.0));

	// a type without a short Y in its table (2C120-2C-3: 22 m from 51 m, 14 m below): the shortest is 14 m
	auto heavy{yws()};
	heavy.y_length_by_span = {{51.0, 22.0}, {0.0, 14.0}};
	CHECK(heavy.y_length(60.0, 0.9) == doctest::Approx(14.0));
	// never longer than by the span
	heavy.y_length_by_span = {{51.0, 22.0}};
	CHECK(heavy.y_length(40.0, 0.9) == doctest::Approx(0.0));
}

TEST_CASE("catenary Y: the solver takes a Y length of its own at each support") {
	auto const type{yws()};
	auto input{span60()};
	auto const both{catenary::solve_span(type, input, 4.0)};
	CHECK(both.y_half_start.reach == doctest::Approx(8.0));
	CHECK(both.y_half_end.reach == doctest::Approx(8.0));
	CHECK(both.y_length == doctest::Approx(16.0));

	input.y_length_start = 7.0;
	auto const shorter{catenary::solve_span(type, input, 4.0)};
	CHECK(shorter.y_half_start.reach == doctest::Approx(3.5));
	CHECK(shorter.y_half_end.reach == doctest::Approx(8.0));
	CHECK(shorter.y_length == doctest::Approx(16.0));
	auto const onfirst{std::count_if(shorter.hangers.begin(), shorter.hangers.end(), [](auto const &H) { return H.on_y && H.x < 30.0; })};
	auto const onlast{std::count_if(shorter.hangers.begin(), shorter.hangers.end(), [](auto const &H) { return H.on_y && H.x > 30.0; })};
	CHECK(onfirst == 1);
	CHECK(onlast == 2);

	// no Y at all at the first support: a length of 0
	input.y_length_start = 0.0;
	auto const none{catenary::solve_span(type, input, 4.0)};
	CHECK(none.y_half_start.reach == doctest::Approx(0.0));
	CHECK(none.y_start.empty());
	CHECK(none.y_half_end.reach == doctest::Approx(8.0));
}

TEST_CASE("traction tail: noy survives a load and a save, and an older span has none") {
	auto read = [](std::string const &Text) {
		cParser parser(Text, cParser::buffer_TEXT);
		traction_tail tail;
		read_traction_tail(parser, glm::dvec3{0.0}, tail);
		return tail;
	};
	auto write = [](traction_tail const &Tail) {
		std::ostringstream output;
		write_traction_tail(output, Tail);
		return output.str();
	};
	auto const loaded{read("type YwsC120-2C noy end endtraction")};
	CHECK_FALSE(loaded.no_y[0]);
	CHECK(loaded.no_y[1]);
	auto const written{write(loaded)};
	CHECK(written == "type YwsC120-2C noy end ");
	CHECK(read(written + "endtraction").no_y == loaded.no_y);
	CHECK_FALSE(read("type YwsC120-2C endtraction").no_y[1]);
}
