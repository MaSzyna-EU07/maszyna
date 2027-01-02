// the heights of the lines taken from their tracks (editor/layout/layoutHeights.hpp, the command follow_heights): the grade line laid along
// the heights measured, the nodes and the turnouts at them, one step to undo, refused where no grade line fits

#include "stdafx.h"
#include "doctest.h"
#include "layout_fixture.h"
#include "editor/layout/layoutHeights.hpp"
#include "utilities/stepped.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <vector>

namespace {

using namespace test::layout_fixture;
using layout::height_sample;

double constexpr kLength{1000.0};

// the line of no turnout starting at the node, Else if there's none
layout::line_id line_from(layout::network const &Network, layout::node_id const Node, layout::line_id const Else) {
	auto result{Else};
	for (auto const &[id, line] : Network.lines()) {
		if (line.turnout == layout::turnout_id::none && line.start == Node) {
			result = id;
		}
	}
	return result;
}

// a straight of 1000 m along x at the height of 100 m
layout::create_line level_line() {
	layout::create_line result;
	result.start = {0.0, 100.0, 0.0};
	result.end = {kLength, 100.0, 0.0};
	result.category = line_class();
	return result;
}

// the ground the tracks went onto: a rise of 5 per mille rounded into a fall of 3 per mille by a curve of 10 km, 80 m long
double ground(double const X) {
	double constexpr from{460.0};
	double constexpr radius{10000.0};
	double constexpr length{80.0};
	auto const along{std::clamp(X - from, 0.0, length)};
	return 101.0 + 0.005 * std::min(X, from) + 0.005 * along - along * along / (2.0 * radius) - 0.003 * std::max(0.0, X - from - length);
}

// what the tracks of all the lines of the model tell on that ground
layout::follow_heights measured(layout::network const &Network) {
	layout::follow_heights result;
	for (auto const &[id, node] : Network.nodes()) {
		result.nodes[id] = ground(node.position.x);
	}
	for (auto const &[id, line] : Network.lines()) {
		for (int i = 0; i <= 200; ++i) {
			auto const at{line.solved.length * i / 200.0};
			result.lines[id].emplace_back(at, ground(line.solved.position(at).x));
		}
	}
	return result;
}

double farthest_off(layout::line const &Line) {
	double result{0.0};
	for (auto const at : stepped(0.0, Line.solved.length, 1.0)) {
		result = std::max(result, std::abs(Line.solved.elevation(at) - ground(Line.solved.position(at).x)));
	}
	return result;
}

} // namespace

TEST_CASE("layout heights: a line takes the heights of its tracks, its ends with them, one step taken back and brought again") {
	layout::model model;
	REQUIRE(model.execute(level_line()).done);
	auto const before{model.state()};
	auto const taken{model.execute(measured(before))};
	CAPTURE(reasons_of(taken));
	REQUIRE(taken.done);
	check_invariants(model.state());
	auto const &line{model.state().lines().begin()->second};
	CHECK(farthest_off(line) < 0.06);
	CHECK_FALSE(line.shape.grades.empty());
	CHECK(line.shape.vertices == before.lines().begin()->second.shape.vertices);
	CHECK(model.state().find(line.start)->position.y == doctest::Approx(ground(0.0)));
	CHECK(model.state().find(line.end)->position.y == doctest::Approx(ground(kLength)));
	auto const after{model.state()};
	REQUIRE(model.undo());
	CHECK(model.state().same(before));
	REQUIRE(model.redo());
	CHECK(model.state().same(after));
}

TEST_CASE("layout heights: a turnout in the line goes with it, the lines on both sides keep its grade at its ends") {
	for (auto const chainage : {200.0, 480.0, 700.0}) {
		CAPTURE(chainage);
		layout::model model;
		REQUIRE(model.execute(level_line()).done);
		layout::insert_turnout turnout;
		turnout.line = model.state().lines().begin()->first;
		turnout.chainage = chainage;
		turnout.type = "Rz 60E1-300-1:9";
		auto const laid{model.execute(turnout)};
		CAPTURE(reasons_of(laid));
		REQUIRE(laid.done);
		auto const taken{model.execute(measured(model.state()))};
		CAPTURE(reasons_of(taken));
		REQUIRE(taken.done);
		check_invariants(model.state());
		for (auto const &[id, line] : model.state().lines()) {
			CAPTURE(layout::number(id));
			CHECK(farthest_off(line) < 0.08);
		}
	}
}

TEST_CASE("layout heights: turnouts one right after another over the crest, no grade breaking between them by more than the nodes let") {
	for (auto const chainage : {400.0, 420.0, 440.0, 455.0, 470.0, 480.0, 495.0}) {
		CAPTURE(chainage);
		layout::model model;
		REQUIRE(model.execute(level_line()).done);
		layout::insert_turnout turnout;
		turnout.line = model.state().lines().begin()->first;
		turnout.chainage = chainage;
		turnout.type = "Rz 60E1-300-1:9";
		for (int i = 0; i < 3; ++i) {
			auto const laid{model.execute(turnout)};
			CAPTURE(reasons_of(laid));
			REQUIRE(laid.done);
			// the next one half a metre past the end of this one
			auto const end{model.state().find(laid.turnouts.front())->main_end};
			turnout.chainage = 0.5;
			turnout.hand = -turnout.hand;
			turnout.line = line_from(model.state(), end, turnout.line);
		}
		auto const taken{model.execute(measured(model.state()))};
		CAPTURE(reasons_of(taken));
		CHECK(taken.done);
		check_invariants(model.state());
	}
}

TEST_CASE("layout heights: two lines meeting on the crest go on into each other within what the node lets") {
	for (auto const chainage : stepped(300.0, 700.0, 7.0)) {
		CAPTURE(chainage);
		layout::model model;
		REQUIRE(model.execute(level_line()).done);
		REQUIRE(model.execute(layout::split_line{model.state().lines().begin()->first, chainage}).done);
		// the tracks a few centimetres off the ground, as the ones side by side are put level with each other
		auto heights{measured(model.state())};
		for (auto &[id, samples] : heights.lines) {
			for (auto &sample : samples) {
				sample.elevation += 0.02 * std::sin(0.05 * sample.chainage);
			}
		}
		auto const taken{model.execute(heights)};
		CAPTURE(reasons_of(taken));
		CHECK(taken.done);
		check_invariants(model.state());
	}
}

TEST_CASE("layout heights: a turnout lies in the plane of its main track, whatever the grade of the line running into it") {
	layout::model model;
	REQUIRE(model.execute(level_line()).done);
	auto const line{model.state().lines().begin()->first};
	layout::insert_turnout turnout;
	turnout.line = line;
	turnout.chainage = 500.0;
	turnout.type = "Rz 60E1-300-1:9";
	auto const laid{model.execute(turnout)};
	REQUIRE(laid.done);
	// the grade before the turnout changed by 1.5 per mille, under what needs a vertical curve
	auto const graded{model.execute(layout::set_grades{line, {{300.0, 100.3, 2000.0}}})};
	CAPTURE(reasons_of(graded));
	REQUIRE(graded.done);
	auto const &made{*model.state().find(laid.turnouts.front())};
	auto const &main{model.state().find(made.main)->solved};
	auto const &diverging{model.state().find(made.diverging)->solved};
	CHECK(diverging.start.grade == doctest::Approx(main.start.grade));
	CHECK(model.state().find(made.diverging_end)->position.y == doctest::Approx(100.0).epsilon(1e-9));
}

TEST_CASE("layout heights: taken once more they change nothing, and nothing is added to undo") {
	layout::model model;
	REQUIRE(model.execute(level_line()).done);
	auto const before{model.state()};
	layout::follow_heights same;
	for (auto const &[id, node] : before.nodes()) {
		same.nodes[id] = node.position.y;
	}
	auto const steps{model.undoable()};
	CHECK_FALSE(model.execute(same).done);
	CHECK(model.undoable() == steps);
	CHECK(model.state().same(before));
}

TEST_CASE("layout heights: refused whole where no grade line fits between the turnouts, the model as it was") {
	layout::model model;
	REQUIRE(model.execute(level_line()).done);
	layout::insert_turnout turnout;
	turnout.line = model.state().lines().begin()->first;
	turnout.chainage = 300.0;
	turnout.type = "Rz 60E1-300-1:9";
	auto const first{model.execute(turnout)};
	REQUIRE(first.done);
	// the next one 5 m past the end of the first, so the line between them has no room for a vertical curve
	auto const end{model.state().find(model.state().find(first.turnouts.front())->main_end)->position.x};
	for (auto const &[id, line] : model.state().lines()) {
		if (line.turnout == layout::turnout_id::none && std::abs(line.solved.start.position.x - end) < 1e-6) {
			turnout.line = id;
		}
	}
	turnout.chainage = 5.0;
	auto const second{model.execute(turnout)};
	CAPTURE(reasons_of(second));
	REQUIRE(second.done);
	auto const before{model.state()};
	auto heights{measured(before)};
	// two metres up in the five between them
	heights.nodes[before.find(second.turnouts.front())->start] += 2.0;
	heights.nodes[before.find(second.turnouts.front())->main_end] += 2.0;
	CHECK_FALSE(model.execute(heights).done);
	CHECK(model.state().same(before));
}

TEST_CASE("layout heights: a short line between two turnouts has a grade line keeping the grades of both") {
	for (auto const length : {1.0, 6.0, 9.0, 30.0}) {
		for (auto const &[start, end, rise] : {std::array{0.0, 0.0, 0.0}, std::array{-0.009, -0.0092, -0.0091}, std::array{0.004, -0.002, 0.001}, std::array{0.003, 0.003, 0.0}, std::array{-0.0137, -0.001, -0.006}}) {
			CAPTURE(length);
			CAPTURE(start);
			CAPTURE(end);
			layout::height_end const from{100.0, start};
			layout::height_end const to{100.0 + rise * length, end};
			auto const breaks{layout::between_ends(length, from, to, line_class())};
			REQUIRE(breaks.has_value());
			layout::line_shape shape;
			shape.grades = *breaks;
			layout::end_condition first;
			first.position = {0.0, from.elevation, 0.0};
			layout::end_condition last;
			last.position = {length, to.elevation, 0.0};
			auto const solved{layout::solve(shape, first, last)};
			REQUIRE(solved.valid());
			// half of what a node lets the grade break by: the line on the other side of it may be as far off the other way
			CHECK(std::abs(solved.start.grade - start) < 0.001);
			CHECK(std::abs(solved.end.grade - end) < 0.001);
		}
	}
	// a step of a metre in six has none
	CHECK_FALSE(layout::between_ends(6.0, {100.0, 0.0}, {101.0, 0.0}, line_class()).has_value());
}

TEST_CASE("layout heights: the grade measured near a place, none where there is too little to measure") {
	std::vector<height_sample> const slope{{0.0, 10.0}, {5.0, 10.05}, {10.0, 10.1}, {100.0, 50.0}};
	auto const grade{layout::grade_near(slope, 0.0, 20.0)};
	REQUIRE(grade.has_value());
	CHECK(*grade == doctest::Approx(0.01));
	CHECK_FALSE(layout::grade_near(slope, 100.0, 20.0).has_value());
	CHECK_FALSE(layout::grade_near({}, 0.0, 20.0).has_value());
}
