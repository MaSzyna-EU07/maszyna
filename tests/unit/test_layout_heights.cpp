// the heights of the lines taken from their tracks (editor/layout/layoutHeights.hpp, the command follow_heights): the grade line laid along
// the heights measured, the nodes and the turnouts at them, one step to undo, refused where no grade line fits

#include "stdafx.h"
#include "doctest.h"
#include "layout_fixture.h"
#include "editor/layout/layoutHeights.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <vector>

namespace {

using namespace test::layout_fixture;
using layout::height_sample;

double constexpr kLength{1000.0};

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
	for (double at = 0.0; at <= Line.solved.length; at += 1.0) {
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

TEST_CASE("layout heights: the diverging track goes with the grade of the line running into its turnout") {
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
	CHECK(model.state().find(made.start)->grade == doctest::Approx(-0.0015));
	CHECK(model.state().find(made.diverging)->solved.start.grade == doctest::Approx(-0.0015));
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
	heights.nodes[before.find(second.turnouts.front())->main_end] += 2.0;
	CHECK_FALSE(model.execute(heights).done);
	CHECK(model.state().same(before));
}

TEST_CASE("layout heights: the grade measured near a place, none where there is too little to measure") {
	std::vector<height_sample> const slope{{0.0, 10.0}, {5.0, 10.05}, {10.0, 10.1}, {100.0, 50.0}};
	auto const grade{layout::grade_near(slope, 0.0, 20.0)};
	REQUIRE(grade.has_value());
	CHECK(*grade == doctest::Approx(0.01));
	CHECK_FALSE(layout::grade_near(slope, 100.0, 20.0).has_value());
	CHECK_FALSE(layout::grade_near({}, 0.0, 20.0).has_value());
}
