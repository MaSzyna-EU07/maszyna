#include "stdafx.h"
#include "doctest.h"
#include "editor/editorWideTurn.hpp"

#include <cmath>
#include <numbers>

namespace
{

// from one track back along the one beside it
alignment::design back(double const Apart)
{
	alignment::design design;
	design.speed = 40.0;
	design.start = {0.0, 0.0, 0.0};
	design.start_direction = {0.0, 1.0};
	design.end = {Apart, 0.0, 0.0};
	design.end_direction = {0.0, -1.0};
	design.vertices = {alignment::vertex{}};
	design.vertices.front().radius = 1e6;
	return design;
}

} // namespace

TEST_CASE("wide turn: a half circle given one vertex gets two at once and can be laid")
{
	auto design{back(600.0)};
	alignment::wide_turn turn;
	CHECK_FALSE(turn.joined(design));
	turn.settle(design);
	CHECK(design.vertices.size() == 2);
	CHECK(turn.joined(design));
	auto const laid{alignment::compute(design)};
	REQUIRE(laid.valid);
	REQUIRE(laid.curves.size() == 2);
	CHECK(laid.curves.front().radius == doctest::Approx(300.0).epsilon(0.02));
}

TEST_CASE("wide turn: dragging either vertex slides the turn as a whole")
{
	auto design{back(600.0)};
	alignment::wide_turn turn;
	turn.settle(design);
	auto const &from{design};
	auto const by{50.0};
	for (auto const atend : {false, true})
	{
		auto slid{from};
		auto const &vertex{atend ? from.vertices.back() : from.vertices.front()};
		turn.slide(slid, from, atend, {atend ? 600.0 : 0.0, vertex.offset + by}, true);
		turn.settle(slid);
		auto const laid{alignment::compute(slid)};
		CHECK(laid.valid);
		CHECK(slid.vertices.front().offset == doctest::Approx(from.vertices.front().offset + by).epsilon(0.001));
		CHECK(slid.vertices.back().offset == doctest::Approx(from.vertices.back().offset + by).epsilon(0.001));
		CHECK(slid.vertices.front().radius == doctest::Approx(from.vertices.front().radius).epsilon(0.001));
	}
}

TEST_CASE("wide turn: a radius changed on one half goes for the whole curve")
{
	auto design{back(600.0)};
	alignment::wide_turn turn;
	turn.settle(design);
	design.vertices.back().radius = 200.0;
	turn.follow(design, 1);
	turn.settle(design);
	CHECK(design.vertices.front().radius == doctest::Approx(200.0));
	CHECK(design.vertices.back().radius == doctest::Approx(200.0));
	CHECK(alignment::compute(design).valid);
}

TEST_CASE("wide turn: two curves of their own aren't taken for one")
{
	auto design{back(600.0)};
	alignment::wide_turn turn;
	turn.settle(design);
	design.vertices.front().radius = 200.0;
	turn.follow(design, 0);
	turn.settle(design);
	alignment::wide_turn other;
	other.recognise(design, alignment::compute(design));
	CHECK_FALSE(other.joined(design));
	turn.reset();
	CHECK_FALSE(turn.joined(design));
}

TEST_CASE("last laid: a design which can't be laid goes back to the last one which could")
{
	auto design{back(600.0)};
	alignment::wide_turn turn;
	turn.settle(design);
	alignment::last_laid laid;
	CHECK_FALSE(laid.restore(design));
	laid.keep(design, alignment::compute(design));
	CHECK(laid.kept());
	auto const kept{design.vertices.front().offset};
	design.vertices.front().offset = -50.0;
	laid.keep(design, {});
	CHECK(laid.restore(design));
	CHECK(laid.restored());
	CHECK(design.vertices.front().offset == kept);
	laid.keep(design, alignment::compute(design));
	CHECK_FALSE(laid.restored());
}

TEST_CASE("wide turn: the curve between two straights gets the vertices it takes, where they lie")
{
	auto const between{back(600.0)};
	alignment::vertex whole;
	whole.radius = 250.0;
	auto const kPi{std::numbers::pi};
	auto const halves{alignment::turn_vertices(between, whole, kPi)};
	REQUIRE(halves.size() == 2);
	CHECK(halves.front().position.x == doctest::Approx(0.0));
	CHECK(halves.back().position.x == doctest::Approx(600.0));
	CHECK(halves.front().radius > 280.0);
	CHECK(alignment::turn_vertices(between, whole, 0.5 * kPi).size() == 1);
	whole.compound = true;
	CHECK(alignment::turn_vertices(between, whole, kPi).size() == 1);
}

TEST_CASE("wide turn: a curve read from its paths is halved where it lies")
{
	// as laid: 240 degrees with no straight at either end of it
	alignment::design laid;
	laid.speed = 100.0;
	laid.start = {0.0, 0.0, 0.0};
	laid.start_direction = {0.0, 1.0};
	laid.end = {207.65609, 0.0, -119.65238};
	laid.end_direction = glm::normalize(glm::dvec2{-0.865164385, -0.501488371});
	alignment::vertex half;
	half.radius = 150.006;
	half.transition_in = 42.0;
	half.cant = 75.0;
	half.offset = 281.0578;
	laid.vertices.assign(2, half);
	std::swap(laid.vertices.back().transition_in, laid.vertices.back().transition_out);
	auto const line{alignment::compute(laid)};
	REQUIRE(line.valid);
	auto read{laid};
	half.transition_out = 42.0;
	half.offset = 0.0;
	read.vertices = {half};
	alignment::wide_turn turn;
	auto const angle{std::numbers::pi + std::atan2(0.865164385, 0.501488371)};
	REQUIRE(turn.take(read, -angle, line.length));
	CHECK(read.vertices.front().radius == doctest::Approx(150.006).epsilon(1e-5));
	CHECK(read.vertices.front().offset == doctest::Approx(281.0578).epsilon(1e-5));
	CHECK(read.vertices.back().offset == doctest::Approx(281.0578).epsilon(1e-5));
}
