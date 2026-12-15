#include "stdafx.h"

#include "doctest.h"

#include "editor/editorRoadGrade.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

// the grade line of a road evened out and rounded off (editor/editorRoadGrade.cpp), which the window of the vertical profile of
// the road tool makes its operations with

namespace
{

// the steepest grade between two samples next to each other, as a share
double steepest(std::vector<double> const &Heights, double const Step)
{
	double most{0.0};
	for (std::size_t i = 1; i < Heights.size(); ++i)
		most = std::max(most, std::abs(Heights[i] - Heights[i - 1]) / Step);
	return most;
}

// a road Length metres long sampled every 2 m, its heights by Height(run)
template <typename Height_>
std::vector<double> sampled(double const Length, Height_ const &Height)
{
	std::vector<double> heights;
	auto const count{static_cast<int>(std::lround(Length / 2.0))};
	for (int sample = 0; sample <= count; ++sample)
		heights.push_back(Height(2.0 * static_cast<double>(sample)));
	return heights;
}

} // namespace

TEST_CASE("road grade: ends further apart in height than the grade set lets them be get the mean grade between them")
{
	// 500 m climbing 50 m with 6% set: the mean grade needed is 10%
	auto const within{road_grade::allow(0.06, 20.0, 500.0)};
	CHECK_FALSE(within.raised);
	CHECK(within.grade == 0.06);
	auto const over{road_grade::allow(0.06, 50.0, 500.0)};
	CHECK(over.raised);
	CHECK(over.grade == doctest::Approx(0.10));
	// down as well as up
	auto const down{road_grade::allow(0.06, -50.0, 500.0)};
	CHECK(down.raised);
	CHECK(down.grade == doctest::Approx(0.10));
	// just what the ends need is not more than set
	CHECK_FALSE(road_grade::allow(0.10, 50.0, 500.0).raised);
	// a stretch of no length, or a rise which isn't a number, leaves the grade as set
	CHECK_FALSE(road_grade::allow(0.06, 50.0, 0.0).raised);
	CHECK(road_grade::allow(0.06, std::nan(""), 500.0).grade == 0.06);
}

TEST_CASE("road grade: evened out with the grade its ends need, a road has no piece steeper than that")
{
	// the road of the review: 500 m climbing 50 m, a hump in the middle, evened out with 6% set
	auto const road{sampled(500.0, [](double const Run) { return 100.0 + 0.1 * Run + 3.0 * std::sin(Run / 40.0); })};
	auto const rise{road.back() - road.front()};
	// with the grade as set the clamps can't all hold, and what is over ends up between the first two samples: some 20 m in 2 m
	auto const piled{road_grade::even_out(road, 2.0, {0.06, 2500.0, 1500.0})};
	CHECK(std::abs(piled[1] - piled[0]) > 10.0);
	// with the grade the ends allow it is a line of one grade between them
	auto const grade{road_grade::allow(0.06, rise, 500.0)};
	REQUIRE(grade.raised);
	auto const evened{road_grade::even_out(road, 2.0, {grade.grade, 2500.0, 1500.0})};
	REQUIRE(evened.size() == road.size());
	CHECK(evened.front() == road.front());
	CHECK(evened.back() == road.back());
	CHECK(steepest(evened, 2.0) <= grade.grade + 1e-9);
	CHECK(std::abs(evened[1] - evened[0]) == doctest::Approx(grade.grade * 2.0).epsilon(1e-6));
	for (std::size_t i = 0; i < evened.size(); ++i)
		CHECK(evened[i] == doctest::Approx(road.front() + rise * static_cast<double>(i) / static_cast<double>(evened.size() - 1)).epsilon(1e-9));
}

TEST_CASE("road grade: a road within the grade set is evened out to it and to the radii, its ends left where they are")
{
	// 600 m with bumps steeper than 6% in places and sharper than the radii, its ends 12 m apart: 2% on the whole
	auto const road{sampled(600.0, [](double const Run) { return 50.0 + 0.02 * Run + 4.0 * std::sin(Run / 15.0); })};
	REQUIRE(steepest(road, 2.0) > 0.20);
	auto const grade{road_grade::allow(0.06, road.back() - road.front(), 600.0)};
	CHECK_FALSE(grade.raised);
	road_grade::limits const limits{grade.grade, 2500.0, 1500.0};
	auto const evened{road_grade::even_out(road, 2.0, limits)};
	CHECK(evened.front() == road.front());
	CHECK(evened.back() == road.back());
	CHECK(steepest(evened, 2.0) <= 0.06 + 1e-9);
	// the bends away from the ends, which stay and so may leave a kink beside them: no sharper than the radii, by a margin
	// of what the last pass of the clamps may have moved
	for (std::size_t i = 3; i + 3 < evened.size(); ++i)
	{
		auto const bend{evened[i - 1] - 2.0 * evened[i] + evened[i + 1]};
		CHECK(bend <= 4.0 / limits.sag * 1.5 + 1e-6);
		CHECK(bend >= -4.0 / limits.crest * 1.5 - 1e-6);
	}
	// a road which is a line of one grade already stays as it is
	auto const line{sampled(300.0, [](double const Run) { return 10.0 + 0.03 * Run; })};
	auto const same{road_grade::even_out(line, 2.0, {0.06, 2500.0, 1500.0})};
	for (std::size_t i = 0; i < line.size(); ++i)
		CHECK(same[i] == doctest::Approx(line[i]).epsilon(1e-12));
	// two samples or fewer have nothing between them to even out
	CHECK(road_grade::even_out({1.0, 9.0}, 2.0, {0.06, 2500.0, 1500.0}) == std::vector<double>{1.0, 9.0});
	CHECK(road_grade::even_out({}, 2.0, {0.06, 2500.0, 1500.0}).empty());
}

TEST_CASE("road grade: a vertical curve rounds off where two grades meet, as long as its radius asks for")
{
	// +2% coming in at 100 m, -3% going out at 300 m, which meet at 220 m: a crest
	road_grade::grade_point const first{100.0, 50.0, 0.02};
	road_grade::grade_point const last{300.0, 50.0, -0.03};
	auto const curve{road_grade::curve_between(first, last, 2000.0)};
	REQUIRE(curve.fits);
	CHECK(curve.meet == doctest::Approx(220.0));
	// R times the change of the grade: 2000 m * 5% = 100 m, half of it each side of the meeting point
	CHECK(curve.length == doctest::Approx(100.0));
	CHECK(curve.start == doctest::Approx(170.0));
	CHECK(curve.radius() == doctest::Approx(2000.0));
	// the ends of the stretch stay where they are, with the grades coming in and going out
	CHECK(curve.at(100.0).height == doctest::Approx(50.0));
	CHECK(curve.at(100.0).grade == doctest::Approx(0.02));
	CHECK(curve.at(300.0).height == doctest::Approx(50.0));
	CHECK(curve.at(300.0).grade == doctest::Approx(-0.03));
	// before the curve the first grade, after it the last one
	CHECK(curve.at(150.0).height == doctest::Approx(51.0));
	CHECK(curve.at(280.0).height == doctest::Approx(50.6));
	// the curve joins the two with no step in the height or in the grade
	CHECK(curve.at(170.0 + 1e-9).height == doctest::Approx(curve.at(170.0).height).epsilon(1e-9));
	CHECK(curve.at(270.0 - 1e-9).height == doctest::Approx(curve.at(270.0).height).epsilon(1e-9));
	CHECK(curve.at(270.0 - 1e-9).grade == doctest::Approx(-0.03).epsilon(1e-6));
	// in the middle of it the grade is halfway, and the road is under where the two grades would meet
	CHECK(curve.at(220.0).grade == doctest::Approx(-0.005));
	CHECK(curve.at(220.0).height < 50.0 + 0.02 * 120.0);
	// the grade goes evenly from the one to the other: the same change over every metre
	CHECK(curve.at(200.0).grade - curve.at(190.0).grade == doctest::Approx(curve.at(250.0).grade - curve.at(240.0).grade));

	// a radius too large for the stretch: the curve is as long as the nearer end lets it be
	auto const tight{road_grade::curve_between(first, last, 100000.0)};
	REQUIRE(tight.fits);
	CHECK(tight.length == doctest::Approx(160.0));
	CHECK(tight.start == doctest::Approx(140.0));
	CHECK(tight.radius() == doctest::Approx(3200.0));
	CHECK(tight.at(300.0).height == doctest::Approx(50.0));

	// a dip: -4% then +1%
	auto const dip{road_grade::curve_between({0.0, 20.0, -0.04}, {200.0, 14.5, 0.01}, 1000.0)};
	REQUIRE(dip.fits);
	CHECK(dip.at(dip.meet).grade > -0.04);
	CHECK(dip.at(dip.meet).grade < 0.01);
	CHECK(dip.at(dip.meet).height > 20.0 - 0.04 * dip.meet);

	// grades which don't meet between the two points make no curve
	CHECK_FALSE(road_grade::curve_between({100.0, 50.0, 0.02}, {300.0, 60.0, 0.03}, 2000.0).fits);
}
