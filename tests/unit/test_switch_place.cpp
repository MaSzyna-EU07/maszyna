#include "stdafx.h"
#include "doctest.h"
#include "editor/editorSwitchPlace.hpp"

#include <algorithm>
#include <vector>

namespace
{

using switch_place::outcome;

editor_track::switch_template shape(double const Length, char const *Rail = "60E1")
{
	editor_track::switch_template entry;
	entry.length = Length;
	entry.rail = Rail;
	return entry;
}

// a line with a stretch which takes no switch
struct Line
{
	std::vector<editor_track::switch_template> templates{shape(40.0), shape(33.0), shape(27.0), shape(20.0, "49E1")};
	double from{-1000.0};
	double to{-1000.0};

	switch_place::request request(double const Length, double const Pressed, int const Direction = 1) const
	{
		switch_place::request result{templates, 0, Length, Direction, Pressed};
		result.wanted = [Pressed](int const) { return Pressed; };
		result.takes = [this, Direction](int const Shape, double const Along) {
			auto const other{Along + Direction * templates[Shape].length};
			return std::max(Along, other) <= from + 1e-3 || std::min(Along, other) >= to - 1e-3;
		};
		return result;
	}
};

} // namespace

TEST_CASE("switch place: one with room where it's asked for stays there")
{
	Line const line;
	auto const place{switch_place::find(line.request(200.0, 50.0))};
	CHECK(place.how == outcome::asked);
	CHECK(place.shape == 0);
	CHECK(place.along == 50.0);
	CHECK_FALSE(place.otherwise());
}

TEST_CASE("switch place: one in the way of another goes right up against it, whichever way it runs")
{
	Line line;
	line.from = 60.0;
	line.to = 90.0;
	auto const ahead{switch_place::find(line.request(300.0, 25.0))};
	CHECK(ahead.how == outcome::moved);
	CHECK(ahead.along == doctest::Approx(20.0).epsilon(0.001));
	CHECK(ahead.by == doctest::Approx(5.0).epsilon(0.001));
	auto const back{switch_place::find(line.request(300.0, 125.0, -1))};
	CHECK(back.how == outcome::moved);
	CHECK(back.along == doctest::Approx(130.0).epsilon(0.001));
}

TEST_CASE("switch place: past the end of the line it goes back onto it")
{
	Line const line;
	auto const place{switch_place::find(line.request(100.0, 80.0))};
	CHECK(place.how == outcome::moved);
	CHECK(place.along == doctest::Approx(60.0));
}

TEST_CASE("switch place: a line too short with a free end is lengthened there")
{
	Line const line;
	auto request{line.request(30.0, 12.0)};
	request.free_end = true;
	auto const place{switch_place::find(request)};
	CHECK(place.how == outcome::lengthened);
	CHECK(place.shape == 0);
	CHECK(place.along == 12.0);
	CHECK(place.before == 0.0);
	CHECK(place.after == doctest::Approx(22.0));

	auto against{line.request(30.0, 12.0, -1)};
	against.free_start = true;
	auto const other{switch_place::find(against)};
	CHECK(other.how == outcome::lengthened);
	CHECK(other.before == doctest::Approx(28.0));
	CHECK(other.after == 0.0);
}

TEST_CASE("switch place: between two curves a shorter one of the same rail is laid")
{
	Line const line;
	auto const place{switch_place::find(line.request(30.0, 0.0))};
	CHECK(place.how == outcome::shorter);
	CHECK(place.shape == 2);
	CHECK(line.templates[place.shape].length <= 30.0);
}

TEST_CASE("switch place: nothing is found where nothing fits")
{
	Line const line;
	auto const place{switch_place::find(line.request(22.0, 0.0))};
	CHECK(place.how == outcome::none);
	CHECK_FALSE(place.found());
	CHECK_FALSE(switch_place::find({}).found());
}
