#include "stdafx.h"
#include "doctest.h"
#include "input/scrollstep.h"

#include <vector>

// the master controller moved by scrolling on macOS (drivermouse_input::scroll()): a step per notch of a wheel, as before, and a
// step per whole notch of the small steps of a trackpad rather than one per step
namespace
{

std::vector<int> steps(std::vector<double> const &offsets)
{
	double gathered{0.0};
	std::vector<int> made;
	for (double const offset : offsets)
	{
		made.push_back(input::ScrollStep(gathered, offset, false));
	}
	return made;
}

} // namespace

TEST_CASE("scroll step: each notch of a wheel is a step, however far it scrolls")
{
	CHECK(steps({1.0, 1.0, -1.0, 3.0, -2.5}) == std::vector{1, 1, -1, 1, -1});
}

TEST_CASE("scroll step: the small steps of a trackpad make a step once they amount to a notch")
{
	CHECK(steps({0.3, 0.3, 0.3, 0.3, 0.5, 0.5}) == std::vector{0, 0, 0, 1, 0, 1});
	CHECK(steps({-0.6, -0.6}) == std::vector{0, -1});
}

TEST_CASE("scroll step: a change of direction starts over")
{
	CHECK(steps({0.9, -0.5, 0.9}) == std::vector{0, 0, 0});
	CHECK(steps({0.9, -0.5, -0.5}) == std::vector{0, 0, -1});
}

TEST_CASE("scroll step: scrolling with Ctrl turns the field of view, makes no step and drops what was gathered")
{
	double gathered{0.0};
	CHECK(input::ScrollStep(gathered, 0.9, false) == 0);
	CHECK(input::ScrollStep(gathered, 0.5, true) == 0);
	// without the drop, 0.9 and 0.2 would have made a step
	CHECK(input::ScrollStep(gathered, 0.2, false) == 0);
	CHECK(input::ScrollStep(gathered, 0.8, false) == 1);
}
