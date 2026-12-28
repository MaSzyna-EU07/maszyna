#include "stdafx.h"
#include "doctest.h"
#include "world/fireworksschedule.h"

namespace
{

constexpr double clockTime(int const Hour, int const Minute)
{
	return Hour * 3600.0 + Minute * 60.0;
}

// shells a second at a time of the New Year's Eve (from noon on) or of the New Year (before noon)
double shellsAt(int const Hour, int const Minute)
{
	auto const moment{Hour >= 12 ? fireworks::MomentAt(12, 31, clockTime(Hour, Minute)) : fireworks::MomentAt(1, 1, clockTime(Hour, Minute))};
	return moment.has_value() ? fireworks::ShellsPerSecond(*moment) : 0.0;
}

} // namespace

TEST_CASE("fireworks: only in the night of the New Year's Eve, from 23:45 to 00:07")
{
	CHECK_FALSE(fireworks::MomentAt(12, 31, clockTime(23, 44) + 59.9).has_value());
	CHECK(fireworks::MomentAt(12, 31, clockTime(23, 45)) == -900.0);
	CHECK(fireworks::MomentAt(1, 1, 0.0) == 0.0);
	CHECK(fireworks::MomentAt(1, 1, clockTime(0, 6) + 59.0) == 419.0);
	CHECK_FALSE(fireworks::MomentAt(1, 1, clockTime(0, 7)).has_value());
	// the same hours of other days, and the two dates the other way round
	CHECK_FALSE(fireworks::MomentAt(12, 30, clockTime(23, 58)).has_value());
	CHECK_FALSE(fireworks::MomentAt(1, 2, clockTime(0, 1)).has_value());
	CHECK_FALSE(fireworks::MomentAt(1, 31, clockTime(23, 58)).has_value());
	CHECK_FALSE(fireworks::MomentAt(12, 1, clockTime(0, 1)).has_value());
	CHECK_FALSE(fireworks::MomentAt(1, 1, clockTime(23, 58)).has_value());
	CHECK_FALSE(fireworks::MomentAt(12, 31, clockTime(0, 1)).has_value());
}

TEST_CASE("fireworks: slowly more of them, the most from 23:58 to 00:02, fewer after it")
{
	CHECK(shellsAt(23, 44) == 0.0);
	CHECK(shellsAt(23, 45) == doctest::Approx(fireworks::FewestShells));
	CHECK(shellsAt(23, 50) < 0.1 * fireworks::MostShells);
	CHECK(shellsAt(23, 50) > shellsAt(23, 45));
	CHECK(shellsAt(23, 55) > shellsAt(23, 50));
	CHECK(shellsAt(23, 57) < fireworks::MostShells);
	CHECK(shellsAt(23, 58) == doctest::Approx(fireworks::MostShells));
	CHECK(shellsAt(0, 0) == doctest::Approx(fireworks::MostShells));
	CHECK(shellsAt(0, 2) == doctest::Approx(fireworks::MostShells));
	CHECK(shellsAt(0, 4) < fireworks::MostShells);
	CHECK(shellsAt(0, 6) < shellsAt(0, 4));
	CHECK(shellsAt(0, 6) > 0.0);
	CHECK(shellsAt(0, 7) == 0.0);
}
