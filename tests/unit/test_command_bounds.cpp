// the parameters of the commands kept in their ranges

#include "stdafx.h"
#include "doctest.h"

#include "input/commandbounds.h"

#include <limits>

namespace {

auto constexpr notNumber{std::numeric_limits<double>::quiet_NaN()};
auto constexpr beyond{std::numeric_limits<double>::infinity()};

} // namespace

TEST_CASE("command bounds: what the windows of the game send stays as it is") {
	CHECK(command_bounds::Fog(10.0) == 10.f);
	CHECK(command_bounds::Fog(50000.0) == 50000.f);
	CHECK(command_bounds::Overcast(1.25) == 1.25f);
	CHECK(command_bounds::Temperature(-35.0) == -35.f);
	CHECK(command_bounds::Temperature(40.0) == 40.f);
	CHECK(command_bounds::Move(500.0) == 500.0);
	CHECK(command_bounds::Move(-500.0) == -500.0);
	CHECK(command_bounds::Boost(2.78) == 2.78);
	CHECK(command_bounds::TimeJump(1200.0) == 1200.0);
	CHECK(command_bounds::Train(1.0) == 1);
	CHECK(command_bounds::Train(65535.0) == 65535);
	CHECK(command_bounds::Integer(-2.6) == -3);
}

TEST_CASE("command bounds: numbers beyond the ranges go to their ends") {
	CHECK(command_bounds::Fog(-5.0) == 1.f);
	CHECK(command_bounds::Fog(beyond) == 1.0e6f);
	CHECK(command_bounds::Overcast(9.0) == 2.f);
	CHECK(command_bounds::Temperature(-beyond) == -60.f);
	CHECK(command_bounds::Move(1.0e300) == 10000.0);
	CHECK(command_bounds::Boost(-1.0e300) == -100.0);
	// the clock doesn't go back
	CHECK(command_bounds::TimeJump(-1.0) == 0.0);
	CHECK(command_bounds::TimeJump(1.0e300) == 86400.0);
}

TEST_CASE("command bounds: what isn't a number does nothing") {
	CHECK(command_bounds::Move(notNumber) == 0.0);
	CHECK(command_bounds::Boost(notNumber) == 0.0);
	CHECK(command_bounds::TimeJump(notNumber) == 0.0);
	CHECK(command_bounds::Fog(notNumber) == 1.f);
	CHECK(command_bounds::Train(notNumber) == 0);
	CHECK(command_bounds::Train(-1.0) == 0);
	CHECK(command_bounds::Train(65536.0) == 0);
	CHECK_FALSE(command_bounds::Integer(notNumber).has_value());
	CHECK_FALSE(command_bounds::Integer(1.0e10).has_value());
}
