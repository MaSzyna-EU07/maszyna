#include "stdafx.h"
#include "doctest.h"

#include "physics/components/devices.h"

TEST_CASE("motor blowers: heard till they stand, with a recording of the stop only till they're switched off")
{
	physics::cooling_fan fan;
	CHECK_FALSE(fan.is_heard(false));
	CHECK_FALSE(fan.is_heard(true));
	fan.is_active = true;
	CHECK_FALSE(fan.is_heard(true)); // about to turn
	fan.revolutions = 1310.f;
	CHECK(fan.is_heard(false));
	CHECK(fan.is_heard(true));
	fan.is_active = false; // it runs down
	CHECK(fan.is_heard(false));
	CHECK_FALSE(fan.is_heard(true));
	fan.revolutions = 0.5f;
	CHECK_FALSE(fan.is_heard(false));
}
