#include "stdafx.h"
#include "doctest.h"

#include "fake_cab.h"

// the ignition key of a cab with a starter and a stop button (the SN61) turns by itself while the engine runs, and the turned key
// counts as the starter held down. the stop button left it turned, so the engine started again a moment after it was stopped

TEST_CASE("cab: the command stopping the engine turns the ignition key back")
{
	test::Cab cab;
	auto &key{cab.train().ggIgnitionKey};
	key.UpdateValue(1.f);
	REQUIRE(key.GetDesiredValue() == 1.f);

	SUBCASE("as the button is pressed")
	{
		// the state of the line breaker of this cab is open already: the key goes back all the same
		cab.command(user_command::linebreakeropen, GLFW_PRESS);
		CHECK(key.GetDesiredValue() == 0.f);
	}
	SUBCASE("not by the button let go alone")
	{
		cab.command(user_command::linebreakeropen, GLFW_RELEASE);
		CHECK(key.GetDesiredValue() == 1.f);
	}
}
