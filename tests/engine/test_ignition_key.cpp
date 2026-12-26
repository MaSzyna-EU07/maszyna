#include "stdafx.h"
#include "doctest.h"

#include "fake_cab.h"

// the ignition key held in place of a starter button counts as the starter held down: left turned by the stop command, or as the
// starter is let go, it starts an engine which was stopped. where the key goes by itself: tests/unit/test_ignition_key.cpp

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

TEST_CASE("cab: the ignition key held in place of a starter button goes back as it is let go")
{
	test::Cab cab;
	auto const &key{cab.train().ggIgnitionKey};
	cab.train().ignitionKeyByItself = true;
	cab.command(user_command::linebreakerclose, GLFW_PRESS);
	CHECK(key.GetDesiredValue() == 1.f);
	CHECK_FALSE(cab.train().ignitionKeyByItself);
	cab.command(user_command::linebreakerclose, GLFW_RELEASE);
	CHECK(key.GetDesiredValue() == 0.f);
}
