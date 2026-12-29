#include "stdafx.h"
#include "doctest.h"

#include "vehicle/dynamic/environmentshade.h"

// the shade of a vehicle by the environments of the tracks under its two axles (TDynamicObject::fShade)

TEST_CASE("environment shade: the ordinary light with both axles on flat ground")
{
	// whatever the shade was before and wherever between the tracks the vehicle is
	CHECK(environment_shade::Between(e_flat, e_flat, 0.f, 0.2f) == 0.f);
	CHECK(environment_shade::Between(e_flat, e_flat, 0.7f, 0.65f) == 0.f);
}

TEST_CASE("environment shade: both axles in a canyon or in a tunnel")
{
	for (auto const share : {0.f, 0.3f, 1.f, 5.f})
	{
		CAPTURE(share);
		CHECK(environment_shade::Between(e_canyon, e_canyon, share, 0.f) == 0.65f);
		CHECK(environment_shade::Between(e_tunnel, e_tunnel, share, 0.f) == 0.2f);
	}
}

TEST_CASE("environment shade: two tracks of another environment of the same kind leave the shade as it was")
{
	for (auto const environment : {e_unknown, e_mountains, e_bridge, e_bank})
	{
		for (auto const former : {0.f, 0.2f, 0.65f, 1.f})
		{
			CAPTURE(static_cast<int>(environment));
			CAPTURE(former);
			CHECK(environment_shade::Between(environment, environment, 0.5f, former) == former);
		}
	}
}

TEST_CASE("environment shade: between two environments by the share of the vehicle on each")
{
	// on its way into a tunnel: the first axle in it, the second one still outside
	CHECK(environment_shade::Between(e_tunnel, e_flat, 0.f, 0.f) == doctest::Approx(1.f));
	CHECK(environment_shade::Between(e_tunnel, e_flat, 0.5f, 0.f) == doctest::Approx(0.6f));
	CHECK(environment_shade::Between(e_tunnel, e_flat, 1.f, 0.f) == doctest::Approx(0.2f));
	// and out of it
	CHECK(environment_shade::Between(e_flat, e_tunnel, 0.25f, 0.f) == doctest::Approx(0.4f));
	// from a canyon into a tunnel
	CHECK(environment_shade::Between(e_tunnel, e_canyon, 0.f, 0.f) == doctest::Approx(0.65f));
	CHECK(environment_shade::Between(e_tunnel, e_canyon, 1.f, 0.f) == doctest::Approx(0.2f));
}

TEST_CASE("environment shade: two different environments without a shade of their own give the full brightness")
{
	// not the 0 of two flat tracks
	CHECK(environment_shade::Between(e_bridge, e_flat, 0.5f, 0.2f) == doctest::Approx(1.f));
	CHECK(environment_shade::Between(e_flat, e_bank, 0.5f, 0.2f) == doctest::Approx(1.f));
}
