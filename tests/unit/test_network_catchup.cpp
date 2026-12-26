// how far a client of a networked game is with catching up with the server (network/catchup.h)

#include "stdafx.h"
#include "doctest.h"

#include "network/catchup.h"

TEST_CASE("network: the share of the frames a client joining a game under way has gone through")
{
	network::catch_up_progress progress;
	CHECK_FALSE(progress.share().has_value());

	progress.update(1000, 9000, true);
	REQUIRE(progress.share().has_value());
	CHECK(progress.share().value() == doctest::Approx(0.1f)); // NOSONAR(cpp:S3655): required above
	// the server goes on meanwhile: 1100 more to run
	progress.update(6000, 5100, true);
	CHECK(progress.share().value_or(-1.f) == doctest::Approx(6000.f / 11100.f));
	progress.update(11100, 0, true);
	CHECK(progress.share().value_or(-1.f) == 1.f);
	progress.update(11130, 0, false);
	CHECK_FALSE(progress.share().has_value());
}

TEST_CASE("network: a client which falls behind later starts from nothing again")
{
	network::catch_up_progress progress;
	progress.update(50000, 3, false);
	progress.update(51000, 3000, true);
	CHECK(progress.share().value_or(-1.f) == doctest::Approx(0.25f));
	// nothing run and nothing waiting is no share at all
	progress.update(60000, 0, false);
	progress.update(60000, 0, true);
	CHECK(progress.share().value_or(-1.f) == 0.f);
}
