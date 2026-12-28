#include "stdafx.h"
#include "doctest.h"

#include "fake_cab.h"
#include "simulation/simulation.h"
#include "widgets/trainingdistance.h"

#include <memory>

// the distance in the training report (eu07/maszyna#708): once taken from the first place on the list of the trains, which is empty
// after the player moves to another vehicle

TEST_CASE("training report: the distance is that of the vehicle the player is in") {
	test::Cab first;
	first.physics().SetDistCounter(12.5);
	CHECK(training_distance(simulation::Train) == doctest::Approx(12.5f));
	{
		test::Cab second; // the player moved
		second.physics().SetDistCounter(3.0);
		CHECK(training_distance(simulation::Train) == doctest::Approx(3.f));
	}
}

TEST_CASE("training report: there is no distance without a vehicle of the player") {
	REQUIRE(simulation::Train == nullptr);
	CHECK(training_distance(simulation::Train) == 0.f);
	// a cab with no vehicle under it
	auto const cab{std::make_unique<TTrain>()};
	CHECK(training_distance(cab.get()) == 0.f);
}
