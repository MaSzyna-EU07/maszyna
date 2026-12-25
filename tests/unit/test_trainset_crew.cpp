#include "stdafx.h"
#include "doctest.h"

#include "consist.h"
#include "drive.h"
#include "vehicle.h"
#include "vehicle/trainsetcrew.h"

#include <array>
#include <cstddef>

// which of the drivers of a trainset drives it (vehicle/trainsetcrew.h)

using test::definition;
using test::track;
using trainset_crew::Driver;
using trainset_crew::Leading;

namespace {

constexpr Driver front{true};
constexpr Driver rear{false};

// two EU07 coupled by control, as two locomotives with a driver in each are placed cold in a scenery
void couple_pair(test::consist &Train, std::size_t const Driven) {
	auto const eu07{definition::fiz("4e_v1/4e")};
	auto constexpr couplings{Coupling::coupler | Coupling::brakeHose | Coupling::control};
	Train.add(eu07, Driven == 0 ? 1 : 0);
	Train.add(eu07, Driven == 1 ? 1 : 0, couplings);
}

// the driver in the front cab of the vehicle Driven gets the train ready, and goes on closing the line breakers for a while
// where one of them is open, as the AI does
void prepare(test::consist &Train, std::size_t const Driven) {
	track const wire{.voltage = test::catenary_3kv};
	auto &cab{Train[Driven].physics()};
	test::driven const driver{cab, cab, cab, [&Train](double const Seconds, track const &Track) { Train.run(Seconds, Track); }};
	REQUIRE(test::start_up(driver, wire));
	for (auto round = 0; round < 20; ++round) {
		cab.MainSwitch(true);
		test::drive(driver, wire, 1.0);
	}
}

} // namespace

TEST_CASE("trainset crew: two locomotives are made ready from the one ahead, not from the front cab of the one behind") {
	test::reseed_random();
	SUBCASE("from the one ahead") {
		test::consist train;
		couple_pair(train, 0);
		prepare(train, 0);
		CHECK(train[0]->lineBreaker.IsClosed());
		CHECK(train[1]->lineBreaker.IsClosed());
	}
	SUBCASE("from the one behind") {
		test::consist train;
		couple_pair(train, 1);
		prepare(train, 1);
		CHECK_FALSE(train[0]->lineBreaker.IsClosed());
		CHECK(train[1]->lineBreaker.IsClosed());
	}
}

TEST_CASE("trainset crew: a driver alone drives, wherever they look") {
	for (auto const &driver : {front, rear}) {
		std::array const drivers{driver};
		for (auto const velocity : {-30.f, 0.f, 0.1f, 30.f}) {
			CHECK(Leading(drivers, velocity, false) == 0);
			CHECK(Leading(drivers, velocity, true) == 0);
		}
	}
}

TEST_CASE("trainset crew: a standing trainset is driven by the driver of its first locomotive") {
	CHECK(Leading(std::array{front, rear}, 0.f, false) == 0);
	CHECK(Leading(std::array{front, front}, 0.f, false) == 0);
	CHECK(Leading(std::array{front, front, rear}, 0.f, false) == 0);
	// the order of the vehicles tells it, whichever way the trainset was placed
	CHECK(Leading(std::array{front, rear}, 0.f, true) == 0);
}

TEST_CASE("trainset crew: with nobody looking ahead the driver at the other end drives") {
	CHECK(Leading(std::array{rear, rear}, 0.f, false) == 1);
	CHECK(Leading(std::array{rear, rear}, 30.f, false) == 1);
	CHECK(Leading(std::array{front, front}, -30.f, false) == 0);
}

TEST_CASE("trainset crew: a trainset under way is driven from the end that goes ahead") {
	CHECK(Leading(std::array{front, rear}, 30.f, false) == 0);
	CHECK(Leading(std::array{front, rear}, -30.f, false) == 1);
	// a trainset placed as reversed goes with its last vehicle ahead at a speed above 0
	CHECK(Leading(std::array{front, rear}, 30.f, true) == 1);
	CHECK(Leading(std::array{front, rear}, -30.f, true) == 0);
	// a train made ready to go has a speed of 0.1 km/h in the scenery
	CHECK(Leading(std::array{front, rear}, 0.1f, false) == 0);
	CHECK(Leading(std::array{front, rear}, -0.1f, false) == 1);
}
