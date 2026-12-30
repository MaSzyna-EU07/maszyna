#include "stdafx.h"
#include "doctest.h"
#include "consist.h"

#include "vehicle/consistwalk.h"

#include <array>
#include <random>
#include <set>
#include <vector>

// the walks along a consist whose vehicles may not have a common order yet (vehicle/consistwalk.h). a driver who uncoupled a unit
// turned the direction of their own part back, the automatic couplers caught the other part again at once, and the vehicles at the
// joint had each other for the next one: TController::consist_brake_system() went there and back for good

using test::consist;
using test::definition;

namespace {

// a vehicle of a line: what's coupled at its ends (0 front, 1 rear), and which of them is towards the tail, as
// TDynamicObject::iDirection
struct car {
	struct joint {
		car *other{nullptr};
		int end{-1}; // the end of the other one
	};
	std::array<joint, 2> ends;
	int direction{1};
};

void couple(car &First, int const End, car &Second, int const Otherend) {
	First.ends[End] = {&Second, Otherend};
	Second.ends[Otherend] = {&First, End};
}

// TDynamicObject::Neighbour()
car *neighbour(car const *Vehicle, int &End) {
	auto const &joint{Vehicle->ends[End]};
	End = 1 - joint.end;
	return joint.other;
}

// TDynamicObject::Next() as it was
car *next_before(car const &Vehicle) { return Vehicle.ends[Vehicle.direction].other; }

// TDynamicObject::Next() and Prev()
car *next(car const &Vehicle) {
	auto const &[other, end]{Vehicle.ends[Vehicle.direction]};
	return other == nullptr || consist_walk::LeadsBack(other->direction, end) ? nullptr : other;
}
car *previous(car const &Vehicle) {
	auto const &[other, end]{Vehicle.ends[1 - Vehicle.direction]};
	return other == nullptr || consist_walk::LeadsBack(1 - other->direction, end) ? nullptr : other;
}

// the vehicles a walk goes through from the Start on, which isn't let go on for good: Limit of them at the most
template <typename Next_>
std::vector<car const *> walk(car const &Start, Next_ const Next, std::size_t const Limit) {
	std::vector<car const *> passed;
	for (auto const *vehicle{&Start}; vehicle != nullptr && passed.size() < Limit; vehicle = Next(*vehicle)) {
		passed.push_back(vehicle);
	}
	return passed;
}

// the same by the couplers alone
std::vector<car const *> walk_by_couplers(car &Start, std::size_t const Limit) {
	std::vector<car const *> passed;
	consist_walk::Find(&Start, Start.direction, [](car const *Vehicle, int &End) { return neighbour(Vehicle, End); },
	                   [&passed, Limit](car const *Vehicle) {
		                   passed.push_back(Vehicle);
		                   return passed.size() >= Limit;
	                   });
	return passed;
}

// a line of vehicles each facing either way, in the order from its first one to the last one
struct line {
	std::vector<car> cars;
	std::vector<int> rears; // the end of each one towards the last one

	line(std::size_t const Count, std::mt19937 &Random) : cars(Count) {
		std::uniform_int_distribution<int> either{0, 1};
		for (auto &vehicle : cars) {
			vehicle.direction = either(Random);
			rears.push_back(vehicle.direction);
		}
		for (std::size_t index{1}; index < Count; ++index) {
			couple(cars[index - 1], rears[index - 1], cars[index], 1 - rears[index]);
		}
	}
};

constexpr std::size_t steps{100}; // more than any of the lines here has vehicles

} // namespace

static_assert(consist_walk::LeadsBack(0, 0));
static_assert(false == consist_walk::LeadsBack(1, 0));

TEST_CASE("consist walk: two units coupled again, each in the order of its own driver, are walked through once") {
	// two units of three cars facing the same way: the driver at the front of the first one goes ahead, the second one is left the
	// way the first driver had pushed it back
	std::array<car, 6> cars;
	for (std::size_t index{1}; index < cars.size(); ++index) {
		couple(cars[index - 1], 1, cars[index], 0);
	}
	for (std::size_t index{3}; index < cars.size(); ++index) {
		cars[index].direction = 0;
	}

	// the walk by the order as it was comes to the joint and goes there and back
	CHECK(walk(cars.front(), next_before, steps).size() == steps);
	// now it ends at the joint, from either side
	CHECK(walk(cars.front(), next, steps).size() == 3);
	CHECK(walk(cars.back(), next, steps).size() == 3);
	// and the one by the couplers goes through all the cars, whichever it begins with
	CHECK(walk_by_couplers(cars.front(), steps) == std::vector<car const *>{&cars[0], &cars[1], &cars[2], &cars[3], &cars[4], &cars[5]});
	for (auto &vehicle : cars) {
		CHECK(walk_by_couplers(vehicle, steps).size() == cars.size());
	}
}

TEST_CASE("consist walk: a consist in one order is walked through as before") {
	std::mt19937 random{20261230}; // NOSONAR: seeded on purpose, the same consists each run; nothing secret is drawn
	std::uniform_int_distribution<std::size_t> count{1, 12};
	for (auto trial{0}; trial < 1000; ++trial) {
		line line{count(random), random};
		auto &first{line.cars.front()};
		auto const before{walk(first, next_before, steps)};
		REQUIRE(before.size() == line.cars.size());
		CHECK(walk(first, next, steps) == before);
		CHECK(walk_by_couplers(first, steps) == before);
		// the other way round
		auto const back{walk(line.cars.back(), previous, steps)};
		CHECK(std::vector<car const *>{back.rbegin(), back.rend()} == before);
		// from the middle: the vehicle itself, those behind it, then those before it, one after another
		auto &middle{line.cars[line.cars.size() / 2]};
		auto expected{walk(middle, next_before, steps)};
		auto const ahead{walk(middle, previous, steps)};
		expected.insert(expected.end(), ahead.begin() + 1, ahead.end());
		CHECK(walk_by_couplers(middle, steps) == expected);
	}
}

TEST_CASE("consist walk: vehicles in any order are walked through to an end, the first one found on either side") {
	std::mt19937 random{1230}; // NOSONAR: as above
	std::uniform_int_distribution<std::size_t> count{2, 12};
	std::uniform_int_distribution<int> either{0, 1};
	auto endless{0};
	for (auto trial{0}; trial < 1000; ++trial) {
		line line{count(random), random};
		for (auto &vehicle : line.cars) {
			vehicle.direction = either(random);
		}
		for (auto &vehicle : line.cars) {
			endless += walk(vehicle, next_before, steps).size() == steps ? 1 : 0;
			CHECK(walk(vehicle, next, steps).size() <= line.cars.size());
			CHECK(walk(vehicle, previous, steps).size() <= line.cars.size());
			auto const passed{walk_by_couplers(vehicle, steps)};
			CHECK(passed.size() == line.cars.size());
			CHECK(std::set<car const *>(passed.begin(), passed.end()).size() == line.cars.size());
		}
	}
	// the orders drawn have the joints the walk as it was didn't get out of
	CHECK(endless > 0);
}

TEST_CASE("consist walk: a ring of vehicles is walked round and no further") {
	std::array<car, 3> cars;
	for (std::size_t index{0}; index < cars.size(); ++index) {
		couple(cars[index], 1, cars[(index + 1) % cars.size()], 0);
	}
	// what's looked for isn't there: either way round comes back to the start
	CHECK(walk_by_couplers(cars.front(), steps).size() == 5);
}

TEST_CASE("consist walk: automatic couplers uncoupled with the buffers pressed catch again at once") {
	// how a train gets two orders: uncoupled, one part is turned in the same frame, and the next one joins them
	using enum VehicleEnd;
	consist train;
	auto &first{train.add(definition::fiz("en57_v1/5bgb")).physics()};
	auto &second{train.add(definition::fiz("en57_v1/5bgaiii_led_spot"), 0, consist::full_coupling, 0.0, -0.02).physics()};
	REQUIRE(first.Dettach(rear));
	REQUIRE(first.Couplers[rear].CouplingFlag == Coupling::none);
	train.step();
	CHECK(first.Couplers[rear].CouplingFlag != Coupling::none);
	CHECK(second.Couplers[front].CouplingFlag == first.Couplers[rear].CouplingFlag);
}
