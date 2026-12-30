#include "stdafx.h"
#include "doctest.h"
#include "consist.h"

#include "vehicle/consistwalk.h"

#include <algorithm>
#include <array>
#include <cstddef>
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

// as Neighbour() of a vehicle of the game
car *neighbour(car const *Vehicle, int &End) {
	auto const &joint{Vehicle->ends[End]};
	End = 1 - joint.end;
	return joint.other;
}

// as Next() of a vehicle of the game was
car *next_before(car const &Vehicle) { return Vehicle.ends[Vehicle.direction].other; }

// as Next() and Prev() of a vehicle of the game are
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
	auto const *vehicle{&Start};
	while (vehicle != nullptr && passed.size() < Limit) {
		passed.push_back(vehicle);
		vehicle = Next(*vehicle);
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

// a line of vehicles in the order from its first one to the last one, each facing the way its bit of Facing says
struct line {
	std::vector<car> cars;
	std::vector<int> rears; // the end of each one towards the last one

	line(std::size_t const Count, unsigned const Facing) : cars(Count) {
		turn(Facing);
		for (auto const &vehicle : cars) {
			rears.push_back(vehicle.direction);
		}
		for (std::size_t index{1}; index < Count; ++index) {
			couple(cars[index - 1], rears[index - 1], cars[index], 1 - rears[index]);
		}
	}
	// each vehicle gets the direction of its bit
	void turn(unsigned Directions) {
		for (auto &vehicle : cars) {
			vehicle.direction = static_cast<int>(Directions & 1U);
			Directions >>= 1U;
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
	std::vector<car const *> all;
	for (auto const &vehicle : cars) {
		all.push_back(&vehicle);
	}
	CHECK(walk_by_couplers(cars.front(), steps) == all);
	for (auto &vehicle : cars) {
		CHECK(walk_by_couplers(vehicle, steps).size() == cars.size());
	}
}

TEST_CASE("consist walk: a consist in one order is walked through as before") {
	// every way the vehicles of a line of up to 10 can face
	for (std::size_t count{1}; count <= 10; ++count) {
		for (unsigned facing{0}; facing < 1U << count; ++facing) {
			CAPTURE(count);
			CAPTURE(facing);
			line line{count, facing};
			auto &first{line.cars.front()};
			auto const before{walk(first, next_before, steps)};
			REQUIRE(before.size() == count);
			CHECK(walk(first, next, steps) == before);
			CHECK(walk_by_couplers(first, steps) == before);
			// the other way round
			auto back{walk(line.cars.back(), previous, steps)};
			std::ranges::reverse(back);
			CHECK(back == before);
			// from the middle: the vehicle itself, those behind it, then those before it, one after another
			auto &middle{line.cars[count / 2]};
			auto expected{walk(middle, next_before, steps)};
			auto const ahead{walk(middle, previous, steps)};
			expected.insert(expected.end(), ahead.begin() + 1, ahead.end());
			CHECK(walk_by_couplers(middle, steps) == expected);
		}
	}
}

TEST_CASE("consist walk: vehicles in any order are walked through to an end, those on both sides once each") {
	// every way the vehicles of a line of up to 5 can face, with every direction each of them can have been left in
	auto endless{0};
	for (std::size_t count{2}; count <= 5; ++count) {
		for (unsigned both{0}; both < 1U << (2 * count); ++both) {
			CAPTURE(count);
			CAPTURE(both);
			line line{count, both};
			line.turn(both >> count);
			for (auto &vehicle : line.cars) {
				endless += walk(vehicle, next_before, steps).size() == steps ? 1 : 0;
				CHECK(walk(vehicle, next, steps).size() <= count);
				CHECK(walk(vehicle, previous, steps).size() <= count);
				auto const passed{walk_by_couplers(vehicle, steps)};
				CHECK(passed.size() == count);
				std::set const once(passed.begin(), passed.end());
				CHECK(once.size() == count);
			}
		}
	}
	// among them the joints the walk as it was didn't get out of
	CHECK(endless > 0);
}

TEST_CASE("consist walk: the units still coupled are counted over a joint of two orders") {
	// TController::unit_count(), which took a coupler in use for a sure next vehicle: three units of two cars each, and the second
	// one is left in the other order, so the walk by the order ends after the first one
	std::array<car, 6> cars;
	for (std::size_t index{1}; index < cars.size(); ++index) {
		couple(cars[index - 1], 1, cars[index], 0);
	}
	cars[2].direction = 0;
	cars[3].direction = 0;
	REQUIRE(walk(cars.front(), next, steps).size() == 2);

	auto const units{[&cars](std::size_t const Start, int const Limit) {
		return consist_walk::CountUnits(
		    &cars[Start], 1, [](car const *Vehicle, int &End) { return neighbour(Vehicle, End); },
		    // the cars of one unit can't be parted: 0 and 1, 2 and 3, 4 and 5
		    [&cars](car const *Vehicle, int const End) { return (Vehicle - cars.data()) % 2 == End; }, Limit);
	}};
	CHECK(units(0, 10) == 3);
	CHECK(units(2, 10) == 2);
	CHECK(units(5, 10) == 1);
	// no further than asked
	CHECK(units(0, 2) == 2);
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
