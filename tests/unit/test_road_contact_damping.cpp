#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <cmath>

// two road vehicles touching with no coupling between them (physics.couplers off): what one pushes the other with, the
// other pushes back with, so the pair neither speeds up nor slows down by itself. a scenery which puts two cars on the
// same place of a road has them so from its start

using test::definition;
using test::vehicle;

namespace {

// a road vehicle of the mass [kg], the length [m] and the greatest tractive force [N], rolling with no engine at work
definition road_vehicle(double const Mass, double const Length, double const Force) {
	return definition::fiz("road/man/nl293")
	    .set("Param", "M", Mass)
	    .set("Dimensions", "L", Length)
	    .set("Engine", "EngineType", "Dumb")
	    .set("Engine", "Ftmax", Force);
}

definition small_car() {
	return road_vehicle(580.0, 3.054, 2750.0);
}

definition van() {
	return road_vehicle(3290.0, 4.79, 18000.0);
}

// a car whose ends have no damping of their own, and twice the travel, as a fifth of the road vehicles of the game have
definition car_without_ends() {
	return road_vehicle(1380.0, 4.65, 0.0).set("BuffCoupl", "CType", "None");
}

struct contact_result {
	double fastest; // [km/h] of either vehicle
	double slowest;
	double unbalanced; // the largest sum of the forces between the two [N]
	double pushed; // the largest force between the two [N]
};

// both running at Speed [km/h], the front of the first one Overlap [m] past the rear of the second one
contact_result run_together(definition const &Behind, definition const &Ahead, double const Speed, double const Overlap) {
	using enum VehicleEnd;
	auto const couplerphysics{Global.coupler_physics};
	Global.coupler_physics = false;
	vehicle behind{Behind, Speed, "behind"};
	vehicle ahead{Ahead, Speed, "ahead"};
	test::pair pair{behind, front, ahead, rear, -Overlap};
	contact_result result{Speed, Speed, 0.0, 0.0};
	for (int step{0}; step < 200; ++step) {
		pair.step();
		result.fastest = std::max({result.fastest, behind.speed(), ahead.speed()});
		result.slowest = std::min({result.slowest, behind.speed(), ahead.speed()});
		auto const force{behind.physics().Couplers[front].CForce};
		auto const otherforce{ahead.physics().Couplers[rear].CForce};
		result.unbalanced = std::max(result.unbalanced, std::abs(force + otherforce));
		result.pushed = std::max(result.pushed, std::abs(force));
	}
	Global.coupler_physics = couplerphysics;
	return result;
}

void check_balanced(contact_result const &Result) {
	CHECK(Result.pushed > 100.0); // they do touch
	CHECK(Result.unbalanced < 0.001 * Result.pushed);
}

void check_running_on(contact_result const &Result) {
	check_balanced(Result);
	CHECK(Result.fastest < 60.0);
	CHECK(Result.slowest > 40.0);
}

} // namespace

TEST_CASE("road contact: a van laid over the small car ahead of it doesn't carry both of them off") {
	check_running_on(run_together(van(), small_car(), 50.0, 3.9));
}

TEST_CASE("road contact: a small car laid over the van ahead of it doesn't stop both of them") {
	check_running_on(run_together(small_car(), van(), 50.0, 3.9));
}

TEST_CASE("road contact: a van and a car with CType=None laid over each other run on, whichever is ahead") {
	check_running_on(run_together(van(), car_without_ends(), 50.0, 3.9));
	check_running_on(run_together(car_without_ends(), van(), 50.0, 3.9));
}

// the damping of the truck, the only one there is, would turn the motion of the car around faster than it was
TEST_CASE("road contact: a loaded truck and a car with CType=None laid over each other run on") {
	check_running_on(run_together(road_vehicle(40000.0, 12.0, 200000.0), car_without_ends(), 50.0, 3.0));
	check_running_on(run_together(car_without_ends(), road_vehicle(40000.0, 12.0, 200000.0), 50.0, 3.0));
}

// the springs of a truck throw a car laid over it off, whichever way: only the forces are looked at
TEST_CASE("road contact: a small car and a loaded truck laid over each other push each other alike") {
	check_balanced(run_together(road_vehicle(40000.0, 12.0, 200000.0), small_car(), 50.0, 3.0));
	check_balanced(run_together(small_car(), road_vehicle(40000.0, 12.0, 200000.0), 50.0, 3.0));
}
