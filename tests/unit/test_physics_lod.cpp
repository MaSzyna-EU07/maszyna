#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "consist.h"

using test::definition;
using test::vehicle;

namespace {

// three locomotives, the middle one facing backwards: the speed of the consist is along the axis of each vehicle in its own frame
struct reversed_train {
	vehicle head{definition::fiz("4e_v1/4e"), 0.0, "front", 1};
	vehicle middle{definition::fiz("4e_v1/4e"), 0.0, "middle"};
	vehicle last{definition::fiz("4e_v1/4e"), 0.0, "last"};

	reversed_train() {
		head->Attach(VehicleEnd::rear, VehicleEnd::rear, &middle.physics(), test::consist::full_coupling, true, false);
		middle->Attach(VehicleEnd::front, VehicleEnd::front, &last.physics(), test::consist::full_coupling, true, false);
	}
};

} // namespace

TEST_CASE("physics.lod: a consist going kinematically, its speed given to each vehicle along its own axis") {
	reversed_train train;
	train.head->SetConsistMotionKinematic(10.0, 0.5);

	CHECK(train.head->V() == doctest::Approx(10.0));
	CHECK(train.middle->V() == doctest::Approx(-10.0));
	CHECK(train.last->V() == doctest::Approx(10.0));
	CHECK(train.head->AccS() == doctest::Approx(0.5));
	CHECK(train.middle->AccS() == doctest::Approx(-0.5));
	CHECK(train.last->AccS() == doctest::Approx(0.5));
	for (auto const *physics : {&train.head.physics(), &train.middle.physics(), &train.last.physics()}) {
		CHECK(physics->Vel == doctest::Approx(36.0));
		CHECK(physics->nrot() * physics->V() > 0.0);
	}

	SUBCASE("set from a vehicle facing backwards, the same motion") {
		train.middle->SetConsistMotionKinematic(-10.0, -0.5);
		CHECK(train.head->V() == doctest::Approx(10.0));
		CHECK(train.last->V() == doctest::Approx(10.0));
		CHECK(train.head->AccS() == doctest::Approx(0.5));
	}

	SUBCASE("the step goes the distance of the speed, counted by the odometer") {
		auto const counter{train.middle->DistCounter()};
		CHECK(train.middle->KinematicMovement(2.0) == doctest::Approx(-20.0));
		CHECK(train.middle->DistCounter() - counter == doctest::Approx(0.02));
		CHECK(train.head->KinematicMovement(2.0) == doctest::Approx(20.0));
	}

	SUBCASE("stopped") {
		train.head->SetConsistMotionKinematic(0.0, 0.0);
		CHECK(train.middle->V() == 0.0);
		CHECK(train.last->Vel == 0.0);
		CHECK(train.last->KinematicMovement(1.0) == 0.0);
	}
}
