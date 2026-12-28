/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

#include "physics/vehicle.h"

// the vehicle of another player in the physics (physics/components/remote.cpp)

TEST_CASE("mp_vehicle: nothing is coupled to the vehicle of another player")
{
	using enum VehicleEnd;
	test::vehicle own{test::definition::load("wagon"), 0.0, "own"};
	test::vehicle other{test::definition::load("wagon"), 0.0, "other"};
	other->FollowRemote({});
	CHECK_FALSE(own->Attach(rear, front, &other.physics(), Coupling::coupler, true, false));
	CHECK_FALSE(other->Attach(front, rear, &own.physics(), Coupling::coupler, true, false));
	CHECK(own->Couplers[rear].Connected == nullptr);
	CHECK(own->Couplers[rear].CouplingFlag == Coupling::none);
	CHECK(other->Couplers[front].Connected == nullptr);

	// two of this game are, as before
	test::vehicle third{test::definition::load("wagon"), 0.0, "third"};
	CHECK(own->Attach(rear, front, &third.physics(), Coupling::coupler, true, false));
}
