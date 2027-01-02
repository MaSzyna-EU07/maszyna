#include "stdafx.h"
#include "doctest.h"
#include "light_stubs.h"

#include "rendering/common/suncascades.h"
#include "simulation/simulation.h"
#include "vehicle/DynObj.h"

#include <bit>
#include <cstddef>
#include <vector>

// the vehicles drawn apart from the scenery into the shadows of the sun far from the camera (rendering/common/cascadevehicles.cpp)

TEST_CASE("cascade vehicles: one taken off the road at speed isn't on the move") {
	// a zeroed block the size of a vehicle, of which only what the test sets is read
	std::vector<std::byte> bytes(sizeof(TDynamicObject));
	auto *car{std::bit_cast<TDynamicObject *>(bytes.data())};
	car->bEnabled = true;
	simulation::Vehicles.sequence() = {car};
	{
		test::setting const speed{test::vehicle_speed(), 40.0};
		CHECK(gfx::MovingVehicles().size() == 1);
		// it keeps its speed while it waits for a spawn point to put it on the road again
		car->bEnabled = false;
		CHECK(gfx::MovingVehicles().empty());
	}
	car->bEnabled = true;
	{
		test::setting const speed{test::vehicle_speed(), 0.0};
		CHECK(gfx::MovingVehicles().empty());
	}
	simulation::Vehicles.sequence().clear();
}
