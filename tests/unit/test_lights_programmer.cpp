#include "stdafx.h"
#include "doctest.h"

#include "vehicle/lightsprogrammer.h"

// the lights the light preset selector (programmer) of the occupied cab gives the vehicles of the consist,
// TDynamicObject::SetLights(): the cab's front lights at the end the cab faces, its back lights at the other
// end, and no lights at an end with another vehicle coupled

namespace {

int const pc1{light::headlight_left | light::headlight_upper | light::headlight_right};
int const tailmarkers{light::redmarker_left | light::redmarker_right};
ByEnd<int> const cablights{pc1, tailmarkers}; // Lights[VehicleEnd::front], Lights[VehicleEnd::rear]

// the lights at the vehicle's own end, placed the way TDynamicObject::RaLightsSet() places them
int lights_at(lights_programmer::consist_lights const &Lights, int const Direction, VehicleEnd const Side) {
	auto const headend{Direction > 0 ? VehicleEnd::front : VehicleEnd::rear};
	return Side == headend ? Lights.head : Lights.rear;
}

struct setup {
	int cab; // CabOccupied of the vehicle with the programmer
	int direction; // its iDirection
	ByEnd<bool> coupled; // vehicle coupled at its VehicleEnd::front / VehicleEnd::rear
};

lights_programmer::consist_lights lights_for(setup const &Setup) {
	// TDynamicObject::SetLights(): the cab faces the head of the consist when CabOccupied * DirectionGet() >= 0
	auto const cabfacinghead{Setup.cab * (Setup.direction > 0 ? 1 : -1) >= 0};
	return lights_programmer::vehicle_lights(cablights, cabfacinghead, Setup.direction, Setup.coupled);
}

} // namespace

TEST_CASE("lights programmer: a lone vehicle gets the cab's front lights ahead of the cab and its back lights behind it") {
	for (auto const direction : {0, 1}) {
		CAPTURE(direction);
		// cab 1 faces VehicleEnd::front
		auto const fromcab1{lights_for({1, direction, {false, false}})};
		CHECK(lights_at(fromcab1, direction, VehicleEnd::front) == pc1);
		CHECK(lights_at(fromcab1, direction, VehicleEnd::rear) == tailmarkers);
		// cab -1 faces VehicleEnd::rear
		auto const fromcab2{lights_for({-1, direction, {false, false}})};
		CHECK(lights_at(fromcab2, direction, VehicleEnd::rear) == pc1);
		CHECK(lights_at(fromcab2, direction, VehicleEnd::front) == tailmarkers);
	}
}

TEST_CASE("lights programmer: the end with the train coupled goes dark, not the other one (eu07/maszyna#395)") {
	// a locomotive driven from either cab, with the train coupled at either end, either way round in the consist.
	// the end with the train goes dark, the free end shows the lights meant for it
	for (auto const direction : {0, 1}) {
		for (auto const cab : {1, -1}) {
			for (auto const trainend : VehicleEnds) {
				CAPTURE(direction);
				CAPTURE(cab);
				CAPTURE(trainend);
				ByEnd<bool> coupled{false, false};
				coupled[trainend] = true;
				auto const freeend{trainend == VehicleEnd::front ? VehicleEnd::rear : VehicleEnd::front};
				auto const cabfront{cab > 0 ? VehicleEnd::front : VehicleEnd::rear};

				auto const lights{lights_for({cab, direction, coupled})};

				CHECK(lights_at(lights, direction, trainend) == 0);
				CHECK(lights_at(lights, direction, freeend) == (freeend == cabfront ? pc1 : tailmarkers));
			}
		}
	}
}

TEST_CASE("lights programmer: 6Dg driven backwards from its second cab position pulls the train with its head lights lit (eu07/maszyna#395)") {
	// the reported case: the train coupled behind the driver (VehicleEnd::front, which cab -1 has at its back), the
	// locomotive running towards VehicleEnd::rear, the train in tow. the head lights stay lit, the end with the train goes dark;
	// before the fix the couplings were looked up at the swapped ends and it was the other way round
	auto const lights{lights_for({-1, 1, {true, false}})};

	CHECK(lights_at(lights, 1, VehicleEnd::rear) == pc1);
	CHECK(lights_at(lights, 1, VehicleEnd::front) == 0);
}

TEST_CASE("lights programmer: a vehicle coupled at both ends stays dark") {
	for (auto const direction : {0, 1}) {
		for (auto const cab : {1, -1}) {
			CAPTURE(direction);
			CAPTURE(cab);
			auto const lights{lights_for({cab, direction, {true, true}})};
			CHECK(lights.head == 0);
			CHECK(lights.rear == 0);
		}
	}
}

TEST_CASE("lights programmer: the dimmer switched off darkens the end of the active cab only") {
	using enum VehicleEnd;
	auto off{lights_programmer::ends_off({false, false}, true, front)};
	CHECK(off[front]);
	CHECK_FALSE(off[rear]);
	// the driver leaves the cab with the dimmer off: nothing changes until another cab is active
	off = lights_programmer::ends_off(off, true, std::nullopt);
	CHECK(off[front]);
	CHECK_FALSE(off[rear]);
	// in the other cab, the end left behind has its lamps back, for the red markers
	off = lights_programmer::ends_off(off, true, rear);
	CHECK_FALSE(off[front]);
	CHECK(off[rear]);
	// also with the dimmer moved out of its off position by then
	off = lights_programmer::ends_off({true, false}, false, rear);
	CHECK_FALSE(off[front]);
	CHECK_FALSE(off[rear]);
}
