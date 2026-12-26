#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

#include "vehicle/pantographselector.h"

// the switch of the selected pantographs (TTrain::OnCommand_pantographtoggleselected) used to move the selector a step on and
// back to set the valves by it. in a cab without a selector that ended at the setup 0 and shut the valves of both pantographs,
// opened there with their own switches or cocks; at the last place of a selector it left the selector a step back

using test::definition;
using test::vehicle;

namespace {

bool enabled(vehicle &Car, VehicleEnd const End) {
	auto const &valve{Car->pantographs[End].valve};
	return valve.is_enabled && false == valve.is_disabled;
}

} // namespace

TEST_CASE("pantograph selector: the switch of the selected pantographs leaves the valves alone in a cab without a selector") {
	using enum VehicleEnd;
	vehicle car{definition::fiz("e186_v2/eu47")};
	car->OperatePantographValve(rear, operation_t::enable);
	for (auto const cab : {front, rear}) {
		pantograph_selector::selected_switch_pressed(car.physics(), cab, false, false);
		CHECK(enabled(car, rear));
		CHECK_FALSE(car->pantographs[front].valve.is_enabled);
		CHECK_FALSE(car->pantographs[front].valve.is_disabled);
	}
}

TEST_CASE("pantograph selector: the switch of the selected pantographs sets the valves by the selector, which stays in its place") {
	using enum VehicleEnd;
	vehicle car{definition::fiz("vectron_v1/wariant_7w")};
	auto &presets{car->pantographCircuit.presets};
	presets.first = "0132";
	for (auto place = 0; place < 4; ++place) {
		CAPTURE(place);
		presets.second[front] = place;
		pantograph_selector::selected_switch_pressed(car.physics(), front, true, false);
		CHECK(enabled(car, front) == (place == 1 || place == 2));
		CHECK(enabled(car, rear) == (place == 2 || place == 3));
		CHECK(presets.second[front] == place);
		// the setups are seen from the cab: from the rear one the other pantograph is the first
		presets.second[rear] = place;
		pantograph_selector::selected_switch_pressed(car.physics(), rear, true, false);
		CHECK(enabled(car, rear) == (place == 1 || place == 2));
		CHECK(enabled(car, front) == (place == 2 || place == 3));
	}
}

TEST_CASE("pantograph selector: a cab with the switch of the valves sets them by that switch only") {
	using enum VehicleEnd;
	vehicle car{definition::fiz("vectron_v1/wariant_7w")};
	car->pantographCircuit.presets.first = "0132";
	car->pantographCircuit.presets.second[front] = 0;
	car->OperatePantographValve(front, operation_t::enable);
	pantograph_selector::selected_switch_pressed(car.physics(), front, true, true);
	CHECK(enabled(car, front));
}
