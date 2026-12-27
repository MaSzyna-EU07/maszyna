/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the control a clicked part of the cab belongs to (vehicle/controlparts.h)

#include "doctest.h"

#include "vehicle/controlparts.h"

namespace {

struct part {
	part const *parent{nullptr};
	bool screen{false};
};

std::string label(control_parts::controls<part> const &Controls, part const *Clicked) {
	return control_parts::label(Controls, Clicked, [](part const &Part) { return Part.parent; }, [](part const &Part) { return Part.screen; });
}

} // namespace

TEST_CASE("control parts: the grip of a lever works the lever") {
	// the brake valve of the EP07: the .mmd names its body, the handle and the knob are under it
	part const cab{};
	part const valve{&cab};
	part const handle{&valve};
	part const screw{&handle};
	part const wall{&cab};
	control_parts::controls<part> controls;
	controls.names.try_emplace(&valve, "brakectrl:");
	CHECK(label(controls, &valve) == "brakectrl:");
	CHECK(label(controls, &handle) == "brakectrl:");
	CHECK(label(controls, &screw) == "brakectrl:");
	// what isn't a part of it works nothing
	CHECK(label(controls, &wall).empty());
	CHECK(label(controls, &cab).empty());
	CHECK(label(controls, nullptr).empty());
}

TEST_CASE("control parts: a part with an entry of its own is that control") {
	// the lid of the cruise control panel with the buttons on it, and a flap in a door
	part const lid{};
	part const button{&lid};
	part const cap{&button};
	part const hinge{&lid};
	control_parts::controls<part> controls;
	controls.names.try_emplace(&lid, "universal0:");
	controls.names.try_emplace(&button, "speedbutton1:");
	CHECK(label(controls, &button) == "speedbutton1:");
	CHECK(label(controls, &cap) == "speedbutton1:");
	CHECK(label(controls, &hinge) == "universal0:");
}

TEST_CASE("control parts: the things on a placeholder are not the control") {
	// the desk of the EL101 is given for the sander: a click on a gauge of the desk doesn't sand
	part const cab{};
	part const desk{&cab};
	part const gauge{&desk};
	part const lever{&desk};
	part const grip{&lever};
	control_parts::controls<part> controls;
	controls.names.try_emplace(&desk, "sand_bt:");
	controls.placeholders.emplace(&desk);
	controls.names.try_emplace(&lever, "mainctrl:");
	CHECK(label(controls, &gauge).empty());
	CHECK(label(controls, &grip) == "mainctrl:");
	// as before for the desk itself
	CHECK(label(controls, &desk) == "sand_bt:");
	// nor is it a part of a control further up
	controls.names.try_emplace(&cab, "universal1:");
	CHECK(label(controls, &gauge).empty());
}

TEST_CASE("control parts: a screen is clicked for itself") {
	// a tablet which is folded away by a click, with its screen on it
	part const tablet{};
	part const screen{&tablet, true};
	part const frame{&tablet};
	control_parts::controls<part> controls;
	controls.names.try_emplace(&tablet, "universal9:");
	CHECK(label(controls, &screen).empty());
	CHECK(label(controls, &frame) == "universal9:");
	// unless it has an entry of its own
	controls.names.try_emplace(&screen, "universal8:");
	CHECK(label(controls, &screen) == "universal8:");
}
