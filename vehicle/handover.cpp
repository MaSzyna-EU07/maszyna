/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/handover.h"

#include "physics/vehicle.h"

namespace handover {

void release_ai_controls(physics::Vehicle &Occupied, physics::Vehicle &Controlling) {
	// the AI's hornoff action touches the horn only while the AI drives
	Occupied.SetWarningSignal(0);
	// the AI drives the sandbox directly, bypassing the manual and automatic sanding states
	if (Controlling.SandDose() && false == (Controlling.SandDoseManual || Controlling.SandDoseAuto)) {
		Controlling.Sandbox(false);
	}
	if (Occupied.DepartureSignal()) {
		Occupied.signal_departure(false);
	}
	if (Occupied.brakes.distributor->Releaser()) {
		Occupied.BrakeReleaser(0);
	}
	// the universal brake buttons: one left pressed would go on unlocking the brake pipe or charging it
	for (std::size_t button = 0; button < Occupied.brakes.universalButtonPressed.size(); ++button) {
		if (Occupied.brakes.universalButtonPressed[button]) {
			Occupied.UniversalBrakeButton(static_cast<int>(button), 0);
		}
	}
	// the AI holds a passive vigilance device pressed (AwareSystem=Passive): let go, the one who takes over holds it himself
	if (Occupied.SecuritySystem.is_passive_device() && Occupied.SecuritySystem.is_pressed()) {
		Occupied.SecuritySystem.acknowledge_release();
	}
}

int light_selector_position(physics::Vehicle const &Occupied, int const Lightstable, int const Headlights, int const Inventory) {
	// the selector size comes from the vehicle definition, the table holds a fixed number of positions
	auto const positioncount{std::min(Occupied.LightsPosNo, static_cast<int>(std::size(Occupied.Lights[0])))};
	if (positioncount <= 0 || Lightstable < 0 || Lightstable >= static_cast<int>(std::size(Occupied.Lights))) {
		return Occupied.LightsPos();
	}
	auto const &lights{Occupied.Lights[Lightstable]};
	auto const lightsmatch{[&lights, Inventory, Headlights](int const Position) { return (lights[Position - 1] & Inventory) == Headlights; }};
	if (Occupied.LightsPos() >= 1 && Occupied.LightsPos() <= positioncount && lightsmatch(Occupied.LightsPos())) {
		return Occupied.LightsPos();
	}
	for (auto position = 1; position <= positioncount; ++position) {
		if (lightsmatch(position)) {
			return position;
		}
	}
	return Occupied.LightsPos();
}

int dimmer_position(physics::Vehicle const &Occupied, bool const Headlightson) {
	auto const &positions{Occupied.dimPositions};
	auto const current{Occupied.DimmerPosition()};
	auto const count{static_cast<int>(positions.size())};
	auto const isoff{[&positions, count](int const Position) { return Position < 0 || Position >= count || positions[Position].isOff; }};

	if (false == Occupied.enableModernDimmer() || false == Headlightson || false == isoff(current)) {
		return current;
	}
	if (false == isoff(Occupied.modernDimmerDefaultPosition)) {
		return Occupied.modernDimmerDefaultPosition;
	}
	for (auto position = 0; position < count; ++position) {
		if (false == (positions[position].isOff || positions[position].isDimmed || positions[position].isHighBeam)) {
			return position;
		}
	}
	for (auto position = 0; position < count; ++position) {
		if (false == positions[position].isOff) {
			return position;
		}
	}
	return current;
}

} // namespace handover
