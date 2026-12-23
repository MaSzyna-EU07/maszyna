/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the physics of the vehicle of another player of a multiplayer session: it isn't stepped, its state is what the player sent

#include "stdafx.h"
#include "physics/vehicle.h"

#include <cmath>

namespace physics
{

void Vehicle::FollowRemote(RemoteState const &State)
{
	followsRemote = true;
	SetV(State.speed);
	Vel = std::abs(State.speed) * 3.6;
	for (auto const end : VehicleEnds)
	{
		pantographs[end].is_active = State.pantographs[end];
		SetLitLights(end, State.lights[end]);
	}
	CabActive = State.activeCab;
	CompartmentLights.is_active = State.compartmentLights;
	for (auto const side : {VehicleSide::left, VehicleSide::right})
	{
		auto &door{Doors.instances[side]};
		door.position = State.doors[side].position;
		door.fold.begun = false;
		door.is_opening = State.doors[side].opening;
		door.is_closing = State.doors[side].closing;
	}
	Doors.is_locked = State.doorsLocked;
	SetWarningSignal(State.horns);
	auto converterState{converter.TakeSnapshot()};
	converterState.running = State.converter;
	converter.RestoreSnapshot(converterState);
	auto compressorState{air.compressor.TakeSnapshot()};
	compressorState.running = State.compressor;
	air.compressor.RestoreSnapshot(compressorState);
	pantographAir.SwitchCompressor(State.pantographCompressor);
	brakes.electrodynamic.resistorFansRunning = State.resistorFans;
}

void Vehicle::KeepRemoteSupplied()
{
	constexpr double airPressure{8.0}; // [bar]
	constexpr double pantographPressure{5.0}; // [bar]
	lowVoltage.SetSupply(lowVoltage.config.nominalBatteryVoltage > 0.f ? lowVoltage.config.nominalBatteryVoltage : 24.0, true);
	auto reservoir{air.TakeSnapshot()};
	reservoir.mainReservoirPressure = airPressure;
	air.RestoreSnapshot(reservoir);
	mainPipe.SetPressure(airPressure);
	auto pantographsAir{pantographAir.TakeSnapshot()};
	pantographsAir.pressure = pantographPressure;
	pantographAir.RestoreSnapshot(pantographsAir);
}

} // namespace physics
