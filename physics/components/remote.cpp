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

namespace physics
{

void Vehicle::KeepRemoteSupplied()
{
	constexpr double airPressure{8.0}; // [bar]
	constexpr double pantographPressure{5.0}; // [bar]
	lowVoltage.SetSupply(lowVoltage.config.nominalBatteryVoltage > 0.f ? lowVoltage.config.nominalBatteryVoltage : 24.0, true);
	auto reservoir{air.TakeSnapshot()};
	reservoir.mainReservoirPressure = airPressure;
	air.RestoreSnapshot(reservoir);
	mainPipe.SetPressure(airPressure);
	auto pantographs_air{pantographAir.TakeSnapshot()};
	pantographs_air.pressure = pantographPressure;
	pantographAir.RestoreSnapshot(pantographs_air);
}

} // namespace physics
