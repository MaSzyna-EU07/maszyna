/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the steam engine of a vehicle: the regulator and the cutoff from the controllers, the step of the boiler, the fire and
// the cylinders (physics/steam.h), and the force of the steam

#include "stdafx.h"
#include "physics/vehicle.h"

#include <algorithm>
#include <cmath>

double physics::Vehicle::steam_Regulator() const
{
	return MainCtrlPosNo > 0 ? std::clamp(static_cast<double>(MainCtrlPos()) / MainCtrlPosNo, 0.0, 1.0) : 0.0;
}

double physics::Vehicle::steam_Cutoff() const
{
	// the secondary controller notches up the valve gear from full gear to the shortest cutoff. full gear running
	// backwards may be shorter: the link of a Heusinger gear swings less far that way
	auto const fullgear{DirAbsolute < 0 && Steam.Parameters.cutoff_max_reverse > 0.0 ? Steam.Parameters.cutoff_max_reverse : Steam.Parameters.cutoff_max};
	if (ScndCtrlPosNo() <= 0)
	{
		return fullgear;
	}
	auto const notching{std::clamp(static_cast<double>(ScndCtrlPos()) / ScndCtrlPosNo(), 0.0, 1.0)};
	return std::lerp(fullgear, Steam.Parameters.cutoff_min, notching);
}

void physics::Vehicle::steam_Update(double const Deltatime)
{
	Steam.Controls.regulator = steam_Regulator();
	// mid gear with the reverser in neutral
	Steam.Controls.cutoff = DirActive != 0 ? steam_Cutoff() : 0.0;
	Steam.Controls.auxiliary_flow = air.compressor.IsRunning() ? Steam.Parameters.air_pump_flow : 0.0;
	Steam.update(nrot(), Deltatime);
	// the smoke of the chimney follows the exhaust (rendering/particles.cpp)
	diesel.fill = std::clamp(0.1 + 0.9 * Steam.State.exhaust_flow / Steam.Parameters.steam_rate, 0.0, 1.0);
}

bool physics::Vehicle::steam_InSteam() const
{
	return EngineType == TEngineType::SteamEngine && Steam.in_steam();
}

void physics::Vehicle::SteamTractionForce()
{
	// the steam pushes the way the valve gear is set
	ft = Steam.State.force * DirAbsolute;
	EnginePower = Steam.State.power / 1000.0;
}
