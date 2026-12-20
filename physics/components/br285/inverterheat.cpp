/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/br285/inverterheat.h"

#include <algorithm>
#include <cmath>

bool physics::br285::InverterHeat::Config::IsValid() const
{
	return ratedPower > 0.0 && ratedRise > 0.0 && heatTime > 0.0 && uncooledShare > 0.0 && uncooledShare <= 1.0 && std::isfinite(tripTemperature) && std::isfinite(resetTemperature) && tripTemperature > resetTemperature && efficiency > 0.0 && efficiency < 1.0;
}

double physics::br285::InverterHeat::Config::Conductance() const
{
	return ratedRise > 0.0 ? (1.0 - efficiency) * ratedPower / ratedRise : 0.0;
}

double physics::br285::InverterHeat::Config::HeatCapacity() const
{
	return Conductance() * heatTime;
}

double physics::br285::InverterHeat::Share() const
{
	return static_cast<double>(std::ranges::count(off, false)) / static_cast<double>(bogies);
}

void physics::br285::InverterHeat::Update(Inputs const &in)
{
	if (false == config.IsValid())
	{
		return;
	}
	if (false == warmed)
	{
		// standing unused they have the temperature of the air
		temperature.fill(in.ambient);
		warmed = true;
	}
	auto const conductance{config.Conductance() * (in.cooled ? 1.0 : config.uncooledShare)};
	auto const capacity{config.HeatCapacity()};
	for (std::size_t bogie = 0; bogie < bogies; ++bogie)
	{
		// switched off it passes nothing on
		auto const losses{off[bogie] ? 0.0 : (1.0 - config.efficiency) * std::abs(in.power[bogie])};
		temperature[bogie] += (losses - conductance * (temperature[bogie] - in.ambient)) / capacity * in.dt;
		if (temperature[bogie] >= config.tripTemperature)
		{
			off[bogie] = true;
		}
		else if (temperature[bogie] < config.resetTemperature)
		{
			off[bogie] = false;
		}
	}
}

void physics::br285::InverterHeat::Restore(State const &saved)
{
	temperature = saved.temperature;
	off = saved.off;
	warmed = saved.warmed;
}

void physics::br285::InverterHeat::SetTemperatureForTest(std::size_t const bogie, double const value)
{
	if (bogie >= bogies)
	{
		return;
	}
	temperature[bogie] = value;
	warmed = true;
	// without the definition nothing switches off, as in a step
	if (false == config.IsValid())
	{
		return;
	}
	if (value >= config.tripTemperature)
	{
		off[bogie] = true;
	}
	else if (value < config.resetTemperature)
	{
		off[bogie] = false;
	}
}
