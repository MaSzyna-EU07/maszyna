/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/br285/motorheat.h"

#include <algorithm>
#include <cmath>

namespace
{

// of the losses of the iron, the share which goes with the force up to the continuous one; the rest is there whatever
// the force, while the motors give one
constexpr double ironLoadShare{0.5};

} // namespace

bool physics::br285::MotorHeat::Config::IsValid() const
{
	return continuousForce > 0.0 && continuousRise > 0.0 && continuousSpeed > 0.0 && copperShare >= 0.0 && copperShare <= 1.0 && lossSpeedMax > 0.0 && heatTime > 0.0 && lowFanCooling > 0.0 && std::isfinite(derateFrom) && std::isfinite(derateTo) && derateTo > derateFrom;
}

double physics::br285::MotorHeat::SteadyRise(double const force, double const speed, bool const fansFast) const
{
	if (false == config.IsValid() || force == 0.0)
	{
		return 0.0;
	}
	auto const load{std::abs(force) / config.continuousForce};
	auto const copper{config.copperShare * load * load};
	auto const iron{(1.0 - config.copperShare) * std::min(std::abs(speed), config.lossSpeedMax) / config.continuousSpeed * ((1.0 - ironLoadShare) + ironLoadShare * std::min(1.0, load))};
	return config.continuousRise * (copper + iron) / (fansFast ? 1.0 : config.lowFanCooling);
}

double physics::br285::MotorHeat::ForceLimit() const
{
	if (false == config.IsValid() || config.startingForce <= config.continuousForce)
	{
		return 1.0;
	}
	auto const hot{std::clamp((temperature - config.derateFrom) / (config.derateTo - config.derateFrom), 0.0, 1.0)};
	return 1.0 - hot * (1.0 - config.continuousForce / config.startingForce);
}

void physics::br285::MotorHeat::Update(Inputs const &in)
{
	if (false == config.IsValid())
	{
		return;
	}
	if (false == warmed)
	{
		// standing unused they have the temperature of the air
		temperature = in.ambient;
		warmed = true;
	}
	auto const cooling{in.fansFast ? 1.0 : config.lowFanCooling};
	auto const steady{in.ambient + SteadyRise(in.force, in.speed, in.fansFast)};
	temperature = std::lerp(temperature, steady, std::min(1.0, in.dt * cooling / config.heatTime));
}

void physics::br285::MotorHeat::Restore(State const &saved)
{
	temperature = saved.temperature;
	warmed = saved.warmed;
}

void physics::br285::MotorHeat::SetTemperatureForTest(double const value)
{
	temperature = value;
	warmed = true;
}
