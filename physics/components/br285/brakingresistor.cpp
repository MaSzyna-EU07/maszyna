/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/br285/brakingresistor.h"

#include <algorithm>

bool physics::br285::BrakingResistor::Config::IsValid() const
{
	return branches > 0 && coldResistance > 0.0 && ratedPower > 0.0 && heatCapacity > 0.0 && conductance > 0.0 && greatestTemperature > coldTemperature;
}

double physics::br285::BrakingResistor::Resistance() const
{
	return config.coldResistance * (1.0 + config.temperatureCoefficient * (temperature - coldTemperature));
}

double physics::br285::BrakingResistor::GreatestPower(double const voltage) const
{
	auto const resistance{Resistance()};
	return resistance > 0.0 ? voltage * voltage / resistance : 0.0;
}

double physics::br285::BrakingResistor::Allowed() const
{
	if (temperature >= config.greatestTemperature)
	{
		return 0.0;
	}
	if (temperature <= config.deratingTemperature || config.deratingTemperature >= config.greatestTemperature)
	{
		return 1.0;
	}
	return (config.greatestTemperature - temperature) / (config.greatestTemperature - config.deratingTemperature);
}

double physics::br285::BrakingResistor::Share(double const voltage) const
{
	if (false == config.IsValid())
	{
		return 0.0;
	}
	return std::min(1.0, Allowed() * GreatestPower(voltage) / config.ratedPower);
}

double physics::br285::BrakingResistor::Capacity(double const voltage) const
{
	return Share(voltage) * config.ratedPower * config.branches;
}

double physics::br285::BrakingResistor::Duty(double const voltage) const
{
	auto const greatest{GreatestPower(voltage) * config.branches};
	return greatest > 0.0 ? std::min(1.0, power / greatest) : 0.0;
}

double physics::br285::BrakingResistor::FanDraw() const
{
	using enum Fan;
	switch (fan)
	{
	case fast:
		return config.fanHighDraw * config.branches;
	case slow:
		return config.fanLowDraw * config.branches;
	default:
		return 0.0;
	}
}

physics::br285::BrakingResistor::Fan physics::br285::BrakingResistor::fanBy(double const branchPower) const
{
	using enum Fan;
	if (branchPower > config.fanHighPower || temperature > config.fanHighTemperature)
	{
		return fast;
	}
	if (branchPower > config.fanLowPower || temperature > config.fanLowTemperature)
	{
		return slow;
	}
	// with neither it runs on as it did until the branch has cooled
	return temperature < config.fanStopTemperature ? standing : fan;
}

double physics::br285::BrakingResistor::conductanceOf(Fan const state) const
{
	using enum Fan;
	if (state == slow && config.conductanceLow > 0.0)
	{
		return config.conductanceLow;
	}
	if (state == standing && config.conductanceStill > 0.0)
	{
		return config.conductanceStill;
	}
	return config.conductance;
}

void physics::br285::BrakingResistor::Update(Inputs const &in)
{
	if (false == config.IsValid())
	{
		return;
	}
	if (false == warmed)
	{
		// standing unused it has the temperature of the air
		temperature = in.ambient;
		warmed = true;
	}
	power = std::max(in.power, 0.0);
	auto const branchPower{power / config.branches};
	fan = fanBy(branchPower);
	temperature += (branchPower - conductanceOf(fan) * (temperature - in.ambient)) / config.heatCapacity * in.dt;
}

void physics::br285::BrakingResistor::Restore(State const &saved)
{
	temperature = saved.temperature;
	power = saved.power;
	fan = saved.fan;
	warmed = saved.warmed;
}

void physics::br285::BrakingResistor::SetTemperatureForTest(double const value)
{
	temperature = value;
	warmed = true;
}
