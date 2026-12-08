/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/dieselgovernor.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace
{

constexpr double radiansARevolution{2.0 * std::numbers::pi};

// the moment of a power [W] at the revolutions given [1/s] [N m]; none standing
double moment_of(double const Power, double const Revolutions)
{
	return Revolutions > 0.0 ? Power / (radiansARevolution * Revolutions) : 0.0;
}

} // namespace

void physics::DieselGovernor::SetRating(double const MaxRpm, double const MaxGeneratorPower)
{
	maxRpm = MaxRpm;
	maxGeneratorPower = MaxGeneratorPower;
}

double physics::DieselGovernor::AuxiliaryPower(double const Rpm) const
{
	return maxRpm > 0.0 ? 1000.0 * auxiliaryShare * maxGeneratorPower * std::max(Rpm, 0.0) / maxRpm : 0.0;
}

double physics::DieselGovernor::FullLoadPower(double const Rpm) const
{
	if (maxRpm <= 0.0)
	{
		return 0.0;
	}
	// the same moment at all revolutions
	return fullLoadReserve * (1000.0 * maxGeneratorPower / config.generatorEfficiency + AuxiliaryPower(maxRpm)) * std::max(Rpm, 0.0) / maxRpm;
}

double physics::DieselGovernor::SteadyRack(double const Revolutions, double const Load) const
{
	auto const rpm{60.0 * Revolutions};
	auto const full{FullLoadPower(rpm)};
	if (full <= 0.0)
	{
		return 0.0;
	}
	return std::clamp((1000.0 * std::max(Load, 0.0) / config.generatorEfficiency + AuxiliaryPower(rpm)) / full, 0.0, 1.0);
}

void physics::DieselGovernor::Engage(double const Revolutions, double const Load)
{
	engaged = true;
	setRevolutions = Revolutions;
	rack = SteadyRack(Revolutions, Load);
	integral = rack;
}

void physics::DieselGovernor::Disengage()
{
	engaged = false;
	integral = 0.0;
	rack = 0.0;
}

double physics::DieselGovernor::Update(Inputs const &In)
{
	setRevolutions = In.setRevolutions;
	auto revolutions{In.revolutions};
	if (In.dt <= 0.0)
	{
		return revolutions;
	}
	auto const steps{static_cast<int>(std::ceil(In.dt / maxStep))};
	auto const step{In.dt / steps};
	auto const loadPower{1000.0 * std::max(In.load, 0.0) / config.generatorEfficiency};
	for (int i = 0; i < steps; ++i)
	{
		auto const error{radiansARevolution * (In.setRevolutions - revolutions)}; // [rad/s]
		auto const command{config.gain * error + integral};
		// no winding up of the integral against the ends of the rack
		if ((command > 0.0 && command < 1.0) || (command >= 1.0 && error < 0.0) || (command <= 0.0 && error > 0.0))
		{
			integral += config.gain / config.integralTime * error * step;
		}
		rack += (std::clamp(command, 0.0, 1.0) - rack) * std::min(step / config.rackTime, 1.0);
		auto const rpm{60.0 * revolutions};
		auto const moment{moment_of(rack * FullLoadPower(rpm) - loadPower - AuxiliaryPower(rpm), revolutions)};
		revolutions = std::max(revolutions + moment / (config.inertia * radiansARevolution) * step, 0.0);
	}
	return revolutions;
}
