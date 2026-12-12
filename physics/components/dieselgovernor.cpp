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
#include <iterator>
#include <numbers>

namespace
{

constexpr double radiansARevolution{2.0 * std::numbers::pi};

// the angular speed of revolutions [1/s] [rad/s]
double angular(double const Revolutions)
{
	return radiansARevolution * Revolutions;
}

// a column of the table of the full load at the revolutions given: linear between its rows, held past its ends
template <typename Column_> double full_load(std::vector<physics::DieselGovernor::FullLoadPoint> const &Table, double const Rpm, Column_ const Column)
{
	if (Rpm <= Table.front().rpm)
	{
		return Table.front().*Column;
	}
	auto const next{std::ranges::find_if(Table, [Rpm](auto const &Point) { return Point.rpm >= Rpm; })};
	if (next == Table.end())
	{
		return Table.back().*Column;
	}
	auto const &previous{*std::prev(next)};
	auto const span{next->rpm - previous.rpm};
	return span > 0.0 ? std::lerp(previous.*Column, (*next).*Column, (Rpm - previous.rpm) / span) : (*next).*Column;
}

} // namespace

void physics::DieselGovernor::SetRating(double const MaxRpm, double const MaxGeneratorPower)
{
	maxRpm = MaxRpm;
	maxGeneratorPower = MaxGeneratorPower;
}

double physics::DieselGovernor::AuxiliaryPower(double const Rpm) const
{
	if (maxRpm <= 0.0)
	{
		return 0.0;
	}
	auto const top{config.auxiliaryPower >= 0.0 ? config.auxiliaryPower : auxiliaryShare * maxGeneratorPower};
	return 1000.0 * top * std::max(Rpm, 0.0) / maxRpm;
}

double physics::DieselGovernor::FuelMoment(double const Rpm) const
{
	if (false == config.fullLoad.empty())
	{
		return full_load(config.fullLoad, Rpm, &FullLoadPoint::fuelMoment);
	}
	if (maxRpm <= 0.0)
	{
		return 0.0;
	}
	// the same moment at all revolutions
	auto const power{fullLoadReserve * (1000.0 * maxGeneratorPower / config.generatorEfficiency + AuxiliaryPower(maxRpm))};
	return power / angular(maxRpm / 60.0);
}

double physics::DieselGovernor::FrictionMoment(double const Rpm) const
{
	return config.fullLoad.empty() ? 0.0 : full_load(config.fullLoad, Rpm, &FullLoadPoint::friction);
}

double physics::DieselGovernor::AirMoment(double const Rpm, double const Boost) const
{
	if (config.fullLoad.empty())
	{
		// no table: the air never limits
		return FuelMoment(Rpm);
	}
	// the air burns the more the denser it is: the indicated moment goes with the pressure of the boost
	auto const friction{FrictionMoment(Rpm)};
	return (full_load(config.fullLoad, Rpm, &FullLoadPoint::airMoment) + friction) * (1.0 + config.boostRatio * std::clamp(Boost, 0.0, 1.0)) - friction;
}

double physics::DieselGovernor::FullLoadPower(double const Rpm) const
{
	return FuelMoment(Rpm) * angular(std::max(Rpm, 0.0) / 60.0);
}

double physics::DieselGovernor::engineMoment(double const Rack, double const Rpm, double const Boost) const
{
	// the rack sets the fuel, which first overcomes the friction
	auto const friction{FrictionMoment(Rpm)};
	return std::min(Rack * (FuelMoment(Rpm) + friction), AirMoment(Rpm, Boost) + friction) - friction;
}

double physics::DieselGovernor::relativeError(double const Error) const
{
	return maxRpm > 0.0 ? Error / (maxRpm / 60.0) : 0.0;
}

double physics::DieselGovernor::SteadyRack(double const Revolutions, double const Load) const
{
	auto const rpm{60.0 * Revolutions};
	auto const omega{angular(Revolutions)};
	auto const full{FuelMoment(rpm) + FrictionMoment(rpm)};
	if (full <= 0.0 || omega <= 0.0)
	{
		return 0.0;
	}
	auto const needed{(1000.0 * std::max(Load, 0.0) / config.generatorEfficiency + AuxiliaryPower(rpm)) / omega + FrictionMoment(rpm)};
	return std::clamp(needed / full, 0.0, 1.0);
}

double physics::DieselGovernor::Crank(double const Revolutions, double const dt) const
{
	auto const target{config.crankingRpm / 60.0};
	if (Revolutions >= target || dt <= 0.0)
	{
		return Revolutions;
	}
	// implicit, steady with any step
	return Revolutions + (target - Revolutions) * dt / (config.crankingTime + dt);
}

void physics::DieselGovernor::Prime(double const SetRevolutions, double const Revolutions, double const dt)
{
	setRevolutions = SetRevolutions;
	if (dt <= 0.0)
	{
		return;
	}
	auto const error{relativeError(SetRevolutions - Revolutions)};
	auto const command{config.gain * error + integral};
	if ((command > 0.0 && command < 1.0) || (command >= 1.0 && error < 0.0) || (command <= 0.0 && error > 0.0))
	{
		integral += config.gain / config.integralTime * error * dt;
	}
	rack += (std::clamp(command, 0.0, 1.0) - rack) * std::min(dt / config.rackTime, 1.0);
	primed = true;
}

void physics::DieselGovernor::Engage(double const Revolutions, double const Load, double const SetRevolutions)
{
	engaged = true;
	setRevolutions = SetRevolutions >= 0.0 ? SetRevolutions : Revolutions;
	if (false == primed)
	{
		// at once where it holds the engine
		rack = SteadyRack(Revolutions, Load);
		integral = rack;
	}
	primed = false;
	// the boost of the fuel the engine burns at it
	auto const rated{(FuelMoment(maxRpm) + FrictionMoment(maxRpm)) * angular(maxRpm / 60.0)};
	auto const burnt{rack * (FuelMoment(60.0 * Revolutions) + FrictionMoment(60.0 * Revolutions)) * angular(Revolutions)};
	boost = rated > 0.0 ? std::clamp(burnt / rated, 0.0, 1.0) : 0.0;
}

void physics::DieselGovernor::Disengage()
{
	engaged = false;
	primed = false;
	setRevolutions = 0.0;
	integral = 0.0;
	rack = 0.0;
	boost = 0.0;
	shaftPower = 0.0;
}

void physics::DieselGovernor::Restore(State const &Saved)
{
	engaged = Saved.engaged;
	integral = Saved.integral;
	rack = Saved.rack;
	setRevolutions = Saved.setRevolutions;
	boost = Saved.boost;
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
	// the fuel the engine burns at full load at its greatest revolutions, the indicated power
	auto const ratedPower{(FuelMoment(maxRpm) + FrictionMoment(maxRpm)) * angular(maxRpm / 60.0)};
	for (int i = 0; i < steps; ++i)
	{
		auto const error{relativeError(In.setRevolutions - revolutions)};
		auto const command{config.gain * error + integral};
		// no winding up of the integral against the ends of the rack
		if ((command > 0.0 && command < 1.0) || (command >= 1.0 && error < 0.0) || (command <= 0.0 && error > 0.0))
		{
			integral += config.gain / config.integralTime * error * step;
		}
		rack += (std::clamp(command, 0.0, 1.0) - rack) * std::min(step / config.rackTime, 1.0);
		auto const rpm{60.0 * revolutions};
		auto const omega{angular(revolutions)};
		auto const moment{engineMoment(rack, rpm, boost)};
		// the turbocharger follows the fuel the engine burns, that at full fuel at the greatest revolutions giving its full
		// boost
		if (ratedPower > 0.0)
		{
			auto const fuel{std::clamp((moment + FrictionMoment(rpm)) * omega / ratedPower, 0.0, 1.0)};
			boost += (fuel - boost) * (config.turboTime > 0.0 ? step / (config.turboTime + step) : 1.0);
		}
		shaftPower = 0.001 * moment * omega;
		auto const balance{omega > 0.0 ? moment - (loadPower + AuxiliaryPower(rpm)) / omega : 0.0};
		revolutions = std::max(revolutions + balance / (config.inertia * radiansARevolution) * step, 0.0);
	}
	return revolutions;
}
