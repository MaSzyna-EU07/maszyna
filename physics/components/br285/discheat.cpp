/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/br285/discheat.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace
{

constexpr double stefanBoltzmann{5.670374419e-8}; // [W/(m2 K4)]
constexpr double zeroCelsius{273.15}; // [K]
constexpr double kilometresAnHourAMetreASecond{3.6};

} // namespace

bool physics::br285::DiscHeat::Config::IsValid() const
{
	return rings > 0 && outerDiameter > innerDiameter && innerDiameter >= 0.0 && thickness > 0.0 && density > 0.0 && specificHeat > 0.0 && conductivity > 0.0 && surfaceLayer > 0.0 &&
	       surfaceLayer < thickness && heatShare > 0.0 && heatShare <= 1.0 && convection >= 0.0 && convectionSpeed >= 0.0 && convectionExponent >= 0.0 && emissivity >= 0.0 &&
	       emissivity <= 1.0 && std::isfinite(fadeFrom) && std::isfinite(fadeTo) && fadeTo > fadeFrom && fadeLoss >= 0.0 && fadeLoss <= 1.0;
}

double physics::br285::DiscHeat::Config::FaceArea() const
{
	return std::numbers::pi / 4.0 * (outerDiameter * outerDiameter - innerDiameter * innerDiameter);
}

double physics::br285::DiscHeat::Config::RingMass() const
{
	return FaceArea() * thickness * density;
}

double physics::br285::DiscHeat::Config::LayerMass() const
{
	return FaceArea() * surfaceLayer * density * rings;
}

double physics::br285::DiscHeat::Config::CoreMass() const
{
	return RingMass() * rings - LayerMass();
}

double physics::br285::DiscHeat::Config::Conductance() const
{
	return conductivity * FaceArea() * rings / (surfaceLayer + thickness / 4.0);
}

double physics::br285::DiscHeat::FrictionShare() const
{
	if (false == config.IsValid())
	{
		return 1.0;
	}
	return 1.0 - config.fadeLoss * std::clamp((surface - config.fadeFrom) / (config.fadeTo - config.fadeFrom), 0.0, 1.0);
}

void physics::br285::DiscHeat::Update(Inputs const &in)
{
	if (false == config.IsValid() || in.dt <= 0.0)
	{
		return;
	}
	if (false == warmed)
	{
		// standing unused they have the temperature of the air
		surface = in.ambient;
		core = in.ambient;
		warmed = true;
	}
	auto const longest{0.1 * config.LayerMass() * config.specificHeat / config.Conductance()};
	// no more than maxSteps of them: a step of the game far longer than any it makes is taken in steps too long to be exact
	auto const steps{static_cast<int>(std::clamp(std::ceil(in.dt / longest), 1.0, maxSteps))};
	for (int each = 0; each < steps; ++each)
	{
		step(in, in.dt / steps);
	}
}

void physics::br285::DiscHeat::step(Inputs const &in, double const dt)
{
	// both faces of each ring
	auto const faces{2.0 * config.FaceArea() * config.rings};
	auto const convection{config.convection + config.convectionSpeed * std::pow(std::abs(in.speed) * kilometresAnHourAMetreASecond, config.convectionExponent)};
	auto const toAir{convection * faces * (surface - in.ambient)};
	auto const glow{config.emissivity * stefanBoltzmann * faces * (std::pow(surface + zeroCelsius, 4) - std::pow(in.ambient + zeroCelsius, 4))};
	auto const toCore{config.Conductance() * (surface - core)};
	auto const heat{std::abs(in.power) * config.heatShare};
	surface += (heat - toCore - toAir - glow) / (config.LayerMass() * config.specificHeat) * dt;
	core += toCore / (config.CoreMass() * config.specificHeat) * dt;
}

void physics::br285::DiscHeat::Restore(State const &saved)
{
	surface = saved.surface;
	core = saved.core;
	warmed = saved.warmed;
}

void physics::br285::DiscHeat::SetTemperatureForTest(double const surfaceValue, double const coreValue)
{
	surface = surfaceValue;
	core = coreValue;
	warmed = true;
}
