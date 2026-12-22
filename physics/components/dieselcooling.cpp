/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/dieselcooling.h"

#include "physics/components/heatexchange.h"

#include <algorithm>
#include <cmath>

namespace physics
{

namespace
{

using heatexchange::airHeat;
using heatexchange::CounterFlow;
using heatexchange::oilHeat;
using heatexchange::RadiatorHeat;
using heatexchange::waterHeat;

} // namespace

double DieselCooling::couplingPower(double const Rpm) const
{
	// the coupling slips 5 %
	return config.fanRpm > 0.0 ? 1000.0 * config.fanPower * std::pow(Rpm / config.fanRpm, 3.0) / 0.95 : 0.0;
}

void DieselCooling::Set(double const Temperature)
{
	engineWater = Temperature;
	oil = Temperature;
	oilWater = Temperature;
	fanRpm = 0.0;
	fanPower = 0.0;
	engineShutters = false;
	oilShutters = false;
}

void DieselCooling::Update(Inputs const &In)
{
	if (In.dt <= 0.0)
	{
		return;
	}
	auto const &c{config};
	// the thermostats: the shutters open at their temperature and close a hysteresis under it; the hydraulic coupling of
	// the fan fills between the opening of the shutters and the full temperatures. by hand, the switches of the desk
	auto fill{0.0};
	if (In.automatic)
	{
		engineShutters = engineWater >= c.waterShutterTemperature || (engineShutters && engineWater > c.waterShutterTemperature - c.shutterHysteresis);
		oilShutters = oil >= c.oilShutterTemperature || (oilShutters && oil > c.oilShutterTemperature - c.shutterHysteresis);
		auto const waterFill{(engineWater - c.waterShutterTemperature) / std::max(c.waterFanFullTemperature - c.waterShutterTemperature, 0.1)};
		auto const oilFill{(oil - c.oilShutterTemperature) / std::max(c.oilFanFullTemperature - c.oilShutterTemperature, 0.1)};
		fill = engineShutters || oilShutters ? std::clamp(std::max(waterFill, oilFill), 0.0, 1.0) : 0.0;
	}
	else
	{
		engineShutters = In.waterShutters;
		oilShutters = In.oilShutters;
		fill = In.fan ? 1.0 : 0.0;
	}
	if (false == In.air)
	{
		// the cylinders of the shutters and of the coupling without their air: the shutters fall shut, the coupling empties
		engineShutters = false;
		oilShutters = false;
		fill = 0.0;
	}
	auto const speedRatio{c.ratedRpm > 0.0 ? std::max(In.engineRpm, 0.0) / c.ratedRpm : 0.0};
	auto const target{fill * c.fanRpm * speedRatio};
	fanRpm += (target - fanRpm) * std::min(1.0, In.dt / std::max(c.fanTime, In.dt));
	fanPower = couplingPower(fanRpm);
	// the air: half of it through each radiator; the water and the oil by the pumps driven from the engine
	auto const air{(c.fanRpm > 0.0 ? c.fanFlow * fanRpm / c.fanRpm : 0.0) + c.naturalFlow + c.ramFlow * std::abs(In.speed)};
	auto const airCapacity{0.5 * air * airHeat};
	auto const pumps{std::max(speedRatio, 0.05)};
	auto const waterCapacity{c.waterFlow * pumps * waterHeat};
	auto const toEngineRadiator{RadiatorHeat(c.engineRadiator, engineWater, engineShutters, airCapacity, waterCapacity, In.ambient) + c.engineLoss * (engineWater - In.ambient)};
	auto const toOilRadiator{RadiatorHeat(c.oilRadiator, oilWater, oilShutters, airCapacity, waterCapacity, In.ambient)};
	auto const oilCapacityFlow{c.oilFlow * pumps * oilHeat};
	auto const least{std::min(waterCapacity, oilCapacityFlow)};
	auto const most{std::max(waterCapacity, oilCapacityFlow)};
	auto const toExchanger{CounterFlow(c.exchanger / least, least / most) * least * (oil - oilWater)};
	// the heat of the fuel the engine doesn't turn into work
	auto const lost{std::max(In.fuel * c.fuelHeat - std::max(In.shaftPower, 0.0), 0.0)};
	// the heater warms the water and, through the block, the oil alike: each by its share of the heat capacity
	auto const heater{In.heater ? 1000.0 * c.heaterPower / (c.engineCapacity + c.oilCapacity) : 0.0};
	engineWater += ((c.waterShare * lost - toEngineRadiator) / c.engineCapacity + heater) * In.dt;
	oil += ((c.oilShare * lost - toExchanger - c.oilLoss * (oil - In.ambient)) / c.oilCapacity + heater) * In.dt;
	oilWater += (toExchanger - toOilRadiator) / c.oilWaterCapacity * In.dt;
}

void DieselCooling::Restore(State const &Saved)
{
	engineWater = Saved.engineWater;
	oil = Saved.oil;
	oilWater = Saved.oilWater;
	fanRpm = Saved.fanRpm;
	// the fan's load on the engine, which the governor's next step goes by, as it was
	fanPower = couplingPower(fanRpm);
	engineShutters = Saved.engineShutters;
	oilShutters = Saved.oilShutters;
}

} // namespace physics
