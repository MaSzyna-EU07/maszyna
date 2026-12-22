/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/br285/enginecooling.h"

#include "physics/components/fizvalues.h"
#include "physics/components/heatexchange.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <cmath>

namespace physics::br285
{

namespace
{

using heatexchange::airHeat;
using heatexchange::CounterFlow;
using heatexchange::oilHeat;
using heatexchange::RadiatorHeat;
using heatexchange::waterHeat;

} // namespace

double EngineCooling::couplingPower(double const rpm) const
{
	// the coupling slips 5 %
	return config.fanRpm > 0.0 ? 1000.0 * config.fanPower * std::pow(rpm / config.fanRpm, 3.0) / 0.95 : 0.0;
}

double EngineCooling::fanDrive(double const speedRatio) const
{
	if (false == config.hydrostaticFan)
	{
		return speedRatio;
	}
	return speedRatio > 0.0 ? 1.0 : 0.0;
}

void EngineCooling::Set(double const temperature)
{
	engineWater = temperature;
	oil = temperature;
	oilWater = temperature;
	chargeAir = temperature;
	block = temperature;
	fanRpm = 0.0;
	fanPower = 0.0;
	engineShutters = false;
	oilShutters = false;
}

void EngineCooling::Update(Inputs const &in)
{
	if (in.dt <= 0.0)
	{
		return;
	}
	auto const &c{config};
	// the thermostats: the shutters open at their temperature and close a hysteresis under it; the hydraulic coupling of
	// the fan fills between the opening of the shutters and the full temperatures. by hand, the switches of the desk
	auto fill{0.0};
	if (in.automatic)
	{
		engineShutters = engineWater >= c.waterShutterTemperature || (engineShutters && engineWater > c.waterShutterTemperature - c.shutterHysteresis);
		// the thermostat of the second circuit on the oil, or on that circuit's own water
		auto const second{c.oilWaterThermostat ? oilWater : oil};
		oilShutters = second >= c.oilShutterTemperature || (oilShutters && second > c.oilShutterTemperature - c.shutterHysteresis);
		auto const waterFill{(engineWater - c.waterShutterTemperature) / std::max(c.waterFanFullTemperature - c.waterShutterTemperature, 0.1)};
		auto const oilFill{(second - c.oilShutterTemperature) / std::max(c.oilFanFullTemperature - c.oilShutterTemperature, 0.1)};
		fill = engineShutters || oilShutters ? std::clamp(std::max(waterFill, oilFill), 0.0, 1.0) : 0.0;
	}
	else
	{
		engineShutters = in.waterShutters;
		oilShutters = in.oilShutters;
		fill = in.fan ? 1.0 : 0.0;
	}
	if (false == in.air)
	{
		// the cylinders of the shutters and of the coupling without their air: the shutters fall shut, the coupling empties
		engineShutters = false;
		oilShutters = false;
		fill = 0.0;
	}
	auto const speedRatio{c.ratedRpm > 0.0 ? std::max(in.engineRpm, 0.0) / c.ratedRpm : 0.0};
	auto const target{fill * c.fanRpm * fanDrive(speedRatio)};
	fanRpm = std::lerp(fanRpm, target, std::min(1.0, in.dt / std::max(c.fanTime, in.dt)));
	fanPower = couplingPower(fanRpm);
	// the air: half of it through each radiator; the water and the oil by the pumps driven from the engine
	auto const air{(c.fanRpm > 0.0 ? c.fanFlow * fanRpm / c.fanRpm : 0.0) + c.naturalFlow + c.ramFlow * std::abs(in.speed)};
	auto const airCapacity{0.5 * air * airHeat};
	auto const pumps{std::max(speedRatio, c.standingFlow)};
	auto const waterCapacity{c.waterFlow * pumps * waterHeat};
	// the share of the engine's water the thermostat lets to the radiator
	auto const thermostat{c.waterThermostatFull > c.waterThermostatOpen && c.waterThermostatOpen > 0.0
	                          ? std::clamp((engineWater - c.waterThermostatOpen) / (c.waterThermostatFull - c.waterThermostatOpen), 0.0, 1.0)
	                          : 1.0};
	// with a block of its own the metal loses the heat to the engine room, else the water with the metal in it
	auto const hasBlock{c.blockCapacity > 0.0};
	auto const metal{hasBlock ? block : engineWater};
	auto const toEngineRadiator{RadiatorHeat(c.engineRadiator, engineWater, engineShutters, airCapacity, waterCapacity * thermostat, in.ambient) +
	                            (hasBlock ? 0.0 : c.engineLoss * (engineWater - in.ambient))};
	auto const toOilRadiator{RadiatorHeat(c.oilRadiator, oilWater, oilShutters, airCapacity, waterCapacity, in.ambient)};
	auto const oilCapacityFlow{c.oilFlow * pumps * oilHeat};
	auto const least{std::min(waterCapacity, oilCapacityFlow)};
	auto const most{std::max(waterCapacity, oilCapacityFlow)};
	auto const toExchanger{least > 0.0 ? CounterFlow(c.exchanger / least, least / most) * least * (oil - oilWater) : 0.0};
	auto const toOil{c.blockOilConductance * (metal - oil)};
	auto const toBlock{hasBlock ? c.blockConductance * (engineWater - block) : 0.0};
	// the heat of the fuel the engine doesn't turn into work
	auto const lost{std::max(in.fuel * c.fuelHeat - std::max(in.shaftPower, 0.0), 0.0)};
	auto const heaterPower{in.heater ? 1000.0 * c.heaterPower : 0.0};
	if (hasBlock)
	{
		// the heater warms the water going round, which warms the metal, which warms the oil
		block += (toBlock - toOil - c.engineLoss * (block - in.ambient)) / c.blockCapacity * in.dt;
		engineWater += (c.waterShare * lost - toEngineRadiator - toBlock + heaterPower) / c.engineCapacity * in.dt;
		oil += (c.oilShare * lost - toExchanger + toOil - c.oilLoss * (oil - in.ambient)) / c.oilCapacity * in.dt;
	}
	else
	{
		// the heater warms the water and, through the block, the oil alike: each by its share of the heat capacity
		auto const heater{heaterPower / (c.engineCapacity + c.oilCapacity)};
		engineWater += ((c.waterShare * lost - toEngineRadiator - toOil) / c.engineCapacity + heater) * in.dt;
		oil += ((c.oilShare * lost - toExchanger + toOil - c.oilLoss * (oil - in.ambient)) / c.oilCapacity + heater) * in.dt;
	}
	oilWater += (toExchanger - toOilRadiator) / c.oilWaterCapacity * in.dt;
	// the charge air leaves its cooler warmer than the water of the second circuit by the share of the rated power
	chargeAir = oilWater + (in.ratedShaftPower > 0.0 ? c.chargeAirRise * std::max(in.shaftPower, 0.0) / in.ratedShaftPower : 0.0);
}

void EngineCooling::Restore(State const &saved)
{
	engineWater = saved.engineWater;
	oil = saved.oil;
	oilWater = saved.oilWater;
	chargeAir = saved.chargeAir;
	block = saved.block;
	fanRpm = saved.fanRpm;
	// the fan's load on the engine, which the governor's next step goes by, as it was
	fanPower = couplingPower(fanRpm);
	engineShutters = saved.engineShutters;
	oilShutters = saved.oilShutters;
}

// TraxxCooling: the keys of the shared Cooling: of the time (dieselcooling.h) and the MTU 4000's own: OilThermostat=Water,
// HydrostaticFan=Yes, ChargeAirRise [K], WaterThermostatOpen and WaterThermostatFull [deg C], StandingFlow [share],
// BlockOilConductance, BlockConductance [W/K], BlockCapacity [J/K], HeaterOwnPump=Yes
void EngineCooling::Read(std::string const &line)
{
	using physics::fiz::ReadNotNegative;
	using physics::fiz::ReadPositive;
	config.enabled = true;
	ReadNotNegative(config.waterShare, "WaterShare", line);
	ReadNotNegative(config.oilShare, "OilShare", line);
	ReadPositive(config.fuelHeat, "FuelHeat", line);
	ReadPositive(config.engineCapacity, "EngineCapacity", line);
	ReadPositive(config.oilCapacity, "OilCapacity", line);
	ReadPositive(config.oilWaterCapacity, "OilWaterCapacity", line);
	ReadNotNegative(config.engineRadiator, "EngineRadiator", line);
	ReadNotNegative(config.oilRadiator, "OilRadiator", line);
	ReadNotNegative(config.exchanger, "Exchanger", line);
	ReadPositive(config.waterFlow, "WaterFlow", line);
	ReadPositive(config.oilFlow, "OilFlow", line);
	ReadNotNegative(config.fanFlow, "FanFlow", line);
	ReadNotNegative(config.naturalFlow, "NaturalFlow", line);
	ReadNotNegative(config.ramFlow, "RamFlow", line);
	ReadNotNegative(config.fanRpm, "FanRpm", line);
	ReadNotNegative(config.fanPower, "FanPower", line);
	ReadPositive(config.fanTime, "FanTime", line);
	ReadPositive(config.ratedRpm, "RatedRpm", line);
	ReadNotNegative(config.waterShutterTemperature, "WaterShutterTemperature", line);
	ReadNotNegative(config.waterFanFullTemperature, "WaterFanFullTemperature", line);
	ReadNotNegative(config.oilShutterTemperature, "OilShutterTemperature", line);
	ReadNotNegative(config.oilFanFullTemperature, "OilFanFullTemperature", line);
	ReadNotNegative(config.shutterHysteresis, "ShutterHysteresis", line);
	config.oilWaterThermostat = ToLower(extract_value("OilThermostat", line)) == "water";
	config.hydrostaticFan = ToLower(extract_value("HydrostaticFan", line)) == "yes";
	ReadNotNegative(config.chargeAirRise, "ChargeAirRise", line);
	ReadNotNegative(config.engineLoss, "EngineLoss", line);
	ReadNotNegative(config.oilLoss, "OilLoss", line);
	ReadNotNegative(config.heaterPower, "HeaterPower", line);
	ReadNotNegative(config.waterThermostatOpen, "WaterThermostatOpen", line);
	ReadNotNegative(config.waterThermostatFull, "WaterThermostatFull", line);
	physics::fiz::ReadShare(config.standingFlow, "StandingFlow", line, false);
	ReadNotNegative(config.blockOilConductance, "BlockOilConductance", line);
	ReadNotNegative(config.blockCapacity, "BlockCapacity", line);
	ReadNotNegative(config.blockConductance, "BlockConductance", line);
	config.heaterOwnPump = ToLower(extract_value("HeaterOwnPump", line)) == "yes";
}

} // namespace physics::br285
