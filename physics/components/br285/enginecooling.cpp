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
#include "utilities/parser.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <cmath>

namespace physics::br285
{

namespace
{

constexpr double waterHeat{4190.0}; // [J/(kg K)]
constexpr double oilHeat{2000.0}; // [J/(kg K)]
constexpr double airHeat{1.15 * 1005.0}; // of a cubic metre [J/(m3 K)]

// the effectiveness of a cross flow exchanger, both fluids unmixed
double crossFlow(double const Ntu, double const Ratio)
{
	if (Ntu <= 0.0)
	{
		return 0.0;
	}
	return 1.0 - std::exp(std::pow(Ntu, 0.22) / std::max(Ratio, 1e-6) * (std::exp(-Ratio * std::pow(Ntu, 0.78)) - 1.0));
}

// the effectiveness of a counter flow exchanger
double counterFlow(double const Ntu, double const Ratio)
{
	if (Ratio >= 0.999)
	{
		return Ntu / (1.0 + Ntu);
	}
	auto const e{std::exp(-Ntu * (1.0 - Ratio))};
	return (1.0 - e) / (1.0 - Ratio * e);
}

// the heat a radiator gives the air [W]: its conductance and the air through it as the shutters are, the water by its
// pump, from the water at the temperature
double radiatorHeat(double const Conductance, double const Water, bool const Open, double const AirCapacity, double const WaterCapacity, double const Ambient)
{
	auto const airSide{AirCapacity * (Open ? 1.0 : 0.08)};
	auto const least{std::min(airSide, WaterCapacity)};
	if (least <= 0.0 || Conductance <= 0.0)
	{
		// no air through it (the fan stopped, NaturalFlow=0, the vehicle standing) or no radiator: it gives no heat
		return 0.0;
	}
	auto const most{std::max(airSide, WaterCapacity)};
	return crossFlow(Conductance * (Open ? 1.0 : 0.15) / least, least / most) * least * (Water - Ambient);
}

} // namespace

double EngineCooling::couplingPower(double const Rpm) const
{
	// the coupling slips 5 %
	return config.fanRpm > 0.0 ? 1000.0 * config.fanPower * std::pow(Rpm / config.fanRpm, 3.0) / 0.95 : 0.0;
}

double EngineCooling::fanDrive(double const SpeedRatio) const
{
	if (false == config.hydrostaticFan)
	{
		return SpeedRatio;
	}
	return SpeedRatio > 0.0 ? 1.0 : 0.0;
}

void EngineCooling::Set(double const Temperature)
{
	engineWater = Temperature;
	oil = Temperature;
	oilWater = Temperature;
	chargeAir = Temperature;
	block = Temperature;
	fanRpm = 0.0;
	fanPower = 0.0;
	engineShutters = false;
	oilShutters = false;
}

void EngineCooling::Update(Inputs const &In)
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
		// the thermostat of the second circuit on the oil, or on that circuit's own water
		auto const second{c.oilWaterThermostat ? oilWater : oil};
		oilShutters = second >= c.oilShutterTemperature || (oilShutters && second > c.oilShutterTemperature - c.shutterHysteresis);
		auto const waterFill{(engineWater - c.waterShutterTemperature) / std::max(c.waterFanFullTemperature - c.waterShutterTemperature, 0.1)};
		auto const oilFill{(second - c.oilShutterTemperature) / std::max(c.oilFanFullTemperature - c.oilShutterTemperature, 0.1)};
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
	auto const target{fill * c.fanRpm * fanDrive(speedRatio)};
	fanRpm += (target - fanRpm) * std::min(1.0, In.dt / std::max(c.fanTime, In.dt));
	fanPower = couplingPower(fanRpm);
	// the air: half of it through each radiator; the water and the oil by the pumps driven from the engine
	auto const air{(c.fanRpm > 0.0 ? c.fanFlow * fanRpm / c.fanRpm : 0.0) + c.naturalFlow + c.ramFlow * std::abs(In.speed)};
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
	auto const toEngineRadiator{radiatorHeat(c.engineRadiator, engineWater, engineShutters, airCapacity, waterCapacity * thermostat, In.ambient) +
	                            (hasBlock ? 0.0 : c.engineLoss * (engineWater - In.ambient))};
	auto const toOilRadiator{radiatorHeat(c.oilRadiator, oilWater, oilShutters, airCapacity, waterCapacity, In.ambient)};
	auto const oilCapacityFlow{c.oilFlow * pumps * oilHeat};
	auto const least{std::min(waterCapacity, oilCapacityFlow)};
	auto const most{std::max(waterCapacity, oilCapacityFlow)};
	auto const toExchanger{least > 0.0 ? counterFlow(c.exchanger / least, least / most) * least * (oil - oilWater) : 0.0};
	auto const toOil{c.blockOilConductance * (metal - oil)};
	auto const toBlock{hasBlock ? c.blockConductance * (engineWater - block) : 0.0};
	// the heat of the fuel the engine doesn't turn into work
	auto const lost{std::max(In.fuel * c.fuelHeat - std::max(In.shaftPower, 0.0), 0.0)};
	auto const heaterPower{In.heater ? 1000.0 * c.heaterPower : 0.0};
	if (hasBlock)
	{
		// the heater warms the water going round, which warms the metal, which warms the oil
		block += (toBlock - toOil - c.engineLoss * (block - In.ambient)) / c.blockCapacity * In.dt;
		engineWater += (c.waterShare * lost - toEngineRadiator - toBlock + heaterPower) / c.engineCapacity * In.dt;
		oil += (c.oilShare * lost - toExchanger + toOil - c.oilLoss * (oil - In.ambient)) / c.oilCapacity * In.dt;
	}
	else
	{
		// the heater warms the water and, through the block, the oil alike: each by its share of the heat capacity
		auto const heater{heaterPower / (c.engineCapacity + c.oilCapacity)};
		engineWater += ((c.waterShare * lost - toEngineRadiator - toOil) / c.engineCapacity + heater) * In.dt;
		oil += ((c.oilShare * lost - toExchanger + toOil - c.oilLoss * (oil - In.ambient)) / c.oilCapacity + heater) * In.dt;
	}
	oilWater += (toExchanger - toOilRadiator) / c.oilWaterCapacity * In.dt;
	// the charge air leaves its cooler warmer than the water of the second circuit by the share of the rated power
	chargeAir = oilWater + (In.ratedShaftPower > 0.0 ? c.chargeAirRise * std::max(In.shaftPower, 0.0) / In.ratedShaftPower : 0.0);
}

void EngineCooling::Restore(State const &Saved)
{
	engineWater = Saved.engineWater;
	oil = Saved.oil;
	oilWater = Saved.oilWater;
	chargeAir = Saved.chargeAir;
	block = Saved.block;
	fanRpm = Saved.fanRpm;
	// the fan's load on the engine, which the governor's next step goes by, as it was
	fanPower = couplingPower(fanRpm);
	engineShutters = Saved.engineShutters;
	oilShutters = Saved.oilShutters;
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
