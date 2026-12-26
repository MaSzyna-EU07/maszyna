/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the cooling of the BR 285's MTU 16V 4000 R43L by its heat balance (TraxxCooling:), the BR 285's own: the cooling of
// the ST44 (dieselcooling.h) as it was when the BR 285 was put together, with what the MTU 4000 has besides. two water
// circuits, that of the engine (HT) with its thermostat and radiator, and the second (NT), which cools the oil in an
// exchanger and the charge air, its shutters and fan going by its own water; the fan driven hydrostatically, at the
// speed the thermostats ask for whatever the revolutions; the block of the engine a body of its own, which its water
// warms and which warms the oil standing in it; the pumps on the engine standing with it; the Webasto with a pump of
// its own. kept apart from the shared cooling so that a change to one leaves the other as it was. held by the main
// circuit (maincircuit.h), which reads its section and keeps its state in its snapshot record

#pragma once

#include <string>

#include "physics/components/enginecooling.h"

namespace physics::br285
{

class EngineCooling final : public physics::EngineCooling
{
  public:
	struct Config
	{
		bool enabled{false}; // TraxxCooling: read
		// the shares of the heat of the fuel not turned into work that go into the water and into the oil
		double waterShare{0.25};
		double oilShare{0.14};
		double fuelHeat{42.7e6}; // the lower heating value of the fuel [J/kg]
		// the heat capacities [J/K]: the engine's circuit with the metal of the engine, the oil, the oil's circuit
		double engineCapacity{4.49e6};
		double oilCapacity{2.20e6};
		double oilWaterCapacity{1.59e6};
		// the radiators and the exchanger [W/K]
		double engineRadiator{30.0e3};
		double oilRadiator{40.0e3};
		double exchanger{60.0e3};
		// the flows at the rated revolutions: the water of a circuit [kg/s], the oil [kg/s], the air of the fan [m3/s]
		double waterFlow{20.8};
		double oilFlow{13.6};
		double fanFlow{40.0};
		double naturalFlow{1.5}; // the air through the radiators with the fan standing [m3/s]
		double ramFlow{0.3}; // more with the speed of the vehicle [m3/s per m/s]
		// the fan: its speed at the rated revolutions of the engine [rpm], its power there [kW], the time its coupling fills in
		double fanRpm{1395.0};
		double fanPower{64.4};
		double fanTime{4.0};
		double ratedRpm{750.0};
		// the thermostats [degrees C]
		double waterShutterTemperature{75.0};
		double waterFanFullTemperature{85.0};
		double oilShutterTemperature{65.0};
		double oilFanFullTemperature{70.0};
		double shutterHysteresis{5.0};
		// OilThermostat=Water: the shutters and the fan of the second circuit go by its own water and not by the oil, at
		// OilShutterTemperature and OilFanFullTemperature; as the low temperature circuit of an engine whose water cools
		// its charge air and its oil (MTU 4000)
		bool oilWaterThermostat{false};
		// ChargeAirRise: how much warmer than the water of the second circuit the charge air is with the engine at its
		// rated power [K], less in proportion with less power; 0, the charge air is that water's temperature
		double chargeAirRise{0.0};
		// HydrostaticFan=Yes: the fan is driven by a hydrostatic motor whose regulator gives it the speed the thermostats
		// ask for whatever the revolutions of the engine, as long as the engine turns its pump; without it the fan turns
		// with the engine through its coupling
		bool hydrostaticFan{false};
		// the losses of the engine and of the oil to the air of the engine room [W/K]
		double engineLoss{150.0};
		double oilLoss{50.0};
		// HeaterPower: the water heater [kW], run with the water pump; it warms the block of the engine standing, with the water
		// and the oil in it alike
		double heaterPower{30.0};
		// HeaterOwnPump=Yes: the heater runs its water by a pump of its own (the Webasto), not by the water pump
		bool heaterOwnPump{false};
		// WaterThermostatOpen, WaterThermostatFull: the thermostat of the engine's water lets it to its radiator from the
		// one temperature, wholly from the other [deg C]; under it the water goes round the engine alone. 0, the key isn't
		// there: the radiator has all the water at any temperature
		double waterThermostatOpen{0.0};
		double waterThermostatFull{0.0};
		// StandingFlow: the share of their flow the pumps driven from the engine give with the engine stopped, which is
		// none for pumps on the engine; 0.05, the key isn't there, as before
		double standingFlow{0.05};
		// BlockOilConductance: the heat between the block with the engine's water and the oil in it [W/K], with the
		// pumps or without, as of the oil standing in the sump; 0, the key isn't there: none
		double blockOilConductance{0.0};
		// BlockCapacity: the heat capacity of the metal of the engine as a body of its own [J/K], warmed and cooled by its
		// water through BlockConductance [W/K]; it then loses EngineLoss to the engine room and warms the oil by
		// BlockOilConductance, and the heater warms the water alone. 0, the key isn't there: the metal is in
		// EngineCapacity, with the water
		double blockCapacity{0.0};
		double blockConductance{0.0};
	};
	Config config;

	using Inputs = physics::EngineCooling::Inputs;
	void Update(Inputs const &in) override;
	// all at the temperature
	void Set(double temperature) override;

	double EngineWater() const override { return engineWater; }
	double Oil() const override { return oil; }
	double OilWater() const override { return oilWater; }
	// the charge air as its cooler gives it to the engine after the last step [degrees C], by ChargeAirRise
	double ChargeAir() const override { return chargeAir; }
	// the metal of the engine with BlockCapacity, else its water [degrees C]
	double Block() const { return config.blockCapacity > 0.0 ? block : engineWater; }
	double FanRpm() const override { return fanRpm; }
	double FanPower() const override { return fanPower; } // [W], what the coupling takes from the shaft
	bool EngineShutters() const override { return engineShutters; }
	bool OilShutters() const override { return oilShutters; }
	bool HeaterOwnPump() const override { return config.heaterOwnPump; }

	// a line of TraxxCooling:
	void Read(std::string const &line);

	struct State
	{
		double engineWater{20.0};
		double oil{20.0};
		double oilWater{20.0};
		double fanRpm{0.0};
		bool engineShutters{false};
		bool oilShutters{false};
		double chargeAir{20.0};
		double block{20.0};
	};
	State Save() const { return {engineWater, oil, oilWater, fanRpm, engineShutters, oilShutters, chargeAir, block}; }
	void Restore(State const &saved);

  private:
	// what the coupling of the fan takes from the shaft at the speed of the fan [W]
	double couplingPower(double rpm) const;
	// the share of its full speed the drive lets the fan have, by the share of its rated revolutions the engine turns at
	double fanDrive(double speedRatio) const;

	double engineWater{20.0};
	double oil{20.0};
	double oilWater{20.0};
	double chargeAir{20.0};
	double block{20.0};
	double fanRpm{0.0};
	double fanPower{0.0};
	bool engineShutters{false};
	bool oilShutters{false};
};

} // namespace physics::br285
