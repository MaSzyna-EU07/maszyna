/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the cooling of a diesel engine by its heat balance, section Cooling: of the .fiz with CoolingModel=HeatBalance, as the
// ST44 (M62) has it (E. Domański, Z. Ożóg, "Lokomotywy spalinowe serii ST44", WKiŁ 1984, ch. 3): two open water circuits,
// that of the engine with its radiator and that of the oil, whose water cools the oil in a heat exchanger and itself in
// the other radiator; one fan for both, driven from the engine through a hydraulic coupling the thermostats fill: the fan
// runs from the opening of the shutters (water WaterShutterTemperature, oil OilShutterTemperature) to its full speed
// (WaterFanFullTemperature, OilFanFullTemperature), its power with the cube of its speed. the radiators by eps-NTU in
// cross flow, the exchanger in counter flow.
//
//   Cs dTs/dt = Qw - Qrad,s        Co dTo/dt = Qo - Qx        Cc dTc/dt = Qx - Qrad,c
//
// held by physics::Vehicle as dieselCooling. the definition in `config`, the state behind queries and operations

#pragma once

namespace physics
{

class DieselCooling
{
  public:
	struct Config
	{
		bool enabled{false}; // Engine: CoolingModel=HeatBalance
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

	struct Inputs
	{
		double fuel{0.0}; // the fuel the engine burns [kg/s]
		double shaftPower{0.0}; // the power the engine gives its shaft [W]
		double engineRpm{0.0};
		double ambient{20.0}; // [degrees C]
		double speed{0.0}; // of the vehicle [m/s]
		// the control from the desk (ch. 7.9.3): automatic, the thermostats work the shutters and the fan; by hand, the
		// switches of the water and oil shutters and of the fan open them and fill its coupling. the cylinders need air
		bool automatic{true};
		bool waterShutters{false};
		bool oilShutters{false};
		bool fan{false};
		bool air{true};
		bool heater{false}; // the water heater working, the water pump with it
		double dt{0.0};
		double ratedShaftPower{0.0}; // of the engine at its rated revolutions [W], which ChargeAirRise goes by
	};
	void Update(Inputs const &In);
	// all at the temperature
	void Set(double Temperature);

	double EngineWater() const { return engineWater; }
	double Oil() const { return oil; }
	double OilWater() const { return oilWater; }
	// the charge air as its cooler gives it to the engine after the last step [degrees C], by ChargeAirRise
	double ChargeAir() const { return chargeAir; }
	// the metal of the engine with BlockCapacity, else its water [degrees C]
	double Block() const { return config.blockCapacity > 0.0 ? block : engineWater; }
	double FanRpm() const { return fanRpm; }
	double FanPower() const { return fanPower; } // [W], what the coupling takes from the shaft
	bool EngineShutters() const { return engineShutters; }
	bool OilShutters() const { return oilShutters; }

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
	void Restore(State const &Saved);

  private:
	// what the coupling of the fan takes from the shaft at the speed of the fan [W]
	double couplingPower(double Rpm) const;
	// the share of its full speed the drive lets the fan have, by the share of its rated revolutions the engine turns at
	double fanDrive(double SpeedRatio) const;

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

} // namespace physics
