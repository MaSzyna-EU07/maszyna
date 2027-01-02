/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the braking resistor of the BR 285 (TRAXX F140 DE): alike branches on the DC link behind a chopper, which take what
// the motors give back while they brake. each branch warms by its power and is cooled by the one fan of the resistor,
// of two speeds; its resistance goes up with its temperature, and near the greatest temperature the power it may take
// is taken back to nothing. the branches carry the power alike, so one temperature is that of each. as the parts of the
// main circuit (maincircuit.h): the definition in `config`, the state behind queries and operations

#pragma once

#include <limits>

namespace physics::br285
{

class BrakingResistor
{
  public:
	// TraxxBrakeResistor: the numbers are those of the file alone: 0, the key isn't there
	struct Config
	{
		int branches{0}; // Branches
		double coldResistance{0.0}; // R20, of a branch at 20 deg C [ohm]
		double temperatureCoefficient{0.0}; // Alpha, of the resistance [1/K]
		double ratedPower{0.0}; // Power, of a branch [W]
		double greatestTemperature{0.0}; // Tmax, at which a branch may take nothing [deg C]
		// Tderate, from which the power a branch may take is taken back, evenly to Tmax [deg C]; without the key at
		// Tmax at once
		double deratingTemperature{0.0};
		double heatCapacity{0.0}; // Capacity, of a branch [J/K]
		// UA, UALow, UAStill: the heat a branch gives the air for each kelvin over it with its fan fast, slow and
		// standing [W/K]; without the last two, that of UA
		double conductance{0.0};
		double conductanceLow{0.0};
		double conductanceStill{0.0};
		// the fan runs fast with the power of a branch over FanHighPower [W] or its temperature over FanHighTemp
		// [deg C], slow with them over FanLowPower or FanLowTemp, and stops with neither once the branch is under
		// FanStopTemp; without a key its condition never holds, and without FanStopTemp the fan stops at once
		double fanHighPower{std::numeric_limits<double>::infinity()};
		double fanHighTemperature{std::numeric_limits<double>::infinity()};
		double fanLowPower{std::numeric_limits<double>::infinity()};
		double fanLowTemperature{std::numeric_limits<double>::infinity()};
		double fanStopTemperature{std::numeric_limits<double>::infinity()};
		// FanHighDraw, FanLowDraw: what the one fan of all the branches takes from the DC link running fast and slow
		// [W]
		double fanHighDraw{0.0};
		double fanLowDraw{0.0};

		// there are branches which can take a power and give its heat away
		bool IsValid() const;
	};
	Config config; // written only by the reader of the .fiz

	// the temperature the resistance of the file is given at [deg C]
	static constexpr double coldTemperature{20.0};

	enum class Fan
	{
		standing,
		slow,
		fast,
	};

	struct Inputs
	{
		double power{0.0}; // what the chopper sends to all the branches together [W]
		double ambient{20.0}; // [deg C]
		double dt{0.0}; // [s]
		// the DC link the fan takes its power from has a voltage: without it the fan stands
		bool supplied{true};
	};
	void Update(Inputs const &in);

	// of a branch: its temperature [deg C], which its first step begins from that of the air, and its resistance at it
	// [ohm]
	double Temperature() const { return temperature; }
	double Resistance() const;
	// the power a branch takes with the chopper closed all the time at the voltage of the DC link [W]
	double GreatestPower(double voltage) const;
	// the share of its power a branch may take by its temperature: 1, falling to 0 between Tderate and Tmax
	double Allowed() const;
	// the share of their rated power the branches can take at the voltage [V], 1 at most: of the dynamic brake's force
	double Share(double voltage) const;
	// what all the branches can take at the voltage [W]
	double Capacity(double voltage) const;
	// what all the branches took at the last step [W], and the share of the time the chopper was closed for it at the
	// voltage [V]
	double Power() const { return power; }
	double Duty(double voltage) const;
	Fan FanState() const { return fan; }
	// what the fan of the resistor takes from the DC link [W]
	double FanDraw() const;

	struct State
	{
		double temperature{0.0};
		double power{0.0};
		Fan fan{Fan::standing};
		bool warmed{false}; // it has had a step, so the temperature is its own
	};
	State Save() const { return {temperature, power, fan, warmed}; }
	void Restore(State const &saved);

	// the temperature of the branches set, for a test
	void SetTemperatureForTest(double value);

  private:
	// the fan by the power of a branch and its temperature
	Fan fanBy(double branchPower) const;
	double conductanceOf(Fan state) const;

	double temperature{coldTemperature};
	double power{0.0};
	Fan fan{Fan::standing};
	bool warmed{false};
};

} // namespace physics::br285
