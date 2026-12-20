/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the heat of the traction converters of the BR 285 (TRAXX F140 DE), one for the two motors of each bogie: each warms by
// what it loses of the power of its bogie and is cooled by the circuit of its water. too hot it switches its bogie off,
// and on again once it has cooled: the drive then has half its envelope and half its dynamic brake, and the friction
// brake gives what the motors leave of the train brake (TraxxInverters:). as the parts of the main circuit
// (maincircuit.h): the definition in `config`, the state behind queries and operations

#pragma once

#include <array>
#include <cstddef>
#include <limits>

namespace physics::br285
{

class InverterHeat
{
  public:
	static constexpr std::size_t bogies{2};

	// TraxxInverters: the numbers are those of the file alone: 0, the key isn't there (the temperatures not a number)
	struct Config
	{
		// RatedPower, of a bogie [W], at which a converter is RatedRise [K] over the air in time, cooled; HeatTime [s],
		// how long it takes to come to it
		double ratedPower{0.0};
		double ratedRise{0.0};
		double heatTime{0.0};
		// UncooledShare: of the heat its cooling takes away, what is left without it
		double uncooledShare{0.0};
		// TripTemp, at which a converter switches its bogie off, and ResetTemp, under which it switches it on again
		// [deg C]
		double tripTemperature{std::numeric_limits<double>::quiet_NaN()};
		double resetTemperature{std::numeric_limits<double>::quiet_NaN()};
		// of a converter, the drive's own (TraxxDrive: EtaConv): what it doesn't pass on warms it
		double efficiency{0.0};

		// the converters can warm and switch off
		bool IsValid() const;
		// the heat a converter gives away for each kelvin over the air, cooled [W/K], and the heat it takes for a
		// kelvin [J/K]
		double Conductance() const;
		double HeatCapacity() const;
	};
	Config config; // written only by the reader of the .fiz and the circuit as it completes

	struct Inputs
	{
		std::array<double, bogies> power{}; // of each bogie, at the rims, either way [W]
		bool cooled{true};
		double ambient{20.0}; // [deg C]
		double dt{0.0}; // [s]
	};
	void Update(Inputs const &in);

	// of the converter of a bogie: its temperature [deg C], which its first step begins from that of the air, and
	// whether it has its bogie switched off
	double Temperature(std::size_t bogie) const { return bogie < bogies ? temperature[bogie] : 0.0; }
	bool IsOff(std::size_t bogie) const { return bogie < bogies && off[bogie]; }
	// of the bogies, the share which drives and brakes: 1 with all of them, 0.5 with one
	double Share() const;

	struct State
	{
		std::array<double, bogies> temperature{};
		std::array<bool, bogies> off{};
		bool warmed{false}; // it has had a step, so the temperatures are their own
	};
	State Save() const { return {temperature, off, warmed}; }
	void Restore(State const &saved);

	// the temperature of the converter of a bogie set, for a test: over TripTemp it switches its bogie off at once
	void SetTemperatureForTest(std::size_t bogie, double value);

  private:
	std::array<double, bogies> temperature{20.0, 20.0};
	std::array<bool, bogies> off{};
	bool warmed{false};
};

} // namespace physics::br285
