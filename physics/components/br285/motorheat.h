/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the heat of the traction motors of the BR 285 (TRAXX F140 DE), the four of them as one body: they warm by the losses
// of the force they give, in the copper with its square and in the iron with the speed, and are cooled by their fans,
// fast or slow; over a temperature the control takes the force of the drive back, to that the motors may give for ever
// (TraxxMotors:). as the parts of the main circuit (maincircuit.h): the definition in `config`, the state behind
// queries and operations

#pragma once

#include <limits>

namespace physics::br285
{

class MotorHeat
{
  public:
	// TraxxMotors: the numbers are those of the file alone: 0, the key isn't there (CopperShare under 0, the
	// temperatures not a number); without LowFanCooling the fans take the heat away slow as fast
	struct Config
	{
		// ContinuousForce, at the rims, which the motors give for ever at ContinuousSpeed [m/s] with their fans fast,
		// ContinuousRise [K] over the air then [N]
		double continuousForce{0.0};
		double continuousRise{0.0};
		double continuousSpeed{0.0};
		// CopperShare: of the losses at that point those of the copper, going with the square of the force; the rest
		// those of the iron, going with the speed, no faster than up to LossSpeedMax [m/s], half of them whatever the
		// force and half with it up to the continuous one
		double copperShare{-1.0};
		double lossSpeedMax{0.0};
		// HeatTime: how long the motors take to come to their temperature with the fans fast [s], LowFanCooling the share
		// of the heat the fans take away slow
		double heatTime{0.0};
		double lowFanCooling{1.0};
		// DerateFrom, DerateTo [deg C]: the force the control asks for taken back evenly between them, from the whole
		// envelope to the continuous force at rest
		double derateFrom{std::numeric_limits<double>::quiet_NaN()};
		double derateTo{std::numeric_limits<double>::quiet_NaN()};
		// the force of the envelope at rest [N], the drive's own (TraxxDrive: F0)
		double startingForce{0.0};

		// the motors can warm and be taken back
		bool IsValid() const;
	};
	Config config; // written only by the reader of the .fiz and the circuit as it completes

	struct Inputs
	{
		double force{0.0}; // at the rims, of all the motors together, either way [N]
		double speed{0.0}; // [m/s]
		bool fansFast{true};
		double ambient{20.0}; // [deg C]
		double dt{0.0}; // [s]
	};
	void Update(Inputs const &in);

	// the temperature of the motors [deg C], which their first step begins from that of the air
	double Temperature() const { return temperature; }
	// what the force would bring them to in time with the speed and the fans [K over the air]
	double SteadyRise(double force, double speed, bool fansFast) const;
	// the share of its envelope the control may ask the drive for by the temperature of the motors: 1, falling to
	// ContinuousForce / F0 between DerateFrom and DerateTo
	double ForceLimit() const;

	struct State
	{
		double temperature{0.0};
		bool warmed{false}; // it has had a step, so the temperature is its own
	};
	State Save() const { return {temperature, warmed}; }
	void Restore(State const &saved);

	// the temperature of the motors set, for a test
	void SetTemperatureForTest(double value);

  private:
	double temperature{20.0};
	bool warmed{false};
};

} // namespace physics::br285
