/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the DC link of the BR 285 (TRAXX F140 DE): a synchronous generator on a diode rectifier, so the voltage goes with the
// revolutions of the engine, down to the least one the auxiliary converter works at; the two traction converters and
// the auxiliaries take their power from it. while the motors brake the converters give it power: the auxiliaries take
// theirs of it, and what is left over the chopper sends to the braking resistors, holding the link at its rated voltage,
// over what the rectifier gives, which then gives nothing. as the parts of the main circuit (maincircuit.h): the
// definition in `config`, the state behind queries and operations

#pragma once

namespace physics::br285
{

class DcLink
{
  public:
	struct Config
	{
		// of the file alone: 0, the key isn't there
		double ratedVoltage{0.0}; // Udc, at the rated revolutions of the engine [V]
		double leastVoltage{0.0}; // UdcMin, held under the revolutions which give it [V]; 0, the voltage isn't held
	};
	Config config;

	struct Inputs
	{
		double revolutionsShare{0.0}; // of the engine, of its rated ones; 0, the generator stands
		double tractionPower{0.0}; // what the traction converters take [W]; under 0, what they give
		double auxiliaryPower{0.0}; // what the auxiliaries take [W]
	};
	void Update(Inputs const &in);

	double Voltage() const { return voltage; } // [V]
	// what the rectifier gives the link, and what the traction converters take of it, under 0 what they give it [A]
	double Current() const { return current; }
	double TractionCurrent() const { return tractionCurrent; }
	// what the chopper sends to the braking resistors: what the converters give over what the auxiliaries take [W]
	double ResistorPower() const { return resistorPower; }
	// what the generator gives the rectifier [W]
	double Power() const { return voltage * current; }

	struct State
	{
		double voltage{0.0};
		double current{0.0};
		double tractionCurrent{0.0};
	};
	State Save() const { return {voltage, current, tractionCurrent}; }
	void Restore(State const &saved);

  private:
	double voltage{0.0};
	double current{0.0};
	double tractionCurrent{0.0};
	double resistorPower{0.0};
};

} // namespace physics::br285
