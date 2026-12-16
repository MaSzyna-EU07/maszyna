/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the stages of the motors' field shunting of a diesel-electric let in and taken out by the voltage of the generator
// (FieldWeakening: OnVoltage), as on the SP32 ("Obsluga i utrzymanie lokomotywy spalinowej serii SP32", vol. 1A,
// p. 139-140): the relay d14 lets the first stage in when the rectified voltage reaches 870 V; the time relay d15 then
// lets the next one in about 10 s later, when the voltage has reached 870 V again. the relay e20, which holds the
// stages, drops out with the voltage under 600 V and takes the last stage out; with that contactor open it picks up
// again, so each fall of the voltage takes out one stage. the manual gives no time for e20: OffDelay is how long the
// voltage has to stay under OffVoltage, without which the fall of the voltage right after a stage has come in, the
// excitation of the generator not yet moved, would take the stage out again.
// held by physics::sp32::DieselElectricCircuit as `voltageRelays`. as the parts of the main circuit (maincircuit.h): the
// definition in `config`, the state behind queries and operations

#pragma once

namespace physics::sp32
{

class FieldVoltageRelays
{
  public:
	struct Config
	{
		double onVoltage{0.0}; // OnVoltage, of the generator, at which a stage comes in [V]; 0, no such relays
		double offVoltage{0.0}; // OffVoltage, under which a stage goes out [V]
		double stageDelay{10.0}; // StageDelay, after a stage has come in or gone out before the next one may come in [s]
		double offDelay{0.0}; // OffDelay, the voltage has to stay under OffVoltage for a stage to go out [s]
	};
	Config config;

	bool IsDefined() const { return config.onVoltage > 0.0; }

	// what a step goes by
	struct Inputs
	{
		double voltage{0.0}; // of the generator [V]
		bool allowed{false}; // the excitation on
		int stages{0}; // the stages it may let in
		double dt{0.0}; // [s]
	};
	// a step: the stage after it
	int Update(Inputs const &in)
	{
		if (false == in.allowed)
		{
			Reset();
			return stage;
		}
		lowTime = in.voltage < config.offVoltage ? lowTime + in.dt : 0.0;
		if (stage > 0)
		{
			sinceChange += in.dt;
		}
		if (stage > 0 && lowTime >= config.offDelay && in.voltage < config.offVoltage)
		{
			--stage;
			sinceChange = 0.0;
			lowTime = 0.0;
			return stage;
		}
		// the first stage at once, each next one after the time relay
		if (stage < in.stages && in.voltage >= config.onVoltage && (stage == 0 || sinceChange >= config.stageDelay))
		{
			++stage;
			sinceChange = 0.0;
		}
		return stage;
	}
	void Reset()
	{
		stage = 0;
		sinceChange = 0.0;
		lowTime = 0.0;
	}
	int Stage() const { return stage; }

	// the state of the relays, for a snapshot
	struct State
	{
		int stage{0};
		double sinceChange{0.0};
		double lowTime{0.0};
	};
	State Save() const { return {stage, sinceChange, lowTime}; }
	void Restore(State const &saved)
	{
		stage = saved.stage;
		sinceChange = saved.sinceChange;
		lowTime = saved.lowTime;
	}

  private:
	int stage{0};
	double sinceChange{0.0}; // since a stage came in or went out, with a stage in [s]
	double lowTime{0.0}; // the voltage has been under OffVoltage for [s]
};

} // namespace physics::sp32
