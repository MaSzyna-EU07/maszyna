/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the shunt field relays of a diesel-electric that go by the speed and by the current of a motor, with a delay (RelayType=3),
// as on the SM31 (S. Węclewski, "Lokomotywy spalinowe serii SM31", p. 114-115): the contacts of the speedometer allow a
// stage of shunting once the speed reaches its threshold, but only while the current relay of a motor is released. the
// relay picks up at ShuntCurrentBlock and drops out at ShuntCurrentRelease; picked up, it takes the field back to full.
// going up a stage waits ShuntDelay with the excitation of the generator at its minimum, going down takes a moment.
// held by physics::Vehicle as shuntCurrentRelay. as the parts of the main circuit (maincircuit.h): the definition in
// `config`, the state behind queries and operations

#pragma once

namespace physics
{

class ShuntCurrentRelay
{
  public:
	struct Config
	{
		double currentBlock{0.0}; // the current of one motor the relay picks up at [A]; 0, no current relay
		double currentRelease{0.0}; // the current of one motor it drops out at [A]
		double delay{0.0}; // how long going up a stage takes [s]
		// how far under its threshold the speed may fall while a stage waits to go up [km/h], the excitation going down
		// meanwhile; a stage goes down at the speed of going down of MotorParamTable, which has the hysteresis of the
		// contact in it
		double speedHysteresis{0.0};
	};
	Config config;

	// how long going down a stage takes [s]
	static constexpr double downDelay{0.1};

	// what a step of the relays goes by
	struct Inputs
	{
		double motorCurrent{0.0}; // of one motor, its magnitude [A]
		double speed{0.0}; // [km/h]
		int stage{0}; // the stage of shunting, ScndCtrlPos
		int stages{0}; // the last stage, ScndCtrlPosNo
		double upSpeed{0.0}; // the speed of going up from the stage, MPTRelay[stage].Iup [km/h]
		double downSpeed{0.0}; // the speed of going down from the stage, MPTRelay[stage].Idown [km/h]
		double dt{0.0}; // [s]
	};

	// the current relay alone, by the current of one motor [A]: picked up at ShuntCurrentBlock, released at
	// ShuntCurrentRelease. the relays of the speed don't step: the driver's button of the shunting (fieldshuntbutton.h)
	// takes this relay without them
	void UpdateCurrent(double const MotorCurrent)
	{
		if (config.currentBlock <= 0.0)
		{
			return;
		}
		if (MotorCurrent >= config.currentBlock)
		{
			blocked = true;
		}
		else if (MotorCurrent <= config.currentRelease)
		{
			blocked = false;
		}
	}

	// a step of the relays: the stage of shunting they leave
	int Update(Inputs const &In)
	{
		UpdateCurrent(In.motorCurrent);
		auto const target{targetStage(In)};
		if (target == In.stage)
		{
			pending = 0;
			timer = 0.0;
			return In.stage;
		}
		auto const direction{target > In.stage ? 1 : -1};
		if (direction != pending)
		{
			// a change the other way starts its wait anew
			pending = direction;
			timer = 0.0;
		}
		timer += In.dt;
		if (timer < (direction > 0 ? config.delay : downDelay))
		{
			return In.stage;
		}
		pending = 0;
		timer = 0.0;
		return target;
	}
	// the state, for a snapshot
	struct State
	{
		bool blocked{false};
		int pending{0};
		double timer{0.0};
	};
	State Save() const { return {blocked, pending, timer}; }
	void Restore(State const &Saved)
	{
		blocked = Saved.blocked;
		pending = Saved.pending;
		timer = Saved.timer;
	}

	// the relays as with the line contactors open: released, nothing pending
	void Reset()
	{
		blocked = false;
		pending = 0;
		timer = 0.0;
	}

	// the current relay picked up: the field kept full
	bool IsBlocked() const { return blocked; }
	// a stage waiting to go up, the excitation of the generator meanwhile at its minimum
	bool IsExcitationMin() const { return pending > 0; }
	// how long the change pending has waited [s]
	double Timer() const { return timer; }

  private:
	// the stage the relays aim at
	int targetStage(Inputs const &In) const
	{
		if (blocked)
		{
			return 0;
		}
		// the speed contact of the next stage, closed at its threshold, opens again only under it less the hysteresis: the
		// excitation at its minimum while the stage waits must not stop it from coming
		if (auto const upContact{pending > 0 ? In.upSpeed - config.speedHysteresis : In.upSpeed}; In.stage < In.stages && In.speed >= upContact)
		{
			return In.stage + 1;
		}
		// the speed of going down is that at which the contact opens, its hysteresis in it already
		if (In.stage > 0 && In.speed <= In.downSpeed)
		{
			return In.stage - 1;
		}
		return In.stage;
	}

	bool blocked{false};
	int pending{0}; // the direction of the change waiting: 1 up, -1 down, 0 none
	double timer{0.0};
};

} // namespace physics
