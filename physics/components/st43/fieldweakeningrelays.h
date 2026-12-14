/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the stages of the motors' field shunting of a diesel-electric let in by the field regulator and taken out by the current
// of the generator (FieldWeakening:), as on the ST43 (J. Gronowicz, H. Obremski, "Lokomotywy spalinowe serii ST43",
// ch. 9.6, 9.7, fig. 2-36, 9-6): the regulator's rheostat near its most excitation means the generator can't hold the
// power of the position any more, so the microswitch of the next stage, on a cam of the rheostat's shaft, closes its
// contactor; another microswitch keeps the stages out while the rheostat is far from there. the relays on the current of
// the generator take the stages out again, the first at once, each next one after a delay, and hold them out until the
// current has fallen under their return current: without that a stage taken out comes in again at once, the current with
// it goes over the relays again, and the contactor chatters.
// held by physics::st43::DieselElectricCircuit as `weakening`. as the parts of the main circuit (maincircuit.h): the definition
// in `config`, the state behind queries and operations

#pragma once

#include <array>
#include <cstddef>

namespace physics::st43
{

class FieldWeakeningRelays
{
  public:
	static constexpr std::size_t maxStages{4};

	struct Config
	{
		// StagePlates: the contact of the rheostat at which the microswitch of each stage closes
		std::array<int, maxStages> stagePlates{};
		int blockPlate{0}; // BlockPlate, the contact up to which the microswitch that allows any stage is closed; 0, none
		double dropCurrent{0.0}; // DropCurrent, of the generator, which takes a stage out [A]; 0, none does
		double dropDelay{2.0}; // DropDelay, before each next stage goes out [s]
		// ReturnCurrent, of the generator, under which the relays let a stage taken out come in again [A]; 0, the share
		// returnShare of DropCurrent
		double returnCurrent{0.0};
	};
	Config config;

	// how long the first stage takes to go out [s]
	static constexpr double firstDropDelay{0.05};
	// the return current of the relays without ReturnCurrent, of DropCurrent: that of a usual current relay
	static constexpr double returnShare{0.85};

	// the current under which a stage taken out may come in again [A]
	double ReturnCurrent() const { return config.returnCurrent > 0.0 ? config.returnCurrent : returnShare * config.dropCurrent; }

	// what a step goes by
	struct Inputs
	{
		double generatorCurrent{0.0}; // [A]
		std::array<bool, maxStages> stageContacts{}; // the microswitch of each stage closed
		bool blockContact{true}; // the microswitch that allows any stage closed
		bool allowed{false}; // the excitation on, all the groups of motors in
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
		auto const overCurrent{config.dropCurrent > 0.0 && in.generatorCurrent >= config.dropCurrent};
		if (overCurrent && stage > 0)
		{
			timer += in.dt;
			if (timer >= (firstDrop ? firstDropDelay : config.dropDelay))
			{
				--stage;
				timer = 0.0;
				firstDrop = false;
				held = true;
			}
			return stage;
		}
		timer = 0.0;
		firstDrop = true;
		if (held && in.generatorCurrent < ReturnCurrent())
		{
			held = false;
		}
		if (false == held && stage < in.stages && stage < static_cast<int>(maxStages) && in.stageContacts[static_cast<std::size_t>(stage)] && in.blockContact && false == overCurrent)
		{
			++stage;
		}
		return stage;
	}
	void Reset()
	{
		stage = 0;
		timer = 0.0;
		firstDrop = true;
		held = false;
	}

	int Stage() const { return stage; }
	// a stage taken out by the current, held out until the current falls under ReturnCurrent()
	bool IsHeld() const { return held; }

	// the state of the relays, for a snapshot
	struct State
	{
		int stage{0};
		double timer{0.0};
		bool firstDrop{true};
		bool held{false};
	};
	State Save() const { return {stage, timer, firstDrop, held}; }
	void Restore(State const &saved)
	{
		stage = saved.stage;
		timer = saved.timer;
		firstDrop = saved.firstDrop;
		held = saved.held;
	}

  private:
	int stage{0};
	double timer{0.0}; // since the current of the generator went over DropCurrent [s]
	bool firstDrop{true}; // no stage gone out yet since it did
	bool held{false}; // a stage taken out by the current, the current not under ReturnCurrent() since
};

} // namespace physics::st43
