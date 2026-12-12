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
// the generator take the stages out again, the first at once, each next one after a delay.
// held by physics::DieselElectricCircuit as `weakening`. as the parts of the main circuit (maincircuit.h): the definition
// in `config`, the state behind queries and operations

#pragma once

#include <array>
#include <cstddef>

namespace physics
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
	};
	Config config;

	// how long the first stage takes to go out [s]
	static constexpr double firstDropDelay{0.05};

	// what a step goes by
	struct Inputs
	{
		double generatorCurrent{0.0}; // [A]
		std::array<bool, maxStages> stageContacts{}; // the microswitch of each stage closed
		bool blockContact{true}; // the microswitch that allows any stage closed
		bool allowed{false}; // the excitation on, all the groups of motors in
		int stages{0}; // the stages the driver's switch leaves
		double dt{0.0}; // [s]
	};
	// a step: the stage after it
	int Update(Inputs const &In)
	{
		if (false == In.allowed)
		{
			Reset();
			return stage;
		}
		auto const overCurrent{config.dropCurrent > 0.0 && In.generatorCurrent >= config.dropCurrent};
		if (overCurrent && stage > 0)
		{
			timer += In.dt;
			if (timer >= (firstDrop ? firstDropDelay : config.dropDelay))
			{
				--stage;
				timer = 0.0;
				firstDrop = false;
			}
			return stage;
		}
		timer = 0.0;
		firstDrop = true;
		if (stage < In.stages && stage < static_cast<int>(maxStages) && In.stageContacts[static_cast<std::size_t>(stage)] && In.blockContact && false == overCurrent)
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
	}

	int Stage() const { return stage; }

	// the state of the relays, for a snapshot
	struct State
	{
		int stage{0};
		double timer{0.0};
		bool firstDrop{true};
	};
	State Save() const { return {stage, timer, firstDrop}; }
	void Restore(State const &Saved)
	{
		stage = Saved.stage;
		timer = Saved.timer;
		firstDrop = Saved.firstDrop;
	}

  private:
	int stage{0};
	double timer{0.0}; // since the current of the generator went over DropCurrent [s]
	bool firstDrop{true}; // no stage gone out yet since it did
};

} // namespace physics
