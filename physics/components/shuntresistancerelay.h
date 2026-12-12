/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the shunt field relays of a diesel-electric with a current and a voltage coil, RelayType=4, as the relays RP1 and RP2
// of the ST44 (E. Domański, Z. Ożóg, "Lokomotywy spalinowe serii ST44", WKiŁ 1984, ch. 7): the coils balance the
// voltage of the generator against its current, so a relay goes by the resistance the generator works into, U/I, which
// grows with the speed. a stage goes up once U/I reaches its pick-up value and down once it falls to its drop-out value,
// each after ShuntDelay. ShuntResistanceOn and ShuntResistanceOff hold the values of the stages, separated by |.
// held by physics::Vehicle as shuntResistanceRelay. the definition in `config`, the state behind queries and operations

#pragma once

#include <algorithm>
#include <array>

namespace physics
{

class ShuntResistanceRelay
{
  public:
	static constexpr int stages{2};

	struct Config
	{
		// the resistance U/I a stage picks up at and drops out at [ohm], the stages from the first; 0, no relays
		std::array<double, stages> pickUp{};
		std::array<double, stages> dropOut{};
		double delay{1.0}; // of a change of the stage [s]
		double leastCurrent{50.0}; // of the generator under which the relays hold what they have [A]
	};
	Config config;

	bool Enabled() const { return config.pickUp[0] > 0.0; }
	// the stages that have relays: from the first, as long as each picks up at a value over 0 and drops out under it
	int Stages() const
	{
		auto count{0};
		while (count < stages && config.pickUp[count] > 0.0 && config.dropOut[count] < config.pickUp[count])
		{
			++count;
		}
		return count;
	}

	struct Inputs
	{
		double voltage{0.0}; // of the generator [V]
		double current{0.0}; // of the generator [A]
		int stage{0}; // of shunting now
		int lastStage{0}; // ScndCtrlPosNo
		double dt{0.0};
	};

	// a step: the stage of shunting the relays leave
	int Update(Inputs const &In)
	{
		auto target{In.stage};
		if (In.current >= config.leastCurrent)
		{
			auto const resistance{In.voltage / In.current};
			auto const top{std::min(In.lastStage, Stages())};
			if (In.stage < top && resistance >= config.pickUp[In.stage])
			{
				target = In.stage + 1;
			}
			else if (In.stage > top || (In.stage > 0 && resistance <= config.dropOut[In.stage - 1]))
			{
				// a stage over those the relays have (set by hand before, say) goes down as well
				target = In.stage - 1;
			}
		}
		if (target == In.stage)
		{
			timer = 0.0;
			return In.stage;
		}
		timer += In.dt;
		if (timer < config.delay)
		{
			return In.stage;
		}
		timer = 0.0;
		return target;
	}

	void Reset() { timer = 0.0; }
	double Timer() const { return timer; }
	void Restore(double const Timer) { timer = Timer; }

  private:
	double timer{0.0};
};

} // namespace physics
