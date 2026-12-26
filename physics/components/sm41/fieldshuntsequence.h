/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the field shunting of the traction motors of a diesel-electric let in by a relay on the current of the generator's
// separate winding and taken out by a thermal relay on the current of the generator (FieldShunting:), as on the SM41
// (S. Bolewski, "Lokomotywy spalinowe serii SM40 i SM41", WKiL 1968, p. 116, 183): the relay Sr picks up when the
// generator, at the top of its voltage, takes about 16 A in its separate winding. it cuts the valve which lets the
// engine's governor past its first step, so the engine slows down and the current of the circuit with it, and starts the
// time relay Rk; that one closes the shunting contactor of the first group of motors (Sk1), whose contacts close that of
// the second (Sk2), and the valve gets its air back. the thermal relay Br opens the contactors again when the current of
// the generator has been too high for too long: 1550 A for 10 s, and 900 A with one group of motors out.
// held by physics::sm41::DieselElectricCircuit as `shunting`. as the parts of the main circuit (maincircuit.h): the definition
// in `config`, the state behind queries and operations

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace physics::sm41
{

class FieldShuntSequence
{
  public:
	static constexpr std::size_t contactors{2};

	struct Config
	{
		double pickupCurrent{0.0}; // PickupCurrent, of the generator's separate winding, at which Sr picks up [A]; 0, no shunting
		double returnShare{0.85}; // ReturnShare, of it, under which Sr drops out
		double delay{1.25}; // Delay, of the time relay before the first contactor [s]
		double nextDelay{0.2}; // NextDelay, of the second contactor after the first [s]
		double tripCurrent{0.0}; // TripCurrent, of the generator, which trips the thermal relay in TripTime [A]; 0, none
		double tripTime{10.0}; // TripTime [s]
		double thermalTime{5.0}; // ThermalTime, of the thermal relay [s]
		double tripCurrentOneGroup{0.0}; // TripCurrentOneGroup, the same with a group of motors out [A]; 0, TripCurrent
		double resetHeat{0.7}; // ResetHeat, of the heat that trips it, under which the thermal relay lets the shunting in again
		// EnginePosition: while Sr holds its valve cut the engine runs as on this position of the controller, the last of
		// the first step of its governor
		int enginePosition{0};
	};
	Config config;

	bool IsDefined() const { return config.pickupCurrent > 0.0; }
	// the current of the generator the thermal relay stands for good [A]
	double StandingCurrent(bool const oneGroup) const
	{
		auto const trip{oneGroup && config.tripCurrentOneGroup > 0.0 ? config.tripCurrentOneGroup : config.tripCurrent};
		return trip * std::sqrt(1.0 - std::exp(-config.tripTime / config.thermalTime));
	}

	// what a step goes by
	struct Inputs
	{
		double fieldCurrent{0.0}; // of the generator's separate winding [A]
		double generatorCurrent{0.0}; // [A]
		bool excited{false}; // the relays of the excitation picked up
		bool oneGroup{false}; // a group of motors out
		bool manual{false}; // the driver's button of the shunting pressed
		double dt{0.0}; // [s]
	};
	// a step
	void Update(Inputs const &in)
	{
		if (false == IsDefined() || in.dt <= 0.0)
		{
			return;
		}
		updateThermalRelay(in);
		auto const anyClosed{closed[0] || closed[1]};
		if (in.excited && false == pickedUp && in.fieldCurrent >= config.pickupCurrent && false == tripped && false == anyClosed)
		{
			pickedUp = true;
		}
		if (pickedUp && (in.fieldCurrent < config.returnShare * config.pickupCurrent || false == in.excited))
		{
			pickedUp = false;
		}
		// the pulse of Sr starts the time relay, which holds itself until the second contactor is in
		if (pickedUp && false == anyClosed)
		{
			running = true;
		}
		updateContactors(in);
	}

	// the shunting contactor of a group of motors closed
	bool IsClosed(std::size_t const group) const { return group < contactors && closed[group]; }
	bool IsAnyClosed() const { return closed[0] || closed[1]; }
	// the valve of the governor's further steps cut: Sr picked up or the sequence on its way
	bool IsValveCut() const { return pickedUp || running; }
	bool IsTripped() const { return tripped; }
	// the heat of the thermal relay, 1 trips it
	double Heat() const { return heat; }

	// the state, for a snapshot
	struct State
	{
		bool pickedUp{false};
		bool running{false};
		std::array<bool, contactors> closed{};
		double timer{0.0};
		double nextTimer{0.0};
		double heat{0.0};
		bool tripped{false};
	};
	State Save() const { return {pickedUp, running, closed, timer, nextTimer, heat, tripped}; }
	void Restore(State const &saved)
	{
		pickedUp = saved.pickedUp;
		running = saved.running;
		closed = saved.closed;
		timer = saved.timer;
		nextTimer = saved.nextTimer;
		heat = saved.heat;
		tripped = saved.tripped;
	}

  private:
	void updateThermalRelay(Inputs const &in)
	{
		auto const standing{StandingCurrent(in.oneGroup)};
		if (standing <= 0.0)
		{
			return;
		}
		auto const load{in.generatorCurrent / standing};
		// no further than the heat the load leads to, however long the step against ThermalTime
		heat += (load * load - heat) * std::min(in.dt / config.thermalTime, 1.0);
		if (heat >= 1.0)
		{
			tripped = true;
		}
		else if (heat < config.resetHeat)
		{
			tripped = false;
		}
	}
	void updateContactors(Inputs const &in)
	{
		if (running && false == closed[0])
		{
			timer += in.dt;
			if (timer >= config.delay)
			{
				closed[0] = true;
				nextTimer = 0.0;
			}
		}
		else
		{
			timer = 0.0;
		}
		if (closed[0] && false == closed[1])
		{
			nextTimer += in.dt;
			closed[1] = nextTimer >= config.nextDelay;
		}
		if (in.manual && in.excited)
		{
			closed.fill(true);
		}
		if (tripped || false == in.excited)
		{
			// the time relay drops out with them: let in again, the shunting waits its whole delay
			closed.fill(false);
			running = false;
			timer = 0.0;
		}
		if (closed[1])
		{
			running = false;
		}
	}

	bool pickedUp{false}; // Sr
	bool running{false}; // the time relay holding itself
	std::array<bool, contactors> closed{}; // Sk1, Sk2
	double timer{0.0}; // of the time relay [s]
	double nextTimer{0.0}; // since the first contactor closed [s]
	double heat{0.0}; // of the thermal relay
	bool tripped{false}; // Br
};

} // namespace physics::sm41
