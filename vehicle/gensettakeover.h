/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <optional>

// the AI driver of a dual-mode vehicle (GensetPower, eu07/maszyna#536) changing between the overhead wire and the genset by
// itself. standing with the pantographs up and no voltage, where the driver of another electric vehicle can only wait
// (vehicle/aipower.h), it turns the traction selector to the genset and starts it; standing under a live wire again, it goes
// back. it goes back only from a genset it has taken itself: one selected by the scenery or a player stays selected
namespace genset_takeover {

// what the driver knows when it looks
struct State {
	bool fitted{false}; // the vehicle has a genset
	bool selected{false}; // its traction selector is on the genset
	bool standing{false}; // the vehicle stands
	bool stalled{false}; // it waits for the voltage with its pantographs up (ai_power::stall::no_wire or no_voltage)
	bool runnable{false}; // the genset has fuel and no fault
	bool wire{false}; // there's a wire over the pantographs, up or down
	bool voltage{false}; // the raised pantographs collect the voltage the vehicle needs
};

enum class Step {
	none,
	to_genset, // open the line breaker, the selector to the genset, start it
	to_catenary // open the line breaker, the selector to the catenary, stop it
};

// how long [s] the vehicle waits for the voltage before its driver takes the genset: the pantographs need a few seconds to
// rise, and the voltage may be back after a moment. an assumption, no manual gives the time
inline constexpr double takeDelay{10.0};
// how long [s] the raised pantographs are given to find the voltage of a wire over the standing vehicle. past it they go down
// again until the next stop. an assumption too
inline constexpr double probeTime{20.0};

class Driver {
public:
	// one look at the vehicle at the time Now [s]: what to do now
	Step Look(State const &State, double Now);
	// the genset is on by the driver's own doing
	bool HasTaken() const { return taken; }
	// the pantographs are to be down: running on the genset, and standing with no wire to try. a raised one with no wire to
	// hold it down goes up to its stop, and breaks at the first wire it comes to from under it
	bool KeepsPantographsDown() const { return taken && false == probing(); }
	// the vehicle did what Look() asked for
	void Took();
	void GaveBack();
	// as a snapshot of the simulation has it
	void Restore(bool const Taken) { taken = Taken; }

private:
	bool probing() const { return probeStart.has_value() && false == probeFailed; }
	Step lookOnGenset(State const &State, double Now);

	bool taken{false};
	std::optional<double> stallStart; // when it began to wait for the voltage
	std::optional<double> probeStart; // when the pantographs were raised to a wire over the standing vehicle
	bool probeFailed{false}; // and found no voltage
};

} // namespace genset_takeover
