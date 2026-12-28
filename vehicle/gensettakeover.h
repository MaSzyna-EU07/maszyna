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

namespace physics {
class Vehicle;
}
namespace simulation::snapshot {
class record;
}

// the AI driver of a dual-mode vehicle (GensetPower, eu07/maszyna#536) with GensetTakeover in its .fiz changing between the overhead wire and the genset by
// itself. standing with the pantographs up and no voltage, where the driver of another electric vehicle can only wait
// (vehicle/aipower.h), it turns the traction selector to the genset and starts it; standing under a live wire again, it goes
// back. it goes back only from a genset it has taken itself: one selected by the scenery or a player stays selected, unless it
// can't run and the wire has voltage. one selected but not started it starts, as it would wait for its voltage for good
namespace genset_takeover {

// what the driver knows when it looks
struct State {
	bool fitted{false}; // the vehicle has a genset, and the AI may take it (AI: GensetTakeover)
	bool selected{false}; // its traction selector is on the genset
	bool standing{false}; // the vehicle stands
	bool stalled{false}; // it waits for the voltage with its pantographs up, or they have to stay down here
	bool runnable{false}; // the genset has fuel and no fault, and every engine in multiple goes on without the wire
	bool asked{false}; // it has been asked to start, by its switch or by the selector where it starts on its own
	bool coasting{false}; // on a section run without power, where the wire is of no use
	bool wire{false}; // there's a wire over the pantographs, up or down
	bool voltage{false}; // the raised pantographs collect the voltage the vehicle needs
};

enum class Step {
	none,
	to_genset, // open the line breaker, the selector to the genset, start it
	start, // the selector is on the genset, only start it
	to_catenary // open the line breaker, the selector to the catenary, stop it
};

// how long [s] the vehicle waits for the voltage before its driver takes the genset: the pantographs need a few seconds to
// rise, and the voltage may be back after a moment. an assumption, no manual gives the time
inline constexpr double takeDelay{10.0};
// how long [s] the raised pantographs are given to find the voltage of a wire over the standing vehicle. past it they go down
// again until the next stop. an assumption too
inline constexpr double probeTime{20.0};
// the most of the power of the genset the heating may take. over it the driver switches the heating off, as what is left
// hardly moves a train. an assumption too
inline constexpr double heatingShare{0.5};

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
	// a player has the controls: the waiting starts anew after them, and the genset the driver has taken stays its own as long
	// as the selector stays on it
	void Leave(bool Selected);
	// starts anew, with the genset on by the driver's own doing or not
	void Restore(bool Taken);
	// the driver has switched the heating off, as it left the traction too little of the genset
	bool HeatingOff() const { return heatingOff; }
	void SetHeatingOff(bool const Off) { heatingOff = Off; }
	// a player has taken the vehicle off the genset with the heating off: that of the engine is theirs to switch on, and the
	// driver's again once it's back at the controls
	bool HeatingDue() const { return heatingDue; }
	void SetHeatingDue(bool const Due) { heatingDue = Due; }

private:
	bool probing() const { return probeStart.has_value() && false == probeFailed; }
	Step lookOnGenset(State const &State, double Now);

	bool taken{false};
	bool heatingOff{false};
	bool heatingDue{false};
	std::optional<double> stallStart; // when it began to wait for the voltage
	std::optional<double> probeStart; // when the pantographs were raised to a wire over the standing vehicle
	bool probeFailed{false}; // and found no voltage
};

// what the vehicles say of the state: the one which has the genset and the traction, and the one which has the pantographs,
// another car in some multiple units. the rest depends on the place and the waiting
State vehicle_state(physics::Vehicle const &Controlled, physics::Vehicle const &Pantographs);
// the power the heating of the train takes of the genset [kW], of the Heating [kW] switched on in the train. the genset may feed
// the traction of another motor car beside it, which is none of the heating's
double heating_on_genset(physics::Vehicle const &Controlled, double Heating);
// whether it's more than heatingShare of the power of the genset
bool heating_takes_too_much(physics::Vehicle const &Controlled, double Heating);

// the driver in a snapshot of the simulation; one which has done nothing of its own leaves no trace there
void save(simulation::snapshot::record &Entry, Driver const &Driver);
void load(simulation::snapshot::record const &Entry, Driver &Driver);

} // namespace genset_takeover
