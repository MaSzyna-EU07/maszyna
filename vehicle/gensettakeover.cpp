/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/gensettakeover.h"
#include "physics/vehicle.h"
#include "simulation/simulationsnapshot.h"
#include "vehicle/multipletraction.h"

#include <algorithm>

namespace genset_takeover {

void Driver::Took() {
	Restore(true);
}

void Driver::GaveBack() {
	Restore(false);
}

void Driver::Leave(bool const Selected) {
	Restore(taken && Selected);
	heatingDue = heatingDue || (heatingOff && false == Selected);
	heatingOff = heatingOff && Selected;
}

void Driver::Restore(bool const Taken) {
	taken = Taken;
	stallStart.reset();
	probeStart.reset();
	probeFailed = false;
}

Step Driver::Look(State const &State, double const Now) {
	if (false == State.fitted) {
		return Step::none;
	}
	if (taken && false == State.selected) {
		// somebody else moved the selector back
		GaveBack();
	}
	if (taken) {
		return lookOnGenset(State, Now);
	}
	if (State.selected && State.standing && State.voltage && false == State.runnable) {
		return Step::to_catenary;
	}
	if ((State.selected && State.asked) || false == State.stalled || false == State.runnable) {
		stallStart.reset();
		return Step::none;
	}
	if (false == stallStart.has_value()) {
		stallStart = Now;
	}
	if (Now - *stallStart < takeDelay) {
		return Step::none;
	}
	return State.selected ? Step::start : Step::to_genset;
}

Step Driver::lookOnGenset(State const &State, double const Now) {
	if (false == State.standing) {
		// a new stop, a new try
		probeStart.reset();
		probeFailed = false;
	}
	else if ((State.voltage && false == State.coasting) || false == State.runnable) {
		// out of fuel it waits for the voltage as any other
		return Step::to_catenary;
	}
	if (State.runnable && false == State.asked) {
		// a player has stopped it
		return Step::start;
	}
	if (false == State.standing || false == State.wire || State.coasting) {
		probeStart.reset();
		return Step::none;
	}
	if (false == probeStart.has_value()) {
		probeStart = Now;
	}
	probeFailed = probeFailed || Now - *probeStart >= probeTime;
	return Step::none;
}

State vehicle_state(physics::Vehicle const &Controlled, physics::Vehicle const &Pantographs) {
	State state;
	state.fitted = Controlled.AIHintGensetTakeover();
	state.selected = Controlled.GensetSelected();
	state.runnable = multiple_traction::runs_on_genset(Controlled);
	state.asked = Controlled.Genset.start_type == start_t::automatic ? state.selected : Controlled.Genset.is_enabled;
	state.voltage = Pantographs.pantographCircuit.SupplyVoltage() > Pantographs.EnginePowerSource.CollectorParameters.MinV;
	return state;
}

double heating_on_genset(physics::Vehicle const &Controlled, double const Heating) {
	return Controlled.GensetSelected() ? std::min(Controlled.Genset.auxiliary_load, Heating) : 0.0;
}

bool heating_takes_too_much(physics::Vehicle const &Controlled, double const Heating) {
	return heating_on_genset(Controlled, Heating) > heatingShare * Controlled.Genset.power;
}

void save(simulation::snapshot::record &Entry, Driver const &Driver) {
	if (Driver.HasTaken()) {
		Entry.set("gensettaken", true);
	}
	if (Driver.HeatingOff()) {
		Entry.set("gensetheatingoff", true);
	}
	if (Driver.HeatingDue()) {
		Entry.set("gensetheatingdue", true);
	}
}

void load(simulation::snapshot::record const &Entry, Driver &Driver) {
	auto taken{false};
	auto heatingoff{false};
	auto heatingdue{false};
	Entry.get("gensettaken", taken);
	Entry.get("gensetheatingoff", heatingoff);
	Entry.get("gensetheatingdue", heatingdue);
	Driver.Restore(taken);
	Driver.SetHeatingOff(heatingoff);
	Driver.SetHeatingDue(heatingdue);
}

} // namespace genset_takeover
