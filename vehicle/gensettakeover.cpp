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

namespace genset_takeover {

void Driver::Took() {
	Restore(true);
}

void Driver::GaveBack() {
	Restore(false);
}

void Driver::Leave(bool const Selected) {
	Restore(taken && Selected);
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
	if (State.selected || false == State.stalled || false == State.runnable) {
		stallStart.reset();
		return Step::none;
	}
	if (false == stallStart.has_value()) {
		stallStart = Now;
	}
	return Now - *stallStart >= takeDelay ? Step::to_genset : Step::none;
}

Step Driver::lookOnGenset(State const &State, double const Now) {
	if (false == State.standing) {
		// a new stop, a new try
		probeStart.reset();
		probeFailed = false;
		return Step::none;
	}
	if (State.voltage || false == State.runnable) {
		// out of fuel it waits for the voltage as any other
		return Step::to_catenary;
	}
	if (false == State.wire) {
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
	state.runnable = Controlled.Genset.has_fuel() && Controlled.Genset.fault == physics::genset_device::fault_t::none;
	state.voltage = Pantographs.pantographCircuit.SupplyVoltage() > Pantographs.EnginePowerSource.CollectorParameters.MinV;
	return state;
}

bool heating_takes_too_much(physics::Vehicle const &Controlled) {
	return Controlled.GensetSelected() && Controlled.Genset.auxiliary_load > heatingShare * Controlled.Genset.power;
}

void save(simulation::snapshot::record &Entry, Driver const &Driver) {
	if (Driver.HasTaken()) {
		Entry.set("gensettaken", true);
	}
	if (Driver.HeatingOff()) {
		Entry.set("gensetheatingoff", true);
	}
}

void load(simulation::snapshot::record const &Entry, Driver &Driver) {
	auto taken{false};
	auto heatingoff{false};
	Entry.get("gensettaken", taken);
	Entry.get("gensetheatingoff", heatingoff);
	Driver.Restore(taken);
	Driver.SetHeatingOff(heatingoff);
}

} // namespace genset_takeover
