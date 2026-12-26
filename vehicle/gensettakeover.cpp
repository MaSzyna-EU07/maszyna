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

namespace genset_takeover {

void Driver::Took() {
	taken = true;
	stallStart.reset();
	probeStart.reset();
	probeFailed = false;
}

void Driver::GaveBack() {
	taken = false;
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

} // namespace genset_takeover
