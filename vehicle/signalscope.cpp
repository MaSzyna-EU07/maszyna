/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/signalscope.h"

namespace signal_scope {

SpeedEnd EndOf( signalling::Indication const &Told, signalling::Head const &Signal ) {

	using enum signalling::Authority;
	if( Told.train != proceed && Told.train != onSight ) { return SpeedEnd::unknown; }
	// the line speed ends nowhere
	if( false == Told.speed.has_value() || Told.speed->IsLine() ) { return SpeedEnd::unknown; }
	// the substitute signal holds differently at an entry and at an exit signal (Ie-1 par. 4 ust. 13 pkt 18), and the head needn't tell
	// which one it is: a statement without its place doesn't
	if( Told.train == onSight && Signal.kind == signalling::SignalKind::main
	 && false == ( Signal.entry || Signal.exit || Signal.exitToAutomaticBlock ) ) {
		return SpeedEnd::unknown;
	}
	return Told.scope == signalling::Scope::untilSwitchesCleared ? SpeedEnd::switches : SpeedEnd::nextSignal;
}

} // namespace signal_scope
