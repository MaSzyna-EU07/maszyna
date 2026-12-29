/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "signalling/indication.h"

// how far the speed a signal gave holds for the driver of a train past it (docs/signalling.md): from the indication of a signal
// written as a statement, which the two numbers of its memory cell don't tell
namespace signal_scope {

enum class SpeedEnd {
	unknown, // the signal doesn't tell: the driver goes by what lies ahead in his scan of the route
	switches, // once the train has left the switches the signal protects
	nextSignal // at the next signal, whatever lies in between
};

SpeedEnd EndOf( signalling::Indication const &Told, signalling::Head const &Signal );

// the switches between a signal the train has passed and the next one
class SwitchArea {
public:
	// the train passed a signal, whose switches weren't looked for yet
	void Enter() { m_found = false; }
	// what the scan of the route has of them now. true once the train has left them all. an area where none was found yet has no
	// end: there may be none, or the scan doesn't reach the first one
	bool Left( bool const Switchahead ) {
		m_found = m_found || Switchahead;
		return m_found && false == Switchahead;
	}
	// for a snapshot
	bool Found() const { return m_found; }
	void Restore( bool const Found ) { m_found = Found; }

private:
	bool m_found { false };
};

} // namespace signal_scope
