/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cmath>
#include <ostream>
#include <string>
#include <vector>

// parts of the text of an event the editor writes to a scenery file (basic_event::export_as_text()), each as the reader of the
// event takes it back. kept apart from Event.cpp for the unit tests
namespace event_text {

// the targets of an event after its delay, one word for all of them: "none" without any
inline void write_targets(std::ostream &Output, std::vector<std::string> const &Names) {
	if (Names.empty())
		Output << "none";
	for (std::size_t index = 0; index < Names.size(); ++index)
		Output << (index > 0 ? "|" : "") << Names[index];
	Output << ' ';
}

// the delays after the parameters of the event, each only if the event has it: Random is 0 without one, Departure isn't a number
inline void write_delays(std::ostream &Output, double const Random, double const Departure) {
	if (Random != 0.0)
		Output << "randomdelay " << Random << ' ';
	if (false == std::isnan(Departure))
		Output << "departuredelay " << Departure << ' ';
}

// the parameters of a switch event: the state, then the rate of the blades and the extra move of the second one, below 0 where the
// event gives none. the move is read after the rate, so the rate goes with it
inline void write_switch(std::ostream &Output, int const State, float const Rate, float const Move) {
	Output << State << ' ';
	if (Rate >= 0.f || Move >= 0.f)
		Output << Rate << ' ';
	if (Move >= 0.f)
		Output << Move << ' ';
}

} // namespace event_text
