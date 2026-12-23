/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

#include "signalling/signalnetwork.h"
#include "world/worldcache.h"
#include "world/worldsourcerecord.h"

class cParser;

// a signal of a scenery (docs/signalling.md, step 2), as a statement and as a record of the source packages
// (docs/world-format-eu07.md, section 13, "Records"):
//
//   node <max range> <min range> <name> signal <x> <y> <z> <heading> kind <kind> [system <name>] [place <entry|exit>]
//     [lamps <letters>] [stripes <letters>] [arms <count>] [traits <trait>...] [speeds <km/h>...] [speedplate <km/h>] [distance <m>]
//     [refersto <signal>] [tells <signal>]... [model <part> <model instance>]... [aspect <name|dark> [cell <command> <value> <value>] [lights <value>...]]... endsignal
//
// place tells whether a main signal is an entry or an exit one; it's a word of its own, so that a template may take it from a parameter,
// as the same template stands at both. refersto is the signal the template of this one names, only where it names one. tells names a warning disc or a repeater the signal
// passes on what it shows to, by the events of its template. model names an instance the signal lights, and what
// of the signal it shows: its lamps, its light stripes (stripes) or the indicator of the track of the other direction (lefttrack); a
// signal lights no model it doesn't name. the properties may come in any order, each but tells, model and aspect once; the records write them in the order above. the loader and the check of the records read a signal by the same function
namespace world_source_signal {

inline constexpr std::uint32_t signal_tag{world_cache::four_cc('S', 'G', 'N', 'L')};

world_source_record::Type const &SignalType();

// what of a signal a model instance shows
enum class SignalPart {
	lamps,
	stripes,
	leftTrack // Ie-1 W24
};
struct SignalModel {
	SignalPart part{SignalPart::lamps};
	std::string instance;
};

// a signal as its statement gives it
struct PlacedSignal {
	glm::dvec3 position{};
	// [degrees] the way it faces
	double heading{0.0};
	std::string system{"pl.ie1"};
	signalling::SignalDefinition definition;
	// the warning discs and the repeaters it tells what it shows
	std::vector<std::string> tells;
	std::vector<SignalModel> models;
	// the fields it was read from
	world_source_record::Record record;
};

// reads a signal from the parser, which stands past the word signal of its header, up to endsignal. the empty string on success, the
// fault otherwise: the signal isn't made then, and the parser stands past endsignal, or at the end of the text where there is none
std::string ReadSignal(cParser &parser, std::string_view name, PlacedSignal &signal);

// the statement of the signal, at the place and heading it has now
std::string SignalStatement(PlacedSignal const &signal);

} // namespace world_source_signal
