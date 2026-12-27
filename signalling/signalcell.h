/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the memory cell and the event names a signal of the text sceneries is spoken to and read by, for the time of the change to
// the indications: the AI, the ETCS track side, the map and the conditions of the events read the cell, and the sceneries and
// the scripts launch the events of the templates (<name>_s10, <name>_sz1). docs/signalling.md, step 2

#pragma once

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "signalling/signallingsystem.h"

namespace signalling {

// what the memory cell of a signal (<name>_sem_mem) holds
struct SignalCell
{
	std::string command;
	double value1{0.0};
	double value2{0.0};

	friend bool operator==(SignalCell const &, SignalCell const &) = default;
};

// what a template writes and lights otherwise than CellOf() and LampsOf() for an aspect
struct AspectOverride
{
	std::optional<SignalCell> cell;
	std::vector<int> lights; // as the lights event writes them; empty: as LampsOf()
};

// by the name of the aspect, the dark signal by an empty one
using AspectOverrides = std::map<std::string, AspectOverride, std::less<>>;

// the values of the two commands the indication doesn't give
struct CellContext
{
	// [km/h] the speed of the shunting the one who set the signal gave, where the signal itself gives none
	int shuntingSpeed{25};
	// [m] from a warning disc to what it warns of
	double distance{500.0};
};

// the cell telling the indication of a signal of the kind; none where the signal has no cell (a repeater, a cancelled signal)
std::optional<SignalCell> CellOf(Indication const &Told, SignalKind Kind, CellContext const &Context);

// the number of the event which has a warning disc or a repeater (os1, sp1) announce the signal, as the templates of the signals
// launch it: 1 the stop, 2 the line speed, 3 100 km/h, 4 a lower speed. a signal which lets no train go on is announced as one at
// stop. a disc or a repeater passes on what it announces itself
int AnnouncingEvent(Indication const &Told, SignalKind Kind);

// what is asked of a signal
struct SignalRequest
{
	Intent intent;
	// the aspect asked for by its name: shown as it is while the next signal isn't known, or with the composing turned off
	std::optional<Aspect> aspect;
	std::optional<int> shuntingSpeed; // [km/h] of intent shunting
	bool dark{false}; // the lamps out (the events _uszk and _ciemny)
	// the lamps lit while the aspect asked for is shown, where a fault lights more of them than the aspect has (the event
	// _sz2); empty: those of the aspect
	std::vector<int> lights;
};

// what the cell has to hold for the event to work, as the condition memcompare of the templates; none: any value
struct CellCondition
{
	std::optional<double> value1;
	std::optional<double> value2;

	bool Holds(std::optional<SignalCell> const &Cell) const;
};

struct SignalAlias
{
	SignalRequest request;
	// the event only lights (true) or puts out the indicator of the track of the other direction (w24, w24off): the rest of
	// what is asked of the signal stays, and the request above is empty
	std::optional<bool> leftTrack;
	CellCondition condition;
};

// what the event of a template asks of the signal: its name without the name of the signal and the underscore, in lower case
// (s10, sz1, m40, uszk). none for an event which isn't one of the signal's aspects, or whose aspect the head can't show
std::optional<SignalAlias> ReadAlias(std::string_view Event, SignallingSystem const &System, Head const &Signal);
// the events ReadAlias() reads for the head
std::vector<std::string_view> AliasesOf(SignallingSystem const &System, Head const &Signal);

} // namespace signalling
