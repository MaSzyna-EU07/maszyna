/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the signals of a scenery as objects of its logic: what each is, what is asked of it, and the aspect it shows, worked out
// of the signal next on the route. a change of one goes on to the signals in its rear, the warning discs and the repeaters.
// docs/signalling.md, step 2

#pragma once

#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "signalling/signalcell.h"

namespace signalling {

// what a signal is: the part of it which doesn't change as the simulation runs
struct SignalDefinition
{
	std::string name;
	Head head;
	std::string belongsTo; // of a warning disc or a repeater: the signal it tells of
	double distance{500.0}; // [m] from a warning disc to what it warns of
	AspectOverrides overrides;
};

// the state of a signal
struct SignalState
{
	SignalRequest asked;
	std::string next; // the signal next on the route set, empty where it isn't known
	bool occupied{false}; // vehicles in the block the signal protects: it shows the stop whatever is asked
	std::optional<double> substituteUntil; // [s] of the simulation, when the substitute signal goes out on its own
	Aspect shown; // no name: dark
};

class SignalNetwork
{
  public:
	// of the edition of the signalling system in force on the day of the scenery. without Compose a signal asked for an aspect
	// by its name shows it whatever the next signal shows
	SignalNetwork(SignallingSystem const &System, bool Compose);

	// adds a signal, at stop; false where there is one of the name already
	bool Add(SignalDefinition Definition);
	// asks the signal at Now [s]; false where there is no such signal or its head can't show it, and it stays at what it showed
	bool Ask(std::string_view Name, SignalRequest const &Request, double Now);
	// the same by the event of a template (s10, sz1); true as well where its condition doesn't hold and nothing changes
	bool AskByAlias(std::string_view Name, std::string_view Event, double Now);
	// the signal next on the route set from the signal; empty: not known
	void SetNext(std::string_view Name, std::string_view Next);
	void SetOccupied(std::string_view Name, bool Occupied);
	// puts out the substitute signals whose time has passed
	void Update(double Now);

	SignalState const *Find(std::string_view Name) const;
	std::optional<Indication> IndicationOf(std::string_view Name) const;
	std::optional<SignalCell> Cell(std::string_view Name) const;
	// the values of the lamps and then the stripes, as the lights event writes them: 0 off, 1 on, 2 blinking
	std::vector<int> Lights(std::string_view Name) const;
	// the names of the signals changed since the last call, for their models and cells
	std::vector<std::string> TakeChanged();

  private:
	struct Signal
	{
		SignalDefinition definition;
		SignalState state;
		bool changed{true};
	};

	Signal *find(std::string_view Name);
	Signal const *find(std::string_view Name) const;
	std::optional<Aspect> aspectFor(Signal const &Of, SignalRequest const &Request) const;
	AspectOverride const *overrideOf(Signal const &Of) const;
	void link(std::string const &Name, std::string_view Next);
	void refresh(std::string_view Name);

	SignallingSystem const &m_system;
	bool m_compose;
	std::map<std::string, Signal, std::less<>> m_signals;
	std::multimap<std::string, std::string, std::less<>> m_rear; // the signals which tell of a signal, by its name
	std::vector<std::string> m_changed;
};

} // namespace signalling
