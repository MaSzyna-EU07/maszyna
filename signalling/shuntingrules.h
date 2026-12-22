/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the shunting rules of an infrastructure manager: how fast a shunting movement may go, what may be flung or rolled off a
// hump, how many wagons may go without a brake manned, what lets a movement onto the line, how its cut list reads. one
// class for each; the rest of the simulator speaks to them only through this. docs/signalling.md describes the model

#pragma once

#include <chrono>
#include <optional>
#include <string_view>
#include <vector>

#include "signalling/shunting.h"

namespace signalling {

class ShuntingRules
{
  public:
	virtual ~ShuntingRules() = default;

	// the name the scenery and the scripts give the rules, pl.ir9
	virtual std::string_view Id() const = 0;
	// the first day the edition of the instruction it follows is in force. the editions of one rules share their name
	virtual std::chrono::year_month_day ValidFrom() const = 0;
	// the last day that edition was in force, none while it still is
	virtual std::optional<std::chrono::year_month_day> ValidTo() const { return std::nullopt; }
	// [km/h] the highest speed of the movement
	virtual double Speed(Movement const &Moving) const = 0;
	// [km/h] the highest speed a cut rolling on its own may come up to standing vehicles at; at a hump braking the cuts to
	// their place by itself, where the rules allow it more
	virtual double CutArrival(bool TargetBraking) const = 0;
	// may the cut of these vehicles go off on its own to the target
	virtual ReleaseVerdict MayRelease(std::vector<CutVehicle> const &Vehicles, ReleaseWay Way, ReleaseTarget const &Target) const = 0;
	// the most wagons a cut may count without a brake manned; a hump with track brakes sets its own
	virtual int UnbrakedCut(ReleaseWay Way) const = 0;
	// the hand brakes (or pairs of wagons with the automatic brake working) a shunting train of the wagons needs on the
	// gradient [‰]
	virtual int BrakesNeeded(int Wagons, double Gradient) const = 0;
	// what a movement onto the track of the line needs
	virtual LineAccess OntoLine(LineTrack Track) const = 0;
	// a line of the cut list in the notation of the rules: the wagons with their marks, the gross mass [t] and the sorting
	// track, "//X 144 78"; none where it doesn't read, and for the line ending the list
	virtual std::optional<Cut> ReadCut(std::string_view Line) const = 0;
};

// the newest edition of the rules of the name, none for a name the simulator doesn't know
ShuntingRules const *FindShuntingRules(std::string_view Id);
// the edition of the rules of the name in force on the day of the scenery
ShuntingRules const *FindShuntingRules(std::string_view Id, std::chrono::year_month_day Day);

} // namespace signalling
