/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the signalling system of a country: its aspects, what they mean (the indication of signalling/indication.h) and which one
// a signal shows for what is asked of it. one class for each country; the rest of the simulator speaks to them only through
// this. docs/signalling.md describes the model

#pragma once

#include <chrono>
#include <optional>
#include <span>
#include <string_view>

#include "signalling/indication.h"
#include "signalling/shunting.h"

namespace signalling {

class SignallingSystem
{
  public:
	virtual ~SignallingSystem() = default;

	// the name the scenery and the scripts give the system, pl.ie1
	virtual std::string_view Id() const = 0;
	// the first day the edition of the instruction it follows is in force. the editions of one system share its name
	virtual std::chrono::year_month_day ValidFrom() const = 0;
	// the last day that edition was in force, none while it still is
	virtual std::optional<std::chrono::year_month_day> ValidTo() const { return std::nullopt; }
	// what the aspect means shown by the head
	virtual Indication Interpret(Aspect const &Shown, Head const &Signal) const = 0;
	// the aspect the head shows for the intent, with the indication of the next signal on the route where the head depends
	// on it. none where the head can't show it at all (shunting asked of a signal without the shunting signals): it then
	// stays at what it showed, and the one who asked is told
	virtual std::optional<Aspect> Compose(Intent const &Asked, std::optional<Indication> const &Next, Head const &Signal) const = 0;
	// the aspect a warning disc or a repeater shows for the indication of the signal it repeats
	virtual Aspect Repeat(Indication const &Repeated, Head const &Signal) const = 0;
	// what a dark or doubtful head means
	virtual Indication Dark(Head const &Signal) const = 0;
	// the lamps of the head showing the aspect
	virtual Lamps LampsOf(Aspect const &Shown, Head const &Signal) const = 0;
	// the order the hand signal of the name gives; none for a name the system doesn't know
	virtual std::optional<ShuntOrder> HandSignal(std::string_view Name) const = 0;
	// the hand signal giving the order; none where the system has none for it, and the order goes by radio
	virtual std::optional<std::string_view> HandSignalOf(ShuntOrder Order) const = 0;
};

// the newest edition of the system of the name, none for a name the simulator doesn't know
SignallingSystem const *Find(std::string_view Id);
// the edition of the system of the name in force on the day of the scenery
SignallingSystem const *Find(std::string_view Id, std::chrono::year_month_day Day);
// of the editions given, the one of the name in force on the day: the newest one begun by then, as an edition holds until
// the next one, and the oldest one for a day before them all
SignallingSystem const *EditionOn(std::span<SignallingSystem const *const> Editions, std::string_view Id, std::chrono::year_month_day Day);

} // namespace signalling
