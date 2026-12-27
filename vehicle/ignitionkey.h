/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the ignition key of the cab of a diesel (ignitionkey:). in a cab with a starter button it turns by itself, to show the engine at
// work. in one with neither a starter button nor a switch of the line breaker the player turns it, and holds the starter down by it
namespace ignition_key {

struct position {
	bool turned{false};
	bool by_itself{false}; // turned after the engine, not by the player
};

// where the key goes: one the player holds stays, any other follows the engine, back as well when the engine stops
constexpr position follow(position const Now, bool const Engineatwork) {
	if (Now.turned && false == Now.by_itself) {
		return Now;
	}
	return {Engineatwork, Engineatwork};
}

// whether the starter is held down by the key. one turned by itself doesn't count: with the engine stopped by anything but the
// stop button (the AI, no fuel) it would start the engine again
constexpr bool holds_starter(position const Now) {
	return Now.turned && false == Now.by_itself;
}

} // namespace ignition_key
