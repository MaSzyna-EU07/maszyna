/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// what a whois event writes into its memory cells, told by its parameter: the three lowest bits pick the parts of the
// cell written (text, value 1, value 2, as the other events have them), the three above them what the event asks the
// vehicle about. the parameter divided by 8 gives the question (#167): +0, +8 ... +48
namespace whois {

// the bits of the parameter above the parts of the cell
inline constexpr int alternative{1 << 3}; // +8
inline constexpr int load{1 << 4}; // +16
inline constexpr int name{1 << 5}; // +32
inline constexpr int question_bits{alternative | load | name};

// the questions, numbered as the parameter divided by 8
enum class question {
	train = 0, // +0: train name, the stations left, a stop at the next station
	destination = 1, // +8: destination, direction in the consist, engine power
	vehicle_load = 2, // +16: load type, load amount, max load amount
	vehicle_type = 3, // +24: vehicle type, consist brake level, obstacle distance
	vehicle_name = 4, // +32: vehicle name
	next_station = 5, // +40: next station name, a stop there
	station_after_next = 6, // +48: the station after the next one, a stop there
};

// the question asked by a whois parameter. +56 is free, no question of its own: it asks what +40 asks, as it did before
// +48 was made the whois_name | whois_load combination with the alternative bit clear (#167). a question given +56
// would change what the sceneries using it now get. the bits above +56 are not read
constexpr question question_of(int const Flags) {
	if ((Flags & question_bits) == (name | load))
		return question::station_after_next;
	if ((Flags & name) != 0)
		return (Flags & alternative) != 0 ? question::next_station : question::vehicle_name;
	if ((Flags & load) != 0)
		return (Flags & alternative) != 0 ? question::vehicle_type : question::vehicle_load;
	return (Flags & alternative) != 0 ? question::destination : question::train;
}

} // namespace whois
