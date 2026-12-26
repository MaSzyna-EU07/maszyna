/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>
#include <string_view>

// the games saved by themselves (autosave of eu07.ini): when, and to which of their files. what they hold is that of any other
// (simulationsnapshotworld.h)
namespace simulation::snapshot {

// counts the time played till the next save
class autosave_clock {

public:
	// the time of a drawn frame [s], of the clock of the player; none passes in the pause. returns: whether the game is to be saved now,
	// each Minutes of the time played, never with 0. while the game isn't one to save (Allowed) the save waits, and comes once it is
	bool pass(double Seconds, int Minutes, bool Allowed);
	// the time played since the start [s]
	double played() const { return m_played; }

private:
	double m_waited{0.0}; // since the last save
	double m_played{0.0};
};

// a game left sooner than this after it started isn't saved on the way out [s]: a few starts in a row would push out the saves of a
// longer one
inline constexpr double shortest_game{60.0};

// the file the next one goes to: the first of autosave_1.snapshot to autosave_3.snapshot in the folder which isn't there, or else the
// one written the longest ago. the three are shared by all sceneries, and no other file is ever written over
std::string autosave_file(std::string const &Folder);
// whether the file, with or without its folder, is one of the three
bool is_autosave(std::string_view File);

} // namespace simulation::snapshot
