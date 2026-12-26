/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "simulation/simulationsnapshot.h"

#include <string>
#include <string_view>

struct global_settings;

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

// whether the game saves itself in this run at all: a player's, and not a test, an edit session, the building of the caches or a run
// which takes snapshots of its own (--snapshot-at). those would write over the saves of the player, and be slower for it
bool saves_itself(global_settings const &Settings, command_line const &Requests);

// what is to be saved now: one the player asked for goes first, also ahead of one the game makes by itself at the same time, which is left
// out then; nothing is while another one is being written
enum class save_kind { none, by_player, by_itself };
save_kind next_save(bool Writing, bool Asked, bool Due);

// the file the next one goes to: the first of autosave_1.snapshot to autosave_3.snapshot in the folder which isn't there, or else the
// one written the longest ago. the three are shared by all sceneries, and no other file is ever written over. games run from the same
// folder at once share them too: the file is claimed (claim_file()), and one another game writes at the moment is passed over. returns:
// empty if other games write all of them
std::string autosave_file(std::string const &Folder);
// whether the file, with or without its folder, is one of the three
bool is_autosave(std::string_view File);

} // namespace simulation::snapshot
