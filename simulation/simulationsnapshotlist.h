/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

// the saved games of the player: the snapshots in their folder (global_settings::snapshot_dir), as the list of the launcher shows them
namespace simulation::snapshot {

// what the files of the scenery tell of a saved game, without loading it. whether it fits the scenery shows only once that is loaded
enum class saved_scenery {
	same, // no file the scenario includes is newer than the saved game
	changed,
	missing // none of them is there
};

struct saved_game {
	std::string file; // with its folder
	std::string scenario; // the file of the scenario, not that of the copy a launcher made of it
	std::string title; // the name the scenario gives itself (//$n), or that of its file, in UTF-8
	std::string vehicle; // the one the player was in, as the scenario writes its name; empty with the free camera
	int hour{0}; // of the clock of the simulation
	int minute{0};
	double driven{0.0}; // [s] since the scenery started
	std::filesystem::file_time_type saved;
	saved_scenery scenery{saved_scenery::same};
};

// the folder the saved games are written to
std::string saved_games_folder();
// what the file has for the list; none if it isn't a snapshot, or its start can't be read
std::optional<saved_game> read_saved_game(std::string const &File);
// the saved games of the folder, the newest first
std::vector<saved_game> saved_games();
// deletes the file of the saved game and nothing else; one which isn't a snapshot in the folder of the saved games is left alone.
// returns: what went wrong, empty if nothing did
std::string delete_saved_game(saved_game const &Game);

// what the game is started again with for the list of the saved games, from what it was started with: the scenery with its vehicle, its
// seed and its snapshots stay behind, the settings files and the headset go along
std::vector<std::string> list_arguments(std::span<std::string const> Arguments);

// the files a scenario includes or takes its terrain from, as it names them, with '/' between the folders. those with a part drawn at
// random or given by a parameter are left out
std::vector<std::string> included_files(std::string_view Scenario);

} // namespace simulation::snapshot
