/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationsnapshotlist.h"

#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotscenario.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/scenarioindex.h"
#include "world/worldsource.h"

#include <algorithm>
#include <array>
#include <format>
#include <sstream>
#include <system_error>

namespace simulation::snapshot {

namespace {

constexpr std::string_view extension{".snapshot"};

std::string on_disk(std::string const &Path)
{
	return FileOnDisk(Path);
}

// the scenario without the '$' of the copy a launcher makes of it
std::string original(std::string_view const File)
{
	std::string name{File};
	replace_slashes(name);
	if (auto const at{name.find_last_of('/') + 1}; at < name.size() && name[at] == '$')
		name.erase(at, 1);
	return name;
}

// the name the scenario gives itself in the line //$n, empty without one
std::string scenario_title(std::string_view const Text)
{
	std::istringstream lines{std::string{Text}};
	for (std::string line; std::getline(lines, line);)
	{
		if (false == line.starts_with("//$n"))
			continue;
		line.erase(0, 4);
		auto const first{line.find_first_not_of(" \t\r")};
		auto const last{line.find_last_not_of(" \t\r")};
		return first == std::string::npos ? std::string{} : data_text_to_utf8(line.substr(first, last - first + 1));
	}
	return {};
}

// the name as the text writes it, where it's a word of it: the simulation keeps the names in lower case
std::string as_written(std::string const &Name, std::string_view const Text)
{
	if (Name.empty())
		return {};
	constexpr std::string_view breaks{" \t\r\n;"};
	auto const lower{ToLower(std::string{Text})};
	auto const name{ToLower(Name)};
	for (auto at{lower.find(name)}; at != std::string::npos; at = lower.find(name, at + 1))
	{
		auto const end{at + name.size()};
		if ((at == 0 || breaks.find(lower[at - 1]) != std::string_view::npos) && (end == lower.size() || breaks.find(lower[end]) != std::string_view::npos))
			return std::string{Text.substr(at, name.size())};
	}
	return {};
}

// the name as the first of the trainsets with it writes it
std::string as_written(std::string const &Name, std::map<int, std::string> const &Trainsets)
{
	for (auto const &[line, trainset] : Trainsets)
	{
		if (auto found{as_written(Name, trainset)}; false == found.empty())
			return found;
	}
	return {};
}

// when the file of the scenery was written, or the one it's stored in (world_source::StoredFileName()); none if neither is there
std::optional<std::filesystem::file_time_type> written(std::string const &Name)
{
	if (false == data_path_safe(Global.asCurrentSceneryPath, Name))
		return std::nullopt;
	auto const file{Global.asCurrentSceneryPath + Name};
	for (auto const &path : std::array{file, world_source::StoredFileName(Global.asCurrentSceneryPath, file)})
	{
		if (path.empty())
			continue;
		std::error_code error;
		if (auto const time{std::filesystem::last_write_time(on_disk(path), error)}; false == static_cast<bool>(error))
			return time;
	}
	return std::nullopt;
}

saved_scenery scenery_of(saved_game const &Game, std::string_view const Text)
{
	auto missing{0};
	auto found{0};
	for (auto const &file : included_files(Text))
	{
		auto const time{written(file)};
		if (false == time.has_value())
		{
			++missing;
			continue;
		}
		++found;
		if (*time > Game.saved)
			return saved_scenery::changed;
	}
	if (found != 0 || missing == 0)
		return saved_scenery::same;
	// the maps may be in their packages only, which the index of the scenario stands beside
	std::error_code error;
	return std::filesystem::exists(on_disk(scenario_index::FileName(Global.asCurrentSceneryPath, Game.scenario)), error) ? saved_scenery::same : saved_scenery::missing;
}

} // namespace

std::string saved_games_folder()
{
	return Global.snapshot_dir.empty() ? std::string{"snapshots"} : Global.snapshot_dir;
}

std::vector<std::string> list_arguments(std::span<std::string const> const Arguments)
{
	std::vector<std::string> kept;
	auto named{false}; // the argument before was -ini: this one is the name of its file, whatever it looks like
	for (auto const &argument : Arguments)
	{
		if (named)
		{
			kept.emplace_back("-ini");
			kept.emplace_back(argument);
			named = false;
		}
		else if (argument == "-vr")
			kept.emplace_back(argument);
		else
			named = argument == "-ini";
	}
	kept.emplace_back("--saved-games");
	return kept;
}

std::vector<std::string> included_files(std::string_view const Scenario)
{
	std::vector<std::string> files;
	std::istringstream lines{std::string{Scenario}};
	for (std::string line; std::getline(lines, line);)
	{
		if (auto const comment{line.find("//")}; comment != std::string::npos)
			line.erase(comment);
		std::istringstream words{line};
		for (std::string word; words >> word;)
		{
			word = ToLower(word);
			if ((word != "include" && word != "terrain") || false == static_cast<bool>(words >> word))
				continue;
			if (word.find_first_of("[]()\"") != std::string::npos)
				continue;
			// as the parser of the scenery has them
			word = ToLower(word);
			replace_slashes(word);
			files.emplace_back(std::move(word));
		}
	}
	return files;
}

std::optional<saved_game> read_saved_game(std::string const &File)
{
	std::error_code error;
	saved_game game;
	game.file = File;
	game.saved = std::filesystem::last_write_time(File, error);
	if (error)
		return std::nullopt;
	constexpr std::array<std::string_view, 3> types{"snapshot", "time", "player"};
	auto const document{load_until(File, types)};
	auto const *header{document.header()};
	if (header == nullptr || false == document.problems.empty())
		return std::nullopt;
	header->get("timer", game.driven, 0.0, 1e9);
	if (auto const *time{document.find("time", "now")}; time != nullptr)
	{
		time->get("hour", game.hour, 0, 23);
		time->get("minute", game.minute, 0, 59);
	}
	auto const scenario{read_scenario(document)};
	// what the list can't read of a file is told when the file is loaded
	take_refusals();
	game.scenario = original(scenario.has_value() ? scenario->file : header->text("scenery"));
	auto text{scenario.has_value() ? scenario->text : std::string{}};
	// a snapshot written before it kept the scenario needs its file
	auto const there{scenario.has_value() ||
	                 (data_path_safe(game.scenario) && world_source::ScenarioText(Global.asCurrentSceneryPath, game.scenario, on_disk, text))};
	game.scenery = there ? scenery_of(game, text) : saved_scenery::missing;
	if (auto const players{document.of("player")}; false == players.empty())
	{
		auto const &name{players.front()->name};
		auto vehicle{as_written(name, text)};
		if (vehicle.empty() && scenario.has_value())
			vehicle = as_written(name, scenario->trainsets);
		game.vehicle = data_text_to_utf8(vehicle.empty() ? name : vehicle);
	}
	game.title = scenario_title(text);
	if (game.title.empty())
		game.title = data_text_to_utf8(game.scenario.substr(0, game.scenario.rfind('.')));
	return game;
}

namespace
{

// the game saved in the file of the entry; none when it's another file, or can't be read
std::optional<saved_game> game_of(std::filesystem::directory_entry const &Entry)
{
	std::string file;
	try
	{
		file = Entry.path().generic_string();
	}
	catch (std::system_error const &)
	{
		// a name the code page of the system can't hold isn't one the game wrote
		return std::nullopt;
	}
	if (std::error_code error; false == file.ends_with(extension) || false == Entry.is_regular_file(error))
		return std::nullopt;
	try
	{
		return read_saved_game(file);
	}
	catch (std::system_error const &)
	{
		// a damaged file can name a scenery the system has no name for; the others are listed
		ErrorLog(std::format("saved games: \"{}\" can't be read", file));
		return std::nullopt;
	}
}

} // namespace

std::vector<saved_game> saved_games()
{
	std::vector<saved_game> games;
	std::error_code error;
	std::filesystem::directory_iterator entry{saved_games_folder(), std::filesystem::directory_options::skip_permission_denied, error};
	while (entry != std::filesystem::directory_iterator{})
	{
		if (auto game{game_of(*entry)}; game.has_value())
			games.emplace_back(std::move(*game));
		entry.increment(error);
	}
	std::ranges::stable_sort(games, std::ranges::greater{}, &saved_game::saved);
	return games;
}

std::string delete_saved_game(saved_game const &Game)
{
	std::filesystem::path const path{Game.file};
	std::error_code error;
	if (false == Game.file.ends_with(extension) || std::filesystem::is_directory(path, error) || false == std::filesystem::equivalent(path.parent_path(), saved_games_folder(), error) || error)
		return std::format("\"{}\" isn't a file of the saved games", Game.file);
	std::filesystem::remove(path, error);
	if (error)
		return std::format("\"{}\" can't be deleted: {}", Game.file, error.message());
	return {};
}

} // namespace simulation::snapshot
