/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/project/scenarioIndex.hpp"
#include "editor/project/sceneryText.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>

namespace project
{

namespace
{

using scenery_text::statement;



// the files the files include, by a quick look at their words, each file looked at once for all the scenarios: a scenario whose includes
// don't reach the file of the map doesn't use it, and isn't read as a whole
class include_graph
{
  public:
		// the includes of the root reach the map, or a file named by the parameters of a template, which only reading it all tells
	bool may_reach(scenery_text::source_folder const &Folder, std::string const &Root, std::string const &Map, bool const SkipTerrain)
	{
		std::vector<std::string> pending{Root};
		std::set<std::string, std::less<>> seen;
		while (false == pending.empty())
		{
			auto const name{pending.back()};
			pending.pop_back();
			auto const key{scenery_text::lowered(name)};
			if (false == seen.insert(key).second)
				continue;
			if (scenery_text::is_map_file(Map, name) || name.find("(p") != std::string::npos)
				return true;
			if (SkipTerrain && name != Root && key.find("_ter.scm") != std::string::npos)
				continue;
			for (auto const &include : includes(Folder, key, name))
				pending.push_back(include);
		}
		return false;
	}

  private:
	std::vector<std::string> const &includes(scenery_text::source_folder const &Folder, std::string const &Key, std::string const &Name)
	{
		if (auto const found{m_includes.find(Key)}; found != m_includes.end())
			return found->second;
		auto const text{Folder.text(Name)};
		// a file neither the disk nor the packages of this scenario hold may be in those of another one
		if (false == text.has_value())
			return m_none;
		return m_includes.try_emplace(Key, scenery_text::includes_in(*text)).first->second;
	}

	std::map<std::string, std::vector<std::string>, std::less<>> m_includes;
	std::vector<std::string> const m_none;
};

// the events a track calls by its name and theirs, <track>:<sequence> (TTrack::AssignEvents(), Global.iHiddenEvents)
constexpr std::array<std::string_view, 6> named_sequences{"event0", "eventall0", "event1", "eventall1", "event2", "eventall2"};

// the words which end the parameters of an event (basic_event::is_keyword())
bool event_keyword(std::string_view const Word)
{
	return Word == "endevent" || Word == "randomdelay" || Word == "departuredelay";
}

// the targets of an event, | or , between them, none for none (basic_event::deserialize_targets())
std::vector<std::string> targets_of(std::string_view const Word)
{
	std::vector<std::string> result;
	std::size_t at{0};
	while (at <= Word.size())
	{
		auto end{Word.find_first_of("|,", at)};
		end = (end == std::string_view::npos ? Word.size() : end);
		if (auto const target{Word.substr(at, end - at)}; false == target.empty() && target != "none")
			result.emplace_back(target);
		at = end + 1;
	}
	return result;
}

// the statements which name or define what the index is about
bool kept(std::string_view const Keyword, std::string_view const Type)
{
	if (Keyword == "node")
		return Type == "track" || Type == "memcell" || Type == "eventlauncher" || Type == "dynamic";
	return Keyword == "event" || Keyword == "trainset" || Keyword == "endtrainset" || Keyword == "isolated";
}

class collector
{
  public:
	collector(scenery_text::scenery const &Scenery, std::vector<reference> &Output) : m_scenery{Scenery}, m_output{Output} {}

	void name(reference_kind const Kind, std::string const &Name, reference_use const Use, std::string const &From, statement const &Statement)
	{
		if (Name.empty() || Name == "none")
			return;
		m_output.emplace_back(Kind, Name, Use, From, m_scenery.files[Statement.file].name, Statement.line);
	}

	void event(statement const &Event)
	{
		auto const name{Event.word(0)};
		auto const type{Event.word(1)};
		auto const targets{targets_of(Event.word(3))};
		// the parameters, up to the end of the event
		std::vector<std::string> parameters;
		for (std::size_t i = 4; i < Event.words.size(); ++i)
			parameters.push_back(Event.word(i));
		if (type == "multiple")
			multiple(Event, name, targets, parameters);
		else if (type == "addvalues" || type == "updatevalues" || type == "getvalues" || type == "whois" || type == "logvalues" || type == "copyvalues")
		{
			names(reference_kind::memcell, targets, reference_use::event_target, name, Event);
			if (type == "copyvalues" && false == parameters.empty() && false == event_keyword(parameters.front()))
				this->name(reference_kind::memcell, parameters.front(), reference_use::copy_source, name, Event);
		}
		else if (type == "switch" || type == "trackvel" || type == "trackbuckle")
			names(reference_kind::track, targets, reference_use::event_target, name, Event);
		// the event a track calls by its name
		if (auto const colon{name.rfind(':')}; colon != std::string::npos && colon > 0 && std::ranges::find(named_sequences, std::string_view{name}.substr(colon + 1)) != named_sequences.end())
			this->name(reference_kind::track, name.substr(0, colon), reference_use::named_event, name, Event);
	}

	void track(statement const &Track)
	{
		auto const name{Track.word(2)};
		for (std::size_t i = 4; i + 1 < Track.words.size(); ++i)
		{
			auto const word{Track.word(i)};
			if (std::ranges::find(named_sequences, word) != named_sequences.end())
				this->name(reference_kind::event, Track.word(++i), reference_use::track_event, name, Track);
		}
	}

	void launcher(statement const &Launcher)
	{
		// <range> <range> <name> eventlauncher <x y z> <radius> <key> <delay> <event1> [<event2>] [condition <cell> <text> <value1> <value2>] ... end
		auto const name{Launcher.word(2)};
		this->name(reference_kind::event, Launcher.word(10), reference_use::launcher, name, Launcher);
		std::size_t next{11};
		if (auto const second{Launcher.word(next)}; second != "end" && second != "condition" && second != "traintriggered")
		{
			this->name(reference_kind::event, second, reference_use::launcher, name, Launcher);
			++next;
		}
		if (Launcher.word(next) == "condition")
			this->name(reference_kind::memcell, Launcher.word(next + 1), reference_use::launcher_condition, name, Launcher);
	}

  private:
	// each of the names, used alike
	void names(reference_kind const Kind, std::vector<std::string> const &Names, reference_use const Use, std::string const &From, statement const &Statement)
	{
		for (auto const &each : Names)
			name(Kind, each, Use, From, Statement);
	}

	// a multiple event: the events it calls, then what its condition checks of its targets
	void multiple(statement const &Event, std::string const &Name, std::vector<std::string> const &Targets, std::vector<std::string> const &Parameters)
	{
		auto const called{std::ranges::find_if(Parameters, [](std::string const &Word) { return Word == "condition" || event_keyword(Word); })};
		for (auto const &word : std::ranges::subrange{Parameters.begin(), called})
			if (word != "else" && false == word.starts_with("none_"))
				name(reference_kind::event, word, reference_use::event_child, Name, Event);
		if (called == Parameters.end() || *called != "condition")
			return;
		std::ranges::subrange const condition{called, Parameters.end()};
		auto const tracks{std::ranges::any_of(condition, [](std::string const &Word) { return Word == "trackoccupied" || Word == "trackfree"; })};
		auto const cells{std::ranges::any_of(condition, [](std::string const &Word) { return Word == "memcompare" || Word == "memcompareex"; })};
		for (auto const &target : Targets)
		{
			if (tracks)
				name(reference_kind::track, target, reference_use::condition, Name, Event);
			if (cells)
				name(reference_kind::memcell, target, reference_use::condition, Name, Event);
		}
	}

	scenery_text::scenery const &m_scenery;
	std::vector<reference> &m_output;
};

// the scenarios of the folder and those stored only, by their names, the size of the letters aside
std::vector<std::string> scenarios_of(std::filesystem::path const &Folder, packaged_scenarios const &Packaged)
{
	std::vector<std::string> result;
	std::error_code error;
	std::filesystem::directory_iterator file{Folder, std::filesystem::directory_options::skip_permission_denied, error};
	while (file != std::filesystem::directory_iterator{})
	{
		// the extension looked at before the name is made a string, which throws on Windows outside of the code page
		if (auto name{scenery_text::has_extension(file->path(), u8".scn") && file->is_regular_file(error) ? scenery_text::name_of(file->path()) : std::nullopt}; name.has_value())
			result.push_back(std::move(*name));
		file.increment(error);
	}
	if (Packaged.stored)
		std::ranges::copy(Packaged.stored(Folder), std::back_inserter(result));
	std::ranges::sort(result, [](std::string const &A, std::string const &B) { return scenery_text::lowered(A) < scenery_text::lowered(B); });
	return result;
}

// what the statement of the map, a node of the type, defines
void define(scenario_index &Index, statement const &Statement, std::string_view const Type)
{
	if (Type == "track")
		Index.tracks.insert(Statement.word(2));
	else if (Type == "memcell")
		Index.memcells.insert(Statement.word(2));
	else if (Statement.keyword == "event")
		Index.events.insert(Statement.word(0));
}

// what the statement of the rest of the scenario, a node of the type, names
void name_used(collector &Names, statement const &Statement, std::string_view const Type)
{
	if (Statement.keyword == "event")
		Names.event(Statement);
	else if (Statement.keyword == "isolated")
	{
		for (std::size_t i = 1; i + 1 < Statement.words.size(); ++i)
			Names.name(reference_kind::track, Statement.word(i), reference_use::isolated, Statement.word(0), Statement);
	}
	else if (Type == "track")
		Names.track(Statement);
	else if (Type == "memcell")
		Names.name(reference_kind::track, Statement.word(10), reference_use::memcell_track, Statement.word(2), Statement);
	else if (Type == "eventlauncher")
		Names.launcher(Statement);
}

// what the scenario names, and into the index what the map in it defines
std::vector<reference> references_of(scenery_text::scenery const &Scenery, scenario_index &Index)
{
	std::vector<reference> result;
	collector names{Scenery, result};
	bool trainset{false};
	for (auto const &statement : Scenery.statements)
	{
		auto const &keyword{statement.keyword};
		auto const type{keyword == "node" ? statement.word(3) : std::string{}};
		// the trainsets wherever they are, a scenario which is its own map too
		if (keyword == "trainset")
		{
			trainset = true;
			names.name(reference_kind::track, statement.word(1), reference_use::trainset, statement.word(0), statement);
		}
		else if (keyword == "endtrainset")
			trainset = false;
		else if (type == "dynamic" && false == trainset)
			names.name(reference_kind::track, statement.word(7), reference_use::vehicle, statement.word(2), statement);
		if (statement.map)
			define(Index, statement, type);
		else
			name_used(names, statement, type);
	}
	return result;
}

// what the map defines of the kind
std::set<std::string, std::less<>> const &defined_of(scenario_index const &Index, reference_kind const Kind)
{
	switch (Kind)
	{
	case reference_kind::track: return Index.tracks;
	case reference_kind::event: return Index.events;
	default: return Index.memcells;
	}
}

} // namespace

char const *kind_name(reference_kind const Kind)
{
	switch (Kind)
	{
	case reference_kind::event: return "event";
	case reference_kind::memcell: return "memcell";
	default: return "track";
	}
}

char const *use_name(reference_use const Use)
{
	switch (Use)
	{
		using enum reference_use;
	case trainset: return "trainset";
	case vehicle: return "vehicle";
	case event_target: return "event target";
	case condition: return "condition";
	case copy_source: return "copy source";
	case event_child: return "multiple event";
	case launcher: return "event launcher";
	case launcher_condition: return "event launcher condition";
	case track_event: return "track event";
	case memcell_track: return "memory cell track";
	case isolated: return "isolated";
	default: return "named event";
	}
}

scenario_index index_scenarios(std::filesystem::path const &Folder, std::string const &Map, packaged_scenarios const &Packaged)
{
	scenario_index result;
	result.map = Map;
	auto const scenarios{scenarios_of(Folder, Packaged)};
	std::error_code error;

	include_graph includes;
	for (auto const &scenario : scenarios)
	{
		scenery_text::read_options options;
		options.map = Map;
		options.keep = kept;
		// the terrain of a scenario with its binary terrain file comes from that one, its text files aren't read (cParser)
		auto binary{Folder / scenario};
		binary.replace_extension(".sbt");
		options.skip_terrain = std::filesystem::exists(binary, error);
		auto const source{Packaged.of ? Packaged.of(Folder, scenario) : scenery_text::source_folder{Folder}};
		if (false == includes.may_reach(source, scenario, Map, options.skip_terrain))
			continue;
		auto const scenery{scenery_text::read(source, scenario, options)};
		if (false == scenery.uses_map())
			continue;
		for (auto const &problem : scenery.problems)
			result.problems.push_back(scenario + ": " + problem);

		result.scenarios.emplace_back(scenario, references_of(scenery, result));
	}

	// of what the scenarios name, what the map defines
	for (auto &use : result.scenarios)
	{
		std::erase_if(use.references, [&result](reference const &Reference) { return false == defined_of(result, Reference.kind).contains(Reference.name); });
		std::ranges::sort(use.references);
		auto const repeated{std::ranges::unique(use.references)};
		use.references.erase(repeated.begin(), repeated.end());
	}
	return result;
}

} // namespace project
