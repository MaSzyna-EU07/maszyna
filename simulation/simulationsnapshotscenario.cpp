/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationsnapshotscenario.h"

#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/worldsource.h"

#include <algorithm>
#include <format>

namespace simulation::snapshot {

namespace {

// put before each line, so that none of them is empty or taken for a word of the file of the snapshot
constexpr char line_mark{'|'};

void set_lines(record &Entry, std::string_view Text)
{
	while (true)
	{
		auto const end{Text.find('\n')};
		// not by set(), which looks for the key among those there are
		Entry.fields.emplace_back("line", line_mark + std::string{Text.substr(0, end)});
		if (end == std::string_view::npos)
			return;
		Text.remove_prefix(end + 1);
	}
}

std::string read_lines(record const &Entry)
{
	std::string text;
	auto first{true};
	for (auto const &[key, value] : Entry.fields)
	{
		if (key != "line")
			continue;
		if (false == first)
			text += '\n';
		first = false;
		text += value.starts_with(line_mark) ? std::string_view{value}.substr(1) : std::string_view{value};
	}
	return text;
}

std::size_t leaf(std::string_view const File)
{
	auto const separator{File.find_last_of("/\\")};
	return separator == std::string_view::npos ? 0 : separator + 1;
}

// the text of the scenario as it is now, empty if there's none
std::string text_of(std::string const &File)
{
	std::string bytes;
	if (false == world_source::ScenarioText(Global.asCurrentSceneryPath, File, [](std::string const &Path) { return FileOnDisk(Path); }, bytes))
		return {};
	return world_source::LfLineEnds(bytes);
}

scenario_state &loaded()
{
	static scenario_state instance;
	return instance;
}

} // namespace

void set_scenario(document &Document, scenario_state const &State)
{
	set_lines(Document.add("scenario", State.file), State.text);
	for (auto const &[line, text] : State.trainsets)
		set_lines(Document.add("trainset", std::to_string(line)), text);
}

std::optional<scenario_state> read_scenario(document const &Document)
{
	auto const entries{Document.of("scenario")};
	if (entries.empty())
		return std::nullopt;
	auto const &entry{*entries.front()};
	// the file may be written (put_back_scenario()), and a snapshot may come from anyone
	if (false == ToLower(entry.name).ends_with(".scn") || false == data_path_safe(entry.name))
	{
		refuse("scenario: its file isn't a scenario in the folder of the sceneries");
		return std::nullopt;
	}
	scenario_state state{entry.name, read_lines(entry), {}};
	if (state.text.empty())
	{
		// put back, it would leave the copy of the scenario with nothing in it
		refuse("scenario: it has no text");
		return std::nullopt;
	}
	for (auto const *trainset : Document.of("trainset"))
	{
		if (auto const line{whole_number(text_number(trainset->name).value_or(0.0), 1, 100000000)}; line.has_value())
			state.trainsets.try_emplace(*line, read_lines(*trainset));
		else
			refuse("trainset: an entry isn't named by a line of the scenario");
	}
	return state;
}

std::string scenario_copy(std::string_view const File)
{
	std::string copy{File};
	if (auto const name{leaf(File)}; name >= copy.size() || copy[name] != '$')
		copy.insert(name, 1, '$');
	return copy;
}

bool same_scenario(std::string_view const Left, std::string_view const Right)
{
	auto const name = [](std::string_view const File) {
		auto text{ToLower(scenario_copy(File))};
		replace_slashes(text);
		return text;
	};
	return name(Left) == name(Right);
}

void scenario_loading()
{
	loaded() = {Global.SceneryFile, text_of(Global.SceneryFile), {Global.trainset_overrides.begin(), Global.trainset_overrides.end()}};
}

scenario_state const &loaded_scenario()
{
	return loaded();
}

std::string put_back_scenario(scenario_state const &State)
{
	auto file{State.file};
	if (text_of(file) != State.text)
	{
		// never over a scenario of the data: the copy is what the launchers write at each start
		file = scenario_copy(file);
		if (text_of(file) != State.text)
		{
			if (auto error{write_file(FileOnDiskToWrite(Global.asCurrentSceneryPath + file), [&State](std::ostream &Output) { Output << State.text; })}; false == error.empty())
				return error;
			WriteLog(std::format(R"(snapshot: the scenario "{}" isn't what it was, it's written as "{}" the way the snapshot has it)", State.file, file));
		}
	}
	Global.SceneryFile = file;
	Global.trainset_overrides.clear();
	Global.trainset_overrides.insert(State.trainsets.begin(), State.trainsets.end());
	return {};
}

} // namespace simulation::snapshot
