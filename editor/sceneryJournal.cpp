/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/sceneryJournal.hpp"

#include "utilities/translation.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <cctype>
#include <ctime>
#include <format>
#include <fstream>
#include <iterator>
#include <map>
#include <set>
#include <sstream>

namespace scenery_journal
{

namespace
{

namespace fs = std::filesystem;

std::string_view constexpr kEntryFile{"entry.txt"};
std::string_view constexpr kAfter{"after"};
std::string_view constexpr kBefore{"before"};

// a message of the translations with its values filled in
template <typename... Values> std::string say(char const *Msgid, Values const &...Arguments)
{
	return std::vformat(STR(Msgid), std::make_format_args(Arguments...));
}

std::optional<std::string> read_text(fs::path const &Path)
{
	std::ifstream input{Path, std::ios::binary};
	if (false == input.is_open())
		return std::nullopt;
	return std::string{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

// through a temporary file renamed over the old one: a hard link to the file is replaced, not written through, as the save of
// the scenery does it
bool write_text(fs::path const &Path, std::string_view Text)
{
	std::error_code error;
	if (Path.has_parent_path())
		fs::create_directories(Path.parent_path(), error);
	auto temporary{Path};
	temporary += ".tmp";
	{
		std::ofstream output{temporary, std::ios::binary | std::ios::trunc};
		output.write(Text.data(), static_cast<std::streamsize>(Text.size()));
		output.close();
		if (output.fail())
		{
			fs::remove(temporary, error);
			return false;
		}
	}
	fs::rename(temporary, Path, error);
	if (error)
	{
		fs::remove(temporary, error);
		return false;
	}
	return true;
}

std::string one_line(std::string_view Text)
{
	std::string line{Text};
	std::ranges::replace(line, '\n', ' ');
	std::erase(line, '\r');
	return line;
}

std::string now_text()
{
	std::tm const local{local_tm(std::time(nullptr))};
	return std::format("{:04}-{:02}-{:02} {:02}:{:02}:{:02}", local.tm_year + 1900, local.tm_mon + 1, local.tm_mday, local.tm_hour, local.tm_min, local.tm_sec);
}

fs::path entry_folder(fs::path const &Scenario, int const Number)
{
	return history_folder(Scenario) / std::format("{:04}", Number);
}

// the number of a folder of an entry, 0 for another name
int entry_number(std::string_view Name)
{
	if (Name.empty() || Name.size() > 9 || false == std::ranges::all_of(Name, [](unsigned char const Character) { return std::isdigit(Character) != 0; }))
		return 0;
	return std::stoi(std::string{Name});
}

std::string entry_text(entry const &Entry)
{
	std::string text{std::format("time {}\nsummary {}\n", Entry.time, one_line(Entry.summary))};
	std::istringstream note{Entry.note};
	for (std::string line; std::getline(note, line);)
	{
		std::erase(line, '\r');
		text += std::format("note {}\n", line);
	}
	for (auto const &file : Entry.files)
		text += std::format("file {}\n", file);
	return text;
}

void read_entry_line(entry &Entry, std::string_view Line)
{
	auto const space{Line.find(' ')};
	auto const key{Line.substr(0, space)};
	auto const value{space == std::string_view::npos ? std::string_view{} : Line.substr(space + 1)};
	if (key == "time")
		Entry.time = value;
	else if (key == "summary")
		Entry.summary = value;
	else if (key == "file")
		Entry.files.emplace_back(value);
	else if (key == "note")
	{
		if (false == Entry.note.empty())
			Entry.note += '\n';
		Entry.note += value;
	}
}

std::optional<entry> read_entry(fs::path const &Folder, int const Number)
{
	auto const text{read_text(Folder / kEntryFile)};
	if (false == text.has_value())
		return std::nullopt;
	entry result;
	result.number = Number;
	std::istringstream lines{*text};
	for (std::string line; std::getline(lines, line);)
	{
		std::erase(line, '\r');
		read_entry_line(result, line);
	}
	return result;
}

int next_number(fs::path const &Scenario)
{
	int last{0};
	for (auto const &item : entries(Scenario))
		last = std::max(last, item.number);
	return last + 1;
}

bool copy_into(fs::path const &From, fs::path const &To)
{
	auto const text{read_text(From)};
	return text.has_value() && write_text(To, *text);
}

// where the content of a file as entry Number left it is kept: the copy after the last entry up to it which wrote the file,
// or else the copy before the first entry after it which did. nothing if the file came later
std::optional<fs::path> kept_state(fs::path const &Scenario, std::vector<entry> const &Ascending, int const Number, std::string const &Name)
{
	std::optional<fs::path> found;
	bool earlier{false};
	for (auto const &item : Ascending)
	{
		if (std::ranges::find(item.files, Name) == item.files.end())
			continue;
		if (item.number <= Number)
		{
			// a file the save found gone has no copy: there's nothing to bring back
			auto const after{entry_folder(Scenario, item.number) / kAfter / Name};
			std::error_code error;
			earlier = true;
			found.reset();
			if (fs::exists(after, error))
				found = after;
			continue;
		}
		if (earlier)
			break;
		auto const before{entry_folder(Scenario, item.number) / kBefore / Name};
		std::error_code error;
		if (fs::exists(before, error))
			return before;
		break;
	}
	return found;
}

} // namespace

std::filesystem::path notes_file(std::filesystem::path const &Scenario)
{
	auto path{Scenario};
	path += ".notes.txt";
	return path;
}

std::filesystem::path history_folder(std::filesystem::path const &Scenario)
{
	auto path{Scenario};
	path += ".history";
	return path;
}

std::string read_notes(std::filesystem::path const &Scenario)
{
	return read_text(notes_file(Scenario)).value_or(std::string{});
}

bool write_notes(std::filesystem::path const &Scenario, std::string_view Notes)
{
	if (Notes.find_first_not_of(" \t\r\n") == std::string_view::npos)
	{
		std::error_code error;
		fs::remove(notes_file(Scenario), error);
		return false == static_cast<bool>(error);
	}
	return write_text(notes_file(Scenario), Notes);
}

bool safe_name(std::string_view Name)
{
	if (Name.empty())
		return false;
	fs::path const path{std::string{Name}};
	if (path.has_root_path() || path.has_root_name())
		return false;
	return std::ranges::none_of(path, [](fs::path const &Part) { return Part == ".."; });
}

int record(std::filesystem::path const &Scenario, std::filesystem::path const &Folder, std::string_view Summary, std::span<saved_file const> Files, std::string &Error)
{
	std::set<std::string> seen;
	for (auto const &item : entries(Scenario))
		seen.insert(item.files.begin(), item.files.end());
	entry made;
	made.number = next_number(Scenario);
	made.time = now_text();
	made.summary = Summary;
	auto const target{entry_folder(Scenario, made.number)};
	std::error_code error;
	auto const fail = [&target, &Error](std::string Message) {
		std::error_code ignored;
		fs::remove_all(target, ignored);
		Error = std::move(Message);
		return 0;
	};
	for (auto const &file : Files)
	{
		if (false == safe_name(file.name) || std::ranges::find(made.files, file.name) != made.files.end())
			continue;
		if (fs::exists(Folder / file.name, error) && false == copy_into(Folder / file.name, target / kAfter / file.name))
			return fail(say("can't copy \"{}\" into the journal", file.name));
		if (false == seen.contains(file.name) && file.before.has_value() && false == write_text(target / kBefore / file.name, *file.before))
			return fail(say("can't keep the previous content of \"{}\" in the journal", file.name));
		made.files.emplace_back(file.name);
	}
	if (made.files.empty())
		return 0;
	if (false == write_text(target / kEntryFile, entry_text(made)))
		return fail(STR("can't write the entry of the journal"));
	return made.number;
}

std::vector<entry> entries(std::filesystem::path const &Scenario)
{
	std::vector<entry> result;
	std::error_code error;
	for (fs::directory_iterator item{history_folder(Scenario), error}, end; item != end; item.increment(error))
	{
		std::error_code status;
		if (false == item->is_directory(status))
			continue;
		auto const number{entry_number(item->path().filename().string())};
		if (number == 0)
			continue;
		if (auto read{read_entry(item->path(), number)}; read.has_value())
			result.emplace_back(std::move(*read));
	}
	std::ranges::sort(result, [](entry const &A, entry const &B) { return A.number > B.number; });
	return result;
}

bool set_note(std::filesystem::path const &Scenario, int const Number, std::string_view Note)
{
	auto const folder{entry_folder(Scenario, Number)};
	auto read{read_entry(folder, Number)};
	if (false == read.has_value())
		return false;
	read->note = Note;
	return write_text(folder / kEntryFile, entry_text(*read));
}

bool restore(std::filesystem::path const &Scenario, std::filesystem::path const &Folder, int const Number, std::string &Error)
{
	auto ascending{entries(Scenario)};
	std::ranges::reverse(ascending);
	if (std::ranges::none_of(ascending, [Number](entry const &Item) { return Item.number == Number; }))
	{
		Error = say("the journal has no entry #{}", Number);
		return false;
	}
	std::set<std::string> names;
	for (auto const &item : ascending)
		names.insert(item.files.begin(), item.files.end());
	std::vector<std::pair<std::string, fs::path>> plan;
	std::vector<saved_file> touched;
	for (auto const &name : names)
	{
		if (auto const source{kept_state(Scenario, ascending, Number, name)}; source.has_value() && safe_name(name))
		{
			plan.emplace_back(name, *source);
			touched.push_back({name, std::nullopt});
		}
	}
	if (plan.empty())
	{
		Error = say("the journal keeps no file of entry #{}", Number);
		return false;
	}
	// the state left now is kept first, whatever made it
	std::string ignored;
	record(Scenario, Folder, say("the state before going back to #{}", Number), touched, ignored);
	for (auto const &[name, source] : plan)
	{
		if (false == copy_into(source, Folder / name))
		{
			Error = say("can't bring back \"{}\"", name);
			return false;
		}
	}
	record(Scenario, Folder, say("back to the state of #{}", Number), touched, ignored);
	return true;
}

std::vector<std::filesystem::path> owned_files(std::filesystem::path const &Scenario)
{
	std::vector<fs::path> result;
	std::error_code error;
	if (fs::exists(Scenario, error))
		result.emplace_back(Scenario);
	auto const backup{Scenario.filename().string() + ".bak"};
	auto const parent{Scenario.has_parent_path() ? Scenario.parent_path() : fs::path{"."}};
	for (fs::directory_iterator item{parent, error}, end; item != end; item.increment(error))
	{
		std::string name;
		try
		{
			name = item->path().filename().string();
		}
		catch (std::exception const &)
		{
			continue;
		}
		if (name.starts_with(backup) && (name.size() == backup.size() || name[backup.size()] == '-'))
			result.emplace_back(item->path());
	}
	for (auto const &extra : {notes_file(Scenario), history_folder(Scenario)})
	{
		if (fs::exists(extra, error))
			result.emplace_back(extra);
	}
	return result;
}

} // namespace scenery_journal
