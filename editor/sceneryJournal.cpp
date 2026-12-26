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

#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <climits>
#include <ctime>
#include <format>
#include <fstream>
#include <iterator>
#include <map>
#include <set>
#include <sstream>
#include <thread>

namespace scenery_journal
{

namespace
{

namespace fs = std::filesystem;

std::string_view constexpr kEntryFile{"entry.txt"};
std::string_view constexpr kWaitingFile{"waiting.txt"};
std::string_view constexpr kAfter{"after"};
std::string_view constexpr kBefore{"before"};
std::string_view constexpr kBase{"base"};

// the kinds of definitions, in the order a changelog lists them
std::array<char const *, 13> constexpr kKinds{"tracks", "models", "catenary", "catenary power", "shapes and terrain", "vehicles", "trainsets", "events", "event launchers", "memory cells", "sounds", "includes", "other nodes"};

// a message of the translations with its values filled in
template <typename... Values> std::string say(char const *msgid, Values const &...arguments)
{
	return std::vformat(STR(msgid), std::make_format_args(arguments...));
}

// nothing when it isn't a file that could be read whole: a folder of that name, a file locked or cut off by an error of reading
std::optional<std::string> readText(fs::path const &path)
{
	if (std::error_code error; false == fs::is_regular_file(path, error))
		return std::nullopt;
	std::ifstream input{path, std::ios::binary};
	if (false == input.is_open())
		return std::nullopt;
	std::string text{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
	if (input.bad())
		return std::nullopt;
	return text;
}

// a file of the journal may be held a moment by another program (a virus scanner, the search indexer), which on Windows keeps it
// from being read (as RenameHeld() from being renamed over): Step is tried again for about a second before it is given up
template <typename Step> auto retried(Step const &step)
{
	for (auto attempt = 0; attempt < 50; ++attempt)
	{
		if (auto result{step()}; static_cast<bool>(result))
			return result;
		std::this_thread::sleep_for(std::chrono::milliseconds{20});
	}
	return step();
}

// through a temporary file renamed over the old one: a hard link to the file is replaced, not written through, as the save of
// the scenery does it
bool writeText(fs::path const &path, std::string_view text)
{
	std::error_code error;
	if (path.has_parent_path())
		fs::create_directories(path.parent_path(), error);
	auto temporary{path};
	temporary += ".tmp";
	{
		std::ofstream output{temporary, std::ios::binary | std::ios::trunc};
		output.write(text.data(), static_cast<std::streamsize>(text.size()));
		output.close();
		if (output.fail())
		{
			fs::remove(temporary, error);
			return false;
		}
	}
	if (false == RenameHeld(temporary, path, error))
	{
		fs::remove(temporary, error);
		return false;
	}
	return true;
}

// the text of a file for the counting of what changed: of one of the binary format (source/files/) the text it holds, of the index of a
// scenario, made of the same, none. Name: relative to the folder of the sceneries
std::string readCounted(fs::path const &path, fs::path const &folder, std::string const &name)
{
	auto bytes{readText(path).value_or(std::string{})};
	if (false == world_source_binary::IsBinary(bytes))
		return bytes;
	std::string text;
	if (false == world_source::StoredText((folder / name).generic_string(), bytes, text).empty())
		return {};
	return text;
}

bool copyInto(fs::path const &from, fs::path const &to)
{
	auto const text{readText(from)};
	return text.has_value() && writeText(to, *text);
}

bool present(fs::path const &path)
{
	std::error_code error;
	return fs::exists(path, error);
}

// a file of the scenery folder as it's named on the disk: the journal has the names as the parser gives them, in lowercase, and
// a file named otherwise is found only so on a file system which tells the case apart. as the save of the scenery reads it, but
// not counted nor logged as a file of the data in another case: the journal isn't the loading
fs::path onDisk(fs::path const &folder, std::string const &name)
{
	return fs::path{FileOnDiskQuiet((folder / name).generic_string())};
}

// as the save of the scenery writes it: the file there in any case, or a new one in the folders as they're named on the disk
fs::path onDiskToWrite(fs::path const &folder, std::string const &name)
{
	return fs::path{FileOnDiskToWriteQuiet((folder / name).generic_string())};
}

std::string lower(std::string_view text)
{
	std::string result{text};
	std::ranges::transform(result, result.begin(), [](unsigned char const character) { return static_cast<char>(std::tolower(character)); });
	return result;
}

std::string nowText()
{
	std::tm const local{local_tm(std::chrono::system_clock::to_time_t(std::chrono::system_clock::now()))};
	return std::format("{:04}-{:02}-{:02} {:02}:{:02}:{:02}", local.tm_year + 1900, local.tm_mon + 1, local.tm_mday, local.tm_hour, local.tm_min, local.tm_sec);
}

fs::path entryFolder(fs::path const &scenario, int const number)
{
	return HistoryFolder(scenario) / std::format("{:04}", number);
}

// the number of a folder of an entry, 0 for another name
int entryNumber(std::string_view name)
{
	if (name.empty() || name.size() > 9 || false == std::ranges::all_of(name, [](unsigned char const character) { return std::isdigit(character) != 0; }))
		return 0;
	return std::stoi(std::string{name});
}

std::vector<std::string> linesOf(std::string_view text)
{
	std::vector<std::string> lines;
	std::istringstream input{std::string{text}};
	for (std::string line; std::getline(input, line);)
	{
		std::erase(line, '\r');
		lines.emplace_back(std::move(line));
	}
	return lines;
}

std::string entryText(Entry const &item)
{
	std::string text{std::format("time {}\n", item.time)};
	for (auto const &line : linesOf(item.text))
		text += std::format("note {}\n", line);
	for (auto const &file : item.files)
		text += std::format("file {}\n", file);
	return text;
}

// the entries made before the versions had a summary of their own besides the note: both are the text now
void readEntryLine(Entry &item, std::string_view line)
{
	auto const space{line.find(' ')};
	auto const key{line.substr(0, space)};
	auto const value{space == std::string_view::npos ? std::string_view{} : line.substr(space + 1)};
	if (key == "time")
		item.time = value;
	else if (key == "file")
		item.files.emplace_back(value);
	else if (key == "note" || (key == "summary" && false == value.empty()))
	{
		if (false == item.text.empty())
			item.text += '\n';
		item.text += value;
	}
}

std::optional<Entry> readEntry(fs::path const &folder, int const number)
{
	auto const text{readText(folder / kEntryFile)};
	if (false == text.has_value())
		return std::nullopt;
	Entry result;
	result.number = number;
	for (auto const &line : linesOf(*text))
		readEntryLine(result, line);
	return result;
}

int nextNumber(std::vector<Entry> const &versions)
{
	int last{0};
	for (auto const &item : versions)
		last = std::max(last, item.number);
	return last + 1;
}

// where the content of a file as version Number left it is kept: the copy after the last version up to it which had the file,
// or else the copy before the first version after it which did. nothing if the file came later
std::optional<fs::path> keptState(fs::path const &scenario, std::vector<Entry> const &ordered, int const number, std::string const &name)
{
	std::optional<fs::path> found;
	bool earlier{false};
	for (auto const &item : ordered)
	{
		if (std::ranges::find(item.files, name) == item.files.end())
			continue;
		if (item.number <= number)
		{
			// a file the version found gone has no copy: there's nothing to bring back
			auto const after{entryFolder(scenario, item.number) / kAfter / name};
			earlier = true;
			found.reset();
			if (present(after))
				found = after;
			continue;
		}
		// the first version after it: its copy from before, unless an earlier version had the file
		if (auto const before{entryFolder(scenario, item.number) / kBefore / name}; false == earlier && present(before))
			return before;
		break;
	}
	return found;
}

std::vector<Entry> ascending(fs::path const &scenario)
{
	auto list{Entries(scenario)};
	std::ranges::reverse(list);
	return list;
}

bool seenIn(std::vector<Entry> const &versions, std::string const &name)
{
	return std::ranges::any_of(versions, [&name](Entry const &candidate) { return std::ranges::find(candidate.files, name) != candidate.files.end(); });
}

// --- the definitions of a scenery file, for the comparison of two versions

std::vector<std::string_view> tokensOf(std::string_view text)
{
	std::vector<std::string_view> tokens;
	std::size_t at{0};
	while (at < text.size())
	{
		if (std::isspace(static_cast<unsigned char>(text[at])) != 0)
		{
			++at;
			continue;
		}
		if (text.substr(at, 2) == "//")
		{
			at = std::min(text.size(), text.find('\n', at));
			continue;
		}
		if (text.substr(at, 2) == "/*")
		{
			auto const end{text.find("*/", at + 2)};
			at = end == std::string_view::npos ? text.size() : end + 2;
			continue;
		}
		auto const start{at};
		while (at < text.size() && std::isspace(static_cast<unsigned char>(text[at])) == 0)
			++at;
		tokens.emplace_back(text.substr(start, at - start));
	}
	return tokens;
}

char const *nodeKind(std::string const &type)
{
	static std::map<std::string, char const *, std::less<>> const kinds{
	    {"track", "tracks"}, {"model", "models"}, {"traction", "catenary"}, {"tractionpowersource", "catenary power"},
	    {"triangles", "shapes and terrain"}, {"triangle_strip", "shapes and terrain"}, {"triangle_fan", "shapes and terrain"},
	    {"lines", "shapes and terrain"}, {"line_strip", "shapes and terrain"}, {"line_loop", "shapes and terrain"},
	    {"dynamic", "vehicles"}, {"eventlauncher", "event launchers"}, {"memcell", "memory cells"}, {"sound", "sounds"}};
	auto const found{kinds.find(type)};
	return found == kinds.end() ? "other nodes" : found->second;
}

// the token closing a node of Type, as the loader has them (state_serializer::preview_include): "endtrack" for track, "endtri" for
// triangles, and a bare "end" for an event launcher and a power source
std::string_view nodeEnd(std::string_view type)
{
	static std::map<std::string, std::string, std::less<>> const ends{
	    {"dynamic", "enddynamic"}, {"track", "endtrack"}, {"road", "endroad"}, {"junction", "endjunction"}, {"crossing", "endcrossing"},
	    {"spawn", "endspawn"}, {"despawn", "enddespawn"}, {"crosswalk", "endcrosswalk"}, {"traction", "endtraction"},
	    {"tractionpowersource", "end"}, {"model", "endmodel"}, {"triangles", "endtri"}, {"triangle_strip", "endtri"},
	    {"triangle_fan", "endtri"}, {"lines", "endline"}, {"line_strip", "endline"}, {"line_loop", "endline"},
	    {"memcell", "endmemcell"}, {"signal", "endsignal"}, {"eventlauncher", "end"}, {"sound", "endsound"}, {"powerline", "endpowerline"},
	    {"powerpole", "endpowerpole"}};
	auto const found{ends.find(type)};
	return found == ends.end() ? std::string_view{} : std::string_view{found->second};
}

// a token closing a node of Type. a type the loader doesn't list is closed by "end" and its own name, or the beginning of it
bool closesNode(std::string const &word, std::string const &type)
{
	if (auto const end{nodeEnd(type)}; false == end.empty())
		return word == end;
	if (false == word.starts_with("end") || word.size() == 3)
		return false;
	auto const rest{std::string_view{word}.substr(3)};
	return type.starts_with(rest) || rest.starts_with(type);
}

struct Definition
{
	char const *kind;
	std::string key; // kind, type and name; for a definition without a name, its content
	std::string content;
	bool named;
};

class DefinitionReader
{
  public:
	explicit DefinitionReader(std::string_view text) : m_tokens{tokensOf(text)} {}

	std::vector<Definition> read()
	{
		std::vector<Definition> result;
		while (m_at < m_tokens.size())
		{
			auto const keyword{lower(m_tokens[m_at])};
			++m_at;
			if (keyword == "node")
				result.emplace_back(node());
			else if (keyword == "event")
				result.emplace_back(block("events", "endevent", 1));
			else if (keyword == "include")
				result.emplace_back(block("includes", "end", 0));
			else if (keyword == "trainset")
				result.emplace_back(block("trainsets", "endtrainset", 0));
		}
		return result;
	}

  private:
	std::vector<std::string_view> m_tokens;
	std::size_t m_at{0};

	std::string token(std::size_t const index) const
	{
		return index < m_tokens.size() ? std::string{m_tokens[index]} : std::string{};
	}

	// the tokens up to the closing one, which is taken too
	template <typename Closes> std::string content(Closes const &closing)
	{
		std::string text;
		while (m_at < m_tokens.size())
		{
			auto const current{lower(m_tokens[m_at])};
			text += m_tokens[m_at];
			text += ' ';
			++m_at;
			if (closing(current))
				break;
		}
		return text;
	}

	Definition node()
	{
		// node <range max> <range min> <name> <type> ...
		auto const name{token(m_at + 2)};
		auto const type{lower(token(m_at + 3))};
		auto const text{content([&type](std::string const &word) { return closesNode(word, type); })};
		auto const *kind{nodeKind(type)};
		auto const named{false == name.empty() && name != "none" && name != "-"};
		return {kind, named ? std::format("{}:{}:{}", kind, type, lower(name)) : std::format("{}#{}", kind, text), text, named};
	}

	// a block with its name as the token NameAt after the keyword, if it has one
	Definition block(char const *kind, std::string_view closing, int const nameAt)
	{
		auto const name{nameAt > 0 ? lower(token(m_at + nameAt - 1)) : std::string{}};
		auto const text{content([closing](std::string const &word) { return word == closing; })};
		auto const named{false == name.empty()};
		return {kind, named ? std::format("{}:{}", kind, name) : std::format("{}#{}", kind, text), text, named};
	}
};

struct DefinitionsByKey
{
	std::map<std::string, std::vector<std::string>, std::less<>> contents;
	std::map<std::string, std::pair<char const *, bool>, std::less<>> kinds; // the kind of a key, and whether it is a name
};

DefinitionsByKey byKey(std::string_view text)
{
	DefinitionsByKey result;
	for (auto &item : DefinitionReader{text}.read())
	{
		result.kinds[item.key] = {item.kind, item.named};
		result.contents[item.key].emplace_back(std::move(item.content));
	}
	return result;
}

void countKey(ChangeCount &count, std::vector<std::string> const *older, std::vector<std::string> const *newer, bool const named)
{
	auto const before{older == nullptr ? std::size_t{0} : older->size()};
	auto const after{newer == nullptr ? std::size_t{0} : newer->size()};
	if (after > before)
		count.added += after - before;
	else
		count.removed += before - after;
	// a name in both: the first definition with it compared
	if (named && before > 0 && after > 0 && older->front() != newer->front())
		++count.changed;
}

void addCounts(std::vector<ChangeCount> &total, std::span<ChangeCount const> more)
{
	for (auto const &count : more)
	{
		auto found{std::ranges::find(total, count.kind, &ChangeCount::kind)};
		if (found == total.end())
		{
			total.emplace_back(count);
			continue;
		}
		found->added += count.added;
		found->removed += count.removed;
		found->changed += count.changed;
	}
}

std::vector<ChangeCount> inOrder(std::vector<ChangeCount> counts)
{
	std::erase_if(counts, [](ChangeCount const &count) { return count.added == 0 && count.removed == 0 && count.changed == 0; });
	std::ranges::sort(counts, {}, [](ChangeCount const &count) { return std::ranges::find(kKinds, count.kind) - kKinds.begin(); });
	return counts;
}

// the files a step back to a version may touch: those of the journal and those waiting for a version
std::vector<std::string> restoreNames(fs::path const &scenario)
{
	std::set<std::string, std::less<>> names;
	for (auto const &item : Entries(scenario))
		names.insert(item.files.begin(), item.files.end());
	for (auto &name : Waiting(scenario))
		names.insert(std::move(name));
	std::vector<std::string> result;
	std::ranges::copy_if(names, std::back_inserter(result), [](std::string const &name) { return SafeName(name); });
	return result;
}

// each file of Names which version Number had, with where its content as the version left it is kept
std::vector<std::pair<std::string, fs::path>> restorePlan(fs::path const &scenario, int const number, std::vector<std::string> const &names)
{
	auto const list{ascending(scenario)};
	std::vector<std::pair<std::string, fs::path>> plan;
	for (auto const &name : names)
	{
		if (auto const source{keptState(scenario, list, number, name)}; source.has_value())
			plan.emplace_back(name, *source);
	}
	return plan;
}

// the files of Touched as entry Kept found them: the copy it has, or none if the file wasn't there. returns those which couldn't
// be put back
std::vector<std::string> rollBack(fs::path const &scenario, fs::path const &folder, int const kept, std::vector<std::string> const &touched)
{
	std::vector<std::string> failed;
	for (auto const &name : touched)
	{
		auto const target{onDiskToWrite(folder, name)};
		if (auto const copy{entryFolder(scenario, kept) / kAfter / name}; present(copy))
		{
			if (false == copyInto(copy, target))
				failed.emplace_back(name);
			continue;
		}
		std::error_code error;
		fs::remove(target, error);
		if (error)
			failed.emplace_back(name);
	}
	return failed;
}

// a file waiting for a version whose content from before is kept: going back brings it back even if no entry has it yet
bool waitingKept(fs::path const &scenario, std::vector<std::string> const &names)
{
	auto const waiting{Waiting(scenario)};
	return std::ranges::any_of(waiting, [&scenario, &names](std::string const &name) {
		return std::ranges::find(names, name) != names.end() && present(HistoryFolder(scenario) / kBase / name);
	});
}

// the files waiting for a version: none without the list; nothing when the list is there but can't be read, which isn't an
// empty one
std::optional<std::vector<std::string>> waitingList(fs::path const &scenario)
{
	auto const path{HistoryFolder(scenario) / kWaitingFile};
	if (false == present(path))
		return std::vector<std::string>{};
	auto const text{retried([&path] { return readText(path); })};
	if (false == text.has_value())
	{
		WriteLog(std::format("Editor: the journal can't read \"{}\"", path.generic_string()), logtype::generic);
		return std::nullopt;
	}
	std::vector<std::string> list;
	for (auto &line : linesOf(*text))
	{
		if (SafeName(line))
			list.emplace_back(std::move(line));
	}
	return list;
}

// a file of the journal written, or the failure in the log
void writeLogged(fs::path const &path, std::string_view text)
{
	if (false == writeText(path, text))
		WriteLog(std::format("Editor: the journal can't write \"{}\"", path.generic_string()), logtype::generic);
}

void writeWaiting(fs::path const &scenario, std::vector<std::string> const &names)
{
	std::string text;
	for (auto const &name : names)
		text += name + '\n';
	writeLogged(HistoryFolder(scenario) / kWaitingFile, text);
}

// the names of the files, quoted and parted by commas
std::string quotedList(std::vector<std::string> const &files)
{
	std::string list;
	for (auto const &file : files)
		list += std::format("{}\"{}\"", list.empty() ? "" : ", ", file);
	return list;
}

} // namespace

std::filesystem::path NotesFile(std::filesystem::path const &scenario)
{
	auto path{scenario};
	path += ".notes.txt";
	return path;
}

std::filesystem::path HistoryFolder(std::filesystem::path const &scenario)
{
	auto path{scenario};
	path += ".history";
	return path;
}

std::optional<std::string> ReadNotes(std::filesystem::path const &scenario)
{
	if (false == present(NotesFile(scenario)))
		return std::string{};
	return readText(NotesFile(scenario));
}

bool WriteNotes(std::filesystem::path const &scenario, std::string_view notes)
{
	if (notes.find_first_not_of(" \t\r\n") == std::string_view::npos)
	{
		std::error_code error;
		fs::remove(NotesFile(scenario), error);
		return false == static_cast<bool>(error);
	}
	return writeText(NotesFile(scenario), notes);
}

bool SafeName(std::string_view name)
{
	if (name.empty())
		return false;
	fs::path const path{std::string{name}};
	if (path.has_root_path() || path.has_root_name())
		return false;
	return std::ranges::none_of(path, [](fs::path const &piece) { return piece == ".."; });
}

void NoteSaved(std::filesystem::path const &scenario, std::span<SavedFile const> files)
{
	// a list which can't be read is left as it is, not written anew without the names it has
	auto waiting{waitingList(scenario)};
	if (false == waiting.has_value())
		return;
	auto &list{*waiting};
	auto const versions{Entries(scenario)};
	auto const before{list.size()};
	for (auto const &file : files)
	{
		if (false == SafeName(file.name) || std::ranges::find(list, file.name) != list.end())
			continue;
		list.emplace_back(file.name);
		// its content from before the editor first wrote it, for the first version which has it
		if (auto const base{HistoryFolder(scenario) / kBase / file.name}; file.before.has_value() && false == seenIn(versions, file.name) && false == present(base))
			writeLogged(base, *file.before);
	}
	if (list.size() != before)
		writeWaiting(scenario, list);
}

std::vector<std::string> Waiting(std::filesystem::path const &scenario)
{
	return waitingList(scenario).value_or(std::vector<std::string>{});
}

std::vector<FileState> Take(std::filesystem::path const &folder, std::span<std::string const> names)
{
	std::vector<FileState> result;
	for (auto const &name : names)
	{
		if (SafeName(name))
			result.emplace_back(name, readText(onDisk(folder, name)));
	}
	return result;
}

std::vector<SavedFile> Written(std::filesystem::path const &folder, std::span<FileState const> before)
{
	std::vector<SavedFile> result;
	for (auto const &file : before)
	{
		if (auto const now{readText(onDisk(folder, file.name))}; now.has_value() && now != file.content)
			result.emplace_back(file.name, file.content);
	}
	return result;
}

int Record(std::filesystem::path const &scenario, std::filesystem::path const &folder, std::string_view text, std::span<std::string const> also, std::string &errorText)
{
	auto const versions{Entries(scenario)};
	Entry made;
	made.number = nextNumber(versions);
	made.time = nowText();
	made.text = text;
	// a list which can't be read makes no version, which would leave its files out and remove it
	auto waiting{waitingList(scenario)};
	if (false == waiting.has_value())
	{
		errorText = STR("can't read the list of the files waiting for a version");
		return 0;
	}
	auto &names{*waiting};
	names.insert(names.end(), also.begin(), also.end());
	auto const target{entryFolder(scenario, made.number)};
	auto const fail = [&target, &errorText](std::string message) {
		std::error_code ignored;
		fs::remove_all(target, ignored);
		errorText = std::move(message);
		return 0;
	};
	for (auto const &name : names)
	{
		if (false == SafeName(name) || std::ranges::find(made.files, name) != made.files.end())
			continue;
		if (auto const source{onDisk(folder, name)}; present(source) && false == copyInto(source, target / kAfter / name))
			return fail(say("can't copy \"{}\" into the journal", name));
		if (auto const base{HistoryFolder(scenario) / kBase / name}; false == seenIn(versions, name) && present(base) && false == copyInto(base, target / kBefore / name))
			return fail(say("can't keep the previous content of \"{}\" in the journal", name));
		made.files.emplace_back(name);
	}
	if (made.files.empty())
		return 0;
	if (false == writeText(target / kEntryFile, entryText(made)))
		return fail(STR("can't write the entry of the journal"));
	// what waited is in the version now, with its content from before
	std::error_code error;
	fs::remove(HistoryFolder(scenario) / kWaitingFile, error);
	for (auto const &name : made.files)
		fs::remove(HistoryFolder(scenario) / kBase / name, error);
	return made.number;
}

std::vector<Entry> Entries(std::filesystem::path const &scenario)
{
	std::vector<Entry> result;
	std::error_code error;
	for (fs::directory_iterator item{HistoryFolder(scenario), error}, end; item != end; item.increment(error))
	{
		if (std::error_code status; false == item->is_directory(status))
			continue;
		// a name the code page can't hold isn't the name of an entry: string() would throw on it on Windows
		int number{0};
		try
		{
			number = entryNumber(item->path().filename().string());
		}
		catch (std::exception const &)
		{
			continue;
		}
		if (number == 0)
			continue;
		if (auto read{readEntry(item->path(), number)}; read.has_value())
			result.emplace_back(std::move(*read));
	}
	std::ranges::sort(result, [](Entry const &a, Entry const &b) { return a.number > b.number; });
	return result;
}

bool Restore(std::filesystem::path const &scenario, std::filesystem::path const &folder, int const number, std::string &errorText)
{
	if (auto const list{ascending(scenario)}; std::ranges::none_of(list, [number](Entry const &candidate) { return candidate.number == number; }))
	{
		errorText = say("the journal has no entry #{}", number);
		return false;
	}
	// the state left now is kept first, whatever made it: the files of the journal and those waiting for a version. a state which
	// couldn't be kept isn't overwritten: nothing is brought back then
	auto const names{restoreNames(scenario)};
	// nothing to bring back: no entry is made, the files waiting stay waiting
	if (restorePlan(scenario, number, names).empty() && false == waitingKept(scenario, names))
	{
		errorText = say("the journal keeps no file of entry #{}", number);
		return false;
	}
	std::string kept;
	auto const before{Record(scenario, folder, say("the state before going back to #{}", number), names, kept)};
	if (before == 0)
	{
		errorText = kept.empty() ? say("the journal keeps no file of entry #{}", number) : kept;
		return false;
	}
	// what comes back is read from the journal as it is now: a file which was only waiting has its content from before in the
	// entry just made, so it goes back too
	auto const plan{restorePlan(scenario, number, names)};
	if (plan.empty())
	{
		errorText = say("the journal keeps no file of entry #{}", number);
		return false;
	}
	std::vector<std::string> touched;
	for (auto const &[name, source] : plan)
	{
		if (false == copyInto(source, onDiskToWrite(folder, name)))
		{
			// the files brought back so far go back to the state kept before: the scenery isn't left half of each
			errorText = say("can't bring back \"{}\"", name);
			if (auto const left{rollBack(scenario, folder, before, touched)}; false == left.empty())
			{
				auto const list{quotedList(left)};
				errorText += say("; these couldn't be put back as they were, entry #{} has them: {}", before, list);
				WriteLog(std::format("Editor: going back to #{} stopped at {}, not put back: {}", number, name, list), logtype::generic);
			}
			return false;
		}
		touched.emplace_back(name);
	}
	// the files are back already: an entry of it which couldn't be written is told in the log, the step itself is done
	if (std::string after; Record(scenario, folder, say("back to the state of #{}", number), touched, after) == 0 && false == after.empty())
		WriteLog(std::format("Editor: the journal has no entry of going back to #{}: {}", number, after), logtype::generic);
	return true;
}

std::vector<ChangeCount> Compare(std::string_view older, std::string_view newer)
{
	auto const before{byKey(older)};
	auto const after{byKey(newer)};
	std::map<std::string, ChangeCount, std::less<>> counts;
	auto const count = [&counts, &before, &after](std::string const &key, std::pair<char const *, bool> const &kind) {
		auto &total{counts[kind.first]};
		total.kind = kind.first;
		auto const old{before.contents.find(key)};
		auto const now{after.contents.find(key)};
		countKey(total, old == before.contents.end() ? nullptr : &old->second, now == after.contents.end() ? nullptr : &now->second, kind.second);
	};
	for (auto const &[key, kind] : after.kinds)
		count(key, kind);
	for (auto const &[key, kind] : before.kinds)
	{
		if (false == after.kinds.contains(key))
			count(key, kind);
	}
	std::vector<ChangeCount> result;
	for (auto &[kind, total] : counts)
		result.emplace_back(std::move(total));
	return inOrder(std::move(result));
}

std::vector<ChangeCount> ChangesSinceVersion(std::filesystem::path const &scenario, std::filesystem::path const &folder)
{
	auto const list{ascending(scenario)};
	std::vector<ChangeCount> total;
	for (auto const &name : Waiting(scenario))
	{
		auto const now{readCounted(onDisk(folder, name), folder, name)};
		auto last{keptState(scenario, list, INT_MAX, name)};
		if (false == last.has_value())
			last = HistoryFolder(scenario) / kBase / name;
		addCounts(total, Compare(readCounted(*last, folder, name), now));
	}
	return inOrder(std::move(total));
}

std::string Describe(std::span<ChangeCount const> counts)
{
	std::string text;
	for (auto const &count : counts)
	{
		std::string parts;
		auto const part = [&parts](std::string const &piece) { parts += (parts.empty() ? "" : ", ") + piece; };
		if (count.added > 0)
			part(std::format("+{}", count.added));
		if (count.removed > 0)
			part(std::format("-{}", count.removed));
		if (count.changed > 0)
			part(say("changed {}", count.changed));
		text += std::format("{}{}: {}", text.empty() ? "" : "\n", STR(count.kind.c_str()), parts);
	}
	return text;
}

std::vector<std::filesystem::path> OwnedFiles(std::filesystem::path const &scenario)
{
	std::vector<fs::path> result;
	if (present(scenario))
		result.emplace_back(scenario);
	auto const backup{scenario.filename().string() + ".bak"};
	auto const parent{scenario.has_parent_path() ? scenario.parent_path() : fs::path{"."}};
	std::error_code error;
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
	for (auto const &extra : {NotesFile(scenario), HistoryFolder(scenario)})
	{
		if (present(extra))
			result.emplace_back(extra);
	}
	return result;
}

} // namespace scenery_journal
