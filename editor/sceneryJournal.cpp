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

#include <algorithm>
#include <array>
#include <cctype>
#include <climits>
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
std::string_view constexpr kWaitingFile{"waiting.txt"};
std::string_view constexpr kAfter{"after"};
std::string_view constexpr kBefore{"before"};
std::string_view constexpr kBase{"base"};

// the kinds of definitions, in the order a changelog lists them
std::array<char const *, 13> constexpr kKinds{"tracks", "models", "catenary", "catenary power", "shapes and terrain", "vehicles", "trainsets", "events", "event launchers", "memory cells", "sounds", "includes", "other nodes"};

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

bool copy_into(fs::path const &From, fs::path const &To)
{
	auto const text{read_text(From)};
	return text.has_value() && write_text(To, *text);
}

bool present(fs::path const &Path)
{
	std::error_code error;
	return fs::exists(Path, error);
}

std::string lower(std::string_view Text)
{
	std::string result{Text};
	std::ranges::transform(result, result.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	return result;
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

std::vector<std::string> lines_of(std::string_view Text)
{
	std::vector<std::string> lines;
	std::istringstream input{std::string{Text}};
	for (std::string line; std::getline(input, line);)
	{
		std::erase(line, '\r');
		lines.emplace_back(std::move(line));
	}
	return lines;
}

std::string entry_text(entry const &Entry)
{
	std::string text{std::format("time {}\n", Entry.time)};
	for (auto const &line : lines_of(Entry.text))
		text += std::format("note {}\n", line);
	for (auto const &file : Entry.files)
		text += std::format("file {}\n", file);
	return text;
}

// the entries made before the versions had a summary of their own besides the note: both are the text now
void read_entry_line(entry &Entry, std::string_view Line)
{
	auto const space{Line.find(' ')};
	auto const key{Line.substr(0, space)};
	auto const value{space == std::string_view::npos ? std::string_view{} : Line.substr(space + 1)};
	if (key == "time")
		Entry.time = value;
	else if (key == "file")
		Entry.files.emplace_back(value);
	else if (key == "note" || (key == "summary" && false == value.empty()))
	{
		if (false == Entry.text.empty())
			Entry.text += '\n';
		Entry.text += value;
	}
}

std::optional<entry> read_entry(fs::path const &Folder, int const Number)
{
	auto const text{read_text(Folder / kEntryFile)};
	if (false == text.has_value())
		return std::nullopt;
	entry result;
	result.number = Number;
	for (auto const &line : lines_of(*text))
		read_entry_line(result, line);
	return result;
}

int next_number(std::vector<entry> const &Entries)
{
	int last{0};
	for (auto const &item : Entries)
		last = std::max(last, item.number);
	return last + 1;
}

// where the content of a file as version Number left it is kept: the copy after the last version up to it which had the file,
// or else the copy before the first version after it which did. nothing if the file came later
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
			// a file the version found gone has no copy: there's nothing to bring back
			auto const after{entry_folder(Scenario, item.number) / kAfter / Name};
			earlier = true;
			found.reset();
			if (present(after))
				found = after;
			continue;
		}
		if (earlier)
			break;
		if (auto const before{entry_folder(Scenario, item.number) / kBefore / Name}; present(before))
			return before;
		break;
	}
	return found;
}

std::vector<entry> ascending(fs::path const &Scenario)
{
	auto list{entries(Scenario)};
	std::ranges::reverse(list);
	return list;
}

bool seen_in(std::vector<entry> const &Entries, std::string const &Name)
{
	return std::ranges::any_of(Entries, [&Name](entry const &Item) { return std::ranges::find(Item.files, Name) != Item.files.end(); });
}

// --- the definitions of a scenery file, for the comparison of two versions

std::vector<std::string_view> tokens_of(std::string_view Text)
{
	std::vector<std::string_view> tokens;
	std::size_t at{0};
	while (at < Text.size())
	{
		if (std::isspace(static_cast<unsigned char>(Text[at])) != 0)
		{
			++at;
			continue;
		}
		if (Text.substr(at, 2) == "//")
		{
			at = std::min(Text.size(), Text.find('\n', at));
			continue;
		}
		if (Text.substr(at, 2) == "/*")
		{
			auto const end{Text.find("*/", at + 2)};
			at = end == std::string_view::npos ? Text.size() : end + 2;
			continue;
		}
		auto const start{at};
		while (at < Text.size() && std::isspace(static_cast<unsigned char>(Text[at])) == 0)
			++at;
		tokens.emplace_back(Text.substr(start, at - start));
	}
	return tokens;
}

char const *node_kind(std::string const &Type)
{
	static std::map<std::string, char const *, std::less<>> const kinds{
	    {"track", "tracks"}, {"model", "models"}, {"traction", "catenary"}, {"tractionpowersource", "catenary power"},
	    {"triangles", "shapes and terrain"}, {"triangle_strip", "shapes and terrain"}, {"triangle_fan", "shapes and terrain"},
	    {"lines", "shapes and terrain"}, {"line_strip", "shapes and terrain"}, {"line_loop", "shapes and terrain"},
	    {"dynamic", "vehicles"}, {"eventlauncher", "event launchers"}, {"memcell", "memory cells"}, {"sound", "sounds"}};
	auto const found{kinds.find(Type)};
	return found == kinds.end() ? "other nodes" : found->second;
}

// the token closing a node of Type, as the loader has them (state_serializer::preview_include): "endtrack" for track, "endtri" for
// triangles, and a bare "end" for an event launcher and a power source
std::string_view node_end(std::string_view Type)
{
	static std::map<std::string, std::string, std::less<>> const ends{
	    {"dynamic", "enddynamic"}, {"track", "endtrack"}, {"road", "endroad"}, {"junction", "endjunction"}, {"crossing", "endcrossing"},
	    {"spawn", "endspawn"}, {"despawn", "enddespawn"}, {"crosswalk", "endcrosswalk"}, {"traction", "endtraction"},
	    {"tractionpowersource", "end"}, {"model", "endmodel"}, {"triangles", "endtri"}, {"triangle_strip", "endtri"},
	    {"triangle_fan", "endtri"}, {"lines", "endline"}, {"line_strip", "endline"}, {"line_loop", "endline"},
	    {"memcell", "endmemcell"}, {"eventlauncher", "end"}, {"sound", "endsound"}, {"powerline", "endpowerline"},
	    {"powerpole", "endpowerpole"}};
	auto const found{ends.find(Type)};
	return found == ends.end() ? std::string_view{} : std::string_view{found->second};
}

// a token closing a node of Type. a type the loader doesn't list is closed by "end" and its own name, or the beginning of it
bool closes_node(std::string const &Token, std::string const &Type)
{
	if (auto const end{node_end(Type)}; false == end.empty())
		return Token == end;
	if (false == Token.starts_with("end") || Token.size() == 3)
		return false;
	auto const rest{std::string_view{Token}.substr(3)};
	return Type.starts_with(rest) || rest.starts_with(Type);
}

struct definition
{
	char const *kind;
	std::string key; // kind, type and name; for a definition without a name, its content
	std::string content;
	bool named;
};

class definition_reader
{
  public:
	explicit definition_reader(std::string_view Text) : m_tokens{tokens_of(Text)} {}

	std::vector<definition> read()
	{
		std::vector<definition> result;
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

	std::string token(std::size_t const Index) const
	{
		return Index < m_tokens.size() ? std::string{m_tokens[Index]} : std::string{};
	}

	// the tokens up to the closing one, which is taken too
	template <typename Closes> std::string content(Closes const &Closing)
	{
		std::string text;
		while (m_at < m_tokens.size())
		{
			auto const current{lower(m_tokens[m_at])};
			text += m_tokens[m_at];
			text += ' ';
			++m_at;
			if (Closing(current))
				break;
		}
		return text;
	}

	definition node()
	{
		// node <range max> <range min> <name> <type> ...
		auto const name{token(m_at + 2)};
		auto const type{lower(token(m_at + 3))};
		auto const text{content([&type](std::string const &Token) { return closes_node(Token, type); })};
		auto const *kind{node_kind(type)};
		auto const named{false == name.empty() && name != "none" && name != "-"};
		return {kind, named ? std::format("{}:{}:{}", kind, type, lower(name)) : std::format("{}#{}", kind, text), text, named};
	}

	// a block with its name as the token NameAt after the keyword, if it has one
	definition block(char const *Kind, std::string_view Closing, int const NameAt)
	{
		auto const name{NameAt > 0 ? lower(token(m_at + NameAt - 1)) : std::string{}};
		auto const text{content([Closing](std::string const &Token) { return Token == Closing; })};
		auto const named{false == name.empty()};
		return {Kind, named ? std::format("{}:{}", Kind, name) : std::format("{}#{}", Kind, text), text, named};
	}
};

struct definitions_by_key
{
	std::map<std::string, std::vector<std::string>> contents;
	std::map<std::string, std::pair<char const *, bool>> kinds; // the kind of a key, and whether it is a name
};

definitions_by_key by_key(std::string_view Text)
{
	definitions_by_key result;
	for (auto &item : definition_reader{Text}.read())
	{
		result.kinds[item.key] = {item.kind, item.named};
		result.contents[item.key].emplace_back(std::move(item.content));
	}
	return result;
}

void count_key(change_count &Count, std::vector<std::string> const *Old, std::vector<std::string> const *New, bool const Named)
{
	auto const before{Old == nullptr ? std::size_t{0} : Old->size()};
	auto const after{New == nullptr ? std::size_t{0} : New->size()};
	if (after > before)
		Count.added += after - before;
	else
		Count.removed += before - after;
	// a name in both: the first definition with it compared
	if (Named && before > 0 && after > 0 && Old->front() != New->front())
		++Count.changed;
}

void add_counts(std::vector<change_count> &Total, std::span<change_count const> More)
{
	for (auto const &count : More)
	{
		auto found{std::ranges::find(Total, count.kind, &change_count::kind)};
		if (found == Total.end())
		{
			Total.emplace_back(count);
			continue;
		}
		found->added += count.added;
		found->removed += count.removed;
		found->changed += count.changed;
	}
}

std::vector<change_count> in_order(std::vector<change_count> Counts)
{
	std::erase_if(Counts, [](change_count const &Count) { return Count.added == 0 && Count.removed == 0 && Count.changed == 0; });
	std::ranges::sort(Counts, {}, [](change_count const &Count) { return std::ranges::find(kKinds, Count.kind) - kKinds.begin(); });
	return Counts;
}

void write_waiting(fs::path const &Scenario, std::vector<std::string> const &Names)
{
	std::string text;
	for (auto const &name : Names)
		text += name + '\n';
	write_text(history_folder(Scenario) / kWaitingFile, text);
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

std::optional<std::string> read_notes(std::filesystem::path const &Scenario)
{
	if (false == present(notes_file(Scenario)))
		return std::string{};
	return read_text(notes_file(Scenario));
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

void note_saved(std::filesystem::path const &Scenario, std::span<saved_file const> Files)
{
	auto list{waiting(Scenario)};
	auto const versions{entries(Scenario)};
	auto const before{list.size()};
	for (auto const &file : Files)
	{
		if (false == safe_name(file.name) || std::ranges::find(list, file.name) != list.end())
			continue;
		list.emplace_back(file.name);
		// its content from before the editor first wrote it, for the first version which has it
		if (auto const base{history_folder(Scenario) / kBase / file.name}; file.before.has_value() && false == seen_in(versions, file.name) && false == present(base))
			write_text(base, *file.before);
	}
	if (list.size() != before)
		write_waiting(Scenario, list);
}

std::vector<std::string> waiting(std::filesystem::path const &Scenario)
{
	std::vector<std::string> list;
	for (auto &line : lines_of(read_text(history_folder(Scenario) / kWaitingFile).value_or(std::string{})))
	{
		if (safe_name(line))
			list.emplace_back(std::move(line));
	}
	return list;
}

int record(std::filesystem::path const &Scenario, std::filesystem::path const &Folder, std::string_view Text, std::span<std::string const> Also, std::string &Error)
{
	auto const versions{entries(Scenario)};
	entry made;
	made.number = next_number(versions);
	made.time = now_text();
	made.text = Text;
	auto names{waiting(Scenario)};
	names.insert(names.end(), Also.begin(), Also.end());
	auto const target{entry_folder(Scenario, made.number)};
	auto const fail = [&target, &Error](std::string Message) {
		std::error_code ignored;
		fs::remove_all(target, ignored);
		Error = std::move(Message);
		return 0;
	};
	for (auto const &name : names)
	{
		if (false == safe_name(name) || std::ranges::find(made.files, name) != made.files.end())
			continue;
		if (present(Folder / name) && false == copy_into(Folder / name, target / kAfter / name))
			return fail(say("can't copy \"{}\" into the journal", name));
		if (auto const base{history_folder(Scenario) / kBase / name}; false == seen_in(versions, name) && present(base) && false == copy_into(base, target / kBefore / name))
			return fail(say("can't keep the previous content of \"{}\" in the journal", name));
		made.files.emplace_back(name);
	}
	if (made.files.empty())
		return 0;
	if (false == write_text(target / kEntryFile, entry_text(made)))
		return fail(STR("can't write the entry of the journal"));
	// what waited is in the version now, with its content from before
	std::error_code error;
	fs::remove(history_folder(Scenario) / kWaitingFile, error);
	for (auto const &name : made.files)
		fs::remove(history_folder(Scenario) / kBase / name, error);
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
		// a name the code page can't hold isn't the name of an entry: string() would throw on it on Windows
		int number{0};
		try
		{
			number = entry_number(item->path().filename().string());
		}
		catch (std::exception const &)
		{
			continue;
		}
		if (number == 0)
			continue;
		if (auto read{read_entry(item->path(), number)}; read.has_value())
			result.emplace_back(std::move(*read));
	}
	std::ranges::sort(result, [](entry const &A, entry const &B) { return A.number > B.number; });
	return result;
}

bool restore(std::filesystem::path const &Scenario, std::filesystem::path const &Folder, int const Number, std::string &Error)
{
	auto const list{ascending(Scenario)};
	if (std::ranges::none_of(list, [Number](entry const &Item) { return Item.number == Number; }))
	{
		Error = say("the journal has no entry #{}", Number);
		return false;
	}
	std::set<std::string> names;
	for (auto const &item : list)
		names.insert(item.files.begin(), item.files.end());
	std::vector<std::pair<std::string, fs::path>> plan;
	std::vector<std::string> touched;
	for (auto const &name : names)
	{
		if (auto const source{kept_state(Scenario, list, Number, name)}; source.has_value() && safe_name(name))
		{
			plan.emplace_back(name, *source);
			touched.emplace_back(name);
		}
	}
	if (plan.empty())
	{
		Error = say("the journal keeps no file of entry #{}", Number);
		return false;
	}
	// the state left now is kept first, whatever made it, the files waiting for a version with it. a state which couldn't be kept
	// isn't overwritten: nothing is brought back then
	if (std::string kept; record(Scenario, Folder, say("the state before going back to #{}", Number), touched, kept) == 0)
	{
		Error = kept.empty() ? say("the journal keeps no file of entry #{}", Number) : kept;
		return false;
	}
	for (auto const &[name, source] : plan)
	{
		if (false == copy_into(source, Folder / name))
		{
			Error = say("can't bring back \"{}\"", name);
			return false;
		}
	}
	// the files are back already: an entry of it which couldn't be written is told in the log, the step itself is done
	if (std::string after; record(Scenario, Folder, say("back to the state of #{}", Number), touched, after) == 0 && false == after.empty())
		WriteLog(std::format("Editor: the journal has no entry of going back to #{}: {}", Number, after), logtype::generic);
	return true;
}

std::vector<change_count> compare(std::string_view Old, std::string_view New)
{
	auto const before{by_key(Old)};
	auto const after{by_key(New)};
	std::map<std::string, change_count> counts;
	auto const count = [&counts, &before, &after](std::string const &Key, std::pair<char const *, bool> const &Kind) {
		auto &total{counts[Kind.first]};
		total.kind = Kind.first;
		auto const old{before.contents.find(Key)};
		auto const now{after.contents.find(Key)};
		count_key(total, old == before.contents.end() ? nullptr : &old->second, now == after.contents.end() ? nullptr : &now->second, Kind.second);
	};
	for (auto const &[key, kind] : after.kinds)
		count(key, kind);
	for (auto const &[key, kind] : before.kinds)
	{
		if (false == after.kinds.contains(key))
			count(key, kind);
	}
	std::vector<change_count> result;
	for (auto &[kind, total] : counts)
		result.emplace_back(std::move(total));
	return in_order(std::move(result));
}

std::vector<change_count> changes_since_version(std::filesystem::path const &Scenario, std::filesystem::path const &Folder)
{
	auto const list{ascending(Scenario)};
	std::vector<change_count> total;
	for (auto const &name : waiting(Scenario))
	{
		auto const now{read_text(Folder / name).value_or(std::string{})};
		auto last{kept_state(Scenario, list, INT_MAX, name)};
		if (false == last.has_value())
			last = history_folder(Scenario) / kBase / name;
		add_counts(total, compare(read_text(*last).value_or(std::string{}), now));
	}
	return in_order(std::move(total));
}

std::string describe(std::span<change_count const> Counts)
{
	std::string text;
	for (auto const &count : Counts)
	{
		std::string parts;
		auto const part = [&parts](std::string const &Part) { parts += (parts.empty() ? "" : ", ") + Part; };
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

std::vector<std::filesystem::path> owned_files(std::filesystem::path const &Scenario)
{
	std::vector<fs::path> result;
	if (present(Scenario))
		result.emplace_back(Scenario);
	auto const backup{Scenario.filename().string() + ".bak"};
	auto const parent{Scenario.has_parent_path() ? Scenario.parent_path() : fs::path{"."}};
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
	for (auto const &extra : {notes_file(Scenario), history_folder(Scenario)})
	{
		if (present(extra))
			result.emplace_back(extra);
	}
	return result;
}

} // namespace scenery_journal
