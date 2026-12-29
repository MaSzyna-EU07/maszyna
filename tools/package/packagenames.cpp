/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagenames.h"

#include <algorithm>
#include <charconv>
#include <deque>
#include <exception>
#include <set>
#include <utility>

#include "tools/package/packagedocument.h"
#include "tools/package/packageprefabs.h"
#include "world/worldsource.h"
#include "world/worldsourcepaths.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"

namespace package_tool {

namespace {

namespace fs = std::filesystem;
using world_source_record::Lowered;

constexpr std::string_view separators{" \t\r\n;"};

// the words of a text one by one, the comments passed over: as the parser of the game splits it, without putting the words together
class Words {
public:
	explicit Words(std::string_view const text) : m_text{text} {}

	// the next word, empty at the end of the text
	std::string_view Next() {
		skip();
		m_begin = m_at;
		if (m_at == m_text.size())
			return {};
		if (m_text[m_at] == '"') {
			auto const close{m_text.find('"', m_at + 1)};
			m_at = close == std::string_view::npos ? m_text.size() : close + 1;
			return m_text.substr(m_begin + 1, m_at - m_begin - (close == std::string_view::npos ? 1 : 2));
		}
		while (m_at < m_text.size() && separators.find(m_text[m_at]) == std::string_view::npos && false == comment())
			++m_at;
		return m_text.substr(m_begin, m_at - m_begin);
	}
	// past the end word, looked for as text: for the long lists of numbers
	void SkipTo(std::string_view const word) {
		auto const found{m_text.find(word, m_at)};
		m_at = found == std::string_view::npos ? m_text.size() : found + word.size();
	}
	// the line of the word given last, from 1
	std::size_t Line() {
		m_line += static_cast<std::size_t>(std::count(m_text.begin() + static_cast<std::ptrdiff_t>(m_counted), m_text.begin() + static_cast<std::ptrdiff_t>(m_begin), '\n'));
		m_counted = m_begin;
		return m_line;
	}
	// where the word given last begins
	std::size_t Begin() const { return m_begin; }

private:
	std::string_view m_text;
	std::size_t m_at{0};
	std::size_t m_begin{0};
	std::size_t m_counted{0};
	std::size_t m_line{1};

	bool comment() const { return m_text[m_at] == '/' && m_at + 1 < m_text.size() && (m_text[m_at + 1] == '/' || m_text[m_at + 1] == '*'); }
	void skip() {
		while (m_at < m_text.size()) {
			if (separators.find(m_text[m_at]) != std::string_view::npos)
				++m_at;
			else if (comment()) {
				auto const line{m_text[m_at + 1] == '/'};
				auto const close{m_text.find(line ? "\n" : "*/", m_at + 2)};
				auto const after{line ? 1 : 2};
				m_at = close == std::string_view::npos ? m_text.size() : close + after;
			}
			else
				return;
		}
	}
};

void readNode(Words &words, FileNames &names) {
	words.Next();
	words.Next();
	std::string name{words.Next()};
	auto const line{words.Line()};
	auto const kind{Lowered(words.Next())};
	if (false == name.empty() && Lowered(name) != "none")
		names.defined.emplace_back(std::move(name), kind, line);
	auto const end{world_source_prefab::NodeEnd(kind)};
	if (kind.starts_with("triangle") || kind.starts_with("line")) {
		words.SkipTo(end);
		return;
	}
	if (end.empty())
		return;
	auto word{words.Next()};
	while (false == word.empty()) {
		auto const lower{Lowered(word)};
		if (lower == end)
			return;
		// a track names its circuit, which is there by that
		if (lower == "isolated" && kind == "track") {
			std::string circuit{words.Next()};
			names.defined.emplace_back(std::move(circuit), "isolated circuit", words.Line());
		}
		word = words.Next();
	}
}

std::string slashed(std::string_view const file) {
	std::string path{file};
	std::ranges::replace(path, '\\', '/');
	return path;
}

// the word with the values of the parameters in place of its (pN)
std::string withValues(std::string const &word, std::vector<std::string> const &values) {
	auto place{word.find("(p")};
	if (place == std::string::npos)
		return word;
	std::string result;
	std::size_t from{0};
	for (; place != std::string::npos; place = word.find("(p", place + 1)) {
		std::size_t number{0};
		auto const close{word.find(')', place)};
		if (close == std::string::npos || std::from_chars(word.data() + place + 2, word.data() + close, number).ptr != word.data() + close || number == 0)
			continue;
		result.append(word, from, place - from);
		// the parser puts none for a value which isn't given
		result += number <= values.size() ? values[number - 1] : std::string{"none"};
		from = close + 1;
	}
	return result.append(word, from);
}

std::string shownText(std::string bytes) {
	return IsDataUtf8(bytes) ? std::move(bytes) : Cp1250ToUtf8(bytes);
}

// the text of a file of the folder of the sceneries: the file as it is, the stored one, the definition of a template
std::optional<std::string> readText(fs::path const &folder, std::string const &file, bool &unread) {
	// the name is one an include gives: it leads to a file of the sceneries or to none, as for the game
	auto const path{world_source_paths::In(folder, file)};
	if (false == path.has_value())
		return std::nullopt;
	std::string bytes;
	if (world_source::ReadBytes(path->generic_string(), bytes))
		return shownText(std::move(bytes));
	std::error_code error;
	// there, and not read: what it defines isn't known
	unread = fs::exists(*path, error);
	if (false == fs::exists(folder / "source", error))
		return std::nullopt;
	if (auto const stored{folder / "source" / "files" / (file + ".eu07")}; fs::exists(stored, error)) {
		if (world_source::ReadStoredFile(stored.string(), bytes))
			return shownText(std::move(bytes));
		unread = true;
	}
	// a map which is there as its package alone
	for (auto const &package : world_source::PackageFolders((folder / "").generic_string(), path->generic_string())) {
		world_source::package read;
		if (false == world_source::ReadPackage(package, read).empty()) {
			unread = true;
			continue;
		}
		std::string all;
		for (auto const &run : read.runs)
			all += run.text;
		return shownText(std::move(all));
	}
	if (auto const info{FindTemplate(folder, file)}; info.definition.has_value())
		return shownText(world_source_prefab_records::TextOf(*info.definition));
	unread = unread || world_source_prefab::Noted(file).has_value();
	return std::nullopt;
}

// the text of the file; none where there is none, or where it can't be read, which unread tells then
std::optional<std::string> textOf(fs::path const &folder, std::string const &file, bool &unread) {
	// the game's functions take the paths in the code page of the system: a name of other characters throws
	try {
		return readText(folder, file, unread);
	}
	catch (std::exception const &) {
		unread = true;
		return std::nullopt;
	}
}

// the files of a folder of sceneries read for their names, each once
class Files {
public:
	explicit Files(fs::path folder) : m_folder{std::move(folder)} {}

	// what the file defines and includes; nullptr where it can't be read
	FileNames const *Names(std::string const &file) {
		auto const [found, added]{m_names.try_emplace(Lowered(file))};
		if (added) {
			auto unread{false};
			if (auto const text{textOf(m_folder, file, unread)}; text.has_value())
				found->second = ReadNames(*text);
			else
				m_unread = m_unread || unread;
		}
		return found->second.has_value() ? &*found->second : nullptr;
	}
	fs::path const &Folder() const { return m_folder; }
	// whether a file which is there couldn't be read
	bool Unread() const { return m_unread; }

private:
	fs::path m_folder;
	bool m_unread{false};
	std::unordered_map<std::string, std::optional<FileNames>, transparent_string_hash, std::equal_to<>> m_names;
};

// the scenarios of the folder: *.scn, and those stored alone
std::vector<std::string> scenariosOf(fs::path const &folder) {
	std::set<std::string, std::less<>> found;
	std::error_code error;
	for (fs::directory_iterator entry{folder, error}, end; false == static_cast<bool>(error) && entry != end; entry.increment(error)) {
		if (Lowered(PathText(entry->path().extension())) == ".scn")
			found.insert(PathText(entry->path().filename()));
	}
	for (fs::directory_iterator entry{folder / "source" / "files", error}, end; false == static_cast<bool>(error) && entry != end; entry.increment(error)) {
		if (auto const name{PathText(entry->path().filename())}; Lowered(name).ends_with(".scn.eu07"))
			found.insert(name.substr(0, name.size() - 5));
	}
	return {found.begin(), found.end()};
}

bool includes(FileNames const *const names, std::string const &lowerFile) {
	return names != nullptr && std::ranges::any_of(names->included, [&lowerFile](FileNames::Included const &each) { return Lowered(slashed(each.file)) == lowerFile; });
}

// the scenarios which include the file, or a file of theirs which does
std::vector<std::string> scenariosWith(Files &files, std::string const &file, std::stop_token const &stop) {
	auto const lower{Lowered(file)};
	if (lower.ends_with(".scn"))
		return {file};
	auto const all{scenariosOf(files.Folder())};
	std::vector<std::string> found;
	for (auto const &scenario : all) {
		if (stop.stop_requested())
			return {};
		if (includes(files.Names(scenario), lower))
			found.push_back(scenario);
	}
	if (false == found.empty())
		return found;
	auto const inOne{[&files, &lower, &stop](FileNames::Included const &each) { return false == stop.stop_requested() && includes(files.Names(slashed(each.file)), lower); }};
	for (auto const &scenario : all) {
		if (auto const *const names{files.Names(scenario)}; names != nullptr && std::ranges::any_of(names->included, inOne))
			found.push_back(scenario);
	}
	return found;
}

// whether the events of one name are joined, as the settings of the scenario say
void readConfig(Words &words, FileNames &names) {
	auto each{words.Next()};
	while (false == each.empty() && Lowered(each) != "endconfig") {
		if (Lowered(each) == "joinduplicatedevents")
			names.joinsEvents = words.Next() != "0";
		each = words.Next();
	}
}

} // namespace

FileNames ReadNames(std::string_view const text) {
	FileNames names;
	Words words{text};
	auto const skipTo{[&words](std::string_view const end) {
		for (auto word{words.Next()}; false == word.empty() && Lowered(word) != end;)
			word = words.Next();
	}};
	auto word{words.Next()};
	while (false == word.empty()) {
		auto const keyword{Lowered(word)};
		if (keyword == "node")
			readNode(words, names);
		else if (keyword == "event" || keyword == "isolated") {
			auto const event{keyword == "event"};
			std::string name{words.Next()};
			names.defined.emplace_back(std::move(name), event ? "event" : "isolated circuit", words.Line());
			skipTo(event ? "endevent" : "endisolated");
		}
		else if (keyword == "config")
			readConfig(words, names);
		else if (keyword == "include") {
			auto &included{names.included.emplace_back(std::string{words.Next()})};
			for (auto each{words.Next()}; false == each.empty() && Lowered(each) != "end"; each = words.Next())
				included.parameters.emplace_back(each);
		}
		word = words.Next();
	}
	return names;
}

SceneryNames::Name const *SceneryNames::Find(std::string_view const name) const {
	auto const found{m_names.find(Lowered(name))};
	return found == m_names.end() ? nullptr : &found->second;
}

SceneryNames ReadSceneryNames(fs::path const &folder, std::string const &file, std::stop_token const &stop) {
	SceneryNames result;
	Files files{folder};
	result.m_scenarios = scenariosWith(files, slashed(file), stop);
	// a file with the values it is included with, once whichever scenario includes it
	std::set<std::pair<std::string, std::vector<std::string>>> seen;
	std::set<std::string, std::less<>> read;
	std::deque<std::pair<std::string, std::vector<std::string>>> waiting;
	for (auto const &scenario : result.m_scenarios)
		waiting.emplace_back(scenario, std::vector<std::string>{});
	while (false == waiting.empty() && false == stop.stop_requested()) {
		auto const [name, values]{std::move(waiting.front())};
		waiting.pop_front();
		if (false == seen.emplace(Lowered(name), values).second)
			continue;
		auto const *const names{files.Names(name)};
		// a file which isn't there defines nothing for the game either
		if (names == nullptr)
			continue;
		if (read.insert(Lowered(name)).second)
			result.m_files.push_back(name);
		result.m_joinsEvents = result.m_joinsEvents || names->joinsEvents;
		for (auto const &each : names->defined) {
			auto written{withValues(each.name, values)};
			auto &known{result.m_names[Lowered(written)]};
			if (known.name.empty())
				known.name = std::move(written);
			known.places.emplace_back(each.kind, name, each.line);
		}
		for (auto const &each : names->included) {
			std::vector<std::string> given;
			given.reserve(each.parameters.size());
			for (auto const &value : each.parameters)
				given.push_back(withValues(value, values));
			waiting.emplace_back(slashed(withValues(each.file, values)), std::move(given));
		}
	}
	result.m_incomplete = files.Unread();
	return result;
}

fs::path SceneryFolderOfFile(fs::path const &file) {
	auto folder{file.parent_path()};
	while (folder.has_relative_path() && folder != folder.parent_path()) {
		if (folder.filename() == "source")
			return folder.parent_path();
		if (Lowered(PathText(folder.filename())) == "scenery")
			return folder;
		folder = folder.parent_path();
	}
	return {};
}

std::vector<NameUse> FindNameUses(fs::path const &folder, std::vector<std::string> const &files, std::string_view const name, std::size_t const most, std::stop_token const &stop) {
	std::vector<NameUse> uses;
	auto const wanted{Lowered(name)};
	for (auto const &file : files) {
		if (stop.stop_requested() || uses.size() >= most)
			break;
		auto unread{false};
		auto const text{textOf(folder, file, unread)};
		if (false == text.has_value())
			continue;
		Words words{*text};
		std::string before;
		auto word{words.Next()};
		while (false == word.empty() && uses.size() < most) {
			auto lower{Lowered(word)};
			// not where an event of the name is defined, and a line once
			if (lower == wanted && before != "event" && (uses.empty() || uses.back().file != file || uses.back().line != words.Line())) {
				auto const begin{words.Begin()};
				auto const lineBegin{begin == 0 ? std::string::npos : text->rfind('\n', begin - 1)};
				auto const from{lineBegin == std::string::npos ? 0 : lineBegin + 1};
				auto line{text->substr(from, std::min(text->find('\n', begin), text->size()) - from)};
				std::erase(line, '\r');
				uses.emplace_back(file, words.Line(), std::move(line));
			}
			before = std::move(lower);
			word = words.Next();
		}
	}
	return uses;
}

} // namespace package_tool
