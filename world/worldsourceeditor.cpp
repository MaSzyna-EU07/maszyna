/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourceeditor.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <format>
#include <fstream>
#include <iterator>
#include <optional>
#include <system_error>

#include "utilities/utilities.h"
#include "world/scenarioindex.h"
#include "world/worldsourcepatch.h"

namespace world_source_editor {

namespace {

constexpr std::string_view runMark{"//$x "};

// the runs of a file of a map: the first and the last of its first group, one after another in the package
struct Group {
	std::size_t first{0};
	std::size_t last{0};
	// the file has runs after the group too: the scenario includes it at another place as well
	bool repeated{false};
};

std::optional<Group> groupOf(world_source::package const &package, std::string_view const layer) {
	auto const &runs{package.runs};
	auto const first{std::ranges::find(runs, layer, &world_source::run::layer)};
	if (first == runs.end())
		return std::nullopt;
	Group result;
	result.first = static_cast<std::size_t>(first - runs.begin());
	result.last = result.first;
	while (result.last + 1 < runs.size() && runs[result.last + 1].layer == layer)
		++result.last;
	result.repeated = std::ranges::any_of(runs.begin() + static_cast<std::ptrdiff_t>(result.last + 1), runs.end(), [layer](world_source::run const &run) { return run.layer == layer; });
	return result;
}

// the rotation the group leaves to what follows it: the one the run after it opens with (its first line, as the split writes the
// opening of a run), or none
std::string_view tailOf(world_source::package const &package, Group const &group) {
	if (group.last + 1 >= package.runs.size())
		return {};
	std::string_view const text{package.runs[group.last + 1].text};
	auto const end{text.find('\n')};
	return text.starts_with("rotate ") && end != std::string_view::npos ? text.substr(0, end + 1) : std::string_view{};
}

// the texts of the runs in the text of a file of a map, as its mark lines split it, each after the number of its run. returns the
// empty string on success, the reason otherwise
std::string partsOf(std::string_view const text, std::string_view const layer, std::vector<std::pair<std::size_t, std::string_view>> &parts) {
	if (false == text.starts_with(runMark))
		return "it doesn't start with the mark of a run";
	auto const nextMark{std::format("\n{}", runMark)};
	std::size_t at{0};
	while (at < text.size()) {
		auto const lineEnd{text.find('\n', at)};
		if (lineEnd == std::string_view::npos)
			return "a mark of a run ends the text";
		auto line{text.substr(at, lineEnd - at)};
		if (line.ends_with('\r'))
			line.remove_suffix(1);
		auto next{text.find(nextMark, lineEnd)};
		next = next == std::string_view::npos ? text.size() : next + 1;
		auto const fields{line.substr(runMark.size())};
		std::size_t number{0};
		auto const [end, error]{std::from_chars(fields.data(), fields.data() + fields.size(), number)};
		if (error != std::errc{} || fields.substr(static_cast<std::size_t>(end - fields.data())) != std::format(" {}", layer))
			return std::format(R"(its mark line "{}" isn't one of the file)", line);
		parts.emplace_back(number, text.substr(lineEnd + 1, next - lineEnd - 1));
		at = next;
	}
	return {};
}

std::string relative(std::string const &sceneryFolder, std::string const &name) {
	return name.starts_with(sceneryFolder) ? name.substr(sceneryFolder.size()) : name;
}

// the name lowered and with forward slashes, as a file of the scenery is the same whatever its case on Windows
std::string folded(std::string_view const name) {
	std::string result{name};
	std::ranges::transform(result, result.begin(), [](char const character) { return character == '\\' ? '/' : static_cast<char>(std::tolower(static_cast<unsigned char>(character))); });
	return result;
}

std::string writeText(std::filesystem::path const &path, std::string_view const text) {
	std::error_code error;
	std::filesystem::create_directories(path.parent_path(), error);
	if (error || false == WriteFileWhole(path, text))
		return std::format(R"(the file "{}" can't be written)", path.generic_string());
	return {};
}

// the stored files the index lists, folded (folded()), into listed. returns the empty string on success, the reason otherwise
std::string readListed(std::filesystem::path const &file, std::set<std::string, std::less<>> &listed) {
	scenario_index::Index index;
	if (auto const failure{scenario_index::Read(file, index)}; false == failure.empty())
		return std::format("the index of a scenario can't be read: {}", failure);
	if (false == index.stored.has_value())
		return std::format(R"(the index "{}" was written before the indexes listed the stored files their scenarios read; compile the scenario again)", file.generic_string());
	for (auto const &name : *index.stored)
		listed.insert(folded(name));
	return {};
}

// the stored files the indexes of the scenarios in the folder (source/ of the folder of the sceneries) list, folded, into listed.
// returns the empty string on success, the reason otherwise
std::string listedStoredFiles(std::filesystem::path const &source, std::set<std::string, std::less<>> &listed) {
	std::error_code error;
	std::filesystem::recursive_directory_iterator entry{source, error};
	std::string failure;
	while (failure.empty() && false == static_cast<bool>(error) && entry != std::filesystem::recursive_directory_iterator{}) {
		auto const name{entry->path().filename().string()};
		if (entry->is_directory(error)) {
			// the packages and the stored files hold no index
			if (name.ends_with(".eu07") || entry->path() == source / "files")
				entry.disable_recursion_pending();
		}
		else if (name.ends_with(".scenario.eu07"))
			failure = readListed(entry->path(), listed);
		entry.increment(error);
	}
	if (false == failure.empty())
		return failure;
	if (error && error != std::errc::no_such_file_or_directory)
		return std::format(R"(the folder "{}" can't be read: {})", source.generic_string(), error.message());
	return {};
}

} // namespace

std::string LayerText(world_source::package const &package, std::string_view const layer) {
	auto const group{groupOf(package, layer)};
	if (false == group.has_value())
		return {};
	std::string text;
	for (auto index{group->first}; index <= group->last; ++index)
		text += std::format("{}{} {}\n{}", runMark, index, layer, package.runs[index].text);
	text += tailOf(package, *group);
	return text;
}

std::string SetLayerText(world_source::package &package, std::string_view const layer, std::string_view const text, std::set<std::pair<bool, std::uint64_t>> &changed) {
	auto const group{groupOf(package, layer)};
	if (false == group.has_value())
		return "the package holds no run of the file";
	std::vector<std::pair<std::size_t, std::string_view>> parts;
	if (auto const failure{partsOf(text, layer, parts)}; false == failure.empty())
		return std::format("the text of the file can't be taken: {}", failure);
	auto const runs{group->last - group->first + 1};
	if (parts.size() != runs)
		return "the text of the file doesn't hold the runs of the package";
	for (std::size_t index = 0; index < runs; ++index) {
		if (parts[index].first != group->first + index)
			return "the text of the file doesn't hold the runs of the package in their order";
	}
	// the rotation the file leaves goes, if it's at the end; what the editor added after it stays with it, at the end of the last run, read
	// with the rotation the editor placed it with
	if (auto const tail{tailOf(package, *group)}; parts.back().second.ends_with(tail))
		parts.back().second.remove_suffix(tail.size());
	for (std::size_t index = 0; index < runs; ++index) {
		auto &run{package.runs[group->first + index]};
		if (run.text == parts[index].second)
			continue;
		run.text = parts[index].second;
		changed.emplace(run.surroundings, run.region);
	}
	return {};
}

std::vector<std::pair<std::string, std::string>> ExportLayers(world_source::package const &package) {
	std::vector<std::pair<std::string, std::string>> result;
	for (auto const &layer : package.layers) {
		auto const group{groupOf(package, layer)};
		if (false == group.has_value())
			continue;
		std::string text;
		for (auto index{group->first}; index <= group->last; ++index)
			text += package.runs[index].text;
		text += tailOf(package, *group);
		result.emplace_back(layer, std::move(text));
	}
	return result;
}

std::size_t MapStore::holder(std::string_view const name) const {
	auto const found{m_layers.find(name)};
	return found == m_layers.end() ? m_packages.size() : found->second;
}

std::string MapStore::Open(std::string const &sceneryFolder, std::string_view const scenarioText) {
	m_sceneryFolder = sceneryFolder;
	m_packages.clear();
	m_layers.clear();
	m_repeated.clear();
	{
		std::scoped_lock const lock{m_textsLock};
		m_texts.clear();
	}
	std::string error;
	auto const folders{world_source_patch::ScenarioPackages(sceneryFolder, scenarioText, error)};
	std::string report;
	if (false == error.empty())
		report = std::format("the packages of the scenario can't all be listed: {}; ", error);
	for (auto const &folder : folders) {
		if (world_source::package header; false == world_source::read_header(folder, header) || false == world_source::Standalone(header))
			continue;
		Held held{folder, {}};
		if (auto const failure{world_source::ReadPackage(folder, held.package)}; false == failure.empty()) {
			report += std::format(R"(the package "{}" can't be read: {}; )", folder, failure);
			continue;
		}
		auto const place{m_packages.size()};
		for (auto const &layer : held.package.layers) {
			auto const name{relative(sceneryFolder, layer)};
			auto const added{m_layers.try_emplace(name, place).second};
			auto const group{groupOf(held.package, layer)};
			if (false == added || (group.has_value() && group->repeated)) {
				// included at more than one place: read as the first, which is the same text, and not saved
				m_repeated.insert(name);
			}
		}
		m_packages.push_back(std::move(held));
	}
	return std::format("{}{} packages hold {} files of maps whose files aren't there, {} of them included at more than one place", report, m_packages.size(), m_layers.size(), m_repeated.size());
}

std::shared_ptr<std::string const> MapStore::Text(std::string const &name) const {
	auto const place{holder(name)};
	if (place >= m_packages.size())
		return nullptr;
	std::scoped_lock const lock{m_textsLock};
	auto &text{m_texts[name]};
	if (text == nullptr)
		text = std::make_shared<std::string const>(LayerText(m_packages[place].package, m_sceneryFolder + name));
	return text;
}

std::string MapStore::Write(std::vector<std::pair<std::string, std::string>> const &texts, std::vector<std::string> &written) {
	// the packages with the texts taken, checked whole before any is written
	std::map<std::size_t, std::pair<world_source::package, std::set<std::pair<bool, std::uint64_t>>>> edited;
	for (auto const &[name, text] : texts) {
		auto const place{holder(name)};
		if (place >= m_packages.size())
			return std::format(R"(no package holds "{}")", name);
		if (m_repeated.contains(name))
			return std::format(R"("{}": the file is held by the packages at more than one place)", name);
		auto const layer{m_sceneryFolder + name};
		if (text == LayerText(m_packages[place].package, layer))
			continue;
		auto [entry, added]{edited.try_emplace(place)};
		if (added)
			entry->second.first = m_packages[place].package;
		auto &[package, changed]{entry->second};
		if (auto const failure{SetLayerText(package, layer, text, changed)}; false == failure.empty())
			return std::format(R"("{}": {})", name, failure);
		// the stamp of the file is now that of its text as the editor saved it: the files the package was made of, should they come back,
		// aren't taken for its source
		if (auto const file{std::ranges::find(package.files, layer)}; file != package.files.end() && package.stamps.size() == package.files.size())
			package.stamps[static_cast<std::size_t>(file - package.files.begin())] = {text.size(), 0, world_logic_cache::text_hash(text)};
	}
	for (auto &[place, entry] : edited) {
		auto &[package, changed]{entry};
		if (changed.empty())
			continue;
		package.source = world_logic_cache::source_hash(package.files, package.stamps, world_source::MapSettings());
		// made of no run of a tape: never taken over by a split (earlier_package())
		package.key = 0;
		package.taken = false;
		auto const &folder{m_packages[place].folder};
		if (auto const failure{world_source::write(folder, package, nullptr, &changed)}; false == failure.empty())
			return std::format(R"(the package "{}" can't be written: {})", folder, failure);
		m_packages[place].package = std::move(package);
		written.push_back(folder);
	}
	// the texts made anew from the packages as they are now
	std::scoped_lock const lock{m_textsLock};
	m_texts.clear();
	return {};
}

std::string MapStore::CheckScenario(std::string_view const text) const {
	auto const scenario{world_source::LfLineEnds(text)};
	for (auto const &[folder, package] : m_packages) {
		if (scenario.find(world_source::LfLineEnds(package.stands_for)) == std::string::npos)
			return std::format(R"(the includes the package "{}" stands for were changed in the scenario file, and only the package holds their maps)", folder);
	}
	return {};
}

void MapStore::NoteStored(std::string const &name) {
	std::scoped_lock const lock{m_storedLock};
	m_stored.insert(name);
}

std::string MapStore::Export(std::string const &scenario, std::filesystem::path const &target, std::size_t &files) const {
	files = 0;
	std::string bytes;
	{
		std::ifstream input{FileOnDisk(m_sceneryFolder + scenario), std::ios_base::binary};
		bytes.assign(std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{});
		if (false == input.is_open() || input.bad())
			return std::format(R"(the scenario file "{}" can't be read)", scenario);
	}
	if (auto const failure{writeText(target / scenario, bytes)}; false == failure.empty())
		return failure;
	++files;
	for (auto const &[folder, package] : m_packages) {
		for (auto const &[layer, text] : ExportLayers(package)) {
			if (auto const failure{writeText(target / relative(m_sceneryFolder, layer), text)}; false == failure.empty())
				return failure;
			++files;
		}
	}
	std::set<std::string, std::less<>> stored;
	{
		std::scoped_lock const lock{m_storedLock};
		stored = m_stored;
	}
	for (auto const &name : stored) {
		if (false == world_source::ReadStoredFile(FileOnDisk(world_source::StoredFileName(m_sceneryFolder, m_sceneryFolder + name)), bytes))
			return std::format(R"(the stored file of "{}" can't be read)", name);
		if (auto const failure{writeText(target / relative(m_sceneryFolder, name), bytes)}; false == failure.empty())
			return failure;
		++files;
	}
	return {};
}

std::string UnreadStoredFiles(std::string const &sceneryFolder, std::vector<std::filesystem::path> &unread) {
	unread.clear();
	std::filesystem::path const source{sceneryFolder + "source"};
	std::set<std::string, std::less<>> listed;
	if (auto const failure{listedStoredFiles(source, listed)}; false == failure.empty())
		return failure;
	auto const files{source / "files"};
	constexpr std::string_view extension{".eu07"};
	std::error_code error;
	std::filesystem::recursive_directory_iterator entry{files, error};
	while (false == static_cast<bool>(error) && entry != std::filesystem::recursive_directory_iterator{}) {
		if (auto const name{entry->path().lexically_relative(files).generic_string()}; name.ends_with(extension) && entry->is_regular_file(error) && false == listed.contains(folded(std::string_view{name}.substr(0, name.size() - extension.size()))))
			unread.push_back(entry->path());
		entry.increment(error);
	}
	if (error && error != std::errc::no_such_file_or_directory)
		return std::format(R"(the folder "{}" can't be read: {})", files.generic_string(), error.message());
	return {};
}

std::string PruneStoredFiles(std::string const &sceneryFolder, std::size_t &removed) {
	removed = 0;
	std::vector<std::filesystem::path> unread;
	if (auto const failure{UnreadStoredFiles(sceneryFolder, unread)}; false == failure.empty())
		return failure;
	for (auto const &file : unread) {
		if (std::error_code error; false == std::filesystem::remove(file, error) && error)
			return std::format(R"(the stored file "{}" can't be removed: {})", file.generic_string(), error.message());
		++removed;
	}
	return {};
}

} // namespace world_source_editor
