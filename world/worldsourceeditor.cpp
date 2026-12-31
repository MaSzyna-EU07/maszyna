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
#include <limits>
#include <optional>
#include <system_error>

#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/scenarioindex.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcepatch.h"
#include "world/worldsourcepaths.h"
#include "world/worldsourceprefab.h"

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

// the text of a file of the sceneries (its name in their folder, as a package or a record gives it) into the folder of an export, in that
// folder alone
std::string exportText(std::filesystem::path const &target, std::string const &name, std::string_view const text) {
	auto const path{world_source_paths::In(target, name)};
	if (false == path.has_value())
		return std::format(R"(the file "{}" isn't written, its name leads out of the folder of the export)", name);
	return writeText(*path, text);
}

// what the indexes of the scenarios of the folder of the sceneries list, folded (folded()), and the folders of the packages beside them
struct Listing {
	std::set<std::string, std::less<>> stored;
	std::set<std::string, std::less<>> held;
	std::vector<std::filesystem::path> packages;
};

// the stored files and the files of the maps the index lists, into listing. returns the empty string on success, the reason otherwise
std::string readListed(std::filesystem::path const &file, Listing &listing) {
	scenario_index::Index index;
	if (auto const failure{scenario_index::Read(file, index)}; false == failure.empty())
		return std::format("the index of a scenario can't be read: {}", failure);
	if (false == index.stored.has_value())
		return std::format(R"(the index "{}" was written before the indexes listed the stored files their scenarios read; compile the scenario again)", file.generic_string());
	for (auto const &name : *index.stored)
		listing.stored.insert(folded(name));
	for (auto const &name : index.held)
		listing.held.insert(folded(name));
	return {};
}

// the indexes of the scenarios in the folder (source/ of the folder of the sceneries) and its packages, into listing. returns the
// empty string on success, the reason otherwise
std::string listStoredFiles(std::filesystem::path const &source, Listing &listing) {
	std::error_code error;
	std::filesystem::recursive_directory_iterator entry{source, error};
	std::string failure;
	while (failure.empty() && false == static_cast<bool>(error) && entry != std::filesystem::recursive_directory_iterator{}) {
		auto const name{entry->path().filename().string()};
		if (entry->is_directory(error)) {
			// the packages and the stored files hold no index
			if (name.ends_with(".eu07"))
				listing.packages.push_back(entry->path());
			if (name.ends_with(".eu07") || entry->path() == source / "files")
				entry.disable_recursion_pending();
		}
		else if (name.ends_with(".scenario.eu07"))
			failure = readListed(entry->path(), listing);
		entry.increment(error);
	}
	if (false == failure.empty())
		return failure;
	if (error && error != std::errc::no_such_file_or_directory)
		return std::format(R"(the folder "{}" can't be read: {})", source.generic_string(), error.message());
	return {};
}

// why the stored files can't be told by the indexes: a package whose files of the maps no index holds (its scenario compiled, but its
// index not written), whose stored files would be taken for unread. empty if they can
std::string unlistedPackage(std::string const &sceneryFolder, Listing const &listing) {
	for (auto const &folder : listing.packages) {
		world_source::package header;
		if (false == world_source::read_header(folder.string(), header))
			continue;
		for (auto const &file : header.files) {
			if (false == listing.held.contains(folded(relative(sceneryFolder, file))))
				return std::format(R"(no index of a scenario holds the file "{}" of the package "{}"; compile its scenario again)", file, folder.generic_string());
		}
	}
	return {};
}

constexpr std::string_view packageFile{"package.eu07"};
// the place of a snapshot of no package (the stored scenario, MapStore::writeScenario())
constexpr std::size_t noPackage{std::numeric_limits<std::size_t>::max()};

// the copy of the package file of the package in the folder: beside the folder, outside of it (<folder>.bak), so that a repository
// which keeps the folders of the packages whole doesn't take it along (File / Repository)
std::filesystem::path backupName(std::filesystem::path folder) {
	if (folder.filename().empty())
		folder = folder.parent_path();
	folder += ".bak";
	return folder;
}

// the bytes of the file; none if it isn't there
std::optional<std::string> readBytes(std::filesystem::path const &path) {
	std::ifstream input{path, std::ios_base::binary};
	if (false == input.is_open())
		return std::nullopt;
	std::string bytes{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}};
	if (input.bad())
		return std::nullopt;
	return bytes;
}

// the file back with the bytes it had (readBytes()), through a file beside it renamed over it; removed if it wasn't there. returns
// the empty string on success, the reason of the failure otherwise
std::string putBytes(std::filesystem::path const &path, std::optional<std::string> const &bytes, RenameWait &wait) {
	std::error_code error;
	if (false == bytes.has_value()) {
		std::filesystem::remove(path, error);
	}
	else {
		// its folder too, where a write took it away
		std::error_code made;
		std::filesystem::create_directories(path.parent_path(), made);
		auto temporary{path};
		temporary += ".tmp";
		if (false == WriteFileWhole(temporary, *bytes))
			error = std::make_error_code(std::errc::io_error);
		else if (false == RenameHeld(temporary, path, error, wait)) {
			// not left beside the file
			std::error_code ignored;
			std::filesystem::remove(temporary, ignored);
		}
	}
	if (error)
		return std::format(R"("{}": {})", path.generic_string(), error.message());
	return {};
}

using FileBytes = std::vector<std::pair<std::filesystem::path, std::optional<std::string>>>;

// the bytes of the file into Files, none where it isn't there. returns the empty string on success, the reason otherwise: a file there
// which can't be read, or one of which it can't be told whether it is there, would be taken for one that isn't and removed by a take-back
std::string snapshotFile(std::filesystem::path const &path, FileBytes &files) {
	std::error_code error;
	auto const there{std::filesystem::exists(path, error)};
	if (error)
		return std::format(R"("{}": {})", path.generic_string(), error.message());
	if (false == there) {
		files.emplace_back(path, std::nullopt);
		return {};
	}
	auto bytes{readBytes(path)};
	if (false == bytes.has_value())
		return std::format(R"("{}" can't be read)", path.generic_string());
	files.emplace_back(path, std::move(bytes));
	return {};
}

// whether the file holds the bytes already (none: it isn't there), so that a take-back leaves it alone
bool holds(std::filesystem::path const &path, std::optional<std::string> const &bytes) {
	std::error_code error;
	auto const there{std::filesystem::exists(path, error)};
	if (error)
		return false;
	if (false == bytes.has_value())
		return false == there;
	return there && readBytes(path) == bytes;
}

// whether a save writes the package at the folder whole, into the newest version: its package file (of the version Was, none where it
// can't be read) or a file of a region the save doesn't change (Changed) is of an older version
bool olderPackage(std::filesystem::path const &folder, world_source::package const &package, std::optional<std::uint32_t> const was,
                  std::set<std::pair<bool, std::uint64_t>> const &changed) {
	if (false == was.has_value() || *was < world_source_binary::NewestVersion(world_source_binary::package_type))
		return true;
	return std::ranges::any_of(package.runs, [&folder, &changed](world_source::run const &run) {
		if (changed.contains({run.surroundings, run.region}))
			return false;
		std::filesystem::path const name{run.surroundings ? world_source::surroundings_file_name(run.region, true) : world_source::region_file_name(run.region, true)};
		auto const version{world_source_binary::FileHeaderVersion(folder / name, world_source_binary::region_type)};
		return false == version.has_value() || *version < world_source_binary::NewestVersion(world_source_binary::region_type);
	});
}

// the files of the folder (its package file is there already), their bytes into Files. returns the empty string on success, the reason
// otherwise: the folder can't be listed whole (a file left out would be taken for one the write made), or a file of it can't be read
std::string snapshotFolder(std::filesystem::path const &folder, FileBytes &files) {
	auto const made{files.front().first.lexically_normal()};
	std::error_code error;
	for (std::filesystem::recursive_directory_iterator entry{folder, error}; false == static_cast<bool>(error) && entry != std::filesystem::recursive_directory_iterator{}; entry.increment(error)) {
		std::error_code kind;
		if (entry->is_regular_file(kind) && entry->path().lexically_normal() != made) {
			if (auto failure{snapshotFile(entry->path(), files)}; false == failure.empty())
				return failure;
		}
		else if (kind)
			return std::format(R"("{}": {})", entry->path().generic_string(), kind.message());
	}
	if (error)
		return std::format(R"(the folder "{}" can't be listed: {})", folder.generic_string(), error.message());
	return {};
}

// removes the files of the folder which the snapshot (Files) doesn't hold: those a write made. returns the failures, each followed by
// "; "
std::string removeMade(std::filesystem::path const &folder, FileBytes const &files, RenameWait &wait) {
	std::set<std::filesystem::path> held;
	for (auto const &[path, bytes] : files)
		held.insert(path.lexically_normal());
	std::vector<std::filesystem::path> made;
	std::error_code error;
	for (std::filesystem::recursive_directory_iterator entry{folder, error}; false == static_cast<bool>(error) && entry != std::filesystem::recursive_directory_iterator{}; entry.increment(error)) {
		if (std::error_code kind; entry->is_regular_file(kind) && false == held.contains(entry->path().lexically_normal()))
			made.push_back(entry->path());
	}
	std::string failures;
	for (auto const &path : made) {
		if (auto const failure{putBytes(path, std::nullopt, wait)}; false == failure.empty())
			failures += failure + "; ";
	}
	return failures;
}

// the texts of the runs of the group as the editor saved them (texts) with the rotation the file leaves (tailOf()) taken out of the last
// one, where it ends the text the run had (the first line of it after the first one: a run turns only at its start). what the editor
// added after it, which it placed with that rotation, goes with the rotation ahead of it to the end of the last run of the logic of the
// file: the surroundings hold only the models nothing refers to. a file whose runs are all of the surroundings keeps it in its last run
void placeAdded(world_source::package const &package, Group const &group, std::vector<std::string> &texts) {
	auto const tail{tailOf(package, group)};
	auto &last{texts.back()};
	auto const firstLine{last.find('\n')};
	if (tail.empty() || firstLine == std::string::npos)
		return;
	auto const at{last.find(std::format("\n{}", tail), firstLine)};
	if (at == std::string::npos)
		return;
	auto const added{last.substr(at + 1 + tail.size())};
	if (added.empty()) {
		last.resize(at + 1);
		return;
	}
	auto logic{group.last + 1};
	while (logic > group.first && package.runs[logic - 1].surroundings)
		--logic;
	if (logic == group.first || logic == group.last + 1)
		return;
	last.resize(at + 1);
	texts[logic - 1 - group.first] += std::format("{}{}", tail, added);
}

// a stored scenario (world_source::StoreScenario()) is the scenario itself, which no index lists among the files read: it isn't
// unread, whatever the indexes say, those written before it too
bool storedScenario(std::filesystem::path const &file) {
	std::ifstream input{file, std::ios_base::binary};
	std::string head(world_source_binary::header_size, '\0');
	return input.read(head.data(), static_cast<std::streamsize>(head.size())).good() && world_source_binary::IsKind(head, world_source_binary::scenario_type);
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
	std::vector<std::string> texts;
	for (auto const &[run, part] : parts)
		texts.emplace_back(part);
	placeAdded(package, *group, texts);
	for (std::size_t index = 0; index < runs; ++index) {
		auto &run{package.runs[group->first + index]};
		if (run.text == texts[index])
			continue;
		run.text = std::move(texts[index]);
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
	m_scenario.clear();
	m_scenarioBackedUp = false;
	m_packages.clear();
	m_layers.clear();
	m_repeated.clear();
	m_backedUp.clear();
	m_lastWrite.clear();
	m_storedAs.reset();
	m_storedAsBefore.reset();
	m_scenarioModel.clear();
	m_scenarioModelBefore.clear();
	m_modelWaiting.reset();
	m_modelFile.clear();
	{
		std::scoped_lock const lock{m_storedLock};
		m_files.clear();
	}
	m_added.clear();
	{
		std::scoped_lock const lock{m_textsLock};
		m_texts.clear();
		m_textsBefore.clear();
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
		for (auto const &[model, category] : held.package.categories)
			budget_category::NoteModel(model, category);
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

std::string MapStore::OpenScenario(std::string const &scenario) {
	std::string text;
	auto const stored{FileOnDisk(world_source::StoredFileName(m_sceneryFolder, m_sceneryFolder + scenario))};
	if (false == world_source::ReadStoredFile(stored, text))
		return std::format(R"(the stored scenario of "{}" can't be read)", scenario);
	m_scenarioModel = world_source::StoredModel(stored);
	std::scoped_lock const lock{m_textsLock};
	m_scenario = scenario;
	m_scenarioBackedUp = false;
	m_storedAs.reset();
	m_storedAsBefore.reset();
	m_texts[scenario] = std::make_shared<std::string const>(std::move(text));
	return {};
}

std::shared_ptr<std::string const> MapStore::Text(std::string const &name) const {
	if (false == m_scenario.empty() && name == m_scenario) {
		std::scoped_lock const lock{m_textsLock};
		return m_texts[name];
	}
	auto const place{holder(name)};
	if (place >= m_packages.size()) {
		if (false == keepsFile(name))
			return nullptr;
		std::scoped_lock const lock{m_textsLock};
		auto &text{m_texts[name]};
		if (text == nullptr) {
			std::string bytes;
			if (false == world_source::ReadStoredFile(FileOnDisk(m_sceneryFolder + Beside(name)), bytes))
				return nullptr;
			text = std::make_shared<std::string const>(std::move(bytes));
		}
		return text;
	}
	std::scoped_lock const lock{m_textsLock};
	auto &text{m_texts[name]};
	if (text == nullptr)
		text = std::make_shared<std::string const>(LayerText(m_packages[place].package, m_sceneryFolder + name));
	return text;
}

std::string MapStore::undone(std::string const &failure, std::vector<Snapshot> &snapshots) {
	if (auto const restored{restore(snapshots)}; false == restored.empty())
		return std::format("{}; {}", failure, restored);
	return failure;
}

std::string MapStore::takeTexts(std::vector<std::pair<std::string, std::string>> const &texts, Edits &edits) const {
	for (auto const &[name, text] : texts) {
		if (false == m_scenario.empty() && name == m_scenario) {
			if (text != *Text(name))
				edits.scenario = &text;
			continue;
		}
		auto const place{holder(name)};
		if (place >= m_packages.size()) {
			if (false == takeFile(name, text, edits))
				return std::format(R"(no package holds "{}")", name);
			continue;
		}
		if (auto const failure{takeLayer(place, name, text, edits)}; false == failure.empty())
			return failure;
	}
	return {};
}

bool MapStore::takeFile(std::string const &name, std::string const &text, Edits &edits) const {
	auto const kept{keepsFile(name)};
	if (false == kept && (false == m_added.contains(name) || Beside(name).empty()))
		return false;
	if (auto const held{kept ? Text(name) : nullptr}; held == nullptr || *held != text) {
		edits.files.try_emplace(name, &text);
		edits.saved.emplace_back(name, &text);
	}
	return true;
}

std::string MapStore::takeLayer(std::size_t const place, std::string const &name, std::string const &text, Edits &edits) const {
	if (m_repeated.contains(name))
		return std::format(R"("{}": the file is held by the packages at more than one place)", name);
	if (text == *Text(name))
		return {};
	auto [entry, added]{edits.packages.try_emplace(place)};
	if (added)
		entry->second.first = m_packages[place].package;
	auto &[package, changed]{entry->second};
	auto const layer{m_sceneryFolder + name};
	if (auto const failure{SetLayerText(package, layer, text, changed)}; false == failure.empty())
		return std::format(R"("{}": {})", name, failure);
	// the stamp of the file is now that of its text as the editor saved it: the files the package was made of, should they come back,
	// aren't taken for its source
	if (auto const file{std::ranges::find(package.files, layer)}; file != package.files.end() && package.stamps.size() == package.files.size())
		package.stamps[static_cast<std::size_t>(file - package.files.begin())] = {text.size(), 0, world_logic_cache::text_hash(text)};
	edits.saved.emplace_back(name, &text);
	return {};
}

namespace {

// the text of the file is on the disk
bool textThere(std::string const &path) {
	std::error_code error;
	return std::filesystem::exists(FileOnDiskQuiet(path), error);
}

} // namespace

bool MapStore::Holds(std::string const &name) const {
	if (Fixed(name))
		return true;
	std::scoped_lock const lock{m_storedLock};
	return m_files.contains(name);
}

std::string MapStore::Beside(std::string const &name) const {
	if (Fixed(name) || false == world_source_paths::Inside(name) || textThere(m_sceneryFolder + name))
		return {};
	return relative(m_sceneryFolder, world_source::StoredFileName(m_sceneryFolder, m_sceneryFolder + name));
}

bool MapStore::keepsFile(std::string const &name) const {
	{
		std::scoped_lock const lock{m_storedLock};
		if (m_files.contains(name))
			return true;
	}
	// a template is read from its definition or its stored file each time, a terrain file once, and neither is edited as a layer
	if (auto const lower{folded(name)}; lower.ends_with(".inc") || lower.ends_with(".txtf") || lower.ends_with("_ter.scm"))
		return false;
	auto const stored{Beside(name)};
	if (stored.empty() || false == textThere(m_sceneryFolder + stored))
		return false;
	auto model{world_source::StoredModel(FileOnDisk(m_sceneryFolder + stored))};
	std::scoped_lock const lock{m_storedLock};
	m_files.try_emplace(name, std::move(model));
	m_stored.insert(name);
	return true;
}

std::string MapStore::WriteBeside(std::string const &name, std::string_view const text) {
	auto const stored{Beside(name)};
	if (stored.empty())
		return std::format(R"("{}" isn't kept as a stored file)", name);
	world_source::write_counts counts;
	if (auto const failure{world_source::StoreFile(FileOnDiskToWrite(m_sceneryFolder + stored), name, text, counts, world_source::StoredRecords::newest)}; false == failure.empty())
		return failure;
	{
		std::scoped_lock const lock{m_storedLock};
		m_stored.insert(name);
	}
	// a layer of it reads what is there now
	std::scoped_lock const lock{m_textsLock};
	m_texts.erase(name);
	return {};
}

std::vector<std::pair<std::string, std::optional<std::string>>> MapStore::Replaced() const {
	std::vector<std::pair<std::string, std::optional<std::string>>> files;
	for (auto const &snapshot : m_lastWrite) {
		if (snapshot.place != noPackage)
			continue;
		for (auto const &[path, bytes] : snapshot.files)
			files.emplace_back(relative(m_sceneryFolder, path.generic_string()), bytes);
	}
	return files;
}

std::string MapStore::Model() const {
	if (auto const held{std::ranges::find_if(m_packages, [](Held const &entry) { return false == entry.package.model.empty(); })}; held != m_packages.end())
		return held->package.model;
	if (false == m_scenarioModel.empty())
		return m_scenarioModel;
	std::scoped_lock const lock{m_storedLock};
	auto const file{std::ranges::find_if(m_files, [](auto const &entry) { return false == entry.second.empty(); })};
	return file != m_files.end() ? file->second : std::string{};
}

void MapStore::SetModel(std::string model, std::string_view const file) {
	m_modelWaiting = std::move(model);
	m_modelFile = file;
}

std::optional<MapStore::ModelPlace> MapStore::modelPlace() const {
	if (auto const held{std::ranges::find_if(m_packages, [](Held const &entry) { return false == entry.package.model.empty(); })}; held != m_packages.end())
		return ModelPlace{static_cast<std::size_t>(held - m_packages.begin())};
	if (false == m_scenarioModel.empty())
		return ModelPlace{noPackage, m_scenario};
	{
		std::scoped_lock const lock{m_storedLock};
		if (auto const file{std::ranges::find_if(m_files, [](auto const &entry) { return false == entry.second.empty(); })}; file != m_files.end())
			return ModelPlace{noPackage, file->first};
	}
	if (auto const place{holder(m_modelFile)}; place < m_packages.size())
		return ModelPlace{place};
	if (auto const stored{false == m_scenario.empty()}; stored && m_modelFile == m_scenario)
		return ModelPlace{noPackage, m_scenario};
	else if (false == m_modelFile.empty() && false == Beside(m_modelFile).empty())
		return ModelPlace{noPackage, m_modelFile};
	else if (stored)
		return ModelPlace{noPackage, m_scenario};
	return m_packages.empty() ? std::nullopt : std::optional{ModelPlace{0}};
}

std::string MapStore::takeModel(ModelPlace const &place, Edits &edits) const {
	auto const &model{*edits.model};
	if (place.package != noPackage) {
		// the model with the texts of its file, in the same write: a model as it was writes nothing
		if (model == m_packages[place.package].package.model)
			return {};
		auto [entry, added]{edits.packages.try_emplace(place.package)};
		if (added)
			entry->second.first = m_packages[place.package].package;
		entry->second.first.model = model;
		return {};
	}
	edits.modelFile = place.file;
	if (edits.modelFile.empty())
		return {};
	if (edits.modelFile == m_scenario) {
		edits.scenarioModel = model != m_scenarioModel;
		return {};
	}
	if (edits.files.contains(edits.modelFile))
		return {};
	auto const held{keepsFile(edits.modelFile)};
	edits.modelText = held ? Text(edits.modelFile) : nullptr;
	if (edits.modelText == nullptr)
		return std::format(R"("{}", where the model of the tracks goes, can't be read)", edits.modelFile);
	if (std::scoped_lock const lock{m_storedLock}; m_files[edits.modelFile] != model)
		edits.files.try_emplace(edits.modelFile, edits.modelText.get());
	return {};
}

std::string MapStore::store(Edits &edits, bool const scenarioWritten, std::vector<std::string> &written, std::vector<Snapshot> &snapshots, std::string &storedAs) {
	for (auto const &[name, text] : edits.files) {
		if (auto const failure{writeFile(name, *text, name == edits.modelFile ? std::optional<std::string_view>{*edits.model} : std::nullopt, snapshots)}; false == failure.empty())
			return failure;
	}
	for (auto &[at, entry] : edits.packages) {
		auto &[package, changed]{entry};
		if (changed.empty() && package.model == m_packages[at].package.model)
			continue;
		if (auto const failure{writePackage(at, std::move(package), changed, snapshots)}; false == failure.empty())
			return failure;
		written.push_back(m_packages[at].folder);
	}
	if (false == scenarioWritten)
		return {};
	auto const kept{edits.scenario != nullptr ? nullptr : Text(m_scenario)};
	return writeScenario(edits.scenario != nullptr ? *edits.scenario : *kept, edits.scenarioModel ? std::optional<std::string_view>{*edits.model} : std::nullopt, snapshots, storedAs);
}

std::string MapStore::Write(std::vector<std::pair<std::string, std::string>> const &texts, std::vector<std::string> &written) {
	m_lastWrite.clear();
	m_textsBefore.clear();
	// of this write alone, whatever comes of it
	auto const model{std::exchange(m_modelWaiting, std::nullopt)};
	{
		std::scoped_lock const lock{m_storedLock};
		m_filesBefore = m_files;
		m_storedBefore = m_stored;
	}
	// the packages with the texts taken, checked whole before any is written, and the text of the scenario held, stored after them;
	// nothing is written when it can't be
	Edits edits;
	edits.model = model;
	std::string storedAs;
	auto const place{model.has_value() ? modelPlace() : std::nullopt};
	if (model.has_value() && false == place.has_value())
		return "there is no package for the model of the tracks";
	if (auto const failure{takeTexts(texts, edits)}; false == failure.empty())
		return failure;
	if (auto const failure{place.has_value() ? takeModel(*place, edits) : std::string{}}; false == failure.empty())
		return failure;
	// a file not there before: the index of the scenario has to list it, or it would be taken for one nothing reads
	auto const filesAdded{std::ranges::any_of(edits.files, [this](auto const &entry) { return false == m_filesBefore.contains(entry.first) && false == m_storedBefore.contains(entry.first); })};
	auto const scenarioWritten{false == m_scenario.empty() && (edits.scenario != nullptr || edits.scenarioModel || filesAdded)};
	if (auto const failure{scenarioWritten ? scenarioOnDisk() : std::string{}}; false == failure.empty())
		return failure;
	std::vector<Snapshot> snapshots;
	// what this call wrote goes back as it was, byte for byte, so no package is left with a part of the save
	if (auto const failure{store(edits, scenarioWritten, written, snapshots, storedAs)}; false == failure.empty())
		return undone(failure, snapshots);
	if (edits.scenario != nullptr)
		edits.saved.emplace_back(m_scenario, edits.scenario);
	if (snapshots.empty())
		return {};
	m_storedAsBefore = m_storedAs;
	m_scenarioModelBefore = m_scenarioModel;
	if (scenarioWritten)
		m_storedAs = std::move(storedAs);
	if (edits.scenarioModel)
		m_scenarioModel = *model;
	std::scoped_lock const lock{m_textsLock};
	m_lastWrite = std::move(snapshots);
	m_textsBefore = m_texts;
	// the texts as the editor saved them, where its spans point, rather than made anew (placeAdded() may move what it added)
	for (auto const &[name, text] : edits.saved)
		m_texts[name] = std::make_shared<std::string const>(*text);
	return {};
}

std::string MapStore::TakeBack() {
	auto snapshots{std::move(m_lastWrite)};
	m_lastWrite.clear();
	if (snapshots.empty())
		return {};
	auto const failure{restore(snapshots)};
	m_storedAs = std::move(m_storedAsBefore);
	m_storedAsBefore.reset();
	m_scenarioModel = std::move(m_scenarioModelBefore);
	m_scenarioModelBefore.clear();
	std::scoped_lock const lock{m_textsLock};
	m_texts = std::move(m_textsBefore);
	m_textsBefore.clear();
	return failure;
}

std::string MapStore::writePackage(std::size_t const place, world_source::package package, std::set<std::pair<bool, std::uint64_t>> const &changed, std::vector<Snapshot> &snapshots) {
	auto const &folder{m_packages[place].folder};
	std::filesystem::path const root{folder};
	// the bytes of the files the write replaces, and a copy of the package file as the editor found it, beside it
	Snapshot snapshot{place, m_packages[place].package, {}};
	// nothing is written where the files can't all be taken back
	if (auto const failure{snapshotFile(root / packageFile, snapshot.files)}; false == failure.empty())
		return std::format(R"(the package "{}" isn't saved, its files can't be kept for a take-back: {})", folder, failure);
	// written whole in the newest version, whatever eu07.ini says, where it was of an older one (a region file of one included): then
	// every file of it can change, the files of the text form go
	std::optional<std::uint32_t> was;
	if (world_source::PackageFile found; snapshot.files.front().second.has_value() && world_source::ReadPackageFile(*snapshot.files.front().second, found).empty())
		was = static_cast<std::uint32_t>(found.version);
	auto const whole{olderPackage(root, package, was, changed)};
	package.binary = true;
	package.newest = true;
	std::string unkept;
	if (whole) {
		snapshot.whole = root;
		unkept = snapshotFolder(root, snapshot.files);
	}
	else {
		for (auto const &[surroundings, region] : changed) {
			std::filesystem::path const name{surroundings ? world_source::surroundings_file_name(region, true) : world_source::region_file_name(region, true)};
			unkept = snapshotFile(root / name, snapshot.files);
			if (false == unkept.empty())
				break;
		}
	}
	if (false == unkept.empty())
		return std::format(R"(the package "{}" isn't saved, its files can't be kept for a take-back: {})", folder, unkept);
	if (false == m_backedUp.contains(place)) {
		if (auto const &bytes{snapshot.files.front().second}; false == bytes.has_value() || false == WriteFileWhole(backupName(root), *bytes))
			return std::format(R"(the copy of the package file of "{}" can't be made)", folder);
		m_backedUp.insert(place);
	}
	package.source = world_logic_cache::source_hash(package.files, package.stamps, world_source::MapSettings());
	// made of no run of a tape: never taken over by a split (earlier_package())
	package.key = 0;
	package.taken = false;
	snapshots.push_back(std::move(snapshot));
	if (auto const failure{world_source::write(folder, package, nullptr, &changed)}; false == failure.empty())
		return std::format(R"(the package "{}" can't be written: {})", folder, failure);
	world_source::LogNewerVersion("package", folder, was, world_source_binary::package_type);
	m_packages[place].package = std::move(package);
	return {};
}

std::string MapStore::writeFile(std::string const &name, std::string const &text, std::optional<std::string_view> const model, std::vector<Snapshot> &snapshots) {
	auto const stored{FileOnDiskToWrite(m_sceneryFolder + Beside(name))};
	Snapshot snapshot{noPackage, {}, {}};
	if (auto const failure{snapshotFile(stored, snapshot.files)}; false == failure.empty())
		return std::format(R"("{}" isn't saved, its stored file can't be kept for a take-back: {})", name, failure);
	snapshots.push_back(std::move(snapshot));
	world_source::write_counts counts;
	if (auto const failure{world_source::StoreFile(stored, name, text, counts, world_source::StoredRecords::newest, model)}; false == failure.empty())
		return failure;
	std::scoped_lock const lock{m_storedLock};
	auto &held{m_files[name]};
	if (model.has_value())
		held = *model;
	m_stored.insert(name);
	return {};
}

std::string MapStore::scenarioOnDisk() const {
	if (std::error_code error; std::filesystem::exists(FileOnDisk(m_sceneryFolder + m_scenario), error))
		return std::format(R"(the scenario file "{}" is there again; open the scenery anew)", m_scenario);
	std::string now;
	// as the last save of the editor stored it, or as it was read
	if (auto const expected{m_storedAs.has_value() ? *m_storedAs : *Text(m_scenario)};
	    false == world_source::ReadStoredFile(FileOnDisk(world_source::StoredFileName(m_sceneryFolder, m_sceneryFolder + m_scenario)), now)
	    || world_source::LfLineEnds(now) != world_source::LfLineEnds(expected))
		return std::format(R"(the stored scenario of "{}" was changed outside of the editor since the scenery was loaded)", m_scenario);
	return {};
}

std::optional<std::vector<std::string>> MapStore::storedFiles(std::optional<std::vector<std::string>> const &earlier) const {
	if (false == earlier.has_value())
		return std::nullopt;
	auto files{*earlier};
	std::scoped_lock const lock{m_storedLock};
	for (auto const &name : m_stored) {
		if (std::ranges::none_of(files, [&name](std::string const &file) { return folded(file) == folded(name); }))
			files.push_back(name);
	}
	return files;
}

std::string MapStore::writeScenario(std::string const &text, std::optional<std::string_view> const model, std::vector<Snapshot> &snapshots, std::string &storedAs) {
	auto const stored{FileOnDisk(world_source::StoredFileName(m_sceneryFolder, m_sceneryFolder + m_scenario))};
	std::filesystem::path const indexFile{FileOnDisk(scenario_index::FileName(m_sceneryFolder, m_scenario))};
	std::vector<world_source::stored_run> runs;
	if (auto const failure{world_source::StoredScenarioRuns(stored, runs)}; false == failure.empty())
		return failure;
	// the index made of the new text, the files it includes as they are, or as the index before had them (the earlier index)
	scenario_index::Index earlier;
	scenario_index::Index index;
	auto const unread{scenario_index::Read(indexFile, earlier)};
	auto const indexed{unread.empty()};
	if (false == indexed)
		WriteLog(std::format(R"(World source: the index of "{}" stays as it was, it can't be read: {})", m_scenario, unread));
	else {
		auto const reader{[this, &text](std::string const &name, std::string &bytes) {
			if (name == m_scenario) {
				bytes = text;
				return true;
			}
			return world_source_paths::Inside(name) && world_source::ScenarioText(m_sceneryFolder, name, [](std::string const &path) { return FileOnDisk(path); }, bytes);
		}};
		if (auto const failure{scenario_index::Make(m_scenario, reader, earlier.held, &earlier, index)}; false == failure.empty())
			return std::format(R"(the index of "{}" can't be made: {})", m_scenario, failure);
		index.stored = storedFiles(earlier.stored);
	}
	Snapshot snapshot{noPackage, {}, {}};
	for (auto const &file : {std::filesystem::path{stored}, indexFile}) {
		if (auto const failure{snapshotFile(file, snapshot.files)}; false == failure.empty())
			return std::format(R"(the scenario "{}" isn't saved, its files can't be kept for a take-back: {})", m_scenario, failure);
	}
	if (false == m_scenarioBackedUp) {
		auto backup{stored};
		backup += ".bak";
		if (auto const &bytes{snapshot.files.front().second}; false == bytes.has_value() || false == WriteFileWhole(backup, *bytes))
			return std::format(R"(the copy of the stored scenario of "{}" can't be made)", m_scenario);
		m_scenarioBackedUp = true;
	}
	snapshots.push_back(std::move(snapshot));
	world_source::write_counts counts;
	// binary as it was read, whatever eu07.ini says: its statements as records, in the newest version
	auto const was{world_source_binary::FileHeaderVersion(std::filesystem::path{stored}, world_source_binary::scenario_type)};
	if (auto const failure{world_source::StoreScenario(stored, m_scenario, text, runs, counts, world_source::StoredRecords::newest, model)}; false == failure.empty())
		return failure;
	world_source::LogNewerVersion("stored scenario", m_scenario, was, world_source_binary::scenario_type);
	if (false == world_source::ReadStoredFile(stored, storedAs))
		return std::format(R"(the stored scenario of "{}" can't be read back)", m_scenario);
	if (indexed) {
		if (auto const failure{scenario_index::Write(indexFile, index)}; false == failure.empty())
			return failure;
	}
	return {};
}

std::string MapStore::restore(std::vector<Snapshot> &snapshots) {
	std::string failures;
	// a wait of its own, though the write may have used up its wait on a file held: the take-back matters more
	RenameWait wait;
	for (auto &[place, package, files, whole] : snapshots) {
		// the files a write of a package whole made, which weren't there before
		if (false == whole.empty())
			failures += removeMade(whole, files, wait);
		// the package file last, over the files of its regions as they were
		for (auto file{files.rbegin()}; file != files.rend(); ++file) {
			// a file which holds its bytes still is left alone: one held by another program isn't reported for nothing
			if (holds(file->first, file->second))
				continue;
			if (auto const failure{putBytes(file->first, file->second, wait)}; false == failure.empty())
				failures += failure + "; ";
		}
		if (place != noPackage)
			m_packages[place].package = std::move(package);
	}
	snapshots.clear();
	{
		std::scoped_lock const lock{m_storedLock};
		m_files = m_filesBefore;
		m_stored = m_storedBefore;
	}
	if (failures.empty())
		return {};
	failures.resize(failures.size() - 2);
	return std::format("the files written can't all be taken back: {}", failures);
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

std::string MapStore::Export(std::filesystem::path const &scenario, std::filesystem::path const &target, std::size_t &files) const {
	files = 0;
	std::string bytes;
	// the scenario file, or its stored scenario where it isn't there (world_source::StoreScenario())
	auto const name{m_sceneryFolder + scenario.generic_string()};
	if (std::ifstream input{FileOnDisk(name), std::ios_base::binary}; input.is_open()) {
		bytes.assign(std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{});
		if (input.bad())
			return std::format(R"(the scenario file "{}" can't be read)", scenario.generic_string());
	}
	else if (false == world_source::ReadStoredFile(FileOnDisk(world_source::StoredFileName(m_sceneryFolder, name)), bytes))
		return std::format(R"(the scenario file "{}" can't be read)", scenario.generic_string());
	if (auto const failure{writeText(target / scenario, bytes)}; false == failure.empty())
		return failure;
	++files;
	for (auto const &[folder, package] : m_packages) {
		for (auto const &[layer, text] : ExportLayers(package)) {
			if (auto const failure{exportText(target, relative(m_sceneryFolder, layer), text)}; false == failure.empty())
				return failure;
			++files;
		}
	}
	std::set<std::string, std::less<>> stored;
	{
		std::scoped_lock const lock{m_storedLock};
		stored = m_stored;
	}
	for (auto const &storedName : stored) {
		// as the load read it (read_stored_file()): a template a record named from its definition, the rest from its stored file
		if (false == world_source_prefab::ReadNoted(m_sceneryFolder, m_sceneryFolder + storedName, [](std::string const &path) { return FileOnDisk(path); }, bytes)
		    && false == world_source::ReadStoredFile(FileOnDisk(world_source::StoredFileName(m_sceneryFolder, m_sceneryFolder + storedName)), bytes))
			return std::format(R"(the stored file of "{}" can't be read)", storedName);
		if (auto const failure{exportText(target, relative(m_sceneryFolder, storedName), bytes)}; false == failure.empty())
			return failure;
		++files;
	}
	return {};
}

std::vector<std::string> StoredScenarioFiles(std::string const &sceneryFolder, std::string const &scenario, world_source::disk_path const &onDisk) {
	// a starter's copy ($) is there as a file, though StoredOnly() takes it for its base scenario
	if (std::error_code error; std::filesystem::exists(onDisk(sceneryFolder + scenario), error) || false == world_source::StoredOnly(sceneryFolder, scenario, onDisk))
		return {};
	return {relative(sceneryFolder, world_source::StoredFileName(sceneryFolder, sceneryFolder + scenario)), relative(sceneryFolder, scenario_index::FileName(sceneryFolder, scenario))};
}

std::string UnreadStoredFiles(std::string const &sceneryFolder, std::vector<std::filesystem::path> &unread) {
	unread.clear();
	std::filesystem::path const source{sceneryFolder + "source"};
	Listing listing;
	if (auto const failure{listStoredFiles(source, listing)}; false == failure.empty())
		return failure;
	if (auto const failure{unlistedPackage(sceneryFolder, listing)}; false == failure.empty())
		return failure;
	auto const files{source / "files"};
	constexpr std::string_view extension{".eu07"};
	std::error_code error;
	std::filesystem::recursive_directory_iterator entry{files, error};
	while (false == static_cast<bool>(error) && entry != std::filesystem::recursive_directory_iterator{}) {
		if (auto const name{entry->path().lexically_relative(files).generic_string()}; name.ends_with(extension) && entry->is_regular_file(error) && false == listing.stored.contains(folded(std::string_view{name}.substr(0, name.size() - extension.size()))) && false == storedScenario(entry->path()))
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
