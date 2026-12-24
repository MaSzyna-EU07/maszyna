/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packageprefabs.h"
#include "tools/package/packageevents.h"

#include <algorithm>
#include <format>
#include <fstream>
#include <iterator>
#include <map>
#include <sstream>
#include <system_error>
#include <utility>

#include "utilities/parser.h"
#include "world/worldsourcepaths.h"

namespace package_tool {

namespace {

namespace fs = std::filesystem;

bool readFile(fs::path const &path, std::string &bytes) {
	std::ifstream file{path, std::ios::binary};
	if (false == file.is_open())
		return false;
	std::ostringstream text;
	text << file.rdbuf();
	bytes = std::move(text).str();
	return true;
}

// the include directives of the text of a run, as the parser reads them (an include with its file and its parameters up to end)
void scanRun(std::size_t const source, std::string_view const text, std::vector<InstanceEntry> &instances) {
	cParser parser{std::string{text}};
	parser.expandIncludes = false;
	for (auto token{parser.getToken<std::string>(false)}; false == token.empty(); token = parser.getToken<std::string>(false)) {
		if (world_source_record::Lowered(token) != "include")
			continue;
		InstanceEntry entry;
		entry.source = source;
		entry.begin = static_cast<std::size_t>(parser.TokenBegin());
		entry.file = parser.getToken<std::string>(false);
		auto word{parser.getToken<std::string>(false)};
		while (false == word.empty() && world_source_record::Lowered(word) != "end") {
			entry.parameters.push_back(std::move(word));
			word = parser.getToken<std::string>(false);
		}
		if (false == word.empty())
			entry.end = WordEnd(text, static_cast<std::size_t>(parser.TokenBegin()), static_cast<std::size_t>(parser.TokenEnd()));
		// a directive without its end isn't one the parser reads to a template
		if (entry.end > entry.begin && false == entry.file.empty())
			instances.push_back(std::move(entry));
	}
}

// the line of the template the place is in, shortened
std::string lineAt(std::string_view const bytes, std::size_t const place) {
	auto const start{bytes.rfind('\n', place)};
	auto const begin{start == std::string_view::npos ? 0 : start + 1};
	auto const end{std::min(bytes.find('\n', place), bytes.size())};
	auto line{std::string{bytes.substr(begin, end - begin)}};
	std::erase(line, '\r');
	std::ranges::replace(line, '\t', ' ');
	if (auto const first{line.find_first_not_of(' ')}; first != std::string::npos)
		line.erase(0, first);
	if (constexpr std::size_t longest{96}; line.size() > longest)
		line = line.substr(0, longest) + "...";
	return line;
}

// the most parameters shown of a template: (p100000) or a broken number in a template doesn't make a list that large
constexpr std::uint32_t mostParameters{999};

std::vector<TemplateParameter> parametersOf(world_source_prefab::Definition const &definition) {
	auto const count{std::min(definition.parameters, mostParameters)};
	std::vector<TemplateParameter> parameters(count);
	for (std::uint32_t number = 0; number < count; ++number)
		parameters[number].number = number + 1;
	for (auto const &place : definition.places) {
		if (place.parameter == 0 || place.parameter > parameters.size())
			continue;
		auto &uses{parameters[place.parameter - 1].uses};
		if (auto line{lineAt(definition.bytes, static_cast<std::size_t>(place.offset))}; std::ranges::find(uses, line) == uses.end())
			uses.push_back(std::move(line));
	}
	return parameters;
}

bool holds(std::string_view const text, std::string_view const lowerPart) {
	return world_source_record::Lowered(text).find(lowerPart) != std::string::npos;
}

} // namespace

std::vector<InstanceEntry> ScanInstances(std::vector<EventSource> const &sources) {
	std::vector<InstanceEntry> instances;
	for (auto const &source : sources)
		scanRun(source.place, source.text, instances);
	return instances;
}

fs::path SceneryFolderOf(fs::path const &packageFolder) {
	for (auto folder{packageFolder}; folder.has_relative_path() && folder != folder.parent_path(); folder = folder.parent_path()) {
		if (folder.filename() == "source")
			return folder.parent_path();
	}
	return {};
}

TemplateInfo FindTemplate(fs::path const &sceneryFolder, std::string const &file) {
	TemplateInfo info;
	if (sceneryFolder.empty()) {
		info.problem = "the package isn't in the folder source/ of a folder of sceneries";
		return info;
	}
	if (auto const noted{world_source_prefab::Noted(file)}; noted.has_value()) {
		std::string packed;
		world_source_prefab::Definition definition;
		auto const store{fs::path{world_source_prefab::StoreName((sceneryFolder / "").generic_string(), *noted)}};
		if (false == readFile(store, packed))
			info.problem = std::format("the definition {:016x} the package names isn't in the store of the prefabs", *noted);
		else if (auto const failure{world_source_prefab::Unpack(packed, *noted, definition)}; false == failure.empty())
			info.problem = std::format("the definition {:016x} can't be read: {}", *noted, failure);
		else {
			info.name = *noted;
			info.from = "store";
			info.parameters = parametersOf(definition);
			info.definition = std::move(definition);
			return info;
		}
	}
	auto const path{world_source_paths::In(sceneryFolder, file)};
	if (false == path.has_value()) {
		info.problem = "its name leads out of the folder of the sceneries";
		return info;
	}
	std::string bytes;
	if (false == readFile(*path, bytes)) {
		if (info.problem.empty())
			info.problem = "neither a definition the package names nor the file of the template is there";
		return info;
	}
	world_source_prefab::Definition definition;
	if (auto const failure{world_source_prefab::MakeDefinition(bytes, nullptr, definition)}; false == failure.empty()) {
		info.problem = std::format("no definition can be made of the template: {}", failure);
		return info;
	}
	info.name = world_source_prefab::Name(definition);
	info.from = "file";
	info.parameters = parametersOf(definition);
	info.definition = std::move(definition);
	return info;
}

std::string Expanded(world_source_prefab::Definition const &definition, std::vector<std::string> const &parameters) {
	std::string text;
	std::size_t from{0};
	auto const &bytes{definition.bytes};
	for (auto const &place : definition.places) {
		auto const offset{static_cast<std::size_t>(place.offset)};
		auto const close{bytes.find(')', offset)};
		if (offset < from || close == std::string::npos || place.parameter == 0 || place.parameter > parameters.size())
			continue;
		text.append(bytes, from, offset - from);
		text += parameters[place.parameter - 1];
		from = close + 1;
	}
	text.append(bytes, from);
	return text;
}

std::string DirectiveText(std::string_view const file, std::vector<std::string> const &parameters) {
	// a word the parser reads as one: no break, quote or comment anywhere in it, and not the end of the directive nor another directive
	// (the parser expands an include among the parameters)
	if (auto const plain{[](std::string_view const word) {
		    auto const lowered{world_source_record::Lowered(word)};
		    return false == word.empty() && word.find_first_of(" \t\r\n;\"") == std::string_view::npos && word.find("//") == std::string_view::npos &&
		           word.find("/*") == std::string_view::npos && lowered != "end" && lowered != "include";
	    }};
	    false == plain(file) || false == std::ranges::all_of(parameters, plain))
		return {};
	auto text{std::format("include {}", file)};
	for (auto const &parameter : parameters)
		text += std::format(" {}", parameter);
	return text + " end";
}

PrefabIndex::PrefabIndex(std::vector<EventSource> const &sources, fs::path const &sceneryFolder) : m_instances{ScanInstances(sources)} {
	for (auto const &instance : m_instances)
		m_files.push_back(instance.file);
	std::ranges::sort(m_files);
	auto const repeated{std::ranges::unique(m_files)};
	m_files.erase(repeated.begin(), repeated.end());
	for (auto const &file : m_files)
		m_templates.push_back(FindTemplate(sceneryFolder, file));
}

TemplateInfo const &PrefabIndex::Template(std::string const &file) const {
	static TemplateInfo const none{};
	auto const found{std::ranges::lower_bound(m_files, file)};
	if (found == m_files.end() || *found != file)
		return none;
	return m_templates[static_cast<std::size_t>(found - m_files.begin())];
}

std::vector<std::size_t> PrefabIndex::InstancesOf(std::string_view const file) const {
	std::vector<std::size_t> result;
	for (std::size_t index = 0; index < m_instances.size(); ++index) {
		if (m_instances[index].file == file)
			result.push_back(index);
	}
	return result;
}

std::vector<std::size_t> PrefabIndex::Filter(std::string_view const text) const {
	auto const part{world_source_record::Lowered(text)};
	std::vector<std::size_t> result;
	for (std::size_t index = 0; index < m_instances.size(); ++index) {
		auto const &instance{m_instances[index]};
		if (part.empty() || holds(instance.file, part) || std::ranges::any_of(instance.parameters, [&part](std::string const &value) { return holds(value, part); }))
			result.push_back(index);
	}
	return result;
}

} // namespace package_tool
