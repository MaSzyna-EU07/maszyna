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
#include "tools/package/packagedocument.h"
#include "tools/package/packageevents.h"

#include <algorithm>
#include <charconv>
#include <cctype>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <sstream>
#include <system_error>
#include <utility>

#include "utilities/functionref.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "world/worldsource.h"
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

// a definition of records (version 8) with the text of its records, and the places of its parameters in it, for the views of its text
void withText(world_source_prefab::Definition &definition) {
	if (false == definition.bytes.empty())
		return;
	definition.bytes = world_source_prefab_records::TextOf(definition);
	if (world_source_prefab::Definition placed; world_source_prefab::MakeDefinition(definition.bytes, nullptr, placed).empty())
		definition.places = std::move(placed.places);
}

bool holds(std::string_view const text, std::string_view const lowerPart) {
	return world_source_record::Lowered(text).find(lowerPart) != std::string::npos;
}

// a word the parser reads as one: no break, quote or comment anywhere in it, and not the end of the directive nor another directive (the
// parser expands an include among the parameters)
bool isDirectiveWord(std::string_view const word) {
	auto const lowered{world_source_record::Lowered(word)};
	return false == word.empty() && word.find_first_of(" \t\r\n;\"") == std::string_view::npos && word.find("//") == std::string_view::npos && word.find("/*") == std::string_view::npos && lowered != "end" && lowered != "include";
}

// whether the statement would be one with the text before it: its last word goes on, or its comment to the end of the line
bool isGlued(std::string_view const before, std::string_view const statement) {
	if (before.empty() || statement.starts_with('\n') || statement.starts_with("\r\n"))
		return false;
	constexpr std::string_view separators{" \t\r\n;"};
	auto const apart{separators.find(before.back()) != std::string_view::npos || statement.starts_with("//") || statement.starts_with("/*") || (false == statement.empty() && separators.find(statement.front()) != std::string_view::npos)};
	return false == apart || EndsInLineComment(before);
}

// the records of the body as they may go into a template: their comments closed, each statement apart from what is before it. the reason
// why one can't
std::string mendRecords(world_source_prefab_records::Body &body) {
	std::string before;
	for (auto &piece : body.pieces) {
		if (false == piece.record.has_value()) {
			if (false == piece.text.empty())
				before = piece.text;
			continue;
		}
		auto &record{*piece.record};
		auto fault{world_source_record::Check(record)};
		if (fault.empty())
			fault = MendComments(record.lead);
		if (false == fault.empty())
			return std::format("{} {}: {}", RecordKind(record), RecordName(record), fault);
		if (isGlued(before, world_source_record::Statement(record)))
			record.lead.insert(0, "\n");
		before = world_source_record::Statement(record);
	}
	return {};
}

std::string declaredFault(std::vector<world_source_prefab::Declaration> const &parameters) {
	for (auto const &declaration : parameters) {
		if (declaration.number == 0 || declaration.number > world_source_prefab::parameter_limit)
			return std::format("(p{}) is past the {} parameters a definition has at most", declaration.number, world_source_prefab::parameter_limit);
		if (declaration.fallback.has_value() && false == isDirectiveWord(*declaration.fallback))
			return std::format("the value for none of (p{}) has to be one word (no white space, ;, quote or comment, not end nor include)", declaration.number);
	}
	return {};
}

std::vector<std::uint32_t> recordTypes(world_source_prefab_records::Body const &body) {
	std::vector<std::uint32_t> types;
	for (auto const &piece : body.pieces) {
		if (piece.record.has_value())
			types.push_back(piece.record->type);
	}
	return types;
}

// each text through the conversion; false if one fails
bool convertPieces(world_source_prefab_records::Body &body, std::function<bool(std::string &)> const &convert) {
	return std::ranges::all_of(body.pieces, [&convert](world_source_record::Piece &piece) { return convert(piece.text) && (false == piece.record.has_value() || ConvertWords(*piece.record, convert)); });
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
			withText(definition);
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
	// as the compile makes it
	if (auto const category{budget_category::CategoryOf(file)}; category != budget_category::Category::none)
		definition.category = category;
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
	if (false == isDirectiveWord(file) || false == std::ranges::all_of(parameters, isDirectiveWord))
		return {};
	auto text{std::format("include {}", file)};
	for (auto const &parameter : parameters)
		text += std::format(" {}", parameter);
	return text + " end";
}

std::string VariantFile(std::string_view const file, std::uint64_t const definition) {
	auto const base{TemplateBase(file)};
	auto const dot{base.rfind('.')};
	auto const slash{base.find_last_of("/\\")};
	auto const stem{dot == std::string::npos || (slash != std::string::npos && dot < slash) ? base.size() : dot};
	return std::format("{}~{:016x}{}", base.substr(0, stem), definition, base.substr(stem));
}

std::string TemplateBase(std::string_view const file) {
	auto const tilde{file.rfind('~')};
	constexpr std::size_t digits{16};
	if (tilde == std::string_view::npos || tilde + 1 + digits > file.size())
		return std::string{file};
	auto const hash{file.substr(tilde + 1, digits)};
	auto const rest{file.substr(tilde + 1 + digits)};
	if (false == std::ranges::all_of(hash, [](char const letter) { return std::isxdigit(static_cast<unsigned char>(letter)) != 0; }) || rest.find_first_of("/\\") != std::string_view::npos)
		return std::string{file};
	return std::format("{}{}", file.substr(0, tilde), rest);
}

bool ShowBody(world_source_prefab_records::Body &body) {
	auto const show{[](std::string &text) {
		text = Cp1250ToUtf8(text);
		return true;
	}};
	auto const cp1250{false == IsDataUtf8(world_source_prefab_records::TemplateBytes(body))};
	// what is declared isn't in the bytes of the template: each by its own letters
	for (auto &declaration : body.parameters) {
		if (false == IsDataUtf8(declaration.name))
			show(declaration.name);
		if (declaration.fallback.has_value() && false == IsDataUtf8(*declaration.fallback))
			show(*declaration.fallback);
	}
	return cp1250 && convertPieces(body, show);
}

bool Cp1250Body(world_source_prefab_records::Body &body) {
	auto const convert{[](std::string &text) {
		std::string bytes;
		if (false == Utf8ToCp1250(text, bytes))
			return false;
		text = std::move(bytes);
		return true;
	}};
	return std::ranges::all_of(body.parameters, [&convert](world_source_prefab::Declaration &declaration) { return convert(declaration.name) && (false == declaration.fallback.has_value() || convert(*declaration.fallback)); }) &&
	       convertPieces(body, convert);
}

std::vector<UseEntry> FindUses(fs::path const &sceneryFolder, std::string_view const file) {
	std::vector<UseEntry> uses;
	auto const base{world_source_record::Lowered(TemplateBase(file))};
	std::vector<fs::path> packages;
	std::error_code error;
	constexpr int deepest{3};
	for (fs::recursive_directory_iterator entry{sceneryFolder / "source", error}, end; false == static_cast<bool>(error) && entry != end; entry.increment(error)) {
		if (entry->is_directory() && (entry.depth() >= deepest || entry->path().filename() == "logic" || entry->path().filename() == "surroundings"))
			entry.disable_recursion_pending();
		else if (entry->path().filename() == "package.eu07")
			packages.push_back(entry->path().parent_path());
	}
	std::ranges::sort(packages);
	for (auto const &folder : packages) {
		world_source::package package;
		if (false == world_source::ReadPackage(folder.string(), package).empty())
			continue;
		std::vector<EventSource> sources;
		for (std::size_t run = 0; run < package.runs.size(); ++run)
			sources.emplace_back(run, package.runs[run].text);
		for (auto &instance : ScanInstances(sources)) {
			if (world_source_record::Lowered(TemplateBase(instance.file)) == base)
				uses.emplace_back(folder, instance.source, std::move(instance.file), std::move(instance.parameters));
		}
	}
	return uses;
}

namespace {

// each stored scenario of the folder with its text
void eachScenario(fs::path const &sceneryFolder, function_ref<void(std::string const &, std::string const &)> const visit) {
	std::error_code error;
	for (fs::directory_iterator entry{sceneryFolder / "source" / "files", error}, end; false == static_cast<bool>(error) && entry != end; entry.increment(error)) {
		auto const name{world_source_record::Lowered(entry->path().filename().string())};
		if (std::string text; name.ends_with(".scn.eu07") && world_source::ReadStoredFile(entry->path().string(), text))
			visit(entry->path().stem().string(), text);
	}
}

std::vector<InstanceEntry> instancesOf(std::string const &text) {
	return ScanInstances({EventSource{.text = text}});
}

// the instance records of the region of the bytes, by their names
void addRegionNames(std::string const &bytes, TemplateNames &names) {
	world_source::StoredRegion region;
	if (false == world_source::ReadStoredRegion(bytes, region).empty())
		return;
	for (auto const &run : region.runs) {
		for (auto const &piece : run.pieces) {
			if (false == piece.piece.instance.has_value())
				continue;
			auto &definitions{names[world_source_record::Lowered(piece.piece.instance->file)]};
			if (std::ranges::find(definitions, piece.piece.instance->definition) == definitions.end())
				definitions.push_back(piece.piece.instance->definition);
		}
	}
}

} // namespace

std::string TemplateTitle(std::string_view const file) {
	auto name{TemplateBase(file)};
	if (world_source_record::Lowered(name).ends_with(".inc"))
		name.resize(name.size() - 4);
	return name;
}

std::string TemplateFile(std::string_view const title) {
	std::string file{title};
	if (false == file.empty() && false == world_source_record::Lowered(file).ends_with(".inc"))
		file += ".inc";
	return file;
}

TemplateNames ReadTemplateNames(fs::path const &sceneryFolder) {
	TemplateNames names;
	std::error_code error;
	fs::recursive_directory_iterator entry{sceneryFolder / "source", fs::directory_options::skip_permission_denied, error};
	while (false == static_cast<bool>(error) && entry != fs::recursive_directory_iterator{}) {
		auto const folder{entry->path().parent_path().filename()};
		if (std::string bytes; (folder == "logic" || folder == "surroundings") && entry->is_regular_file(error) && world_source::ReadBytes(entry->path().string(), bytes))
			addRegionNames(bytes, names);
		entry.increment(error);
	}
	eachScenario(sceneryFolder, [&names](std::string const &, std::string const &text) {
		for (auto const &instance : instancesOf(text))
			names.try_emplace(world_source_record::Lowered(instance.file), std::vector<std::uint64_t>{0});
	});
	return names;
}

namespace {

// the instances of the template of the name (in small letters) among the pieces
void countUses(std::vector<world_source::StoredPiece> const &pieces, std::string_view const wanted, std::uint64_t const definition, PackageUse &use) {
	for (auto const &piece : pieces) {
		auto const &instance{piece.piece.instance};
		if (false == instance.has_value() || world_source_record::Lowered(instance->file) != wanted)
			continue;
		if (instance->definition == definition)
			++use.uses;
		else
			++use.others;
	}
}

// the same in the file of the folder source/, to the use of its package: an instance is in the file of a region
void countUsesIn(fs::directory_entry const &entry, std::string_view const wanted, std::uint64_t const definition, std::map<fs::path, PackageUse> &packages) {
	auto const parent{entry.path().parent_path()};
	auto const inRegions{parent.filename() == "logic" || parent.filename() == "surroundings"};
	std::error_code error;
	std::string bytes;
	if ((false == inRegions && entry.path().filename() != "package.eu07") || false == entry.is_regular_file(error) || false == readFile(entry.path(), bytes))
		return;
	auto &use{packages[inRegions ? parent.parent_path() : parent]};
	auto const header{ReadBinaryHeader(bytes)};
	use.older = use.older || false == header.has_value() || header->version < world_source_binary::NewestVersion(inRegions ? world_source_binary::region_type : world_source_binary::package_type);
	world_source::StoredRegion region;
	if (false == inRegions || false == world_source::ReadStoredRegion(bytes, region).empty())
		return;
	for (auto const &run : region.runs)
		countUses(run.pieces, wanted, definition, use);
}

} // namespace

std::vector<PackageUse> FindPackageUses(fs::path const &sceneryFolder, std::string_view const file, std::uint64_t const definition) {
	auto const wanted{world_source_record::Lowered(file)};
	std::map<fs::path, PackageUse> packages;
	std::error_code error;
	fs::recursive_directory_iterator entry{sceneryFolder / "source", fs::directory_options::skip_permission_denied, error};
	while (false == static_cast<bool>(error) && entry != fs::recursive_directory_iterator{}) {
		countUsesIn(*entry, wanted, definition, packages);
		entry.increment(error);
	}
	std::vector<PackageUse> uses;
	for (auto &[folder, use] : packages) {
		use.package = folder;
		if (use.uses + use.others > 0)
			uses.push_back(std::move(use));
	}
	return uses;
}

std::string TemplateNameFault(fs::path const &sceneryFolder, TemplateNames const &names, std::string_view const name, std::uint64_t const definition) {
	auto const lower{world_source_record::Lowered(name)};
	if (false == lower.ends_with(".inc") || lower.size() < 5 || lower.ends_with("/.inc"))
		return "a template needs a name";
	if (name.find_first_of(" \t;\"'()<>|?*:") != std::string_view::npos || name.find("//") != std::string_view::npos || name.find("..") != std::string_view::npos || name.front() == '/')
		return "a name of a template has no spaces nor special characters";
	auto const path{world_source_paths::In(sceneryFolder, name)};
	if (false == path.has_value())
		return "a name of a template has no spaces nor special characters";
	if (std::error_code error; fs::exists(*path, error))
		return "a file of the scenery has this name, and the game would read that one";
	if (auto const used{names.find(lower)}; used != names.end() && std::ranges::any_of(used->second, [definition](std::uint64_t const each) { return each != definition; }))
		return "another template has this name";
	return {};
}

std::string ProposedTemplateName(fs::path const &sceneryFolder, TemplateNames const &names, std::string_view const file, std::uint64_t const definition) {
	auto base{TemplateBase(file)};
	std::ranges::replace(base, '\\', '/');
	auto const stem{world_source_record::Lowered(base).ends_with(".inc") ? base.substr(0, base.size() - 4) : base};
	// a name which has a number already goes on from it
	auto const dash{stem.rfind('-')};
	std::size_t number{0};
	auto numbered{dash != std::string::npos && dash + 1 < stem.size() && stem.size() - dash <= 4};
	if (numbered) {
		auto const *const last{stem.data() + stem.size()};
		numbered = std::from_chars(stem.data() + dash + 1, last, number).ptr == last;
	}
	auto const start{numbered ? stem.substr(0, dash) : stem};
	for (auto next{numbered ? number + 1 : 2};; ++next) {
		if (auto name{std::format("{}-{}.inc", start, next)}; TemplateNameFault(sceneryFolder, names, name, definition).empty())
			return name;
		// a name which can't be put right by a number
		if (next > number + names.size() + 1000)
			return VariantFile(file, definition);
	}
}

std::vector<ScenarioUse> FindScenarioUses(fs::path const &sceneryFolder, std::string_view const file) {
	std::vector<ScenarioUse> uses;
	auto const wanted{world_source_record::Lowered(file)};
	eachScenario(sceneryFolder, [&uses, &wanted](std::string const &scenario, std::string const &text) {
		auto const instances{instancesOf(text)};
		auto const count{std::ranges::count_if(instances, [&wanted](InstanceEntry const &instance) { return world_source_record::Lowered(instance.file) == wanted; })};
		if (count > 0)
			uses.emplace_back(scenario, static_cast<std::size_t>(count));
	});
	std::ranges::sort(uses, {}, &ScenarioUse::scenario);
	return uses;
}

std::string BodyOfText(std::string text, std::vector<world_source_prefab::Declaration> const &declared, world_source_prefab_records::Body &body) {
	world_source_prefab::Definition definition;
	if (auto failure{world_source_prefab::MakeDefinition(std::move(text), &world_source_prefab::Noted, definition)}; false == failure.empty())
		return failure;
	auto made{world_source_prefab_records::MakeBody(definition)};
	for (auto const &declaration : declared) {
		auto const found{std::ranges::find(made.parameters, declaration.number, &world_source_prefab::Declaration::number)};
		if (found != made.parameters.end())
			*found = declaration;
		else if (false == declaration.name.empty() || declaration.fallback.has_value())
			made.parameters.push_back(declaration);
	}
	std::ranges::sort(made.parameters, {}, &world_source_prefab::Declaration::number);
	body = std::move(made);
	return {};
}

std::string StoreDefinition(fs::path const &sceneryFolder, world_source_prefab_records::Body const &body, std::uint64_t &name) {
	if (sceneryFolder.empty())
		return "the package isn't in the folder source/ of a folder of sceneries, which the store of the prefabs is in";
	if (auto fault{declaredFault(body.parameters)}; false == fault.empty())
		return fault;
	auto mended{body};
	if (auto fault{mendRecords(mended)}; false == fault.empty())
		return fault;
	world_source_prefab::Definition definition;
	if (auto const failure{world_source_prefab_records::MakeEdited(mended, &world_source_prefab::Noted, definition)}; false == failure.empty())
		return std::format("no definition can be made of it: {}", failure);
	// read back as the load reads it: the same records, no statement gone nor another begun (an end word or a comment in a value)
	auto const read{world_source_prefab_records::MakeBody(definition)};
	static_cast<void>(world_source_record::TakeCensus());
	if (recordTypes(read) != recordTypes(mended))
		return "the game would read its statements otherwise than the records here (a value holding a word which ends the statement, or a comment)";
	name = world_source_prefab::Name(definition);
	// stored as records (version 8) where no statement of it is text, as the compile stores it
	world_source_prefab_records::ToRecords(definition);
	static_cast<void>(world_source_prefab_records::TakeTemplateCensus());
	auto const store{fs::path{world_source_prefab::StoreName((sceneryFolder / "").generic_string(), name)}};
	std::error_code error;
	if (fs::exists(store, error))
		return {};
	fs::create_directories(store.parent_path(), error);
	if (error || false == WriteFileWhole(store, world_source_prefab::Pack(definition)))
		return std::format("the definition can't be written into the store of the prefabs ({})", store.generic_string());
	return {};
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
