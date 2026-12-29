/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourceprefab.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <charconv>
#include <cstdlib>
#include <format>
#include <mutex>
#include <unordered_map>
#include <utility>

#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"

namespace world_source_prefab {

namespace {

// the statements of the scenery made of more than one token, with the tokens ending them, as the loader reads them
// (state_serializer::preview_include() has the same)
// the end words of the nodes by their types, and of the other statements by their keywords
std::unordered_map<std::string_view, std::string_view> const &node_ends() {
	static std::unordered_map<std::string_view, std::string_view> const ends{
	    {"dynamic", "enddynamic"}, {"track", "endtrack"}, {"road", "endroad"}, {"junction", "endjunction"}, {"crossing", "endcrossing"}, {"spawn", "endspawn"},
	    {"despawn", "enddespawn"}, {"crosswalk", "endcrosswalk"}, {"traction", "endtraction"}, {"tractionpowersource", "end"}, {"model", "endmodel"},
	    {"triangles", "endtri"}, {"triangle_strip", "endtri"}, {"triangle_fan", "endtri"}, {"lines", "endline"}, {"line_strip", "endline"}, {"line_loop", "endline"},
	    {"memcell", "endmemcell"}, {"signal", "endsignal"}, {"eventlauncher", "end"}, {"sound", "endsound"}, {"powerline", "endpowerline"}, {"powerpole", "endpowerpole"},
	    {"suspension", "endsuspension"}, {"chain", "endchain"}, {"gantry", "endgantry"}, {"anchor", "endanchor"}, {"earthing", "endearthing"},
	    {"disconnector", "enddisconnector"}, {"substation", "endsubstation"}, {"sweep", "endsweep"}, {"trackpoint", "endtrackpoint"}};
	return ends;
}

std::unordered_map<std::string_view, std::string_view> const &statement_ends() {
	static std::unordered_map<std::string_view, std::string_view> const ends{
	    {"event", "endevent"}, {"trainset", "endtrainset"}, {"isolated", "endisolated"}, {"area", "endarea"}, {"assignment", "endassignment"}, {"atmo", "endatmo"},
	    {"camera", "endcamera"}, {"config", "endconfig"}, {"description", "enddescription"}, {"light", "endlight"}, {"sky", "endsky"}, {"weather", "endweather"},
	    {"test", "endtest"}, {"time", "endtime"}, {"terrain", "endterrain"}, {"heightmap_terrain", "endheightmap_terrain"}, {"editorterrain", "endeditorterrain"},
	    {"catenary", "endcatenary"}};
	return ends;
}

std::string_view node_end(std::string_view const type) {
	auto const found{node_ends().find(type)};
	return found == node_ends().end() ? std::string_view{} : found->second;
}

std::string_view statement_end(std::string_view const keyword) {
	auto const found{statement_ends().find(keyword)};
	return found == statement_ends().end() ? std::string_view{} : found->second;
}

bool geometry_type(std::string_view const type) {
	return type == "model" || type.starts_with("triangle") || type.starts_with("line");
}

std::string lower(std::string_view const text) {
	std::string result{text};
	std::ranges::transform(result, result.begin(), [](char const character) { return static_cast<char>(std::tolower(static_cast<unsigned char>(character))); });
	return result;
}

// what the parser passes over between the tokens (the break characters of cParser::readToken())
bool separating(std::string_view const text) {
	return std::ranges::all_of(text, [](char const character) { return character == ' ' || character == '\t' || character == '\r' || character == '\n' || character == ';'; });
}

// the tokens of a text as the loader's parser reads them, with their places in it
class Tokens {
public:
	explicit Tokens(std::string_view const text) : m_parser{std::string{text}} { m_parser.expandIncludes = false; }

	// the next token, as written; false at the end
	bool Next() {
		m_token = m_parser.getToken<std::string>(false);
		m_begin = static_cast<std::size_t>(m_parser.TokenBegin());
		m_end = static_cast<std::size_t>(m_parser.TokenEnd());
		return false == m_token.empty();
	}
	std::string const &Token() const { return m_token; }
	std::string Lower() const { return lower(m_token); }
	std::size_t Begin() const { return m_begin; }
	std::size_t End() const { return m_end; }
	// the tokens up to the one given, in lower case, that one included; false if the text ends first
	bool SkipUntil(std::string_view const end) {
		while (Next()) {
			if (Lower() == end)
				return true;
		}
		return false;
	}

private:
	cParser m_parser;
	std::string m_token;
	std::size_t m_begin{0};
	std::size_t m_end{0};
};

// the three numbers after a transformation keyword: none if one of them isn't a number (a place of a parameter in a template), all
// three read anyway; Read: false if the text ends first
template <typename Number> std::optional<std::array<Number, 3>> read_three(Tokens &tokens, bool &read) {
	std::array<Number, 3> numbers{};
	auto valid{true};
	read = true;
	for (auto &number : numbers) {
		if (false == tokens.Next()) {
			read = false;
			return std::nullopt;
		}
		auto const &token{tokens.Token()};
		valid = valid && std::from_chars(token.data(), token.data() + token.size(), number).ec == std::errc{};
	}
	return valid ? std::optional{numbers} : std::nullopt;
}

// a directive whose words the tokens give, the keyword read: its record, or the reason why it stays text. Text: the whole text, Begin:
// where the directive begins in it
struct directive_read {
	std::optional<Instance> instance;
	std::string refusal;
	std::size_t end{0};
	// the template it names, where a refused one names one file (TextUseName())
	std::string file;
};

directive_read read_directive(Tokens &tokens, std::string_view const text, std::size_t const begin) {
	directive_read result;
	std::vector<std::pair<std::size_t, std::size_t>> words{{tokens.Begin(), tokens.End()}};
	std::vector<std::string> values;
	while (tokens.Next()) {
		words.emplace_back(tokens.Begin(), tokens.End());
		if (tokens.Token() == "end")
			break;
		values.push_back(tokens.Token());
	}
	result.end = words.back().second;
	if (words.size() < 3 || text.substr(words.back().first, words.back().second - words.back().first) != "end") {
		result.refusal = "a directive without its end";
		return result;
	}
	Instance instance;
	instance.file = values.front();
	instance.parameters.assign(values.begin() + 1, values.end());
	result.file = instance.file;
	if (text.substr(begin, words.front().second - begin) != "include") {
		result.refusal = "a directive of another form";
		return result;
	}
	bool spaces{true};
	for (std::size_t word = 1; word < words.size(); ++word) {
		auto const separator{text.substr(words[word - 1].second, words[word].first - words[word - 1].second)};
		if (auto const written{text.substr(words[word].first, words[word].second - words[word].first)}; separator.empty() || false == separating(separator) || (word + 1 < words.size() && written != values[word - 1])) {
			// a comment or a quote in the directive: its words aren't what the parser reads
			result.refusal = "a directive of another form";
			return result;
		}
		spaces = spaces && separator == " ";
		instance.separators.emplace_back(separator);
	}
	if (spaces)
		instance.separators.clear();
	if (instance.file.starts_with('[')) {
		result.refusal = "a random set";
		result.file.clear();
		return result;
	}
	if (instance.file.starts_with('$') || instance.file.find("(p") != std::string::npos) {
		result.refusal = "a file named by a parameter or with $";
		result.file.clear();
		return result;
	}
	auto file{instance.file};
	std::ranges::replace(file, '\\', '/');
	instance.traction = file.find("tr/") != std::string::npos || file.find("tra/") != std::string::npos;
	result.instance = std::move(instance);
	return result;
}

// the editor's marks right ahead of the place, not before From: the whole lines starting with //$ which end where the place begins at
// the start of a line
std::size_t marks_begin(std::string_view const text, std::size_t const from, std::size_t const place) {
	if (place > from && text[place - 1] != '\n')
		return place;
	auto begin{place};
	while (begin > from) {
		// the line which ends right before the place: its line end at begin - 1
		auto const newline{text.substr(from, begin - 1 - from).rfind('\n')};
		auto const start{newline == std::string_view::npos ? from : from + newline + 1};
		if (false == text.substr(start, begin - start).starts_with("//$"))
			break;
		begin = start;
	}
	return begin;
}

// what goes on through the statements of a text: whether the last rotation it sets isn't 0 0 0 (or isn't known, given by a parameter)
struct scan_state {
	bool turned{false};
};

// a transformation statement of the keyword read
bool read_transformation(Tokens &tokens, std::string_view const keyword, scan_state &state) {
	auto read{false};
	auto const numbers{read_three<float>(tokens, read)};
	if (keyword == "rotate")
		state.turned = false == numbers.has_value() || *numbers != std::array<float, 3>{};
	return read;
}

// a node statement read up to its end, as skip_statement()
bool skip_node(Tokens &tokens, std::vector<Statement> *statements) {
	std::array<std::string, 4> header;
	for (auto &word : header) {
		if (false == tokens.Next())
			return false;
		word = tokens.Token();
	}
	auto const type{lower(header[3])};
	auto const end{node_end(type)};
	if (end.empty())
		return false;
	if (statements != nullptr)
		statements->push_back({geometry_type(type) ? StatementKind::geometry : StatementKind::logic, type, header[2]});
	return tokens.SkipUntil(end);
}

// the statement of the keyword read, up to its end; false where the text holds something the scan doesn't know, the rest of it then text
bool skip_statement(Tokens &tokens, std::string const &keyword, scan_state &state, std::vector<Statement> *statements) {
	if (keyword == "origin" || keyword == "rotate" || keyword == "scale") {
		if (statements != nullptr)
			statements->push_back({StatementKind::transformation, keyword, {}});
		return read_transformation(tokens, keyword, state);
	}
	if (keyword == "endorigin" || keyword == "endscale" || keyword == "group" || keyword == "endgroup" || keyword == "firstinit") {
		if (statements != nullptr)
			statements->push_back({StatementKind::transformation, keyword, {}});
		return true;
	}
	if (keyword == "lua")
		return tokens.Next();
	if (keyword == "node") {
		return skip_node(tokens, statements);
	}
	auto const end{statement_end(keyword)};
	if (end.empty())
		return false;
	if (statements != nullptr) {
		std::string name;
		if (keyword == "event" && tokens.Next())
			name = tokens.Token();
		statements->push_back({StatementKind::logic, keyword, name});
		if (keyword == "event" && lower(name) == end)
			return true;
	}
	return tokens.SkipUntil(end);
}

std::mutex &census_lock() {
	static std::mutex lock;
	return lock;
}
Census &census() {
	static Census counted;
	return counted;
}
void count_kept(std::string const &reason, std::string_view const file) {
	std::scoped_lock const lock{census_lock()};
	++census().kept[reason];
	if (file.empty())
		census().unnamedTextUse = true;
	else
		census().textUses.insert(TextUseName(file));
}
void count_instance(Instance const &instance) {
	auto hash{Hash(instance.file)};
	for (auto const &parameter : instance.parameters)
		hash = world_logic_cache::fnv1a(parameter, world_logic_cache::fnv1a(std::string_view{"\0", 1}, hash));
	std::scoped_lock const lock{census_lock()};
	++census().instances;
	++census().uses[instance.definition];
	census().parameterSets[instance.definition].insert(hash);
}

// the kinds of the values of the parameters of a typed instance record
constexpr std::uint8_t text_value{0};
constexpr std::uint8_t real_value{1};
constexpr std::uint8_t whole_value{2};

// the value as a number where its shortest form gives its spelling back: false where it is written as a text
bool writeNumber(world_source_binary::FieldWriter &fields, std::string const &value) {
	std::int64_t whole{0};
	if (auto const [end, error]{std::from_chars(value.data(), value.data() + value.size(), whole)}; error == std::errc{} && end == value.data() + value.size()
	                                                                                                && world_source_record::Word(whole) == value) {
		fields.U8(whole_value);
		fields.U64(static_cast<std::uint64_t>(whole));
		return true;
	}
	if (double real{0.0}; world_source_record::PlainNumber(value, real) && world_source_record::Word(real) == value) {
		fields.U8(real_value);
		fields.F64(real);
		return true;
	}
	return false;
}

std::optional<std::string> readValue(world_source_binary::FieldReader &fields) {
	switch (fields.U8()) {
	case text_value:
		return std::string{fields.Text()};
	case real_value:
		return world_source_record::Word(fields.F64());
	case whole_value:
		return world_source_record::Word(static_cast<std::int64_t>(fields.U64()));
	default:
		return std::nullopt;
	}
}

std::atomic<DefinitionMaker> &maker() {
	static std::atomic<DefinitionMaker> made{nullptr};
	return made;
}
// what the maker gave, by the name of the file as the directive gives it
std::mutex &made_lock() {
	static std::mutex lock;
	return lock;
}
std::map<std::string, std::optional<std::uint64_t>, std::less<>> &made_files() {
	static std::map<std::string, std::optional<std::uint64_t>, std::less<>> files;
	return files;
}

// the definitions of the instances read, by the name of their files, in lower case with forward slashes, in the order they were read;
// and the files whose records named more than one, logged
struct noted_files {
	std::map<std::string, std::vector<std::uint64_t>, std::less<>> definitions;
	std::set<std::string, std::less<>> logged;
};
// the definitions Noted() gives alone on this thread (OnlyDefinitions), none for those noted
std::map<std::string, std::uint64_t, std::less<>> const *&only_definitions() {
	thread_local std::map<std::string, std::uint64_t, std::less<>> const *definitions{nullptr};
	return definitions;
}

std::mutex &noted_lock() {
	static std::mutex lock;
	return lock;
}
noted_files &noted() {
	static noted_files files;
	return files;
}
std::string noted_name(std::string_view const file) {
	auto name{lower(file)};
	std::ranges::replace(name, '\\', '/');
	return name;
}

// how deep the definitions being made are nested on this thread: a template which includes itself has no definition
std::size_t &nesting() {
	thread_local std::size_t depth{0};
	return depth;
}
constexpr std::size_t nesting_limit{16};


// the fields of the declared parameters of a definition: their count, then each its number, name, type and value without one
std::string declarationFields(std::vector<Declaration> const &declared) {
	world_source_binary::FieldWriter fields;
	fields.U32(static_cast<std::uint32_t>(declared.size()));
	for (auto const &declaration : declared) {
		fields.U32(declaration.number);
		fields.Text(declaration.name);
		fields.U8(static_cast<std::uint8_t>(declaration.type));
		fields.U8(declaration.fallback.has_value() ? 1 : 0);
		fields.Text(declaration.fallback.value_or(std::string{}));
	}
	return fields.Bytes();
}

bool readDeclarations(world_source_binary::FieldReader &fields, std::vector<Declaration> &declared) {
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
		Declaration declaration;
		declaration.number = fields.U32();
		if (declaration.number == 0 || declaration.number > parameter_limit)
			return false;
		declaration.name = fields.Text();
		auto const type{fields.U8()};
		if (type > last_parameter_type)
			return false;
		declaration.type = static_cast<ParameterType>(type);
		auto const fallback{fields.U8() != 0};
		auto const value{fields.Text()};
		if (fallback)
			declaration.fallback = std::string{value};
		declared.push_back(std::move(declaration));
	}
	return false == fields.Failed();
}

} // namespace

std::string_view NodeEnd(std::string_view const type) {
	return node_end(type);
}

std::string_view StatementEnd(std::string_view const keyword) {
	return statement_end(keyword);
}

std::uint64_t Hash(std::string_view const bytes) {
	return world_logic_cache::fnv1a(bytes);
}

std::uint64_t Name(Definition const &definition) {
	auto name{definition.bytes.empty() && false == definition.body.empty() ? definition.source : Hash(definition.bytes)};
	for (auto const &nested : definition.nested) {
		std::array<char, sizeof(std::uint64_t)> bytes{};
		for (std::size_t index = 0; index < bytes.size(); ++index)
			bytes[index] = static_cast<char>((nested.definition >> (8 * index)) & 0xff);
		name = world_logic_cache::fnv1a(std::string_view{bytes.data(), bytes.size()}, name);
	}
	if (false == definition.declared.empty())
		name = world_logic_cache::fnv1a(declarationFields(definition.declared), name);
	if (definition.category.has_value()) {
		std::array const bytes{'c', static_cast<char>(*definition.category)};
		name = world_logic_cache::fnv1a(std::string_view{bytes.data(), bytes.size()}, name);
	}
	return name;
}

std::string Directive(Instance const &instance) {
	auto text{instance.marks};
	text += "include";
	std::vector<std::string_view> words{instance.file};
	words.insert(words.end(), instance.parameters.begin(), instance.parameters.end());
	words.emplace_back("end");
	for (std::size_t word = 0; word < words.size(); ++word) {
		text += instance.separators.empty() ? std::string_view{" "} : std::string_view{instance.separators[word]};
		text += words[word];
	}
	return text;
}

void Write(world_source_binary::FieldWriter &fields, Instance const &instance, bool const typed) {
	fields.U64(instance.definition);
	fields.Text(instance.file);
	fields.U32(static_cast<std::uint32_t>(instance.parameters.size()));
	std::size_t numbers{0};
	for (auto const &parameter : instance.parameters) {
		if (typed && writeNumber(fields, parameter))
			++numbers;
		else if (typed) {
			fields.U8(text_value);
			fields.Text(parameter);
		}
		else
			fields.Text(parameter);
	}
	if (typed) {
		std::scoped_lock const lock{census_lock()};
		census().numbers += numbers;
		census().texts += instance.parameters.size() - numbers;
	}
	fields.Text(instance.marks);
	// what separates the words, only where it isn't one space each; the traction; and the mark which keeps it, which a build before it
	// reads past
	fields.U8(static_cast<std::uint8_t>((instance.separators.empty() ? 0 : 1) | (instance.traction ? 2 : 0) | (instance.keep ? 4 : 0)));
	for (auto const &separator : instance.separators)
		fields.Text(separator);
}

bool Read(world_source_binary::FieldReader &fields, Instance &instance, bool const typed) {
	instance.definition = fields.U64();
	instance.file = fields.Text();
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
		if (false == typed) {
			instance.parameters.emplace_back(fields.Text());
			continue;
		}
		auto value{readValue(fields)};
		if (false == value.has_value())
			return false;
		instance.parameters.push_back(std::move(*value));
	}
	instance.marks = fields.Text();
	std::uint32_t const flags{fields.U8()};
	instance.traction = (flags & 2) != 0;
	instance.keep = (flags & 4) != 0;
	if ((flags & 1) != 0) {
		// one between the words: include, the file, each parameter, end
		for (std::size_t word = 0; word < instance.parameters.size() + 2 && false == fields.Failed(); ++word)
			instance.separators.emplace_back(fields.Text());
	}
	return false == fields.Failed();
}

std::string Text(std::vector<Piece> const &pieces) {
	std::string text;
	for (auto const &piece : pieces)
		text += piece.instance.has_value() ? Directive(*piece.instance) : piece.text;
	return text;
}

void MakeDefinitions(DefinitionMaker const made) {
	std::scoped_lock const lock{made_lock()};
	maker().store(made);
	made_files().clear();
}

DefinitionMaker Maker() {
	return maker().load();
}

std::optional<std::uint64_t> Made(std::string const &file) {
	// a template the records read name keeps that definition: the editor saves the regions it changed with the definitions of those it
	// didn't, whether the template is there or not, also with no maker (world.binary.standalone off)
	if (auto const noted{Noted(file)}; noted.has_value())
		return noted;
	auto const make{Maker()};
	if (make == nullptr)
		return std::nullopt;
	{
		std::scoped_lock const lock{made_lock()};
		if (auto const found{made_files().find(file)}; found != made_files().end())
			return found->second;
	}
	// not under the lock: the maker asks for the templates the template includes
	auto const definition{make(file)};
	std::scoped_lock const lock{made_lock()};
	return made_files().try_emplace(file, definition).first->second;
}

std::string MakeDefinition(std::string bytes, DefinitionMaker const nested, Definition &result) {
	if (nesting() >= nesting_limit)
		return "templates nested too deep";
	++nesting();
	struct Leave {
		Leave() = default;
		Leave(Leave const &) = delete;
		Leave &operator=(Leave const &) = delete;
		~Leave() { --nesting(); }
	};
	Leave const left;
	Definition made;
	for (auto place{bytes.find("(p")}; place != std::string::npos; place = bytes.find("(p", place + 2)) {
		auto const close{bytes.find(')', place)};
		if (close == std::string::npos)
			break;
		// as the parser reads the number of a parameter (cParser::substituteParameters())
		auto const number{static_cast<std::uint32_t>(std::atoi(bytes.substr(place + 2, close - place - 2).c_str()))};
		made.places.push_back({place, number});
		if (number <= parameter_limit)
			made.parameters = std::max(made.parameters, number);
	}
	// every template it includes, wherever the directive is: the parser opens one at any token, inside a statement too
	Tokens all{bytes};
	while (all.Next()) {
		if (all.Lower() != "include")
			continue;
		auto const directive{read_directive(all, bytes, all.Begin())};
		if (false == directive.instance.has_value())
			return std::format("it includes a template by {}", directive.refusal);
		auto const &included{directive.instance->file};
		if (std::ranges::any_of(made.nested, [&included](Nested const &other) { return other.file == included; }))
			continue;
		auto const definition{nested != nullptr ? nested(included) : std::nullopt};
		if (false == definition.has_value())
			return std::format("the template \"{}\" it includes has no definition", included);
		made.nested.emplace_back(included, *definition);
	}
	// its statements, as far as the scan knows them
	Tokens tokens{bytes};
	scan_state state;
	while (tokens.Next()) {
		auto const keyword{tokens.Lower()};
		if (keyword == "include") {
			auto const directive{read_directive(tokens, bytes, tokens.Begin())};
			made.statements.emplace_back(StatementKind::include, keyword, directive.instance.has_value() ? directive.instance->file : std::string{});
			continue;
		}
		if (false == skip_statement(tokens, keyword, state, &made.statements))
			break;
	}
	made.leavesRotation = state.turned;
	made.bytes = std::move(bytes);
	result = std::move(made);
	return {};
}

std::string StoreName(std::string const &sceneryFolder, std::uint64_t const definition) {
	return std::format("{}source/prefabs/{:016x}.eu07", sceneryFolder, definition);
}

std::string Pack(Definition const &definition) {
	world_source_binary::FieldWriter fields;
	fields.U32(definition.parameters);
	fields.U32(static_cast<std::uint32_t>(definition.places.size()));
	for (auto const &[offset, parameter] : definition.places) {
		fields.U64(offset);
		fields.U32(parameter);
	}
	fields.U32(static_cast<std::uint32_t>(definition.statements.size()));
	for (auto const &[kind, keyword, name] : definition.statements) {
		fields.U8(static_cast<std::uint8_t>(kind));
		fields.Text(keyword);
		fields.Text(name);
	}
	fields.U32(static_cast<std::uint32_t>(definition.nested.size()));
	for (auto const &[file, hash] : definition.nested) {
		fields.Text(file);
		fields.U64(hash);
	}
	fields.U8(definition.leavesRotation ? 1 : 0);
	if (definition.category.has_value()) {
		// of version 9: whether its body is records, then the fields of version 8 or 7, and the category
		auto const records{false == definition.body.empty()};
		fields.U8(records ? 1 : 0);
		if (records)
			fields.U64(definition.source);
		auto const &body{records ? definition.body : definition.bytes};
		fields.U64(body.size());
		auto end{declarationFields(definition.declared)};
		end += static_cast<char>(*definition.category);
		return world_source_binary::Pack(definition_type, {fields.Bytes(), body, end}, world_source_binary::category_version);
	}
	if (false == definition.body.empty()) {
		// of records: the hash of the text in place of the text, the body, the declared parameters (none: a count of 0)
		fields.U64(definition.source);
		fields.U64(definition.body.size());
		auto const declared{declarationFields(definition.declared)};
		return world_source_binary::Pack(definition_type, {fields.Bytes(), definition.body, declared}, world_source_binary::prefab_record_version);
	}
	fields.U64(definition.bytes.size());
	if (definition.declared.empty())
		return world_source_binary::Pack(definition_type, {fields.Bytes(), definition.bytes}, world_source_binary::prefab_version);
	// the declared parameters after the bytes, in a file of version 7
	auto const declared{declarationFields(definition.declared)};
	return world_source_binary::Pack(definition_type, {fields.Bytes(), definition.bytes, declared}, world_source_binary::record_version);
}

std::string Unpack(std::string_view const packed, std::uint64_t const definition, Definition &result) {
	std::string unpacked;
	std::uint32_t version{0};
	if (auto const failure{world_source_binary::Unpack(packed, definition_type, unpacked, &version)}; false == failure.empty())
		return failure;
	world_source_binary::FieldReader fields{unpacked};
	Definition read;
	// one stored before the limit may have a broken number as its highest
	read.parameters = std::min(fields.U32(), parameter_limit);
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
		auto const offset{fields.U64()};
		read.places.push_back({offset, fields.U32()});
	}
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
		auto const kind{fields.U8()};
		if (kind > static_cast<std::uint8_t>(StatementKind::include))
			return "its fields are broken";
		std::string keyword{fields.Text()};
		read.statements.emplace_back(static_cast<StatementKind>(kind), std::move(keyword), std::string{fields.Text()});
	}
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
		std::string file{fields.Text()};
		read.nested.emplace_back(std::move(file), fields.U64());
	}
	read.leavesRotation = fields.U8() != 0;
	auto const categorised{version >= world_source_binary::category_version};
	if (categorised ? fields.U8() != 0 : version == world_source_binary::prefab_record_version) {
		read.source = fields.U64();
		read.body = fields.Text();
		if (read.body.empty())
			return "its fields are broken";
	}
	else
		read.bytes = fields.Text();
	if (version >= world_source_binary::record_version && false == readDeclarations(fields, read.declared))
		return "its fields are broken";
	if (categorised)
		read.category = static_cast<budget_category::Category>(fields.U8());
	if (false == fields.Done())
		return "its fields are broken";
	if (Name(read) != definition)
		return "its bytes aren't those of its name";
	result = std::move(read);
	return {};
}

std::string TextUseName(std::string_view const file) {
	std::string name{file};
	std::ranges::replace(name, '\\', '/');
	std::ranges::transform(name, name.begin(), [](unsigned char const letter) { return static_cast<char>(std::tolower(letter)); });
	return name;
}

void CountTextUses(std::string_view const text, Census &counted) {
	// a word "include" is rare outside the directives: the text of a terrain file isn't parsed for nothing
	if (std::ranges::search(text, std::string_view{"nclude"}, [](char const left, char const right) { return std::tolower(static_cast<unsigned char>(left)) == right; }).empty())
		return;
	Tokens tokens{text};
	while (tokens.Next()) {
		if (tokens.Lower() != "include")
			continue;
		auto const directive{read_directive(tokens, text, tokens.Begin())};
		auto const &file{directive.instance.has_value() ? directive.instance->file : directive.file};
		if (file.empty())
			counted.unnamedTextUse = true;
		else
			counted.textUses.insert(TextUseName(file));
	}
}

void CountTextUses(std::string_view const text) {
	Census counted;
	CountTextUses(text, counted);
	std::scoped_lock const lock{census_lock()};
	census().textUses.merge(counted.textUses);
	census().unnamedTextUse = census().unnamedTextUse || counted.unnamedTextUse;
}

Census TakeCensus() {
	std::scoped_lock const lock{census_lock()};
	return std::exchange(census(), Census{});
}

std::vector<Piece> Pieces(std::string_view const text) {
	std::vector<Piece> pieces;
	Tokens tokens{text};
	scan_state state;
	// where the text not yet in a piece begins
	std::size_t from{0};
	while (tokens.Next()) {
		if (auto const keyword{tokens.Lower()}; keyword != "include") {
			auto const statement{tokens.Begin()};
			if (false == skip_statement(tokens, keyword, state, nullptr)) {
				// the rest stays text: the templates its directives name are read from their files
				CountTextUses(text.substr(statement));
				break;
			}
			continue;
		}
		auto const begin{tokens.Begin()};
		auto directive{read_directive(tokens, text, begin)};
		if (false == directive.instance.has_value()) {
			count_kept(directive.refusal, directive.file);
			continue;
		}
		auto &instance{*directive.instance};
		auto const known{Made(instance.file)};
		if (false == known.has_value()) {
			count_kept("a template with no definition (not there, or including one by a parameter)", instance.file);
			continue;
		}
		instance.definition = *known;
		auto const marked{marks_begin(text, from, begin)};
		instance.marks = text.substr(marked, begin - marked);
		if (Directive(instance) != text.substr(marked, directive.end - marked)) {
			count_kept("a directive of another form", instance.file);
			continue;
		}
		if (marked > from)
			pieces.emplace_back(std::string{text.substr(from, marked - from)}, std::nullopt);
		count_instance(instance);
		pieces.push_back({{}, std::move(instance)});
		from = directive.end;
	}
	if (from < text.size() || pieces.empty())
		pieces.emplace_back(std::string{text.substr(from)}, std::nullopt);
	return pieces;
}

void Note(std::string const &file, std::uint64_t const definition) {
	std::scoped_lock const lock{noted_lock()};
	auto &definitions{noted().definitions[noted_name(file)]};
	if (std::ranges::find(definitions, definition) == definitions.end())
		definitions.push_back(definition);
}

void Unnote(std::string const &file, std::uint64_t const definition) {
	std::scoped_lock const lock{noted_lock()};
	auto const found{noted().definitions.find(noted_name(file))};
	if (found == noted().definitions.end())
		return;
	std::erase(found->second, definition);
	if (found->second.empty())
		noted().definitions.erase(found);
}

void Forget() {
	std::scoped_lock const lock{noted_lock()};
	noted() = {};
	budget_category::Forget();
}

OnlyDefinitions::OnlyDefinitions(std::map<std::string, std::uint64_t, std::less<>> definitions)
    : m_definitions{std::move(definitions)}, m_before{std::exchange(only_definitions(), &m_definitions)} {}

OnlyDefinitions::~OnlyDefinitions() {
	only_definitions() = m_before;
}

std::optional<std::uint64_t> Noted(std::string const &file) {
	if (auto const *const only{only_definitions()}; only != nullptr) {
		auto const own{only->find(noted_name(file))};
		return own == only->end() ? std::nullopt : std::optional{own->second};
	}
	std::scoped_lock const lock{noted_lock()};
	auto const found{noted().definitions.find(noted_name(file))};
	if (found == noted().definitions.end())
		return std::nullopt;
	return found->second.front();
}

bool ReadNoted(std::string const &sceneryFolder, std::string const &name, std::function<std::string(std::string const &)> const &path, std::string &bytes, Definition *const definitionRead, bool const text) {
	if (false == name.starts_with(sceneryFolder))
		return false;
	std::uint64_t definition{0};
	{
		std::scoped_lock const lock{noted_lock()};
		auto const file{noted_name(std::string_view{name}.substr(sceneryFolder.size()))};
		auto const found{noted().definitions.find(file)};
		if (found == noted().definitions.end())
			return false;
		definition = found->second.front();
		if (found->second.size() > 1 && noted().logged.insert(file).second)
			ErrorLog(std::format(R"(Bad world source: the packages read name {} definitions of the template "{}"; the first one read, {:016x}, is used)",
			                     found->second.size(), file, definition));
	}
	std::string packed;
	auto const file{path(StoreName(sceneryFolder, definition))};
	if (false == world_source::ReadBytes(file, packed))
		return false;
	Definition read;
	if (auto const failure{Unpack(packed, definition, read)}; false == failure.empty()) {
		ErrorLog(std::format(R"(Bad world source: the definition of the prefab "{}" can't be read: {})", file, failure));
		return false;
	}
	// a definition of records holds no text: the text of its records, for every caller (the parser, Export to .scn). one whose records
	// can't be read (a newer layout) gives none, so that the stored file of the template is tried
	if (false == read.body.empty()) {
		if (std::vector<world_source_record::Piece> pieces; false == world_source_prefab_records::UnpackBody(read.body, pieces).empty()) {
			ErrorLog(std::format(R"(Bad world source: the records of the definition of the prefab "{}" can't be read)", file));
			return false;
		}
		if (text)
			read.bytes = world_source_prefab_records::TextOf(read);
	}
	for (auto const &[nestedfile, nesteddefinition] : read.nested)
		Note(nestedfile, nesteddefinition);
	if (read.category.has_value())
		budget_category::NoteTemplate(std::string_view{name}.substr(sceneryFolder.size()), *read.category);
	bytes = std::move(read.bytes);
	if (definitionRead != nullptr) {
		read.bytes = bytes;
		*definitionRead = std::move(read);
	}
	return true;
}

bool IsEndWord(std::string_view const word) {
	// "end" alone ends a directive and a few nodes: a word too common to tell a statement by
	auto const ends{[word](auto const &listed) { return std::ranges::any_of(listed, [word](auto const &entry) { return entry.second == word; }); }};
	return word != "end" && (ends(node_ends()) || ends(statement_ends()));
}

std::string NotedName(std::string_view const file) {
	return noted_name(file);
}

} // namespace world_source_prefab
