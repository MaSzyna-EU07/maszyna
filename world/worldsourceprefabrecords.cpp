/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourceprefabrecords.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <format>
#include <map>
#include <memory>
#include <mutex>
#include <ranges>
#include <system_error>
#include <utility>
#include <variant>

namespace world_source_prefab_records {

namespace {

using world_source_prefab::ParameterType;
using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Parameter;
using world_source_record::Record;
using world_source_record::Scalar;
using world_source_record::TextTemplate;
using world_source_record::Value;

// a parameter stands in the template made into records as a number no template has, which the game reads as a number and as a word
// alike: -9876 and the number of the parameter in five digits
constexpr std::string_view sentinelHead{"-9876"};
constexpr std::size_t sentinelDigits{5};
constexpr std::uint32_t mostParameters{99999};
constexpr double sentinelBase{987600000.0};

std::string sentinel(std::uint32_t const number) {
	return std::format("{}{:05}", sentinelHead, number);
}

// the parameter whose sentinel the number is, 0 for none
std::uint32_t sentinelNumber(double const number) {
	auto const parameter{-number - sentinelBase};
	if (parameter < 1.0 || parameter > static_cast<double>(mostParameters) || parameter != std::floor(parameter))
		return 0;
	return static_cast<std::uint32_t>(parameter);
}

// where the next sentinel is in the text from Position on: its place and number, npos for none
std::pair<std::size_t, std::uint32_t> nextSentinel(std::string_view const text, std::size_t position) {
	for (position = text.find(sentinelHead, position); position != std::string_view::npos; position = text.find(sentinelHead, position + 1)) {
		auto const digits{text.substr(position + sentinelHead.size(), sentinelDigits)};
		std::uint32_t number{0};
		if (auto const [end, error]{std::from_chars(digits.data(), digits.data() + digits.size(), number)}; digits.size() == sentinelDigits && error == std::errc{} && end == digits.data() + digits.size() && number > 0)
			return {position, number};
	}
	return {std::string_view::npos, 0};
}

// the text with its sentinels as (pN) again
std::string parametersBack(std::string_view const text) {
	std::string result;
	std::size_t from{0};
	for (auto found{nextSentinel(text, 0)}; found.first != std::string_view::npos; found = nextSentinel(text, from)) {
		result.append(text.substr(from, found.first - from));
		result += std::format("(p{})", found.second);
		from = found.first + sentinelHead.size() + sentinelDigits;
	}
	result.append(text.substr(from));
	return result;
}

// the word with its sentinels as slots: a parameter for a word that is one, a text of parameters for a word holding them; none for none
std::optional<Scalar> slotOfWord(std::string_view const word) {
	TextTemplate made;
	std::size_t from{0};
	for (auto found{nextSentinel(word, 0)}; found.first != std::string_view::npos; found = nextSentinel(word, from)) {
		if (found.first > from)
			made.parts.emplace_back(std::string{word.substr(from, found.first - from)});
		made.parts.emplace_back(Parameter{found.second});
		from = found.first + sentinelHead.size() + sentinelDigits;
	}
	if (made.parts.empty())
		return std::nullopt;
	if (from < word.size())
		made.parts.emplace_back(std::string{word.substr(from)});
	if (made.parts.size() == 1)
		return Scalar{std::get<Parameter>(made.parts.front())};
	return Scalar{std::move(made)};
}

// the value with its sentinels as slots: false where a field can't hold one (no slots, a group, a list of vertices)
bool slotsOfValue(Field const &field, Value &value);

bool slotsOfScalar(Field const &field, Scalar &value) {
	std::optional<Scalar> slot;
	if (auto const *word{std::get_if<std::string>(&value)}; word != nullptr)
		slot = slotOfWord(*word);
	else if (auto const *number{std::get_if<double>(&value)}; number != nullptr && sentinelNumber(*number) != 0)
		slot = Parameter{sentinelNumber(*number)};
	else if (auto const *whole{std::get_if<std::int64_t>(&value)}; whole != nullptr && sentinelNumber(static_cast<double>(*whole)) != 0)
		slot = Parameter{sentinelNumber(static_cast<double>(*whole))};
	if (false == slot.has_value())
		return true;
	if (false == field.slots || (std::holds_alternative<TextTemplate>(*slot) && field.kind != FieldKind::text && field.kind != FieldKind::name))
		return false;
	value = std::move(*slot);
	return true;
}

bool slotsOfValue(Field const &field, Value &value) {
	if (std::ranges::any_of(value.numbers, [](double const number) { return sentinelNumber(number) != 0; }))
		return false;
	for (auto &item : value.items) {
		if (false == slotsOfScalar(field, item))
			return false;
	}
	for (auto &group : value.groups) {
		auto const members{field.Group()};
		for (std::size_t member = 0; member < group.size() && member < members.size(); ++member) {
			if (false == slotsOfValue(members[member], group[member]))
				return false;
		}
	}
	return true;
}

// the record of the template with its sentinels as slots; false if a sentinel is where no slot can be
bool slotsOfRecord(Record &record) {
	auto const *form{world_source_record::FormOf(record)};
	if (form == nullptr)
		return false;
	record.lead = parametersBack(record.lead);
	for (std::size_t index = 0; index < record.values.size() && index < form->fields.size(); ++index) {
		if (false == slotsOfValue(form->fields[index], record.values[index]))
			return false;
	}
	return true;
}

// the slots of a value filled with the words
void fillValue(Value &value, std::vector<std::string> const &words);

void fillScalar(Scalar &value, std::vector<std::string> const &words) {
	auto const word{[&words](std::uint32_t const number) { return number >= 1 && number <= words.size() ? words[number - 1] : std::format("(p{})", number); }};
	if (auto const *parameter{std::get_if<Parameter>(&value)}; parameter != nullptr) {
		value = word(parameter->number);
		return;
	}
	auto const *made{std::get_if<TextTemplate>(&value)};
	if (made == nullptr)
		return;
	std::string text;
	for (auto const &part : made->parts)
		text += std::holds_alternative<Parameter>(part) ? word(std::get<Parameter>(part).number) : std::get<std::string>(part);
	value = std::move(text);
}

void fillValue(Value &value, std::vector<std::string> const &words) {
	for (auto &item : value.items)
		fillScalar(item, words);
	for (auto &group : value.groups) {
		for (auto &member : group)
			fillValue(member, words);
	}
}

// the type a field gives a parameter in its slot
ParameterType typeOfField(Field const &field) {
	using enum ParameterType;
	if (field.kind == FieldKind::real || field.kind == FieldKind::integer)
		return number;
	if (field.kind != FieldKind::name)
		return text;
	constexpr std::array<std::pair<std::string_view, ParameterType>, 6> kinds{
	    {{"track", track}, {"model", model}, {"texture", texture}, {"event", event}, {"memory cell", memoryCell}, {"sound", sound}}};
	auto const found{std::ranges::find_if(kinds, [&field](auto const &kind) { return kind.first == field.refers; })};
	return found == kinds.end() ? name : found->second;
}

// the types the slots of the parameter in the value are of, added to Types
void typesOfValue(Field const &field, Value const &value, std::uint32_t const number, std::vector<ParameterType> &types) {
	for (auto const &item : value.items) {
		if (auto const *parameter{std::get_if<Parameter>(&item)}; parameter != nullptr && parameter->number == number)
			types.push_back(typeOfField(field));
		else if (auto const *made{std::get_if<TextTemplate>(&item)}; made != nullptr && std::ranges::any_of(made->parts, [number](auto const &part) {
			         return std::holds_alternative<Parameter>(part) && std::get<Parameter>(part).number == number;
		         }))
			types.push_back(field.kind == FieldKind::name ? typeOfField(field) : ParameterType::text);
	}
	for (auto const &group : value.groups) {
		auto const members{field.Group()};
		for (std::size_t member = 0; member < group.size() && member < members.size(); ++member)
			typesOfValue(members[member], group[member], number, types);
	}
}

// the text with the values declared for none in place of their (pN); the other (pN) stay, for the parser
std::string withFallbacks(std::string_view const text, std::map<std::uint32_t, std::string> const &fallbacks) {
	std::string result;
	std::size_t from{0};
	for (auto position{text.find("(p")}; position != std::string_view::npos; position = text.find("(p", position + 2)) {
		auto const close{text.find(')', position)};
		if (close == std::string_view::npos || position < from)
			continue;
		std::uint32_t number{0};
		auto const [end, error]{std::from_chars(text.data() + position + 2, text.data() + close, number)};
		auto const found{fallbacks.find(number)};
		if (error != std::errc{} || end != text.data() + close || found == fallbacks.end())
			continue;
		result.append(text.substr(from, position - from));
		result += found->second;
		from = close + 1;
	}
	result.append(text.substr(from));
	return result;
}

constexpr std::array<std::pair<ParameterType, std::string_view>, 10> typeNames{{{ParameterType::any, "any"},
                                                                                 {ParameterType::number, "number"},
                                                                                 {ParameterType::text, "text"},
                                                                                 {ParameterType::track, "track"},
                                                                                 {ParameterType::model, "model"},
                                                                                 {ParameterType::texture, "texture"},
                                                                                 {ParameterType::event, "event"},
                                                                                 {ParameterType::memoryCell, "memory cell"},
                                                                                 {ParameterType::sound, "sound"},
                                                                                 {ParameterType::name, "name"}}};

std::mutex &readLock() {
	static std::mutex lock;
	return lock;
}
std::map<std::string, std::shared_ptr<Body const>, std::less<>> &readBodies() {
	static std::map<std::string, std::shared_ptr<Body const>, std::less<>> bodies;
	return bodies;
}

} // namespace

Body MakeBody(world_source_prefab::Definition const &definition) {
	Body body;
	// the template with a sentinel in place of each (pN) of digits
	std::string marked;
	std::size_t from{0};
	auto const &bytes{definition.bytes};
	for (auto const &place : definition.places) {
		auto const offset{static_cast<std::size_t>(place.offset)};
		auto const close{bytes.find(')', offset)};
		if (auto const digits{std::string_view{bytes}.substr(offset + 2, close == std::string::npos ? 0 : close - offset - 2)}; offset < from || close == std::string::npos || place.parameter == 0 || place.parameter > mostParameters || digits.empty()
		    || false == std::ranges::all_of(digits, [](char const letter) { return letter >= '0' && letter <= '9'; }))
			continue;
		marked.append(bytes, from, offset - from);
		marked += sentinel(place.parameter);
		from = close + 1;
	}
	marked.append(bytes, from);
	for (auto &piece : world_source_record::RecordPieces(marked)) {
		if (piece.record.has_value() && false == slotsOfRecord(*piece.record)) {
			// a parameter where the record has no slot for it: the statement as text, its parameters back
			piece.text = parametersBack(world_source_record::Statement(*piece.record));
			piece.record.reset();
		}
		else if (false == piece.record.has_value())
			piece.text = parametersBack(piece.text);
		if (false == piece.record.has_value() && false == body.pieces.empty() && false == body.pieces.back().record.has_value())
			body.pieces.back().text += piece.text;
		else
			body.pieces.push_back(std::move(piece));
	}
	body.parameters = definition.declared;
	if (body.parameters.empty()) {
		for (std::uint32_t number = 1; number <= definition.parameters; ++number)
			body.parameters.push_back({number, {}, InferredType(body, number), std::nullopt});
	}
	return body;
}

world_source_prefab::ParameterType InferredType(Body const &body, std::uint32_t const number) {
	std::vector<ParameterType> types;
	for (auto const &piece : body.pieces) {
		auto const *form{piece.record.has_value() ? world_source_record::FormOf(*piece.record) : nullptr};
		if (form == nullptr)
			continue;
		for (std::size_t index = 0; index < piece.record->values.size() && index < form->fields.size(); ++index)
			typesOfValue(form->fields[index], piece.record->values[index], number, types);
	}
	if (types.empty() || std::ranges::any_of(types, [&types](ParameterType const type) { return type != types.front(); }))
		return ParameterType::any;
	return types.front();
}

std::string Instantiate(Body const &body, std::vector<std::string> const &values) {
	// the word of each parameter: its value; missing, the one declared for none, else as the parser has it: "none" when the directive
	// gives any value, the (pN) of the template when it gives none
	std::uint32_t highest{0};
	for (auto const &declaration : body.parameters)
		highest = std::max(highest, declaration.number);
	auto words{values};
	for (auto number{static_cast<std::uint32_t>(words.size()) + 1}; number <= highest; ++number)
		words.push_back(values.empty() ? std::format("(p{})", number) : std::string{"none"});
	std::map<std::uint32_t, std::string> fallbacks;
	for (auto const &declaration : body.parameters) {
		if (declaration.number > values.size() && declaration.fallback.has_value()) {
			words[declaration.number - 1] = *declaration.fallback;
			fallbacks.try_emplace(declaration.number, *declaration.fallback);
		}
	}
	std::string text;
	for (auto const &piece : body.pieces) {
		if (false == piece.record.has_value()) {
			// the values declared for none go into the text; the parser puts in those the directive gives
			text += fallbacks.empty() ? piece.text : withFallbacks(piece.text, fallbacks);
			continue;
		}
		auto filled{*piece.record};
		for (auto &value : filled.values)
			fillValue(value, words);
		text += world_source_record::Statement(filled);
	}
	return text;
}

std::string TemplateBytes(Body const &body) {
	return world_source_record::Text(body.pieces);
}

std::string MakeEdited(Body const &body, world_source_prefab::DefinitionMaker const nested, world_source_prefab::Definition &result) {
	world_source_prefab::Definition made;
	if (auto const failure{world_source_prefab::MakeDefinition(TemplateBytes(body), nested, made)}; false == failure.empty())
		return failure;
	made.declared = body.parameters;
	// declared as the template has them, (p1) to (pN) with no name nor value for none and the types of their fields: a definition of
	// the template alone, of version 6, which every build reading definitions reads
	auto const plain{[&body](world_source_prefab::Declaration const &declaration) {
		return declaration.name.empty() && false == declaration.fallback.has_value() && declaration.type == InferredType(body, declaration.number);
	}};
	if (auto const numbered{std::ranges::equal(made.declared, std::views::iota(std::uint32_t{1}, made.parameters + 1), {}, &world_source_prefab::Declaration::number)};
	    numbered && std::ranges::all_of(made.declared, plain))
		made.declared.clear();
	result = std::move(made);
	return {};
}

std::optional<std::size_t> NoteRead(std::string_view const file, world_source_prefab::Definition const &definition) {
	auto const name{world_source_prefab::NotedName(file)};
	{
		std::scoped_lock const lock{readLock()};
		if (readBodies().contains(name))
			return std::nullopt;
	}
	auto body{std::make_shared<Body const>(MakeBody(definition))};
	auto const records{static_cast<std::size_t>(std::ranges::count_if(body->pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value(); }))};
	std::scoped_lock const lock{readLock()};
	readBodies().insert_or_assign(name, std::move(body));
	return records;
}

void ForgetRead() {
	std::scoped_lock const lock{readLock()};
	readBodies().clear();
}

std::optional<std::string> InstanceText(std::string_view const file, std::vector<std::string> const &parameters) {
	std::shared_ptr<Body const> body;
	{
		std::scoped_lock const lock{readLock()};
		auto const found{readBodies().find(world_source_prefab::NotedName(file))};
		if (found == readBodies().end())
			return std::nullopt;
		body = found->second;
	}
	return Instantiate(*body, parameters);
}

std::string_view TypeName(ParameterType const type) {
	auto const found{std::ranges::find_if(typeNames, [type](auto const &entry) { return entry.first == type; })};
	return found == typeNames.end() ? std::string_view{"any"} : found->second;
}

std::optional<ParameterType> TypeOf(std::string_view const name) {
	auto const found{std::ranges::find_if(typeNames, [name](auto const &entry) { return entry.second == name; })};
	if (found == typeNames.end())
		return std::nullopt;
	return found->first;
}

} // namespace world_source_prefab_records
