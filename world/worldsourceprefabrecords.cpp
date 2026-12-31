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
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <ranges>
#include <system_error>
#include <utility>
#include <variant>

#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/worldsourcebinary.h"

namespace world_source_prefab_records {

namespace {

using world_source_prefab::ParameterType;
using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Parameter;
using world_source_record::Record;
using world_source_record::Scalar;
using world_source_record::NumberSlot;
using world_source_record::TextTemplate;
using world_source_record::Value;

// a parameter stands in the template made into records as a number no template has, which the game reads as a number and as a word
// alike: -9876 and the number of the parameter in five digits
constexpr std::string_view sentinelHead{"-9876"};
constexpr std::size_t sentinelDigits{5};
constexpr std::uint32_t mostParameters{99999};
constexpr double sentinelBase{987600000.0};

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

// the value with its sentinels as slots: false where a field can't hold one (no slots, a group, a list of vertices)
bool slotsOfValue(Field const &field, Value &value);

bool slotsOfScalar(Field const &field, Scalar &value) {
	std::optional<Scalar> slot;
	if (auto const *word{std::get_if<std::string>(&value)}; word != nullptr)
		slot = world_source_record::SlotOfWord(*word);
	else if (auto const *number{std::get_if<double>(&value)}; number != nullptr && sentinelNumber(*number) != 0)
		slot = Parameter{sentinelNumber(*number)};
	else if (auto const *whole{std::get_if<std::int64_t>(&value)}; whole != nullptr && sentinelNumber(static_cast<double>(*whole)) != 0)
		slot = Parameter{sentinelNumber(static_cast<double>(*whole))};
	if (false == slot.has_value())
		return true;
	if (false == field.slots)
		return false;
	value = std::move(*slot);
	return true;
}

bool slotsOfValue(Field const &field, Value &value) {
	// a parameter alone in a number of a list of vertices: a slot, 0 in its place
	for (std::size_t index = 0; index < value.numbers.size(); ++index) {
		if (auto const parameter{sentinelNumber(value.numbers[index])}; parameter != 0) {
			value.numberSlots.emplace_back(index, Parameter{parameter});
			value.numbers[index] = 0.;
		}
	}
	std::ranges::sort(value.numberSlots, {}, &NumberSlot::number);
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
	// the numbers of the slots as the words of the values: the text of the number in its place
	for (auto &slot : value.numberSlots) {
		Scalar filled{std::visit([](auto const &held) { return Scalar{held}; }, slot.value)};
		fillScalar(filled, words);
		if (auto const *text{std::get_if<std::string>(&filled)}; text != nullptr)
			slot.value = TextTemplate{{*text}};
	}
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

std::mutex &templateLock() {
	static std::mutex lock;
	return lock;
}
TemplateCensus &templateCensus() {
	static TemplateCensus census;
	return census;
}

std::mutex &readLock() {
	static std::mutex lock;
	return lock;
}
std::map<std::string, std::shared_ptr<Body const>, std::less<>> &readBodies() {
	static std::map<std::string, std::shared_ptr<Body const>, std::less<>> bodies;
	return bodies;
}

// the parameters of the body: those the definition declares, or else (p1) to (pN) with no name, typed by the fields of their slots
void addParameters(world_source_prefab::Definition const &definition, Body &body) {
	body.parameters = definition.declared;
	if (false == body.parameters.empty())
		return;
	for (std::uint32_t number = 1; number <= definition.parameters; ++number)
		body.parameters.push_back({number, {}, InferredType(body, number), std::nullopt});
}

// the kinds of the pieces of a packed body
constexpr std::uint8_t textPiece{0};
constexpr std::uint8_t recordPiece{1};

// whether a record would write the value in quotes, or holds some: quoted words keep their case, while the parser lowers what it puts
// in for a (pN) where it lowers the word
bool isQuoted(std::string_view const value) {
	return value.empty() || value.find_first_of(" \t\r\n;\"") != std::string_view::npos || value.find("//") != std::string_view::npos || value.find("/*") != std::string_view::npos;
}

// the template with a sentinel in place of each (pN) of digits
std::string markedText(world_source_prefab::Definition const &definition) {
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
		marked += world_source_record::SentinelWord(place.parameter);
		from = close + 1;
	}
	marked.append(bytes, from);
	return marked;
}

using Counts = std::map<std::uint32_t, std::size_t>;

// the sentinels of the text by the numbers of their parameters, each as often as it stands there
void countSentinels(std::string_view const text, Counts &counts) {
	for (auto found{nextSentinel(text, 0)}; found.first != std::string_view::npos; found = nextSentinel(text, found.first + sentinelHead.size() + sentinelDigits))
		++counts[found.second];
}

// the parameters of the words of a statement as the parser reads them; those of its comments aren't read
Counts parametersOfWords(std::string_view const statement) {
	Counts counts;
	cParser parser{std::string{statement}, cParser::buffer_TEXT};
	parser.expandIncludes = false;
	for (auto word{parser.getToken<std::string>(false)}; false == word.empty(); word = parser.getToken<std::string>(false))
		countSentinels(word, counts);
	return counts;
}

void countParts(TextTemplate const &made, Counts &counts) {
	for (auto const &part : made.parts) {
		if (auto const *parameter{std::get_if<Parameter>(&part)}; parameter != nullptr)
			++counts[parameter->number];
	}
}

// the slots of the value by the numbers of their parameters
void countSlots(Value const &value, Counts &counts) {
	for (auto const &item : value.items) {
		if (auto const *parameter{std::get_if<Parameter>(&item)}; parameter != nullptr)
			++counts[parameter->number];
		else if (auto const *made{std::get_if<TextTemplate>(&item)}; made != nullptr)
			countParts(*made, counts);
	}
	for (auto const &slot : value.numberSlots) {
		if (auto const *parameter{std::get_if<Parameter>(&slot.value)}; parameter != nullptr)
			++counts[parameter->number];
		else
			countParts(std::get<TextTemplate>(slot.value), counts);
	}
	for (auto const &group : value.groups) {
		for (auto const &member : group)
			countSlots(member, counts);
	}
}

// the last word of the statement of a record, its end word, in lower case
std::string endWord(Record const &record) {
	auto const statement{world_source_record::Statement(record)};
	auto const end{statement.find_last_not_of(" \t\r\n")};
	if (end == std::string::npos)
		return {};
	auto const space{statement.find_last_of(" \t\r\n", end)};
	auto const begin{space == std::string::npos ? 0 : space + 1};
	return world_source_record::Lowered(std::string_view{statement}.substr(begin, end + 1 - begin));
}

// the making of a body: the pieces of the template with its sentinels in their order, the text of each record found in the template, so
// that a record is taken only where it holds every parameter of the words of its statement as often as they stand there (a type may read
// a sentinel where it takes a word as a flag or a choice, and lose it); the statement of one which doesn't is kept as written
struct BodyMaking {
	std::string_view marked;
	std::string lowered;
	std::uint64_t name{0};
	std::size_t at{0};
	std::vector<world_source_record::Piece> pieces{};

	// the text after the pieces, its sentinels as (pN) again; the text of the last piece goes on
	void Text(std::string_view const text) {
		if (false == pieces.empty() && false == pieces.back().record.has_value())
			pieces.back().text += parametersBack(text);
		else
			pieces.emplace_back(parametersBack(text), std::nullopt, std::nullopt);
	}

	// the end of the statement of the record which begins here with its lead: the end of the first text from here which its type makes
	// into this very record, made as the scan makes it (with its line ends, so that the words left out are noted as it notes them); npos
	// where none does
	std::size_t StatementEnd(Record const &record) const {
		auto const *type{world_source_record::FindType(record.type)};
		auto const end{endWord(record)};
		cParser parser{std::string{marked.substr(at)}, cParser::buffer_TEXT};
		parser.expandIncludes = false;
		if (type == nullptr || end.empty() || parser.getToken<std::string>(false).empty())
			return std::string_view::npos;
		auto const begin{at + static_cast<std::size_t>(parser.TokenBegin())};
		// made as RecordPieces() makes it, its line ends kept: a note of the words read as others goes into the lead as a closed comment
		std::vector<std::uint32_t> lineEnds;
		for (auto found{lowered.find(end, begin)}; found != std::string::npos; found = lowered.find(end, found + 1)) {
			auto const after{found + end.size()};
			if (Record made; world_source_record::Make(*type, marked.substr(begin, after - begin), marked.substr(at, begin - at), made, nullptr, nullptr, nullptr, &lineEnds).empty()
			                 && made == record)
				return after;
		}
		return std::string_view::npos;
	}

	// why the record of the statement doesn't hold its parameters, its sentinels made slots; empty where it holds them all
	static std::string Unproved(std::string_view const statement, Record &record) {
		if (false == slotsOfRecord(record))
			return "a parameter stands where its field holds none";
		Counts held;
		for (auto const &value : record.values)
			countSlots(value, held);
		for (auto const &[number, count] : parametersOfWords(statement)) {
			auto const found{held.find(number)};
			if (auto const slots{found == held.end() ? 0 : found->second}; slots != count)
				return std::format("(p{}) stands {} times in its words and {} times in the fields of its record", number, count, slots);
		}
		return {};
	}

	// false where the record isn't found in the text here
	bool Add(world_source_record::Piece piece) {
		auto &record{*piece.record};
		auto const end{StatementEnd(record)};
		if (end == std::string_view::npos)
			return false;
		auto const statement{marked.substr(at, end - at)};
		at = end;
		if (auto const reason{Unproved(statement, record)}; false == reason.empty()) {
			WriteLog(std::format("World source: a statement of the definition {:016x} is kept as text: {}", name, reason));
			Text(statement);
			return true;
		}
		pieces.push_back(std::move(piece));
		return true;
	}

	// false where the pieces aren't the text of the template one after another
	bool Make() {
		for (auto &piece : world_source_record::RecordPieces(marked)) {
			if (piece.record.has_value()) {
				if (false == Add(std::move(piece)))
					return false;
				continue;
			}
			if (marked.compare(at, piece.text.size(), piece.text) != 0)
				return false;
			at += piece.text.size();
			Text(piece.text);
		}
		return at == marked.size();
	}
};

} // namespace

bool SlotsOfRecord(Record &record) {
	return slotsOfRecord(record);
}

Body MakeBody(world_source_prefab::Definition const &definition) {
	Body body;
	body.category = definition.category;
	auto const marked{markedText(definition)};
	BodyMaking making{marked, world_source_record::Lowered(marked), world_source_prefab::Name(definition)};
	if (false == making.Make()) {
		WriteLog(std::format("World source: the statements of the definition {:016x} aren't where its records put them; it is kept as text", making.name));
		making.pieces.clear();
		making.Text(marked);
	}
	body.pieces = std::move(making.pieces);
	addParameters(definition, body);
	return body;
}

std::string PackBody(Body const &body) {
	world_source_binary::FieldWriter fields;
	fields.U32(static_cast<std::uint32_t>(body.pieces.size()));
	for (auto const &piece : body.pieces) {
		if (false == piece.record.has_value()) {
			fields.U8(textPiece);
			fields.Text(piece.text);
			continue;
		}
		fields.U8(recordPiece);
		world_source_record::Write(fields, *piece.record);
		fields.U32(static_cast<std::uint32_t>(piece.lineEnds.size()));
		for (auto const end : piece.lineEnds)
			fields.U32(end);
	}
	return fields.Bytes();
}

std::string UnpackBody(std::string_view const packed, std::vector<world_source_record::Piece> &pieces) {
	world_source_binary::FieldReader fields{packed};
	std::vector<world_source_record::Piece> read;
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
		auto const kind{fields.U8()};
		if (kind == textPiece) {
			read.emplace_back(std::string{fields.Text()}, std::nullopt, std::nullopt);
			continue;
		}
		if (kind != recordPiece)
			return std::format("a piece of an unknown kind ({})", kind);
		world_source_record::Record record;
		if (auto const failure{world_source_record::Read(fields, record)}; false == failure.empty())
			return failure;
		std::vector<std::uint32_t> lineEnds;
		for (auto ends{fields.U32()}; ends > 0 && false == fields.Failed(); --ends)
			lineEnds.push_back(fields.U32());
		read.emplace_back(std::string{}, std::nullopt, std::move(record), std::move(lineEnds));
	}
	if (false == fields.Done())
		return "its fields are broken";
	pieces = std::move(read);
	return {};
}

bool Complete(Body const &body) {
	return std::ranges::all_of(body.pieces, [](world_source_record::Piece const &piece) {
		if (piece.record.has_value())
			return true;
		if (piece.instance.has_value())
			return false;
		cParser parser{piece.text, cParser::buffer_TEXT};
		parser.expandIncludes = false;
		return parser.getToken<std::string>(false).empty();
	});
}

bool ToRecords(world_source_prefab::Definition &definition) {
	if (definition.bytes.empty())
		return false;
	// the census of the templates apart from that of the writes going on
	auto const outer{world_source_record::TakeCensus()};
	auto const body{MakeBody(definition)};
	auto const own{world_source_record::TakeCensus()};
	world_source_record::AddToCensus(outer);
	auto const complete{Complete(body)};
	{
		std::scoped_lock const lock{templateLock()};
		auto &[records, definitions]{templateCensus()};
		for (auto const &[name, count] : own.records)
			records.records[name] += count;
		for (auto const &[reason, count] : own.kept)
			records.kept[reason] += count;
		for (auto const &[kind, count] : own.untyped)
			records.untyped[kind] += count;
		records.moved += own.moved;
		std::ranges::copy(own.notes, std::back_inserter(records.notes));
		records.dropped += own.dropped;
		records.replaced += own.replaced;
		if (complete)
			++definitions.records;
		else
			++definitions.text;
	}
	if (false == complete)
		return false;
	definition.source = world_source_prefab::Hash(definition.bytes);
	definition.body = PackBody(body);
	definition.bytes.clear();
	definition.places.clear();
	return true;
}

TemplateCensus TakeTemplateCensus() {
	std::scoped_lock const lock{templateLock()};
	return std::exchange(templateCensus(), TemplateCensus{});
}

Body BodyOf(world_source_prefab::Definition const &definition) {
	if (definition.body.empty())
		return MakeBody(definition);
	Body body;
	body.category = definition.category;
	if (auto const failure{UnpackBody(definition.body, body.pieces)}; false == failure.empty()) {
		ErrorLog(std::format("Bad world source: the records of the definition {:016x} can't be read: {}", world_source_prefab::Name(definition), failure));
		body.pieces.clear();
	}
	addParameters(definition, body);
	return body;
}

std::string TextOf(world_source_prefab::Definition const &definition) {
	if (definition.body.empty())
		return definition.bytes;
	return TemplateBytes(BodyOf(definition));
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
	made.category = body.category;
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
	auto body{std::make_shared<Body const>(BodyOf(definition))};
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
	// a value the record would write in quotes stays (pN), for the parser to put in as it does into the text of the template
	auto values{parameters};
	for (std::size_t place = 0; place < values.size(); ++place) {
		if (isQuoted(values[place]))
			values[place] = std::format("(p{})", place + 1);
	}
	return Instantiate(*body, values);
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
