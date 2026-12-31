/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourcerecord.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <charconv>
#include <cmath>
#include <format>
#include <iterator>
#include <limits>
#include <mutex>
#include <optional>
#include <ranges>
#include <sstream>
#include <utility>

#include "utilities/functionref.h"
#include "utilities/parser.h"
#include "utilities/parsertape.h"
#include "world/worldsourceevents.h"
#include "world/worldsourcescenario.h"
#include "world/worldsourcesignal.h"
#include "world/worldsourcetracks.h"
#include "world/worldsourcescenery.h"
#include "world/worldsourcecatenary.h"

namespace world_source_record {

namespace {

std::string lowered(std::string_view const text) {
	std::string result{text};
	std::ranges::transform(result, result.begin(), [](char const letter) { return letter >= 'A' && letter <= 'Z' ? static_cast<char>(letter - 'A' + 'a') : letter; });
	return result;
}

// what the parser passes over between the words (the break characters of cParser::readToken())
bool separator(char const letter) {
	return letter == ' ' || letter == '\t' || letter == '\r' || letter == '\n' || letter == ';';
}

// the checkers of the types, by their tags
std::mutex &checkersLock() {
	static std::mutex lock;
	return lock;
}
std::map<std::uint32_t, Checker> &checkers() {
	static std::map<std::uint32_t, Checker> registered;
	return registered;
}
Checker checkerOf(std::uint32_t const tag) {
	std::scoped_lock const lock{checkersLock()};
	auto const found{checkers().find(tag)};
	return found == checkers().end() ? nullptr : found->second;
}

std::atomic<bool> &making() {
	static std::atomic<bool> made{false};
	return made;
}

std::mutex &censusLock() {
	static std::mutex lock;
	return lock;
}
Census &census() {
	static Census counted;
	return counted;
}

// the words of a statement as the parser gives them, the case kept, and the comments between them
struct Written {
	std::vector<std::string> words;
	std::vector<std::string> comments;
	// what is between two words isn't white space and comments alone: the words aren't where the parser puts them
	bool odd{false};
};

// the comments of the text between two words, without the white space around them: empty for none
std::string_view commentsOf(std::string_view gap) {
	while (false == gap.empty() && separator(gap.front()))
		gap.remove_prefix(1);
	while (false == gap.empty() && separator(gap.back()))
		gap.remove_suffix(1);
	return gap;
}

// whether the comments of the text between two words are block comments alone, without a line end: they go into the lead on the line of the
// statement, so that they take no line end with them
bool inlineComments(std::string_view comments) {
	if (comments.empty() || comments.find_first_of("\r\n") != std::string_view::npos)
		return false;
	while (false == comments.empty()) {
		auto const close{comments.find("*/", 2)};
		if (false == comments.starts_with("/*") || close == std::string_view::npos)
			return false;
		comments.remove_prefix(close + 2);
		while (false == comments.empty() && separator(comments.front()))
			comments.remove_prefix(1);
	}
	return true;
}

// the length of the word's own text at the start of the text of its token, quoted or plain; none where it can't be told
std::optional<std::size_t> ownLength(std::string_view const raw, std::string_view const word) {
	if (raw.starts_with(word))
		return word.size();
	if (raw.size() >= word.size() + 2 && raw.front() == '"' && raw.substr(1, word.size()) == word && raw[word.size() + 1] == '"')
		return word.size() + 2;
	return std::nullopt;
}

// the breaks of the words, by default those of the parser; without ';' for a statement whose reader takes a word with ';' in it whole
Written writtenWords(std::string_view const statement, char const *const breaks = "\n\r\t ;") {
	Written result;
	Spelling spelling;
	if (false == Spell(statement, spelling, breaks)) {
		result.odd = true;
		return result;
	}
	for (auto const &gap : spelling.gaps) {
		if (auto const comments{commentsOf(gap)}; false == comments.empty())
			result.comments.emplace_back(comments);
	}
	result.words = std::move(spelling.words);
	return result;
}

// the line ends of a statement which a record keeps (Make()): of each text between two words, its line ends, less those the comments
// moved out of it into the lead take with them (their own and one after them; none for a block comment without a line end, which goes ahead of the
// statement on its line); false where a comment has none to take (a // on a line of the words)
bool keptLineEnds(Spelling const &spelling, std::vector<std::uint32_t> &lineEnds) {
	lineEnds.clear();
	for (std::size_t word = 1; word < spelling.gaps.size(); ++word) {
		auto const &gap{spelling.gaps[word]};
		auto count{static_cast<std::ptrdiff_t>(std::ranges::count(gap, '\n'))};
		if (auto const comments{commentsOf(gap)}; false == comments.empty() && false == inlineComments(comments))
			count -= std::ranges::count(comments, '\n') + 1;
		if (count < 0)
			return false;
		lineEnds.insert(lineEnds.end(), static_cast<std::size_t>(count), static_cast<std::uint32_t>(word - 1));
	}
	return true;
}

// what the game's parser read of a statement: the words of its tokens and of the texts it took straight from the text, and whether it
// ended where the statement ends
struct GameReading {
	std::vector<std::string> tokens;
	std::vector<std::string> texts;
	bool ended{false};
};

void splitWords(std::string_view const text, std::vector<std::string> &words) {
	std::size_t position{0};
	while (position < text.size()) {
		if (separator(text[position])) {
			++position;
			continue;
		}
		auto end{position};
		while (end < text.size() && false == separator(text[end]))
			++end;
		words.emplace_back(text.substr(position, end - position));
		position = end;
	}
}

GameReading readByGame(function_ref<bool(cParser &)> const checker, std::string const &statement) {
	using enum parser_tape::entry_kind;
	GameReading reading;
	parser_tape::writer tape;
	{
		cParser parser{statement, cParser::buffer_TEXT};
		parser.expandIncludes = false;
		parser.startRecording(tape);
		reading.ended = checker(parser);
	}
	auto const bytes{tape.finish()};
	for (parser_tape::reader reader{bytes}; reader.next_kind() != end; reader.pop()) {
		if (reader.next_kind() == token)
			reading.tokens.emplace_back(reader.next_text());
		else if (reader.next_kind() == text)
			splitWords(reader.next_text(), reading.texts);
	}
	return reading;
}

// a number as the game reads one from a word into the type: as cParser::operator>>() does
template <typename Number> Number gameNumber(std::string_view const word) {
	Number value{};
	if (false == cParser::parseNumber(word, value)) {
		std::stringstream converter{std::string{word}};
		converter >> value;
	}
	return value;
}

// whether the game reads the two words to the same: the same text, or both numbers which read to the same bits in every type the game
// reads a number into
bool sameWord(std::string_view const left, std::string_view const right) {
	if (left == right)
		return true;
	if (double number{0.}; false == cParser::parseNumber(left, number) || false == cParser::parseNumber(right, number))
		return false;
	return std::bit_cast<std::uint64_t>(gameNumber<double>(left)) == std::bit_cast<std::uint64_t>(gameNumber<double>(right))
	       && std::bit_cast<std::uint32_t>(gameNumber<float>(left)) == std::bit_cast<std::uint32_t>(gameNumber<float>(right))
	       && gameNumber<long long>(left) == gameNumber<long long>(right) && gameNumber<int>(left) == gameNumber<int>(right);
}

bool sameWords(std::vector<std::string> const &left, std::vector<std::string> const &right) {
	return left.size() == right.size() && std::ranges::equal(left, right, [](std::string const &one, std::string const &other) { return sameWord(one, other); });
}

// a word which begins a statement of the scenery, or ends one of another kind: inside a statement, the end word of that statement is
// missing, and the game reads on through what follows (a sound to the next endsound, triangles taking words for numbers); a record
// would hide those statements in its fields or in a comment. not the words which are also options or names inside statements (scale,
// isolated, terrain, rotate of an animation, lua, time and the like)
bool beginsStatement(std::string const &word) {
	static constexpr std::array<std::string_view, 11> words{"node", "event", "trainset", "endtrainset", "origin", "endorigin", "endscale", "group", "endgroup", "firstinit", "heightmap_terrain"};
	return std::ranges::find(words, lowered(word)) != words.end();
}

// the words of a statement ahead of its own words, which may be any name: the head of a node (its ranges, name and type), the name
// of an event
std::size_t headWords(std::vector<std::string> const &words) {
	if (lowered(words.front()) == "node")
		return std::min<std::size_t>(5, words.size());
	return std::min<std::size_t>(2, words.size());
}

// a text of parameters of a template put together with words, as the statement has it (-9876000006 for -(p6), its sentinels as a
// definition of a prefab is read into records) and as its record writes it (-(p6)): that text, which the parser reads only once it is
// put together; none for any other word
std::optional<std::string> parameterText(std::string_view const word) {
	if (auto const slot{SlotOfWord(word)}; slot.has_value())
		return std::holds_alternative<TextTemplate>(*slot) ? std::optional<std::string>{Word(*slot)} : std::nullopt;
	for (auto at{word.find("(p")}; at != std::string_view::npos; at = word.find("(p", at + 1)) {
		auto const digits{word.substr(at + 2).find_first_not_of("0123456789")};
		if (digits != 0 && digits != std::string_view::npos && word[at + 2 + digits] == ')')
			return std::string{word};
	}
	return std::nullopt;
}

// the words of a statement the game reads as others, the same only as Canonical makes them (a word in the place of a number as 0, a
// word between two vertices as end), each as written with what its record writes; Written the words as written, Read and Made the
// tokens of the statement and of its record. a number is the same number in its record, if written otherwise (5.08626e-006), and a parameter of a
// template, as a sentinel, is written as (pN) by its record, which reads to the same once it is put in
// * and none, and an empty word, are the usual way to write nothing where a number goes, not a mistake: not noted. only a word read
// as a number, or as the end word, is: a word the record writes in another form of its own (a list of events with commas, written
// with |) reads to the same and is no mistake
std::vector<std::pair<std::string, std::string>> readAsOthers(std::vector<std::string> const &read, std::vector<std::string> const &made,
                                                              std::vector<std::string> const &written) {
	std::vector<std::pair<std::string, std::string>> replaced;
	for (std::size_t place = 0; place < read.size(); ++place) {
		double number{0.};
		auto const word{lowered(written[place])};
		if (auto const readAs{PlainNumber(made[place], number) || lowered(made[place]) == "end"}; false == readAs || word.empty() || word == "*" || word == "none" || sameWord(read[place], made[place]) || PlainNumber(read[place], number)
		    || SlotOfWord(written[place]).has_value())
			continue;
		replaced.emplace_back(written[place], made[place]);
	}
	return replaced;
}

// the comments ahead of a statement of the words the game passes over and of those it reads as others, so that the author still sees
// them: where the line ends are kept (LinesKept), on the line of the statement, as block comments, so that the lines after it stay where they
// were. the fault where a word holds a line end (a quoted word over two lines), which would end its comment: what follows it would be
// read as statements; or, in a comment of its line, */, which would end it as well. the empty string otherwise
std::string noteWords(std::vector<std::string> const &passed, std::vector<std::pair<std::string, std::string>> const &replaced, std::string &lead, bool const linesKept) {
	if (auto const lineEnd{[](std::string_view const word) { return word.find_first_of("\r\n") != std::string_view::npos; }};
	    std::ranges::any_of(passed, lineEnd) || std::ranges::any_of(replaced, lineEnd, &std::pair<std::string, std::string>::first))
		return "a word left out of its record, or read as another, holds a line end, which would end the comment that names it";
	// a parameter of a template (an .inc read with its parameters) is read only once the include puts its value in
	if (auto const parameter{[](std::string_view const word) { return lowered(word).find("(p") != std::string::npos; }};
	    std::ranges::any_of(passed, parameter) || std::ranges::any_of(replaced, parameter, &std::pair<std::string, std::string>::first))
		return "a word left out of its record, or read as another, is a parameter of a template, which the game reads as the include puts it in";
	if (auto const ends{[](std::string_view const word) { return word.find("*/") != std::string_view::npos; }};
	    linesKept && (std::ranges::any_of(passed, ends) || std::ranges::any_of(replaced, ends, &std::pair<std::string, std::string>::first)))
		return "a word left out of its record, or read as another, holds */, which would end the comment of its line that names it";
	auto const note{[linesKept, &lead](std::string_view const text) {
		lead += linesKept ? std::format("/* {} */ ", text) : std::format("// {}\n", text);
	}};
	std::string dropped;
	for (auto const &word : passed)
		dropped += std::format("{}{}", dropped.empty() ? "" : " ", word);
	if (false == dropped.empty())
		note(std::format("words of the statement which the game reads to no effect, left out of its record: {}", dropped));
	std::string read;
	for (auto const &[word, as] : replaced)
		read += std::format("{}{} (read as {})", read.empty() ? "" : ", ", word, as);
	if (false == read.empty())
		note(std::format("words of the statement which the game reads as others, written in its record as it reads them: {}", read));
	return {};
}

// a word with ';' in it and nothing else the parser splits or reads otherwise (white space, a quote, a comment)
bool splitAtSemicolonOnly(std::string_view const word) {
	return word.find(';') != std::string_view::npos && word.find_first_of(" \t\r\n\"") == std::string_view::npos && word.find("//") == std::string_view::npos
	       && word.find("/*") == std::string_view::npos;
}

// the words of the record, as its statement has them, with the line ends given (each the place of the word it follows) or one space
// between them; of a type laying out its statements, as it lays them out
std::string statementWords(Record const &record, std::span<std::uint32_t const> const lineEnds = {}) {
	auto const *type{FindType(record.type)};
	if (type != nullptr && type->LaidOut != nullptr)
		return type->LaidOut(record);
	if (type == nullptr || type->Words == nullptr)
		return {};
	std::string text;
	std::size_t place{0};
	// the places are in their order (LineEndsFit()): walked along once
	std::size_t next{0};
	for (auto const &word : type->Words(record)) {
		if (false == text.empty()) {
			std::size_t breaks{0};
			for (; next < lineEnds.size() && lineEnds[next] == place - 1; ++next)
				++breaks;
			text.append(breaks > 0 ? breaks : 1, breaks > 0 ? '\n' : ' ');
		}
		// the ';' of a section split at the white space alone are the author's (Type::wholeWords): no quotes put around them
		text += type->wholeWords && splitAtSemicolonOnly(word) ? word : Quoted(word);
		++place;
	}
	return text;
}

void writeNumber(world_source_binary::FieldWriter &fields, double value);
double readNumber(world_source_binary::FieldReader &fields);

// the fields of a value of the field, as a region file of version 7 holds them
void writeScalar(world_source_binary::FieldWriter &fields, Field const &field, Scalar const &value) {
	if (auto const *parameter{std::get_if<Parameter>(&value)}; parameter != nullptr) {
		fields.U8(1);
		fields.U32(parameter->number);
		return;
	}
	if (auto const *made{std::get_if<TextTemplate>(&value)}; made != nullptr) {
		fields.U8(2);
		fields.U32(static_cast<std::uint32_t>(made->parts.size()));
		for (auto const &part : made->parts) {
			fields.U8(std::holds_alternative<Parameter>(part) ? 1 : 0);
			if (auto const *number{std::get_if<Parameter>(&part)}; number != nullptr)
				fields.U32(number->number);
			else
				fields.Text(std::get<std::string>(part));
		}
		return;
	}
	fields.U8(0);
	using enum FieldKind;
	switch (field.kind) {
	case text:
	case name:
		fields.Text(std::holds_alternative<std::string>(value) ? std::get<std::string>(value) : std::string{});
		break;
	case real:
		writeNumber(fields, std::holds_alternative<double>(value) ? std::get<double>(value) : 0.);
		break;
	case flag:
		fields.U8(std::holds_alternative<std::int64_t>(value) && std::get<std::int64_t>(value) != 0 ? 1 : 0);
		break;
	default:
		fields.U64(static_cast<std::uint64_t>(std::holds_alternative<std::int64_t>(value) ? std::get<std::int64_t>(value) : 0));
		break;
	}
}

// a whole number in groups of 7 bits, the lowest first, the high bit of a byte set where another follows
void writeVarint(world_source_binary::FieldWriter &fields, std::uint64_t value) {
	while (value >= 0x80) {
		fields.U8(static_cast<std::uint8_t>((value & 0x7f) | 0x80));
		value >>= 7;
	}
	fields.U8(static_cast<std::uint8_t>(value));
}
std::uint64_t readVarint(world_source_binary::FieldReader &fields) {
	std::uint64_t value{0};
	for (auto shift = 0; shift < 64 && false == fields.Failed(); shift += 7) {
		std::uint64_t const byte{fields.U8()};
		value |= (byte & 0x7f) << shift;
		if ((byte & 0x80) == 0)
			return value;
	}
	return value;
}

// a number of a real field or of a list of vertices: the digits of its shortest form (std::to_chars()) as a whole number, twice that and its sign, then its
// exponent, zigzag (0, -1, 1, -2 as 0, 1, 2, 3). that form read back gives the same bits, -0 included; a number has to be finite
void writeNumber(world_source_binary::FieldWriter &fields, double const value) {
	std::array<char, 64> buffer{};
	auto const [end, error]{std::to_chars(buffer.data(), buffer.data() + buffer.size(), value, std::chars_format::scientific)};
	std::string_view const text{buffer.data(), error == std::errc{} ? static_cast<std::size_t>(end - buffer.data()) : 0};
	auto const negative{text.starts_with('-')};
	std::uint64_t digits{0};
	std::int64_t exponent{0};
	std::int64_t after{-1};
	for (auto position{negative ? std::size_t{1} : std::size_t{0}}; position < text.size(); ++position) {
		auto const letter{text[position]};
		if (letter == 'e') {
			std::from_chars(text.data() + position + (text[position + 1] == '+' ? 2 : 1), text.data() + text.size(), exponent);
			break;
		}
		if (letter == '.') {
			after = 0;
			continue;
		}
		digits = digits * 10 + static_cast<std::uint64_t>(letter - '0');
		if (after >= 0)
			++after;
	}
	exponent -= std::max<std::int64_t>(after, 0);
	writeVarint(fields, digits * 2 + (negative ? 1 : 0));
	writeVarint(fields, exponent < 0 ? static_cast<std::uint64_t>(-exponent) * 2 - 1 : static_cast<std::uint64_t>(exponent) * 2);
}
double readNumber(world_source_binary::FieldReader &fields) {
	auto const digits{readVarint(fields)};
	auto const zigzag{readVarint(fields)};
	auto const exponent{(zigzag & 1) != 0 ? -static_cast<std::int64_t>((zigzag + 1) / 2) : static_cast<std::int64_t>(zigzag / 2)};
	auto const text{std::format("{}{}e{}", (digits & 1) != 0 ? "-" : "", digits / 2, exponent)};
	// a form out of the range of the doubles (made by no writer) is no number, which the check of the fields refuses
	double value{0.};
	if (auto const [end, error]{std::from_chars(text.data(), text.data() + text.size(), value)}; error != std::errc{} || end != text.data() + text.size())
		return std::numeric_limits<double>::quiet_NaN();
	return value;
}

void writeVertices(world_source_binary::FieldWriter &fields, Field const &field, Value const &value) {
	auto const components{std::max<std::size_t>(field.Group().size(), 1)};
	fields.U32(static_cast<std::uint32_t>(value.numbers.size() / components));
	for (std::size_t index = 0; index < value.numbers.size() / components * components; ++index)
		writeNumber(fields, value.numbers[index]);
	// the parameters in place of numbers: their count (a byte of 0 for a list without them), then the index and the parameter of each
	writeVarint(fields, value.numberSlots.size());
	for (auto const &slot : value.numberSlots) {
		writeVarint(fields, slot.number);
		// 1 a parameter, 2 a text of parts (a varint count, each 0 and a text or 1 and a parameter)
		if (auto const *parameter{std::get_if<Parameter>(&slot.value)}; parameter != nullptr) {
			fields.U8(1);
			writeVarint(fields, parameter->number);
			continue;
		}
		auto const &parts{std::get<TextTemplate>(slot.value).parts};
		fields.U8(2);
		writeVarint(fields, parts.size());
		for (auto const &part : parts) {
			fields.U8(std::holds_alternative<Parameter>(part) ? 1 : 0);
			if (auto const *number{std::get_if<Parameter>(&part)}; number != nullptr)
				writeVarint(fields, number->number);
			else
				fields.Text(std::get<std::string>(part));
		}
	}
}

// a slot of a list of vertices, as writeVertices() writes it; false for a broken one
bool readNumberSlot(world_source_binary::FieldReader &fields, NumberSlot &slot) {
	slot.number = readVarint(fields);
	auto const kind{fields.U8()};
	if (kind == 1) {
		slot.value = Parameter{static_cast<std::uint32_t>(readVarint(fields))};
		return false == fields.Failed();
	}
	if (kind != 2)
		return false;
	TextTemplate made;
	for (auto count{readVarint(fields)}; count > 0 && false == fields.Failed(); --count) {
		if (fields.U8() == 1)
			made.parts.emplace_back(Parameter{static_cast<std::uint32_t>(readVarint(fields))});
		else
			made.parts.emplace_back(std::string{fields.Text()});
	}
	slot.value = std::move(made);
	return false == fields.Failed();
}
bool readVertices(world_source_binary::FieldReader &fields, Field const &field, Value &value) {
	auto const count{static_cast<std::size_t>(fields.U32()) * field.Group().size()};
	// reserved up to a bound, so that a broken count doesn't take the memory ahead of the fields running out
	value.numbers.reserve(std::min<std::size_t>(count, 1u << 20));
	for (std::size_t index = 0; index < count && false == fields.Failed(); ++index)
		value.numbers.push_back(readNumber(fields));
	auto const slots{readVarint(fields)};
	for (std::uint64_t slot = 0; slot < slots && slot < count && false == fields.Failed(); ++slot) {
		if (false == readNumberSlot(fields, value.numberSlots.emplace_back()))
			return false;
	}
	// more parameters than numbers: broken fields
	return slots <= count && false == fields.Failed();
}

void writeValue(world_source_binary::FieldWriter &fields, Field const &field, std::uint32_t const layout, Value const &value);

// the first count groups of the value, empty ones where it has fewer
void writeGroups(world_source_binary::FieldWriter &fields, Field const &field, std::uint32_t const layout, Value const &value, std::size_t const count) {
	for (std::size_t item = 0; item < count; ++item) {
		for (std::size_t member = 0; member < field.Group().size(); ++member) {
			auto const *group{item < value.groups.size() ? &value.groups[item] : nullptr};
			writeValue(fields, field.Group()[member], layout, group != nullptr && member < group->size() ? (*group)[member] : Value{});
		}
	}
}

// the oldest layout of its type which holds the fields the values have (Field::since)
std::uint32_t layoutOf(std::span<Field const> const fields, std::vector<Value> const &values) {
	std::uint32_t layout{1};
	for (std::size_t index = 0; index < fields.size() && index < values.size(); ++index) {
		auto const &value{values[index]};
		if (false == value.present)
			continue;
		layout = std::max(layout, fields[index].since);
		for (auto const &group : value.groups)
			layout = std::max(layout, layoutOf(fields[index].Group(), group));
	}
	return layout;
}

void writeValue(world_source_binary::FieldWriter &fields, Field const &field, std::uint32_t const layout, Value const &value) {
	// not in a record of an older layout
	if (field.since > layout)
		return;
	if (field.optional) {
		fields.U8(value.present ? 1 : 0);
		if (false == value.present)
			return;
	}
	if (field.kind == FieldKind::vertices) {
		writeVertices(fields, field, value);
		return;
	}
	auto const count{field.kind == FieldKind::group ? value.groups.size() : value.items.size()};
	if (field.list)
		fields.U32(static_cast<std::uint32_t>(count));
	if (field.kind != FieldKind::group) {
		for (std::size_t item = 0; item < (field.list ? count : 1); ++item)
			writeScalar(fields, field, item < value.items.size() ? value.items[item] : Scalar{});
		return;
	}
	writeGroups(fields, field, layout, value, field.list ? count : 1);
}

bool readScalar(world_source_binary::FieldReader &fields, Field const &field, Scalar &value) {
	auto const tag{fields.U8()};
	if (tag == 1) {
		value = Parameter{fields.U32()};
		return false == fields.Failed();
	}
	if (tag == 2) {
		TextTemplate made;
		for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
			if (fields.U8() == 1)
				made.parts.emplace_back(Parameter{fields.U32()});
			else
				made.parts.emplace_back(std::string{fields.Text()});
		}
		value = std::move(made);
		return false == fields.Failed();
	}
	if (tag != 0)
		return false;
	using enum FieldKind;
	switch (field.kind) {
	case text:
	case name:
		value = std::string{fields.Text()};
		break;
	case real:
		value = readNumber(fields);
		break;
	case flag:
		value = std::int64_t{fields.U8() != 0 ? 1 : 0};
		break;
	default:
		value = static_cast<std::int64_t>(fields.U64());
		break;
	}
	return false == fields.Failed();
}

bool readValue(world_source_binary::FieldReader &fields, Field const &field, std::uint32_t const layout, Value &value) {
	// not in a record of an older layout
	if (field.since > layout) {
		value.present = false;
		return true;
	}
	if (field.optional) {
		value.present = fields.U8() != 0;
		if (false == value.present)
			return false == fields.Failed();
	}
	if (field.kind == FieldKind::vertices)
		return readVertices(fields, field, value);
	auto const count{field.list ? fields.U32() : 1};
	for (std::uint32_t item = 0; item < count && false == fields.Failed(); ++item) {
		if (field.kind != FieldKind::group) {
			if (false == readScalar(fields, field, value.items.emplace_back()))
				return false;
			continue;
		}
		auto &group{value.groups.emplace_back(field.Group().size())};
		for (std::size_t member = 0; member < field.Group().size(); ++member) {
			if (false == readValue(fields, field.Group()[member], layout, group[member]))
				return false;
		}
	}
	return false == fields.Failed();
}

// whether the value is one the field holds: its kind, a slot only where the field takes one, a number in its range, a choice among its
// words. the empty string if it is, the fault otherwise
// a text kept as written holds only what the game reads past: white space, comments and the editor's marks, no word the parser gives,
// and leaves the word after it to be read: a word written right after it comes back alone (not a line comment without its line end,
// nor a block comment or a quote left open, which would take the word in)
bool onlyPassedOver(std::string const &text) {
	// two words, so that an open quote, which would take the first in, shows too
	cParser parser{text + "w v", cParser::buffer_TEXT};
	parser.expandIncludes = false;
	return parser.getToken<std::string>(false) == "w" && parser.getToken<std::string>(false) == "v" && parser.getToken<std::string>(false).empty();
}

// checkScalar() of a parameter or a text of parameters
std::string checkSlot(Field const &field, Scalar const &value) {
	using enum FieldKind;
	if (false == field.slots)
		return std::format("the field {} can't hold a parameter", field.name);
	// a number put together of a parameter and words (-(p6)) is read from its text as the parser reads it
	if (std::holds_alternative<TextTemplate>(value) && field.kind != text && field.kind != name && field.kind != real
	    && field.kind != integer)
		return std::format("the field {} can't hold a text of parameters", field.name);
	return {};
}

// of a word
std::string checkWord(Field const &field, Scalar const &value) {
	if (false == std::holds_alternative<std::string>(value))
		return std::format("the field {} holds a word", field.name);
	auto const &word{std::get<std::string>(value)};
	if (word.empty())
		return std::format("the field {} can't be empty", field.name);
	if (field.verbatim)
		return onlyPassedOver(word) ? std::string{} : std::format("the field {} holds a word the game reads, which is a field of its own", field.name);
	if (word.find('"') != std::string::npos && false == QuotedInside(word))
		return std::format("the field {} can't hold a quote", field.name);
	return {};
}

// of a number
std::string checkReal(Field const &field, Scalar const &value) {
	if (false == std::holds_alternative<double>(value))
		return std::format("the field {} holds a number", field.name);
	auto const number{std::get<double>(value)};
	if (false == std::isfinite(number))
		return std::format("the field {} holds a number which isn't finite or is out of the range of a double", field.name);
	if (number < field.least || number > field.most)
		return std::format("the field {} is {}, out of {} to {}", field.name, Word(number), Word(field.least), Word(field.most));
	return {};
}

// of a whole number, a choice or one of the kinds held as one
std::string checkWhole(Field const &field, Scalar const &value) {
	using enum FieldKind;
	if (false == std::holds_alternative<std::int64_t>(value))
		return std::format("the field {} holds a whole number", field.name);
	auto const number{std::get<std::int64_t>(value)};
	if (field.kind == choice && (number < 0 || static_cast<std::size_t>(number) >= field.choices.size()))
		return std::format("the field {} holds none of its choices", field.name);
	if (field.kind == integer && (static_cast<double>(number) < field.least || static_cast<double>(number) > field.most))
		return std::format("the field {} is {}, out of {} to {}", field.name, number, Word(field.least), Word(field.most));
	return {};
}

std::string checkScalar(Field const &field, Scalar const &value) {
	using enum FieldKind;
	if (std::holds_alternative<Parameter>(value) || std::holds_alternative<TextTemplate>(value))
		return checkSlot(field, value);
	switch (field.kind) {
	case text:
	case name:
		return checkWord(field, value);
	case real:
		return checkReal(field, value);
	default:
		return checkWhole(field, value);
	}
}

std::string checkValue(Field const &field, Value const &value);

std::string checkGroup(Field const &field, Group const &group) {
	if (group.size() != field.Group().size())
		return std::format("the field {} holds {} fields, not {}", field.name, group.size(), field.Group().size());
	for (std::size_t member = 0; member < group.size(); ++member) {
		if (auto failure{checkValue(field.Group()[member], group[member])}; false == failure.empty())
			return failure;
	}
	return {};
}

// the numbers of a list of vertices: whole vertices, each number finite and in the range of its field
std::string checkVertices(Field const &field, Value const &value) {
	auto const components{field.Group()};
	if (components.empty() || value.numbers.size() % components.size() != 0)
		return std::format("the field {} holds a part of a vertex", field.name);
	for (std::size_t index = 0; index < value.numbers.size(); ++index) {
		auto const &component{components[index % components.size()]};
		auto const number{value.numbers[index]};
		if (false == std::isfinite(number))
			return std::format("the field {} holds a number which isn't finite or is out of the range of a double", field.name);
		if (number < component.least || number > component.most)
			return std::format("the {} of the vertex {} of the field {} is {}, out of {} to {}", component.name, index / components.size() + 1, field.name, Word(number), Word(component.least),
			                   Word(component.most));
	}
	for (std::size_t slot = 0; slot < value.numberSlots.size(); ++slot) {
		auto const &[number, held]{value.numberSlots[slot]};
		if (number >= value.numbers.size() || (slot > 0 && number <= value.numberSlots[slot - 1].number))
			return std::format("the field {} has a parameter out of its numbers or out of their order", field.name);
		auto const &component{components[number % components.size()]};
		auto const *parameter{std::get_if<Parameter>(&held)};
		auto const *made{std::get_if<TextTemplate>(&held)};
		auto const empty{parameter != nullptr ? parameter->number == 0 : made->parts.empty()};
		if (false == component.slots || empty)
			return std::format("the {} of the vertex {} of the field {} can't hold a parameter", component.name, number / components.size() + 1, field.name);
	}
	return {};
}

std::string checkValue(Field const &field, Value const &value) {
	if (false == value.present)
		return field.optional ? std::string{} : std::format("the field {} has to have a value", field.name);
	if (field.kind == FieldKind::vertices)
		return checkVertices(field, value);
	if (auto const count{field.kind == FieldKind::group ? value.groups.size() : value.items.size()}; false == field.list && count != 1)
		return std::format("the field {} holds one value", field.name);
	if (field.kind == FieldKind::group) {
		for (auto const &group : value.groups) {
			if (auto failure{checkGroup(field, group)}; false == failure.empty())
				return failure;
		}
		return {};
	}
	for (auto const &item : value.items) {
		if (auto failure{checkScalar(field, item)}; false == failure.empty())
			return failure;
	}
	return {};
}

// the values of the record as the fields of its form hold them. the empty string if they do, the fault otherwise
std::string checkFields(Record const &record) {
	auto const *form{FormOf(record)};
	if (form == nullptr)
		return "a type or a form this build doesn't know";
	if (record.values.size() != form->fields.size())
		return std::format("{} fields, not {}", record.values.size(), form->fields.size());
	for (std::size_t index = 0; index < record.values.size(); ++index) {
		if (auto failure{checkValue(form->fields[index], record.values[index])}; false == failure.empty())
			return failure;
	}
	if (auto const *type{FindType(record.type)}; type != nullptr && type->Consistent != nullptr)
		return type->Consistent(record);
	return {};
}

void referencesOf(std::span<Field const> const fields, std::vector<Value> const &values, std::vector<std::pair<std::string_view, std::string>> &result) {
	for (std::size_t index = 0; index < fields.size() && index < values.size(); ++index) {
		auto const &field{fields[index]};
		auto const &value{values[index]};
		if (false == value.present)
			continue;
		if (field.kind == FieldKind::group) {
			for (auto const &group : value.groups)
				referencesOf(field.Group(), group, result);
			continue;
		}
		if (field.kind != FieldKind::name || field.refers.empty())
			continue;
		for (auto const &item : value.items) {
			if (auto const *name{std::get_if<std::string>(&item)}; name != nullptr)
				result.emplace_back(field.refers, *name);
		}
	}
}

// whether the word is one of the words of the list, apart by spaces
bool listed(std::string_view const list, std::string_view const word) {
	std::size_t position{0};
	while (position < list.size()) {
		auto const end{std::min(list.find(' ', position), list.size())};
		if (list.substr(position, end - position) == word)
			return true;
		position = end + 1;
	}
	return false;
}

// the type of records of a statement of the keyword (and the type of a node), nullptr for none
Type const *typeOf(std::string_view const keyword, std::string_view const node) {
	for (auto const *type : Types()) {
		if (node.empty() ? listed(type->keyword, keyword) : listed(type->node, node))
			return type;
	}
	return nullptr;
}

// the tokens of a text as the loader's parser reads them, with their places in it
class Tokens {
public:
	explicit Tokens(std::string_view const text) : m_text{text}, m_parser{std::string{text}} { m_parser.expandIncludes = false; }
	bool Next() {
		m_token = m_parser.getToken<std::string>(false);
		m_begin = static_cast<std::size_t>(m_parser.TokenBegin());
		m_end = static_cast<std::size_t>(m_parser.TokenEnd());
		// a comment glued to the end of the token (endtrack//tabor) is counted by the parser as a part of it, up to its line end: it
		// stays out of the statement, so that it and its line end are kept as text after it
		if (auto const raw{m_text.substr(m_begin, m_end - m_begin)}; raw.size() > m_token.size() && raw.starts_with(m_token)
		                                                                && (raw.substr(m_token.size()).starts_with("//") || raw.substr(m_token.size()).starts_with("/*")))
			m_end = m_begin + m_token.size();
		return false == m_token.empty();
	}
	std::string Lower() const { return lowered(m_token); }
	std::size_t Begin() const { return m_begin; }
	std::size_t End() const { return m_end; }
	bool SkipUntil(std::string_view const end) {
		while (Next()) {
			if (Lower() == end)
				return true;
		}
		return false;
	}

private:
	std::string_view m_text;
	cParser m_parser;
	std::string m_token;
	std::size_t m_begin{0};
	std::size_t m_end{0};
};

// a statement of a text found by the scan: where it is, what it is
struct Found {
	std::size_t begin{0};
	std::size_t end{0};
	// event, or node <type>, for the census
	std::string kind;
	Type const *type{nullptr};
	// a word no statement begins with, which the loader passes over
	bool passedOver{false};
	// an include directive the end of the file ends, without its end word
	bool unended{false};
};

// what a scan of RecordPieces() does beyond that of the runs (Pieces()): the words the loader passes over into comments and, at the end
// of a file, an include directive without its end word taken
struct ScanOptions {
	bool comments{false};
	bool fileEnd{false};
	bool fileStart{false};
};

// a word the loader begins a statement with (the table of state_serializer::deserialize_statement() and the words it reads apart), or
// which the parser reads itself (include), or the scan (cond, which the old builds read; this one has none): the scan reads past only a
// word that is none of these. a key added to the loader's table is added here too: a test reads the table from its source
bool loaderReads(std::string_view const keyword) {
	static constexpr std::array<std::string_view, 33> words{"area",      "isolated",  "assignment", "atmo",      "camera",    "config",   "description", "event",
	                                                       "lua",       "firstinit", "group",      "endgroup",  "light",     "node",     "origin",      "endorigin",
	                                                       "scale",     "endscale",  "rotate",     "sky",       "test",      "time",     "trainset",    "weather",
	                                                       "terrain",   "heightmap_terrain", "editorterrain", "endtrainset", "reversed", "catenary", "skin", "cond", "include"};
	return std::ranges::find(words, keyword) != words.end() || keyword == "endcond";
}

// the include directive at whose keyword the tokens stand, up to its end word; at the end of a file the end of its last word, where
// the parser ends its parameters too (cParser::readParameters())
bool scanInclude(Tokens &tokens, Found &found, bool const fileEnd) {
	auto last{tokens.End()};
	while (tokens.Next()) {
		if (tokens.Lower() == "end") {
			found.end = tokens.End();
			return true;
		}
		last = tokens.End();
	}
	found.end = last;
	found.unended = true;
	return fileEnd && last > found.begin + std::string_view{"include"}.size();
}

// an event launcher after its type, to the word which ends it as TEventLauncher::Load() reads it (launcher_words::Read()): the word
// after its events, or after its condition, and the end after a traintriggered. the game takes any word there for end (endevent)
bool scanLauncher(Tokens &tokens, Found &found) {
	// its place, the radius, the key, the time, the first event and the word after it
	for (auto word = 0; word < 8; ++word) {
		if (false == tokens.Next())
			return false;
	}
	if (auto const second{tokens.Lower()}; second != "end" && second != "condition" && second != "traintriggered" && false == tokens.Next())
		return false;
	if (tokens.Lower() == "condition") {
		for (auto word = 0; word < 5; ++word) {
			if (false == tokens.Next())
				return false;
		}
	}
	if (tokens.Lower() == "traintriggered" && false == tokens.Next())
		return false;
	found.end = tokens.End();
	return true;
}

// the node whose keyword was read, as scanStatement()
bool scanNode(Tokens &tokens, Found &found) {
	std::string type;
	for (auto word = 0; word < 4; ++word) {
		if (false == tokens.Next())
			return false;
		type = tokens.Lower();
	}
	auto const end{world_source_prefab::NodeEnd(type)};
	found.kind = std::format("node {}", type);
	found.type = typeOf("node", type);
	if (type == "eventlauncher")
		return scanLauncher(tokens, found);
	if (end.empty() || false == tokens.SkipUntil(end))
		return false;
	found.end = tokens.End();
	return true;
}

// so many words, whatever they are
bool takeWords(Tokens &tokens, int const count) {
	for (auto word = 0; word < count; ++word) {
		if (false == tokens.Next())
			return false;
	}
	return true;
}

// a word alone, as the loader reads it: an endtrainset without its trainset is one too (calkowo_v2/v2_dekoracje.scm has one); lua and
// skin (the default skin of the suspensions of the catenary of the file) take a word
bool standsAlone(std::string_view const keyword) {
	constexpr std::array<std::string_view, 8> words{"endorigin", "endscale", "group", "endgroup", "firstinit", "lua", "endtrainset", "skin"};
	return std::ranges::find(words, keyword) != words.end();
}

// the statement ends with the last word read, where all of it was
bool endsHere(Tokens const &tokens, Found &found, bool const read) {
	if (read)
		found.end = tokens.End();
	return read;
}

// the statement starting at the keyword read; false where the text holds something the scan doesn't know (the rest of it then text)
bool scanStatement(Tokens &tokens, Found &found, bool const fileEnd) {
	auto const keyword{tokens.Lower()};
	found.begin = tokens.Begin();
	found.kind = keyword;
	found.type = typeOf(keyword, {});
	if (keyword == "origin" || keyword == "rotate" || keyword == "scale")
		return endsHere(tokens, found, takeWords(tokens, 3));
	if (standsAlone(keyword))
		return endsHere(tokens, found, takeWords(tokens, keyword == "lua" || keyword == "skin" ? 1 : 0));
	if (keyword == "include")
		return scanInclude(tokens, found, fileEnd);
	// a condition of the old builds (cond !renamedevents endcond, linia61/ruch2011.ctr), whose words this one reads as unknown ones,
	// each alone: text, up to its end, after which the scan goes on
	if (keyword == "cond")
		return endsHere(tokens, found, tokens.SkipUntil("endcond"));
	if (keyword == "node")
		return scanNode(tokens, found);
	auto const end{world_source_prefab::StatementEnd(keyword)};
	if (end.empty() && false == loaderReads(keyword)) {
		// a word no statement begins with: the loader logs it and goes on from the next word (state_serializer::deserialize_statement()),
		// and so does the scan (baltyk_euro2012.scn begins with "/$n")
		found.kind = "a word no statement begins with";
		found.passedOver = true;
		return endsHere(tokens, found, true);
	}
	return endsHere(tokens, found, false == end.empty() && tokens.SkipUntil(end));
}

void countRecord(std::string_view const name, std::size_t const moved) {
	std::scoped_lock const lock{censusLock()};
	++census().records[std::string{name}];
	census().moved += moved;
}

void countKept(std::string_view const name, std::string_view const reason, std::string note) {
	std::scoped_lock const lock{censusLock()};
	++census().kept[std::format("{}: {}", name, reason)];
	census().notes.push_back(std::move(note));
}

void noteDropped(std::vector<std::string> notes, std::size_t const replaced) {
	if (notes.empty())
		return;
	std::scoped_lock const lock{censusLock()};
	census().dropped += notes.size() - replaced;
	census().replaced += replaced;
	std::ranges::move(notes, std::back_inserter(census().notes));
}

// the statement by its keyword and its name, as the census names it: event <name>, node <name> (<type>)
std::string statementName(std::string_view const statement) {
	auto const words{writtenWords(statement).words};
	if (words.size() > 4 && lowered(words[0]) == "node")
		return std::format("node \"{}\" ({})", words[3], words[4]);
	if (words.size() > 1)
		return std::format("{} \"{}\"", words[0], words[1]);
	return "a statement";
}

void countUntyped(std::string_view const kind) {
	std::scoped_lock const lock{censusLock()};
	++census().untyped[std::string{kind}];
}

// whether the text from the place to the line end before it is white space only; to the start of the text only where the text starts
// its file
bool firstOnLine(std::string_view const text, std::size_t const place, bool const fileStart) {
	auto const line{place == 0 ? std::string_view::npos : text.rfind('\n', place - 1)};
	if (line == std::string_view::npos && false == fileStart)
		return false;
	auto const from{line == std::string_view::npos ? 0 : line + 1};
	return text.substr(from, place - from).find_first_not_of(" \t\r") == std::string_view::npos;
}

// whether a line end is between the two places
bool lineEndBetween(std::string_view const text, std::size_t const from, std::size_t const to) {
	return text.substr(from, to - from).find('\n') != std::string_view::npos;
}

// the scan of a text into its pieces (recordPieces()): where the text not yet in a piece begins, where the last statement ended, and
// the words the loader passes over that go into comments, each run of them on a line its first word, where "// " goes in
class PieceScan {
public:
	PieceScan(std::string_view const text, std::string_view const file, std::vector<Piece> &pieces, ScanOptions const options,
	          std::vector<std::pair<std::size_t, std::size_t>> *const places)
	    : m_text{text}, m_file{file}, m_pieces{pieces}, m_options{options}, m_places{places} {}

	void Run() {
		Tokens tokens{m_text};
		while (tokens.Next()) {
			Found found;
			if (false == scanStatement(tokens, found, m_options.fileEnd)) {
				countUntyped(std::format("{} (the rest of its run, which the scan doesn't know)", found.kind));
				closeRun(found.begin);
				break;
			}
			if (found.passedOver && passOver(found))
				continue;
			closeRun(found.begin);
			if (found.type == nullptr) {
				countUntyped(found.kind);
				m_last = found.end;
				continue;
			}
			addRecord(found);
		}
		finishRun();
		addText(m_from, m_text.size());
	}

private:
	std::string_view m_text;
	// the file of the text, for the notes of the census
	std::string_view m_file;
	std::vector<Piece> &m_pieces;
	ScanOptions m_options;
	// where each piece is in the text, where it is asked for (RecordPieces())
	std::vector<std::pair<std::size_t, std::size_t>> *m_places;
	std::size_t m_from{0};
	std::size_t m_last{0};
	// the places where "// " goes in, and the end of the last word of the run of words passed over that is open: its line may still
	// turn out to hold a statement after it
	std::vector<std::size_t> m_comments;
	std::size_t m_runEnd{std::string_view::npos};
	std::size_t m_runWords{0};

	// the text, with "// " ahead of the words passed over
	std::string passage(std::size_t const begin, std::size_t const end) const {
		std::string result;
		auto at{begin};
		for (auto const place : m_comments) {
			if (place < begin || place >= end)
				continue;
			result += m_text.substr(at, place - at);
			result += "// ";
			at = place;
		}
		result += m_text.substr(at, end - at);
		return result;
	}

	void addText(std::size_t const begin, std::size_t const end) {
		if (end <= begin)
			return;
		if (false == m_pieces.empty() && false == m_pieces.back().record.has_value() && false == m_pieces.back().instance.has_value()) {
			m_pieces.back().text += passage(begin, end);
			if (m_places != nullptr)
				m_places->back().second = end;
			return;
		}
		m_pieces.emplace_back(passage(begin, end), std::nullopt, std::nullopt);
		if (m_places != nullptr)
			m_places->emplace_back(begin, end);
	}

	// a word the loader passes over goes into a comment where it is the first on its line, or follows another such word there: true then
	bool passOver(Found const &found) {
		if (false == m_options.comments)
			return false;
		// the run of a line before, which no statement followed on its line, stays a comment
		if (m_runEnd != std::string_view::npos && lineEndBetween(m_text, m_runEnd, found.begin))
			finishRun();
		if (m_runEnd == std::string_view::npos) {
			if (false == firstOnLine(m_text, found.begin, m_options.fileStart))
				return false;
			m_comments.push_back(found.begin);
			m_runWords = 0;
		}
		m_runEnd = found.end;
		++m_runWords;
		return true;
	}

	// the run of words passed over ends ahead of the statement at the place: on its line, the words stay text
	void closeRun(std::size_t const place) {
		if (m_runEnd == std::string_view::npos)
			return;
		if (false == lineEndBetween(m_text, m_runEnd, place)) {
			keepRun();
			return;
		}
		finishRun();
	}

	// the open run of words passed over, its line ended: a comment only where "// " comments out its line and nothing else, the line whole
	// in the text, ended by a line end or the end of the file, no word of it holding a line end and no start of a block comment on it, which
	// the "// " would hide
	void finishRun() {
		if (m_runEnd == std::string_view::npos)
			return;
		auto const start{m_comments.back()};
		auto lineEnd{m_text.find('\n', start)};
		auto const ended{lineEnd != std::string_view::npos || m_options.fileEnd};
		if (lineEnd == std::string_view::npos)
			lineEnd = m_text.size();
		if (false == ended || m_runEnd > lineEnd || m_text.substr(start, lineEnd - start).find("/*") != std::string_view::npos) {
			keepRun();
			return;
		}
		m_runEnd = std::string_view::npos;
	}

	// the open run of words passed over stays text
	void keepRun() {
		m_comments.pop_back();
		m_last = m_runEnd;
		for (std::size_t word = 0; word < m_runWords; ++word)
			countUntyped("a word no statement begins with");
		m_runEnd = std::string_view::npos;
	}

	void addRecord(Found const &found) {
		Record record;
		std::size_t moved{0};
		std::vector<std::string> dropped;
		std::vector<std::pair<std::string, std::string>> replaced;
		std::vector<std::uint32_t> lineEnds;
		auto const lead{passage(m_last, found.begin)};
		std::string statement{m_text.substr(found.begin, found.end - found.begin)};
		if (found.unended)
			statement += " end";
		// the line ends are kept where the lines matter, in a stored file or a stored scenario (RecordPieces()); a region file doesn't keep them
		if (auto const failure{Make(*found.type, statement, lead, record, &moved, &dropped, &replaced, m_options.comments ? &lineEnds : nullptr)}; false == failure.empty()) {
			countKept(found.type->name, failure, std::format("{} in \"{}\" stays text, {}", statementName(statement), m_file, failure));
			m_last = found.end;
			return;
		}
		countRecord(found.type->name, moved);
		std::vector<std::string> notes;
		auto const named{dropped.empty() && replaced.empty() ? std::string{} : statementName(statement)};
		for (auto const &word : dropped)
			notes.push_back(std::format(R"({} in "{}" has the word "{}", which the game reads to no effect; its record leaves it out, writing it in a comment ahead)",
			                            named, m_file, word));
		for (auto const &[word, as] : replaced)
			notes.push_back(std::format(R"({} in "{}" has the word "{}", which the game reads as "{}"; its record writes that, with the word in a comment ahead)",
			                            named, m_file, word, as));
		noteDropped(std::move(notes), replaced.size());
		addText(m_from, m_last);
		m_pieces.push_back({{}, std::nullopt, std::move(record), std::move(lineEnds)});
		if (m_places != nullptr)
			m_places->emplace_back(m_last, found.end);
		m_from = found.end;
		m_last = found.end;
	}
};

// the pieces of a text which holds no instance record: its statements of the types of records as records, the rest as text
// Places: given, where each piece is in the text (RecordPieces())
void recordPieces(std::string_view const text, std::string_view const file, std::vector<Piece> &pieces, ScanOptions const options = {},
                  std::vector<std::pair<std::size_t, std::size_t>> *const places = nullptr) {
	PieceScan{text, file, pieces, options, places}.Run();
}

// the words of a statement of the type, each in the form the game's reading of it is compared in
std::vector<std::string> canonicalWords(Type const &type, Record const &record, std::vector<std::string> words) {
	for (std::size_t place = 0; place < words.size(); ++place) {
		if (auto text{parameterText(words[place])}; text.has_value())
			words[place] = std::move(*text);
		else if (type.Canonical != nullptr)
			words[place] = type.Canonical(record, place, words[place]);
	}
	return words;
}

} // namespace

std::span<Type const *const> Types() {
	using namespace world_source_scenario;
	using namespace world_source_scenery;
	static std::array<Type const *, 42> const types{&world_source_events::EventType(),
	                                                &world_source_events::MemoryCellType(),
	                                                &world_source_tracks::TrackType(),
	                                                &world_source_tracks::TractionType(),
	                                                &world_source_tracks::PowerSourceType(),
	                                                &world_source_tracks::SweepType(),
	                                                &world_source_tracks::TrackPointType(),
	                                                &world_source_tracks::RoadType(),
	                                                &world_source_tracks::JunctionType(),
	                                                &world_source_tracks::RoadPointType(),
	                                                &world_source_tracks::PowerLineType(),
	                                                &world_source_tracks::PowerPoleType(),
	                                                &world_source_tracks::RailProfileType(),
	                                                &ModelType(),
	                                                &ShapeType(),
	                                                &LinesType(),
	                                                &SoundType(),
	                                                &LauncherType(),
	                                                &IsolatedType(),
	                                                &TerrainType(),
	                                                &AreaType(),
	                                                &HeightmapTerrainType(),
	                                                &ConditionType(),
	                                                &PlacementType(),
	                                                &ConfigType(),
	                                                &AtmoType(),
	                                                &TimeType(),
	                                                &SkyType(),
	                                                &FirstInitType(),
	                                                &LuaType(),
	                                                &CameraType(),
	                                                &LightType(),
	                                                &DescriptionType(),
	                                                &TestType(),
	                                                &TrainsetType(),
	                                                &TrainsetEndType(),
	                                                &VehicleType(),
	                                                &IncludeType(),
	                                                &world_source_catenary::CatenaryType(),
	                                                &world_source_catenary::CatenarySkinType(),
	                                                &world_source_catenary::CatenaryFileType(),
	                                                &world_source_signal::SignalType()};
	return types;
}

Type const *FindType(std::uint32_t const tag) {
	auto const types{Types()};
	auto const found{std::ranges::find_if(types, [tag](Type const *type) { return type->tag == tag; })};
	return found == types.end() ? nullptr : *found;
}

Form const *FormOf(Record const &record) {
	auto const *type{FindType(record.type)};
	return type == nullptr || record.form >= type->forms.size() ? nullptr : &type->forms[record.form];
}

void SetChecker(std::uint32_t const tag, Checker const checker) {
	std::scoped_lock const lock{checkersLock()};
	checkers()[tag] = checker;
}

void MakeRecords(bool const make) {
	making().store(make);
}

bool Making() {
	return making().load();
}

std::string Word(double const value) {
	std::array<char, 400> buffer{};
	auto const [end, error]{std::to_chars(buffer.data(), buffer.data() + buffer.size(), value, std::chars_format::fixed)};
	return error == std::errc{} ? std::string{buffer.data(), end} : std::string{"0"};
}

std::string Word(std::int64_t const value) {
	return std::format("{}", value);
}

double ReadReal(std::string_view const word) {
	// a number past the range of the doubles (1e999) the libraries of C++ read apart: infinity with MSVC, the largest double with
	// libstdc++; and a denormal one (1e-320) as they please. it is read as no number (NaN), so that no record of it is made anywhere
	auto const digits{word.starts_with('+') ? word.substr(1) : word};
	double number{0.0};
	if (auto const result{std::from_chars(digits.data(), digits.data() + digits.size(), number)}; result.ec == std::errc::result_out_of_range)
		return std::numeric_limits<double>::quiet_NaN();
	if (auto const value{gameNumber<double>(word)}; value == 0.0 || std::isnormal(value))
		return value;
	return std::numeric_limits<double>::quiet_NaN();
}

std::int64_t ReadInteger(std::string_view const word) {
	return gameNumber<long long>(word);
}

bool QuotedInside(std::string_view const word) {
	if (word.empty() || word.front() == '"' || word.find('\\') != std::string_view::npos || std::ranges::count(word, '"') % 2 != 0)
		return false;
	auto inside{false};
	auto previous{'\0'};
	for (auto const letter : word) {
		if (letter == '"')
			inside = !inside;
		// a separator, or the start of a comment (two slashes, or a slash and an asterisk), outside the quotes would split the word, or put a comment into the middle of
		// its statement
		else if (false == inside && (separator(letter) || (previous == '/' && (letter == '/' || letter == '*'))))
			return false;
		previous = inside ? '\0' : letter;
	}
	return std::ranges::count(word, '"') > 0;
}

std::string Lowered(std::string_view const word) {
	return lowered(word);
}

Value TextValue(std::string word) {
	return Value{true, {Scalar{std::move(word)}}, {}, {}};
}

Value RealValue(double const number) {
	return Value{true, {Scalar{number}}, {}, {}};
}

Value WholeValue(std::int64_t const number) {
	return Value{true, {Scalar{number}}, {}, {}};
}

Value AbsentValue() {
	return Value{false, {}, {}, {}};
}

Value NumberValue(std::string_view const word, bool const whole) {
	if (auto slot{SlotOfWord(word)}; slot.has_value() && std::holds_alternative<TextTemplate>(*slot))
		return Value{true, {std::move(*slot)}, {}, {}};
	return whole ? WholeValue(ReadInteger(word)) : RealValue(ReadReal(word));
}

bool PlainNumber(std::string_view const word, double &value) {
	// past the range of the doubles or denormal it is no number, as ReadReal() reads it, alike with every library
	return cParser::parseNumber(word, value) && false == std::isnan(ReadReal(word));
}

std::string NumberWord(Value const &value, std::size_t const index, std::size_t &slot) {
	auto const &slots{value.numberSlots};
	while (slot < slots.size() && slots[slot].number < index)
		++slot;
	if (slot < slots.size() && slots[slot].number == index)
		return std::visit([](auto const &held) { return Word(Scalar{held}); }, slots[slot].value);
	return index < value.numbers.size() ? Word(value.numbers[index]) : std::string{};
}

bool LoaderReads(std::string_view const keyword) {
	return loaderReads(lowered(keyword));
}

std::string SentinelWord(std::uint32_t const parameter) {
	return std::format("-9876{:05}", parameter);
}

std::optional<Scalar> SlotOfWord(std::string_view const word) {
	constexpr std::string_view head{"-9876"};
	constexpr std::size_t digits{5};
	TextTemplate made;
	std::size_t from{0};
	for (auto place{word.find(head)}; place != std::string_view::npos; place = word.find(head, place + 1)) {
		auto const number{word.substr(place + head.size(), digits)};
		std::uint32_t parameter{0};
		if (auto const [end, error]{std::from_chars(number.data(), number.data() + number.size(), parameter)};
		    place < from || number.size() != digits || error != std::errc{} || end != number.data() + number.size() || parameter == 0)
			continue;
		if (place > from)
			made.parts.emplace_back(std::string{word.substr(from, place - from)});
		made.parts.emplace_back(Parameter{parameter});
		from = place + head.size() + digits;
	}
	if (made.parts.empty())
		return std::nullopt;
	if (from < word.size())
		made.parts.emplace_back(std::string{word.substr(from)});
	if (made.parts.size() == 1)
		return Scalar{std::get<Parameter>(made.parts.front())};
	return Scalar{std::move(made)};
}

std::string Word(Scalar const &value) {
	if (auto const *text{std::get_if<std::string>(&value)}; text != nullptr)
		return *text;
	if (auto const *number{std::get_if<double>(&value)}; number != nullptr)
		return Word(*number);
	if (auto const *whole{std::get_if<std::int64_t>(&value)}; whole != nullptr)
		return Word(*whole);
	if (auto const *parameter{std::get_if<Parameter>(&value)}; parameter != nullptr)
		return std::format("(p{})", parameter->number);
	std::string text;
	for (auto const &part : std::get<TextTemplate>(value).parts)
		text += std::holds_alternative<Parameter>(part) ? std::format("(p{})", std::get<Parameter>(part).number) : std::get<std::string>(part);
	return text;
}

std::string Statement(Record const &record) {
	return record.lead + statementWords(record);
}

std::string Statement(Record const &record, std::span<std::uint32_t const> const lineEnds) {
	return record.lead + statementWords(record, lineEnds);
}

bool LineEndsFit(std::span<std::uint32_t const> const lineEnds) {
	return std::ranges::is_sorted(lineEnds);
}

std::string Quoted(std::string_view const word) {
	if (QuotedInside(word))
		return std::string{word};
	auto const plain{false == word.empty() && std::ranges::none_of(word, separator) && word.find("//") == std::string_view::npos && word.find("/*") == std::string_view::npos};
	return plain ? std::string{word} : std::format("\"{}\"", word);
}

bool Spell(std::string_view const statement, Spelling &result, char const *const breaks) {
	result = {};
	cParser parser{std::string{statement}, cParser::buffer_TEXT};
	parser.expandIncludes = false;
	std::size_t previous{0};
	auto word{parser.getToken<std::string>(false, breaks)};
	while (false == word.empty()) {
		auto const begin{static_cast<std::size_t>(parser.TokenBegin())};
		auto end{static_cast<std::size_t>(parser.TokenEnd())};
		if (begin < previous || end > statement.size() || end < begin)
			return false;
		// a comment glued to the word, plain or quoted (40// speed limit), is the parser's part of its token up to its line end
		// (Tokens::Next()): it goes ahead of the next word, so that it is kept. where the word's own text can't be told (a quote inside a
		// quoted word), a comment in the token keeps the statement text
		auto const raw{statement.substr(begin, end - begin)};
		if (auto const own{ownLength(raw, word)}; own.has_value()) {
			if (auto const rest{raw.substr(*own)}; rest.starts_with("//") || rest.starts_with("/*"))
				end = begin + *own;
		}
		else {
			// quotes inside the word (do="Wejherowo"), whose parts the parser keeps in their case where it may lower the rest: the word
			// is kept as written. one whose own text can't be told otherwise (an escape) stays text
			if (false == QuotedInside(raw) || raw.find("//") != std::string_view::npos || raw.find("/*") != std::string_view::npos)
				return false;
			word = std::string{raw};
		}
		auto const gap{statement.substr(previous, begin - previous)};
		// a comment, or what the parser takes in with a word (a quote) and the scan doesn't
		if (auto const comments{commentsOf(gap)}; false == comments.empty() && false == comments.starts_with("//") && false == comments.starts_with("/*"))
			return false;
		result.gaps.emplace_back(gap);
		previous = end;
		result.words.push_back(std::move(word));
		word = parser.getToken<std::string>(false, breaks);
	}
	result.tail = statement.substr(std::min(previous, statement.size()));
	return true;
}

namespace {

// the breaks of the words by the parser, and the white space alone
constexpr char const *wordBreaks{"\n\r\t ;"};
constexpr char const *spaceBreaks{"\n\r\t "};

// the words of the statement as the game's reader of the type takes them, breaks: set to those they are split at if not by the parser
template <typename Checker_> Written wordsReadBy(Type const &type, Checker_ const checker, std::string_view const statement, char const *&breaks) {
	auto written{writtenWords(statement)};
	// a value the game's reader takes whole with ';' in it (a track's uneven 1;2;3): where the words split at ';' aren't those the game
	// reads, those split at the white space alone are tried, taken where the game reads as many. a statement the game splits at ';'
	// (an event's none; ev1; ev2;) keeps its words as they were
	if (type.wholeWords) {
		written = writtenWords(statement, spaceBreaks);
		breaks = spaceBreaks;
	}
	else if (statement.find(';') != std::string_view::npos) {
		auto const tokens{readByGame(checker, std::string{statement}).tokens.size()};
		if (auto whole{writtenWords(statement, spaceBreaks)}; (written.odd || written.words.size() != tokens) && false == whole.odd && whole.words.size() == tokens) {
			written = std::move(whole);
			breaks = spaceBreaks;
		}
	}
	return written;
}

// why the words can't be made into a record of the type, the empty string if they can. lineEnds: set to the line ends to keep, none to
// keep none
std::string refused(Type const &type, std::string_view const statement, Written const &written, char const *const breaks, bool const laidOut,
                    std::vector<std::uint32_t> *lineEnds) {
	if (written.odd || written.words.empty())
		return "its words aren't where the parser puts them";
	// the directive itself where the type is of the include directives
	if (auto const own{type.keyword == "include" ? 1 : 0}; std::ranges::any_of(written.words | std::views::drop(own), [](std::string const &word) { return lowered(word) == "include"; }))
		return "an include inside the statement";
	if (lineEnds != nullptr) {
		lineEnds->clear();
		Spelling spelling;
		if (false == laidOut && (false == Spell(statement, spelling, breaks) || false == keptLineEnds(spelling, *lineEnds)))
			return "a comment on a line of its words";
	}
	if (auto const endsIt{[&type](std::string const &word) { return beginsStatement(word) && std::ranges::find(type.innerWords, lowered(word)) == type.innerWords.end(); }};
	    false == type.nestsStatements && std::ranges::any_of(written.words | std::views::drop(headWords(written.words)), endsIt))
		return "a word which begins or ends another statement inside it: its end word is missing";
	return {};
}

// the comments of a statement ahead of its record; where the line ends are kept (Inline), one between slashes and stars without a line end goes on the line of the
// statement
void addComments(Written const &written, bool const Inline, std::string &lead)
{
	for (auto const &comment : written.comments)
		lead += Inline && inlineComments(comment) ? std::format("{} ", comment) : std::format("{}\n", comment);
}

// the words read of a statement and the words kept, without those left out of its record, by their places in ascending order
void takeOut(std::vector<std::size_t> const &dropped, std::vector<std::string> &read, std::vector<std::string> &kept) {
	for (auto place{dropped.rbegin()}; place != dropped.rend(); ++place) {
		if (*place < read.size()) {
			read.erase(read.begin() + static_cast<std::ptrdiff_t>(*place));
			kept.erase(kept.begin() + static_cast<std::ptrdiff_t>(*place));
		}
	}
}

// the line ends are numbered by the words as written: each after as many fewer words as are left out up to its place, so that a line
// end after a word left out stays, after the word before it
void renumberLineEnds(std::vector<std::size_t> const &dropped, std::vector<std::uint32_t> &lineEnds) {
	for (auto &place : lineEnds)
		place -= static_cast<std::uint32_t>(std::ranges::count_if(dropped, [place](std::size_t const word) { return word <= place; }));
}

// the words the game passes over, and those it reads as others, stay visible to the author as comments ahead of the statement: into
// the lead, and into those asked for. returns the empty string on success, the reason of the failure otherwise
std::string noteLeftOut(Written const &written, std::vector<std::size_t> const &dropped, std::vector<std::pair<std::string, std::string>> const &replaced,
                        bool const linesKept, std::string &lead, std::vector<std::string> *droppedWords,
                        std::vector<std::pair<std::string, std::string>> *replacedWords) {
	std::vector<std::string> passed;
	for (auto const place : dropped)
		passed.push_back(written.words[place]);
	if (auto failure{noteWords(passed, replaced, lead, linesKept)}; false == failure.empty())
		return failure;
	if (droppedWords != nullptr)
		droppedWords->insert(droppedWords->end(), passed.begin(), passed.end());
	if (replacedWords != nullptr)
		replacedWords->insert(replacedWords->end(), replaced.begin(), replaced.end());
	return {};
}

} // namespace

std::string Make(Type const &type, std::string_view const statement, std::string_view const lead, Record &record, std::size_t *moved,
                 std::vector<std::string> *droppedWords, std::vector<std::pair<std::string, std::string>> *replacedWords, std::vector<std::uint32_t> *lineEnds) {
	auto const checker{checkerOf(type.tag)};
	auto const laidOut{type.ReadLaidOut != nullptr && type.LaidOut != nullptr};
	if (checker == nullptr || (false == laidOut && (type.Read == nullptr || type.Words == nullptr)))
		return "the game's reading of the type isn't in this build";
	char const *breaks{wordBreaks};
	auto const written{wordsReadBy(type, checker, statement, breaks)};
	if (auto failure{refused(type, statement, written, breaks, laidOut, lineEnds)}; false == failure.empty())
		return failure;
	record = Record{};
	record.type = type.tag;
	std::vector<std::size_t> dropped;
	if (auto failure{laidOut ? type.ReadLaidOut(statement, record, dropped) : type.Read(written.words, record, dropped)}; false == failure.empty())
		return failure;
	if (auto failure{checkFields(record)}; false == failure.empty())
		return failure;
	record.lead = lead;
	if (false == laidOut)
		addComments(written, lineEnds != nullptr, record.lead);
	auto original{readByGame(checker, std::string{statement})};
	if (false == original.ended)
		return "the game doesn't read it to its end (a value missing)";
	if (original.tokens.size() != written.words.size())
		return "the game reads its words otherwise than as they are written";
	std::ranges::sort(dropped);
	auto kept{written.words};
	takeOut(dropped, original.tokens, kept);
	if (lineEnds != nullptr)
		renumberLineEnds(dropped, *lineEnds);
	auto const made{readByGame(checker, statementWords(record))};
	if (false == made.ended)
		return "the statement of its fields isn't read to its end";
	if (false == sameWords(canonicalWords(type, record, original.tokens), canonicalWords(type, record, made.tokens)) || false == sameWords(original.texts, made.texts))
		return "the statement of its fields reads otherwise";
	if (moved != nullptr)
		*moved = laidOut ? 0 : written.comments.size();
	if (auto failure{noteLeftOut(written, dropped, readAsOthers(original.tokens, made.tokens, kept), lineEnds != nullptr, record.lead, droppedWords, replacedWords)}; false == failure.empty())
		return failure;
	return {};
}

std::string CheckFields(Record const &record) {
	return checkFields(record);
}

std::string Check(Record const &record) {
	auto const *type{FindType(record.type)};
	if (auto const *form{FormOf(record)}; type == nullptr || form == nullptr)
		return "a type or a form this build doesn't know";
	if (auto failure{checkFields(record)}; false == failure.empty())
		return failure;
	auto const checker{checkerOf(record.type)};
	if (checker == nullptr)
		return "the game's reading of the type isn't in this build";
	if (false == readByGame(checker, statementWords(record)).ended)
		return "the game doesn't read its statement to its end";
	return {};
}

std::string CheckField(Field const &field, Value const &value) {
	return checkValue(field, value);
}

MemberUse UseOf(Field const &group, Group const &values, std::size_t const member) {
	if (auto const use{world_source_events::MemberUse(group, values, member)}; use.has_value())
		return *use;
	return world_source_tracks::MemberUse(group, values, member).value_or(group.Group()[member].optional ? MemberUse::optional : MemberUse::needed);
}

std::vector<std::pair<std::string_view, std::string>> References(Record const &record) {
	std::vector<std::pair<std::string_view, std::string>> result;
	if (auto const *form{FormOf(record)}; form != nullptr)
		referencesOf(form->fields, record.values, result);
	return result;
}

void Write(world_source_binary::FieldWriter &fields, Record const &record) {
	auto const *type{FindType(record.type)};
	auto const *form{FormOf(record)};
	auto const layout{type != nullptr && form != nullptr ? std::max(type->oldest, layoutOf(form->fields, record.values)) : 1};
	fields.U32(record.type);
	fields.U32(type != nullptr ? layout : 0);
	fields.U32(record.form);
	fields.Text(record.lead);
	world_source_binary::FieldWriter values;
	if (form != nullptr) {
		for (std::size_t index = 0; index < form->fields.size(); ++index)
			writeValue(values, form->fields[index], layout, index < record.values.size() ? record.values[index] : Value{});
	}
	fields.Text(values.Bytes());
}

bool ReadValues(std::string_view const bytes, std::span<Field const> const fields, std::uint32_t const layout, std::vector<Value> &values) {
	world_source_binary::FieldReader reader{bytes};
	values.assign(fields.size(), Value{});
	for (std::size_t index = 0; index < fields.size(); ++index) {
		if (false == readValue(reader, fields[index], layout, values[index]))
			return false;
	}
	return reader.Done();
}

std::string Read(world_source_binary::FieldReader &fields, Record &record) {
	record = Record{};
	record.type = fields.U32();
	auto const version{fields.U32()};
	record.form = fields.U32();
	record.lead = fields.Text();
	auto const values{fields.Text()};
	if (fields.Failed())
		return "its fields are broken";
	auto const *type{FindType(record.type)};
	if (type == nullptr)
		return std::format("a record of the type {:08x}, which this build doesn't know", record.type);
	if (version > type->version)
		return std::format("a record of the type {} of the layout {}, newer than this build reads ({})", type->name, version, type->version);
	if (version < type->oldest)
		return std::format("a record of the type {} of the layout {}, older than this build reads ({})", type->name, version, type->oldest);
	auto const *form{FormOf(record)};
	if (form == nullptr)
		return std::format("a record of the type {} of a form this build doesn't know", type->name);
	if (false == ReadValues(values, form->fields, version, record.values))
		return std::format("the fields of a record of the type {} are broken", type->name);
	// values a writer of this build doesn't make (a file of another tool, or a faulty one): the statement isn't made of them
	if (auto failure{checkFields(record)}; false == failure.empty())
		return std::format("a record of the type {} whose fields are wrong: {}", type->name, failure);
	return {};
}

std::vector<Piece> Pieces(std::string_view const text, std::string_view const file) {
	std::vector<Piece> pieces;
	std::vector<world_source_prefab::Piece> parts;
	if (world_source_prefab::Maker() != nullptr)
		parts = world_source_prefab::Pieces(text);
	else
		parts.emplace_back(std::string{text}, std::nullopt);
	for (auto &part : parts) {
		if (part.instance.has_value())
			pieces.push_back({{}, std::move(part.instance), std::nullopt});
		else if (Making())
			recordPieces(part.text, file, pieces);
		else if (false == pieces.empty() && false == pieces.back().record.has_value() && false == pieces.back().instance.has_value())
			pieces.back().text += part.text;
		else
			pieces.emplace_back(std::move(part.text), std::nullopt, std::nullopt);
	}
	if (pieces.empty())
		pieces.emplace_back();
	return pieces;
}

std::vector<Piece> RecordPieces(std::string_view const text, std::string_view const file, TextEnd const end, TextStart const start) {
	std::vector<Piece> pieces;
	recordPieces(text, file, pieces, {true, end == TextEnd::file, start == TextStart::file});
	if (pieces.empty())
		pieces.emplace_back();
	return pieces;
}

std::vector<Piece> RecordPieces(std::string_view const text, std::vector<std::pair<std::size_t, std::size_t>> &places, std::string_view const file) {
	std::vector<Piece> pieces;
	places.clear();
	// the text as it is, without the words passed over put into comments, so that the places are those of the text
	recordPieces(text, file, pieces, {}, &places);
	if (pieces.empty()) {
		pieces.emplace_back();
		places.emplace_back(0, 0);
	}
	return pieces;
}

std::string Text(std::vector<Piece> const &pieces) {
	std::string text;
	for (auto const &piece : pieces) {
		if (piece.record.has_value())
			text += Statement(*piece.record, piece.lineEnds);
		else if (piece.instance.has_value())
			text += world_source_prefab::Directive(*piece.instance);
		else
			text += piece.text;
	}
	return text;
}

Census TakeCensus() {
	std::scoped_lock const lock{censusLock()};
	return std::exchange(census(), Census{});
}

void AddToCensus(Census const &taken) {
	std::scoped_lock const lock{censusLock()};
	for (auto const &[name, count] : taken.records)
		census().records[name] += count;
	for (auto const &[reason, count] : taken.kept)
		census().kept[reason] += count;
	for (auto const &[kind, count] : taken.untyped)
		census().untyped[kind] += count;
	census().moved += taken.moved;
	std::ranges::copy(taken.notes, std::back_inserter(census().notes));
	census().dropped += taken.dropped;
	census().replaced += taken.replaced;
}

} // namespace world_source_record
