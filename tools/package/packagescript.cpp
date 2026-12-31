/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagescript.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <format>
#include <initializer_list>
#include <iterator>
#include <numeric>
#include <ranges>
#include <span>
#include <utility>

#include "tools/package/packageevents.h"
#include "utilities/parser.h"
#include "world/worldsourceevents.h"
#include "world/worldsourceprefab.h"

namespace package_tool {

namespace {

using world_source_record::Lowered;
using world_source_record::Record;
using world_source_record::Type;

// a window of the text read into words, made larger until a statement is whole in it
constexpr std::size_t firstWindow{std::size_t{64} << 10u};

struct Words {
	// with places in the whole text
	std::vector<std::pair<std::size_t, std::size_t>> places;
	// whether the parser's word ends where its place does, with white space or nothing after it
	std::vector<bool> apart;
	// whether they are all to the end of the text: otherwise the last one may be cut
	bool toEnd{false};
};

Words readWords(std::string_view const text, std::size_t const from, std::size_t const window) {
	Words words;
	auto const part{text.substr(from, window)};
	words.toEnd = from + part.size() == text.size();
	cParser parser{std::string{part}};
	parser.expandIncludes = false;
	for (auto token{parser.getToken<std::string>(false)}; false == token.empty(); token = parser.getToken<std::string>(false)) {
		auto const begin{static_cast<std::size_t>(parser.TokenBegin())};
		// a comment glued to the word isn't a part of it
		auto const tokenEnd{std::min(static_cast<std::size_t>(parser.TokenEnd()), part.size())};
		auto const end{WordEnd(part, begin, tokenEnd)};
		words.places.emplace_back(from + begin, from + end);
		words.apart.push_back(end == tokenEnd && (end == part.size() || std::string_view{" \t\r\n;"}.find(part[end]) != std::string_view::npos));
	}
	return words;
}

bool blank(char const letter) {
	return letter == ' ' || letter == '\t' || letter == '\r';
}

bool firstOnLine(std::string_view const text, std::size_t place) {
	while (place > 0 && blank(text[place - 1]))
		--place;
	return place == 0 || text[place - 1] == '\n';
}

bool oneOf(std::span<std::string_view const> const words, std::string_view const word) {
	return std::ranges::find(words, word) != words.end();
}

// a word which begins another statement where it is the first on its line, though the one before has no end word yet
bool beginsNext(std::string_view const word) {
	static constexpr std::array<std::string_view, 8> words{"event", "node", "include", "trainset", "endtrainset", "origin", "endorigin", "endscale"};
	return oneOf(words, word);
}

// a word which ends a statement of some kind
bool endsSome(std::string_view const word) {
	static constexpr std::array<std::string_view, 10> words{"end", "endevent", "endmodel", "endmemcell", "endtrack", "endtraction", "endtri", "endline", "endsound", "enddynamic"};
	return oneOf(words, word);
}

// a word the loader begins a statement with
bool beginsStatement(std::string_view const word) {
	return world_source_record::LoaderReads(word);
}

bool standsAlone(std::string_view const word) {
	static constexpr std::array<std::string_view, 7> words{"endorigin", "endscale", "group", "endgroup", "firstinit", "endtrainset", "reversed"};
	return oneOf(words, word);
}

std::size_t distance(std::string_view const one, std::string_view const other) {
	std::vector<std::size_t> row(other.size() + 1);
	std::iota(row.begin(), row.end(), std::size_t{0});
	for (std::size_t i = 1; i <= one.size(); ++i) {
		auto diagonal{row[0]};
		row[0] = i;
		for (std::size_t j = 1; j <= other.size(); ++j) {
			auto const changed{diagonal + (one[i - 1] == other[j - 1] ? 0 : 1)};
			diagonal = row[j];
			row[j] = std::min({row[j] + 1, row[j - 1] + 1, changed});
		}
	}
	return row.back();
}

// whether the word is the end word with something glued to it, or with a letter or two wrong
bool looksLike(std::string_view const word, std::string_view const endWord) {
	if (endsSome(word) || endWord.empty())
		return false;
	auto const letter{[](unsigned char const each) { return each >= 128 || std::isalnum(each) != 0 || each == '_'; }};
	if (word.starts_with(endWord))
		return endWord.size() > 3 || std::ranges::none_of(word.substr(endWord.size()), letter);
	return endWord.size() > 5 && word.starts_with("en") && word.size() + 3 > endWord.size() && word.size() < endWord.size() + 3 && distance(word, endWord) <= 2;
}

// the words of a list of a type, apart by spaces
bool listed(std::string_view list, std::string_view const word) {
	while (false == list.empty()) {
		auto const end{std::min(list.find(' '), list.size())};
		if (end == word.size() && list.starts_with(word))
			return true;
		list.remove_prefix(std::min(end + 1, list.size()));
	}
	return false;
}

// the type of the records of a statement of the keyword, of a node of its kind; nullptr for none
Type const *typeOf(std::string_view const keyword, std::string_view const node) {
	for (auto const *const type : world_source_record::Types()) {
		if (node.empty() ? type->node.empty() && listed(type->keyword, keyword) : listed(type->node, node))
			return type;
	}
	return nullptr;
}

// how far a statement of the text goes, and how it ends
class Shaper {
public:
	Shaper(std::string_view const text, Words const &words) : m_text{text}, m_words{words} {}

	// the statement whose first word is the one of the number, into the part; how many words it has, 0 where more of the text is needed
	std::size_t Shape(std::size_t const first, ScriptPart &part) {
		m_first = first;
		auto const keyword{lower(first)};
		part.type = typeOf(keyword, {});
		if (keyword == "node")
			return node(part);
		if (keyword == "event")
			return toEnd(part, "endevent", 2);
		if (keyword == "include")
			return toEnd(part, "end", 1);
		if (keyword == "origin" || keyword == "rotate" || keyword == "scale")
			return numbers(part);
		if (standsAlone(keyword))
			return 1;
		if (keyword == "lua" || keyword == "skin")
			return first + 1 < count() ? 2 : ending(part, 1);
		if (keyword == "cond")
			return toEnd(part, "endcond", 1);
		if (false == beginsStatement(keyword))
			return loose(part);
		auto const end{world_source_prefab::StatementEnd(keyword)};
		return end.empty() ? 1 : toEnd(part, end, 1);
	}

private:
	std::string_view m_text;
	Words const &m_words;
	std::size_t m_first{0};

	std::size_t count() const { return m_words.places.size(); }
	std::string lower(std::size_t const word) const {
		auto const &[begin, end]{m_words.places[word]};
		return Lowered(m_text.substr(begin, end - begin));
	}
	bool startsNext(std::size_t const word) const { return beginsNext(lower(word)) && firstOnLine(m_text, m_words.places[word].first); }
	// the words run out: the text ends there, or more of it is needed
	std::size_t ending(ScriptPart &part, std::size_t const taken) const {
		if (false == m_words.toEnd)
			return 0;
		part.shape = ScriptShape::noEnd;
		return taken;
	}

	std::size_t node(ScriptPart &part) const {
		for (auto word{m_first + 1}; word < m_first + 5; ++word) {
			if (word >= count() && false == m_words.toEnd)
				return 0;
			if (word >= count() || startsNext(word)) {
				part.shape = ScriptShape::noHead;
				return word - m_first;
			}
		}
		auto const kind{lower(m_first + 4)};
		part.type = typeOf("node", kind);
		if (kind == "eventlauncher")
			return launcher(part);
		if (auto const end{world_source_prefab::NodeEnd(kind)}; false == end.empty())
			return toEnd(part, end, 5);
		part.shape = ScriptShape::unknownNode;
		// to the end word of whatever it was meant to be
		for (auto word{m_first + 5}; word < count(); ++word) {
			if (endsSome(lower(word)))
				return word - m_first + 1;
			if (startsNext(word))
				return word - m_first;
		}
		return m_words.toEnd ? count() - m_first : 0;
	}

	// a launcher as TEventLauncher::Load() reads it (launcher_words::Read()): any word in the place of end is taken for it
	std::size_t launcher(ScriptPart &part) const {
		part.endWord = "end";
		// its place, the radius, the key, the time, the first event, and the word after it
		auto word{m_first + 5};
		std::size_t needed{8};
		for (std::string last; needed > 0;) {
			for (; needed > 0; --needed, ++word) {
				if (word >= count())
					return ending(part, word - m_first);
				if (startsNext(word)) {
					part.shape = ScriptShape::noEnd;
					return word - m_first;
				}
			}
			auto const read{lower(word - 1)};
			if (last.empty() && read != "end" && read != "condition" && read != "traintriggered")
				needed = 1;
			else if (last != "condition" && read == "condition")
				needed = 5;
			else if (last != "traintriggered" && read == "traintriggered")
				needed = 1;
			last = read;
		}
		return word - m_first;
	}

	std::size_t numbers(ScriptPart &part) const {
		for (auto word{m_first + 1}; word < m_first + 4; ++word) {
			if (word >= count() && false == m_words.toEnd)
				return 0;
			if (word < count()) {
				if (auto const written{lower(word)}; false == beginsStatement(written) && false == endsSome(written))
					continue;
			}
			part.shape = ScriptShape::noNumbers;
			return word - m_first;
		}
		return 4;
	}

	std::size_t loose(ScriptPart &part) const {
		part.shape = ScriptShape::loose;
		auto word{m_first + 1};
		while (word < count() && false == firstOnLine(m_text, m_words.places[word].first))
			++word;
		return word == count() && false == m_words.toEnd ? 0 : word - m_first;
	}

	// a statement to its end word, the words of its head any
	std::size_t toEnd(ScriptPart &part, std::string_view const end, std::size_t const head) const {
		part.endWord = end;
		auto const nests{part.type != nullptr && part.type->nestsStatements};
		for (auto word{m_first + 1}; word < count(); ++word) {
			auto const written{lower(word)};
			auto const taken{word - m_first};
			if (written == end)
				return taken + 1;
			if (taken < head)
				continue;
			if (startsNext(word) && (false == nests || end == "end" || written == "event" || written == "trainset")) {
				part.shape = ScriptShape::noEnd;
				return taken;
			}
			if (looksLike(written, end)) {
				part.shape = ScriptShape::misspeltEnd;
				return taken + 1;
			}
			if (nests || false == endsSome(written))
				continue;
			// the end word of another kind, where the next statement begins after it
			if (word + 1 >= count() && false == m_words.toEnd)
				return 0;
			if (word + 1 >= count() || (beginsStatement(lower(word + 1)) && firstOnLine(m_text, m_words.places[word + 1].first))) {
				part.shape = ScriptShape::otherEnd;
				return taken + 1;
			}
		}
		return ending(part, count() - m_first);
	}
};

// ---- what is wrong with a part

// a letter of a comment of Windows-1250 once read as Windows-1252, and what it was
struct BrokenLetter {
	std::string_view broken;
	std::string_view letter;
};
constexpr std::array<BrokenLetter, 15> brokenLetters{{{"\xC2\xB9", "\xC4\x85"},
                                                     {"\xC3\xA6", "\xC4\x87"},
                                                     {"\xC3\xAA", "\xC4\x99"},
                                                     {"\xC2\xB3", "\xC5\x82"},
                                                     {"\xC3\xB1", "\xC5\x84"},
                                                     {"\xC5\x93", "\xC5\x9B"},
                                                     {"\xC5\xB8", "\xC5\xBA"},
                                                     {"\xC2\xBF", "\xC5\xBC"},
                                                     {"\xC2\xA5", "\xC4\x84"},
                                                     {"\xC3\x86", "\xC4\x86"},
                                                     {"\xC3\x8A", "\xC4\x98"},
                                                     {"\xC2\xA3", "\xC5\x81"},
                                                     {"\xC3\x91", "\xC5\x83"},
                                                     {"\xC5\x92", "\xC5\x9A"},
                                                     {"\xC2\xAF", "\xC5\xBB"}}};

bool letterAt(std::string_view const text, std::size_t const place) {
	return place < text.size() && (std::isalpha(static_cast<unsigned char>(text[place])) != 0 || static_cast<unsigned char>(text[place]) >= 128);
}

// the word of the list nearest to the one written, a letter or two away; empty for none near enough
std::string nearest(std::string_view const word, std::span<std::string_view const> const known) {
	std::string best;
	auto least{std::size_t{3}};
	for (auto const each : known) {
		if (auto const changes{distance(word, each)}; changes > 0 && changes < least && changes * 3 <= each.size()) {
			least = changes;
			best = each;
		}
	}
	return best;
}

class PartChecker {
public:
	PartChecker(std::string_view const text, ScriptPart const &part) : m_text{text.substr(part.begin, part.end - part.begin)}, m_part{part} {}

	std::vector<ScriptProblem> Check() {
		checkComments();
		if (m_part.words.empty())
			return std::move(m_problems);
		auto const last{m_part.words.size() - 1};
		using enum ScriptShape;
		using enum Severity;
		switch (m_part.shape) {
		case whole:
			checkWhole();
			break;
		case noEnd:
			add(error, last, std::format(R"(the end word "{}" is missing: the game reads on, so what follows doesn't work)", m_part.endWord), after(last, " " + m_part.endWord));
			break;
		case misspeltEnd:
			add(error, last, std::format(R"("{}" should be "{}": the game doesn't know it and reads on, so what follows doesn't work)", word(last), m_part.endWord), inPlace(last, m_part.endWord));
			break;
		case otherEnd:
			add(error, last, std::format(R"(this entry ends with "{}", not with "{}": the game reads on, so what follows doesn't work)", m_part.endWord, word(last)), inPlace(last, m_part.endWord));
			break;
		case loose:
			checkLoose();
			break;
		case noNumbers: {
			std::string numbers;
			for (auto number{m_part.words.size()}; number < 4; ++number)
				numbers += lower(0) == "scale" ? " 1" : " 0";
			add(error, 0, std::format("three numbers belong after \"{}\": the game takes the next words for them", word(0)), after(last, numbers));
			break;
		}
		case noHead:
			add(error, last, "this object is cut short: after node come two distances, a name and a kind", std::nullopt);
			break;
		case unknownNode:
			checkUnknownNode();
			break;
		}
		return std::move(m_problems);
	}
	std::vector<ScriptReference> TakeReferences() { return std::move(m_references); }

private:
	std::string_view m_text;
	ScriptPart const &m_part;
	std::vector<ScriptProblem> m_problems;
	std::vector<ScriptReference> m_references;

	std::string_view word(std::size_t const index) const {
		auto const &[begin, end]{m_part.words[index]};
		return m_text.substr(begin, end - begin);
	}
	std::string lower(std::size_t const index) const { return Lowered(word(index)); }
	ScriptFix inPlace(std::size_t const index, std::string text) const { return {m_part.words[index].begin, m_part.words[index].end, std::move(text)}; }
	ScriptFix after(std::size_t const index, std::string text) const { return {m_part.words[index].end, m_part.words[index].end, std::move(text)}; }
	ScriptFix ahead(std::size_t const index, std::string text) const { return {m_part.words[index].begin, m_part.words[index].begin, std::move(text)}; }
	// the word out of the text, with the blanks ahead of it
	ScriptFix removed(std::size_t const index) const {
		auto begin{static_cast<std::size_t>(m_part.words[index].begin)};
		while (begin > 0 && (m_text[begin - 1] == ' ' || m_text[begin - 1] == '\t'))
			--begin;
		return {begin, m_part.words[index].end, {}};
	}
	void add(Severity const severity, std::size_t const index, std::string message, std::optional<ScriptFix> fix) {
		m_problems.emplace_back(severity, m_part.words[index].begin, m_part.words[index].end, std::move(message), std::move(fix));
	}
	// the words from the one of the number on, to the end of their line
	void addLine(Severity const severity, std::size_t const first, std::string message) {
		auto last{first};
		while (last + 1 < m_part.words.size() && m_text.substr(m_part.words[last].end, m_part.words[last + 1].begin - m_part.words[last].end).find('\n') == std::string_view::npos)
			++last;
		m_problems.emplace_back(severity, m_part.words[first].begin, m_part.words[last].end, std::move(message));
	}

	void checkComments() {
		std::size_t from{0};
		for (auto const &[begin, end] : m_part.words) {
			checkGap(from, m_text.substr(from, begin - from));
			from = end;
		}
		checkGap(from, m_text.substr(from));
	}
	void checkGap(std::size_t const from, std::string_view const gap) {
		if (gap.size() < 2)
			return;
		checkNotes(from, gap);
		if (auto const opened{openComment(gap)}; opened != std::string_view::npos)
			m_problems.emplace_back(Severity::error, from + opened, from + opened + 2, "this comment is never closed with */: the game passes over all that follows");
		if (std::ranges::none_of(gap, [](unsigned char const letter) { return letter >= 128; }))
			return;
		for (auto const &[broken, letter] : brokenLetters) {
			for (auto place{gap.find(broken)}; place != std::string_view::npos; place = gap.find(broken, place + broken.size())) {
				if ((place > 0 && letterAt(gap, place - 1)) || letterAt(gap, place + broken.size()))
					m_problems.emplace_back(Severity::note, from + place, from + place + broken.size(), std::format("a broken Polish letter, once probably \"{}\"", letter),
					                        ScriptFix{from + place, from + place + broken.size(), std::string{letter}});
			}
		}
	}
	// the words a statement had before it was made a record, which the comment ahead of it names (world_source_record::Make())
	void checkNotes(std::size_t const from, std::string_view const gap) {
		static constexpr std::array<std::string_view, 2> notes{"written in its record as it reads them: ", "left out of its record: "};
		for (auto const note : notes) {
			for (auto place{gap.find(note)}; place != std::string_view::npos; place = gap.find(note, place + note.size())) {
				auto const begin{place + note.size()};
				auto const end{std::min({gap.find('\n', begin), gap.find(" */", begin), gap.size()})};
				auto const words{gap.substr(begin, end - begin)};
				m_problems.emplace_back(Severity::note, from + begin, from + end,
				                        note.starts_with("left") ? std::format("written before, passed over by the game: {}", words) : std::format("written before: {}", asRead(words)));
			}
		}
	}
	// "name (read as 0)" as "name, the game reads 0"
	static std::string asRead(std::string_view const words) {
		std::string text{words};
		auto place{text.find(" (read as ")};
		while (place != std::string::npos) {
			if (auto const close{text.find(')', place)}; close != std::string::npos)
				text.erase(close, 1);
			text.replace(place, 10, " = ");
			place = text.find(" (read as ");
		}
		return text;
	}
	// where a comment which goes over lines isn't closed
	static std::size_t openComment(std::string_view const gap) {
		std::size_t at{0};
		while (at < gap.size()) {
			auto const rest{gap.substr(at)};
			auto const line{rest.starts_with("//")};
			if (false == line && false == rest.starts_with("/*")) {
				++at;
				continue;
			}
			auto const close{line ? rest.find('\n') : rest.find("*/", 2)};
			if (close == std::string_view::npos)
				return line ? std::string_view::npos : at;
			at += close + (line ? 1 : 2);
		}
		return std::string_view::npos;
	}

	void checkLoose() {
		static constexpr std::array<std::string_view, 7> known{"event", "node", "include", "trainset", "origin", "endorigin", "rotate"};
		auto const last{m_part.words.size() - 1};
		std::string message{std::format("the game doesn't know \"{}\" and passes over it", word(0))};
		std::optional<ScriptFix> fix;
		if (word(0) == "*/") {
			message = "a comment is closed here which no /* opened";
			fix = removed(0);
		}
		else if (word(0).starts_with("/$")) {
			message = "a mark of the file begins with //$: the game passes over this one";
			fix = ahead(0, "/");
		}
		else if (last > 0 && endsSome(lower(last)))
			message = std::format("an entry without its beginning, ended by \"{}\": the game passes over it", word(last));
		else if (endsSome(lower(0)))
			message = std::format("\"{}\" ends nothing here", word(0));
		else if (auto const closest{nearest(lower(0), known)}; last > 0 && false == closest.empty()) {
			message = std::format(R"(the game doesn't know "{}" and passes over it; maybe "{}"?)", word(0), closest);
			fix = inPlace(0, closest);
		}
		m_problems.emplace_back(Severity::error, m_part.words[0].begin, m_part.words[last].end, std::move(message), std::move(fix));
	}

	void checkUnknownNode() {
		using enum Severity;
		static constexpr std::array<std::string_view, 10> known{"model", "track", "memcell", "traction", "sound", "eventlauncher", "triangles", "dynamic", "lines", "tractionpowersource"};
		// what it is by its end word, where the word of its kind was left out
		static constexpr std::array<std::pair<std::string_view, std::string_view>, 6> kinds{
		    {{"endmodel", "model"}, {"endmemcell", "memcell"}, {"endtrack", "track"}, {"endtraction", "traction"}, {"endsound", "sound"}, {"endtri", "triangles"}}};
		auto const kind{std::ranges::find(kinds, lower(m_part.words.size() - 1), &std::pair<std::string_view, std::string_view>::first)};
		if (auto const closest{nearest(lower(4), known)}; false == closest.empty())
			add(error, 4, std::format(R"(the game doesn't know the kind of object "{}"; maybe "{}"?)", word(4), closest), inPlace(4, closest));
		else if (kind != kinds.end())
			add(error, 4, std::format(R"(the kind of the object belongs here, probably "{}"; the game doesn't know "{}")", kind->second, word(4)), ahead(4, std::string{kind->second} + " "));
		else
			add(error, 4, std::format("the game doesn't know the kind of object \"{}\"", word(4)), std::nullopt);
	}

	// the number of the parameter (pN) at the place of the text, and the place past it; none for one no template has
	static std::optional<std::pair<std::uint32_t, std::size_t>> parameterAt(std::string_view const text, std::size_t const place) {
		auto const close{text.find(')', place)};
		if (close == std::string_view::npos)
			return std::nullopt;
		std::uint32_t number{0};
		if (std::from_chars(text.data() + place + 2, text.data() + close, number).ptr != text.data() + close || number == 0 || number > 99999)
			return std::nullopt;
		return std::pair{number, close + 1};
	}

	// the statement as the game reads it, a parameter of a template as a number no template has
	std::string statement(std::size_t const first, std::size_t const last, bool &parameters) const {
		std::string text{m_text.substr(m_part.words[first].begin, m_part.words[last].end - m_part.words[first].begin)};
		parameters = false;
		auto place{text.find("(p")};
		while (place != std::string::npos) {
			if (auto const parameter{parameterAt(text, place)}; parameter.has_value()) {
				auto const &[number, end]{*parameter};
				text.replace(place, end - place, world_source_record::SentinelWord(number));
				parameters = true;
			}
			place = text.find("(p", place + 1);
		}
		return text;
	}

	void checkWhole() {
		auto const last{m_part.words.size() - 1};
		if (last > 4 && lower(0) == "node" && lower(4) == "eventlauncher" && lower(last) != "end")
			add(Severity::warning, last, std::format(R"(a launcher ends with "end"; the game takes "{}" for it)", word(last)), inPlace(last, "end"));
		if (lower(0) == "endtrainset")
			add(Severity::warning, 0, "no trainset is open here for this endtrainset to close", removed(0));
		if (m_part.type == nullptr)
			return;
		auto parameters{false};
		auto const text{statement(0, last, parameters)};
		Record record;
		std::vector<std::string> dropped;
		std::vector<std::pair<std::string, std::string>> others;
		if (auto const failure{world_source_record::Make(*m_part.type, text, {}, record, nullptr, &dropped, &others)}; false == failure.empty()) {
			// a word of a template stands for any: only what is wrong whatever it is
			if (false == parameters || failure.find("the game doesn't know") != std::string::npos || failure.starts_with("a number between two vertices"))
				addFailure(failure);
			return;
		}
		if (false == dropped.empty() || false == others.empty())
			addPassed(record, others);
		addReferences(record);
	}

	// the names the record refers to, at their words; one put together of a parameter isn't told
	void addReferences(Record const &record) {
		std::vector<bool> taken(m_part.words.size(), false);
		for (auto const &[refers, name] : world_source_record::References(record)) {
			auto const lowerName{Lowered(name)};
			if (lowerName.empty() || lowerName == "none")
				continue;
			// after the head of the statement: event, its name, its type
			for (std::size_t index = 2; index < m_part.words.size(); ++index) {
				auto written{lower(index)};
				if (written.size() > 1 && written.front() == '"')
					written = written.substr(1, written.size() - 2);
				if (taken[index] || written != lowerName)
					continue;
				taken[index] = true;
				m_references.emplace_back(static_cast<std::uint32_t>(index), refers);
				break;
			}
		}
		std::ranges::sort(m_references, {}, &ScriptReference::word);
	}

	void addFailure(std::string const &failure) {
		if (lower(0) == "trainset" && addVehicle())
			return;
		if (lower(0) == "event" && m_part.words.size() > 2 && failure.starts_with("an event of the type")) {
			addUnknownEvent();
			return;
		}
		// the word the reason names
		if (auto const open{failure.find('"')}; open != std::string::npos) {
			auto const name{Lowered(std::string_view{failure}.substr(open + 1, failure.find('"', open + 1) - open - 1))};
			for (std::size_t index = 1; index < m_part.words.size(); ++index) {
				if (lower(index) == name) {
					add(Severity::error, index, failure, std::nullopt);
					return;
				}
			}
		}
		if (failure.find("a value") != std::string::npos && failure.find("missing") != std::string::npos)
			add(Severity::error, m_part.words.size() - 1, "a value is missing before the end word", std::nullopt);
		else if (failure.starts_with("a number between two vertices"))
			addVertex();
		else
			addLine(Severity::error, 0, std::format("the game doesn't read this as it is written: {}", failure));
	}

	// the vehicle of a trainset which the game doesn't read; false where each of them is right alone
	bool addVehicle() {
		auto const *const type{typeOf("node", "dynamic")};
		std::size_t first{0};
		for (std::size_t index = 1; type != nullptr && index < m_part.words.size(); ++index) {
			auto const written{lower(index)};
			if (written == "node" && first == 0)
				first = index;
			if (written != "enddynamic" || first == 0)
				continue;
			// in a trainset a vehicle has its couplings where one alone has its track and its speed: as many words as it needs
			if (index - first < 12) {
				addLine(Severity::error, first, std::format("the vehicle \"{}\" of this trainset is missing a value", word(std::min(first + 3, index))));
				return true;
			}
			first = 0;
		}
		return false;
	}

	void addUnknownEvent() {
		auto const name{lower(1)};
		// the type glued to the name: "gate_openvisible 0 ..."
		std::string_view glued;
		for (auto const type : EventTypes()) {
			if (name.size() > type.size() && name.ends_with(type) && type.size() > glued.size())
				glued = type;
		}
		if (false == glued.empty()) {
			auto const at{m_part.words[1].end - glued.size()};
			m_problems.emplace_back(Severity::error, m_part.words[1].begin, m_part.words[2].end, std::format(R"(a space is missing before "{}", the type of the event: the game takes "{}" for it)", glued, word(2)),
			                        ScriptFix{at, at, " "});
			return;
		}
		if (auto const closest{nearest(lower(2), EventTypes())}; false == closest.empty())
			add(Severity::error, 2, std::format(R"(the game doesn't know the type of event "{}"; maybe "{}"?)", word(2), closest), inPlace(2, closest));
		else
			add(Severity::error, 2, std::format("the game doesn't know the type of event \"{}\"", word(2)), std::nullopt);
	}

	// the first vertex of triangles after which the word end is missing
	void addVertex() {
		constexpr std::size_t numbersOfVertex{8};
		std::size_t run{0};
		// after the texture, which may be a parameter or a number too
		std::size_t first{6};
		if (lower(5) == "material") {
			while (first < m_part.words.size() && lower(first) != "endmaterial")
				++first;
			first += 2;
		}
		for (auto index{first}; index < m_part.words.size(); ++index) {
			run = IsNumber(word(index)) || hasParameter(word(index)) ? run + 1 : 0;
			if (run <= numbersOfVertex)
				continue;
			add(Severity::error, index - 1, "the word \"end\" is missing after this vertex: the game takes the next number for it, and the rest is out of step", after(index - 1, " end"));
			return;
		}
		addLine(Severity::error, 0, "the numbers of the vertices don't come out even: one is missing, or there is one too many");
	}
	// a word passed over which changes nothing where it is: "none" of a value there isn't, and an option the game no longer has, which
	// the sceneries are full of
	bool harmless(std::size_t const index) const {
		auto const written{lower(index)};
		return written == "none" || written == "norecuperation";
	}
	static bool hasParameter(std::string_view const word) { return word.find("(p") != std::string_view::npos; }

	// the words of the statement, without the quotes around them
	std::vector<std::string> wordsUnquoted() const {
		std::vector<std::string> written;
		for (std::size_t index = 0; index < m_part.words.size(); ++index) {
			auto text{word(index)};
			if (text.size() > 1 && text.front() == '"' && text.back() == '"')
				text = text.substr(1, text.size() - 2);
			written.emplace_back(text);
		}
		return written;
	}

	// the words the game passes over, and those it reads as others, at their places
	void addPassed(Record const &record, std::vector<std::pair<std::string, std::string>> const &others) {
		if (m_part.type->Read == nullptr || m_part.type->Words == nullptr)
			return;
		auto const written{wordsUnquoted()};
		Record read;
		std::vector<std::size_t> passed;
		if (false == m_part.type->Read(written, read, passed).empty())
			return;
		std::ranges::sort(passed);
		for (auto const index : passed) {
			if (index < written.size())
				add(harmless(index) ? Severity::note : Severity::warning, index, std::format("the game passes over \"{}\"", word(index)), removed(index));
		}
		auto const made{m_part.type->Words(record)};
		std::size_t at{0};
		// the word in the place of the end word is told already
		for (std::size_t index = 0; index + 1 < written.size(); ++index) {
			if (at >= made.size())
				break;
			if (std::ranges::binary_search(passed, index))
				continue;
			auto const &as{made[at++]};
			if (auto const isOther{[&written, &as, index](auto const &other) { return Lowered(other.first) == Lowered(written[index]) && Lowered(other.second) == Lowered(as); }};
			    std::ranges::none_of(others, isOther))
				continue;
			// what the game reads is a proposal where the word is a number written wrong (3.7.75), and for the time of a launcher, whose 0 is none
			auto const real{false == IsNumber(as) || std::isdigit(static_cast<unsigned char>(written[index].front())) != 0 || lower(4) == "eventlauncher"};
			add(Severity::warning, index,
			    IsNumber(as) ? std::format("a number belongs here: the game reads \"{}\" as {}", word(index), as) : std::format(R"(the game reads "{}" as "{}")", word(index), as), real ? std::optional{inPlace(index, as)} : std::nullopt);
		}
	}
};

// a time of day as the scenarios have it: 6:30
bool isHour(std::string_view const word) {
	auto const colon{word.find(':')};
	return colon != std::string_view::npos && colon > 0 && colon + 1 < word.size() && word.find_first_not_of("0123456789:.") == std::string_view::npos;
}

// a word the loader takes for an option or a choice of the statement of a node, rather than for a name
bool isAttribute(std::string_view const word) {
	static constexpr std::array<std::string_view, 53> words{
	    "normal",     "switch",      "table",     "turn",       "road",         "river",        "cross",      "tributary", "flat",      "mountains",  "canyon",    "tunnel",      "bridge",
	    "bank",       "vis",         "unvis",     "event0",     "event1",       "event2",       "eventall0",  "eventall1", "eventall2", "velocity",   "isolated",  "overhead",    "trackbed",
	    "angle1",     "angle2",      "fouling1",  "fouling2",   "railprofile",  "sleepermodel", "friction",   "lights",    "lightcolors", "angles",   "scale",     "notransition", "material",
	    "ambient",    "diffuse",     "specular",  "endmaterial", "condition",   "else",         "randomdelay", "memcompare", "propability", "trackoccupied", "trackfree", "parallel", "headdriver", "sunken"};
	return std::ranges::find(words, Lowered(word)) != words.end();
}

// the class of a word by how it is written
WordClass classWritten(std::string_view const word) {
	using enum WordClass;
	if (word.front() == '"')
		return quoted;
	if (IsNumber(word) || isHour(word))
		return number;
	return isAttribute(word) ? attribute : other;
}

// the class of a word of a node by its place, from the keyword on
WordClass classInNode(Script const &script, ScriptPart const &part, std::size_t const first, std::size_t const place) {
	using enum WordClass;
	if (place == 4)
		return type;
	if (place < 4)
		return place == 3 ? name : number;
	// the folder, the skin and the .fiz of a vehicle
	if (place < 8 && Lowered(script.Word(part, first + 4)) == "dynamic")
		return file;
	auto const word{script.Word(part, first + place)};
	auto const written{classWritten(word)};
	return written == other && word.find_first_of("/\\") != std::string_view::npos ? file : written;
}

// the class of a word by its place in its statement, whose first word is the one of the number
WordClass classIn(Script const &script, ScriptPart const &part, std::size_t const first, std::size_t const index) {
	using enum WordClass;
	auto const word{script.Word(part, index)};
	if (index == first)
		return keyword;
	if (word.find("(p") != std::string_view::npos)
		return parameter;
	auto const statement{Lowered(script.Word(part, first))};
	auto const place{index - first};
	if (statement == "node")
		return classInNode(script, part, first, place);
	if (statement == "event" && place < 3)
		return place == 1 ? name : type;
	if (statement == "include" && place == 1)
		return file;
	if (statement == "trainset" && place < 3 && false == IsNumber(word))
		return place == 1 ? file : name;
	return classWritten(word);
}

// whether a part ended at the place before the edit; next goes past the parts which ended until there
bool endedAt(std::vector<ScriptPart> const &parts, std::size_t const place, std::size_t &next) {
	while (next < parts.size() && parts[next].end < place)
		++next;
	if (next >= parts.size() || parts[next].end != place || parts[next].words.empty())
		return false;
	++next;
	return true;
}

} // namespace

WordClasses::WordClasses(Script const &script, ScriptPart const &part) : m_script{script}, m_part{part}, m_nests{part.words.size() > 1 && Lowered(script.Word(part, 0)) == "trainset"} {}

WordClass WordClasses::Of(std::size_t const index) {
	using enum WordClass;
	if (m_part.shape == ScriptShape::loose)
		return other;
	if (index + 1 == m_part.words.size() && m_part.shape == ScriptShape::whole && false == m_part.endWord.empty())
		return keyword;
	if (false == m_nests)
		return classIn(m_script, m_part, 0, index);
	for (; m_seen <= index; ++m_seen) {
		auto const word{Lowered(m_script.Word(m_part, m_seen))};
		if (m_closed)
			m_first = 0;
		if (m_first == 0 && word == "node")
			m_first = m_seen;
		m_closed = m_first > 0 && word == "enddynamic";
	}
	return m_closed ? keyword : classIn(m_script, m_part, m_first, index);
}

std::string KindOf(ScriptProblem const &problem) {
	std::string kind;
	auto quoted{false};
	for (auto const letter : problem.message) {
		if (letter == '"')
			quoted = false == quoted;
		else if (false == quoted && std::isdigit(static_cast<unsigned char>(letter)) == 0)
			kind += letter;
	}
	return kind;
}

std::vector<std::string_view> const &EventTypes() {
	static auto const types{[]() {
		std::vector<std::string_view> names;
		for (auto const &form : world_source_events::EventType().forms) {
			if (auto const name{form.name.substr(0, form.name.find(' '))}; std::ranges::find(names, name) == names.end())
				names.push_back(name);
		}
		return names;
	}()};
	return types;
}

bool IsNumber(std::string_view const word) {
	double value{0.};
	return cParser::parseNumber(word, value);
}

std::vector<ScriptProblem> CheckPart(std::string_view const text, ScriptPart const &part) {
	return PartChecker{text, part}.Check();
}

void ReadPart(std::string_view const text, ScriptPart &part) {
	PartChecker checker{text, part};
	part.problems = checker.Check();
	part.references = checker.TakeReferences();
}

void Script::SetText(std::string text) {
	m_text = std::move(text);
	m_parts.clear();
	m_lines.assign(1, 0);
	readLines(0, 0, m_text.size());
	readParts(0, m_text.size(), 0);
	++m_revision;
}

ScriptChange Script::Edit(std::string_view const text) {
	auto const shorter{std::min(text.size(), m_text.size())};
	auto const begin{static_cast<std::size_t>(std::mismatch(text.begin(), text.begin() + static_cast<std::ptrdiff_t>(shorter), m_text.begin()).first - text.begin())};
	if (begin == text.size() && begin == m_text.size())
		return {};
	std::size_t same{0};
	while (same < shorter - begin && text[text.size() - 1 - same] == m_text[m_text.size() - 1 - same])
		++same;
	ScriptChange change{begin, m_text.substr(begin, m_text.size() - same - begin), std::string{text.substr(begin, text.size() - same - begin)}};
	Replace(begin, m_text.size() - same, change.inserted);
	return change;
}

void Script::Replace(std::size_t const begin, std::size_t const end, std::string_view const text) {
	m_text.replace(begin, end - begin, text);
	readLines(begin, end, begin + text.size());
	// the first part the edit touches, the end of the one before it included: a letter typed there belongs to its last word
	auto first{static_cast<std::size_t>(std::ranges::lower_bound(m_parts, begin, {}, &ScriptPart::end) - m_parts.begin())};
	// where a statement not whole ends depends on the word after it, and a word glued to another is read with it
	while (first > 0 && (m_parts[first - 1].shape != ScriptShape::whole || false == m_parts[first - 1].apart))
		--first;
	readParts(first, begin + text.size(), end);
	++m_revision;
}

// the lines of the text between the two places, in place of those which were there to oldEnd
void Script::readLines(std::size_t const begin, std::size_t const oldEnd, std::size_t const end) {
	auto const first{std::ranges::upper_bound(m_lines, begin)};
	auto const last{std::ranges::upper_bound(first, m_lines.end(), oldEnd)};
	for (auto &line : std::ranges::subrange{last, m_lines.end()})
		line = line + end - oldEnd;
	std::vector<std::size_t> made;
	auto const changed{std::string_view{m_text}.substr(0, end)};
	for (auto place{changed.find('\n', begin)}; place != std::string_view::npos; place = changed.find('\n', place + 1))
		made.push_back(place + 1);
	m_lines.insert(m_lines.erase(first, last), made.begin(), made.end());
}

// the parts from the first one touched on, in place of those which were there, until one ends where one ended before: what follows the
// edit, whose text ends at changeEnd now and ended at oldChangeEnd, is then as it was
void Script::readParts(std::size_t const first, std::size_t const changeEnd, std::size_t const oldChangeEnd) {
	std::vector<ScriptPart> made;
	auto next{first};
	auto at{first == 0 ? 0 : m_parts[first - 1].end};
	auto window{firstWindow};
	auto met{false};
	auto toEnd{false};
	while (false == met && false == toEnd) {
		auto const words{readWords(m_text, at, window)};
		auto const from{at};
		std::size_t word{0};
		while (word < words.places.size() && false == met) {
			ScriptPart part;
			part.begin = at;
			auto const taken{Shaper{m_text, words}.Shape(word, part)};
			// a word cut by the end of the window
			if (taken == 0 || (false == words.toEnd && word + taken >= words.places.size()))
				break;
			for (auto each{word}; each < word + taken; ++each)
				part.words.emplace_back(static_cast<std::uint32_t>(words.places[each].first - at), static_cast<std::uint32_t>(words.places[each].second - at));
			at = words.places[word + taken - 1].second;
			part.end = at;
			part.apart = words.apart[word + taken - 1];
			word += taken;
			auto const apart{part.apart};
			made.push_back(std::move(part));
			if (at < changeEnd || false == apart)
				continue;
			// where a part ended here before, the text goes on as it was, and so do the parts
			met = endedAt(m_parts, at - changeEnd + oldChangeEnd, next);
		}
		toEnd = words.toEnd;
		if (at == from)
			window *= 8;
	}
	if (false == met) {
		next = m_parts.size();
		// what follows the last statement
		if (at < m_text.size()) {
			auto &tail{made.emplace_back()};
			tail.begin = at;
			tail.end = m_text.size();
		}
	}
	for (auto &part : std::ranges::subrange{m_parts.begin() + static_cast<std::ptrdiff_t>(next), m_parts.end()}) {
		part.begin = part.begin + changeEnd - oldChangeEnd;
		part.end = part.end + changeEnd - oldChangeEnd;
	}
	auto const gone{m_parts.erase(m_parts.begin() + static_cast<std::ptrdiff_t>(first), m_parts.begin() + static_cast<std::ptrdiff_t>(next))};
	m_parts.insert(gone, std::make_move_iterator(made.begin()), std::make_move_iterator(made.end()));
	m_unchecked = static_cast<std::size_t>(std::ranges::count(m_parts, false, &ScriptPart::checked));
	++m_checks;
}

std::string_view Script::Word(ScriptPart const &part, std::size_t const word) const {
	auto const &[begin, end]{part.words[word]};
	return std::string_view{m_text}.substr(part.begin + begin, end - begin);
}

std::size_t Script::PartAt(std::size_t const place) const {
	auto const found{static_cast<std::size_t>(std::ranges::lower_bound(m_parts, place, {}, &ScriptPart::end) - m_parts.begin())};
	return m_parts.empty() ? 0 : std::min(found, m_parts.size() - 1);
}

std::size_t Script::LineOf(std::size_t const place) const {
	return static_cast<std::size_t>(std::ranges::upper_bound(m_lines, place) - m_lines.begin()) - 1;
}

bool Script::Check(std::size_t const from, std::chrono::microseconds const time) {
	if (m_unchecked == 0)
		return true;
	auto const until{std::chrono::steady_clock::now() + time};
	auto const first{PartAt(from)};
	for (std::size_t step = 0; step < m_parts.size() && m_unchecked > 0; ++step) {
		auto &part{m_parts[(first + step) % m_parts.size()]};
		if (part.checked)
			continue;
		ReadPart(m_text, part);
		part.checked = true;
		--m_unchecked;
		if (std::chrono::steady_clock::now() >= until)
			break;
	}
	++m_checks;
	return m_unchecked == 0;
}

void Script::CheckAll() {
	while (false == Check(0, std::chrono::seconds{1})) {
		// each round checks at least one part
	}
}

std::vector<ScriptProblem> Script::Problems() const {
	std::vector<ScriptProblem> problems;
	for (auto const &part : m_parts) {
		for (auto problem : part.problems) {
			problem.begin += part.begin;
			problem.end += part.begin;
			if (problem.fix.has_value()) {
				problem.fix->begin += part.begin;
				problem.fix->end += part.begin;
			}
			problems.push_back(std::move(problem));
		}
	}
	return problems;
}

} // namespace package_tool
