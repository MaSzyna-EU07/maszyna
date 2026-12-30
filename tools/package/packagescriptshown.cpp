/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagescriptshown.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <format>
#include <utility>

#include "tools/package/packagetexts.h"

namespace package_tool {

namespace {

using world_source_record::Lowered;

// a mark is a comment of its own: <sign><number><sign> label, between the opening and the end of a comment. the sign is no letter of a scenery
constexpr char sign{'\x01'};
constexpr std::string_view opening{"/*\x01"};
static_assert(opening.size() == ShownScript::MarkOpening);
// so many statements alike one after another are folded to one line
constexpr std::size_t leastOfGroup{3};

// numbers of a path of a track: a point with its cant, two vectors, a point with its cant, the radius
constexpr std::size_t numbersOfPath{15};

bool isValue(std::string_view const word) {
	return IsNumber(word) || word.find("(p") != std::string_view::npos;
}

std::vector<ScriptLine> trackLines(Script const &script, ScriptPart const &part) {
	// node, two distances, the name, the kind; the type, the length, the width, the friction, the sound, the quality, the damage, the
	// surroundings, whether it is seen
	constexpr std::size_t head{14};
	constexpr std::size_t materials{6};
	auto const count{part.words.size()};
	if (count < head + numbersOfPath)
		return {};
	auto const seen{Lowered(script.Word(part, head - 1)) == "vis"};
	auto const first{seen ? head + materials : head};
	auto last{first};
	while (last < count && isValue(script.Word(part, last)))
		++last;
	auto const paths{(last - std::min(first, last)) / numbersOfPath};
	if (paths == 0 || first + paths * numbersOfPath != last)
		return {};
	std::vector<ScriptLine> lines;
	if (seen)
		lines.emplace_back(head, Text("materials"));
	constexpr std::array<std::pair<std::size_t, char const *>, 5> points{{{0, "start"}, {4, "vector 1"}, {7, "vector 2"}, {10, "end"}, {14, "radius"}}};
	for (std::size_t path = 0; path < paths; ++path) {
		for (auto const &[place, name] : points)
			lines.emplace_back(first + path * numbersOfPath + place, paths == 1 ? std::string{Text(name)} : Format("path {}: {}", path + 1, Text(name)));
	}
	// the options after them, and the end word
	if (last + 1 < count)
		lines.emplace_back(last, std::string{});
	lines.emplace_back(count - 1, std::string{});
	return lines;
}

std::vector<ScriptLine> tractionLines(Script const &script, ScriptPart const &part) {
	constexpr std::size_t head{12};
	constexpr std::array<char const *, 4> points{"contact wire: start", "contact wire: end", "messenger: start", "messenger: end"};
	auto const rest{head + 3 * points.size()};
	if (part.words.size() <= rest)
		return {};
	for (auto word{head}; word < rest; ++word) {
		if (false == isValue(script.Word(part, word)))
			return {};
	}
	std::vector<ScriptLine> lines;
	for (std::size_t point = 0; point < points.size(); ++point)
		lines.emplace_back(head + 3 * point, Text(points[point]));
	lines.emplace_back(rest, std::string{});
	lines.emplace_back(part.words.size() - 1, std::string{});
	return lines;
}

// whether the node is of the kinds folded: lists of vertices
bool isList(std::string_view const kind) {
	return kind.starts_with("triangle") || kind.starts_with("line");
}

std::string kindOf(Script const &script, ScriptPart const &part) {
	return part.words.size() > 5 && Lowered(script.Word(part, 0)) == "node" ? Lowered(script.Word(part, 4)) : std::string{};
}

// the word of the texture of triangles: after the kind, or after the material
std::size_t textureOf(Script const &script, ScriptPart const &part) {
	if (Lowered(script.Word(part, 5)) != "material")
		return 5;
	for (std::size_t word = 6; word + 1 < part.words.size(); ++word) {
		if (Lowered(script.Word(part, word)) == "endmaterial")
			return word + 1;
	}
	return 5;
}

// a vertex of triangles on each line
std::vector<ScriptLine> triangleLines(Script const &script, ScriptPart const &part) {
	std::vector<ScriptLine> lines;
	auto const texture{textureOf(script, part)};
	if (texture + 2 >= part.words.size())
		return {};
	lines.emplace_back(texture + 1, std::string{});
	for (auto word{texture + 1}; word + 2 < part.words.size(); ++word) {
		if (Lowered(script.Word(part, word)) == "end")
			lines.emplace_back(word + 1, std::string{});
	}
	lines.emplace_back(part.words.size() - 1, std::string{});
	return lines;
}

std::size_t pointsOf(Script const &script, ScriptPart const &part, bool const triangles) {
	if (false == triangles)
		return part.words.size() > 10 ? (part.words.size() - 10) / 3 : 0;
	std::size_t points{1};
	for (auto word{textureOf(script, part) + 1}; word < part.words.size(); ++word)
		points += script.Word(part, word) == "end" ? 1 : 0;
	return points;
}

bool blank(std::string_view const text) {
	return text.find_first_not_of(" \t\r\n") == std::string_view::npos;
}

std::string_view textOf(Script const &script, ScriptPart const &part) {
	return std::string_view{script.Text()}.substr(part.begin, part.end - part.begin);
}

// a label without what would end the comment it is in
std::string plain(std::string_view const label) {
	std::string text;
	for (auto const letter : label) {
		if (letter != sign && letter != '*' && letter != '\n')
			text += letter;
	}
	return text;
}

} // namespace

std::vector<ScriptLine> LinesOf(Script const &script, ScriptPart const &part) {
	if (part.shape != ScriptShape::whole)
		return {};
	auto const kind{kindOf(script, part)};
	if (kind == "track")
		return trackLines(script, part);
	if (kind == "traction")
		return tractionLines(script, part);
	return kind.starts_with("triangle") ? triangleLines(script, part) : std::vector<ScriptLine>{};
}

std::vector<std::string> ParameterNames(Script const &script) {
	struct Place {
		std::string_view keyword;
		std::string_view kind;
		std::size_t word;
		char const *name;
	};
	static constexpr std::array<Place, 21> places{{{"origin", "", 1, "place x"},
	                                               {"origin", "", 2, "place y (height)"},
	                                               {"origin", "", 3, "place z"},
	                                               {"rotate", "", 1, "turn about x"},
	                                               {"rotate", "", 2, "turned by"},
	                                               {"rotate", "", 3, "turn about z"},
	                                               {"scale", "", 1, "scale x"},
	                                               {"scale", "", 2, "scale y"},
	                                               {"scale", "", 3, "scale z"},
	                                               {"node", "", 1, "seen to"},
	                                               {"node", "", 2, "seen from"},
	                                               {"node", "", 3, "name"},
	                                               {"node", "model", 5, "place x"},
	                                               {"node", "model", 6, "place y (height)"},
	                                               {"node", "model", 7, "place z"},
	                                               {"node", "model", 8, "turned by"},
	                                               {"node", "model", 9, "model file"},
	                                               {"node", "model", 10, "texture"},
	                                               {"node", "triangles", 5, "texture"},
	                                               {"event", "", 1, "name"},
	                                               {"event", "", 3, "delay"}}};
	std::vector<std::string> names;
	for (auto const &part : script.Parts()) {
		auto const keyword{part.words.empty() ? std::string{} : Lowered(script.Word(part, 0))};
		auto const kind{kindOf(script, part)};
		for (auto const &place : places) {
			if (place.keyword != keyword || (false == place.kind.empty() && place.kind != kind) || place.word >= part.words.size())
				continue;
			// a word which is a parameter, or begins with one (the name of an event: (p1)_open)
			auto const word{script.Word(part, place.word)};
			std::size_t number{0};
			if (false == word.starts_with("(p") || std::from_chars(word.data() + 2, word.data() + word.size(), number).ec != std::errc{} || number == 0 || number > 999)
				continue;
			names.resize(std::max(names.size(), number));
			if (auto &name{names[number - 1]}; name.empty())
				name = Text(place.name);
		}
	}
	return names;
}

std::vector<std::string> ParameterNames(std::string_view const text) {
	Script script;
	script.SetText(std::string{text});
	return ParameterNames(script);
}

std::string ShownScript::markText(std::size_t const number) const {
	return std::format("{}{}{} {} */", opening, number, sign, m_marks[number].label);
}

std::string ShownScript::add(Mark mark) {
	mark.label = plain(mark.label);
	m_marks.push_back(std::move(mark));
	return markText(m_marks.size() - 1);
}

std::string ShownScript::Show(std::vector<ScriptRun> const &runs, bool const anew) {
	m_anew = anew;
	m_marks.clear();
	m_laidOut.clear();
	std::string shown;
	for (auto const &run : runs) {
		std::string_view text{run.text};
		if (false == run.heading.empty()) {
			// the rotation a fragment opens with, which turns nothing
			constexpr std::string_view turn{"rotate 0 0 0\n"};
			auto const hidden{text.starts_with(turn) ? turn.size() : 0};
			shown += add({run.heading, std::string{text.substr(0, hidden)}, true, 0});
			shown += '\n';
			text.remove_prefix(hidden);
		}
		showText(text, shown, false);
	}
	return shown;
}

// the text as it is shown; alone: each statement folded alone
void ShownScript::showText(std::string_view const text, std::string &shown, bool const alone) {
	Script script;
	script.SetText(std::string{text});
	auto const &parts{script.Parts()};
	std::size_t next{0};
	while (next < parts.size()) {
		auto const index{next++};
		auto const &part{parts[index]};
		auto const gap{part.words.empty() ? part.end - part.begin : static_cast<std::size_t>(part.words.front().begin)};
		shown += textOf(script, part).substr(0, gap);
		if (part.words.empty())
			continue;
		auto const kind{part.shape == ScriptShape::whole ? kindOf(script, part) : std::string{}};
		if (kind.empty() || false == isList(kind)) {
			shown += laidOut(script, part);
			continue;
		}
		auto const triangles{kind.starts_with("triangle")};
		auto const texture{triangles ? std::string{script.Word(part, textureOf(script, part))} : std::string{}};
		auto points{pointsOf(script, part, triangles)};
		// those alike after it, with nothing written between them
		auto last{index};
		while (false == alone && last + 1 < parts.size() && parts[last + 1].shape == ScriptShape::whole && kindOf(script, parts[last + 1]) == kind &&
		       blank(textOf(script, parts[last + 1]).substr(0, parts[last + 1].words.front().begin)) &&
		       (false == triangles || script.Word(parts[last + 1], textureOf(script, parts[last + 1])) == texture)) {
			++last;
			points += pointsOf(script, parts[last], triangles);
		}
		auto const count{last - index + 1};
		if (count < leastOfGroup) {
			last = index;
			points = pointsOf(script, part, triangles);
		}
		auto const name{Text(triangles ? "triangles" : "lines")};
		auto const what{texture.empty() ? std::string{name} : std::format("{}  \xC2\xB7  {}", name, texture)};
		auto const begin{part.begin + gap};
		std::string kept{text.substr(begin, parts[last].end - begin)};
		if (last > index)
			shown += add({Format("{}, objects: {}, points: {}", what, count, points), std::move(kept), false, count});
		else
			shown += add({Format("{}, points: {}", what, points), std::move(kept), false, 1});
		next = last + 1;
	}
}

// a statement with its lines, noted as it was
std::string ShownScript::laidOut(Script const &script, ScriptPart const &part) {
	auto const statement{textOf(script, part).substr(part.words.front().begin)};
	auto const lines{LinesOf(script, part)};
	// one its author laid out stays as it is
	if (lines.empty() || (false == m_anew && statement.find('\n') != std::string_view::npos) || statement.find("/*") != std::string_view::npos || statement.find("//") != std::string_view::npos)
		return std::string{statement};
	std::string laid;
	auto next{lines.begin()};
	for (std::size_t word = 0; word < part.words.size(); ++word) {
		auto const breaks{next != lines.end() && next->word == word};
		if (breaks)
			++next;
		if (word > 0)
			laid += breaks ? '\n' : ' ';
		laid += script.Word(part, word);
	}
	if (laid != statement)
		m_laidOut.insert_or_assign(laid, std::string{statement});
	return laid;
}

std::optional<std::pair<ShownScript::Mark const *, std::size_t>> ShownScript::MarkAt(std::string_view const text, std::size_t const place) const {
	auto const rest{text.substr(std::min(place, text.size()))};
	if (false == rest.starts_with(opening))
		return std::nullopt;
	std::size_t number{0};
	if (auto const digits{rest.substr(opening.size(), 20)};
	    std::from_chars(digits.data(), digits.data() + digits.size(), number).ec != std::errc{} || number >= m_marks.size())
		return std::nullopt;
	auto const mark{markText(number)};
	if (false == rest.starts_with(mark))
		return std::nullopt;
	return std::pair{&m_marks[number], mark.size()};
}

std::string ShownScript::Expanded(std::string_view const text) const {
	std::string expanded;
	std::size_t from{0};
	auto place{text.find(opening)};
	while (place != std::string_view::npos) {
		if (auto const mark{MarkAt(text, place)}; mark.has_value()) {
			expanded += text.substr(from, place - from);
			if (false == mark->first->heading)
				expanded += mark->first->text;
			from = place + mark->second;
		}
		place = text.find(opening, std::max(from, place + 1));
	}
	expanded += text.substr(from);
	return expanded;
}

void ShownScript::walkGap(std::size_t const begin, std::string_view const gap, function_ref<void(Segment const &)> const visit) const {
	std::size_t from{0};
	auto place{gap.find(opening)};
	while (place != std::string_view::npos) {
		if (auto const mark{MarkAt(gap, place)}; mark.has_value()) {
			if (place > from)
				visit({begin + from, begin + place, gap.substr(from, place - from)});
			from = place + mark->second;
			// the line end after a heading is its own
			from += mark->first->heading && gap.substr(from).starts_with('\n') ? 1 : 0;
			visit({begin + place, begin + from, mark->first->text, mark->first->heading});
		}
		place = gap.find(opening, std::max(from, place + 1));
	}
	if (from < gap.size())
		visit({begin + from, begin + gap.size(), gap.substr(from)});
}

void ShownScript::walk(Script const &shown, function_ref<void(Segment const &)> const visit) const {
	for (auto const &part : shown.Parts()) {
		auto const text{textOf(shown, part)};
		auto const gap{text.substr(0, part.words.empty() ? text.size() : part.words.front().begin)};
		walkGap(part.begin, gap, visit);
		auto const statement{text.substr(gap.size())};
		if (statement.empty())
			continue;
		auto const was{m_laidOut.find(statement)};
		visit({part.begin + gap.size(), part.end, was == m_laidOut.end() ? statement : std::string_view{was->second}});
	}
}

std::vector<std::string> ShownScript::Written(Script const &shown) const {
	std::vector<std::string> runs;
	walk(shown, [&runs](Segment const &segment) {
		// what is ahead of the first heading, if anything, belongs to the first fragment
		if (runs.empty() || (segment.heading && (runs.size() > 1 || false == runs.front().empty())))
			runs.emplace_back();
		runs.back() += segment.written;
	});
	if (runs.empty())
		runs.emplace_back();
	return runs;
}

namespace {

// the lines a statement laid out has in the view, each the line of its first word as the statement was written
void linesOfWords(std::string_view const shown, std::string_view const written, std::size_t &fileLine, std::vector<std::size_t> &lines) {
	constexpr std::string_view blanks{" \t\r\n"};
	auto const first{fileLine};
	std::size_t at{0};
	std::size_t place{0};
	auto numbered{fileLine};
	auto word{shown.find_first_not_of(blanks)};
	while (word != std::string_view::npos) {
		auto const breaks{shown.substr(at, word - at).find('\n') != std::string_view::npos};
		at = std::min(shown.find_first_of(blanks, word), shown.size());
		auto const next{std::min(written.find_first_not_of(blanks, place), written.size())};
		fileLine += static_cast<std::size_t>(std::ranges::count(written.substr(place, next - place), '\n'));
		place = std::min(written.find_first_of(blanks, next), written.size());
		if (breaks)
			lines.push_back(fileLine == numbered ? 0 : fileLine);
		numbered = fileLine;
		word = shown.find_first_not_of(blanks, at);
	}
	fileLine = first + static_cast<std::size_t>(std::ranges::count(written, '\n'));
}

} // namespace

std::vector<std::size_t> ShownScript::FileLines(Script const &shown) const {
	std::vector<std::size_t> lines{1};
	lines.reserve(shown.Lines());
	std::size_t fileLine{1};
	walk(shown, [&shown, &lines, &fileLine](Segment const &segment) {
		auto const text{std::string_view{shown.Text()}.substr(segment.begin, segment.end - segment.begin)};
		auto const written{static_cast<std::size_t>(std::ranges::count(segment.written, '\n'))};
		if (segment.heading) {
			// the line of the mark of the fragment, and what the fragment opens with, which isn't shown
			fileLine += 1 + written;
			if (text.ends_with('\n'))
				lines.push_back(fileLine);
			return;
		}
		if (text == segment.written) {
			for (std::size_t line = 0; line < written; ++line)
				lines.push_back(++fileLine);
			return;
		}
		if (text.starts_with(opening))
			fileLine += written;
		else
			linesOfWords(text, segment.written, fileLine, lines);
	});
	return lines;
}

std::optional<std::size_t> ShownScript::ShownAt(Script const &shown, WrittenPlace const &place) const {
	std::optional<std::size_t> run;
	std::size_t offset{0};
	std::optional<std::size_t> found;
	walk(shown, [&run, &offset, &found, &place](Segment const &segment) {
		if (segment.heading || false == run.has_value()) {
			run = run.has_value() ? *run + 1 : 0;
			offset = 0;
		}
		if (false == found.has_value() && *run == place.run && place.offset < offset + segment.written.size())
			found = segment.begin;
		offset += segment.written.size();
	});
	return found;
}

std::optional<ShownScript::WrittenPlace> ShownScript::WrittenAt(Script const &shown, std::size_t const place) const {
	std::optional<std::size_t> run;
	std::size_t offset{0};
	std::optional<WrittenPlace> found;
	walk(shown, [&run, &offset, &found, place](Segment const &segment) {
		if (segment.heading || false == run.has_value()) {
			run = run.has_value() ? *run + 1 : 0;
			offset = 0;
		}
		// the cursor behind the last word of a statement is still at it
		if (false == segment.heading && place >= segment.begin && place <= segment.end && (false == found.has_value() || place < segment.end))
			found = WrittenPlace{*run, offset};
		offset += segment.written.size();
	});
	return found;
}

std::string ShownScript::Opened(Mark const &mark) {
	// the marks move as more are added
	auto const text{mark.text};
	std::string opened;
	if (mark.statements > 1) {
		showText(text, opened, true);
		return opened;
	}
	Script script;
	script.SetText(text);
	return script.Parts().empty() ? text : laidOut(script, script.Parts().front());
}

bool ShownScript::KeepsMarks(std::string_view const text, ScriptChange const &change) const {
	// each mark begun in what was taken away is whole there, and no heading; no heading comes in twice
	for (auto place{change.removed.find(opening)}; place != std::string::npos; place = change.removed.find(opening, place + 1)) {
		if (auto const mark{MarkAt(change.removed, place)}; false == mark.has_value() || mark->first->heading)
			return false;
	}
	for (auto place{change.inserted.find(opening)}; place != std::string::npos; place = change.inserted.find(opening, place + 1)) {
		if (auto const mark{MarkAt(change.inserted, place)}; mark.has_value() && mark->first->heading)
			return false;
	}
	// and in the lines of the edit each sign is of a whole one
	auto const lineBegin{change.begin == 0 ? std::string_view::npos : text.rfind('\n', change.begin - 1)};
	auto const end{std::min(text.find('\n', change.begin + change.inserted.size()), text.size())};
	auto place{text.find(sign, lineBegin == std::string_view::npos ? 0 : lineBegin + 1)};
	while (place < end) {
		auto const mark{place < 2 ? std::nullopt : MarkAt(text, place - 2)};
		if (false == mark.has_value())
			return false;
		place = text.find(sign, place + mark->second - 2);
	}
	return true;
}

} // namespace package_tool
