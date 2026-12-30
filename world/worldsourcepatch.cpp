/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourcepatch.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <ranges>
#include <span>
#include <utility>

#include "utilities/utilities.h"

namespace world_source_patch {

namespace {

constexpr auto none{static_cast<std::size_t>(-1)};
// the line each run of a region file starts with (world/worldsource.cpp): a package whose text holds one at the start of a line isn't
// written, as it would be read as the start of a run
constexpr std::string_view runMark{"//$x "};
// how far off the edges of its tile or region a statement edited has to stay: what the place the editor has of a node may differ
// by from the one the loader gives it after the edit, read from the numbers saved
constexpr double placementMargin{1.0};
// the most lines the needle of an edit is widened by each way to be found once in its file
constexpr std::size_t widenings{8};
// the separators of the tokens, as the scenery parser has them
constexpr std::string_view separators{" \t\r\n;"};

bool separator(char const character) {
	return separators.find(character) != std::string_view::npos;
}

// the tokens of the text, comments left out ("//" up to the end of its line). false for a text with a comment the parser reads
// otherwise (one of the block kind), which isn't patched
bool words(std::string_view const text, std::vector<std::string_view> &result) {
	std::size_t at{0};
	while (at < text.size()) {
		if (separator(text[at])) {
			++at;
			continue;
		}
		if (text.substr(at).starts_with("/*"))
			return false;
		if (text.substr(at).starts_with("//")) {
			at = text.find('\n', at);
			continue;
		}
		auto end{at};
		while (end < text.size() && false == separator(text[end]))
			++end;
		result.push_back(text.substr(at, end - at));
		at = end;
	}
	return true;
}

bool number(std::string_view const word) {
	double value{0.0};
	auto const [end, error]{std::from_chars(word.data(), word.data() + word.size(), value)};
	return error == std::errc{} && end == word.data() + word.size();
}

bool transformation(std::string_view const word) {
	static constexpr std::array<std::string_view, 5> keywords{"origin", "endorigin", "scale", "endscale", "rotate"};
	auto const lower{[](char const left, char const right) { return std::tolower(static_cast<unsigned char>(left)) == right; }};
	return std::ranges::any_of(keywords, [word, &lower](std::string_view const keyword) { return std::ranges::equal(word, keyword, lower); });
}

// whether the word is the keyword, in any case
bool isKeyword(std::string_view const word, std::string_view const name) {
	auto const lower{[](char const left, char const right) { return std::tolower(static_cast<unsigned char>(left)) == right; }};
	return std::ranges::equal(word, name, lower);
}

// the words of the text ahead of the place, comments left out, a line at a time back from it until there are at least as many as asked
// for or the text begins. false where a comment of the parser's other kind, a block, is in the way
bool wordsAhead(std::string_view const text, std::size_t const place, std::size_t const count, std::vector<std::string_view> &result) {
	// the byte order mark isn't a word, as the parser leaves it out of the first token
	std::size_t const first{text.starts_with("\xEF\xBB\xBF") ? 3u : 0u};
	auto end{place};
	while (result.size() < count && end > first) {
		auto const newline{end >= 2 ? text.rfind('\n', end - 2) : std::string_view::npos};
		auto const begin{newline == std::string_view::npos ? first : newline + 1};
		std::vector<std::string_view> line;
		if (false == words(text.substr(begin, end - begin), line))
			return false;
		result.insert(result.begin(), line.begin(), line.end());
		end = begin;
	}
	return true;
}

// the text after the word, a part of it
std::string_view restAfter(std::string_view const text, std::string_view const word) {
	return text.substr(static_cast<std::size_t>(word.data() + word.size() - text.data()));
}

// what an edit changes, by the tokens of its lines before and after: comments only, or numbers too
enum class Change : std::uint8_t { comments, numbers };

// returns the empty string when the edit changes only comments and numbers, the reason why it can't be patched otherwise
std::string compare(std::string_view const before, std::string_view const after, Change &result) {
	std::vector<std::string_view> old;
	std::vector<std::string_view> edited;
	if (false == words(before, old) || false == words(after, edited))
		return "a comment of the parser's other kind (/*) is edited";
	if (old.size() != edited.size())
		return "the edit adds or removes tokens";
	// what follows the last token: a statement copied ends at its last token, with a line end added, so that an edit which changes what
	// follows the last one may move the end of the statement
	if (false == old.empty() && restAfter(before, old.back()) != restAfter(after, edited.back()))
		return "the edit changes what follows the last token of its lines";
	result = Change::comments;
	for (std::size_t index = 0; index < old.size(); ++index) {
		// a transformation is written out from the table of the logic rather than copied, and its numbers are of the statements after it
		if (transformation(old[index]))
			return "a transformation is edited";
		if (old[index] == edited[index])
			continue;
		if (false == number(old[index]) || false == number(edited[index]))
			return std::format("the edit changes \"{}\", not a number", old[index]);
		result = Change::numbers;
	}
	return {};
}

// whether the edit changes a range of a node, one of the two numbers after its keyword: an infinite range (-1) keeps a model out of the
// layer of the surroundings (TAnimModel::surroundings()), so that the split may put the statement into another file than its run's.
// needle: the old text from the start of its line on, at the place in the file; after: the new text. returns the reason why the edit
// can't be patched, the empty string when it can
std::string rangeEdit(std::string_view const text, std::size_t const place, std::string_view const needle, std::string_view const after) {
	std::vector<std::string_view> old;
	if (false == wordsAhead(text, place, 2, old))
		return "a comment of the parser's other kind (/*) is ahead of the edit";
	auto const ahead{old.size()};
	std::vector<std::string_view> edited;
	if (false == words(needle, old) || false == words(after, edited) || old.size() != ahead + edited.size())
		return "the edit adds or removes tokens";
	for (auto index{ahead}; index < old.size(); ++index) {
		if (old[index] == edited[index - ahead])
			continue;
		if ((index >= 1 && isKeyword(old[index - 1], "node")) || (index >= 2 && isKeyword(old[index - 2], "node")))
			return "the edit changes a range of a node";
	}
	return {};
}

// whether a line of the text starts with the mark of the runs
bool holdsRunMark(std::string_view const text) {
	return text.starts_with(runMark) || text.find(std::format("\n{}", runMark)) != std::string_view::npos;
}

// a text looked for in others, many megabytes of a package among them: with a searcher which skips ahead by what it holds
class Needle {
public:
	explicit Needle(std::string_view const text) : m_searcher{text.begin(), text.end()} {}

	// the place of the first one in the text from the place on, npos if there's none
	std::size_t In(std::string_view const text, std::size_t const from = 0) const {
		auto const found{std::search(text.begin() + static_cast<std::ptrdiff_t>(from), text.end(), m_searcher)};
		return found == text.end() ? std::string_view::npos : static_cast<std::size_t>(found - text.begin());
	}
	// how many times it's in the text, up to two
	std::size_t Count(std::string_view const text) const {
		std::size_t result{0};
		auto at{In(text)};
		while (at != std::string_view::npos && result < 2) {
			++result;
			at = In(text, at + 1);
		}
		return result;
	}

private:
	std::boyer_moore_horspool_searcher<std::string_view::const_iterator> m_searcher;
};

// how many times the needle is in the text, up to two
std::size_t occurrences(std::string_view const text, std::string_view const needle) {
	return Needle{needle}.Count(text);
}

// where the needle is in the texts of the runs: the run and the place in it of the first one, and how many there are, up to two
struct FoundPlace {
	std::size_t run{none};
	std::size_t at{0};
	std::size_t count{0};
};

FoundPlace findNeedle(std::span<world_source::run const> const runs, std::string_view const needle) {
	FoundPlace result;
	Needle const searched{needle};
	for (std::size_t index = 0; index < runs.size() && result.count < 2; ++index) {
		std::string_view const text{runs[index].text};
		auto const at{searched.In(text)};
		if (at == std::string_view::npos)
			continue;
		if (result.count == 0) {
			result.run = index;
			result.at = at;
		}
		result.count += searched.Count(text.substr(at));
	}
	return result;
}

// whether the place, a metre off it at least, is in the region (or the tile) of the function
template <typename RegionOf>
bool withMargin(glm::dvec2 const &place, std::uint64_t const region, RegionOf const &regionOf) {
	for (auto const dx : {-placementMargin, placementMargin}) {
		for (auto const dz : {-placementMargin, placementMargin}) {
			if (regionOf(place.x + dx, place.y + dz) != region)
				return false;
		}
	}
	return true;
}

// a statement edited stays where its run is: in its tile of the surroundings, in its region of the logic
std::string checkPlacement(world_source::run const &run, std::optional<glm::dvec2> const &placement) {
	if (false == run.surroundings && run.region == 0)
		return {};
	if (false == placement.has_value())
		return "a statement edited has no place given";
	if (run.surroundings && false == withMargin(*placement, run.region, world_source::surroundings_tile))
		return std::format("a statement edited leaves its tile of the surroundings {:016x}, or is closer than {} m to its edge", run.region, placementMargin);
	if (false == run.surroundings && false == withMargin(*placement, run.region, world_logic_cache::statement_region))
		return std::format("a statement edited leaves its region {:016x}, or is closer than {} m to its edge", run.region, placementMargin);
	return {};
}

// the bytes [begin, end) of a text
struct Span {
	std::size_t begin{0};
	std::size_t end{0};
};

// the bytes of a file an edit is found by in the package: from the start of the line it begins in to its end, carried on to the end of
// the token it ends in; for an edit which only puts text in, up to the end of the line
Span needleOf(std::string_view const text, Edit const &edit) {
	auto const begin{static_cast<std::size_t>(edit.begin)};
	auto const end{static_cast<std::size_t>(edit.end)};
	// the byte order mark isn't copied, as the parser leaves it out of the first token
	std::size_t const first{text.starts_with("\xEF\xBB\xBF") ? 3u : 0u};
	Span result{begin, end};
	while (result.begin > first && text[result.begin - 1] != '\n')
		--result.begin;
	if (begin == end) {
		while (result.end < text.size() && text[result.end] != '\r' && text[result.end] != '\n')
			++result.end;
	}
	else if (text[end - 1] != '\n') {
		while (result.end < text.size() && false == separator(text[result.end]))
			++result.end;
	}
	return result;
}

// the text of the needle with the edit made in it
std::string editedNeedle(std::string_view const needle, Span const &span, Edit const &edit) {
	auto const lead{static_cast<std::size_t>(edit.begin) - span.begin};
	auto const tail{span.end - static_cast<std::size_t>(edit.end)};
	return std::format("{}{}{}", needle.substr(0, lead), edit.text, needle.substr(needle.size() - tail));
}

// how many numbers follow the keyword of a transformation (simulation/simulationstateserializer.cpp): none for the ends of the blocks
std::size_t transformationNumbers(std::string_view const word) {
	return isKeyword(word, "origin") || isKeyword(word, "scale") || isKeyword(word, "rotate") ? 3 : 0;
}

// whether an edit of the scenario file touches a transformation: the keyword of one among the words of its lines before or after it, or
// a number of one whose keyword is among the three words ahead of its lines. true too where a block comment of the parser's other kind is
// in the way
bool transformationEdit(std::string_view const text, Edit const &edit) {
	auto const span{needleOf(text, edit)};
	auto const needle{text.substr(span.begin, span.end - span.begin)};
	auto const after{editedNeedle(needle, span, edit)};
	std::vector<std::string_view> old;
	if (false == wordsAhead(text, span.begin, 3, old))
		return true;
	auto const ahead{old.size()};
	std::vector<std::string_view> edited;
	if (false == words(needle, old) || false == words(after, edited))
		return true;
	if (std::ranges::any_of(std::span{old}.subspan(ahead), transformation) || std::ranges::any_of(edited, transformation))
		return true;
	// the numbers of a transformation ahead which go on into the lines: the edit touches them when it begins up to the end of the last
	// one, each word of the lines being a view of the text
	for (std::size_t index = 0; index < ahead; ++index) {
		auto const last{index + transformationNumbers(old[index])};
		if (last < ahead)
			continue;
		auto const end{last < old.size() ? static_cast<std::size_t>(old[last].data() + old[last].size() - text.data()) : span.end};
		if (static_cast<std::size_t>(edit.begin) <= end)
			return true;
	}
	return false;
}

// the needle widened by whole lines around it, a line each way at a time, until it's once in the text: points of tracks joined to one
// another, for one, are on lines alike. returns the needle as it was when no widening makes it once in the text
Span widened(std::string_view const text, Span const &needle) {
	std::size_t const first{text.starts_with("\xEF\xBB\xBF") ? 3u : 0u};
	auto result{needle};
	for (std::size_t step = 0; step < widenings && occurrences(text, text.substr(result.begin, result.end - result.begin)) != 1; ++step) {
		auto const was{result};
		if (result.begin > first) {
			// the line ahead, with its line end
			--result.begin;
			while (result.begin > first && text[result.begin - 1] != '\n')
				--result.begin;
		}
		if (result.end < text.size()) {
			// the rest of the line, or the line after, with its line end
			auto const lineEnd{text.find('\n', result.end)};
			result.end = lineEnd == std::string_view::npos ? text.size() : lineEnd + 1;
		}
		if (result.begin == was.begin && result.end == was.end)
			break;
	}
	return result;
}

bool blank(std::string_view const text) {
	return text.find_first_not_of(" \t\r\n") == std::string_view::npos;
}

// an edit of spaces and line ends in a file whose text after its last token is all spaces and line ends, before the edit and after it:
// the package holds the text after the last statement of a file only where it isn't blank (world_source::split())
bool blankTrailing(std::string_view const text, Edit const &edit) {
	auto const begin{static_cast<std::size_t>(edit.begin)};
	if ((begin > 0 && false == separator(text[begin - 1])) || false == blank(text.substr(begin)) || false == blank(edit.text))
		return false;
	std::vector<std::string_view> tokens;
	if (false == words(text.substr(0, begin), tokens))
		return false;
	auto const last{tokens.empty() ? std::size_t{0} : static_cast<std::size_t>(tokens.back().data() + tokens.back().size() - text.data())};
	return blank(text.substr(last, begin - last));
}

// whether an edit of the scenario concerns the package: it does inside the text the package stands for. error: an edit across its edge
bool insideStandsFor(Edit const &edit, Span const &standsFor, std::string &error) {
	auto const begin{static_cast<std::size_t>(edit.begin)};
	auto const end{static_cast<std::size_t>(edit.end)};
	if (end <= standsFor.begin || begin >= standsFor.end)
		return false;
	if (begin < standsFor.begin || end > standsFor.end) {
		error = "an edit of the scenario file goes across the edge of the text the package stands for";
		return false;
	}
	return true;
}

// a file of the package by its name, and its text before the edits
struct FileText {
	std::string name;
	std::string text;
};

// the texts of the files of the package before the edits: the runs hold the statements copied from some of them only (not those of the
// templates and of the files included with parameters, which go as their include directives), so the text of an edit found once in the
// runs may be from another file. of the scenario file the text the package stands for. returns the empty string on success, the reason
// why a file can't be read otherwise
std::string fileTexts(world_source::package const &package, std::vector<EditedFile> const &files, std::string_view const scenario, std::vector<FileText> &result) {
	result.emplace_back(std::string{scenario}, package.stands_for);
	for (auto const &name : package.files) {
		if (name == scenario)
			continue;
		if (auto const edited{std::ranges::find(files, name, &EditedFile::file)}; edited != files.end()) {
			result.emplace_back(name, edited->before);
			continue;
		}
		// in the case the file has on a case-sensitive file system, as the split reads it
		std::ifstream input{FileOnDisk(name), std::ios_base::binary};
		auto &read{result.emplace_back(name, std::string{std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{}})};
		if (false == input.is_open() || input.bad())
			return std::format("the file \"{}\" of the package can't be read", read.name);
	}
	return {};
}

// a replacement of the bytes [begin, end) of the text of a run
struct Replacement {
	std::size_t run{0};
	std::size_t begin{0};
	std::size_t end{0};
	std::string_view text;
};

// the patch of a package being worked out: the replacements in its runs, all checked before any is made
class Patcher {
public:
	Patcher(world_source::package const &package, std::vector<FileText> const &texts) : m_package{package}, m_texts{texts} {}

	// the replacement the edit of the file makes in the package, if it makes one. returns the empty string on success, the reason why
	// the edit can't be patched otherwise
	std::string Add(EditedFile const &file, Edit const &edit);
	// makes the replacements in the runs, the regions of the runs changed added to regions. returns the empty string on success, the
	// reason why they can't be made otherwise, the runs then as they were
	std::string Apply(std::vector<world_source::run> &runs, std::set<std::pair<bool, std::uint64_t>> &regions);

private:
	// why the text found once in the runs can't be patched there: it is in another file of the package too, which the run may have it
	// from. empty when it isn't
	std::string elsewhere(std::string_view file, std::string_view found) const;

	world_source::package const &m_package;
	std::vector<FileText> const &m_texts;
	std::vector<Replacement> m_replacements;
};

std::string Patcher::elsewhere(std::string_view const file, std::string_view const found) const {
	Needle const searched{found};
	for (auto const &[name, text] : m_texts) {
		if (name != file && searched.In(text) != std::string_view::npos)
			return std::format(R"(the text of an edit of "{}" is in "{}" of the package too)", file, name);
	}
	return {};
}

std::string Patcher::Add(EditedFile const &file, Edit const &edit) {
	std::string_view const before{file.before};
	if (edit.begin < 0 || edit.end < edit.begin || static_cast<std::size_t>(edit.end) > before.size())
		return std::format("an edit of \"{}\" reaches past its text", file.file);
	if (blankTrailing(before, edit))
		return {};
	auto span{needleOf(before, edit)};
	if (span.begin == span.end) {
		// text put in at the start of an empty line, the end of the file among them: found by the line ahead (the package holds the text of
		// a file after its last statement too, world_source::split())
		while (span.begin > 0 && (span.begin == span.end || before[span.begin - 1] != '\n'))
			--span.begin;
	}
	auto const needle{before.substr(span.begin, span.end - span.begin)};
	if (needle.find_first_not_of(separators) == std::string_view::npos)
		return std::format("an edit of \"{}\" has nothing around it to be found by", file.file);
	auto const after{editedNeedle(needle, span, edit)};
	auto change{Change::comments};
	if (auto const failure{compare(needle, after, change)}; false == failure.empty())
		return std::format("an edit of \"{}\" can't be patched: {}", file.file, failure);
	if (holdsRunMark(after))
		return std::format("an edit of \"{}\" starts a line with {}, the mark of the runs of a package", file.file, runMark);
	// found by the lines around it too where its own are in the file more than once
	auto const wide{widened(before, span)};
	auto const found{before.substr(wide.begin, wide.end - wide.begin)};
	if (occurrences(before, found) != 1)
		return std::format("the text of an edit of \"{}\" is in the file more than once", file.file);
	auto const place{findNeedle(m_package.runs, found)};
	if (place.count != 1)
		return std::format("the text of an edit of \"{}\" is in the package {}", file.file, place.count == 0 ? "nowhere" : "more than once");
	if (auto const failure{elsewhere(file.file, found)}; false == failure.empty())
		return failure;
	if (change == Change::numbers) {
		if (auto const failure{rangeEdit(before, span.begin, needle, after)}; false == failure.empty())
			return std::format("an edit of \"{}\" can't be patched: {}", file.file, failure);
		if (auto const failure{checkPlacement(m_package.runs[place.run], edit.placement)}; false == failure.empty())
			return std::format("an edit of \"{}\" can't be patched: {}", file.file, failure);
	}
	auto const at{place.at + (static_cast<std::size_t>(edit.begin) - wide.begin)};
	m_replacements.emplace_back(place.run, at, at + static_cast<std::size_t>(edit.end - edit.begin), edit.text);
	return {};
}

std::string Patcher::Apply(std::vector<world_source::run> &runs, std::set<std::pair<bool, std::uint64_t>> &regions) {
	std::ranges::stable_sort(m_replacements, [](Replacement const &left, Replacement const &right) { return std::pair{left.run, left.begin} < std::pair{right.run, right.begin}; });
	for (std::size_t index = 1; index < m_replacements.size(); ++index) {
		auto const &previous{m_replacements[index - 1]};
		if (previous.run == m_replacements[index].run && previous.end > m_replacements[index].begin)
			return "two edits overlap in the package";
	}
	// from the end of each run, so that the places of the replacements ahead stay as they were
	for (auto const &item : m_replacements | std::views::reverse) {
		auto &run{runs[item.run]};
		run.text.replace(item.begin, item.end - item.begin, item.text);
		regions.emplace(run.surroundings, run.region);
	}
	return {};
}

// the text the package stands for after the edits of the scenario inside it
std::string editedStandsFor(std::string_view const text, Span const &standsFor, std::span<Edit const *const> const edits) {
	std::string result;
	auto cursor{standsFor.begin};
	for (auto const *edit : edits) {
		result.append(text.substr(cursor, static_cast<std::size_t>(edit->begin) - cursor));
		result += edit->text;
		cursor = static_cast<std::size_t>(edit->end);
	}
	result.append(text.substr(cursor, standsFor.end - cursor));
	return result;
}

// the edits of the scenario file inside the text the package stands for, which is found in the file (standsFor). returns the empty
// string on success, the reason why the package can't be patched otherwise
std::string scenarioEdits(world_source::package const &package, EditedFile const &scenario, Span &standsFor, std::vector<Edit const *> &inside) {
	inside.clear();
	auto const text{world_source::LfLineEnds(package.stands_for)};
	auto const at{std::string_view{scenario.before}.find(text)};
	if (text.empty() || at == std::string_view::npos || occurrences(scenario.before, text) != 1)
		return "the text the package stands for isn't once in the scenario file";
	standsFor = {at, at + text.size()};
	for (auto const &edit : scenario.edits) {
		std::string error;
		if (insideStandsFor(edit, standsFor, error))
			inside.push_back(&edit);
		if (false == error.empty())
			return error;
		// the package was read with the transformations set ahead of it
		if (static_cast<std::size_t>(edit.end) <= standsFor.begin && transformationEdit(scenario.before, edit))
			return "a transformation of the scenario file ahead of the text the package stands for is edited";
	}
	return {};
}

// the place in the text with its line ends as "\n" (world_source::LfLineEnds()) of the place At in the text
std::int64_t lfPlace(std::string_view const text, std::int64_t const at) {
	if (at < 0 || static_cast<std::size_t>(at) > text.size())
		return at;
	std::int64_t place{at};
	for (std::size_t index = 0; index < static_cast<std::size_t>(at); ++index) {
		if (text.substr(index).starts_with("\r\n"))
			--place;
	}
	return place;
}

// the place in the text of the place At in it with its line ends as "\n" (lfPlace())
std::size_t textPlace(std::string_view const text, std::size_t const at) {
	std::size_t place{0};
	std::size_t lf{0};
	while (lf < at && place < text.size()) {
		if (false == text.substr(place).starts_with("\r\n"))
			++lf;
		++place;
	}
	return place;
}

// the scenario file with its line ends as "\n", as a package holds the text of it (world_source::split()), the edits moved with them
EditedFile lfScenario(EditedFile const &file) {
	EditedFile result{file.file, world_source::LfLineEnds(file.before), {}, file.stamp};
	for (auto const &edit : file.edits)
		result.edits.emplace_back(lfPlace(file.before, edit.begin), lfPlace(file.before, edit.end), world_source::LfLineEnds(edit.text), edit.placement);
	return result;
}

// the text the package stands for after the edits of the scenario inside it, with the line ends of the scenario file (original), as a
// full build has it. scenario: that file with its line ends as "\n" (lfScenario()), which standsFor and inside are of
std::string originalStandsFor(EditedFile const &original, EditedFile const &scenario, Span const &standsFor, std::span<Edit const *const> const inside) {
	std::vector<Edit const *> edits;
	for (auto const *edit : inside)
		edits.push_back(&original.edits[static_cast<std::size_t>(edit - scenario.edits.data())]);
	return editedStandsFor(original.before, {textPlace(original.before, standsFor.begin), textPlace(original.before, standsFor.end)}, edits);
}

// what of the edits concerns a package
struct Concerned {
	// the edited files of the package, by their places among its files
	std::vector<std::pair<std::size_t, EditedFile const *>> stamped;
	// the scenario file with its line ends as "\n" (lfScenario()), if it was edited, the text the package stands for in it and the
	// edits inside that text
	std::optional<EditedFile> scenario;
	Span standsFor;
	std::vector<Edit const *> inside;

	bool Any() const { return false == stamped.empty() || false == inside.empty(); }
};

// returns the empty string on success, the reason why the package can't be patched otherwise
std::string concerned(world_source::package const &package, std::vector<EditedFile> const &files, std::string_view const scenario, Concerned &result) {
	for (auto const &file : files) {
		if (file.file == scenario)
			result.scenario = lfScenario(file);
		if (auto const found{std::ranges::find(package.files, file.file)}; found != package.files.end())
			result.stamped.emplace_back(static_cast<std::size_t>(found - package.files.begin()), &file);
	}
	if (false == result.scenario.has_value())
		return {};
	return scenarioEdits(package, *result.scenario, result.standsFor, result.inside);
}

} // namespace

bool Concerns(world_source::package const &header, std::vector<EditedFile> const &files, std::string_view const scenario) {
	Concerned concerns;
	return false == concerned(header, files, scenario, concerns).empty() || concerns.Any();
}

std::string PatchPackage(world_source::package &package, std::vector<EditedFile> const &files, std::string_view const scenario, world_logic_cache::load_settings const &settings, PackageChange &change) {
	change = {};
	if (package.stamps.size() != package.files.size())
		return "the package has no stamps of its files";
	Concerned concerns;
	if (auto const failure{concerned(package, files, scenario, concerns)}; false == failure.empty())
		return failure;
	if (false == concerns.Any())
		return {};
	auto const &[stamped, scenarioFile, standsFor, inside]{concerns};
	// the package is of the text before the edits, with these settings
	if (world_logic_cache::source_hash(package.files, package.stamps, settings) != package.source)
		return "the source hash of the package isn't that of its stamps with the settings of the load";
	for (auto const &[index, file] : stamped) {
		if (false == world_logic_cache::stamp_of(package.stamps[index], file->before))
			return std::format("the package wasn't made of the text of \"{}\" before the edits", file->file);
	}
	std::vector<FileText> texts;
	if (auto const failure{fileTexts(package, files, scenario, texts)}; false == failure.empty())
		return failure;
	Patcher patch{package, texts};
	for (auto const &[index, file] : stamped) {
		if (file->file == scenario)
			continue;
		for (auto const &edit : file->edits) {
			if (auto const failure{patch.Add(*file, edit)}; false == failure.empty())
				return failure;
		}
	}
	for (auto const *edit : inside) {
		if (auto const failure{patch.Add(*scenarioFile, *edit)}; false == failure.empty())
			return failure;
	}
	std::set<std::pair<bool, std::uint64_t>> regions;
	if (auto const failure{patch.Apply(package.runs, regions)}; false == failure.empty())
		return failure;
	if (false == inside.empty())
		package.stands_for = originalStandsFor(*std::ranges::find(files, scenario, &EditedFile::file), *scenarioFile, standsFor, inside);
	for (auto const &[index, file] : stamped)
		package.stamps[index] = file->stamp;
	package.source = world_logic_cache::source_hash(package.files, package.stamps, settings);
	// a hash of the run on the tape and of what its statements made of the surroundings, which the package doesn't hold: left out, so
	// that the next split makes the package anew rather than taking it over
	package.key = 0;
	package.taken = false;
	change = {true, std::move(regions)};
	return {};
}

namespace {

// whether the package in the folder is of the scenario: it stands for a part of its text, whose line ends are "\n". one which isn't
// whole, or of another version, is made anew anyway
bool OfScenario(std::string const &folder, std::string_view const lfScenarioText) {
	world_source::package package;
	return world_source::read_header(folder, package) && false == package.stands_for.empty() && lfScenarioText.find(world_source::LfLineEnds(package.stands_for)) != std::string_view::npos;
}

} // namespace

std::vector<std::string> ScenarioPackages(std::string const &sceneryFolder, std::string_view const scenarioText, std::string &Error) {
	// the folders of the packages: those in the folder source/ which hold a package file, not looked into further
	std::vector<std::string> folders;
	std::error_code error;
	std::filesystem::path const root{sceneryFolder + "source"};
	// with their line ends as "\n", as the package holds the text of the scenario
	auto const lfScenarioText{world_source::LfLineEnds(scenarioText)};
	std::filesystem::recursive_directory_iterator entry{root, error};
	while (false == static_cast<bool>(error) && entry != std::filesystem::recursive_directory_iterator{}) {
		if (entry->is_directory(error) && std::filesystem::is_regular_file(entry->path() / "package.eu07", error)) {
			entry.disable_recursion_pending();
			if (auto const folder{entry->path().generic_string()}; OfScenario(folder, lfScenarioText))
				folders.push_back(folder);
		}
		entry.increment(error);
	}
	if (error && error != std::errc::no_such_file_or_directory)
		Error = std::format("the folder \"{}\" can't be read: {}", root.generic_string(), error.message());
	return folders;
}

std::string PatchPackages(std::string const &sceneryFolder, std::string_view const scenario, std::string_view const scenarioText, std::vector<EditedFile> const &files, world_logic_cache::load_settings const &settings, PatchCounts *counts) {
	PatchCounts done;
	std::string unread;
	auto const folders{ScenarioPackages(sceneryFolder, scenarioText, unread)};
	if (false == unread.empty())
		return unread;
	struct Patched {
		std::string folder;
		world_source::package package;
		std::set<std::pair<bool, std::uint64_t>> regions;
	};
	std::vector<Patched> patched;
	for (auto const &folder : folders) {
		world_source::package package;
		if (false == world_source::read_header(folder, package))
			continue;
		if (false == Concerns(package, files, scenario)) {
			++done.unchanged;
			continue;
		}
		if (auto const failure{world_source::ReadPackage(folder, package)}; false == failure.empty())
			return std::format("the package \"{}\" can't be read: {}", folder, failure);
		PackageChange change;
		if (auto const failure{PatchPackage(package, files, scenario, settings, change)}; false == failure.empty())
			return std::format("the package \"{}\" can't be patched: {}", folder, failure);
		if (change.changed)
			patched.emplace_back(folder, std::move(package), std::move(change.regions));
		else
			++done.unchanged;
	}
	// the files of the regions not patched are as they were: only the patched ones are written, with the package file
	for (auto const &[folder, package, regions] : patched) {
		if (auto const failure{world_source::write(folder, package, nullptr, &regions)}; false == failure.empty())
			return std::format("the package \"{}\" can't be written: {}", folder, failure);
		++done.patched;
	}
	if (counts != nullptr)
		*counts = done;
	return {};
}

} // namespace world_source_patch
