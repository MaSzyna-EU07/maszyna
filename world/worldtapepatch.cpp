/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldtapepatch.h"

#include <algorithm>
#include <array>
#include <format>
#include <memory>
#include <optional>

#include "utilities/parser.h"

namespace world_tape_patch {

namespace {

// the separators of a token as cParser::getToken() has them by default, and of the words of a header as cParser::headerText() has them
constexpr std::string_view tokenBreaks{"\n\r\t ;"};
constexpr std::string_view headerBreaks{"\n\r\t ;"};

// cParser folds only the ASCII letters
char lowerAscii(char const Char) {
	return (Char >= 'A' && Char <= 'Z') ? static_cast<char>(Char - 'A' + 'a') : Char;
}

bool equalNoCase(std::string_view const Left, std::string_view const Right) {
	return std::ranges::equal(Left, Right, {}, lowerAscii, lowerAscii);
}

std::string lowered(std::string_view const Text) {
	std::string result{Text};
	std::ranges::transform(result, result.begin(), lowerAscii);
	return result;
}

bool hasLetter(std::string_view const Text) {
	return std::ranges::any_of(Text, [](char const Char) { return lowerAscii(Char) >= 'a' && lowerAscii(Char) <= 'z'; });
}

bool allDigits(std::string_view const Text) {
	return !Text.empty() && std::ranges::all_of(Text, [](char const Char) { return Char >= '0' && Char <= '9'; });
}

std::string_view withoutSign(std::string_view Text) {
	if (!Text.empty() && (Text.front() == '-' || Text.front() == '+'))
		Text.remove_prefix(1);
	return Text;
}

// a number as a scenery has one: a sign, digits with a point among them or ahead of them, and an exponent
bool isNumber(std::string_view const Text) {
	auto const magnitude{withoutSign(Text)};
	auto const exponent{magnitude.find_first_of("eE")};
	auto const mantissa{magnitude.substr(0, exponent)};
	auto const point{mantissa.find('.')};
	auto const whole{mantissa.substr(0, point)};
	if (auto const fraction{point == std::string_view::npos ? std::string_view{} : mantissa.substr(point + 1)}; (whole.empty() && fraction.empty()) || (!whole.empty() && !allDigits(whole)) || (!fraction.empty() && !allDigits(fraction)))
		return false;
	return exponent == std::string_view::npos || allDigits(withoutSign(magnitude.substr(exponent + 1)));
}

std::int64_t lineCount(std::string_view const Text) {
	return static_cast<std::int64_t>(std::ranges::count(Text, '\n'));
}

// how a number may change at the place of a token of an edited text
enum class Place {
	// a value: of a node of a model, a track or a shape, of a transformation, of the camera, the fog, the light or the time, which
	// nothing goes by but the place of what the statement makes
	value,
	// a name: of a node, an event or a trainset, or the event, the isolated circuit, the model of a fouling point or the memory cell of
	// the friction a track names, which the statement table and the bindings of the regions go by
	name,
	// anything else, which may be a name: the other statements and kinds of nodes, and the tokens after one of them
	other
};

template <std::size_t Size_>
bool oneOf(std::array<std::string_view, Size_> const &Words, std::string_view const Word) {
	return std::ranges::find(Words, Word) != Words.end();
}

// the keyword which ends a node of the type, of a type whose numbers are all values but its name; empty for another type
std::string valueNodeEnd(std::string_view const Type) {
	if (Type == "model" || Type == "track")
		return std::format("end{}", Type);
	if (Type.starts_with("triangle"))
		return "endtri";
	if (Type.starts_with("line"))
		return "endline";
	return {};
}

// the places of the tokens of an edited text, statement by statement from its first token, as the editor writes a span from the
// beginning of a statement. a statement whose end can't be told, or a token which begins none of those known, leaves the rest of the
// text other
class PlaceWalk {
public:
	explicit PlaceWalk(std::vector<StatementToken> const &Tokens) : tokens{Tokens}, places(Tokens.size(), Place::other) {}

	std::vector<Place> Walk() {
		std::size_t index{0};
		while (index < tokens.size())
			index = statement(index);
		return places;
	}

private:
	// the places of the statement at the index; returns the index after it, the count of the tokens for one whose end isn't known
	std::size_t statement(std::size_t Index);
	std::size_t node(std::size_t Index);
	std::string word(std::size_t const Index) const { return Index < tokens.size() ? lowered(tokens[Index].text) : std::string{}; }
	// the index after the first token from the index which is the keyword, the count of the tokens if none is
	std::size_t after(std::size_t Index, std::string_view Keyword) const;
	void name(std::size_t const Index) {
		if (Index < places.size())
			places[Index] = Place::name;
	}
	// the tokens from First up to Last are values, but for the names among them
	void values(std::size_t First, std::size_t Last);

	std::vector<StatementToken> const &tokens;
	std::vector<Place> places;
};

std::size_t PlaceWalk::statement(std::size_t const Index) {
	// the statements of numbers only: by the count of their numbers, up to their end keyword, and with nothing after their keyword
	static constexpr std::array<std::string_view, 3> transformations{"origin", "rotate", "scale"};
	static constexpr std::array<std::string_view, 4> settings{"camera", "atmo", "light", "time"};
	static constexpr std::array<std::string_view, 5> bare{"endorigin", "endscale", "group", "endgroup", "firstinit"};
	auto const keyword{word(Index)};
	if (keyword == "node")
		return node(Index);
	if (keyword == "event" || keyword == "trainset") {
		name(Index + 1);
		return after(Index + 1, std::format("end{}", keyword));
	}
	if (oneOf(transformations, keyword)) {
		values(Index + 1, Index + 4);
		return std::min(Index + 4, tokens.size());
	}
	if (oneOf(settings, keyword)) {
		auto const end{after(Index + 1, std::format("end{}", keyword))};
		values(Index + 1, end);
		return end;
	}
	return oneOf(bare, keyword) ? Index + 1 : tokens.size();
}

std::size_t PlaceWalk::node(std::size_t const Index) {
	// the keywords of a track followed by the name of its event, isolated circuit, model of a fouling point or memory cell of the friction
	static constexpr std::array<std::string_view, 10> trackNames{"event0", "event1", "event2", "eventall0", "eventall1", "eventall2", "isolated", "fouling1", "fouling2", "friction"};
	name(Index + 3);
	auto const type{word(Index + 4)};
	auto const endmark{valueNodeEnd(type)};
	if (endmark.empty())
		return tokens.size();
	auto const end{after(Index + 5, endmark)};
	if (type == "track") {
		for (auto index{Index + 5}; index < end; ++index) {
			if (oneOf(trackNames, word(index)))
				name(index + 1);
		}
	}
	values(Index + 1, Index + 3);
	values(Index + 5, end);
	return end;
}

std::size_t PlaceWalk::after(std::size_t const Index, std::string_view const Keyword) const {
	auto const from{tokens.begin() + static_cast<std::ptrdiff_t>(std::min(Index, tokens.size()))};
	auto const found{std::ranges::find_if(from, tokens.end(), [Keyword](StatementToken const &Token) { return equalNoCase(Token.text, Keyword); })};
	return found == tokens.end() ? tokens.size() : static_cast<std::size_t>(found - tokens.begin()) + 1;
}

void PlaceWalk::values(std::size_t const First, std::size_t const Last) {
	for (auto index{First}; index < std::min(Last, places.size()); ++index) {
		if (places[index] == Place::other)
			places[index] = Place::value;
	}
}

// why the new token can't stand in the place of the old one, or the empty string when it can. Where: the place of the old token
std::string tokenChange(StatementToken const &Old, StatementToken const &New, Place const Where) {
	if (Old.included != New.included || Old.file != New.file)
		return std::format(R"("{}" comes from another file than "{}")", New.text, Old.text);
	if (Old.included && (Old.line != New.line || Old.begin != New.begin || Old.end != New.end))
		return std::format(R"("{}" comes from another place of "{}")", New.text, New.file);
	if (Old.text == New.text)
		return {};
	if (equalNoCase(Old.text, New.text))
		return std::format(R"("{}" becomes "{}", the case changed)", Old.text, New.text);
	if (!isNumber(Old.text) || !isNumber(New.text))
		return std::format(R"("{}" becomes "{}", only numbers may change)", Old.text, New.text);
	if (Where == Place::name)
		return std::format(R"(the name "{}" becomes "{}")", Old.text, New.text);
	if (Where == Place::other)
		return std::format(R"("{}" becomes "{}" in a statement whose numbers may be names)", Old.text, New.text);
	if (hasLetter(New.text) && !hasLetter(Old.text))
		return std::format(R"("{}" becomes "{}", a number with an exponent the reader may lower)", Old.text, New.text);
	return {};
}

// why the new tokens can't stand in the place of the old ones, or the empty string when they can
std::string tokensChange(PreparedEdit const &Edit) {
	if (Edit.oldTokens.size() != Edit.newTokens.size() || Edit.oldWords.size() != Edit.newWords.size())
		return std::format("{} tokens become {}", Edit.oldTokens.size(), Edit.newTokens.size());
	auto const places{PlaceWalk{Edit.oldTokens}.Walk()};
	for (std::size_t index = 0; index < Edit.oldTokens.size(); ++index) {
		if (auto const reason{tokenChange(Edit.oldTokens[index], Edit.newTokens[index], places[index])}; !reason.empty())
			return reason;
	}
	// the words of the directives: the files and the parameters of the includes, which give no token of their own
	for (std::size_t index = 0; index < Edit.oldWords.size(); ++index) {
		auto const &old{Edit.oldWords[index].text};
		auto const &next{Edit.newWords[index].text};
		if (old != next && (!isNumber(old) || !isNumber(next)))
			return std::format(R"("{}" becomes "{}", only numbers may change)", old, next);
	}
	return {};
}

// whether the text read by itself leaves a comment or a quote open at its end: then the comment or the quote goes on past the span in
// the file, and what follows the span reads otherwise than the tokens of the span say
bool leavesOpen(std::string const &Text, std::string const &Sceneryfolder, bool const Loadtraction) {
	// a word put after the text, read as a word of its own only once every comment and quote of the text is closed
	constexpr std::string_view mark{"\x01"};
	auto const words{Tokens(std::format("{} {}", Text, mark), Sceneryfolder, Loadtraction, false)};
	return words.empty() || words.back().text != mark;
}

// the edit of the span checked and tokenised. returns the empty string when it can be patched, the reason otherwise
std::string prepareEdit(FileEdits const &File, SpanEdit const &Edit, std::string const &Sceneryfolder, bool const Loadtraction, PreparedEdit &Result) {
	auto const begin{static_cast<std::size_t>(Edit.begin)};
	auto const end{static_cast<std::size_t>(Edit.end)};
	// the separator after the span ends its last token as it ends it in the file, and counts its line the same way
	auto const separated{end < File.before.size() && tokenBreaks.find(File.before[end]) != std::string_view::npos};
	auto const separator{separated ? File.before.substr(end, 1) : std::string{}};
	Result.before = File.before.substr(begin, end - begin) + separator;
	Result.after = Edit.text + separator;
	if (leavesOpen(Result.before, Sceneryfolder, Loadtraction))
		return "the old text leaves a comment or a quote open at the end of its span";
	if (leavesOpen(Result.after, Sceneryfolder, Loadtraction))
		return "the new text leaves a comment or a quote open at the end of its span";
	Result.oldTokens = Tokens(Result.before, Sceneryfolder, Loadtraction, true);
	Result.newTokens = Tokens(Result.after, Sceneryfolder, Loadtraction, true);
	Result.oldWords = Tokens(Result.before, Sceneryfolder, Loadtraction, false);
	Result.newWords = Tokens(Result.after, Sceneryfolder, Loadtraction, false);
	return tokensChange(Result);
}

// the header cParser::headerText() takes of the text: up to the end of the given count of words
std::string_view headerOf(std::string_view const Text, std::size_t const Words) {
	std::size_t position{0};
	for (std::size_t word = 0; word < Words; ++word) {
		position = std::min(Text.find_first_not_of(headerBreaks, position), Text.size());
		position = std::min(Text.find_first_of(headerBreaks, position), Text.size());
	}
	return Text.substr(0, position);
}

std::size_t wordCount(std::string_view const Text) {
	std::size_t count{0};
	std::size_t position{Text.find_first_not_of(headerBreaks)};
	while (position != std::string_view::npos) {
		++count;
		position = Text.find_first_not_of(headerBreaks, std::min(Text.find_first_of(headerBreaks, position), Text.size()));
	}
	return count;
}

// where an entry of an edited file stands among the edits of the file
struct Placement {
	// the first edit whose span ends after the beginning of the entry
	std::size_t edit{0};
	// the entry begins in the span of that edit
	bool inside{false};
	// the entry begins ahead of that span and ends in it
	bool across{false};
};

Placement placeOf(PreparedFile const &File, std::int64_t const Begin, std::int64_t const End) {
	auto const &edits{File.edits};
	auto const found{std::ranges::upper_bound(edits, Begin, {}, &PreparedEdit::end)};
	Placement result;
	result.edit = static_cast<std::size_t>(found - edits.begin());
	if (found != edits.end()) {
		result.inside = found->begin <= Begin;
		result.across = !result.inside && End > found->begin;
	}
	return result;
}

// the state of an entry after the edits of its file ahead of it: its place moved by their bytes, its line by their lines, and the line
// of the scenario file too, for a token of the scenario file
void shift(parser_tape::state &State, PreparedFile const &File, std::size_t const Edit, bool const Scenario) {
	if (Edit == 0)
		return;
	auto const &last{File.edits[Edit - 1]};
	State.begin += static_cast<std::streamoff>(last.bytesAfter);
	State.end += static_cast<std::streamoff>(last.bytesAfter);
	State.line = static_cast<std::size_t>(static_cast<std::int64_t>(State.line) + last.linesAfter);
	if (Scenario)
		State.line_main = static_cast<int>(State.line_main + last.linesAfter);
}

// the state of a token of the edited text after the edit: its place and line in the new text, in the file after the edits ahead of it
void placeNew(parser_tape::state &State, PreparedEdit const &Edit, StatementToken const &New, bool const Scenario) {
	auto const begin{Edit.begin + Edit.bytesBefore};
	State.begin = static_cast<std::streamoff>(begin + New.begin);
	State.end = static_cast<std::streamoff>(begin + New.end);
	State.line = static_cast<std::size_t>(static_cast<std::int64_t>(Edit.line) + Edit.linesBefore + static_cast<std::int64_t>(New.line) - 1);
	if (Scenario)
		State.line_main = static_cast<int>(State.line);
}

// the token of the edited text in its place on the tape: the same file, place and line
bool onTape(parser_tape::state const &State, PreparedEdit const &Edit, StatementToken const &Old) {
	return State.begin == Edit.begin + Old.begin && State.end == Edit.begin + Old.end && State.line == Edit.line + Old.line - 1;
}

// the edited statement whose entries are being patched
struct Run {
	PreparedFile const *file{nullptr};
	// the index of its file among the prepared ones, and on the tape
	std::size_t fileIndex{0};
	std::uint32_t tapeFile{0};
	std::size_t edit{0};
	// the tokens of the statement patched so far
	std::size_t token{0};
	// the first and the last of the statements of the segment its tokens are in so far
	std::size_t firstStatement{0};
	std::size_t lastStatement{0};

	bool active() const { return file != nullptr; }
	PreparedEdit const &prepared() const { return file->edits[edit]; }
	bool complete() const { return token == prepared().oldTokens.size(); }
};

// the patch of one tape, an entry at a time
class SegmentPatch {
public:
	SegmentPatch(std::string_view const Tape, std::span<world_logic_cache::statement const> const Statements, std::vector<PreparedFile> const &Edits,
	             std::string_view const Scenario, PatchedSegment &Result)
	    : input{Tape, true, true}, statements{Statements}, edits{Edits}, scenarioFile{Scenario}, result{Result} {
		result.statements.assign(Statements.begin(), Statements.end());
		result.patched.clear();
		result.ranges.clear();
		done.resize(Edits.size());
		for (std::size_t index = 0; index < Edits.size(); ++index)
			done[index].assign(Edits[index].edits.size(), false);
	}

	std::string patch();

private:
	std::string begin();
	std::string entry();
	std::string token(std::string_view Text, parser_tape::state State);
	std::string runToken(std::string_view Text, parser_tape::state State);
	std::string text(std::string_view Text);
	// whether an edit begins in the header after the last token outside the edited statements
	bool cutByEdit(std::string_view Text) const;
	std::string include(parser_tape::include_entry Entry);
	std::string runInclude(parser_tape::include_entry &Entry) const;
	std::string openRun(std::uint32_t File, std::size_t Edit);
	void closeRun();
	void noteFile(std::string_view Name);
	void placeStatements(std::size_t Offset);
	PreparedFile const *editsOf(std::uint32_t const File) const { return File < fileEdits.size() ? fileEdits[File] : nullptr; }

	parser_tape::reader input;
	parser_tape::writer output;
	std::span<world_logic_cache::statement const> statements;
	std::vector<PreparedFile> const &edits;
	std::string_view scenarioFile;
	PatchedSegment &result;
	// by the index of the file on the tape: its edits, the index of those among the prepared ones, and whether it is the scenario file
	std::vector<PreparedFile const *> fileEdits;
	std::vector<std::size_t> fileIndices;
	std::vector<bool> scenario;
	std::vector<std::vector<bool>> done;
	Run run;
	// the statement whose offset comes next
	std::size_t statement{0};
	// the file and the end of the last token outside the edited statements, before the edits, for the text after it
	std::optional<std::pair<std::uint32_t, std::int64_t>> lastToken;
};

std::string SegmentPatch::patch() {
	if (auto const failure{begin()}; !failure.empty())
		return failure;
	while (input.next_kind() != parser_tape::entry_kind::end) {
		placeStatements(input.next_offset());
		if (auto const failure{entry()}; !failure.empty())
			return failure;
	}
	if (input.broken())
		return "the tape doesn't read";
	if (run.active()) {
		if (!run.complete())
			return std::format(R"(the tape ends amid the edited statement at "{}":{})", run.file->file, run.prepared().line);
		closeRun();
	}
	if (statement != statements.size())
		return "a statement doesn't begin at an entry of the tape";
	result.tape = output.finish();
	return {};
}

std::string SegmentPatch::begin() {
	if (input.broken() || input.next_kind() != parser_tape::entry_kind::file)
		return "the tape doesn't read";
	auto const name{input.next_text()};
	noteFile(name);
	auto start{input.current()};
	// the state after the token ahead of the segment, unless it begins the tape: none has the same beginning and end
	if (auto const *file{editsOf(start.file)}; file != nullptr && start.begin < start.end) {
		auto const where{placeOf(*file, start.begin, start.end)};
		if (where.across)
			return "the segment begins amid an edited span";
		if (where.inside) {
			auto const &edit{file->edits[where.edit]};
			auto const found{std::ranges::find_if(edit.oldTokens, [&start, &edit](StatementToken const &Old) { return !Old.included && onTape(start, edit, Old); })};
			if (found == edit.oldTokens.end())
				return "the segment begins after a token the edited text doesn't hold";
			placeNew(start, edit, edit.newTokens[static_cast<std::size_t>(found - edit.oldTokens.begin())], scenario[start.file]);
		}
		else
			shift(start, *file, where.edit, scenario[start.file]);
	}
	output.begin(name, start);
	input.pop();
	return {};
}

void SegmentPatch::noteFile(std::string_view const Name) {
	auto const found{std::ranges::find_if(edits, [Name](PreparedFile const &File) { return File.file == Name; })};
	fileEdits.push_back(found != edits.end() ? std::to_address(found) : nullptr);
	fileIndices.push_back(static_cast<std::size_t>(found - edits.begin()));
	scenario.push_back(Name == scenarioFile);
}

void SegmentPatch::placeStatements(std::size_t const Offset) {
	while (statement < statements.size() && statements[statement].offset == Offset) {
		result.statements[statement].offset = output.position();
		result.statements[statement].start = output.last_state();
		++statement;
	}
}

std::string SegmentPatch::entry() {
	auto const kind{input.next_kind()};
	auto const content{input.next_text()};
	auto const directive{input.next_include()};
	input.pop();
	switch (kind) {
	case parser_tape::entry_kind::file:
		noteFile(content);
		output.file(content);
		return {};
	case parser_tape::entry_kind::token:
		return token(content, input.current());
	case parser_tape::entry_kind::text:
		return text(content);
	case parser_tape::entry_kind::include:
		return include(directive);
	default:
		output.side_effect(kind);
		return {};
	}
}

std::string SegmentPatch::openRun(std::uint32_t const File, std::size_t const Edit) {
	auto const index{fileIndices[File]};
	if (done[index][Edit])
		return std::format(R"(the span edited at "{}":{} holds entries after its statement)", edits[index].file, edits[index].edits[Edit].line);
	run.file = fileEdits[File];
	run.fileIndex = index;
	run.tapeFile = File;
	run.edit = Edit;
	run.token = 0;
	// the statement the entry being read is in: the last one placed at or before it
	if (statement == 0)
		return std::format(R"(the span edited at "{}":{} begins ahead of the first statement of the segment)", edits[index].file, edits[index].edits[Edit].line);
	run.firstStatement = statement - 1;
	run.lastStatement = run.firstStatement;
	return {};
}

void SegmentPatch::closeRun() {
	done[run.fileIndex][run.edit] = true;
	result.patched.emplace_back(run.fileIndex, run.edit);
	result.ranges.emplace_back(run.firstStatement, run.lastStatement);
	run = {};
}

std::string SegmentPatch::token(std::string_view const Text, parser_tape::state State) {
	if (run.active() && run.complete())
		closeRun();
	if (!run.active()) {
		auto const *file{editsOf(State.file)};
		if (file == nullptr) {
			lastToken.reset();
			output.token(Text, input.file_name(State.file), State);
			return {};
		}
		auto const where{placeOf(*file, State.begin, State.end)};
		if (where.across)
			return std::format(R"("{}" of "{}" begins ahead of an edited span and ends in it)", Text, file->file);
		if (!where.inside) {
			lastToken.emplace(State.file, State.end);
			shift(State, *file, where.edit, scenario[State.file]);
			output.token(Text, input.file_name(State.file), State);
			return {};
		}
		if (auto const failure{openRun(State.file, where.edit)}; !failure.empty())
			return failure;
	}
	return runToken(Text, State);
}

std::string SegmentPatch::runToken(std::string_view const Text, parser_tape::state State) {
	auto const &edit{run.prepared()};
	if (run.complete())
		return std::format(R"(the tape holds more tokens than the text edited at "{}":{})", run.file->file, edit.line);
	auto const &old{edit.oldTokens[run.token]};
	auto const &next{edit.newTokens[run.token]};
	if (!equalNoCase(Text, old.text))
		return std::format(R"(the tape holds "{}" where the text edited at "{}":{} held "{}")", Text, run.file->file, edit.line, old.text);
	if (old.included) {
		// a token of a file an include of the statement opened: the edit changes no place in it
		if (editsOf(State.file) != nullptr)
			return std::format(R"("{}" edited is included by the statement edited at "{}":{})", old.file, run.file->file, edit.line);
		if (input.file_name(State.file) != old.file || State.line != old.line || State.begin != old.begin || State.end != old.end)
			return std::format(R"("{}" of "{}" isn't on the tape where the text edited at "{}":{} has it)", old.text, old.file, run.file->file, edit.line);
	}
	else {
		if (State.file != run.tapeFile || !onTape(State, edit, old))
			return std::format(R"("{}" isn't on the tape where the text edited at "{}":{} has it)", old.text, run.file->file, edit.line);
		placeNew(State, edit, next, scenario[State.file]);
	}
	std::string patched{Text};
	if (old.text != next.text) {
		// the reader took the old token as it was written, or lowered
		patched = (Text == old.text) ? next.text : lowered(next.text);
	}
	++run.token;
	run.lastStatement = statement - 1;
	lastToken.reset();
	output.token(patched, input.file_name(State.file), State);
	return {};
}

bool SegmentPatch::cutByEdit(std::string_view const Text) const {
	if (!lastToken.has_value())
		return false;
	auto const *file{editsOf(lastToken->first)};
	if (file == nullptr)
		return false;
	auto const where{placeOf(*file, lastToken->second, lastToken->second + 1 + static_cast<std::int64_t>(Text.size()))};
	return where.inside || where.across;
}

std::string SegmentPatch::text(std::string_view const Text) {
	if (!run.active()) {
		if (cutByEdit(Text))
			return std::format(R"(a span edited in "{}" begins in the header of a statement)", editsOf(lastToken->first)->file);
		output.text(Text);
		return {};
	}
	auto const &edit{run.prepared()};
	if (run.token == 0)
		return std::format(R"(a header ahead of the tokens of the statement edited at "{}":{})", run.file->file, edit.line);
	auto const &old{edit.oldTokens[run.token - 1]};
	if (old.included) {
		// the header of a node of a file an include opened, which the edit doesn't change
		output.text(Text);
		return {};
	}
	// the header after the token as cParser::headerText() takes it, right after the token or after its separator
	auto const words{wordCount(Text)};
	auto const &next{edit.newTokens[run.token - 1]};
	for (std::size_t const skip : {std::size_t{1}, std::size_t{0}}) {
		if (auto const from{static_cast<std::size_t>(old.end) + skip}; from >= edit.before.size() || headerOf(std::string_view{edit.before}.substr(from), words) != Text || from + Text.size() >= edit.before.size())
			continue;
		auto const to{static_cast<std::size_t>(next.end) + skip};
		auto const header{to < edit.after.size() ? headerOf(std::string_view{edit.after}.substr(to), words) : std::string_view{}};
		if (to + header.size() >= edit.after.size())
			break;
		output.text(header);
		return {};
	}
	return std::format(R"(the header "{}" doesn't follow "{}" in the text edited at "{}":{})", Text, old.text, run.file->file, edit.line);
}

std::string SegmentPatch::include(parser_tape::include_entry Entry) {
	auto const *file{Entry.placed ? editsOf(Entry.parent) : nullptr};
	if (run.active() && file != nullptr && Entry.parent == run.tapeFile && Entry.begin >= run.prepared().end) {
		if (!run.complete())
			return std::format(R"(an include after the span edited at "{}":{} amid the tokens of its statement)", run.file->file, run.prepared().line);
		closeRun();
	}
	if (!run.active() && file != nullptr) {
		auto const where{placeOf(*file, Entry.begin, Entry.end)};
		if (where.across)
			return std::format(R"(an include in "{}" begins ahead of an edited span and ends in it)", file->file);
		if (where.inside) {
			if (auto const failure{openRun(Entry.parent, where.edit)}; !failure.empty())
				return failure;
		}
		else if (where.edit > 0) {
			auto const bytes{file->edits[where.edit - 1].bytesAfter};
			Entry.begin += bytes;
			Entry.end += bytes;
		}
	}
	if (run.active() && file != nullptr) {
		if (Entry.parent != run.tapeFile)
			return std::format(R"(an include of "{}" edited amid the statement edited at "{}":{})", file->file, run.file->file, run.prepared().line);
		if (auto const failure{runInclude(Entry)}; !failure.empty())
			return failure;
	}
	output.include(input.file_name(Entry.parent), input.file_name(Entry.file), Entry);
	return {};
}

// the place of an include directive of the edited text in the new text: from the beginning of its keyword to the end of the end mark
// after its parameters, the words of the directive being the same in both but for the numbers
std::string SegmentPatch::runInclude(parser_tape::include_entry &Entry) const {
	auto const &edit{run.prepared()};
	auto const begin{Entry.begin - edit.begin};
	auto const end{Entry.end - edit.begin};
	auto const first{std::ranges::find(edit.oldWords, begin, &StatementToken::begin)};
	auto const last{std::ranges::find(edit.oldWords, end, &StatementToken::end)};
	if (first == edit.oldWords.end() || last == edit.oldWords.end())
		return std::format(R"(an include isn't where the text edited at "{}":{} has it)", run.file->file, edit.line);
	auto const moved{edit.begin + edit.bytesBefore};
	Entry.begin = moved + edit.newWords[static_cast<std::size_t>(first - edit.oldWords.begin())].begin;
	Entry.end = moved + edit.newWords[static_cast<std::size_t>(last - edit.oldWords.begin())].end;
	return {};
}

} // namespace

std::vector<StatementToken> Tokens(std::string const &Text, std::string const &Sceneryfolder, bool const Loadtraction, bool const Includes) {
	std::vector<StatementToken> result;
	cParser input{Text, cParser::buffer_TEXT, Sceneryfolder, Loadtraction};
	input.expandIncludes = Includes;
	auto token{input.getToken<std::string>(false)};
	while (!token.empty()) {
		auto &item{result.emplace_back()};
		item.included = input.LineMain() < 0;
		if (item.included)
			item.file = input.Name();
		item.text = std::move(token);
		item.line = input.Line();
		item.begin = static_cast<std::int64_t>(input.TokenBegin());
		item.end = static_cast<std::int64_t>(input.TokenEnd());
		token = input.getToken<std::string>(false);
	}
	return result;
}

std::string PrepareEdits(std::vector<FileEdits> const &Edits, std::string const &Sceneryfolder, bool const Loadtraction, std::vector<PreparedFile> &Prepared) {
	Prepared.clear();
	for (auto const &file : Edits) {
		auto &prepared{Prepared.emplace_back()};
		prepared.file = file.file;
		std::int64_t bytes{0};
		std::int64_t lines{0};
		std::size_t line{1};
		std::size_t counted{0};
		for (auto const &edit : file.edits) {
			if (auto const size{static_cast<std::int64_t>(file.before.size())}; edit.begin < 0 || edit.end < edit.begin || edit.end > size || (!prepared.edits.empty() && edit.begin < prepared.edits.back().end))
				return std::format(R"(an edit of "{}" outside the file or out of order)", file.file);
			auto const begin{static_cast<std::size_t>(edit.begin)};
			line += static_cast<std::size_t>(lineCount(std::string_view{file.before}.substr(counted, begin - counted)));
			counted = begin;
			auto &item{prepared.edits.emplace_back()};
			item.begin = edit.begin;
			item.end = edit.end;
			item.line = line;
			item.bytesBefore = bytes;
			item.linesBefore = lines;
			bytes += static_cast<std::int64_t>(edit.text.size()) - (edit.end - edit.begin);
			lines += lineCount(edit.text) - lineCount(std::string_view{file.before}.substr(begin, static_cast<std::size_t>(edit.end - edit.begin)));
			item.bytesAfter = bytes;
			item.linesAfter = lines;
			if (auto const reason{prepareEdit(file, edit, Sceneryfolder, Loadtraction, item)}; !reason.empty())
				return std::format(R"("{}":{}: {})", file.file, line, reason);
		}
	}
	return {};
}

std::string PatchSegment(std::string_view const Tape, std::span<world_logic_cache::statement const> const Statements, std::vector<PreparedFile> const &Edits, std::string_view const Scenario,
                         PatchedSegment &Result) {
	SegmentPatch patch{Tape, Statements, Edits, Scenario, Result};
	return patch.patch();
}

} // namespace world_tape_patch
