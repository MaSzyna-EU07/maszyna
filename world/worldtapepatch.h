/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "world/worldlogiccache.h"

// the tape of the logic cache patched in place of being recorded anew, after an edit of the scenery that changed only numbers
// (docs/world-format-eu07.md, section 10, E2): the entries the edit didn't touch are copied with their places moved by the edit, and
// each edited statement is tokenised again, before and after, and checked against the tape. the patched tape is the one a recording
// of the edited text gives, byte for byte, or the patch is refused with its reason
namespace world_tape_patch {

// a span of a file replaced: the bytes [begin, end) of its text before the edit, and the text in their place
struct SpanEdit {
	std::int64_t begin{0};
	std::int64_t end{0};
	std::string text;
};

// the edits of one file: its name as the tape has it (the folder of the sceneries and the name relative to it, as the parser gives it),
// its whole text before them, and the spans replaced, by their beginnings and not overlapping
struct FileEdits {
	std::string file;
	std::string before;
	std::vector<SpanEdit> edits;
};

// a token of an edited statement as cParser gives it: from the edited text itself, its place relative to the beginning of the text
// and its line counted from 1 there, or from a file an include in it opened, the place and the line in that file
struct StatementToken {
	std::string text;
	// the file of a token an include gave, empty for one of the edited text
	std::string file;
	std::size_t line{0};
	std::int64_t begin{0};
	std::int64_t end{0};
	bool included{false};

	friend bool operator==(StatementToken const &, StatementToken const &) = default;
};

// an edit checked and tokenised, ready for the patch of the tapes
struct PreparedEdit {
	std::int64_t begin{0};
	std::int64_t end{0};
	// the line of the file its span begins at, before the edit
	std::size_t line{0};
	// the bytes and the lines of the file before its span, the edits ahead of it in the file counted in
	std::int64_t bytesBefore{0};
	std::int64_t linesBefore{0};
	// the bytes and the lines of the file after its span, it counted in too
	std::int64_t bytesAfter{0};
	std::int64_t linesAfter{0};
	// the text of the statement before and after, with the separator after the span, if there is one
	std::string before;
	std::string after;
	// their tokens, with the includes opened, and as the text has them, the include directives with their files and parameters
	std::vector<StatementToken> oldTokens;
	std::vector<StatementToken> newTokens;
	std::vector<StatementToken> oldWords;
	std::vector<StatementToken> newWords;
};

struct PreparedFile {
	std::string file;
	std::vector<PreparedEdit> edits;
};

// the tokens of the text as cParser gives the reader them with ToLower off: Includes, with the includes opened, their files given in
// their place, from the folder of the sceneries, as the parser of the scenery opens them; otherwise the directives as words
std::vector<StatementToken> Tokens(std::string const &Text, std::string const &Sceneryfolder, bool Loadtraction, bool Includes);

// tokenises the old and the new text of each edited statement and checks they differ only in numbers: the same count of tokens, the
// same files and places of the tokens of the includes, and no token but a number changed. a number only where it is a value, as the
// statement table and the bindings of the regions go by the names, and a number elsewhere may be one: in a node of a model, a track or
// a shape but its name and the names a track gives (its events, isolated circuit, fouling points, the memory cell of its friction), in
// a transformation (origin, rotate, scale), the camera, the fog (atmo), the light and the time, the statements read from the first
// token of the span on. nor may the old or the new text leave a comment or a quote open at the end of its span, which would change
// how what follows the span reads. returns the empty string when the edits can be patched, the reason why not otherwise. the edits of
// a comment hold no token, and only move what comes after them
std::string PrepareEdits(std::vector<FileEdits> const &Edits, std::string const &Sceneryfolder, bool Loadtraction, std::vector<PreparedFile> &Prepared);

struct PatchedSegment {
	std::string tape;
	// the statements of the segment, with their new offsets and start states
	std::vector<world_logic_cache::statement> statements;
	// the edits whose statements were on the tape: the index of the file among the prepared ones, and of the edit in it
	std::vector<std::pair<std::size_t, std::size_t>> patched;
	// of each of those, the first and the last of the statements its tokens are in, by their indices in the statements of the segment
	std::vector<std::pair<std::size_t, std::size_t>> ranges;
};

// patches the tape of a segment: each entry of an edited file after a span edited moves by what the edit changed (its place by the
// bytes, its line by the lines, and the line of the scenario file too, for a token of the scenario file), and the entries of each edited
// statement get the new tokens, checked against the old ones first: the same tokens, but for their case, from the same places. the
// tape is written anew through parser_tape::writer, and the statements of the segment (in their order on the tape) get their offsets on
// it and their start states. Scenario: the name of the scenario file as the tape has it. returns the empty string on success, the
// reason of the refusal otherwise
std::string PatchSegment(std::string_view Tape, std::span<world_logic_cache::statement const> Statements, std::vector<PreparedFile> const &Edits, std::string_view Scenario, PatchedSegment &Result);

} // namespace world_tape_patch
