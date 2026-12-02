/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <ios>
#include <iosfwd>
#include <string>
#include <vector>

// a recording of what a scenery parser gave its reader: every token as it came out of the outermost cParser, with the includes
// expanded and the parameters of templates put in, together with what the reader may ask of the parser about it (the file, the
// line, the place of the token) and the side effects the includes had on the way (the node groups of the templates, the terrain
// files the binary terrain stood in for). a parser replaying the tape gives the very same reader the very same answers, so the
// scenery it builds is the same bit for bit, with no file opened and no include expanded (docs/world-format-eu07.md, section 7)
namespace parser_tape {

enum class entry_kind : std::uint8_t {
	// a token, and the state of the parser after it
	token = 0,
	// scene::Groups.create(), made by the parser of an included *.inc file as it opened
	group_create = 1,
	// scene::Groups.close(), made by that parser as it closed
	group_close = 2,
	// an included terrain file (_ter.scm) the binary terrain file stood in for: Global.file_binary_terrain_skipped counted up
	terrain_skipped = 3,
	// a piece of the text the reader took straight from the parser (cParser::headerText)
	text = 4,
};

struct entry {
	entry_kind kind{entry_kind::token};
	// the token, or the text
	std::string text;
	// the state of the parser after the token: the index of its file name, the line in that file and in the main file, the place of
	// the token in its file, and whether it came straight from a scenery file that isn't a template
	std::uint32_t file{0};
	std::size_t line{0};
	int line_main{0};
	std::streamoff begin{0};
	std::streamoff end{0};
	bool layer_file{false};

	friend bool operator==(entry const &, entry const &) = default;
};

struct tape {
	// the file names the entries refer to; 0 is the parser's own before any token
	std::vector<std::string> files;
	// the state of the parser before its first token
	entry start;
	std::vector<entry> entries;

	friend bool operator==(tape const &, tape const &) = default;
};

// the tape as bytes: the states written as differences from the entry before, in variable-length integers, so that the long runs
// of tokens from the same file take little more than the tokens themselves
void write(std::ostream &Output, tape const &Tape);
// returns false, leaving the tape as it was, if the bytes aren't a whole tape
bool read(std::istream &Input, tape &Tape);

} // namespace parser_tape
