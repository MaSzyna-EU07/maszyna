/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/stringhash.h"
#include <cstddef>
#include <cstdint>
#include <ios>
#include <ostream>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

// a recording of what a scenery parser gave its reader: every token as it came out of the outermost cParser, with the includes
// expanded and the parameters of templates put in, together with what the reader may ask of the parser about it (the file, the
// line, the place of the token) and the side effects the includes had on the way (the node groups of the templates, the terrain
// files the binary terrain stood in for). a parser replaying the tape gives the very same reader the very same answers, so the
// scenery it builds is the same bit for bit, with no file opened and no include expanded (docs/world-format-eu07.md, section 7).
// the tape is bytes from the start: written as it's recorded and read as it's replayed, an entry at a time, so a scenery of
// millions of tokens takes about ten bytes a token in memory, not a structure per token. the tape of a whole scenery goes out to a
// file as it's recorded (writer::spill): one whose geometry is read from its text holds gigabytes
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
	// the name of a file the tokens after it may come from, given the next index (internal to the tape)
	file = 5,
	// the end of the tape (internal to the tape)
	end = 6,
	// an include opened: the file which has it, the file it opens and the place of the directive (internal to the tape: only a
	// reader made with Includes set gets these, see the constructor of reader)
	include = 7,
	// the file the last include still open opened has ended (internal to the tape, as above)
	include_end = 8,
};

// an include, as the tape has it: the indices of the file which has the directive and of the file it opens, where the directive is
// in the first, and what kind of file the second is
struct include_entry {
	std::uint32_t parent{0};
	std::uint32_t file{0};
	std::int64_t begin{-1};
	std::int64_t end{-1};
	// the place of the directive is known: it stands in a scenery file which isn't a template, found as a token of its own
	bool placed{false};
	// the file is a node template (*.inc)
	bool templated{false};
	// the include gives the file parameters
	bool parameters{false};
	// the file couldn't be opened, or is empty
	bool empty{false};

	friend bool operator==(include_entry const &, include_entry const &) = default;
};

// what the reader may ask the parser about the token it read last: the index of its file name, the line in that file and in the
// main file, the place of the token in its file, and whether it came straight from a scenery file that isn't a template
struct state {
	std::uint32_t file{0};
	std::size_t line{0};
	int line_main{0};
	std::streamoff begin{0};
	std::streamoff end{0};
	bool layer_file{false};

	friend bool operator==(state const &, state const &) = default;
};

// records a tape
class writer {
public:
	// the state of the parser before its first token, and the name of its file
	void begin(std::string_view File, state const &Start);
	// a token and the state after it; the state's file index is taken from the name
	void token(std::string_view Token, std::string_view File, state State);
	void side_effect(entry_kind Kind);
	void text(std::string_view Text);
	// an include opened, the names of the two files given in the entry's place of their indices
	void include(std::string_view Parent, std::string_view File, include_entry Entry);
	// a file the scenery depends on whether or not it gives a token: an include of includes, an empty one, one that failed to open,
	// a terrain file. it goes into the list of files, so that the cache follows its changes
	void file(std::string_view Name) { file_index(Name); }
	// from here on the bytes go out to the stream as they pile up, spill_size of them at a time, rather than staying in memory: for a
	// tape too large to be held whole. after begin(); the stream has to outlive the writer
	void spill(std::ostream &Output);
	// ends the tape and gives its bytes away; after spill() it sends the rest out to the stream and gives back nothing
	std::string finish();

	std::size_t entries() const { return m_entries; }
	// how many bytes the tape has so far: the place of the entry written next
	std::size_t position() const { return m_spilled + m_bytes.size(); }
	// the state after the token written last: what a reader has there
	state const &last_state() const { return m_previous; }
	// the names of the files the tape refers to, in the order of their indices
	std::vector<std::string> const &files() const { return m_files; }
	// notes that the outermost parser opens an include here; kept beside the tape, not on it
	void mark_include() { m_includes.push_back(position()); }
	// the places the outermost parser opened its includes at, in order
	std::vector<std::size_t> const &includes() const { return m_includes; }

	// the bytes a writer given a stream keeps in memory at most, before they go out
	static constexpr std::size_t spill_size{1u << 20};

private:
	std::uint32_t file_index(std::string_view Name);
	// sends the bytes out to the stream given, once there are spill_size of them
	void spill_full();

	std::string m_bytes;
	std::ostream *m_spill{nullptr};
	// the bytes sent out already
	std::size_t m_spilled{0};
	std::vector<std::string> m_files;
	std::unordered_map<std::string, std::uint32_t, string_hash, std::equal_to<>> m_fileindices;
	state m_previous;
	std::size_t m_entries{0};
	std::vector<std::size_t> m_includes;
};

// replays a tape, an entry at a time; the bytes have to outlive the reader
class reader {
public:
	reader() = default;
	// Includes: the include entries come out too, rather than being passed over; Files: the file entries too, each with its name as
	// its text, so that the entries can be copied through a writer one by one into the same bytes
	explicit reader(std::string_view Bytes, bool Includes = false, bool Files = false);

	// the next entry that isn't internal to the tape, decoded, or entry_kind::end at the end of the tape or past a broken entry
	entry_kind next_kind() const { return m_next; }
	// the text of the next entry, a token or a text, or the name of a file entry
	std::string_view next_text() const { return m_nexttext; }
	// the include of the next entry, an include
	include_entry const &next_include() const { return m_nextinclude; }
	// moves past the next entry; past a token its state becomes the current one
	void pop();
	// moves to the entry at the offset, with the state a reader has there and the names of all the files of the tape (check() gives
	// them; they have to outlive the reader, which keeps no copy), and reads only up to the end offset; for replaying the statements
	// of a tape out of their order
	void seek(std::size_t Offset, std::size_t End, state const &State, std::vector<std::string> const &Files);
	// the state after the token popped last, or before the first one
	state const &current() const { return m_current; }
	std::string const &file_name(std::uint32_t Index) const;
	// the names of the files met so far, in the order of their indices; all of them after seek()
	std::vector<std::string> const &files() const { return m_fulltable != nullptr ? *m_fulltable : m_files; }
	bool broken() const { return m_broken; }
	// how far into the bytes the reader got, and their count, for the progress of a load
	std::size_t consumed() const { return m_position; }
	// where the next entry begins on the tape, past the internal ones ahead of it; where the reader stopped at the end
	std::size_t next_offset() const { return m_nextoffset; }
	std::size_t size() const { return m_bytes.size(); }

private:
	// decodes the next entry that isn't internal
	void decode();
	// the file entry just begun: true when decoding is over with it
	bool decode_file_entry();
	// the include entry just begun, read into the next include
	void decode_include();
	// the entry of the kind just begun, as the next one
	void decode_entry(std::uint8_t Kind);

	std::string_view m_bytes;
	std::size_t m_position{0};
	std::size_t m_nextoffset{0};
	// the end of the part being read, the end of the bytes unless seek() set it
	std::size_t m_end{static_cast<std::size_t>(-1)};
	// the table of files given whole by seek(): the file entries met on the way add nothing to it
	std::vector<std::string> const *m_fulltable{nullptr};
	std::vector<std::string> m_files;
	entry_kind m_next{entry_kind::end};
	std::string_view m_nexttext;
	include_entry m_nextinclude;
	bool m_includes{false};
	bool m_fileentries{false};
	state m_nextstate;
	state m_current;
	bool m_broken{false};
};

// reads the whole tape through, without keeping it: true if it is whole (it ends where its end mark is, and every entry decodes),
// with the names of its files and its count of entries
bool check(std::string_view Bytes, std::vector<std::string> &Files, std::size_t &Entries);

} // namespace parser_tape
