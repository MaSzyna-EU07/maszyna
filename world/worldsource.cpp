/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsource.h"

#include <algorithm>
#include <bit>
#include <cctype>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "utilities/Logs.h"
#include "utilities/functionref.h"
#include "utilities/parsertape.h"
#include "utilities/utilities.h"
#include "utilities/workerpool.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcelimits.h"
#include "world/worldsourcepaths.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenario.h"
#include "world/worldsourcescenery.h"
#include "world/worldtiles.h"

namespace world_source {

std::string LfLineEnds(std::string_view const Text) {
	std::string result;
	result.reserve(Text.size());
	for (std::size_t index = 0; index < Text.size(); ++index) {
		if (false == Text.substr(index).starts_with("\r\n"))
			result += Text[index];
	}
	return result;
}

namespace {

// the line each run of a region file starts with, its place in the order of the package after it. a comment, so a region file is a
// scenery file of its own too. a mark no other tool writes: //$r is the editor's switch store's, and the starters' and Rainsted's
constexpr std::string_view run_mark{"//$x "};

// whether a line of the text starts with the mark of the runs: a copied comment which does would be read as the start of a run
bool holds_run_mark(std::string_view const Text) {
	return Text.starts_with(run_mark) || Text.find(std::format("\n{}", run_mark)) != std::string_view::npos;
}
constexpr std::string_view package_file{"package.eu07"};
// the text of the scenario file the package stands for
constexpr std::string_view stands_for_file{"stands_for.scm"};
// 2: the stamps of the files, by their bytes. 3: the rotation ahead of the run
constexpr int package_version{3};
// 4: a package of a run read inside an origin or a scale block of the scenario, with the origin and the scale ahead of it (package::
// origin, package::scale), which a reader of version 3 wouldn't check. a package of a run at the root stays of version 3
constexpr int moved_package_version{4};
// the extension of the files of the binary form (world_source_binary::version)
constexpr std::string_view binary_extension{".eu07"};
constexpr auto none{static_cast<std::size_t>(-1)};

// how much of the start of the text is the prefix, a line end of either as "\r\n" or "\n": a scenario of the same includes as the one
// a package was made of, with other line ends, gets the package too. npos if the text doesn't start with it
std::size_t prefix_length(std::string_view const Text, std::string_view const Prefix) {
	std::size_t text{0};
	std::size_t prefix{0};
	while (prefix < Prefix.size()) {
		if (text < Text.size() && Text[text] == Prefix[prefix]) {
			++text;
			++prefix;
		}
		else if (Prefix[prefix] == '\n' && Text.substr(text).starts_with("\r\n"))
			++text;
		else if (text < Text.size() && Text[text] == '\n' && Prefix.substr(prefix).starts_with("\r\n"))
			++prefix;
		else
			return std::string_view::npos;
	}
	return text;
}

bool is_transformation(std::string_view const Token) {
	return Token == "origin" || Token == "endorigin" || Token == "scale" || Token == "endscale" || Token == "rotate";
}

world_logic_cache::context context_of(world_logic_cache::statement_table const &Table, std::uint32_t const Index) {
	return Index < Table.contexts.size() ? Table.contexts[Index] : world_logic_cache::context{};
}

// moves the reader past the entries ahead of the first token
void skip_leading(parser_tape::reader &Tape) {
	while (Tape.next_kind() != parser_tape::entry_kind::token && Tape.next_kind() != parser_tape::entry_kind::end)
		Tape.pop();
}

// moves the reader to the entries of the statement of the index
void seek_statement(parser_tape::reader &Tape, std::string_view const Bytes, world_logic_cache::statement_table const &Table, std::vector<std::string> const &Files, std::size_t const Index) {
	auto const &statement{Table.statements[Index]};
	auto const end{Index + 1 < Table.statements.size() ? static_cast<std::size_t>(Table.statements[Index + 1].offset) : Bytes.size() - 1};
	Tape.seek(static_cast<std::size_t>(statement.offset), end, statement.start, Files);
}

// whether the token popped last is of an included file: index 0 is the scenario file, and a file with no name a text the program made
bool of_included_file(parser_tape::reader const &Tape) {
	auto const file{Tape.current().file};
	return file != 0 && false == Tape.file_name(file).empty();
}

std::uint64_t mix_context(std::uint64_t Hash, world_logic_cache::context const &Context) {
	using world_logic_cache::mix;
	Hash = mix(mix(Hash, Context.has_offset ? 1 : 0), Context.has_scale ? 1 : 0);
	for (auto const value : {Context.offset_x, Context.offset_y, Context.offset_z})
		Hash = mix(Hash, std::bit_cast<std::uint64_t>(value));
	for (auto const value : {Context.scale_x, Context.scale_y, Context.scale_z, Context.rotation_x, Context.rotation_y, Context.rotation_z})
		Hash = mix(Hash, std::bit_cast<std::uint32_t>(value));
	return Hash;
}

// an include of a run. the place of a directive of the scenario file isn't part of it: an edit of the scenario ahead of it moves it,
// and the text it stands for is compared whole (splitter::stands_for())
std::uint64_t mix_include(std::uint64_t Hash, parser_tape::include_entry const &Entry) {
	using world_logic_cache::mix;
	Hash = mix(mix(Hash, Entry.parent), Entry.file);
	if (Entry.parent != 0)
		Hash = mix(mix(Hash, static_cast<std::uint64_t>(Entry.begin)), static_cast<std::uint64_t>(Entry.end));
	Hash = mix(mix(Hash, Entry.placed ? 1 : 0), Entry.templated ? 1 : 0);
	return mix(mix(Hash, Entry.parameters ? 1 : 0), Entry.empty ? 1 : 0);
}

// a file being copied: its bytes and how far the copying got
struct source_file {
	std::string bytes;
	bool loaded{false};
	bool readable{false};
	std::size_t copied{0};
	// the text between the statements copied so far and the next one which isn't copied itself: the comments ahead of a directive
	// which is written out instead (a transformation, a plain include), which go with the next statement of the file
	std::string pending;
};

// an include open, as the tape is gone through
struct open_include {
	parser_tape::include_entry entry;
	// written as its directive, with what it gives: a template, a file given parameters, a file which gave nothing
	bool kept{false};
	// opened inside a statement, whose text holds the directive
	bool inner{false};
	// the directive of a kept include is written already
	bool written{false};
	// the index of its item in the run, once written
	std::size_t item{none};
	// of a kept include: a statement of it is of the logic, and the tile of the first of its statements of the surroundings
	bool logic{false};
	std::uint64_t tile{0};
	// its bytes are copied statement by statement: neither kept, nor a part of a statement or of a kept include
	bool copied{false};
	// opened by a text the loader made (a file with no name on the tape), or inside such an include: the include a terrain directive
	// puts ahead of the next statement for a text terrain file. the directive, copied, brings it again where the package is read
	bool injected{false};
};

// a statement, or the directive of a kept include, as it goes into its region
struct item {
	std::uint64_t region{0};
	std::uint32_t context{0};
	// an include which gave no statement: it goes with the transformations of the item before it
	bool anycontext{false};
	std::string text;
	// the tile of the surroundings it goes into, 0 for an item of the logic
	std::uint64_t tile{0};
	// the file of the map it was read from (run::layer)
	std::string layer;
};

// a run of includes of the scenario file, the map of a package
struct map_run {
	// where its directives are in the scenario file
	std::int64_t begin{0};
	std::int64_t end{0};
	std::string file;
	// its items in runs as they come (append_item()), rather than held until the package is made: the text of a large map is held
	// once. the last item is held apart, as a kept include open may still change its tile (splitter::note_member())
	std::vector<run> runs;
	world_logic_cache::context current;
	// the transformations the last of the runs opens with (relative_context()), which it closes
	world_logic_cache::context written;
	std::optional<item> last;
	std::size_t items{0};
	// an item holds a comment like the mark of the runs of a package
	bool marked{false};
	// the line end after the text of the item before was added, as the statement copied ended at its last token
	bool added{false};
	std::set<std::string, std::less<>> files;
	// those of them whose statements it copies: read as files only if it gets no package (split_result::readAsFiles)
	std::set<std::string, std::less<>> held;
	// the files the catenary directives of the map read (package::catenaries)
	std::set<std::string, std::less<>> catenaries;
	// a file of the map is read through it, not only templates the directives of the scenario bring anyway
	bool content{false};
	// the transformations of its first statement, and of the first statement read after it
	std::optional<std::uint32_t> first_context;
	std::optional<std::uint32_t> next_context;
	// why it can't be a package, if it can't
	std::string invalid;
	// the key of the run (splitter::take_over()), and the statement it was made to end at; the key goes if the run ends elsewhere
	std::uint64_t key{0};
	std::size_t keyend{none};
	// the package written before, taken over for the run: none of its statements were read
	std::optional<package> earlier;
};

void append_item(map_run &Run, item const &Next, world_logic_cache::statement_table const &Table);

// the key of a run of statements about to be read, made at the statement it begins in, and the statement after it
struct run_key {
	std::size_t first{none};
	std::size_t end{none};
	std::uint64_t key{0};
};

// the statement a run of statements of a map ends at: the first one whose first token isn't of an included file, the count of the
// statements at the end of the tape; and where its first token begins on the tape, the end mark there
struct run_end {
	std::size_t statement{0};
	std::size_t offset{0};
};

// what a statement read off the tape came to
struct statement_read {
	bool started{false};
	// a statement of the scenario file itself, which stays there
	bool scenario{false};
	// a statement of a kept include, which its directive brings
	bool member{false};
	std::string keyword;
	std::uint32_t file{0};
	std::int64_t begin{0};
	std::int64_t end{0};
	std::size_t depth{0};
	// the file of the map it is read from (run::layer), as the includes are open at its first token
	std::string layer;
};

class splitter {
public:
	splitter(std::vector<std::string> const &Files, world_logic_cache::statement_table const &Table, std::vector<statement_surroundings> const &Surroundings, file_reader const &Read,
	         earlier_packages const *Earlier)
	    : m_files{Files}, m_table{Table}, m_surroundings{Surroundings}, m_read{Read}, m_earlier{Earlier}, m_sources(Files.size()) {}

	// with the packages written before: the key of the run of statements of a map which begins in the statement of the index, if one
	// does, and its package written before taken over if it was made of the same run. returns the statement to read next: the one
	// after the run taken over, the index itself otherwise
	std::size_t take_over(parser_tape::reader &Tape, std::string_view Bytes, std::size_t Index);
	// the statement of the index, the reader moved to its entries
	std::string statement(parser_tape::reader &Tape, std::size_t Index);
	// the packages of the runs, once the whole tape is gone through
	void finish(split_result &Result);

private:
	std::string entry(parser_tape::reader &Tape, std::size_t Index, statement_read &Read);
	void first_token(parser_tape::state const &State, std::size_t Index, statement_read &Read);
	void note_member(open_include &Instance, std::size_t Index, std::string_view Keyword);
	void open(parser_tape::include_entry const &Entry, bool Inner);
	// Read: the statement being read, whose own tail waits for it (m_tail) when the file it is read from closes with it
	std::string close(statement_read const &Read);
	void copy(statement_read const &Read, std::size_t Index);
	void start_run(parser_tape::include_entry const &Entry);
	// Next: the statement whose first token ends the run, none if something else does
	void end_run(std::size_t Next);
	std::optional<run_end> find_run_end(parser_tape::reader &Tape, std::string_view Bytes, std::size_t From) const;
	// the bytes of the tape from Begin to End, the include entries the outermost parser wrote there (earlier_packages::includes)
	// through mix_include(), which leaves their places in the scenario file out
	std::uint64_t bytes_hash(std::uint64_t Hash, parser_tape::reader &Tape, std::string_view Bytes, std::size_t Begin, std::size_t End) const;
	std::uint64_t statements_hash(std::uint64_t Hash, std::size_t Index, run_end const &End, std::size_t Begin) const;
	bool stands_for(parser_tape::include_entry const &First, std::string_view Text);
	void fail_run(std::string Reason);
	void add_item(item Item);
	// the text of the file after what was copied of it, the comments after its last statement (the editor's marks among them), as an
	// item of the layer, with the statements of the whole package
	void add_tail(std::uint32_t File, std::string const &Layer);
	void make_package(map_run &Run, std::map<std::string, std::size_t, std::less<>> &Folders, split_result &Result);
	source_file *source(std::uint32_t Index);
	// lets go of the bytes of the files whose includes closed while the statement was read, once it is copied, but of those open
	// still: an include of such a file again copies it from its start anyway (open()), so the files of a large map aren't all held
	void release_closed();
	std::string gap(source_file const &File, std::int64_t Begin) const;
	bool kept_open() const {
		return std::ranges::any_of(m_open, [](open_include const &Include) { return Include.kept; });
	}
	bool inner_open() const {
		return std::ranges::any_of(m_open, [](open_include const &Include) { return Include.inner; });
	}
	bool injected_open() const {
		return std::ranges::any_of(m_open, [](open_include const &Include) { return Include.injected; });
	}
	// the file of the map read now (run::layer): the file the outermost include open opens, unless the scenario keeps its directive
	std::string layer() const {
		if (m_open.empty() || m_open.front().kept || m_open.front().inner || m_open.front().injected)
			return {};
		return name(m_open.front().entry.file);
	}
	std::string const &name(std::uint32_t const Index) const {
		static std::string const nothing;
		return Index < m_files.size() ? m_files[Index] : nothing;
	}
	statement_surroundings const &made(std::size_t const Index) const {
		static statement_surroundings const nothing;
		return Index < m_surroundings.size() ? m_surroundings[Index] : nothing;
	}

	std::vector<std::string> const &m_files;
	world_logic_cache::statement_table const &m_table;
	std::vector<statement_surroundings> const &m_surroundings;
	file_reader const &m_read;
	earlier_packages const *m_earlier;
	std::vector<source_file> m_sources;
	std::vector<open_include> m_open;
	// the files whose includes closed while the statement was read (release_closed())
	std::vector<std::uint32_t> m_closed;
	// the directive of the kept include open, with the comments ahead of it
	std::string m_instance;
	// the file, with its layer, which closed with the last token of the statement being read, at its end with no line end after
	// it: its tail (add_tail()) follows the statement once it is copied, as it would hold the statement itself before
	std::optional<std::pair<std::uint32_t, std::string>> m_tail;
	// the files read as files (split_result::readAsFiles), but those of the runs which hold them
	std::set<std::string, std::less<>> m_asFiles;
	std::vector<map_run> m_runs;
	// the run being read, and the one which waits for the transformations of the first statement after it
	std::size_t m_run{none};
	std::size_t m_awaiting{none};
	// the statement being read, and the key of the run which begins in it, if one does
	std::size_t m_index{none};
	run_key m_key;
	// the entries ahead of the first token of the statement are of the run taken over before it
	bool m_skipleading{false};
};

source_file *splitter::source(std::uint32_t const Index) {
	if (Index >= m_sources.size())
		return nullptr;
	auto &file{m_sources[Index]};
	if (false == file.loaded) {
		file.loaded = true;
		file.readable = m_read(m_files[Index], file.bytes);
		// the byte order mark stays out, as the parser leaves it out of the first token
		if (file.bytes.starts_with("\xEF\xBB\xBF"))
			file.copied = 3;
	}
	return file.readable ? &file : nullptr;
}

void splitter::release_closed() {
	for (auto const file : m_closed) {
		// the scenario file stays: the runs are cut out of it as they end
		if (file == 0 || file >= m_sources.size() || std::ranges::any_of(m_open, [file](open_include const &Include) { return Include.entry.file == file; }))
			continue;
		m_sources[file] = {};
	}
	m_closed.clear();
}

std::string splitter::gap(source_file const &File, std::int64_t const Begin) const {
	if (Begin < 0 || static_cast<std::size_t>(Begin) <= File.copied)
		return {};
	auto const end{std::min(static_cast<std::size_t>(Begin), File.bytes.size())};
	return File.bytes.substr(File.copied, end - File.copied);
}

void splitter::fail_run(std::string Reason) {
	if (m_run != none && m_runs[m_run].invalid.empty())
		m_runs[m_run].invalid = std::move(Reason);
}

void splitter::add_item(item Item) {
	// what the scenario file has itself stays there
	if (m_run == none)
		return;
	auto &run{m_runs[m_run]};
	if (run.last.has_value())
		append_item(run, *run.last, m_table);
	run.last = std::move(Item);
	++run.items;
}

void splitter::add_tail(std::uint32_t const File, std::string const &Layer) {
	auto *file{source(File)};
	if (file == nullptr)
		return;
	auto tail{file->pending};
	if (file->copied < file->bytes.size())
		tail.append(file->bytes, file->copied);
	file->pending.clear();
	file->copied = file->bytes.size();
	// line ends and spaces only: none, as before
	if (tail.find_first_not_of(" \t\r\n") == std::string::npos || m_run == none)
		return;
	// with the statement before it, if that is of the file, so that the run holds the text of the file as it is up to its end, and an
	// edit at the end is found by the lines ahead of it (world_source_patch)
	auto const &last{m_runs[m_run].last};
	auto const after{last.has_value() && last->layer == Layer};
	add_item({after ? last->region : 0, 0, true, std::move(tail), after ? last->tile : 0, Layer});
}

void splitter::start_run(parser_tape::include_entry const &Entry) {
	if (m_run == none) {
		m_runs.emplace_back();
		m_run = m_runs.size() - 1;
		m_runs[m_run].begin = Entry.begin;
		m_runs[m_run].file = name(Entry.file);
		if (m_key.key != 0 && m_key.first == m_index) {
			m_runs[m_run].key = m_key.key;
			m_runs[m_run].keyend = m_key.end;
		}
		if (auto *scenario{source(Entry.parent)}; scenario != nullptr && Entry.placed) {
			// what the scenario has ahead of the run stays there
			scenario->copied = static_cast<std::size_t>(Entry.begin);
			scenario->pending.clear();
		}
	}
	m_runs[m_run].end = Entry.end;
	if (false == Entry.placed)
		fail_run("an include of the run has no place known in the scenario");
}

void splitter::end_run(std::size_t const Next) {
	if (m_run == none)
		return;
	// the run was made a key for up to another statement: it may not stand for what was read
	if (m_runs[m_run].keyend != Next)
		m_runs[m_run].key = 0;
	m_awaiting = m_run;
	m_run = none;
}

void splitter::open(parser_tape::include_entry const &Entry, bool const Inner) {
	open_include include{Entry};
	include.inner = Inner || inner_open();
	include.injected = name(Entry.parent).empty() || injected_open();
	auto const outermost{false == include.inner && false == include.injected && m_open.empty()};
	if (outermost)
		start_run(Entry);
	if (m_run != none)
		m_runs[m_run].files.insert(name(Entry.file));
	if (include.inner || include.injected || kept_open()) {
		// a part of a statement, of the statement before it or of a kept include, whose text brings it
		m_asFiles.insert(name(Entry.file));
		m_open.push_back(include);
		return;
	}
	include.kept = Entry.templated || Entry.parameters || Entry.empty;
	include.copied = false == include.kept;
	if (include.copied && m_run != none)
		m_runs[m_run].held.insert(name(Entry.file));
	else
		m_asFiles.insert(name(Entry.file));
	if (outermost && false == include.kept)
		m_runs[m_run].content = true;
	m_open.push_back(include);
	auto *parent{source(Entry.parent)};
	if (parent == nullptr) {
		fail_run(std::format("the file \"{}\" can't be read", name(Entry.parent)));
		return;
	}
	if (false == Entry.placed || Entry.end > static_cast<std::int64_t>(parent->bytes.size())) {
		fail_run(std::format(R"(the include of "{}" in "{}" has no place known in it)", name(Entry.file), name(Entry.parent)));
		return;
	}
	auto ahead{parent->pending + gap(*parent, Entry.begin)};
	parent->pending.clear();
	if (include.kept) {
		m_instance = ahead + parent->bytes.substr(static_cast<std::size_t>(Entry.begin), static_cast<std::size_t>(Entry.end - Entry.begin));
		// a directive of the scenario itself, with its text ahead, with its line ends as "\n": the scenarios of the same includes with
		// other line ends share the package (package_tag()), whose files are then the same for each
		if (outermost)
			m_instance = LfLineEnds(m_instance);
	}
	else
		parent->pending = std::move(ahead);
	parent->copied = static_cast<std::size_t>(Entry.end);
	if (false == include.kept && Entry.file < m_sources.size()) {
		// a file included again is copied from its start again
		m_sources[Entry.file] = {};
	}
}

std::string splitter::close(statement_read const &Read) {
	if (m_open.empty())
		return "the end of an include which wasn't opened";
	auto const include{m_open.back()};
	auto const closing{layer()};
	m_open.pop_back();
	m_closed.push_back(include.entry.file);
	if (include.kept && false == include.written) {
		// it gave nothing: the directive goes where it stood, with the statements of the whole package
		add_item({0, 0, true, std::exchange(m_instance, {}), 0, layer()});
	}
	else if (include.copied && Read.started && false == Read.member && false == Read.scenario && Read.file == include.entry.file) {
		m_tail.emplace(include.entry.file, closing);
	}
	else if (include.copied) {
		add_tail(include.entry.file, closing);
	}
	return {};
}

void splitter::first_token(parser_tape::state const &State, std::size_t const Index, statement_read &Read) {
	Read.started = true;
	Read.layer = layer();
	auto const &statement{m_table.statements[Index]};
	if (m_open.empty())
		end_run(Index);
	if (m_awaiting != none) {
		m_runs[m_awaiting].next_context = statement.context;
		m_awaiting = none;
	}
	if (m_open.empty()) {
		Read.scenario = true;
		return;
	}
	Read.member = true;
	if (inner_open()) {
		fail_run("a statement begins inside an include opened by another statement");
		return;
	}
	// of a text terrain file the directive before it brings (open_include::injected), unless that is in a kept include, whose
	// directive brings both
	if (injected_open() && false == kept_open())
		return;
	auto &run{m_runs[m_run]};
	if (false == run.first_context.has_value())
		run.first_context = statement.context;
	if (kept_open()) {
		auto &outermost{*std::ranges::find_if(m_open, [](open_include const &Include) { return Include.kept; })};
		if (false == outermost.written) {
			outermost.written = true;
			outermost.item = run.items;
			add_item({statement.region, statement.context, false, std::exchange(m_instance, {}), 0, Read.layer});
		}
		note_member(outermost, Index, Read.keyword);
		return;
	}
	if (State.file != m_open.back().entry.file) {
		fail_run(std::format(R"(a token of "{}" where "{}" is read)", name(State.file), name(m_open.back().entry.file)));
		return;
	}
	Read.member = false;
	Read.file = State.file;
	Read.begin = State.begin;
	Read.end = State.end;
	Read.depth = m_open.size();
}

void splitter::note_member(open_include &Instance, std::size_t const Index, std::string_view const Keyword) {
	if (is_transformation(Keyword))
		return;
	// a statement of the instance which isn't of the surroundings keeps the whole instance with the logic
	if (auto const &noted{made(Index)}; noted.part == surroundings_part::none || noted.tile == 0)
		Instance.logic = true;
	else if (Instance.tile == 0)
		Instance.tile = noted.tile;
	// its item is the last one: nothing of the instance makes another while it is open
	if (m_run != none && Instance.item + 1 == m_runs[m_run].items && m_runs[m_run].last.has_value())
		m_runs[m_run].last->tile = Instance.logic ? 0 : Instance.tile;
}

std::string splitter::entry(parser_tape::reader &Tape, std::size_t const Index, statement_read &Read) {
	switch (Tape.next_kind()) {
	case parser_tape::entry_kind::include: {
		auto const include{Tape.next_include()};
		Tape.pop();
		open(include, Read.started);
		return {};
	}
	case parser_tape::entry_kind::include_end:
		Tape.pop();
		return close(Read);
	case parser_tape::entry_kind::token: {
		std::string const text{Tape.next_text()};
		Tape.pop();
		auto const &state{Tape.current()};
		if (false == Read.started) {
			Read.keyword = text;
			first_token(state, Index, Read);
		}
		else if (false == Read.member && false == Read.scenario && m_open.size() == Read.depth && state.file == Read.file) {
			Read.end = state.end;
		}
		return {};
	}
	case parser_tape::entry_kind::terrain_skipped:
		// the directive of a terrain file left out stays in the scenario, so a run doesn't go past it
		if (m_open.empty())
			end_run(none);
		Tape.pop();
		return {};
	default:
		Tape.pop();
		return {};
	}
}

void splitter::copy(statement_read const &Read, std::size_t const Index) {
	auto *file{source(Read.file)};
	if (file == nullptr) {
		fail_run(std::format("the file \"{}\" can't be read", name(Read.file)));
		return;
	}
	if (Read.begin < 0 || Read.end < Read.begin || Read.end > static_cast<std::int64_t>(file->bytes.size())) {
		fail_run(std::format("a statement of \"{}\" lies outside the file", name(Read.file)));
		return;
	}
	if (is_transformation(Read.keyword)) {
		// written out around the runs, from the table
		file->pending += gap(*file, Read.begin);
		file->copied = static_cast<std::size_t>(Read.end);
		return;
	}
	if (Read.keyword == "catenary" && m_run != none) {
		// the file of its suspensions, which the directive reads with a parser of its own, past the tape
		std::string_view const directive{std::string_view{file->bytes}.substr(static_cast<std::size_t>(Read.begin), static_cast<std::size_t>(Read.end - Read.begin))};
		auto const begin{directive.find_first_not_of(" \t\r\n", std::string_view{"catenary"}.size())};
		if (begin != std::string_view::npos)
			m_runs[m_run].catenaries.emplace(directive.substr(begin, directive.find_first_of(" \t\r\n", begin) - begin));
	}
	auto const &statement{m_table.statements[Index]};
	auto text{file->pending + gap(*file, Read.begin)};
	text.append(file->bytes, static_cast<std::size_t>(Read.begin), static_cast<std::size_t>(Read.end - Read.begin));
	file->pending.clear();
	file->copied = static_cast<std::size_t>(Read.end);
	// a model instance goes into the surroundings on its own, geometry only as a part of a template instance
	auto const &surroundings{made(Index)};
	add_item({statement.region, statement.context, false, std::move(text), surroundings.part == surroundings_part::instance ? surroundings.tile : 0, Read.layer});
}

std::string splitter::statement(parser_tape::reader &Tape, std::size_t const Index) {
	statement_read read;
	m_index = Index;
	if (m_skipleading) {
		m_skipleading = false;
		skip_leading(Tape);
	}
	while (Tape.next_kind() != parser_tape::entry_kind::end) {
		if (auto const failure{entry(Tape, Index, read)}; false == failure.empty())
			return failure;
	}
	if (read.started && false == read.member && false == read.scenario)
		copy(read, Index);
	if (m_tail.has_value()) {
		add_tail(m_tail->first, m_tail->second);
		m_tail.reset();
	}
	release_closed();
	return {};
}

std::optional<run_end> splitter::find_run_end(parser_tape::reader &Tape, std::string_view const Bytes, std::size_t const From) const {
	for (auto index{From}; index < m_table.statements.size(); ++index) {
		using enum parser_tape::entry_kind;
		seek_statement(Tape, Bytes, m_table, m_files, index);
		while (Tape.next_kind() != token && Tape.next_kind() != end) {
			// a terrain file left out ends a run at an include, without a statement of the scenario
			if (Tape.next_kind() == terrain_skipped)
				return std::nullopt;
			Tape.pop();
		}
		if (Tape.next_kind() != token)
			return std::nullopt;
		auto const offset{Tape.next_offset()};
		Tape.pop();
		if (false == of_included_file(Tape))
			return run_end{index, offset};
	}
	return run_end{m_table.statements.size(), Bytes.size() - 1};
}

std::uint64_t splitter::bytes_hash(std::uint64_t Hash, parser_tape::reader &Tape, std::string_view const Bytes, std::size_t const Begin, std::size_t const End) const {
	auto from{Begin};
	auto const &marks{m_earlier->includes};
	for (auto mark{std::ranges::lower_bound(marks, Begin)}; mark != marks.end() && *mark < End; ++mark) {
		// the group a template opens, and the file entry of a name met for the first time, may come between the mark and its include
		Tape.seek(*mark, End, parser_tape::state{}, m_files);
		while (Tape.next_kind() == parser_tape::entry_kind::group_create)
			Tape.pop();
		if (Tape.next_kind() != parser_tape::entry_kind::include || Tape.next_offset() < from)
			continue;
		Hash = mix_include(world_logic_cache::quick_hash(Bytes.substr(from, Tape.next_offset() - from), Hash), Tape.next_include());
		from = Tape.consumed();
	}
	return world_logic_cache::quick_hash(Bytes.substr(from, End - from), Hash);
}

// the statements of the run from the index, and the one after it, which gives the rotation the map leaves to the scenario: their
// places on the tape from Begin on and their start states, their regions, transformations and what they made of the surroundings
std::uint64_t splitter::statements_hash(std::uint64_t Hash, std::size_t const Index, run_end const &End, std::size_t const Begin) const {
	using world_logic_cache::mix;
	auto const &statements{m_table.statements};
	for (auto index{Index}; index < std::min(End.statement + 1, statements.size()); ++index) {
		auto const &item{statements[index]};
		Hash = mix_context(Hash, context_of(m_table, item.context));
		if (index > Index)
			Hash = world_logic_cache::mix_state(mix(Hash, item.offset - Begin), item.start);
		if (index < End.statement)
			Hash = mix(mix(mix(Hash, item.region), static_cast<std::uint64_t>(made(index).part)), made(index).tile);
	}
	return mix(Hash, End.statement - Index);
}

bool splitter::stands_for(parser_tape::include_entry const &First, std::string_view const Text) {
	auto const *scenario{source(0)};
	return scenario != nullptr && First.parent == 0 && First.placed && First.begin >= 0 && static_cast<std::size_t>(First.begin) <= scenario->bytes.size()
	    && prefix_length(std::string_view{scenario->bytes}.substr(static_cast<std::size_t>(First.begin)), Text) != std::string_view::npos;
}

std::size_t splitter::take_over(parser_tape::reader &Tape, std::string_view const Bytes, std::size_t const Index) {
	using world_logic_cache::mix;
	m_key = {};
	// a run begins only with nothing open and no run before it waiting for the statement after it
	if (m_earlier == nullptr || false == m_open.empty() || m_run != none || m_awaiting != none)
		return Index;
	seek_statement(Tape, Bytes, m_table, m_files, Index);
	// the entries ahead of the first token, as they are read: the first token comes after the last of the scenario file, whose places
	// an edit moves
	auto hash{mix(world_logic_cache::files_hash(m_files), m_earlier->engine)};
	std::optional<parser_tape::include_entry> first;
	for (; Tape.next_kind() != parser_tape::entry_kind::token && Tape.next_kind() != parser_tape::entry_kind::end; Tape.pop()) {
		auto const kind{Tape.next_kind()};
		if (kind == parser_tape::entry_kind::terrain_skipped || kind == parser_tape::entry_kind::include_end)
			return Index;
		hash = mix(hash, static_cast<std::uint64_t>(kind));
		if (kind == parser_tape::entry_kind::include) {
			if (false == first.has_value())
				first = Tape.next_include();
			hash = mix_include(hash, Tape.next_include());
		}
		else
			hash = world_logic_cache::fnv1a(Tape.next_text(), hash);
	}
	// an include of a text the loader made (open_include::injected) begins no run
	if (false == first.has_value() || name(first->parent).empty() || Tape.next_kind() != parser_tape::entry_kind::token)
		return Index;
	hash = world_logic_cache::fnv1a(Tape.next_text(), hash);
	auto const begin{Tape.consumed()};
	Tape.pop();
	if (false == of_included_file(Tape))
		return Index;
	hash = world_logic_cache::mix_state(hash, Tape.current());
	// the bytes after the first token, to the first token of the statement after the run
	auto const end{find_run_end(Tape, Bytes, Index + 1)};
	if (false == end.has_value() || end->offset < begin)
		return Index;
	hash = bytes_hash(hash, Tape, Bytes, begin, end->offset);
	m_key = {Index, end->statement, statements_hash(hash, Index, *end, begin) | 1u};
	if (false == static_cast<bool>(m_earlier->read))
		return Index;
	auto candidates{m_earlier->read(name(first->file))};
	auto const earlier{std::ranges::find_if(candidates, [this, &first](package const &Candidate) { return Candidate.key == m_key.key && stands_for(*first, Candidate.stands_for); })};
	if (earlier == candidates.end())
		return Index;
	map_run run;
	run.file = name(first->file);
	earlier->file = run.file;
	earlier->taken = true;
	run.earlier = std::move(*earlier);
	m_runs.push_back(std::move(run));
	// the entries ahead of the first token of the statement after it went with the run
	m_skipleading = true;
	m_key = {};
	return end->statement;
}

// the directives which set the transformations of a run, and those which end them
std::string run_opening(world_logic_cache::context const &Context) {
	// the shortest decimal which reads back as the same number; a float as the double it is, which reads back exactly
	auto text{std::format("rotate {} {} {}\n", static_cast<double>(Context.rotation_x), static_cast<double>(Context.rotation_y), static_cast<double>(Context.rotation_z))};
	if (Context.has_offset)
		text += std::format("origin {} {} {}\n", Context.offset_x, Context.offset_y, Context.offset_z);
	if (Context.has_scale)
		text += std::format("scale {} {} {}\n", static_cast<double>(Context.scale_x), static_cast<double>(Context.scale_y), static_cast<double>(Context.scale_z));
	return text;
}

std::string run_closing(world_logic_cache::context const &Context) {
	std::string text;
	if (Context.has_scale)
		text += "endscale\n";
	if (Context.has_offset)
		text += "endorigin\n";
	return text;
}

// the bits of a number, which tell -0 from 0 as the sums of the loader may
bool same_bits(double const Left, double const Right) {
	return std::bit_cast<std::uint64_t>(Left) == std::bit_cast<std::uint64_t>(Right);
}
bool same_bits(float const Left, float const Right) {
	return std::bit_cast<std::uint32_t>(Left) == std::bit_cast<std::uint32_t>(Right);
}

// whether the transformations have the same origin and the same scale, to the bit. the rotation, which is set whole, isn't compared
bool same_place(world_logic_cache::context const &Left, world_logic_cache::context const &Right) {
	return Left.has_offset == Right.has_offset && Left.has_scale == Right.has_scale && same_bits(Left.offset_x, Right.offset_x) && same_bits(Left.offset_y, Right.offset_y)
	    && same_bits(Left.offset_z, Right.offset_z) && same_bits(Left.scale_x, Right.scale_x) && same_bits(Left.scale_y, Right.scale_y) && same_bits(Left.scale_z, Right.scale_z);
}

// the number a run of a package writes for an origin (Scaled false: the loader adds the origin ahead of it to it) or for a scale
// (Scaled: the loader multiplies it by the scale ahead), so that the loader comes to the value it had from the files, to the bit: the
// difference or the quotient, or a number next to it. none if none of them does
template <typename Number> std::optional<Number> relative_number(Number const Value, Number const Ahead, bool const Scaled) {
	constexpr int nearby{4};
	auto const fits{[Value, Ahead, Scaled](Number const Own) {
		auto const composed{Scaled ? Own * Ahead : Own + Ahead};
		return std::isfinite(Own) && (false == Scaled || Own > Number{0}) && same_bits(composed, Value);
	}};
	auto const start{Scaled ? Value / Ahead : Value - Ahead};
	if (fits(start))
		return start;
	// a sum which is -0 comes only of -0 and -0
	if (start == Number{0} && fits(-start))
		return -start;
	auto up{start};
	auto down{start};
	for (int step = 0; step < nearby; ++step) {
		up = std::nextafter(up, std::numeric_limits<Number>::infinity());
		down = std::nextafter(down, -std::numeric_limits<Number>::infinity());
		if (fits(up))
			return up;
		if (fits(down))
			return down;
	}
	return std::nullopt;
}

// the origin of a run relative to that of the blocks of the scenario ahead of it (relative_context()), into Result. false if no numbers
// give it
bool relative_origin(world_logic_cache::context const &Context, world_logic_cache::context const &Ahead, world_logic_cache::context &Result) {
	if (false == Ahead.has_offset)
		return true;
	if (false == Context.has_offset)
		return false;
	if (same_bits(Context.offset_x, Ahead.offset_x) && same_bits(Context.offset_y, Ahead.offset_y) && same_bits(Context.offset_z, Ahead.offset_z)) {
		// the origin of the scenario itself: no block of the run's own
		Result.has_offset = false;
		return true;
	}
	auto const x{relative_number(Context.offset_x, Ahead.offset_x, false)};
	auto const y{relative_number(Context.offset_y, Ahead.offset_y, false)};
	auto const z{relative_number(Context.offset_z, Ahead.offset_z, false)};
	if (false == (x.has_value() && y.has_value() && z.has_value()))
		return false;
	Result.offset_x = *x;
	Result.offset_y = *y;
	Result.offset_z = *z;
	return true;
}

// the scale of a run relative to that of the blocks of the scenario ahead of it, as relative_origin()
bool relative_scale(world_logic_cache::context const &Context, world_logic_cache::context const &Ahead, world_logic_cache::context &Result) {
	if (false == Ahead.has_scale)
		return true;
	if (false == Context.has_scale)
		return false;
	if (same_bits(Context.scale_x, Ahead.scale_x) && same_bits(Context.scale_y, Ahead.scale_y) && same_bits(Context.scale_z, Ahead.scale_z)) {
		Result.has_scale = false;
		return true;
	}
	auto const x{relative_number(Context.scale_x, Ahead.scale_x, true)};
	auto const y{relative_number(Context.scale_y, Ahead.scale_y, true)};
	auto const z{relative_number(Context.scale_z, Ahead.scale_z, true)};
	if (false == (x.has_value() && y.has_value() && z.has_value()))
		return false;
	Result.scale_x = *x;
	Result.scale_y = *y;
	Result.scale_z = *z;
	return true;
}

// the transformations a run of a package opens with, the package read where the scenario has those ahead of the run (Ahead, those of
// its first statement): the origin and the scale relative to those of the blocks of the scenario open there, as the loader adds an
// origin to the one ahead and multiplies a scale by the one ahead, and the rotation as it is, as a rotation is set whole. at the root
// the transformations as they are. none where a statement of the run is read outside those blocks (a map which closes one of them),
// or where no number written gives its own to the bit
std::optional<world_logic_cache::context> relative_context(world_logic_cache::context const &Context, world_logic_cache::context const &Ahead) {
	auto result{Context};
	if (false == relative_origin(Context, Ahead, result) || false == relative_scale(Context, Ahead, result))
		return std::nullopt;
	return result;
}

// the run made last ended: its transformations end, and it lets go of the room its text grew by
void close_run(map_run &Run) {
	if (Run.runs.empty())
		return;
	Run.runs.back().text += run_closing(Run.written);
	Run.runs.back().text.shrink_to_fit();
}

// the items in runs: of one region of one layer, read with the same transformations, one after another
void append_item(map_run &Run, item const &Next, world_logic_cache::statement_table const &Table) {
	Run.marked = Run.marked || holds_run_mark(Next.text);
	auto const context{Next.anycontext ? Run.current : context_of(Table, Next.context)};
	auto const surroundings{Next.tile != 0};
	auto &runs{Run.runs};
	// a run holds the statements of one file of the map (run::layer)
	if (auto const region{surroundings ? Next.tile : Next.region}; runs.empty() || runs.back().region != region || runs.back().surroundings != surroundings || runs.back().layer != Next.layer || false == (context == Run.current)) {
		close_run(Run);
		// relative to the origin and the scale of the blocks of the scenario the map is read in, if any
		auto const ahead{Run.first_context.has_value() ? context_of(Table, *Run.first_context) : world_logic_cache::context{}};
		auto const written{relative_context(context, ahead)};
		if (false == written.has_value() && Run.invalid.empty())
			Run.invalid = "a statement of the run is read outside the origin or the scale of the scenario ahead of the run, or with one no number written in the package gives";
		Run.written = written.value_or(context);
		runs.emplace_back(region, run_opening(Run.written), surroundings, Next.layer);
		Run.current = context;
		Run.added = false;
	}
	auto &text{runs.back().text};
	// the text after the last statement of a file (splitter::add_tail()) starts with the line end of that statement, which isn't doubled
	if (Run.added && Next.anycontext && (Next.text.starts_with('\n') || Next.text.starts_with("\r\n")))
		text.pop_back();
	text += Next.text;
	Run.added = false == text.ends_with('\n');
	if (Run.added)
		text += '\n';
}

// the last item of the run goes into its runs, and the last of them ends
void finish_runs(map_run &Run, world_logic_cache::statement_table const &Table) {
	if (Run.last.has_value())
		append_item(Run, *Run.last, Table);
	Run.last.reset();
	close_run(Run);
}

// what tells the packages of a map apart (PackageFolder()): a hash of the text the package stands for and of the transformations ahead
// of it, as substitute() compares them (the line ends as "\n"), eight hexadecimal digits. the origin and the scale only where the
// package has them, so a package made at the root keeps the tag it had before them
std::string package_tag(package const &Header) {
	auto text{std::format("{}\n{:08x} {:08x} {:08x}", LfLineEnds(Header.stands_for), std::bit_cast<std::uint32_t>(Header.rotation[0]), std::bit_cast<std::uint32_t>(Header.rotation[1]),
	                      std::bit_cast<std::uint32_t>(Header.rotation[2]))};
	if (Header.origin.has_value()) {
		auto const &[x, y, z]{*Header.origin};
		text += std::format("\norigin {:016x} {:016x} {:016x}", std::bit_cast<std::uint64_t>(x), std::bit_cast<std::uint64_t>(y), std::bit_cast<std::uint64_t>(z));
	}
	if (Header.scale.has_value()) {
		auto const &[x, y, z]{*Header.scale};
		text += std::format("\nscale {:08x} {:08x} {:08x}", std::bit_cast<std::uint32_t>(x), std::bit_cast<std::uint32_t>(y), std::bit_cast<std::uint32_t>(z));
	}
	auto const hash{world_logic_cache::fnv1a(text)};
	return std::format("{:08x}", static_cast<std::uint32_t>(hash ^ (hash >> 32)));
}

// whether two packages of the same name (the file and the tag) made of the runs of one scenario hold the same map. a package taken
// over holds only its header (package::taken); it was made of a run of the same text, read with the same transformations ahead,
// which gives the same statements
bool same_map(package const &Left, package const &Right) {
	return Left.taken || Right.taken || (Left.runs == Right.runs && Left.files == Right.files && Left.catenaries == Right.catenaries);
}

// the package of a run, unless an earlier run of the scenario made the same one (Folders: the names of those made, with their places
// in the result): a file included at two places of the scenario gets a package for each, as their texts or the transformations ahead
// of them differ, and one shared where they don't
// returns: false if it was skipped
bool add_package(package Made, std::map<std::string, std::size_t, std::less<>> &Folders, split_result &Result) {
	auto const [place, added]{Folders.try_emplace(std::format("{}.{}", Made.file, package_tag(Made)), Result.packages.size())};
	if (added) {
		Result.packages.push_back(std::move(Made));
		return true;
	}
	if (same_map(Result.packages[place->second], Made))
		return true;
	Result.skipped.emplace_back(Made.file, "an earlier run of includes of the scenario stands for the same text with the same transformations ahead, but read another map");
	return false;
}

void splitter::make_package(map_run &Run, std::map<std::string, std::size_t, std::less<>> &Folders, split_result &Result) {
	// a run which gets no package leaves the files it holds to be read as files
	auto const skip = [this, &Result, &Run](std::string_view const Reason) {
		Result.skipped.emplace_back(Run.file, Reason);
		m_asFiles.insert(Run.held.begin(), Run.held.end());
	};
	if (Run.earlier.has_value()) {
		// made of the same run, the package passed what follows when it was written
		add_package(std::move(*Run.earlier), Folders, Result);
		return;
	}
	if (false == Run.content)
		return skip("the run of includes brings only templates, whose directives the scenario has itself");
	if (false == Run.invalid.empty())
		return skip(Run.invalid);
	finish_runs(Run, m_table);
	if (false == Run.invalid.empty())
		return skip(Run.invalid);
	if (Run.marked)
		return skip("a comment of the map starts with //$x, the mark of the runs of a package");
	if (false == Run.first_context.has_value())
		return skip("the run of includes gives no statement");
	// the transformations of the scenario ahead of the run: its rotation, and the origin and the scale of its blocks open there
	auto const &first{context_of(m_table, *Run.first_context)};
	if (Run.next_context.has_value() && false == same_place(context_of(m_table, *Run.next_context), first))
		return skip("the run of includes leaves an origin or a scale open");
	auto const *scenario{source(0)};
	if (scenario == nullptr || Run.begin < 0 || Run.end < Run.begin || Run.end > static_cast<std::int64_t>(scenario->bytes.size()))
		return skip("the scenario file can't be read");
	package result;
	result.file = Run.file;
	result.key = Run.key;
	result.rotation = {first.rotation_x, first.rotation_y, first.rotation_z};
	if (first.has_offset)
		result.origin = std::array{first.offset_x, first.offset_y, first.offset_z};
	if (first.has_scale)
		result.scale = std::array{first.scale_x, first.scale_y, first.scale_z};
	result.stands_for = scenario->bytes.substr(static_cast<std::size_t>(Run.begin), static_cast<std::size_t>(Run.end - Run.begin));
	result.runs = std::move(Run.runs);
	if (Run.next_context.has_value()) {
		// the rotation the map leaves to the scenario after it, as a rotation set in a file stays after the file. the origin and the scale
		// after it are those ahead of it
		auto const &next{context_of(m_table, *Run.next_context)};
		world_logic_cache::context turned;
		turned.rotation_x = next.rotation_x;
		turned.rotation_y = next.rotation_y;
		turned.rotation_z = next.rotation_z;
		result.runs.emplace_back(0, run_opening(turned));
	}
	result.files.assign(Run.files.begin(), Run.files.end());
	result.catenaries.assign(Run.catenaries.begin(), Run.catenaries.end());
	if (false == add_package(std::move(result), Folders, Result))
		m_asFiles.insert(Run.held.begin(), Run.held.end());
}

void splitter::finish(split_result &Result) {
	while (false == m_open.empty())
		close({});
	end_run(m_table.statements.size());
	std::map<std::string, std::size_t, std::less<>> folders;
	for (auto &run : m_runs)
		make_package(run, folders, Result);
	m_asFiles.erase(std::string{});
	Result.readAsFiles.assign(m_asFiles.begin(), m_asFiles.end());
}

bool read_file(std::filesystem::path const &Path, std::string &Bytes) {
	// a folder in its place is no file: on Linux a stream opens a folder, and the end it seeks to there is no size of bytes to read
	if (std::error_code error; false == std::filesystem::is_regular_file(Path, error))
		return false;
	std::ifstream file{Path, std::ios_base::binary | std::ios_base::ate};
	if (false == file.is_open())
		return false;
	// with one read of its size: a package after an edit is read whole, tens of megabytes, which a read byte by byte takes long over
	auto const size{static_cast<std::streamoff>(file.tellg())};
	if (size < 0)
		return false;
	Bytes.resize(static_cast<std::size_t>(size));
	file.seekg(0);
	file.read(Bytes.data(), static_cast<std::streamsize>(size));
	return file.gcount() == static_cast<std::streamsize>(size);
}

// the bytes of a file as the parts they are made of, one after another: the runs of a region (region_parts()) are written and compared
// as they are, rather than as one text made of them first, as the runs of the terrain of a large map read from its text are gigabytes
using file_parts = std::vector<std::string_view>;

bool write_file(std::filesystem::path const &Path, file_parts const &Parts) {
	std::ofstream file{Path, std::ios_base::binary | std::ios_base::trunc};
	for (auto const part : Parts)
		file.write(part.data(), static_cast<std::streamsize>(part.size()));
	// the last of the bytes go out as the file closes, a disk gone full then included
	file.close();
	return false == file.fail();
}

// whether the file holds these bytes already, read a piece at a time
bool holds(std::filesystem::path const &Path, file_parts const &Parts) {
	std::size_t size{0};
	for (auto const part : Parts)
		size += part.size();
	std::error_code error;
	if (auto const filesize{std::filesystem::file_size(Path, error)}; error || filesize != size)
		return false;
	std::ifstream file{Path, std::ios_base::binary};
	std::string piece;
	for (auto part : Parts) {
		while (false == part.empty()) {
			piece.resize(std::min<std::size_t>(part.size(), std::size_t{1} << 20));
			if (false == static_cast<bool>(file.read(piece.data(), static_cast<std::streamsize>(piece.size()))) || false == part.starts_with(piece))
				return false;
			part.remove_prefix(piece.size());
		}
	}
	return true;
}

// writes the bytes into a file beside the one of the path, then renames it over that: a write cut short leaves the file as it was
bool replace_file(std::filesystem::path const &Path, file_parts const &Parts) {
	auto temporary{Path};
	temporary += ".tmp";
	std::error_code error;
	if (write_file(temporary, Parts))
		RenameHeld(temporary, Path, error);
	else
		error = std::make_error_code(std::errc::io_error);
	if (error) {
		std::filesystem::remove(temporary, error);
		return false;
	}
	return true;
}

// a file of a package: left as it is when it holds its bytes already, so only the regions an edit changed are written anew. its path
// goes into Files, the files the package has
bool put_file(std::filesystem::path const &Path, file_parts const &Parts, std::set<std::filesystem::path> &Files, write_counts &Counts) {
	auto const path{Path.lexically_normal()};
	Files.insert(path);
	if (holds(path, Parts)) {
		++Counts.kept;
		return true;
	}
	++Counts.written;
	return replace_file(path, Parts);
}

// the text of a region (region_text()) as its parts: the mark of each run of the region (kept in Marks) and its text
// the mark line of a run: its number, and the file of the map it was read from (run::layer) when it has one
std::string mark_line(std::size_t const Index, std::string const &Layer) {
	return Layer.empty() ? std::format("{}{}\n", run_mark, Index) : std::format("{}{} {}\n", run_mark, Index, Layer);
}

file_parts region_parts(package const &Package, std::uint64_t const Region, bool const Surroundings, std::vector<std::string> &Marks) {
	std::vector<std::size_t> indices;
	for (std::size_t index = 0; index < Package.runs.size(); ++index) {
		if (Package.runs[index].region == Region && Package.runs[index].surroundings == Surroundings)
			indices.push_back(index);
	}
	// all the marks first: a view of a short string goes with it when the list moves it
	for (auto const index : indices)
		Marks.push_back(mark_line(index, Package.runs[index].layer));
	file_parts parts;
	for (std::size_t mark = 0; mark < indices.size(); ++mark) {
		parts.emplace_back(Marks[mark]);
		parts.emplace_back(Package.runs[indices[mark]].text);
	}
	return parts;
}

// removes what the folders of the regions of a package hold but the files of the package (Files), the folder of the surroundings
// once empty, and the files of writes of the package file and of stands_for.scm cut short (replace_file()); with Binary, stands_for.scm
// too, which the package file of the binary form holds. returns the empty string on success, the reason of the failure otherwise
std::string remove_others(std::filesystem::path const &Folder, std::set<std::filesystem::path> const &Files, std::size_t &Removed, bool const Binary) {
	std::vector<std::filesystem::path> leftovers;
	for (std::string_view const name : {package_file, stands_for_file}) {
		leftovers.push_back(Folder / name);
		leftovers.back() += ".tmp";
	}
	if (Binary)
		leftovers.push_back(Folder / stands_for_file);
	for (auto const &leftover : leftovers) {
		std::error_code error;
		if (std::filesystem::remove(leftover, error))
			++Removed;
		else if (error)
			return std::format("the file \"{}\" can't be removed: {}", leftover.string(), error.message());
	}
	for (std::string_view const part : {"logic", "surroundings"}) {
		std::error_code error;
		std::vector<std::filesystem::path> others;
		for (std::filesystem::directory_iterator entry{Folder / part, error}, end; false == static_cast<bool>(error) && entry != end; entry.increment(error)) {
			if (false == Files.contains(entry->path().lexically_normal()))
				others.push_back(entry->path());
		}
		if (error && error != std::errc::no_such_file_or_directory)
			return std::format("the folder \"{}\" can't be read: {}", (Folder / part).string(), error.message());
		for (auto const &other : others) {
			std::filesystem::remove_all(other, error);
			if (error)
				return std::format("the file \"{}\" can't be removed: {}", other.string(), error.message());
			++Removed;
		}
		if (part == "surroundings" && std::filesystem::is_empty(Folder / part, error) && false == static_cast<bool>(error))
			std::filesystem::remove(Folder / part, error);
	}
	return {};
}

// the lines of the package file, or its fields in the binary form
struct package_lines {
	int version{0};
	std::uint64_t source{0};
	// the count of the runs, which the files of the regions hold
	std::uint64_t runs{0};
	std::vector<std::string> files;
	std::vector<world_logic_cache::file_stamp> stamps;
	std::vector<std::string> regions;
	std::optional<std::array<float, 3>> rotation;
	std::optional<std::array<double, 3>> origin;
	std::optional<std::array<float, 3>> scale;
	std::uint64_t key{0};
	std::vector<std::string> layers;
	// of the binary form, whose package file holds the text the package stands for
	bool binary{false};
	std::string standsFor;
	// package::model
	std::string model;
	// of version 9
	std::map<std::string, budget_category::Category, std::less<>> categories;
};

// the rotation line, or that of the origin or of the scale ahead of the run: three numbers, each the shortest decimal which reads back
// as the same number
template <typename Number> void read_numbers(std::string_view const Value, std::optional<std::array<Number, 3>> &Result) {
	std::array<Number, 3> numbers{};
	auto const *position{Value.data()};
	auto const *const last{Value.data() + Value.size()};
	for (std::size_t axis = 0; axis < numbers.size(); ++axis) {
		if (axis > 0) {
			if (position == last || *position != ' ')
				return;
			++position;
		}
		auto const [end, error]{std::from_chars(position, last, numbers[axis])};
		if (error != std::errc{})
			return;
		position = end;
	}
	if (position == last)
		Result = numbers;
}

// a stamp line: the size, the time and the hash of the text of a file (of its bytes before 21.12.2026), hexadecimal
void read_stamp(std::string_view const Value, std::vector<world_logic_cache::file_stamp> &Stamps) {
	world_logic_cache::file_stamp stamp;
	auto const *const last{Value.data() + Value.size()};
	auto const [afterSize, sizeError]{std::from_chars(Value.data(), last, stamp.size, 16)};
	if (sizeError != std::errc{} || afterSize == last || *afterSize != ' ')
		return;
	auto const [afterTime, timeError]{std::from_chars(afterSize + 1, last, stamp.time, 16)};
	if (timeError != std::errc{} || afterTime == last || *afterTime != ' ')
		return;
	if (auto const [end, error]{std::from_chars(afterTime + 1, last, stamp.content, 16)}; error != std::errc{} || end != last)
		return;
	Stamps.push_back(stamp);
}

void read_package_line(std::string_view const Line, package_lines &Lines) {
	auto const space{Line.find(' ')};
	if (Line.starts_with("//") || space == std::string_view::npos)
		return;
	auto const key{Line.substr(0, space)};
	auto const value{Line.substr(space + 1)};
	if (key == "version")
		std::from_chars(value.data(), value.data() + value.size(), Lines.version);
	else if (key == "source")
		std::from_chars(value.data(), value.data() + value.size(), Lines.source, 16);
	else if (key == "runs")
		std::from_chars(value.data(), value.data() + value.size(), Lines.runs);
	else if (key == "file")
		Lines.files.emplace_back(value);
	else if (key == "stamp")
		read_stamp(value, Lines.stamps);
	else if (key == "region")
		Lines.regions.emplace_back(value);
	else if (key == "rotation")
		read_numbers(value, Lines.rotation);
	else if (key == "origin")
		read_numbers(value, Lines.origin);
	else if (key == "scale")
		read_numbers(value, Lines.scale);
	else if (key == "key")
		std::from_chars(value.data(), value.data() + value.size(), Lines.key, 16);
	else if (key == "layer")
		Lines.layers.emplace_back(value);
}

// the fields of the package file of the binary form: those of the lines of the text form, in their order, and the text the package
// stands for
std::string packageFields(package const &Package, std::string_view const StandsFor, std::vector<std::string> const &Layers, std::set<std::pair<bool, std::uint64_t>> const &Regions) {
	world_source_binary::FieldWriter fields;
	// the body: the plane, the only one a package is made on
	fields.U8(0);
	fields.U64(Package.source);
	fields.U64(Package.runs.size());
	for (auto const angle : Package.rotation)
		fields.F32(angle);
	fields.U8(Package.origin.has_value() ? 1 : 0);
	for (auto const coordinate : Package.origin.value_or(std::array<double, 3>{}))
		fields.F64(coordinate);
	fields.U8(Package.scale.has_value() ? 1 : 0);
	for (auto const factor : Package.scale.value_or(std::array<float, 3>{}))
		fields.F32(factor);
	// no key of a run, which is kept apart (KeyFile())
	fields.U64(0);
	fields.Text(StandsFor);
	fields.U32(static_cast<std::uint32_t>(Package.files.size()));
	for (auto const &file : Package.files)
		fields.Text(file);
	fields.U32(static_cast<std::uint32_t>(Layers.size()));
	for (auto const &layer : Layers)
		fields.Text(layer);
	fields.U32(static_cast<std::uint32_t>(Regions.size()));
	for (auto const &[surroundings, region] : Regions) {
		fields.U8(surroundings ? 1 : 0);
		fields.U64(region);
	}
	fields.U32(static_cast<std::uint32_t>(Package.stamps.size()));
	for (auto const &stamp : Package.stamps) {
		fields.U64(stamp.size);
		fields.U64(stamp.time);
		fields.U64(stamp.content);
	}
	return std::move(fields.Bytes());
}

std::array<float, 3> readFloats(world_source_binary::FieldReader &fields) {
	std::array<float, 3> numbers{};
	for (auto &number : numbers)
		number = fields.F32();
	return numbers;
}

// the files of the map, its layers, the region files and the stamps of the files, each a list with its count ahead
void readPackageLists(world_source_binary::FieldReader &fields, package_lines &Lines) {
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count)
		Lines.files.emplace_back(fields.Text());
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count)
		Lines.layers.emplace_back(fields.Text());
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
		auto const surroundings{fields.U8() != 0};
		auto const region{fields.U64()};
		Lines.regions.push_back(surroundings ? surroundings_file_name(region, true) : region_file_name(region, true));
	}
	for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
		world_logic_cache::file_stamp stamp;
		stamp.size = fields.U64();
		stamp.time = fields.U64();
		stamp.content = fields.U64();
		Lines.stamps.push_back(stamp);
	}
}

// the package file of the binary form read into the lines. returns the empty string on success, the reason why it can't be read
// otherwise
std::string readPackageFields(std::string_view const Bytes, package_lines &Lines) {
	std::string unpacked;
	std::uint32_t fileVersion{0};
	if (auto const failure{world_source_binary::Unpack(Bytes, world_source_binary::package_type, unpacked, &fileVersion, &Lines.model)}; false == failure.empty())
		return failure;
	world_source_binary::FieldReader fields{unpacked};
	if (fields.U8() != 0)
		return "made on a body this build doesn't read";
	Lines.binary = true;
	Lines.version = static_cast<int>(fileVersion);
	Lines.source = fields.U64();
	Lines.runs = fields.U64();
	Lines.rotation = readFloats(fields);
	auto const hasOrigin{fields.U8() != 0};
	std::array<double, 3> origin{};
	for (auto &coordinate : origin)
		coordinate = fields.F64();
	if (hasOrigin)
		Lines.origin = origin;
	auto const hasScale{fields.U8() != 0};
	if (auto const scale{readFloats(fields)}; hasScale)
		Lines.scale = scale;
	Lines.key = fields.U64();
	Lines.standsFor = fields.Text();
	readPackageLists(fields, Lines);
	// of version 7: the text it stands for as the records of its include directives, after the fields of version 5
	if (fileVersion >= world_source_binary::record_version && false == fields.Done() && false == fields.Failed()) {
		std::vector<world_source_record::Record> includes;
		for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
			if (auto const failure{world_source_record::Read(fields, includes.emplace_back())}; false == failure.empty())
				return failure;
		}
		// of version 9 there is a count of them whether the text is records or not
		if (false == includes.empty())
			Lines.standsFor = world_source_scenario::IncludesText(includes);
	}
	if (fileVersion >= world_source_binary::category_version) {
		for (auto count{fields.U32()}; count > 0 && false == fields.Failed(); --count) {
			std::string model{fields.Text()};
			Lines.categories.insert_or_assign(std::move(model), static_cast<budget_category::Category>(fields.U8()));
		}
	}
	return fields.Done() ? std::string{} : std::string{"its fields are broken"};
}

// the package file of either form read from its bytes into the lines. returns the empty string on success, the reason why it can't be
// read otherwise
std::string parsePackageFile(std::string_view const bytes, package_lines &Lines) {
	if (world_source_binary::IsBinary(bytes))
		return readPackageFields(bytes, Lines);
	std::size_t start{0};
	while (start < bytes.size()) {
		auto end{bytes.find('\n', start)};
		if (end == std::string::npos)
			end = bytes.size();
		std::string_view line{bytes.data() + start, end - start};
		start = end + 1;
		if (line.ends_with('\r'))
			line.remove_suffix(1);
		read_package_line(line, Lines);
	}
	if (Lines.version > moved_package_version)
		return std::format("of the version {}, newer than this form of the package has ({})", Lines.version, moved_package_version);
	if ((Lines.version == package_version || Lines.version == moved_package_version) && Lines.rotation.has_value())
		return {};
	return "not a package file of a version this build reads";
}

// the first name of a file the package file gives which isn't taken: of a region file, in the text form a name as written, one which leads
// out of the folder of the package; of the files of its map, which are only looked at, one which isn't of this machine. empty where
// all are
std::string outsideName(package_lines const &lines) {
	if (auto const region{std::ranges::find_if_not(lines.regions, [](std::string const &name) { return world_source_paths::Inside(name); })}; region != lines.regions.end())
		return *region;
	auto const local{[](std::string const &name) { return name.empty() || world_source_paths::Local(name); }};
	for (auto const *names : {&lines.files, &lines.layers}) {
		if (auto const name{std::ranges::find_if_not(*names, local)}; name != names->end())
			return *name;
	}
	return {};
}

bool read_package_file(std::string const &Folder, package_lines &Lines) {
	std::string bytes;
	if (false == read_file(std::filesystem::path{Folder} / package_file, bytes))
		return false;
	auto const failure{parsePackageFile(bytes, Lines)};
	// a package of a newer version, or a broken one, is a fault: with the files of its map gone it is their only source
	if (false == failure.empty() && world_source_binary::IsBinary(bytes))
		ErrorLog(std::format(R"(Bad world source: the package file of "{}" can't be read: {})", Folder, failure));
	if (false == failure.empty())
		return false;
	if (auto const name{outsideName(Lines)}; false == name.empty()) {
		ErrorLog(std::format(R"(Bad world source: the package "{}" isn't read, it names a file it can't have: "{}")", Folder, name));
		return false;
	}
	return true;
}

// the header of the package of the lines, but for the text it stands for, which is a file of its own in the text form
void headerOf(package_lines const &Lines, package &Header) {
	if (Lines.binary)
		Header.stands_for = Lines.standsFor;
	Header.binary = Lines.binary;
	Header.files = Lines.files;
	Header.stamps = Lines.stamps;
	Header.source = Lines.source;
	Header.rotation = *Lines.rotation;
	Header.origin = Lines.origin;
	Header.scale = Lines.scale;
	Header.key = Lines.key;
	Header.layers = Lines.layers;
	Header.model = Lines.model;
	Header.categories = Lines.categories;
}

// the header of the package in the folder, from its package file (whose lines go to Lines) and the text it stands for
bool read_header_lines(std::string const &Folder, package &Header, package_lines &Lines) {
	if (false == read_package_file(Folder, Lines))
		return false;
	if (false == Lines.binary && false == read_file(std::filesystem::path{Folder} / stands_for_file, Header.stands_for))
		return false;
	headerOf(Lines, Header);
	return true;
}

} // namespace

std::string split(std::string_view const Tape, std::vector<std::string> const &Files, world_logic_cache::statement_table const &Table, file_reader const &Read, split_result &Result, std::vector<statement_surroundings> const &Surroundings,
                  earlier_packages const *Earlier) {
	if (Table.statements.empty())
		return "the scenery has no statements";
	parser_tape::reader tape{Tape, true};
	if (tape.broken() || Tape.empty())
		return "the tape is broken";
	splitter splitting{Files, Table, Surroundings, Read, Earlier};
	std::size_t index{0};
	while (index < Table.statements.size()) {
		if (auto const next{splitting.take_over(tape, Tape, index)}; next != index) {
			index = next;
			continue;
		}
		seek_statement(tape, Tape, Table, Files, index);
		if (auto const failure{splitting.statement(tape, index)}; false == failure.empty())
			return failure;
		if (tape.broken())
			return "the tape is broken";
		++index;
	}
	splitting.finish(Result);
	return {};
}

std::string folder_name(std::string_view const Sceneryfolder, std::string_view const File) {
	if (Sceneryfolder.empty() || false == File.starts_with(Sceneryfolder) || File.find("..") != std::string_view::npos)
		return {};
	auto stem{File.substr(Sceneryfolder.size())};
	if (auto const dot{stem.find_last_of('.')}; dot != std::string_view::npos && stem.find_first_of("/\\", dot) == std::string_view::npos)
		stem = stem.substr(0, dot);
	return std::format("{}source/{}.eu07", Sceneryfolder, stem);
}

namespace {

constexpr std::string_view package_extension{".eu07"};

// whether the name of a folder is that of a package of the stem (PackageFolder()): the stem, a dot, eight hexadecimal digits and
// .eu07, the letters in any case
bool tagged(std::string_view const Name, std::string_view const Stem) {
	constexpr std::size_t digits{8};
	if (Name.size() != Stem.size() + 1 + digits + package_extension.size() || false == Name.ends_with(package_extension) || Name[Stem.size()] != '.')
		return false;
	auto const lower{[](char const Letter) { return static_cast<char>(std::tolower(static_cast<unsigned char>(Letter))); }};
	return std::ranges::equal(Name.substr(0, Stem.size()), Stem, {}, lower, lower)
	    && std::ranges::all_of(Name.substr(Stem.size() + 1, digits), [](char const Digit) { return std::isxdigit(static_cast<unsigned char>(Digit)) != 0; });
}

} // namespace

std::string PackageFolder(std::string const &sceneryFolder, package const &header) {
	auto folder{folder_name(sceneryFolder, header.file)};
	if (false == folder.empty())
		folder.insert(folder.size() - package_extension.size(), "." + package_tag(header));
	return folder;
}

std::vector<std::string> PackageFolders(std::string const &sceneryFolder, std::string const &file) {
	auto const named{folder_name(sceneryFolder, file)};
	auto const slash{named.find_last_of('/')};
	if (named.empty() || slash == std::string::npos)
		return {};
	auto const parent{named.substr(0, slash)};
	auto const stem{std::string_view{named}.substr(slash + 1, named.size() - slash - 1 - package_extension.size())};
	std::vector<std::string> folders;
	std::error_code error;
	std::filesystem::directory_iterator entry{std::filesystem::path{parent}, error};
	while (false == static_cast<bool>(error) && entry != std::filesystem::directory_iterator{}) {
		if (auto const name{entry->path().filename().string()}; tagged(name, stem) && entry->is_directory(error))
			folders.push_back(std::format("{}/{}", parent, name));
		entry.increment(error);
	}
	std::ranges::sort(folders);
	if (std::filesystem::is_directory(std::filesystem::path{named}, error))
		folders.push_back(named);
	return folders;
}

namespace {

// a record of a piece of a file: the statement of a run, not a record of a file of its own (a profile of the rails), which no type of a
// statement reads. the empty string, or the fault
std::string read_statement_record(world_source_binary::FieldReader &Fields, world_source_record::Record &Record) {
	if (auto failure{world_source_record::Read(Fields, Record)}; false == failure.empty())
		return failure;
	if (auto const *type{world_source_record::FindType(Record.type)}; type->keyword.empty() && type->node.empty())
		return std::format("a record of {}, which is no statement", type->name);
	return {};
}

// the key in the file, if it was kept for a package of the sources (package::source); 0 otherwise
std::uint64_t read_key(std::string const &File, std::uint64_t const Source) {
	std::string text;
	if (false == read_file(std::filesystem::path{File}, text) || false == text.starts_with("source "))
		return 0;
	// "source <hex> key <hex>", as WriteKey() writes it
	std::uint64_t source{0};
	std::uint64_t key{0};
	auto const *const end{text.data() + text.size()};
	auto const read{std::from_chars(text.data() + std::min<std::size_t>(text.size(), 7), end, source, 16)};
	if (read.ec != std::errc{} || false == std::string_view{read.ptr, end}.starts_with(" key ") || source != Source)
		return 0;
	std::from_chars(read.ptr + 5, end, key, 16);
	return key;
}

} // namespace

std::string KeyFile(std::string const &sceneryFolder, std::string const &packageFolder) {
	std::string_view relative{packageFolder};
	if (relative.starts_with(sceneryFolder))
		relative.remove_prefix(sceneryFolder.size());
	return std::format("{}logic/{:016x}.key", sceneryFolder, world_logic_cache::fnv1a(relative));
}

bool WriteKey(std::filesystem::path const &File, package const &Package) {
	std::error_code error;
	std::filesystem::create_directories(File.parent_path(), error);
	std::ofstream output{File, std::ios::binary | std::ios::trunc};
	output << std::format("source {:016x} key {:016x}\n", Package.source, Package.key);
	return static_cast<bool>(output);
}

std::vector<package> EarlierPackages(std::string const &sceneryFolder, std::string const &file, world_logic_cache::load_settings const &settings) {
	std::vector<package> found;
	for (auto const &folder : PackageFolders(sceneryFolder, file)) {
		auto header{earlier_package(folder, settings)};
		if (false == header.has_value())
			continue;
		// in the folder of its name only: a package named as before is made anew in a folder of its own
		header->file = file;
		if (PackageFolder(sceneryFolder, *header) != folder)
			continue;
		// the key kept apart for the sources it is made of; one in the package file of a package written before 22.12.2026 otherwise
		if (auto const kept{read_key(KeyFile(sceneryFolder, folder), header->source)}; kept != 0)
			header->key = kept;
		if (header->key != 0)
			found.push_back(std::move(*header));
	}
	return found;
}

std::uint64_t surroundings_tile(double const X, double const Z) {
	auto const tile{world_geometry::plane_tile_at({world_geometry::micrometres(X), 0, world_geometry::micrometres(Z)}, world_geometry::surroundings_tile_level)};
	return tile.valid() ? tile.raw() : 0;
}

std::string region_file_name(std::uint64_t const Region, bool const Binary) {
	auto const extension{Binary ? binary_extension : std::string_view{".scm"}};
	return Region == 0 ? std::format("logic/package{}", extension) : std::format("logic/{:016x}{}", Region, extension);
}

std::string surroundings_file_name(std::uint64_t const Tile, bool const Binary) {
	return std::format("surroundings/{:016x}{}", Tile, Binary ? binary_extension : std::string_view{".scm"});
}

std::string StoredFileName(std::string const &sceneryFolder, std::string const &file) {
	if (sceneryFolder.empty() || false == file.starts_with(sceneryFolder) || file.size() == sceneryFolder.size() || file.find("..") != std::string::npos)
		return {};
	return std::format("{}source/files/{}{}", sceneryFolder, std::string_view{file}.substr(sceneryFolder.size()), binary_extension);
}

namespace {

// the piece of a stored file of version 7 which is a record with the line ends inside its statement as it was written (Make()): its
// fields, then their count and their places, as the record parts of a stored scenario have them. a record on one line is a
// world_source_record::record_piece. of version 8: an instance record of an include directive of a template with typed values, as a
// stored scenario has it (stored_part::instance), whose directive it gives back byte for byte
constexpr std::uint8_t record_lines_piece{3};
constexpr std::uint8_t instance_piece{4};

// the pieces of a stored file, and whether they need version 8: instance records, or the records of a template with its parameters as
// slots
struct stored_pieces {
	std::vector<world_source_record::Piece> pieces;
	bool newer{false};
};

// a template (its parameters (pN) in it) as the body of its definition: its statements of the types of records as records with the
// parameters as slots, where the game reads them with any value as it reads the template, the rest text with its (pN). empty where its
// definition can't be made (a template it includes has none) or the body holds no record
std::vector<world_source_record::Piece> template_records(std::string const &text) {
	if (text.find("(p") == std::string::npos)
		return {};
	world_source_prefab::Definition definition;
	if (false == world_source_prefab::MakeDefinition(text, world_source_prefab::Maker(), definition).empty() || definition.parameters == 0)
		return {};
	auto body{world_source_prefab_records::MakeBody(definition)};
	if (std::ranges::none_of(body.pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value(); }))
		return {};
	return std::move(body.pieces);
}

// the pieces of a text which isn't a template: where the definitions are made (world_source_prefab::Maker()), its include directives of
// templates which their definitions give back byte for byte as instance records, as in a stored scenario; the rest as records
void add_statement_pieces(std::string_view const name, std::string const &text, stored_pieces &stored) {
	std::vector<world_source_prefab::Piece> parts;
	if (world_source_prefab::Maker() != nullptr)
		parts = world_source_prefab::Pieces(text);
	if (std::ranges::none_of(parts, [](world_source_prefab::Piece const &part) { return part.instance.has_value(); })) {
		stored.pieces = world_source_record::RecordPieces(text, name, world_source_record::TextEnd::file);
		return;
	}
	for (std::size_t index = 0; index < parts.size(); ++index) {
		auto &part{parts[index]};
		if (part.instance.has_value()) {
			stored.pieces.push_back({{}, std::move(part.instance), std::nullopt});
			stored.newer = true;
			continue;
		}
		auto const end{index + 1 == parts.size() ? world_source_record::TextEnd::file : world_source_record::TextEnd::part};
		auto const start{index == 0 ? world_source_record::TextStart::file : world_source_record::TextStart::part};
		std::ranges::move(world_source_record::RecordPieces(part.text, name, end, start), std::back_inserter(stored.pieces));
	}
}

// the pieces of a file of statements (the files of the maps, the templates, the catenary and the terrain files) as records, its line
// ends as "\n", where Records makes them: empty where it doesn't, or the file holds no statement of a type of records
stored_pieces stored_records(std::string_view const name, std::string_view const bytes, StoredRecords const records) {
	stored_pieces stored;
	if (records == StoredRecords::none)
		return stored;
	auto const text{LfLineEnds(bytes)};
	if (auto pieces{template_records(text)}; false == pieces.empty()) {
		stored.pieces = std::move(pieces);
		stored.newer = true;
		return stored;
	}
	add_statement_pieces(name, text, stored);
	if (std::ranges::any_of(stored.pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value() || piece.instance.has_value(); }))
		return stored;
	stored = {};
	// in the newest version all the same: its bytes as they are, one text
	if (records == StoredRecords::newest)
		stored.pieces.emplace_back(std::string{bytes}, std::nullopt, std::nullopt);
	return stored;
}

// the pieces of a stored file of version 7 and on: each a text (0), a record (world_source_record::record_piece, or record_lines_piece
// with its line ends), made again of its fields as a load reads them (read_statement_record()), or an instance record (version 8)
std::string read_stored_pieces(world_source_binary::FieldReader &reader, std::vector<world_source_record::Piece> &pieces) {
	pieces.clear();
	for (auto count{reader.U64()}; count > 0 && false == reader.Failed(); --count) {
		auto const kind{reader.U8()};
		if (kind == 0) {
			pieces.emplace_back(std::string{reader.Text()}, std::nullopt, std::nullopt);
			continue;
		}
		if (kind == instance_piece) {
			world_source_prefab::Instance instance;
			if (false == world_source_prefab::Read(reader, instance, true))
				return "an instance record of it can't be read";
			pieces.emplace_back(std::string{}, std::move(instance), std::nullopt);
			continue;
		}
		world_source_record::Record record;
		if (kind != world_source_record::record_piece && kind != record_lines_piece)
			return "its fields are broken";
		if (auto failure{read_statement_record(reader, record)}; false == failure.empty())
			return failure;
		std::vector<std::uint32_t> lineEnds;
		if (kind == record_lines_piece) {
			for (auto places{reader.U32()}; places > 0 && false == reader.Failed(); --places)
				lineEnds.push_back(reader.U32());
		}
		if (false == world_source_record::LineEndsFit(lineEnds))
			return "the line ends of a record aren't in their order";
		pieces.emplace_back(std::string{}, std::nullopt, std::move(record), std::move(lineEnds));
	}
	return reader.Done() ? std::string{} : std::string{"its fields are broken"};
}

// the text of the pieces of a stored file of version 7 and on, its records as their statements; the parser reads the template of an
// instance record from the definition it names, as it does those of the packages
std::string stored_pieces_text(world_source_binary::FieldReader &reader, std::string &content) {
	content.clear();
	std::vector<world_source_record::Piece> pieces;
	if (auto failure{read_stored_pieces(reader, pieces)}; false == failure.empty())
		return failure;
	for (auto const &piece : pieces) {
		if (piece.instance.has_value()) {
			world_source_prefab::Note(piece.instance->file, piece.instance->definition);
			content += world_source_prefab::Directive(*piece.instance);
		}
		else if (piece.record.has_value())
			content += world_source_record::Statement(*piece.record, piece.lineEnds);
		else
			content += piece.text;
	}
	return {};
}

// a piece of a stored file of version 7: a text, a record, or a record with the line ends inside its statement; of version 8 an
// instance record
void write_stored_piece(world_source_binary::FieldWriter &head, world_source_record::Piece const &piece) {
	if (piece.instance.has_value()) {
		head.U8(instance_piece);
		world_source_prefab::Write(head, *piece.instance, true);
		return;
	}
	if (false == piece.record.has_value()) {
		head.U8(0);
		head.Text(piece.text);
		return;
	}
	head.U8(piece.lineEnds.empty() ? world_source_record::record_piece : record_lines_piece);
	world_source_record::Write(head, *piece.record);
	if (piece.lineEnds.empty())
		return;
	head.U32(static_cast<std::uint32_t>(piece.lineEnds.size()));
	for (auto const place : piece.lineEnds)
		head.U32(place);
}

} // namespace

std::string StoreFile(std::string const &path, std::string_view const name, std::string_view const bytes, write_counts &counts, StoredRecords const records,
                      std::optional<std::string_view> const model) {
	auto const kept{model.has_value() ? std::string{*model} : StoredModel(path)};
	// its name, and its bytes as they are, the line ends of the checkout included, as the packages copy them; a file of version 7 its
	// pieces, the statements of the types of records as records
	world_source_binary::FieldWriter head;
	head.Text(name);
	if (auto const stored{stored_records(name, bytes, records)}; false == stored.pieces.empty()) {
		head.U64(stored.pieces.size());
		for (auto const &piece : stored.pieces)
			write_stored_piece(head, piece);
		// version 8 where it holds what version 8 brought, or where the newest version is asked for; 7 otherwise
		auto const newest{stored.newer || records == StoredRecords::newest};
		auto const packed{world_source_binary::PackWithModel(world_source_binary::file_type, {head.Bytes()},
		                                                     newest ? world_source_binary::NewestVersion(world_source_binary::file_type) : world_source_binary::record_version, kept)};
		if (packed.empty())
			return std::format("the file \"{}\" can't be packed", path);
		return StorePacked(path, packed, counts);
	}
	head.U64(bytes.size());
	auto const packed{world_source_binary::PackWithModel(world_source_binary::file_type, {head.Bytes(), bytes}, world_source_binary::first_version, kept)};
	if (packed.empty())
		return std::format("the file \"{}\" can't be packed", path);
	return StorePacked(path, packed, counts);
}

std::string StorePacked(std::string const &path, std::string_view const packed, write_counts &counts) {
	std::error_code error;
	std::filesystem::create_directories(std::filesystem::path{path}.parent_path(), error);
	if (std::set<std::filesystem::path> files; error || false == put_file(std::filesystem::path{path}, {packed}, files, counts))
		return std::format("the file \"{}\" can't be written", path);
	return {};
}

std::string UnpackStoredFile(std::string_view const packed, std::string &name, std::string &bytes, StoredRecords *const records) {
	std::string fields;
	std::uint32_t version{0};
	auto failure{world_source_binary::Unpack(packed, world_source_binary::file_type, fields, &version)};
	world_source_binary::FieldReader reader{fields};
	auto const stored{reader.Text()};
	std::string content;
	if (failure.empty() && version >= world_source_binary::record_version)
		failure = stored_pieces_text(reader, content);
	else if (failure.empty()) {
		content = reader.Text();
		if (false == reader.Done())
			failure = "its fields are broken";
	}
	if (failure.empty()) {
		name.assign(stored);
		bytes.assign(content);
		if (records != nullptr)
			*records = version >= world_source_binary::record_version ? StoredRecords::made : StoredRecords::none;
	}
	return failure;
}

std::string StoredFilePieces(std::string_view const packed, std::uint32_t &version, std::vector<world_source_record::Piece> &pieces) {
	std::string fields;
	if (auto failure{world_source_binary::Unpack(packed, world_source_binary::file_type, fields, &version)}; false == failure.empty())
		return failure;
	world_source_binary::FieldReader reader{fields};
	static_cast<void>(reader.Text());
	if (version >= world_source_binary::record_version)
		return read_stored_pieces(reader, pieces);
	pieces = {{std::string{reader.Text()}, std::nullopt, std::nullopt}};
	return reader.Done() ? std::string{} : std::string{"its fields are broken"};
}

void LogNewerVersion(std::string_view const what, std::string_view const name, std::optional<std::uint32_t> const was, std::uint32_t const type) {
	if (auto const newest{world_source_binary::NewestVersion(type)}; was.has_value() && *was < newest)
		WriteLog(std::format(R"(World source: the {} "{}" saved in version {}, it was {})", what, name, newest, *was));
}

bool ReadBytes(std::string const &path, std::string &bytes) {
	return read_file(std::filesystem::path{path}, bytes);
}

namespace {

// the parts of a stored scenario: a text, the folder of a package whose text goes there, a record of a statement (version 7) with the
// line ends inside its statement as it was written, or an instance record of an include directive of a template with typed values
// (version 8), whose directive it gives back byte for byte
enum class stored_part : std::uint8_t { text, package, record, instance };

// a place where the scenario has the text a package stands for: where, how long, and which of the runs
struct placed_run {
	std::size_t at{0};
	std::size_t length{0};
	std::size_t run{0};
};

// the places of the texts in the scenario, one after another: where two begin at once the longer, and none inside the one before
std::vector<placed_run> place_runs(std::string_view const Text, std::vector<std::string> const &Texts) {
	std::vector<placed_run> found;
	for (std::size_t index = 0; index < Texts.size(); ++index) {
		auto const &text{Texts[index]};
		if (text.empty())
			continue;
		for (auto at{Text.find(text)}; at != std::string_view::npos; at = Text.find(text, at + 1))
			found.emplace_back(at, text.size(), index);
	}
	std::ranges::sort(found, [](placed_run const &Left, placed_run const &Right) { return Left.at != Right.at ? Left.at < Right.at : Left.length > Right.length; });
	std::vector<placed_run> placed;
	std::size_t end{0};
	for (auto const &run : found) {
		if (run.at < end)
			continue;
		placed.push_back(run);
		end = run.at + run.length;
	}
	return placed;
}

// the bytes of a stored file of a file, of the version given
std::string stored_file_text(std::string_view const Fields, std::uint32_t const Version, std::string &Content) {
	world_source_binary::FieldReader reader{Fields};
	static_cast<void>(reader.Text());
	if (Version >= world_source_binary::record_version)
		return stored_pieces_text(reader, Content);
	Content.assign(reader.Text());
	return reader.Done() ? std::string{} : std::string{"its fields are broken"};
}

// the statement of a record part of a stored scenario: its record and the line ends inside its statement; none where it can't be read
std::optional<std::string> storedRecord(std::string_view const Fields) {
	world_source_binary::FieldReader reader{Fields};
	world_source_record::Record record;
	if (auto const failure{read_statement_record(reader, record)}; false == failure.empty()) {
		ErrorLog(std::format("Bad world source: {}", failure));
		return std::nullopt;
	}
	std::vector<std::uint32_t> lineEnds;
	for (auto count{reader.U32()}; count > 0 && false == reader.Failed(); --count)
		lineEnds.push_back(reader.U32());
	if (false == reader.Done())
		return std::nullopt;
	if (false == world_source_record::LineEndsFit(lineEnds)) {
		ErrorLog("Bad world source: the line ends of a record aren't in their order");
		return std::nullopt;
	}
	return world_source_record::Statement(record, lineEnds);
}

// the text a package of a stored scenario stands for, read once however many times the package is named; null where it can't be read
std::string const *packageText(std::map<std::string, std::string, std::less<>> &Packages, std::string const &Folder, std::string_view const Name) {
	if (auto const known{Packages.find(Name)}; known != Packages.end())
		return &known->second;
	package header;
	if (false == world_source_paths::Inside(Name) || false == read_header(std::format("{}{}", Folder, Name), header))
		return nullptr;
	return &Packages.try_emplace(std::string{Name}, LfLineEnds(header.stands_for)).first->second;
}

// the parts of a stored scenario (Path: its stored file on the disk), a package as the text it stands for, read from the folder of the
// sceneries the stored file is in. Part: what's done with each, its kind, the part (the text, or the folder of the package) and the text
// the package stands for
std::string stored_scenario_parts(std::string const &Path, std::string_view const Fields, function_ref<void(stored_part, std::string_view, std::string const &)> const Part) {
	world_source_binary::FieldReader reader{Fields};
	auto const name{reader.Text()};
	auto path{Path};
	std::ranges::replace(path, '\\', '/');
	auto const where{std::format("source/files/{}{}", name, binary_extension)};
	if (reader.Failed() || false == path.ends_with(where))
		return "it isn't where its name puts it";
	auto const folder{Path.substr(0, Path.size() - where.size())};
	auto const count{reader.U64()};
	// the texts the packages stand for, each read once however many times it is named, and the length of the text put together
	std::map<std::string, std::string, std::less<>> packages;
	std::uint64_t size{0};
	for (std::uint64_t index = 0; index < count && false == reader.Failed(); ++index) {
		auto const kind{static_cast<stored_part>(reader.U8())};
		auto const value{reader.Text()};
		if (kind == stored_part::text) {
			Part(kind, value, {});
			continue;
		}
		if (kind == stored_part::record) {
			auto statement{storedRecord(value)};
			if (false == statement.has_value())
				return "a record of it can't be read";
			Part(kind, *statement, {});
			continue;
		}
		if (kind == stored_part::instance) {
			// the parser reads its template from the definition it names, as it does those of the packages
			world_source_binary::FieldReader fields{value};
			world_source_prefab::Instance instance;
			if (false == world_source_prefab::Read(fields, instance, true) || false == fields.Done())
				return "an instance record of it can't be read";
			world_source_prefab::Note(instance.file, instance.definition);
			Part(kind, world_source_prefab::Directive(instance), {});
			continue;
		}
		auto const *text{kind == stored_part::package ? packageText(packages, folder, value) : nullptr};
		if (text == nullptr)
			return std::format(R"(its package "{}" can't be read)", value);
		size += text->size();
		if (size > world_source_limits::most_scenario_text)
			return "its text is longer than the game takes of a scenario";
		Part(kind, value, *text);
	}
	return reader.Done() ? std::string{} : std::string{"its fields are broken"};
}

// the text of a stored scenario (Path: its stored file on the disk), the runs put back from the packages
std::string stored_scenario_text(std::string const &Path, std::string_view const Fields, std::string &Content) {
	return stored_scenario_parts(Path, Fields, [&Content](stored_part const Kind, std::string_view const Value, std::string const &Standsfor) {
		Content.append(Kind == stored_part::package ? std::string_view{Standsfor} : Value);
	});
}

// the file of the folder of the sceneries is there
bool on_disk(std::string const &File, function_ref<std::string(std::string const &)> const OnDisk) {
	std::error_code error;
	return std::filesystem::exists(OnDisk(File), error);
}

} // namespace

namespace {

// the parts of a stored scenario: its texts and the folders of its packages; where the writes make records (world_source_record::Making()),
// the statements of the texts of the types of records as records, the rest of them as texts
struct scenario_parts {
	world_source_binary::FieldWriter fields;
	std::uint64_t count{0};
	// the statements of the types of records made records, and whether any was; the scenario, for the notes of the census; whether an
	// include directive of a template was made an instance record
	bool making{false};
	std::string_view file;
	bool records{false};
	bool instances{false};
	// a save in the newest version (StoredRecords::newest): without a maker, the directives of the templates the records read name
	// (world_source_prefab::Noted()) stay instance records, so that a save of the editor keeps the only record of their definitions
	bool newest{false};

	void Add(stored_part const kind, std::string_view const value) {
		fields.U8(static_cast<std::uint8_t>(kind));
		fields.Text(value);
		++count;
	}
	// where the definitions of the prefabs are made (world_source_prefab::Maker()), or in the newest version, the include directives of
	// templates whose definitions (world_source_prefab::Made()) give them back byte for byte as instance records, the texts between them
	// as AddStatements() has them
	void AddText(std::string_view const text, world_source_record::TextEnd const end, world_source_record::TextStart const start) {
		if (world_source_prefab::Maker() == nullptr && false == newest) {
			AddStatements(text, end, start);
			return;
		}
		auto const pieces{world_source_prefab::Pieces(text)};
		// none: as before, byte for byte
		if (std::ranges::none_of(pieces, [](world_source_prefab::Piece const &piece) { return piece.instance.has_value(); })) {
			AddStatements(text, end, start);
			return;
		}
		for (std::size_t index = 0; index < pieces.size(); ++index) {
			auto const &piece{pieces[index]};
			if (false == piece.instance.has_value()) {
				AddStatements(piece.text, index + 1 == pieces.size() ? end : world_source_record::TextEnd::part, index == 0 ? start : world_source_record::TextStart::part);
				continue;
			}
			world_source_binary::FieldWriter instance;
			world_source_prefab::Write(instance, *piece.instance, true);
			Add(stored_part::instance, instance.Bytes());
			instances = true;
		}
	}
	void AddStatements(std::string_view const text, world_source_record::TextEnd const end, world_source_record::TextStart const start) {
		if (false == making) {
			Add(stored_part::text, text);
			return;
		}
		for (auto const &piece : world_source_record::RecordPieces(text, file, end, start)) {
			if (false == piece.record.has_value()) {
				Add(stored_part::text, piece.text);
				continue;
			}
			world_source_binary::FieldWriter record;
			world_source_record::Write(record, *piece.record);
			record.U32(static_cast<std::uint32_t>(piece.lineEnds.size()));
			for (auto const place : piece.lineEnds)
				record.U32(place);
			Add(stored_part::record, record.Bytes());
			records = true;
		}
	}
};

} // namespace

std::string StoreScenario(std::string const &path, std::string_view const name, std::string_view const bytes, std::vector<stored_run> const &runs, write_counts &counts,
                          StoredRecords const records, std::optional<std::string_view> const model) {
	auto const text{LfLineEnds(bytes)};
	std::vector<std::string> texts;
	for (auto const &run : runs)
		texts.push_back(LfLineEnds(run.standsFor));
	scenario_parts parts;
	parts.making = records != StoredRecords::none;
	parts.newest = records == StoredRecords::newest;
	parts.file = name;
	std::size_t from{0};
	auto const startOf{[&from]() { return from == 0 ? world_source_record::TextStart::file : world_source_record::TextStart::part; }};
	for (auto const &run : place_runs(text, texts)) {
		parts.AddText(std::string_view{text}.substr(from, run.at - from), world_source_record::TextEnd::part, startOf());
		parts.Add(stored_part::package, runs[run.run].folder);
		from = run.at + run.length;
	}
	parts.AddText(std::string_view{text}.substr(from), world_source_record::TextEnd::file, startOf());
	world_source_binary::FieldWriter head;
	head.Text(name);
	head.U64(parts.count);
	// version 8 where it holds instance records or where the newest version is asked for, 7 where it holds records, so that a build
	// which doesn't read them refuses it; byte for byte as before otherwise
	auto version{parts.records ? world_source_binary::record_version : world_source_binary::first_version};
	if (parts.instances || records == StoredRecords::newest)
		version = world_source_binary::NewestVersion(world_source_binary::scenario_type);
	auto const kept{model.has_value() ? std::string{*model} : StoredModel(path)};
	auto const packed{world_source_binary::PackWithModel(world_source_binary::scenario_type, {head.Bytes(), parts.fields.Bytes()}, version, kept)};
	if (packed.empty())
		return std::format("the scenario \"{}\" can't be packed", path);
	return StorePacked(path, packed, counts);
}

std::string StoredModel(std::string const &path) {
	using namespace world_source_binary;
	std::filesystem::path const file{path};
	for (auto const type : {scenario_type, file_type}) {
		// the header alone of the files without one
		if (FileHeaderVersion(file, type) != model_version)
			continue;
		std::string packed;
		std::string fields;
		std::string model;
		if (read_file(file, packed) && Unpack(packed, type, fields, nullptr, &model).empty())
			return model;
	}
	return {};
}

std::string StoredScenarioRuns(std::string const &path, std::vector<stored_run> &runs) {
	runs.clear();
	std::string packed;
	if (false == read_file(std::filesystem::path{path}, packed))
		return std::format(R"(the stored scenario "{}" can't be read)", path);
	std::string fields;
	auto failure{world_source_binary::Unpack(packed, world_source_binary::scenario_type, fields)};
	if (false == failure.empty())
		return std::format(R"(the stored scenario "{}" can't be read: {})", path, failure);
	failure = stored_scenario_parts(path, fields, [&runs](stored_part const Kind, std::string_view const Value, std::string const &Standsfor) {
		if (Kind == stored_part::package && std::ranges::none_of(runs, [Value](stored_run const &Run) { return Run.folder == Value; }))
			runs.emplace_back(std::string{Value}, Standsfor);
	});
	if (false == failure.empty())
		return std::format(R"(the stored scenario "{}" can't be read: {})", path, failure);
	return {};
}

bool StoredOnly(std::string const &sceneryFolder, std::string_view const scenario, disk_path const &onDisk) {
	std::string name{scenario};
	if (auto const at{name.find_last_of("/\\") + 1}; at < name.size() && name[at] == '$')
		name.erase(at, 1);
	auto const file{sceneryFolder + name};
	auto const stored{StoredFileName(sceneryFolder, file)};
	return false == stored.empty() && false == on_disk(file, onDisk) && true == on_disk(stored, onDisk);
}

bool ScenarioText(std::string const &sceneryFolder, std::string_view const scenario, disk_path const &onDisk, std::string &bytes) {
	auto const file{sceneryFolder + std::string{scenario}};
	if (true == on_disk(file, onDisk))
		return read_file(std::filesystem::path{onDisk(file)}, bytes);
	auto const stored{StoredFileName(sceneryFolder, file)};
	return false == stored.empty() && ReadStoredFile(onDisk(stored), bytes);
}

namespace {

// the scenario whose stored file it is, relative to the folder of the stored files; empty for any other file
std::string scenarioStoredIn(std::filesystem::directory_entry const &entry) {
	std::string name;
	try {
		name = entry.path().filename().generic_string();
	}
	catch (std::system_error const &) {
		// a name the code page of the system can't hold
		return {};
	}
	std::error_code error;
	if (false == name.ends_with(".scn.eu07") || name.starts_with('$') || false == entry.is_regular_file(error))
		return {};
	return name.substr(0, name.size() - binary_extension.size());
}

} // namespace

std::vector<std::string> StoredOnlyScenarios(std::string const &sceneryFolder, disk_path const &onDisk) {
	std::vector<std::string> scenarios;
	std::error_code error;
	std::filesystem::directory_iterator entry{onDisk(sceneryFolder + "source/files"), std::filesystem::directory_options::skip_permission_denied, error};
	while (entry != std::filesystem::directory_iterator{}) {
		if (auto scenario{scenarioStoredIn(*entry)}; false == scenario.empty() && true == StoredOnly(sceneryFolder, scenario, onDisk))
			scenarios.push_back(std::move(scenario));
		entry.increment(error);
	}
	std::ranges::sort(scenarios);
	return scenarios;
}

namespace {

// a piece of a run of a region file: its text, or a record or an instance record read past
std::string regionPieceText(world_source_binary::FieldReader &reader, std::vector<std::string> &texts) {
	auto const kind{reader.U8()};
	if (kind == 0) {
		texts.emplace_back(reader.Text());
		return {};
	}
	if (kind == world_source_record::record_piece) {
		world_source_record::Record record;
		return read_statement_record(reader, record);
	}
	if (world_source_prefab::Instance instance; (kind != 1 && kind != world_source_prefab::typed_instance_piece) || false == world_source_prefab::Read(reader, instance, kind == world_source_prefab::typed_instance_piece))
		return "its fields are broken";
	return {};
}

// the pieces of text of the runs of the fields of a region file of the version (all of a run's text before version 6), its records and
// instance records read past
std::string regionTexts(std::string_view const fields, std::uint32_t const version, std::vector<std::string> &texts) {
	world_source_binary::FieldReader reader{fields};
	static_cast<void>(reader.U8());
	static_cast<void>(reader.U64());
	for (auto count{reader.U64()}; count > 0 && false == reader.Failed(); --count) {
		static_cast<void>(reader.U64());
		static_cast<void>(reader.Text());
		if (version < world_source_binary::prefab_version) {
			texts.emplace_back(reader.Text());
			continue;
		}
		for (auto pieces{reader.U64()}; pieces > 0 && false == reader.Failed(); --pieces) {
			if (auto failure{regionPieceText(reader, texts)}; false == failure.empty())
				return failure;
		}
	}
	return reader.Done() ? std::string{} : std::string{"its fields are broken"};
}

// the pieces of text of the fields of a stored file of the version (all of its text before version 7), its records and instance records
// read past
std::string storedTexts(std::string_view const fields, std::uint32_t const version, std::vector<std::string> &texts) {
	world_source_binary::FieldReader reader{fields};
	static_cast<void>(reader.Text());
	if (version < world_source_binary::record_version) {
		texts.emplace_back(reader.Text());
		return reader.Done() ? std::string{} : std::string{"its fields are broken"};
	}
	for (auto count{reader.U64()}; count > 0 && false == reader.Failed(); --count) {
		auto const kind{reader.U8()};
		if (kind == 0) {
			texts.emplace_back(reader.Text());
			continue;
		}
		if (kind == instance_piece) {
			if (world_source_prefab::Instance instance; false == world_source_prefab::Read(reader, instance, true))
				return "an instance record of it can't be read";
			continue;
		}
		world_source_record::Record record;
		if (kind != world_source_record::record_piece && kind != record_lines_piece)
			return "its fields are broken";
		if (auto failure{read_statement_record(reader, record)}; false == failure.empty())
			return failure;
		if (kind == record_lines_piece) {
			for (auto places{reader.U32()}; places > 0 && false == reader.Failed(); --places)
				static_cast<void>(reader.U32());
		}
	}
	return reader.Done() ? std::string{} : std::string{"its fields are broken"};
}

// the text parts of the fields of a stored scenario; its packages, records and instance records passed over
std::string scenarioTexts(std::string_view const fields, std::vector<std::string> &texts) {
	world_source_binary::FieldReader reader{fields};
	static_cast<void>(reader.Text());
	for (auto count{reader.U64()}; count > 0 && false == reader.Failed(); --count) {
		auto const kind{static_cast<stored_part>(reader.U8())};
		auto const value{reader.Text()};
		if (kind == stored_part::text)
			texts.emplace_back(value);
	}
	return reader.Done() ? std::string{} : std::string{"its fields are broken"};
}

} // namespace

std::string HeldTexts(std::string_view const packed, std::vector<std::string> &texts) {
	if (packed.size() < world_source_binary::header_size)
		return "it is too short";
	auto const type{world_cache::four_cc(packed[4], packed[5], packed[6], packed[7])};
	if (type != world_source_binary::region_type && type != world_source_binary::file_type && type != world_source_binary::scenario_type)
		return {};
	std::string fields;
	std::uint32_t version{0};
	if (auto failure{world_source_binary::Unpack(packed, type, fields, &version)}; false == failure.empty())
		return failure;
	if (type == world_source_binary::region_type)
		return regionTexts(fields, version, texts);
	if (type == world_source_binary::file_type)
		return storedTexts(fields, version, texts);
	return scenarioTexts(fields, texts);
}

std::string StoredText(std::string const &path, std::string_view const packed, std::string &bytes) {
	std::string fields;
	std::string content;
	std::uint32_t version{0};
	auto failure{world_source_binary::Unpack(packed, world_source_binary::file_type, fields, &version)};
	if (failure.empty())
		failure = stored_file_text(fields, version, content);
	else if (world_source_binary::Unpack(packed, world_source_binary::scenario_type, fields).empty())
		failure = stored_scenario_text(path, fields, content);
	if (failure.empty())
		bytes = std::move(content);
	return failure;
}

bool ReadStoredFile(std::string const &path, std::string &bytes) {
	std::string packed;
	if (false == read_file(std::filesystem::path{path}, packed))
		return false;
	if (auto const failure{StoredText(path, packed, bytes)}; false == failure.empty()) {
		ErrorLog(std::format(R"(Bad world source: the stored file "{}" can't be read: {})", path, failure));
		return false;
	}
	return true;

}

std::string region_text(package const &Package, std::uint64_t const Region, bool const Surroundings) {
	std::string text;
	for (std::size_t index = 0; index < Package.runs.size(); ++index) {
		if (Package.runs[index].region != Region || Package.runs[index].surroundings != Surroundings)
			continue;
		auto const &part{Package.runs[index]};
		text += mark_line(index, part.layer);
		text += part.text;
	}
	return text;
}

namespace {

// a run of a region file: its text, and the file of the map it was read from (run::layer), after its number on its mark line
struct marked_run {
	std::string_view text;
	std::string_view layer;
	// run::kept
	std::vector<std::string> kept{};
};

// the runs of the text of a region file, by their places in the order of the package, added to runs. returns the empty string on
// success, the reason why the text can't be read otherwise
std::string regionRuns(std::string_view const text, std::map<std::size_t, marked_run> &runs) {
	auto const marked{std::format("\n{}", run_mark)};
	// the start of the next mark line from the place on, at a start of a line
	auto const next_mark{[&marked, text](std::size_t const from) {
		auto const found{text.find(marked, from)};
		return found == std::string_view::npos ? found : found + 1;
	}};
	auto mark{text.starts_with(run_mark) ? 0 : next_mark(0)};
	while (mark != std::string_view::npos) {
		auto const numberstart{mark + run_mark.size()};
		auto const lineend{text.find('\n', numberstart)};
		if (lineend == std::string_view::npos)
			return "a run mark ends its file";
		std::size_t index{0};
		auto const [numberend, error]{std::from_chars(text.data() + numberstart, text.data() + lineend, index)};
		if (error != std::errc{})
			return "a run mark without its number";
		// the file of the map after the number and a space, to the end of the line (a line end of two bytes left out)
		auto layer{text.substr(static_cast<std::size_t>(numberend - text.data()), lineend - static_cast<std::size_t>(numberend - text.data()))};
		if (layer.ends_with('\r'))
			layer.remove_suffix(1);
		layer = layer.starts_with(' ') ? layer.substr(1) : std::string_view{};
		auto const next{next_mark(lineend)};
		if (auto const runend{next == std::string_view::npos ? text.size() : next}; false == runs.try_emplace(index, text.substr(lineend + 1, runend - lineend - 1), layer).second)
			return std::format("the run {} is in the package twice", index);
		mark = next;
	}
	return {};
}

// the region of the region file by its name in the package (logic/package.scm, logic/<region>.scm, surroundings/<tile>.scm, or .eu07
// in place of .scm in the binary form). false if the name is none of these
bool regionOfFile(std::string const &name, std::uint64_t &region) {
	region = 0;
	if (name == region_file_name(0) || name == region_file_name(0, true))
		return true;
	if (auto const stem{std::string_view{name}.substr(name.find('/') + 1, 16)}; std::from_chars(stem.data(), stem.data() + stem.size(), region, 16).ec != std::errc{})
		return false;
	auto const surroundings{name.starts_with("surroundings/")};
	return std::ranges::any_of(std::array{false, true}, [&name, region, surroundings](bool const binary) {
		return name == (surroundings ? surroundings_file_name(region, binary) : region_file_name(region, binary));
	});
}

// the fields of a region file of version 6 or 7 of the binary form, the runs as their pieces: each its place in the order of the
// package, the file of the map it was read from and its pieces, text, an instance record or (version 7) a record
std::string piecedRegionFields(package const &Package, std::vector<std::size_t> const &Indices, std::vector<std::vector<world_source_record::Piece>> const &Pieces,
                               world_source_binary::FieldWriter const &Head, std::uint32_t const Version) {
	std::vector<world_source_binary::FieldWriter> fields(Indices.size());
	std::vector<std::string_view> parts{Head.Bytes()};
	for (std::size_t run = 0; run < Indices.size(); ++run) {
		fields[run].U64(Indices[run]);
		fields[run].Text(Package.runs[Indices[run]].layer);
		fields[run].U64(Pieces[run].size());
		for (auto const &piece : Pieces[run]) {
			if (piece.record.has_value()) {
				fields[run].U8(world_source_record::record_piece);
				world_source_record::Write(fields[run], *piece.record);
			}
			else if (piece.instance.has_value() && Version >= world_source_binary::prefab_record_version) {
				fields[run].U8(world_source_prefab::typed_instance_piece);
				world_source_prefab::Write(fields[run], *piece.instance, true);
			}
			else if (piece.instance.has_value()) {
				fields[run].U8(1);
				world_source_prefab::Write(fields[run], *piece.instance);
			}
			else {
				fields[run].U8(0);
				fields[run].Text(piece.text);
			}
		}
		parts.emplace_back(fields[run].Bytes());
	}
	return world_source_binary::Pack(world_source_binary::region_type, parts, Version);
}

// the pieces of text among the pieces as records where they hold statements of the types of records, the others as they are. with no
// maker of the definitions (world.binary.standalone off), the include directives of the templates the records read name (Noted()) as
// instance records too, as Pieces() makes them with one: an editor's save of a package of records keeps its instances
std::vector<world_source_record::Piece> recordsOfText(std::vector<world_source_record::Piece> pieces, std::string_view const file) {
	std::vector<world_source_record::Piece> result;
	for (auto &piece : pieces) {
		if (piece.instance.has_value() || piece.record.has_value()) {
			result.push_back(std::move(piece));
			continue;
		}
		if (world_source_prefab::Maker() != nullptr) {
			std::ranges::move(world_source_record::RecordPieces(piece.text, file), std::back_inserter(result));
			continue;
		}
		for (auto &part : world_source_prefab::Pieces(piece.text)) {
			if (part.instance.has_value())
				result.emplace_back(std::string{}, std::move(part.instance), std::nullopt);
			else
				std::ranges::move(world_source_record::RecordPieces(part.text, file), std::back_inserter(result));
		}
	}
	return result;
}

// the marks of the statements kept (run::kept) put on the pieces made of the text of the run, each on one piece of its statement
void keepPieces(std::vector<std::string> const &kept, std::vector<world_source_record::Piece> &pieces) {
	std::multiset<std::string, std::less<>> left{kept.begin(), kept.end()};
	for (auto piece{pieces.begin()}; piece != pieces.end(); ++piece) {
		if (left.empty())
			break;
		if (false == piece->instance.has_value() && (false == piece->record.has_value() || piece->record->type != world_source_scenery::model_tag))
			continue;
		auto const statement{left.find(piece->instance.has_value() ? world_source_prefab::Directive(*piece->instance) : world_source_record::Statement(*piece->record))};
		if (statement == left.end())
			continue;
		left.erase(statement);
		if (piece->instance.has_value())
			piece->instance->keep = true;
		else
			world_source_scenery::Keep(*piece->record);
	}
}

// the budget categories of the models the records among the pieces name, where their names tell one, added to those held
void addCategories(std::vector<world_source_record::Piece> const &pieces, std::map<std::string, budget_category::Category, std::less<>> &categories) {
	for (auto const &piece : pieces) {
		auto const model{piece.record.has_value() ? world_source_scenery::ModelName(*piece.record) : std::nullopt};
		if (false == model.has_value())
			continue;
		if (auto const category{budget_category::CategoryOf(*model)}; category != budget_category::Category::none)
			categories.try_emplace(budget_category::ModelKey(*model), category);
	}
}

// the pieces of the runs of a region file, and what they hold
struct RegionPieces {
	std::vector<std::vector<world_source_record::Piece>> runs;
	bool instances{false};
	bool records{false};
};

// the pieces of the runs of the package given by their indices: those given to it as they are, the others made of the text. Keep: also
// the statements of the texts are made records, whatever the settings of the write. Categories: those of the models are added
RegionPieces regionPieces(package const &Package, std::vector<std::size_t> const &Indices, bool const Keep, std::map<std::string, budget_category::Category, std::less<>> &Categories) {
	RegionPieces result;
	result.runs.reserve(Indices.size());
	for (auto const index : Indices) {
		auto const &part{Package.runs[index]};
		// those given are written as they are
		auto &pieces{result.runs.emplace_back(part.pieces.empty() ? world_source_record::Pieces(part.text, part.layer) : part.pieces)};
		if (Keep && part.pieces.empty())
			pieces = recordsOfText(std::move(pieces), part.layer);
		if (part.pieces.empty())
			keepPieces(part.kept, pieces);
		addCategories(pieces, Categories);
		result.instances = result.instances || std::ranges::any_of(pieces, [](world_source_record::Piece const &piece) { return piece.instance.has_value(); });
		result.records = result.records || std::ranges::any_of(pieces, [](world_source_record::Piece const &piece) { return piece.record.has_value(); });
	}
	return result;
}

// the version a region file of the pieces is written in
std::uint32_t piecedVersion(RegionPieces const &Pieces, bool const Newest) {
	auto needed{Pieces.records ? world_source_record::record_version : world_source_binary::prefab_version};
	// the instance records with typed values, of version 8
	if (Pieces.instances)
		needed = world_source_binary::prefab_record_version;
	return Newest ? std::max(needed, world_source_binary::NewestVersion(world_source_binary::region_type)) : needed;
}

// the fields of a region file of the binary form: the region (or the tile of the surroundings) and its runs, each its place in the
// order of the package, the file of the map it was read from and its text. where the load makes the definitions of the templates
// (world_source_prefab::Maker()) or the records (world_source_record::Making()) and a run holds the directive of one or a statement
// of a type of records, of version 6 (instance records only) or 7 with the runs as their pieces; Version is raised to it then. a
// package of version 7 before (Version) keeps its records, whatever the settings of the write, and one asked for in the newest version
// (package::newest) is of version 7 with or without them. Categories: those of the models of its records are added (package::categories)
std::string regionFields(package const &Package, std::uint64_t const Region, bool const Surroundings, std::uint32_t &Version,
                         std::map<std::string, budget_category::Category, std::less<>> &Categories) {
	std::vector<std::size_t> indices;
	for (std::size_t index = 0; index < Package.runs.size(); ++index) {
		if (Package.runs[index].region == Region && Package.runs[index].surroundings == Surroundings)
			indices.push_back(index);
	}
	world_source_binary::FieldWriter head;
	head.U8(Surroundings ? 1 : 0);
	head.U64(Region);
	head.U64(indices.size());
	// a package of records before keeps them whatever the settings of the save (an editor's save with world.binary.standalone off)
	if (auto const keepRecords{(Package.newest || Version >= world_source_record::record_version) && false == world_source_record::Making()}; world_source_prefab::Maker() != nullptr || world_source_record::Making() || keepRecords) {
		if (auto const pieces{regionPieces(Package, indices, keepRecords, Categories)}; pieces.instances || pieces.records || Package.newest) {
			auto const version{piecedVersion(pieces, Package.newest)};
			Version = std::max(Version, version);
			return piecedRegionFields(Package, indices, pieces.runs, head, version);
		}
	}
	// the fields of each run ahead of its text, all made first: the parts view them
	std::vector<world_source_binary::FieldWriter> heads(indices.size());
	for (std::size_t run = 0; run < indices.size(); ++run) {
		auto const &part{Package.runs[indices[run]]};
		heads[run].U64(indices[run]);
		heads[run].Text(part.layer);
		heads[run].U64(part.text.size());
	}
	std::vector<std::string_view> parts{head.Bytes()};
	for (std::size_t run = 0; run < indices.size(); ++run) {
		parts.emplace_back(heads[run].Bytes());
		parts.emplace_back(Package.runs[indices[run]].text);
	}
	return world_source_binary::Pack(world_source_binary::region_type, parts);
}

// the runs of a region file of the binary form, by their places in the order of the package, added to runs; Content: its bytes, which
// become its fields, that the runs view. Where: the region it says it is of. returns the empty string on success, the reason why the
// file can't be read otherwise
std::string prefabRegionRuns(std::string &content, std::map<std::size_t, marked_run> &runs, std::pair<bool, std::uint64_t> &where);

std::string binaryRegionRuns(std::string &content, std::map<std::size_t, marked_run> &runs, std::pair<bool, std::uint64_t> &where) {
	std::string unpacked;
	std::uint32_t fileVersion{0};
	if (auto const failure{world_source_binary::Unpack(content, world_source_binary::region_type, unpacked, &fileVersion)}; false == failure.empty())
		return failure;
	content = std::move(unpacked);
	if (fileVersion >= world_source_binary::prefab_version)
		return prefabRegionRuns(content, runs, where);
	world_source_binary::FieldReader fields{content};
	where.first = fields.U8() != 0;
	where.second = fields.U64();
	for (auto count{fields.U64()}; count > 0 && false == fields.Failed(); --count) {
		auto const index{fields.U64()};
		auto const layer{fields.Text()};
		auto const text{fields.Text()};
		if (fields.Failed())
			break;
		if (false == runs.try_emplace(static_cast<std::size_t>(index), text, layer).second)
			return std::format("the run {} is in the package twice", index);
	}
	return fields.Done() ? std::string{} : std::string{"its fields are broken"};
}

// a piece of a run of a region file of the binary form: a text (0), an instance record (1, or world_source_prefab::
// typed_instance_piece with typed values) or a record (world_source_record::record_piece). the one place which knows the kinds, for the
// load and for the editors alike; the reason why it can't be read otherwise
std::string readRegionPiece(world_source_binary::FieldReader &fields, world_source_record::Piece &piece) {
	auto const kind{fields.U8()};
	if (kind == 0) {
		piece.text = fields.Text();
		return {};
	}
	if (kind == world_source_record::record_piece)
		return read_statement_record(fields, piece.record.emplace());
	if (auto const typed{kind == world_source_prefab::typed_instance_piece}; (kind != 1 && false == typed) || false == world_source_prefab::Read(fields, piece.instance.emplace(), typed))
		return "its fields are broken";
	return {};
}

// the runs of a region file of version 6 or 7 of the binary form, its fields in Content: each run its text with the directives of its
// instance records given back, byte for byte, the definitions of the records noted for the parser (world_source_prefab::Note()), and
// the statements of its records (version 7) made again of their fields (world_source_record::Statement()).
// Content becomes the texts and the files of the runs, which the runs view
std::string prefabRegionRuns(std::string &content, std::map<std::size_t, marked_run> &runs, std::pair<bool, std::uint64_t> &where) {
	struct read_run {
		std::size_t index{0};
		std::string layer;
		std::string text;
		std::vector<std::string> kept;
	};
	std::vector<read_run> read;
	// the text of a piece put to its run
	auto const take{[](read_run &run, world_source_record::Piece const &piece) {
		if (piece.record.has_value()) {
			// a record of version 7: its statement made again of its fields
			auto const statement{world_source_record::Statement(*piece.record)};
			run.text += statement;
			if (world_source_scenery::Kept(*piece.record))
				run.kept.push_back(statement);
		}
		else if (piece.instance.has_value()) {
			world_source_prefab::Note(piece.instance->file, piece.instance->definition);
			auto const directive{world_source_prefab::Directive(*piece.instance)};
			run.text += directive;
			if (piece.instance->keep)
				run.kept.push_back(directive);
		}
		else
			run.text += piece.text;
	}};
	{
		world_source_binary::FieldReader fields{content};
		where.first = fields.U8() != 0;
		where.second = fields.U64();
		for (auto count{fields.U64()}; count > 0 && false == fields.Failed(); --count) {
			read_run run;
			run.index = static_cast<std::size_t>(fields.U64());
			run.layer = fields.Text();
			for (auto pieces{fields.U64()}; pieces > 0 && false == fields.Failed(); --pieces) {
				world_source_record::Piece piece;
				if (auto failure{readRegionPiece(fields, piece)}; false == failure.empty())
					return failure;
				take(run, piece);
			}
			read.push_back(std::move(run));
		}
		if (false == fields.Done())
			return "its fields are broken";
	}
	std::size_t total{0};
	for (auto const &run : read)
		total += run.layer.size() + run.text.size();
	content.clear();
	content.reserve(total);
	for (auto const &run : read) {
		content += run.layer;
		content += run.text;
	}
	std::size_t position{0};
	for (auto &run : read) {
		std::string_view const layer{content.data() + position, run.layer.size()};
		std::string_view const text{content.data() + position + run.layer.size(), run.text.size()};
		position += run.layer.size() + run.text.size();
		if (false == runs.try_emplace(run.index, text, layer, std::move(run.kept)).second)
			return std::format("the run {} is in the package twice", run.index);
	}
	return {};
}

// the runs of a region file of either form, as regionRuns() and binaryRegionRuns() read them
std::string fileRuns(std::string &content, bool const binary, std::map<std::size_t, marked_run> &runs, std::pair<bool, std::uint64_t> &where) {
	return binary ? binaryRegionRuns(content, runs, where) : regionRuns(content, runs);
}

// the texts of the runs one after another, in their order; the empty string on success, the reason why they can't be joined otherwise
std::string joinRuns(std::map<std::size_t, marked_run> const &runs, std::string &text) {
	text.clear();
	std::size_t expected{0};
	for (auto const &[index, marked] : runs) {
		if (index != expected)
			return std::format("the run {} is missing", expected);
		text.append(marked.text);
		++expected;
	}
	return {};
}

// the texts of the files of the package folder, read on threads of their own: hundreds of them after an edit, whose opening takes
// longer than reading their bytes. returns the empty string on success, the reason of the failure otherwise
std::string readFiles(std::filesystem::path const &folder, std::vector<std::string> const &names, std::vector<std::string> &texts) {
	texts.assign(names.size(), {});
	// not a std::vector<bool>, whose elements the threads couldn't write at once
	std::vector<char> read(names.size(), 0);
	auto const threads{std::max<std::size_t>(1, std::min(worker_pool::capacity(), names.size()))};
	auto const readSlice{[&folder, &names, &texts, &read, threads](std::size_t const first) {
		for (auto file{first}; file < names.size(); file += threads)
			read[file] = read_file(folder / names[file], texts[file]) ? 1 : 0;
	}};
	{
		std::vector<std::jthread> workers;
		workers.reserve(threads - 1);
		for (std::size_t index = 1; index < threads; ++index)
			workers.emplace_back(readSlice, index);
		readSlice(0);
	}
	if (auto const failed{std::ranges::find(read, 0)}; failed != read.end())
		return std::format("the region file \"{}\" can't be read", names[static_cast<std::size_t>(failed - read.begin())]);
	return {};
}

} // namespace

std::string join_regions(std::vector<std::string> const &Regiontexts, std::string &Text) {
	std::map<std::size_t, marked_run> runs;
	for (auto const &region : Regiontexts) {
		if (auto const failure{regionRuns(region, runs)}; false == failure.empty())
			return failure;
	}
	return joinRuns(runs, Text);
}

namespace {

// the files of the map the runs were read from, in their order
std::vector<std::string> runLayers(package const &Package) {
	std::vector<std::string> layers;
	for (auto const &part : Package.runs) {
		if (false == part.layer.empty() && std::ranges::find(layers, part.layer) == layers.end())
			layers.push_back(part.layer);
	}
	return layers;
}

// the head of the package file: its version, body, source hash, number of runs and the transformations ahead of the run, the origin and
// the scale of the blocks of the scenario only where it has them (version 4), as its runs are written relative to them
std::string package_head(package const &Package) {
	auto const moved{Package.origin.has_value() || Package.scale.has_value()};
	auto text{std::format("// the source of a map of MaSzyna in the world format (docs/world-format-eu07.md): its regions in logic/ and the tiles of its\n"
	                      "// surroundings in surroundings/, in the syntax of .scn,\n"
	                      "// read in place of the includes of {}\n"
	                      "version {}\nbody plane\nsource {:016x}\nruns {}\nrotation {} {} {}\n",
	                      stands_for_file, moved ? moved_package_version : package_version, Package.source, Package.runs.size(), Package.rotation[0], Package.rotation[1],
	                      Package.rotation[2])};
	if (Package.origin.has_value())
		text += std::format("origin {} {} {}\n", (*Package.origin)[0], (*Package.origin)[1], (*Package.origin)[2]);
	if (Package.scale.has_value())
		text += std::format("scale {} {} {}\n", (*Package.scale)[0], (*Package.scale)[1], (*Package.scale)[2]);
	return text;
}

} // namespace

namespace {

// the names of the files of the regions of the package, as its package file lists them
std::vector<std::string> regionNames(package const &Package, bool const Binary) {
	std::set<std::pair<bool, std::uint64_t>> regions;
	for (auto const &part : Package.runs)
		regions.emplace(part.surroundings, part.region);
	std::vector<std::string> names;
	for (auto const &[surroundings, region] : regions)
		names.push_back(surroundings ? surroundings_file_name(region, Binary) : region_file_name(region, Binary));
	return names;
}

} // namespace

namespace {

// whether the region file isn't there in the newest version: of a version before, or in the text form under another name. its header
// alone is read
bool olderRegion(std::filesystem::path const &file) {
	auto const version{world_source_binary::FileHeaderVersion(file, world_source_binary::region_type)};
	return false == version.has_value() || *version < world_source_binary::NewestVersion(world_source_binary::region_type);
}

// the version of the package file, before its regions are packed. earlierVersion: of the package file there before, kept by a write of
// some of the regions only (0: none kept)
std::uint32_t versionBefore(package const &written, int const earlierVersion) {
	auto version{world_source_binary::first_version};
	if (false == written.binary)
		return version;
	// a package of version 6 or 7 before: the files of its regions not written anew may hold instance records and records, and the
	// package file keeps its version
	if (earlierVersion >= static_cast<int>(world_source_binary::prefab_version))
		version = static_cast<std::uint32_t>(earlierVersion);
	if (written.newest)
		version = std::max(version, world_source_binary::NewestVersion(world_source_binary::package_type));
	return version;
}

// the folders of the regions made in the folder of the package
void makeFolders(std::filesystem::path const &folder, package const &written, std::error_code &error) {
	std::filesystem::create_directories(folder / "logic", error);
	if (false == static_cast<bool>(error) && std::ranges::any_of(written.runs, [](run const &Run) { return Run.surroundings; }))
		std::filesystem::create_directories(folder / "surroundings", error);
}

// the text of the package file up to the stamps of the files
std::string packageText(package const &written, std::vector<std::string> const &layers) {
	auto text{package_head(written)};
	for (auto const &file : written.files)
		text += std::format("file {}\n", file);
	// the files of the map the runs were read from, in their order (a reader before them passes the lines over)
	for (auto const &layer : layers)
		text += std::format("layer {}\n", layer);
	for (auto const &name : regionNames(written, written.binary))
		text += std::format("region {}\n", name);
	return text;
}

// what the package file says of its regions: the version the package needs at least, and the budget categories of its models
struct package_findings {
	std::uint32_t version{0};
	std::map<std::string, budget_category::Category, std::less<>> categories;
};

// writes the file of the region into its path. returns the empty string on success, the reason of the failure otherwise
std::string writeRegion(std::filesystem::path const &path, package const &written, std::pair<bool, std::uint64_t> const &place, package_findings &findings,
                        std::set<std::filesystem::path> &files, write_counts &counts) {
	auto const &[surroundings, region]{place};
	std::vector<std::string> marks;
	std::string packed;
	file_parts parts;
	if (written.binary) {
		packed = regionFields(written, region, surroundings, findings.version, findings.categories);
		if (packed.empty())
			return std::format("the file \"{}\" can't be packed", path.string());
		parts.emplace_back(packed);
	}
	else
		parts = region_parts(written, region, surroundings, marks);
	if (false == put_file(path, parts, files, counts))
		return std::format("the file \"{}\" can't be written", path.string());
	return {};
}

// writes the files of the regions, or of those of onlyRegions where given: the others are kept. returns the empty string on success,
// the reason of the failure otherwise
std::string writeRegions(std::filesystem::path const &folder, package const &written, std::set<std::pair<bool, std::uint64_t>> const &regions,
                         std::set<std::pair<bool, std::uint64_t>> const *onlyRegions, package_findings &findings, std::set<std::filesystem::path> &files,
                         write_counts &counts) {
	auto const newest{written.binary && written.newest};
	for (auto const &place : regions) {
		auto const path{folder / (place.first ? surroundings_file_name(place.second, written.binary) : region_file_name(place.second, written.binary))};
		if (auto const asked{onlyRegions == nullptr || onlyRegions->contains(place)}; false == asked && false == (newest && olderRegion(path))) {
			files.insert(path.lexically_normal());
			++counts.kept;
			continue;
		}
		if (auto const failure{writeRegion(path, written, place, findings, files, counts)}; false == failure.empty())
			return failure;
	}
	return {};
}

// the package file in the binary form, empty when it can't be packed
std::string packedPackage(package const &written, std::string const &standsFor, std::vector<std::string> const &layers,
                          std::set<std::pair<bool, std::uint64_t>> const &regions, package_findings const &findings) {
	auto version{findings.version};
	// the text it stands for as the records of its include directives where they give it back byte for byte (version 7), after the
	// fields of version 5, which hold it empty then
	std::vector<world_source_record::Record> includes;
	auto const asRecords{world_source_record::Making() && world_source_scenario::IncludeRecords(standsFor, includes)};
	auto fields{packageFields(written, asRecords ? std::string_view{} : std::string_view{standsFor}, layers, regions)};
	if (asRecords) {
		version = std::max(version, world_source_binary::record_version);
		world_source_binary::FieldWriter records;
		records.U32(static_cast<std::uint32_t>(includes.size()));
		for (auto const &include : includes)
			world_source_record::Write(records, include);
		fields += records.Bytes();
	}
	if (false == findings.categories.empty() || version >= world_source_binary::category_version) {
		// of version 9: the count of the records there whether the text is records or not, then the budget categories of the models
		version = std::max(version, world_source_binary::category_version);
		world_source_binary::FieldWriter added;
		if (false == asRecords)
			added.U32(0);
		added.U32(static_cast<std::uint32_t>(findings.categories.size()));
		for (auto const &[model, category] : findings.categories) {
			added.Text(model);
			added.U8(static_cast<std::uint8_t>(category));
		}
		fields += added.Bytes();
	}
	return world_source_binary::PackWithModel(world_source_binary::package_type, {fields}, version, written.model);
}

} // namespace

std::string write(std::string const &Folder, package const &Package, write_counts *Counts, std::set<std::pair<bool, std::uint64_t>> const *onlyRegions) {
	std::error_code error;
	std::filesystem::path const folder{Folder};
	write_counts counts;
	auto const binary{Package.binary};
	// its bytes are the same whichever of the scenarios of the same includes (package_tag()) and whichever build wrote it: the text it
	// stands for with line ends of "\n", and no key of a run (splitter::take_over()), which depends on both and is kept apart (KeyFile())
	std::string const standsFor{LfLineEnds(Package.stands_for)};
	package earlier;
	package_lines earlierLines;
	auto const hasEarlier{read_header_lines(Folder, earlier, earlierLines)};
	package_findings findings{versionBefore(Package, hasEarlier && onlyRegions != nullptr ? earlierLines.version : 0), Package.categories};
	// the package file of an earlier package goes first: a write cut short leaves no package file, rather than the old one over a mix
	// of the old and the new files. it stays when only some of the regions are written and the package has the regions it lists: the
	// old one over them is then a package the save hadn't reached yet, which the editor saving into it (world/worldsourceeditor.h)
	// keeps readable
	if (false == (onlyRegions != nullptr && hasEarlier && earlierLines.regions == regionNames(Package, binary))) {
		std::filesystem::remove(folder / package_file, error);
		if (error)
			return std::format("the file \"{}\" can't be removed: {}", (folder / package_file).string(), error.message());
	}
	makeFolders(folder, Package, error);
	if (error)
		return std::format("the folder \"{}\" can't be made: {}", Folder, error.message());
	std::set<std::filesystem::path> files;
	if (false == binary && false == put_file(folder / stands_for_file, {standsFor}, files, counts))
		return std::format("the file \"{}\" can't be written", (folder / stands_for_file).string());
	// the files of the logic first, then those of the surroundings, each by its region
	std::set<std::pair<bool, std::uint64_t>> regions;
	for (auto const &part : Package.runs)
		regions.emplace(part.surroundings, part.region);
	auto const layers{runLayers(Package)};
	auto text{packageText(Package, layers)};
	if (auto const failure{writeRegions(folder, Package, regions, onlyRegions, findings, files, counts)}; false == failure.empty())
		return failure;
	// the files of the regions the package no longer has, of the other form, and of writes cut short, so none of them is left to be
	// read with the others
	if (auto const failure{remove_others(folder, files, counts.removed, binary)}; false == failure.empty())
		return failure;
	// the stamps of the files, in their order: the size, the time and the hash of the text
	for (auto const &stamp : Package.stamps)
		text += std::format("stamp {:x} {:x} {:x}\n", stamp.size, stamp.time, stamp.content);
	if (binary) {
		text = packedPackage(Package, standsFor, layers, regions, findings);
		if (text.empty())
			return std::format("the file \"{}\" can't be packed", (folder / package_file).string());
	}
	// the package file last, so a package cut short has none and isn't read
	if (false == replace_file(folder / package_file, {text}))
		return std::format("the file \"{}\" can't be written", (folder / package_file).string());
	if (Counts != nullptr)
		*Counts = counts;
	return {};
}

bool read_header(std::string const &Folder, package &Header) {
	package_lines lines;
	return read_header_lines(Folder, Header, lines);
}

std::optional<package> earlier_package(std::string const &Folder, world_logic_cache::load_settings const &Settings) {
	package header;
	package_lines lines;
	if (false == read_header_lines(Folder, header, lines))
		return std::nullopt;
	if (std::error_code error; false == std::ranges::all_of(lines.regions, [&Folder, &error](std::string const &Region) { return std::filesystem::is_regular_file(std::filesystem::path{Folder} / Region, error); }))
		return std::nullopt;
	// as a load checks it, so that a package stamped by the bytes of its files (before 21.12.2026) is taken over too
	if (false == world_logic_cache::sources_current(header.files, header.stamps, Settings, header.source).empty())
		return std::nullopt;
	return header;
}

std::string read(std::string const &Folder, std::string &Text, std::vector<include_substitute::run_place> &Places) {
	package_lines lines;
	if (false == read_package_file(Folder, lines))
		return "no package file of this version";
	std::vector<std::string> texts(lines.regions.size());
	std::map<std::size_t, marked_run> runs;
	// of each run its region file, the line its text starts on in the text of that file, as RegionFileText() writes it, and the lines
	// it ends
	struct run_lines {
		std::size_t region{0};
		std::size_t line{0};
		std::size_t ends{0};
	};
	std::map<std::size_t, run_lines> regionLines;
	for (std::size_t index = 0; index < lines.regions.size(); ++index) {
		if (false == read_file(std::filesystem::path{Folder} / lines.regions[index], texts[index]))
			return std::format("the region file \"{}\" can't be read", lines.regions[index]);
		std::pair<bool, std::uint64_t> where;
		std::map<std::size_t, marked_run> fileRunsRead;
		if (auto const failure{fileRuns(texts[index], lines.binary, fileRunsRead, where)}; false == failure.empty())
			return failure;
		std::size_t line{1};
		for (auto const &[number, marked] : fileRunsRead) {
			if (false == runs.try_emplace(number, marked).second)
				return std::format("the run {} is in the package twice", number);
			// the text after the line of its mark
			auto const ends{static_cast<std::size_t>(std::ranges::count(marked.text, '\n'))};
			regionLines.try_emplace(number, index, line + 1, ends);
			line += 1 + ends;
		}
	}
	if (auto const failure{joinRuns(runs, Text)}; false == failure.empty())
		return failure;
	Places.clear();
	Places.reserve(runs.size());
	std::size_t line{1};
	for (auto const &[number, marked] : runs) {
		auto const &run{regionLines.at(number)};
		Places.emplace_back(line, std::string{marked.layer}, lines.regions[run.region], run.line);
		line += run.ends;
	}
	return {};
}

std::string read(std::string const &Folder, std::string &Text) {
	std::vector<include_substitute::run_place> places;
	return read(Folder, Text, places);
}

std::string ReadPackage(std::string const &folder, package &result) {
	package header;
	package_lines lines;
	if (false == read_header_lines(folder, header, lines))
		return "no package file of this version";
	auto const &names{lines.regions};
	std::vector<std::uint64_t> regions(names.size(), 0);
	for (std::size_t file = 0; file < names.size(); ++file) {
		if (false == regionOfFile(names[file], regions[file]))
			return std::format("the region file \"{}\" has no name of a region", names[file]);
	}
	std::vector<std::string> texts;
	if (auto const failure{readFiles(folder, names, texts)}; false == failure.empty())
		return failure;
	std::map<std::size_t, run> places;
	for (std::size_t file = 0; file < names.size(); ++file) {
		auto const surroundings{names[file].starts_with("surroundings/")};
		auto const region{regions[file]};
		std::map<std::size_t, marked_run> runs;
		std::pair where{surroundings, region};
		if (auto const failure{fileRuns(texts[file], header.binary, runs, where)}; false == failure.empty())
			return failure;
		if (where != std::pair{surroundings, region})
			return std::format("the region file \"{}\" holds another region", names[file]);
		for (auto const &[number, marked] : runs) {
			auto const [place, added]{places.try_emplace(number)};
			if (false == added)
				return std::format("the run {} is in the package twice", number);
			place->second = {region, std::string{marked.text}, surroundings, std::string{marked.layer}, {}, marked.kept};
		}
	}
	header.runs.reserve(places.size());
	for (auto &[number, item] : places) {
		if (number != header.runs.size())
			return std::format("the run {} is missing", header.runs.size());
		header.runs.push_back(std::move(item));
	}
	result = std::move(header);
	return {};
}

namespace {

// why a package can't be read in place of the includes of a scenario (substitute()): the line of the log, and whether it's a fault;
// no line if it can
struct refusal {
	std::string line;
	bool fault{false};
};

// the transformations ahead of its includes a package was made with
world_logic_cache::context made_ahead(package const &header) {
	world_logic_cache::context result;
	if (header.origin.has_value()) {
		result.has_offset = true;
		result.offset_x = (*header.origin)[0];
		result.offset_y = (*header.origin)[1];
		result.offset_z = (*header.origin)[2];
	}
	if (header.scale.has_value()) {
		result.has_scale = true;
		result.scale_x = (*header.scale)[0];
		result.scale_y = (*header.scale)[1];
		result.scale_z = (*header.scale)[2];
	}
	result.rotation_x = header.rotation[0];
	result.rotation_y = header.rotation[1];
	result.rotation_z = header.rotation[2];
	return result;
}

// the origin and the scale of the blocks of the scenario in the transformations, for the log
std::string place_text(world_logic_cache::context const &context) {
	std::string text;
	if (context.has_offset)
		text = std::format("the origin {} {} {}", context.offset_x, context.offset_y, context.offset_z);
	if (context.has_scale)
		text += std::format("{}the scale {} {} {}", text.empty() ? "" : " and ", context.scale_x, context.scale_y, context.scale_z);
	return text.empty() ? std::string{"no origin or scale"} : text;
}

// standsFor: the text of the scenario there starts with the one the package stands for; ahead: the transformations of the scenario
// there
refusal refuse(std::string const &folder, package const &header, bool const standsFor, world_logic_cache::context const &ahead, world_logic_cache::load_settings const &settings,
               bool const absentMaps) {
	if (false == standsFor)
		return {std::format(R"(World source: the package "{}" stands for other includes than the scenario has here, they're read from their files)", folder)};
	if (auto const rotation{std::array{ahead.rotation_x, ahead.rotation_y, ahead.rotation_z}}; header.rotation != rotation)
		return {std::format(R"(World source: the package "{}" was made with the rotation {} {} {} ahead of its includes, the scenario has {} {} {} there, they're read from their files)",
		                    folder, header.rotation[0], header.rotation[1], header.rotation[2], rotation[0], rotation[1], rotation[2])};
	// its runs are written relative to the origin and the scale ahead of them
	if (auto const made{made_ahead(header)}; false == same_place(made, ahead))
		return {std::format(R"(World source: the package "{}" was made with {} ahead of its includes, the scenario has {} there, they're read from their files)", folder,
		                    place_text(made), place_text(ahead))};
	if (absentMaps && Standalone(header)) {
		// the source of its map, whose files aren't there to be stamped: only the settings of the load are checked
		if (world_logic_cache::source_hash(header.files, header.stamps, settings) != header.source)
			return {std::format(R"(Bad world source: the package "{}" was made with other settings of the load, and the files of its map aren't there)", folder), true};
		return {};
	}
	if (auto const reason{world_logic_cache::sources_current(header.files, header.stamps, settings, header.source)}; false == reason.empty())
		return {std::format(R"(World source: the package "{}" is out of date ({}), its includes are read from their files)", folder, reason)};
	return {};
}

} // namespace

std::optional<include_substitute> substitute(std::string const &Sceneryfolder, std::string const &File, std::string_view const Text, world_logic_cache::context const &Ahead,
                                             world_logic_cache::load_settings const &Settings, bool const AbsentMaps,
                                             std::function<bool(std::string const &Folder)> const &Records) {
	// the packages of the file, of other scenarios too, which include the map with other directives: the one which stands for the
	// most of the text and can be read there. a package of fewer of its includes may stand for a part of it too, but would leave the
	// rest to files which may not be there. if there is none, the log says why the last one looked at can't
	std::vector<std::pair<std::string, package>> headers;
	for (auto &folder : PackageFolders(Sceneryfolder, File)) {
		if (package header; read_header(folder, header) && false == header.stands_for.empty())
			headers.emplace_back(std::move(folder), std::move(header));
	}
	std::ranges::stable_sort(headers, std::ranges::greater{}, [](auto const &Header) { return LfLineEnds(Header.second.stands_for).size(); });
	refusal refused;
	for (auto const &[folder, header] : headers) {
		// in the bytes of the scenario, whose line ends may be other than those of the package
		auto const length{prefix_length(Text, header.stands_for)};
		refused = refuse(folder, header, length != std::string_view::npos, Ahead, Settings, AbsentMaps);
		if (false == refused.line.empty())
			continue;
		if (AbsentMaps && Standalone(header))
			WriteLog(std::format(R"(World source: the files of the map of the package "{}" aren't there, the package is their source)", folder));
		include_substitute result;
		result.length = length;
		result.name = folder.substr(Sceneryfolder.size());
		for (auto const &[model, category] : header.categories)
			budget_category::NoteModel(model, category);
		if (Records && Records(folder)) {
			WriteLog(std::format(R"(World source: the includes from "{}" on are loaded from the records of the package "{}")", File, folder));
			return result;
		}
		if (auto const failure{read(folder, result.text, result.places)}; false == failure.empty()) {
			refused = {std::format(R"(Bad world source: "{}" couldn't be read: {})", folder, failure), true};
			continue;
		}
		WriteLog(std::format(R"(World source: the includes from "{}" on are read from the package "{}", {} bytes)", File, folder, result.text.size()));
		return result;
	}
	if (refused.fault)
		ErrorLog(refused.line);
	else if (false == refused.line.empty())
		WriteLog(refused.line);
	return std::nullopt;
}

namespace {

// whether the file may be there: only a file that isn't there at all counts as absent, not one that can't be looked at (access
// denied, a share gone)
bool there(std::string const &File) {
	std::error_code error;
	return std::filesystem::status(std::filesystem::path{File}, error).type() != std::filesystem::file_type::not_found;
}

} // namespace

world_logic_cache::load_settings MapSettings() {
	return {};
}

bool Standalone(package const &header) {
	return false == header.layers.empty() && std::ranges::none_of(header.layers, there);
}

bool HoldsRunMark(std::string_view const text) {
	return holds_run_mark(text);
}

std::string ReadPackageFile(std::string_view const bytes, PackageFile &result) {
	package_lines lines;
	if (auto const failure{parsePackageFile(bytes, lines)}; false == failure.empty())
		return failure;
	result = {};
	headerOf(lines, result.header);
	result.version = lines.version;
	result.runs = lines.runs;
	result.regions = lines.regions;
	return {};
}

std::string ReadStoredRegion(std::string_view const bytes, StoredRegion &result) {
	std::uint32_t version{0};
	result.packedSize = bytes.size();
	if (auto failure{world_source_binary::Unpack(bytes, world_source_binary::region_type, result.fields, &version)}; false == failure.empty())
		return failure;
	result.version = static_cast<int>(version);
	world_source_binary::FieldReader fields{result.fields};
	static_cast<void>(fields.U8());
	static_cast<void>(fields.U64());
	result.runs.clear();
	for (auto count{fields.U64()}; count > 0 && false == fields.Failed(); --count) {
		auto &run{result.runs.emplace_back()};
		run.index = static_cast<std::size_t>(fields.U64());
		run.layer = fields.Text();
		if (version < world_source_binary::prefab_version) {
			auto &text{run.pieces.emplace_back()};
			text.begin = fields.Position();
			text.piece.text = fields.Text();
			text.end = fields.Position();
			continue;
		}
		for (auto pieces{fields.U64()}; pieces > 0 && false == fields.Failed(); --pieces) {
			auto &stored{run.pieces.emplace_back()};
			stored.begin = fields.Position();
			if (auto failure{readRegionPiece(fields, stored.piece)}; false == failure.empty())
				return failure;
			stored.end = fields.Position();
		}
	}
	return fields.Done() ? std::string{} : std::string{"its fields are broken"};
}

std::string ReadRegionFile(std::string bytes, RegionFile &result) {
	std::map<std::size_t, marked_run> runs;
	std::pair where{result.surroundings, result.region};
	auto const binary{world_source_binary::IsBinary(bytes)};
	if (auto const failure{fileRuns(bytes, binary, runs, where)}; false == failure.empty())
		return failure;
	result.surroundings = where.first;
	result.region = where.second;
	result.runs.clear();
	for (auto const &[index, marked] : runs)
		result.runs.emplace_back(index, std::string{marked.layer}, std::string{marked.text});
	return {};
}

std::string RegionFileText(std::vector<RegionRun> const &runs) {
	std::string text;
	for (auto const &part : runs) {
		text += mark_line(part.index, part.layer);
		text += part.text;
	}
	return text;
}

namespace {

// whether the package of the folder can be read in place of the includes of the scenario (LF text): it stands for a part of it, and its
// map files are as stamped, or none of them is there and it was made with the settings of the load (refuse() of substitute())
bool usable(std::string const &folder, std::string_view const lfScenarioText) {
	package header;
	if (false == read_header(folder, header) || header.stands_for.empty() || lfScenarioText.find(LfLineEnds(header.stands_for)) == std::string_view::npos)
		return false;
	if (Standalone(header))
		return world_logic_cache::source_hash(header.files, header.stamps, MapSettings()) == header.source;
	return world_logic_cache::sources_current(header.files, header.stamps, MapSettings(), header.source).empty();
}

} // namespace

bool IncludesPackages(std::string const &sceneryFolder, std::string const &scenarioText) {
	auto const lfScenarioText{LfLineEnds(scenarioText)};
	cParser scenario{scenarioText};
	scenario.expandIncludes = false;
	// a file included many times (a template) is looked up once
	std::set<std::string, std::less<>> looked;
	for (auto token{scenario.getToken<std::string>()}; false == token.empty(); token = scenario.getToken<std::string>()) {
		if (token != "include")
			continue;
		auto file{scenario.getToken<std::string>()};
		std::ranges::replace(file, '\\', '/');
		if (false == looked.insert(file).second)
			continue;
		if (std::ranges::any_of(PackageFolders(sceneryFolder, sceneryFolder + file), [&lfScenarioText](std::string const &Folder) { return usable(Folder, lfScenarioText); }))
			return true;
	}
	return false;
}

} // namespace world_source
