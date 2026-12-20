/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/parsertape.h"

#include <algorithm>
#include <cstddef>

namespace parser_tape {

namespace {

constexpr std::uint8_t tape_version{3};
// the fields of a token's state which differ from the state before it
constexpr std::byte changed_file{1};
constexpr std::byte changed_line{2};
constexpr std::byte changed_line_main{4};
constexpr std::byte changed_begin{8};
constexpr std::byte changed_end{16};
constexpr std::byte layer_file_bit{32};
// what an include entry says of its file
constexpr std::byte include_placed{1};
constexpr std::byte include_templated{2};
constexpr std::byte include_parameters{4};
constexpr std::byte include_empty{8};

bool has_flag(std::byte const Flags, std::byte const Flag) {
	return (Flags & Flag) != std::byte{0};
}

void put_varint(std::string &Output, std::uint64_t Value) {
	while (Value >= 0x80) {
		Output.push_back(static_cast<char>((Value & 0x7F) | 0x80));
		Value >>= 7;
	}
	Output.push_back(static_cast<char>(Value));
}

void put_signed(std::string &Output, std::int64_t const Value) {
	// zigzag: the small differences of either sign stay small
	put_varint(Output, (static_cast<std::uint64_t>(Value) << 1) ^ static_cast<std::uint64_t>(Value >> 63));
}

void put_string(std::string &Output, std::string_view const Text) {
	put_varint(Output, Text.size());
	Output.append(Text);
}

// reads the encoded values off the bytes; any read past their end marks the whole reading broken
class decoder {
public:
	decoder(std::string_view const Bytes, std::size_t &Position) : m_bytes{Bytes}, m_position{Position} {}

	bool ok() const { return m_ok; }
	void fail() { m_ok = false; }
	std::byte raw_byte() {
		if (m_position >= m_bytes.size()) {
			m_ok = false;
			return std::byte{0};
		}
		return static_cast<std::byte>(m_bytes[m_position++]);
	}
	std::uint8_t byte() { return std::to_integer<std::uint8_t>(raw_byte()); }
	std::uint64_t varint() {
		std::uint64_t value{0};
		for (int shift = 0; shift < 64 && m_ok; shift += 7) {
			auto const next{raw_byte()};
			value |= std::to_integer<std::uint64_t>(next & std::byte{0x7F}) << shift;
			if (!has_flag(next, std::byte{0x80}))
				return value;
		}
		m_ok = false;
		return 0;
	}
	std::int64_t signed_value() {
		auto const raw{varint()};
		return static_cast<std::int64_t>(raw >> 1) ^ -static_cast<std::int64_t>(raw & 1);
	}
	std::string_view text() {
		auto const length{varint()};
		if (!m_ok || length > m_bytes.size() - m_position) {
			m_ok = false;
			return {};
		}
		auto const result{m_bytes.substr(m_position, static_cast<std::size_t>(length))};
		m_position += static_cast<std::size_t>(length);
		return result;
	}

private:
	std::string_view m_bytes;
	std::size_t &m_position;
	bool m_ok{true};
};

void put_full_state(std::string &Output, state const &State) {
	put_varint(Output, State.line);
	put_signed(Output, State.line_main);
	put_signed(Output, State.begin);
	put_signed(Output, State.end);
	Output.push_back(State.layer_file ? 1 : 0);
}

state get_full_state(decoder &Input) {
	state result;
	result.line = static_cast<std::size_t>(Input.varint());
	result.line_main = static_cast<int>(Input.signed_value());
	result.begin = static_cast<std::streamoff>(Input.signed_value());
	result.end = static_cast<std::streamoff>(Input.signed_value());
	result.layer_file = Input.byte() != 0;
	return result;
}

// the state of a token, as its differences from the state before
void put_state(std::string &Output, state const &State, state const &Previous, std::size_t const Length) {
	std::byte flags{0};
	if (State.file != Previous.file)
		flags |= changed_file;
	if (State.line != Previous.line)
		flags |= changed_line;
	if (State.line_main != Previous.line_main)
		flags |= changed_line_main;
	if (State.begin != Previous.end)
		flags |= changed_begin;
	if (State.end != State.begin + static_cast<std::streamoff>(Length))
		flags |= changed_end;
	if (State.layer_file)
		flags |= layer_file_bit;
	Output.push_back(static_cast<char>(flags));
	if (has_flag(flags, changed_file))
		put_varint(Output, State.file);
	if (has_flag(flags, changed_line))
		put_signed(Output, static_cast<std::int64_t>(State.line) - static_cast<std::int64_t>(Previous.line));
	if (has_flag(flags, changed_line_main))
		put_signed(Output, static_cast<std::int64_t>(State.line_main) - static_cast<std::int64_t>(Previous.line_main));
	if (has_flag(flags, changed_begin))
		put_signed(Output, static_cast<std::int64_t>(State.begin - Previous.end));
	if (has_flag(flags, changed_end))
		put_signed(Output, static_cast<std::int64_t>(State.end - State.begin));
}

state get_state(decoder &Input, state const &Previous, std::size_t const Length, std::size_t const Files) {
	auto const flags{Input.raw_byte()};
	state result{Previous};
	result.begin = Previous.end;
	result.layer_file = has_flag(flags, layer_file_bit);
	if (has_flag(flags, changed_file)) {
		// an index beyond the table of files is a broken tape, which the reader tells by the index
		auto const file{Input.varint()};
		result.file = file < Files ? static_cast<std::uint32_t>(file) : static_cast<std::uint32_t>(Files);
	}
	if (has_flag(flags, changed_line))
		result.line = static_cast<std::size_t>(static_cast<std::int64_t>(Previous.line) + Input.signed_value());
	if (has_flag(flags, changed_line_main))
		result.line_main = static_cast<int>(Previous.line_main + Input.signed_value());
	if (has_flag(flags, changed_begin))
		result.begin = Previous.end + static_cast<std::streamoff>(Input.signed_value());
	result.end = result.begin + static_cast<std::streamoff>(Length);
	if (has_flag(flags, changed_end))
		result.end = result.begin + static_cast<std::streamoff>(Input.signed_value());
	return result;
}

include_entry get_include(decoder &Input, std::size_t const Files) {
	include_entry result;
	auto const parent{Input.varint()};
	auto const file{Input.varint()};
	result.begin = Input.signed_value();
	result.end = Input.signed_value();
	auto const flags{Input.raw_byte()};
	// an index beyond the table of files leaves the entry broken, as one of a token
	if (parent >= Files || file >= Files)
		Input.fail();
	result.parent = static_cast<std::uint32_t>(parent);
	result.file = static_cast<std::uint32_t>(file);
	result.placed = has_flag(flags, include_placed);
	result.templated = has_flag(flags, include_templated);
	result.parameters = has_flag(flags, include_parameters);
	result.empty = has_flag(flags, include_empty);
	return result;
}

bool is_include_kind(std::uint8_t const Kind) {
	return Kind == static_cast<std::uint8_t>(entry_kind::include) || Kind == static_cast<std::uint8_t>(entry_kind::include_end);
}

} // namespace

void writer::begin(std::string_view const File, state const &Start) {
	m_bytes.clear();
	m_files.clear();
	m_fileindices.clear();
	m_entries = 0;
	m_includes.clear();
	m_spill = nullptr;
	m_spilled = 0;
	m_bytes.push_back(static_cast<char>(tape_version));
	// the state first, then the name of its file as the first file entry, index 0
	put_full_state(m_bytes, Start);
	auto start{Start};
	start.file = file_index(File);
	m_previous = start;
}

std::uint32_t writer::file_index(std::string_view const Name) {
	auto const [found, added]{m_fileindices.try_emplace(std::string{Name}, static_cast<std::uint32_t>(m_files.size()))};
	if (added) {
		m_files.emplace_back(Name);
		m_bytes.push_back(static_cast<char>(entry_kind::file));
		put_string(m_bytes, Name);
	}
	return found->second;
}

void writer::token(std::string_view const Token, std::string_view const File, state State) {
	// the tokens come mostly from the file of the token before: its name is compared, not looked up
	State.file = (m_previous.file < m_files.size() && m_files[m_previous.file] == File) ? m_previous.file : file_index(File);
	m_bytes.push_back(static_cast<char>(entry_kind::token));
	put_string(m_bytes, Token);
	put_state(m_bytes, State, m_previous, Token.size());
	m_previous = State;
	++m_entries;
	spill_full();
}

void writer::side_effect(entry_kind const Kind) {
	m_bytes.push_back(static_cast<char>(Kind));
	++m_entries;
	spill_full();
}

void writer::text(std::string_view const Text) {
	m_bytes.push_back(static_cast<char>(entry_kind::text));
	put_string(m_bytes, Text);
	++m_entries;
	spill_full();
}

void writer::spill(std::ostream &Output) {
	m_spill = &Output;
	spill_full();
}

void writer::spill_full() {
	if (m_spill == nullptr || m_bytes.size() < spill_size)
		return;
	m_spill->write(m_bytes.data(), static_cast<std::streamsize>(m_bytes.size()));
	m_spilled += m_bytes.size();
	// the buffer stays, for the next part
	m_bytes.clear();
}

void writer::include(std::string_view const Parent, std::string_view const File, include_entry Entry) {
	// the names first: a file entry of a name met for the first time goes ahead of the include
	Entry.parent = file_index(Parent);
	Entry.file = file_index(File);
	m_bytes.push_back(static_cast<char>(entry_kind::include));
	put_varint(m_bytes, Entry.parent);
	put_varint(m_bytes, Entry.file);
	put_signed(m_bytes, Entry.begin);
	put_signed(m_bytes, Entry.end);
	std::byte flags{0};
	if (Entry.placed)
		flags |= include_placed;
	if (Entry.templated)
		flags |= include_templated;
	if (Entry.parameters)
		flags |= include_parameters;
	if (Entry.empty)
		flags |= include_empty;
	m_bytes.push_back(static_cast<char>(flags));
	++m_entries;
}

std::string writer::finish() {
	m_bytes.push_back(static_cast<char>(entry_kind::end));
	if (m_spill == nullptr)
		return std::move(m_bytes);
	m_spill->write(m_bytes.data(), static_cast<std::streamsize>(m_bytes.size()));
	m_spilled += m_bytes.size();
	m_spill = nullptr;
	// the bytes are out, their memory goes too
	std::string{}.swap(m_bytes);
	return {};
}

reader::reader(std::string_view const Bytes, bool const Includes, bool const Files) : m_bytes{Bytes}, m_includes{Includes}, m_fileentries{Files} {
	decoder input{m_bytes, m_position};
	if (input.byte() != tape_version) {
		m_broken = true;
		return;
	}
	// the name of the file of the start comes right after it, as the first file entry
	m_current = get_full_state(input);
	if (!input.ok()) {
		m_broken = true;
		return;
	}
	decode();
}

std::string const &reader::file_name(std::uint32_t const Index) const {
	static std::string const none;
	auto const &table{files()};
	return Index < table.size() ? table[Index] : none;
}

void reader::decode() {
	m_next = entry_kind::end;
	m_nexttext = {};
	m_nextoffset = m_position;
	if (m_position >= m_end) {
		// the end of the part seek() set
		return;
	}
	while (!m_broken && m_position < m_bytes.size()) {
		m_nextoffset = m_position;
		auto const kind{decoder{m_bytes, m_position}.byte()};
		if (kind == static_cast<std::uint8_t>(entry_kind::file)) {
			if (decode_file_entry())
				return;
			continue;
		}
		if (kind > static_cast<std::uint8_t>(entry_kind::include_end)) {
			m_broken = true;
			return;
		}
		if (kind == static_cast<std::uint8_t>(entry_kind::include))
			decode_include();
		if (false == m_includes && is_include_kind(kind)) {
			// passed over, as the file entries are
			if (m_position >= m_end)
				return;
			continue;
		}
		decode_entry(kind);
		return;
	}
	if (!m_broken)
		m_broken = true; // the bytes ran out before the end mark
}

bool reader::decode_file_entry() {
	decoder input{m_bytes, m_position};
	auto const name{input.text()};
	if (m_fulltable == nullptr)
		m_files.emplace_back(name);
	if (input.ok() && m_fileentries) {
		m_next = entry_kind::file;
		m_nexttext = name;
		return true;
	}
	if (!input.ok())
		m_broken = true;
	return m_position >= m_end;
}

void reader::decode_include() {
	decoder input{m_bytes, m_position};
	m_nextinclude = get_include(input, files().size());
	if (!input.ok())
		m_broken = true;
}

void reader::decode_entry(std::uint8_t const Kind) {
	decoder input{m_bytes, m_position};
	m_next = static_cast<entry_kind>(Kind);
	if (m_next == entry_kind::end) {
		// the end mark has to be the last byte
		m_broken = m_position != m_bytes.size();
		return;
	}
	if (m_next == entry_kind::token || m_next == entry_kind::text)
		m_nexttext = input.text();
	if (m_next == entry_kind::token)
		m_nextstate = get_state(input, m_current, m_nexttext.size(), files().size());
	if (!input.ok() || (m_next == entry_kind::token && m_nextstate.file >= files().size()) || m_broken) {
		m_broken = true;
		m_next = entry_kind::end;
	}
}

void reader::seek(std::size_t const Offset, std::size_t const End, state const &State, std::vector<std::string> const &Files) {
	m_position = std::min(Offset, m_bytes.size());
	m_end = std::min(End, m_bytes.size());
	m_current = State;
	m_fulltable = &Files;
	m_broken = false;
	decode();
}

void reader::pop() {
	if (m_next == entry_kind::end)
		return;
	if (m_next == entry_kind::token)
		m_current = m_nextstate;
	decode();
}

bool check(std::string_view const Bytes, std::vector<std::string> &Files, std::size_t &Entries) {
	reader tape{Bytes};
	Entries = 0;
	while (tape.next_kind() != entry_kind::end) {
		tape.pop();
		++Entries;
	}
	if (tape.broken())
		return false;
	Files = tape.files();
	return true;
}

} // namespace parser_tape
