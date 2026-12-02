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

#include <istream>
#include <ostream>

namespace parser_tape {

namespace {

constexpr std::uint8_t tape_version{1};
// the fields of a token entry which differ from the entry before it
constexpr std::uint8_t changed_file{1};
constexpr std::uint8_t changed_line{2};
constexpr std::uint8_t changed_line_main{4};
constexpr std::uint8_t changed_begin{8};
constexpr std::uint8_t changed_end{16};
constexpr std::uint8_t layer_file_bit{32};
// the most a string or a count may claim; more is a broken tape
constexpr std::uint64_t length_limit{std::uint64_t{1} << 32};

void put_varint(std::ostream &Output, std::uint64_t Value) {
	while (Value >= 0x80) {
		Output.put(static_cast<char>((Value & 0x7F) | 0x80));
		Value >>= 7;
	}
	Output.put(static_cast<char>(Value));
}

void put_signed(std::ostream &Output, std::int64_t const Value) {
	// zigzag: the small differences of either sign stay small
	put_varint(Output, (static_cast<std::uint64_t>(Value) << 1) ^ static_cast<std::uint64_t>(Value >> 63));
}

void put_string(std::ostream &Output, std::string const &Text) {
	put_varint(Output, Text.size());
	Output.write(Text.data(), static_cast<std::streamsize>(Text.size()));
}

bool get_varint(std::istream &Input, std::uint64_t &Value) {
	Value = 0;
	for (int shift = 0; shift < 64; shift += 7) {
		auto const byte{Input.get()};
		if (byte == std::char_traits<char>::eof())
			return false;
		Value |= static_cast<std::uint64_t>(byte & 0x7F) << shift;
		if ((byte & 0x80) == 0)
			return true;
	}
	return false;
}

bool get_signed(std::istream &Input, std::int64_t &Value) {
	std::uint64_t raw{0};
	if (!get_varint(Input, raw))
		return false;
	Value = static_cast<std::int64_t>(raw >> 1) ^ -static_cast<std::int64_t>(raw & 1);
	return true;
}

bool get_string(std::istream &Input, std::string &Text) {
	std::uint64_t length{0};
	if (!get_varint(Input, length) || length >= length_limit)
		return false;
	Text.resize(static_cast<std::size_t>(length));
	Input.read(Text.data(), static_cast<std::streamsize>(length));
	return static_cast<bool>(Input);
}

// the state of a token, written as its differences from the state before
void put_state(std::ostream &Output, entry const &Entry, entry const &Previous) {
	std::uint8_t flags{0};
	if (Entry.file != Previous.file)
		flags |= changed_file;
	if (Entry.line != Previous.line)
		flags |= changed_line;
	if (Entry.line_main != Previous.line_main)
		flags |= changed_line_main;
	if (Entry.begin != Previous.end)
		flags |= changed_begin;
	if (Entry.end != Entry.begin + static_cast<std::streamoff>(Entry.text.size()))
		flags |= changed_end;
	if (Entry.layer_file)
		flags |= layer_file_bit;
	Output.put(static_cast<char>(flags));
	if ((flags & changed_file) != 0)
		put_varint(Output, Entry.file);
	if ((flags & changed_line) != 0)
		put_signed(Output, static_cast<std::int64_t>(Entry.line) - static_cast<std::int64_t>(Previous.line));
	if ((flags & changed_line_main) != 0)
		put_signed(Output, static_cast<std::int64_t>(Entry.line_main) - static_cast<std::int64_t>(Previous.line_main));
	if ((flags & changed_begin) != 0)
		put_signed(Output, static_cast<std::int64_t>(Entry.begin - Previous.end));
	if ((flags & changed_end) != 0)
		put_signed(Output, static_cast<std::int64_t>(Entry.end - Entry.begin));
}

bool get_state(std::istream &Input, entry &Entry, entry const &Previous, std::size_t const Files) {
	auto const flags{Input.get()};
	if (flags == std::char_traits<char>::eof())
		return false;
	Entry.file = Previous.file;
	Entry.line = Previous.line;
	Entry.line_main = Previous.line_main;
	Entry.begin = Previous.end;
	Entry.end = Entry.begin + static_cast<std::streamoff>(Entry.text.size());
	Entry.layer_file = (flags & layer_file_bit) != 0;
	std::uint64_t file{0};
	std::int64_t delta{0};
	if ((flags & changed_file) != 0) {
		if (!get_varint(Input, file) || file >= Files)
			return false;
		Entry.file = static_cast<std::uint32_t>(file);
	}
	if ((flags & changed_line) != 0) {
		if (!get_signed(Input, delta))
			return false;
		Entry.line = static_cast<std::size_t>(static_cast<std::int64_t>(Previous.line) + delta);
	}
	if ((flags & changed_line_main) != 0) {
		if (!get_signed(Input, delta))
			return false;
		Entry.line_main = static_cast<int>(Previous.line_main + delta);
	}
	if ((flags & changed_begin) != 0) {
		if (!get_signed(Input, delta))
			return false;
		Entry.begin = Previous.end + static_cast<std::streamoff>(delta);
	}
	if ((flags & changed_end) != 0) {
		if (!get_signed(Input, delta))
			return false;
		Entry.end = Entry.begin + static_cast<std::streamoff>(delta);
	}
	else {
		Entry.end = Entry.begin + static_cast<std::streamoff>(Entry.text.size());
	}
	return true;
}

void put_full_state(std::ostream &Output, entry const &Entry) {
	put_varint(Output, Entry.file);
	put_varint(Output, Entry.line);
	put_signed(Output, Entry.line_main);
	put_signed(Output, Entry.begin);
	put_signed(Output, Entry.end);
	Output.put(Entry.layer_file ? 1 : 0);
}

bool get_full_state(std::istream &Input, entry &Entry, std::size_t const Files) {
	std::uint64_t file{0};
	std::uint64_t line{0};
	std::int64_t line_main{0};
	std::int64_t begin{0};
	std::int64_t end{0};
	if (!get_varint(Input, file) || !get_varint(Input, line) || !get_signed(Input, line_main) || !get_signed(Input, begin) || !get_signed(Input, end))
		return false;
	auto const layer{Input.get()};
	if (layer == std::char_traits<char>::eof() || (Files > 0 && file >= Files))
		return false;
	Entry.file = static_cast<std::uint32_t>(file);
	Entry.line = static_cast<std::size_t>(line);
	Entry.line_main = static_cast<int>(line_main);
	Entry.begin = static_cast<std::streamoff>(begin);
	Entry.end = static_cast<std::streamoff>(end);
	Entry.layer_file = layer != 0;
	return true;
}

} // namespace

void write(std::ostream &Output, tape const &Tape) {
	Output.put(static_cast<char>(tape_version));
	put_varint(Output, Tape.files.size());
	for (auto const &name : Tape.files)
		put_string(Output, name);
	put_full_state(Output, Tape.start);
	put_varint(Output, Tape.entries.size());
	auto const *previous{&Tape.start};
	for (auto const &item : Tape.entries) {
		Output.put(static_cast<char>(item.kind));
		if (item.kind == entry_kind::token || item.kind == entry_kind::text)
			put_string(Output, item.text);
		if (item.kind == entry_kind::token) {
			put_state(Output, item, *previous);
			previous = &item;
		}
	}
}

bool read(std::istream &Input, tape &Tape) {
	if (Input.get() != tape_version)
		return false;
	tape result;
	std::uint64_t count{0};
	if (!get_varint(Input, count) || count >= length_limit)
		return false;
	result.files.resize(static_cast<std::size_t>(count));
	for (auto &name : result.files)
		if (!get_string(Input, name))
			return false;
	if (!get_full_state(Input, result.start, result.files.size()))
		return false;
	if (!get_varint(Input, count) || count >= length_limit)
		return false;
	result.entries.reserve(static_cast<std::size_t>(count));
	// the entries don't move: the room for all of them is taken first
	entry const *previous{&result.start};
	for (std::uint64_t k = 0; k < count; ++k) {
		auto const kind{Input.get()};
		if (kind == std::char_traits<char>::eof() || kind > static_cast<int>(entry_kind::text))
			return false;
		entry item;
		item.kind = static_cast<entry_kind>(kind);
		if ((item.kind == entry_kind::token || item.kind == entry_kind::text) && !get_string(Input, item.text))
			return false;
		auto const token{item.kind == entry_kind::token};
		if (token && !get_state(Input, item, *previous, result.files.size()))
			return false;
		result.entries.push_back(std::move(item));
		if (token)
			previous = &result.entries.back();
	}
	Tape = std::move(result);
	return true;
}

} // namespace parser_tape
