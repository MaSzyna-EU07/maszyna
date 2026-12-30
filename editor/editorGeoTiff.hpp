/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <bit>
#include <map>
#include <vector>

namespace editor_geotiff
{

namespace detail
{

// the bytes of a TIFF file, read by the byte order its header gives; what lies past their end reads as zeros
class tiff_bytes
{
  public:
	explicit tiff_bytes(std::vector<std::uint8_t> const &Data) : m_data{Data} {}

	std::size_t size() const { return m_data.size(); }

	// the byte order marks, II or MM, which come first
	bool known_order() const { return m_little || (m_data[0] == 'M' && m_data[1] == 'M'); }

	std::uint32_t u16(std::size_t const At) const
	{
		if (At + 2 > m_data.size())
			return 0;
		return m_little ? byte(At) | (byte(At + 1) << 8) : (byte(At) << 8) | byte(At + 1);
	}

	std::uint32_t u32(std::size_t const At) const
	{
		if (At + 4 > m_data.size())
			return 0;
		return m_little ? byte(At) | (byte(At + 1) << 8) | (byte(At + 2) << 16) | (byte(At + 3) << 24) : (byte(At) << 24) | (byte(At + 1) << 16) | (byte(At + 2) << 8) | byte(At + 3);
	}

	double f64(std::size_t const At) const
	{
		std::uint64_t bits{0};
		for (int i = 0; i < 8; ++i)
		{
			auto const index{m_little ? i : 7 - i};
			bits |= static_cast<std::uint64_t>(At + i < m_data.size() ? m_data[At + index] : 0) << (8 * i);
		}
		auto const value{std::bit_cast<double>(bits)};
		return value;
	}

  private:
	// a byte of the file, within it
	std::uint32_t byte(std::size_t const At) const { return m_data[At]; }

	std::vector<std::uint8_t> const &m_data;
	bool m_little{m_data.size() >= 2 && m_data[0] == 'I' && m_data[1] == 'I'};
};

// the bytes a value of a type of the directory takes: a short, a double, or four (a long and the rest)
inline std::uint32_t value_size(std::uint32_t const Type)
{
	if (Type == 3)
		return 2u;
	if (Type == 12)
		return 8u;
	return 4u;
}

// the tags of the first directory of the file: where the values of each lie, and how many there are
class tag_table
{
  public:
	explicit tag_table(tiff_bytes const &Bytes) : m_bytes{Bytes}
	{
		auto const ifd{static_cast<std::size_t>(Bytes.u32(4))};
		auto const count{Bytes.u16(ifd)};
		for (std::uint32_t i = 0; i < count; ++i)
		{
			auto const at{ifd + 2 + i * 12};
			entry value{Bytes.u16(at + 2), Bytes.u32(at + 4), at + 8};
			if (value_size(value.type) * value.count > 4)
				value.at = Bytes.u32(at + 8);
			m_entries[Bytes.u16(at)] = value;
		}
	}

	bool contains(std::uint32_t const Tag) const { return m_entries.contains(Tag); }

	// how many values the tag has; none when the file has no such tag
	std::uint32_t count(std::uint32_t const Tag) const
	{
		auto const found{m_entries.find(Tag)};
		return found == m_entries.end() ? 0 : found->second.count;
	}

	// a whole number value of the tag, a short or a long; zero when it isn't there
	std::uint32_t number(std::uint32_t const Tag, std::uint32_t const Index) const
	{
		auto const found{m_entries.find(Tag)};
		if (found == m_entries.end() || Index >= found->second.count)
			return 0;
		return found->second.type == 3 ? m_bytes.u16(found->second.at + Index * 2) : m_bytes.u32(found->second.at + Index * 4);
	}

	// a value of the tag as a double; zero when it isn't there
	double real(std::uint32_t const Tag, std::uint32_t const Index) const
	{
		auto const found{m_entries.find(Tag)};
		return found == m_entries.end() || Index >= found->second.count ? 0.0 : m_bytes.f64(found->second.at + Index * 8);
	}

  private:
	struct entry
	{
		std::uint32_t type{0};
		std::uint32_t count{0};
		std::size_t at{0}; // of the values: in the entry when they fit in four bytes
	};
	tiff_bytes const &m_bytes;
	std::map<std::uint32_t, entry> m_entries;
};

// whether the file is of the kind the service gives: one band of 32-bit floats, not compressed, in strips, placed on the grid
inline bool is_float_band(tag_table const &Tags, int const Width, int const Height)
{
	return Width >= 2 && Height >= 2 && Width <= 8192 && Height <= 8192 && Tags.number(258, 0) == 32 && Tags.number(339, 0) == 3 && std::max(1u, Tags.number(259, 0)) == 1 && Tags.contains(273) &&
	       Tags.contains(33550) && Tags.contains(33922);
}

// whether every strip lies whole within the file: a file cut short, by a write or a fetch broken off, lacks strips or a part of
// the last one, and the rest read past its end would come out as heights of 0 m
inline bool strips_within(tag_table const &Tags, std::size_t const Size, int const Width, int const Height, std::uint32_t const Rows, std::uint32_t const Strips)
{
	for (std::uint32_t strip = 0; strip < Strips; ++strip)
	{
		auto const bytes{static_cast<std::size_t>(std::min<std::uint32_t>(Rows, Height - strip * Rows)) * Width * 4};
		if (static_cast<std::size_t>(Tags.number(273, strip)) + bytes > Size)
			return false;
	}
	return true;
}

// the heights of the strips, a row at a time, into the rows of Heights from the north
inline void read_strips(tiff_bytes const &Bytes, tag_table const &Tags, int const Width, int const Height, std::uint32_t const Rows, std::uint32_t const Strips, std::vector<float> &Heights)
{
	for (std::uint32_t strip = 0; strip < Strips; ++strip)
	{
		auto const offset{static_cast<std::size_t>(Tags.number(273, strip))};
		auto const first{strip * Rows};
		for (std::uint32_t row = first; row < std::min<std::uint32_t>(first + Rows, Height); ++row)
			for (int column = 0; column < Width; ++column)
			{
				auto const bits{Bytes.u32(offset + ((row - first) * Width + column) * 4)};
				Heights[static_cast<std::size_t>(row) * Width + column] = std::bit_cast<float>(bits);
			}
	}
}

} // namespace detail

// a GeoTIFF as the terrain model service gives it: one band of 32-bit floats in strips, not compressed, placed on the grid by its
// tie point and pixel scale, into the width, height, heights (rows from the north, Missing where the file has none), pixel, east
// and north of Out. false for anything else, and for a file cut short
template <typename Square>
bool read(std::vector<std::uint8_t> const &Data, Square &Out, float const Missing)
{
	if (Data.size() < 8)
		return false;
	detail::tiff_bytes const bytes{Data};
	if (false == bytes.known_order() || bytes.u16(2) != 42)
		return false;
	detail::tag_table const tags{bytes};
	auto const width{static_cast<int>(tags.number(256, 0))};
	auto const height{static_cast<int>(tags.number(257, 0))};
	if (false == detail::is_float_band(tags, width, height))
		return false;
	auto const rows{std::min<std::uint32_t>(std::max(1u, tags.number(278, 0)), height)};
	auto const strips{(height + rows - 1) / rows};
	if (tags.count(273) < strips || false == detail::strips_within(tags, Data.size(), width, height, rows, strips))
		return false;
	Out.width = width;
	Out.height = height;
	Out.heights.assign(static_cast<std::size_t>(width) * height, Missing);
	detail::read_strips(bytes, tags, width, height, rows, strips, Out.heights);
	Out.pixel = tags.real(33550, 0);
	Out.east = tags.real(33922, 3) - tags.real(33922, 0) * Out.pixel;
	Out.north = tags.real(33922, 4) + tags.real(33922, 1) * Out.pixel;
	return Out.pixel > 0.0;
}

// the part of the raster of Size x Size pixels from the column and the row, as a file read() reads: the one the service gives for
// that part alone. The part has to lie within the raster
template <typename Square>
std::vector<std::uint8_t> write(Square const &From, int const Column, int const Row, int const Size)
{
	std::uint32_t constexpr entries{10};
	std::uint32_t constexpr ifd{8};
	std::uint32_t constexpr scale{ifd + 2 + entries * 12 + 4};
	std::uint32_t constexpr tie{scale + 3 * 8};
	std::uint32_t constexpr pixels{tie + 6 * 8};
	auto const bytes{static_cast<std::uint32_t>(Size) * static_cast<std::uint32_t>(Size) * 4};
	std::vector<std::uint8_t> out;
	out.reserve(pixels + bytes);
	auto const put = [&out](std::uint64_t const Value, int const Bytes) {
		for (int i = 0; i < Bytes; ++i)
			out.push_back(static_cast<std::uint8_t>(Value >> (8 * i)));
	};
	auto const real = [&put](double const Value) {
		put(std::bit_cast<std::uint64_t>(Value), 8);
	};
	// type 3: a 16-bit number, 4: a 32-bit one, 12: doubles, elsewhere in the file
	auto const entry = [&put](std::uint32_t const Tag, std::uint32_t const Type, std::uint32_t const Count, std::uint32_t const Value) {
		put(Tag, 2);
		put(Type, 2);
		put(Count, 4);
		put(Value, 4);
	};
	out.push_back('I');
	out.push_back('I');
	put(42, 2);
	put(ifd, 4);
	put(entries, 2);
	entry(256, 4, 1, static_cast<std::uint32_t>(Size));
	entry(257, 4, 1, static_cast<std::uint32_t>(Size));
	entry(258, 3, 1, 32);
	entry(259, 3, 1, 1); // not compressed
	entry(273, 4, 1, pixels);
	entry(278, 4, 1, static_cast<std::uint32_t>(Size)); // one strip
	entry(279, 4, 1, bytes);
	entry(339, 3, 1, 3); // floats
	entry(33550, 12, 3, scale);
	entry(33922, 12, 6, tie);
	put(0, 4);
	for (double const value : {From.pixel, From.pixel, 0.0})
		real(value);
	for (double const value : {0.0, 0.0, 0.0, From.east + Column * From.pixel, From.north - Row * From.pixel, 0.0})
		real(value);
	for (int row = Row; row < Row + Size; ++row)
		for (int column = Column; column < Column + Size; ++column)
			put(std::bit_cast<std::uint32_t>(From.heights[static_cast<std::size_t>(row) * From.width + column]), 4);
	return out;
}

} // namespace editor_geotiff
