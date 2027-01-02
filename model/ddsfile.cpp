/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "model/ddsfile.h"

#include <array>
#include <cstddef>
#include <fstream>
#include <string_view>
#include <system_error>

namespace dds
{

namespace
{

void put(std::string &Output, std::uint32_t const Value)
{
	for (int shift = 0; shift < 32; shift += 8)
	{
		Output.push_back(static_cast<char>((Value >> shift) & 0xffu));
	}
}

void putLong(std::string &Output, std::uint64_t const Value)
{
	put(Output, static_cast<std::uint32_t>(Value));
	put(Output, static_cast<std::uint32_t>(Value >> 32));
}

// the 11 words of the header left for the programs: the mark, the size of the tga file and its time
constexpr std::size_t reservedOffset{32};
constexpr std::size_t reservedSize{11 * 4};
constexpr std::string_view mark{"EU07TGA1"};
constexpr std::size_t describedSize{mark.size() + 2 * 8};

std::string described(TgaFile const &Tga)
{
	std::string words{mark};
	putLong(words, Tga.bytes);
	putLong(words, static_cast<std::uint64_t>(Tga.time));
	return words;
}

} // namespace

std::optional<TgaFile> Describe(std::filesystem::path const &Tga)
{
	std::error_code error;
	auto const bytes{std::filesystem::file_size(Tga, error)};
	if (error)
	{
		return std::nullopt;
	}
	auto const time{std::filesystem::last_write_time(Tga, error)};
	if (error)
	{
		return std::nullopt;
	}
	return TgaFile{bytes, static_cast<std::int64_t>(time.time_since_epoch().count())};
}

std::string Header(std::uint32_t const Width, std::uint32_t const Height, std::uint32_t const Levels, bool const Opaque, TgaFile const &Tga)
{
	constexpr std::uint32_t fields{0x1 | 0x2 | 0x4 | 0x1000 | 0x20000 | 0x80000}; // caps, height, width, pixel format, mipmaps, size
	constexpr std::uint32_t caps{0x8 | 0x1000 | 0x400000}; // complex, texture, mipmaps
	std::string header{"DDS "};
	for (auto const value : std::array<std::uint32_t, 7>{124, fields, Height, Width, ((Width + 3) / 4) * ((Height + 3) / 4) * 16, 0, Levels})
	{
		put(header, value);
	}
	header += described(Tga);
	header.append(reservedSize - describedSize, '\0');
	// the pixel format
	put(header, 32);
	put(header, 0x4); // it has a code
	header += "DX10"; // the format is told by the header after this one
	header.append(5 * 4, '\0');
	put(header, caps);
	header.append(4 * 4, '\0');
	// the format (bc7; the game takes it as colours or as values by the use of the texture), a 2d image, no flags, one of it, its
	// alpha: opaque or not told
	for (auto const value : std::array<std::uint32_t, 5>{98, 3, 0, 1, Opaque ? 3u : 0u})
	{
		put(header, value);
	}
	return header;
}

Origin OriginOf(std::filesystem::path const &Dds, std::filesystem::path const &Tga)
{
	using enum Origin;
	auto const source{Describe(Tga)};
	if (false == source.has_value())
	{
		return current;
	}
	std::string header(reservedOffset + describedSize, '\0');
	if (std::ifstream file{Dds, std::ios::binary}; false == static_cast<bool>(file.read(header.data(), static_cast<std::streamsize>(header.size()))))
	{
		return foreign;
	}
	auto const words{std::string_view{header}.substr(reservedOffset)};
	if (false == header.starts_with("DDS ") || false == words.starts_with(mark))
	{
		return foreign;
	}
	return words == described(*source) ? current : outdated;
}

} // namespace dds
