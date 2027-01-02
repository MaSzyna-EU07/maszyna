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

} // namespace

std::string Header(std::uint32_t const Width, std::uint32_t const Height, std::uint32_t const Levels, bool const Opaque)
{
	constexpr std::uint32_t fields{0x1 | 0x2 | 0x4 | 0x1000 | 0x20000 | 0x80000}; // caps, height, width, pixel format, mipmaps, size
	constexpr std::uint32_t caps{0x8 | 0x1000 | 0x400000}; // complex, texture, mipmaps
	std::string header{"DDS "};
	for (auto const value : std::array<std::uint32_t, 7>{124, fields, Height, Width, ((Width + 3) / 4) * ((Height + 3) / 4) * 16, 0, Levels})
	{
		put(header, value);
	}
	header.append(11 * 4, '\0');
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

bool NewerThan(std::filesystem::path const &Dds, std::filesystem::path const &Tga)
{
	std::error_code error;
	auto const made{std::filesystem::last_write_time(Dds, error)};
	if (error)
	{
		return false;
	}
	auto const source{std::filesystem::last_write_time(Tga, error)};
	return (false == static_cast<bool>(error)) && (made > source);
}

} // namespace dds
