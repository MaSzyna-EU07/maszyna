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
#include <filesystem>
#include <optional>
#include <string>

// the dds files the game makes of the tga ones. they are read as any other (texture_source::load_DDS())
namespace dds
{

// the tga file a dds one is made of, as the dds one remembers it
struct TgaFile
{
	std::uint64_t bytes{0};
	std::int64_t time{0}; // of its last change, in the ticks of the clock of the files

	bool operator==(TgaFile const &) const = default;
};

// nothing when the file can't be read
std::optional<TgaFile> Describe(std::filesystem::path const &Tga);

// what stands in the file before the bc7 blocks of an image and its mipmaps, with the mark of the game and the tga file in the words
// other programs leave alone. Opaque: no texel of it is transparent
std::string Header(std::uint32_t Width, std::uint32_t Height, std::uint32_t Levels, bool Opaque, TgaFile const &Tga);

enum class Origin
{
	foreign, // not made by the game, or there's none
	current, // made by the game of the tga file as it is now, or of one which isn't there any more
	outdated // made by the game of the tga file before it changed
};

// where the dds file beside a tga one comes from. it's opened only when there is a tga one
Origin OriginOf(std::filesystem::path const &Dds, std::filesystem::path const &Tga);

} // namespace dds
