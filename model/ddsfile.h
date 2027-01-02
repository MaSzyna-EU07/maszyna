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
#include <string>

// the dds files the game makes of the tga ones. they are read as any other (texture_source::load_DDS())
namespace dds
{

// what stands in the file before the bc7 blocks of an image and its mipmaps. Opaque: no texel of it is transparent
std::string Header(std::uint32_t Width, std::uint32_t Height, std::uint32_t Levels, bool Opaque);

// whether there's a dds file, written after the tga one of the same texture: made of it as it is now
bool NewerThan(std::filesystem::path const &Dds, std::filesystem::path const &Tga);

} // namespace dds
