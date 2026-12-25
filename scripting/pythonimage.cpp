/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scripting/pythonimage.h"

#include <array>
#include <bit>
#include <cstddef>
#include <cstring>
#include <string_view>

namespace python_image
{

namespace
{

constexpr std::size_t pixelSize{4};

void copyOpaqueRow(std::uint8_t const *Source, char *Target, std::size_t const Width)
{
	constexpr auto opaque{std::bit_cast<std::uint32_t>(std::array<std::uint8_t, pixelSize>{0, 0, 0, 255})};
	for (std::size_t x = 0; x < Width; ++x)
	{
		std::uint32_t pixel;
		std::memcpy(&pixel, Source + x * pixelSize, pixelSize);
		pixel |= opaque;
		std::memcpy(Target + x * pixelSize, &pixel, pixelSize);
	}
}

} // namespace

bool IsImage(int const Width, int const Height, std::size_t const Bytes)
{
	return Width > 0 && Height > 0 && Bytes >= static_cast<std::size_t>(Width) * static_cast<std::size_t>(Height) * pixelSize;
}

std::uint8_t const *FindPixels(ArrowSchema const &Schema, ArrowArray const &Array, int const Width, int const Height)
{
	// a list of 4 (+w:4) unsigned bytes (C) for each pixel
	if (Width <= 0 || Height <= 0 || Schema.format == nullptr || std::string_view{Schema.format} != "+w:4" || Schema.childCount != 1 || Array.childCount != 1)
		return nullptr;
	auto const &bytesSchema{*Schema.children[0]};
	auto const &bytes{*Array.children[0]};
	if (bytesSchema.format == nullptr || std::string_view{bytesSchema.format} != "C" || bytes.bufferCount != 2)
		return nullptr;
	auto const pixelCount{static_cast<std::int64_t>(Width) * Height};
	if (Array.length != pixelCount || Array.offset != 0 || bytes.length != pixelCount * static_cast<std::int64_t>(pixelSize) || bytes.offset != 0)
		return nullptr;
	return static_cast<std::uint8_t const *>(bytes.buffers[1]);
}

void CopyFlipped(std::uint8_t const *Pixels, int const Width, int const Height, bool const Opaque, std::span<char> const Target)
{
	auto const width{static_cast<std::size_t>(Width)};
	auto const height{static_cast<std::size_t>(Height)};
	auto const rowSize{width * pixelSize};
	for (std::size_t y = 0; y < height; ++y)
	{
		auto const *source{Pixels + (height - 1 - y) * rowSize};
		auto *target{Target.data() + y * rowSize};
		if (Opaque)
			copyOpaqueRow(source, target, width);
		else
			std::memcpy(target, source, rowSize);
	}
}

} // namespace python_image
