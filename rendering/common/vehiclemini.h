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
#include <span>
#include <vector>

// the miniatures of the vehicles (textures/mini) made by -generate-vehicle-minis: the vehicle seen from its left side, its front
// to the left, on a transparent background
namespace vehicle_mini
{

// the part of the side view the image shows
struct Frame
{
	glm::ivec2 size{0};
	double metresPerPixel{0.0};
	double bottom{0.0}; // the lower edge of the image against the head of the rail, in metres
};

// the frame of a vehicle Length metres long whose highest point is Top metres over the rail. as wide as the vehicle, so the images
// put side by side make a train. ToScale: the scale of the miniatures drawn by hand, common to all rail vehicles, given up only
// for a vehicle too high for it; otherwise the vehicle fills the height, as the road vehicles do
Frame MakeFrame(double Length, double Top, bool ToScale, int Height);

// how much of each pixel the vehicle covers, from the same view drawn over a black background and over a white one (rgba rows of
// floats, linear). Black is left with the colour of the vehicle alone, the background taken out of it
std::vector<float> SplitAlpha(std::vector<float> &Black, std::span<float const> White);

// scales the image drawn Samples times too large down to Size. Colours: rgba rows, srgb, bottom row first, Alpha: from SplitAlpha().
// returns: rgba rows, srgb, bottom row first, the alpha not multiplied in. the pixels with nothing in them take the colour of their
// neighbours, so that an image scaled by who shows it has no dark rim
std::vector<std::uint8_t> Resolve(std::span<std::uint8_t const> Colours, std::span<float const> Alpha, glm::ivec2 Size, int Samples);

// the image as a 32-bit .bmp with an alpha channel, what the simulator and the starter read the miniatures from
std::vector<std::uint8_t> EncodeBmp(std::span<std::uint8_t const> Image, glm::ivec2 Size);

} // namespace vehicle_mini
