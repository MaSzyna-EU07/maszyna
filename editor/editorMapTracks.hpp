/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The tracks over the map of Poland (editor_map), of the topographic database BDOT10k: the service draws them a pixel thin and only
// zoomed in, so they're asked for finer than the map and drawn again, black with a white edge, to be seen on a field, in a forest and
// on the photos

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <glm/glm.hpp>

namespace map_tracks
{

struct Size
{
	int width{0};
	int height{0};
	bool operator==(Size const &) const = default;
};

// the picture to ask the service for, under a map of Map pixels at Scale m a pixel; none that far out, the service draws no tracks there
std::optional<Size> Asked(Size const &Map, double const Scale);
// its address, of the area between the corners in PUWG 1992 (east, north)
std::string Url(glm::dvec2 const &Low, glm::dvec2 const &High, Size const &Picture);
// the picture of the service (rgba, clear where it has no track) drawn again in the size of the map, rgba too; empty when it isn't a
// picture of tracks
std::vector<std::uint8_t> Drawn(std::vector<std::uint8_t> const &Rgba, Size const &Picture, Size const &Map, double const Scale);

} // namespace map_tracks
