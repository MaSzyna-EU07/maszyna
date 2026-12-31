/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "editor/editorPhotoLay.hpp"

#include <glm/glm.hpp>

#include <functional>
#include <string>
#include <vector>

// All the tracks of an area of the aerial photo: the passes of the finder (editorPhotoAuto) in their order, from the lines laid across the
// area for a start to the turnouts told by their blades and frogs. Takes minutes for a station, so it runs on threads of its own and tells
// how far it is. Positions in the plan of the scenery, in metres.
namespace photo_search
{

struct area
{
	glm::dvec2 low{0.0};
	glm::dvec2 high{0.0};
	bool holds(glm::dvec2 const &Point) const { return Point.x >= low.x && Point.x <= high.x && Point.y >= low.y && Point.y <= high.y; }
};

struct settings
{
	double rails{1.5}; // m from the axis of the one rail to that of the other, as they show on the photo
	int threads{4};
	// where tracks are known to run into the area: the search goes on from there and from what it finds beside, and on the open line the
	// photo away from the tracks isn't asked for. At a station, or with none given, the whole area is gone through
	std::vector<photo_auto::seed> seeds{};
	// asked on the threads all the time: true ends the search at once, with nothing found. The progress is asked between the passes alone
	std::function<bool()> stopped{};
	bool slips{true}; // looked for where two tracks meet at an angle, too: slow on a large station
};

// how much of it is done, from 0 to 1; false stops it
using progress = std::function<bool(double)>;

// the photo is asked on several threads at once and only within the area; no points of a track lie beyond it
photo_lay::found find(photo_follow::photo_source const &Photo, area const &Area, settings const &Settings, progress const &Progress = {});

} // namespace photo_search
