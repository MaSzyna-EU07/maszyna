/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/Classes.h"

#include <glm/glm.hpp>

#include <cstddef>
#include <string>
#include <vector>

// the stations of the scenery loaded, of its W4 stop points, as the map of the driver and the minimap of the editor list them
namespace simulation
{

struct StationStop
{
	glm::dvec3 point{0.0};
	TTrack *track{nullptr}; // the track of the memory cell; none for a stop point of an event
};

struct SceneryStation
{
	std::string caption; // as shown: utf-8, with the polish letters when any stop point spells it so, underscores as spaces
	std::string key; // timetable::station_key(): two spellings of a station are one entry by it
	std::vector<StationStop> stops;
};

// the stations of the memory cells and the putvalues events holding a W4 text, in the order of their keys
std::vector<SceneryStation> SceneryStations();
// changes when the memory cells or the events do, so a list made before is to be made again
std::size_t StationSourcesRevision();

} // namespace simulation
