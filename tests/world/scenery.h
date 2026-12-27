#pragma once

#include "utilities/functionref.h"
#include "world/Road.h"
#include "world/Track.h"

#include <functional>
#include <string>
#include <string_view>

namespace test {

// a scenery as at the start of a run: the tables of the simulation (tracks, roads, memory cells, vehicles, road points) empty
void reset_scenery();

// a path among those of the simulation, straight or along a curve (Path), of the Category of the vehicles which go by it: 1 rail, 2 road
TTrack &lay_path(std::string_view const Name, segment_data const &Path, int Category);
segment_data straight_path(glm::dvec3 const &From, glm::dvec3 const &To);
// a road among those of the simulation, along the Axis, as told by the Definition, with a path for each of its lanes
road_node &lay_road(std::string_view Name, segment_data const &Axis, function_ref<void(road_node::state &)> Define);
// the traffic of the First goes on to the Second
void join_paths(TTrack &First, TTrack &Second);

} // namespace test
