/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>

#include <glm/glm.hpp>

class TAnimModel;

namespace simulation {

// the chunks of the scenery with world.chunks (scene/scenerychunks.h): the model instances nothing can refer to are kept in the tiles
// of the layer of the surroundings, and made only while the camera is within their range

// whether the instance is one of the surroundings, which a record of a tile keeps whole: a model nothing can refer to, with no name,
// lights, smoke, nor a platform. whatever world.chunks is set to: the source of the world format puts these apart (world/worldsource.h).
// a test run without the assets (test.noassets) loads no model, so none of its instances is one of these: a source written then
// (EU07_WORLD_SOURCE=write) has all of its instances in logic/. --build-caches loads the assets whatever test.noassets says
bool surroundings_instance( TAnimModel const &Instance );
// whether the instance would be one of the surroundings but for its name: the source of the world format puts it there too when nothing
// refers to the name (unreferred_models() in simulation/simulationstateserializer.cpp), the name kept in its record
bool named_surroundings_instance( TAnimModel const &Instance );
// takes the instance into a tile of the surroundings, while the scenery loads; Local: its point in the axes of the scenery, which on the
// plane is its location. returns: true if it went into one, and then the caller deletes the instance; false if it stays as it is
// (world.chunks off, the editor, a curved body the scenery wasn't put onto, a name, lights, smoke, a platform)
bool chunk_instance( TAnimModel const &Instance, glm::dvec3 const &Local );
// whether the instance is of the kind chunk_instance() takes into a tile while the scenery loads, the tiles written or not: for a region of
// the logic loaded with the scenery and let go of, whose plain instances stay in the tiles when it loads anew (world.regions)
bool chunk_candidate( TAnimModel const &Instance );
// once the scenery has loaded and its binary file is written: the tiles go to the cache file of the surroundings, and the ones around
// the camera are made at once, except in the test mode, which makes none
void finish_chunks( std::string const &File );
// makes the instances of the tiles the camera has come within range of, and drops those of the tiles it has left; once a frame
void update_chunks();
// a new scenery is to be loaded: the instances made from the tiles of the old one, which the old region held, are deleted, and the
// tiles go. called once the old region is gone
void clear_chunks();
// a line for the memory report, empty without chunks
std::string chunks_report();

} // simulation
