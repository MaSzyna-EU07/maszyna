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

class TAnimModel;

namespace simulation {

// the chunks of the scenery with world.chunks (scene/scenerychunks.h): the model instances nothing can refer to are kept in the tiles
// of the layer of the surroundings, and made only while the camera is within their range

// takes the instance into a tile of the surroundings, while the scenery loads. returns: true if it went into one, and then the caller
// deletes the instance; false if it stays as it is (world.chunks off, the editor, a curved body, a name, a group, lights, smoke)
bool chunk_instance( TAnimModel const &Instance );
// once the scenery has loaded: the tiles go to the cache file of the surroundings, and the ones around the camera are made at once
void finish_chunks( std::string const &File );
// makes the instances of the tiles the camera has come within range of, and drops those of the tiles it has left; once a frame
void update_chunks();
// a line for the memory report, empty without chunks
std::string chunks_report();

} // simulation
