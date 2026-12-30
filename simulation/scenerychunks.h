/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <glm/glm.hpp>

class TAnimModel;

namespace world_load {
struct ReadRegion;
}

namespace simulation {
class state_serializer;
}

namespace simulation {

// the chunks of the scenery with world.chunks (scene/scenerychunks.h): the model instances nothing can refer to are kept in the tiles
// of the layer of the surroundings, and made only while the camera is within their range

// whether the model of the instance is one a tile may keep: it has no smoke and isn't of a platform (peron in the name of its file or
// folder), which the deer look for among the instances of the cells (world/deer.cpp), farther than a tile may be made
bool plain_model( TAnimModel const &Instance );
// whether the instance is one of the surroundings, which a record of a tile keeps whole: a model nothing can refer to, with no name,
// lights, smoke, nor a platform. whatever world.chunks is set to: the source of the world format puts these apart (world/worldsource.h).
// a test run without the assets (test.noassets) loads no model, so none of its instances is one of these: a source written then
// (EU07_WORLD_SOURCE=write) has all of its instances in logic/. --build-caches loads the assets whatever test.noassets says
bool surroundings_instance( TAnimModel const &Instance );
// whether the instance would be one of the surroundings but for its name: the source of the world format puts it there too when nothing
// refers to the name (unreferred_models() in simulation/simulationstateserializer.cpp), the name kept in its record
bool named_surroundings_instance( TAnimModel const &Instance );
// whether an instance made of a tile of the surroundings of version 8 is let go of with the tile: as surroundings_instance(), whatever its
// name, which the package keeps only where nothing refers to it; it isn't put into the table of the instances
bool tile_instance( TAnimModel const &Instance );
// the parts on the move of a named instance of a tile the camera leaves. those with no event at the end of their move, which move only
// while the instance is drawn (TAnimModel::RaAnimate()), are put at its end at once: nothing waits for it, and the state of the instance
// is kept as the tile goes. returns: whether a part with an event at its end still moves; it moves on undrawn (TAnimModel::acAnimList),
// and the tile waits for it
bool SettleParts( TAnimModel const &Instance );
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
// the tiles of the surroundings of a scenario of version 8 (docs/world-format-eu07.md, section 9): its packages made from their records
// (world/worldload.h) leave their files surroundings/<tile>.eu07 to the streaming, which reads them on threads when the camera comes
// within the draw range and one tile of them, makes their statements a portion a frame, and lets go of their models one tile farther.
// the start and a jump of the camera make the ring around it at once. the files of the cache of the surroundings and of the shapes
// aren't needed for these tiles; world.chunks takes no instance into its tiles while they're streamed

// whether the load leaves the tiles of the surroundings of the packages it makes from their records to the streaming: world.load.records
// and world.load.tiles, and not the editor, which loads everything, nor a run which builds the caches, nor physics.bufferstops auto, whose
// stops by the models at the ends of the tracks are looked for among all the models at the start
bool stream_surroundings();
// the tiles of the surroundings of a package made from its records: Package its folder, Files the names of their files in it
void add_surroundings( std::string const &Package, std::vector<std::string> const &Files );
// the files of those tiles, each the folder of its package and its name in it, in their order; and the tiles of some of these places
// (in rising order) taken out of the streaming, as they were made with the scenery. ahead of add_shows()
std::vector<std::pair<std::string, std::string>> SurroundingsFiles();
void leave_out_surroundings( std::vector<std::size_t> const &Places );
// the regions of the logic of a package made from its records but for what of them only shows (world_load::Part::logic): their files
// are read again as the camera comes near, as those of the tiles are, and their statements which only show made, with what places them;
// the models of the tiles among them are let go of as it leaves. only their names are kept, of those with anything which only shows
void add_shows( std::vector<std::unique_ptr<world_load::ReadRegion>> &&Regions );
// once the scenery has loaded: the tiles of the ring around the camera read and made, before the first frame. Serializer makes their
// statements, now and as the camera moves
void finish_surroundings( state_serializer &Serializer );
// makes the instances of the tiles the camera has come within range of, and drops those of the tiles it has left; once a frame
void update_chunks();
// the tiles of the surroundings of version 8 streamed around the camera, 0 when they're made with their packages
std::size_t StreamedTiles();
// a new scenery is to be loaded: the instances made from the tiles of the old one, which the old region held, are deleted, and the
// tiles go. called once the old region is gone
void clear_chunks();
// the instance, a named one of a tile maybe, is deleted (the editor, the network): the tile forgets it
void ForgetStreamed( TAnimModel const *Instance );
// a line for the memory report, empty without chunks
std::string chunks_report();

} // simulation
