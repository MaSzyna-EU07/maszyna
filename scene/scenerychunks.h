/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "world/worldcache.h"
#include "world/worldtiles.h"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace world_geometry {
struct scenery_placement;
}

namespace scene {

// a model instance of the surroundings, as a tile of the cache keeps it: a record, not the object the game draws
struct chunk_instance {
    std::uint32_t model { 0 }; // the model file, an index into the names of the store
    std::uint32_t skin { 0 }; // the skin, the way the scenery gives it, an index into the names
    glm::dvec3 location { 0.0 }; // metres; the tile keeps it in micrometres from its middle
    glm::vec3 angles { 0.f };
    glm::vec3 scale { 1.f };
    float range_max { 0.f };
    float range_min { 0.f };
    bool transition { true };
};

// the chunks of the scenery (docs/world-format-eu07.md, sections 9 and 13, step 3): the layer of the surroundings, model instances
// nothing can refer to, in the tiles of level 13 of the plane body (1024 m). the store decides which tiles the camera needs: a tile
// is needed once the camera is within the range of any of its instances, so what is drawn is what was drawn with all of them in
// memory. making and dropping the instances is left to the simulation (simulation/scenerychunks.h). once the scenery has loaded,
// the tiles go to the cache file of the layer (<scenery>.surroundings.eu07, world/worldcache.h) and are read back from it tile by
// tile, so a tile away from the camera takes no more memory than its entry here
class chunk_store {

public:
    static constexpr int level { world_geometry::surroundings_tile_level };
    // the chunk of the instance records in a tile block
    static constexpr std::uint32_t instances_tag { world_cache::four_cc( 'I', 'N', 'S', 'T' ) };
    // what the camera at a point asks for
    struct plan {
        std::vector<std::size_t> load; // chunks to make the instances of, the one the camera is deepest within first
        std::vector<std::size_t> drop; // chunks to drop the instances of
    };

    chunk_store() = default;
    chunk_store( chunk_store const & ) = delete;
    chunk_store &operator=( chunk_store const & ) = delete;
    ~chunk_store();

    // the index of the name in the names of the store, added if it's new
    std::uint32_t name( std::string_view Name );
    std::string const &name( std::uint32_t Index ) const { return m_names[ Index ]; }
    // adds the instance. returns: false if no tile keeps it (outside the square of the plane, or farther from the middle of its
    // tile than 2147 m up or down, which micrometres in 32 bits don't reach); the caller keeps it as it was
    bool add( chunk_instance const &Instance );
    // writes the tiles to the cache file of the layer and frees their memory; from then on they're read from it. the file stays,
    // as the cache of the logic does. returns: the empty string on success, the reason of the failure otherwise, and then the
    // tiles stay in memory
    std::string spill( std::filesystem::path const &File );
    // the instances of the chunk (reads the cache file, which moves its stream: not const)
    std::vector<chunk_instance> instances_of( std::size_t Chunk );
    // what the camera at the point asks for. the ranges are multiplied by Scale (the zoom and the distance factor of the
    // renderer); a loaded chunk drops Margin metres beyond its reach. at most Budget chunks are given to load
    plan update( glm::dvec3 const &Camera, double Scale, double Margin, std::size_t Budget ) const;
    void loaded( std::size_t Chunk, bool Loaded );
    bool loaded( std::size_t Chunk ) const { return m_chunks[ Chunk ].loaded; }
    std::size_t instances( std::size_t Chunk ) const { return m_chunks[ Chunk ].count; }
    world_geometry::tile_id tile( std::size_t Chunk ) const { return m_chunks[ Chunk ].tile; }
    std::size_t chunks() const { return m_chunks.size(); }
    std::size_t instances() const { return m_instances; }
    std::size_t loaded_chunks() const { return m_loaded; }
    // the records kept in memory, bytes
    std::size_t memory() const;
    bool spilled() const { return m_input.is_open(); }
    void clear();

private:
    struct chunk {
        world_geometry::tile_id tile;
        glm::dvec3 center { 0.0 };
        double range { 0.0 }; // the longest range of its instances
        double spread { 0.0 }; // the farthest of its instances from the middle
        std::vector<std::byte> records;
        std::uint32_t count { 0 };
        bool loaded { false };
    };

    std::vector<chunk> m_chunks;
    std::unordered_map<std::uint64_t, std::size_t> m_index;
    std::vector<std::string> m_names;
    // transparent hasher, so the strings can be looked up with any string type without a temporary std::string
    struct StringHash {
        using is_transparent = void;
        std::size_t operator()(std::string_view const Text) const noexcept { return std::hash<std::string_view>{}(Text); }
    };
    std::unordered_map<std::string, std::uint32_t, StringHash, std::equal_to<>> m_nameindex;
    std::ifstream m_input;
    world_cache::reader m_reader;
    std::size_t m_instances { 0 };
    std::size_t m_loaded { 0 };
};

// the tiles of the surroundings of a scenario of version 8, and the regions of the logic for what of them only shows, the camera asks for
// (simulation/scenerychunks.h). a tile is wanted while the nearest point of its square (its side of Sides, centred on its point of
// Middles) is within Reach of the camera, and let go of past Reach and Margin. the ones to load come by their distance from the camera and from the point Ahead, the mean of the two: the tiles the camera
// looks at and goes to come before the ones behind it at the same distance
struct tile_ask {
    std::vector<std::size_t> load; // tiles wanted and not loaded, the most urgent first
    std::vector<std::size_t> drop; // tiles loaded and beyond the margin
};
// what the camera asked of a tile of version 8. a tile let go of and wanted again while its file is read isn't asked for again: the read
// under way brings it, and it's made once
struct tile_request {
    bool asked { false }; // its file is being read
    bool loaded { false }; // made, being made, or read to be made: what the camera asked for
    // the camera wants the tile. returns: whether its file is to be read now
    bool Want();
    // its file read. returns: whether it's to be made, the camera wanting it still
    bool Read();
};
// the point of the plane of the scenery the streaming makes the ring of tiles around before the first frame: where the player's vehicle
// stands, if there is one to take, else the first camera of the scenario (driver_mode::enter()). both are points of the world, which on a
// scenery put onto a body go back onto its plane through its Placement (nullptr: the scenery stays on the plane)
glm::dvec3 stream_start( std::optional<glm::dvec3> const &Vehicle, glm::dvec3 const &Camera, world_geometry::scenery_placement const *Placement );
tile_ask ask_tiles( std::span<glm::dvec3 const> Middles, std::vector<bool> const &Loaded, std::span<double const> Sides, glm::dvec3 const &Camera, glm::dvec3 const &Ahead, double Reach, double Margin );

// the cache file of the surroundings of a scenario, next to its cache of the logic: scenery/<name>.surroundings.eu07
std::string surroundings_file_name( std::string const &Sceneryfolder, std::string const &Scenariofile );

} // scene
