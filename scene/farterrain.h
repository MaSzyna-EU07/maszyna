/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the far terrain (gfx.terrain.far, docs/world-format-eu07.md, section 8, "The terrain import"): the height layer of the scenario
// (scene/heightlayer.h) drawn beyond the sections the renderer draws, with the material of the heightmap terrain (mat_terrain): the
// texture of the material on top at each node, mapped by the position in the world. the walk of the scene asks for the tiles of the
// quadtree it would draw; they're read and made into meshes on the main thread, a few milliseconds a frame, and let go of once the walk
// stops asking for them. a tile of the finest level is made of pieces lying each in one section: those in the sections drawn are left
// out, and the skirts along the edges of the pieces cover the gaps to the triangles there and to the neighbours drawn coarser

#include "scene/heightlayer.h"
#include "scene/scenenode.h"
#include "world/worldcache.h"

#include <cstdint>
#include <fstream>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace scene {

class FarTerrainTiles {
public:
    // opens the height layer made for the sources and this layout. returns: true when it can be drawn
    bool Open( std::string const &Path, std::uint64_t Engine, std::uint64_t Source );
    // lets go of the tiles made and of the file
    void Close();
    bool Active() const {
        return opened; }
    // reads and makes the tiles the walks asked for, the nearest first, within a few milliseconds; lets go of those they stopped asking
    // for a while ago
    void Update();
    // the shapes of the pieces to draw seen from Camera, outside the Sections left out: those made; the tiles still to come are asked
    // for. Visible: whether a sphere (its centre in the scenery, its radius) can be seen
    void Collect( glm::dvec3 const &Camera, height_layer::DrawnSections const &Sections, std::function<bool( glm::dvec3 const &, double )> const &Visible,
        std::vector<shape_node const *> &Out );

private:
    struct DrawnPiece {
        shape_node shape;
        glm::dvec2 low { 0.0 }; // the rectangle (x, z) it covers
        glm::dvec2 high { 0.0 };
        glm::dvec3 centre { 0.0 }; // of its bounds, the skirts included
        double radius { 0.0 };
    };
    struct DrawnTile {
        int cells { 0 };
        float spacing { 0.f };
        int stride { 0 }; // the stride it's made with; 0 until it's made
        material_handle material { null_handle };
        // a bank of its own: a bank is uploaded whole when a chunk is added to it
        gfx::geometrybank_handle bank { 0, 0 };
        std::vector<DrawnPiece> pieces;
        std::uint64_t touched { 0 }; // the frame a walk last asked for it
    };
    // a tile the walk asked for, at its distance from the camera
    struct Request {
        world_geometry::tile_id tile;
        std::uint8_t lod { 0 };
        double distance { 0.0 };
    };
    // what a walk goes through
    struct Walk {
        glm::dvec3 camera { 0.0 };
        height_layer::DrawnSections const &sections;
        std::function<bool( glm::dvec3 const &, double )> const &visible;
        std::vector<shape_node const *> &out;
        std::vector<Request> requests;
    };

    void visit( world_geometry::tile_id Tile, std::uint8_t Lod, Walk &Walk ) const;
    // the made tile drawn in place of its children, which are asked for
    void standIn( DrawnTile const &Made, world_geometry::tile_id Tile, std::uint8_t Lod, double Side, Walk &Walk ) const;
    void draw( DrawnTile const &Tile, Walk const &Walk ) const;
    // the tile, when it's made; none otherwise
    DrawnTile const *madeTile( world_geometry::tile_id Tile ) const;
    // whether the tile is made, or needs nothing made: wholly within the sections left out
    bool ready( world_geometry::tile_id Tile, Walk const &Walk ) const;
    // whether every child of the tile there is is ready()
    bool childrenReady( world_geometry::tile_id Tile, std::uint8_t Lod, Walk const &Walk ) const;
    // the tile read and made with the stride of its distance; false when it can't be read
    bool make( Request const &Request, DrawnTile &Drawn );
    void release( DrawnTile &Drawn );
    material_handle material( std::uint32_t Name );

    bool opened { false };
    std::ifstream file;
    world_cache::reader reader;
    std::vector<world_geometry::tile_id> roots; // the tiles of the coarsest level
    std::map<std::uint32_t, material_handle> materials; // of the names of the file
    // the banks of the tiles let go of, with no chunks, for the tiles made next; kept from a scenery to the next, as the renderer keeps them
    std::vector<gfx::geometrybank_handle> banks;
    std::map<world_geometry::tile_id, DrawnTile> tiles;
    // shared with the walks of the scene
    std::mutex guard;
    std::vector<Request> requests;
    std::uint64_t frames { 0 }; // made by Update()
};

extern FarTerrainTiles FarTerrain;

} // namespace scene
