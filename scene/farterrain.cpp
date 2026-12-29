/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/farterrain.h"

#include "rendering/renderer.h"
#include "scene/scene.h"
#include "scene/sharedcache.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <chrono>
#include <format>
#include <tuple>

namespace scene {

FarTerrainTiles &FarTerrain()
{
	static FarTerrainTiles instance;
	return instance;
}

namespace {

// a tile is split into its children while the camera is nearer than this many times its side
constexpr double splitDistance { 1.5 };
// metres of distance per metre of the spacing drawn, as terrain_streamer draws the heightmap by default
constexpr double detail { 120.0 };
// the stride kept while the distance changes by less than this share, so a camera standing at the distance it changes at doesn't flip it
constexpr double strideMargin { 0.15 };
// the time a frame spends making tiles
constexpr double makeBudget { 0.004 };
// the frames a tile is kept for after the last walk that asked for it
constexpr std::uint64_t keptFrames { 120 };
// the materials of the palette blended over a tile, as many as the terrain material takes
constexpr std::size_t layerLimit { 8 };
// the requests of the walks kept until a frame makes their tiles
constexpr std::size_t requestLimit { 65536 };

bool overlaps( glm::dvec2 const &Low, glm::dvec2 const &High, glm::dvec2 const &AreaLow, glm::dvec2 const &AreaHigh ) {
    return ( Low.x < AreaHigh.x ) && ( High.x > AreaLow.x ) && ( Low.y < AreaHigh.y ) && ( High.y > AreaLow.y );
}

// from the point to the box
double distance( glm::dvec3 const &Point, glm::dvec3 const &Low, glm::dvec3 const &High ) {
    return glm::length( glm::max( glm::max( Low - Point, Point - High ), glm::dvec3 { 0.0 } ) );
}

double seconds() {
    return std::chrono::duration<double>( std::chrono::steady_clock::now().time_since_epoch() ).count();
}

} // namespace

bool FarTerrainTiles::Open( std::string const &Path, std::uint64_t const Engine, std::uint64_t const Source ) {

    Close();
    // the file of the scenario may stand for a shared one (scene/sharedcache.h)
    auto const content { shared_cache::Resolve( Path, Engine, Source ) };
    file.open( content.file, std::ios::binary );
    if( false == file.is_open() ) {
        WriteLog( std::format( "Far terrain not drawn: no height layer \"{}\"", content.file ) );
        return false;
    }
    if( auto const reason { reader.open( file ) }; false == reason.empty() ) {
        ErrorLog( std::format( "Bad height layer: \"{}\" can't be read: {}", content.file, reason ) );
        file.close();
        return false;
    }
    if( ( reader.header().layer != world_cache::layer_kind::terrain_heights ) || ( false == reader.current( Engine, content.source ) )
     || ( reader.header().lod_count == 0 ) ) {
        WriteLog( std::format( "Far terrain not drawn: the height layer \"{}\" isn't the one of this scenery and this build", content.file ) );
        file.close();
        return false;
    }
    auto const coarsest { static_cast<std::uint8_t>( reader.header().lod_count - 1 ) };
    for( auto const &entry : reader.directory() ) {
        if( entry.lod == coarsest ) {
            roots.push_back( entry.tile );
        }
    }
    opened = true;
    WriteLog( std::format( "Far terrain drawn from \"{}\": {} tiles in {} levels, {} of the coarsest", content.file, reader.directory().size(), reader.header().lod_count, roots.size() ) );
    return true;
}

void FarTerrainTiles::Close() {

    for( auto &[ tile, drawn ] : tiles ) {
        release( drawn );
    }
    tiles.clear();
    materials.clear();
    roots.clear();
    {
        std::scoped_lock lock { guard };
        requests.clear();
    }
    reader = {};
    if( file.is_open() ) {
        file.close();
    }
    file.clear();
    opened = false;
}

void FarTerrainTiles::Collect( glm::dvec3 const &Camera, height_layer::DrawnSections const &Sections, std::function<bool( glm::dvec3 const &, double )> const &Visible,
    std::vector<shape_node const *> &Out ) {

    if( false == opened ) { return; }
    Walk walk { Camera, Sections, Visible, Out, {} };
    auto const coarsest { static_cast<std::uint8_t>( reader.header().lod_count - 1 ) };
    for( auto const root : roots ) {
        visit( root, coarsest, walk );
    }
    std::scoped_lock lock { guard };
    if( requests.size() > requestLimit ) {
        // the walks went on while nothing was made (the loading screen): only the latest ones count
        requests.clear();
    }
    requests.insert( requests.end(), walk.requests.begin(), walk.requests.end() );
}

void FarTerrainTiles::visit( world_geometry::tile_id const Tile, std::uint8_t const Lod, Walk &Walk ) const {

    auto const entry { reader.find( Tile, Lod ) };
    if( ( false == entry.has_value() ) || ( ( entry->flags & world_cache::entry_flags::empty ) != 0 ) ) { return; }
    auto const low { height_layer::Corner( Tile ) };
    auto const side { height_layer::Side( Tile.level() ) };
    auto const high { low + side };
    if( Walk.sections.Covers( low, high ) ) { return; }
    auto const crosses { overlaps( low, high, Walk.sections.Low(), Walk.sections.High() ) };
    auto const reach { distance( Walk.camera, { low.x, entry->y_min, low.y }, { high.x, entry->y_max, high.y } ) };
    auto const *const made { madeTile( Tile ) };
    if( ( Lod == 0 ) || ( ( false == crosses ) && ( reach >= splitDistance * side ) ) ) {
        Walk.requests.emplace_back( Tile, Lod, reach );
        if( made != nullptr ) {
            draw( *made, Walk );
        }
        return;
    }
    auto const waiting { ( false == crosses ) && ( false == childrenReady( Tile, Lod, Walk ) ) };
    if( waiting || ( made != nullptr ) ) {
        // asked for while its children are to come, or kept while they're drawn, to stand in for one of them that goes
        Walk.requests.emplace_back( Tile, Lod, reach );
    }
    if( waiting && ( made != nullptr ) ) {
        // the tile stands in for its children until they're made
        standIn( *made, Tile, Lod, side, Walk );
        return;
    }
    for( auto const child : Tile.children() ) {
        visit( child, static_cast<std::uint8_t>( Lod - 1 ), Walk );
    }
}

void FarTerrainTiles::standIn( DrawnTile const &Made, world_geometry::tile_id const Tile, std::uint8_t const Lod, double const Side, Walk &Walk ) const {

    draw( Made, Walk );
    auto const childlod { static_cast<std::uint8_t>( Lod - 1 ) };
    for( auto const child : Tile.children() ) {
        auto const childentry { reader.find( child, childlod ) };
        if( false == childentry.has_value() ) { continue; }
        auto const childlow { height_layer::Corner( child ) };
        auto const childhigh { childlow + Side * 0.5 };
        Walk.requests.emplace_back( child, childlod, distance( Walk.camera, { childlow.x, childentry->y_min, childlow.y }, { childhigh.x, childentry->y_max, childhigh.y } ) );
    }
}

FarTerrainTiles::DrawnTile const *FarTerrainTiles::madeTile( world_geometry::tile_id const Tile ) const {

    auto const found { tiles.find( Tile ) };
    return ( ( found != tiles.end() ) && ( found->second.stride > 0 ) ) ? &found->second : nullptr;
}

bool FarTerrainTiles::ready( world_geometry::tile_id const Tile, Walk const &Walk ) const {

    auto const low { height_layer::Corner( Tile ) };
    return Walk.sections.Covers( low, low + height_layer::Side( Tile.level() ) ) || ( madeTile( Tile ) != nullptr );
}

bool FarTerrainTiles::childrenReady( world_geometry::tile_id const Tile, std::uint8_t const Lod, Walk const &Walk ) const {

    auto const childlod { static_cast<std::uint8_t>( Lod - 1 ) };
    return std::ranges::all_of( Tile.children(), [ this, childlod, &Walk ]( world_geometry::tile_id const Child ) {
        return ( false == reader.find( Child, childlod ).has_value() ) || ready( Child, Walk ); } );
}

void FarTerrainTiles::draw( DrawnTile const &Tile, Walk const &Walk ) const {

    for( auto const &piece : Tile.pieces ) {
        // the pieces of the finest tiles lie each in one section
        if( Walk.sections.Covers( piece.low, piece.high ) ) { continue; }
        if( false == Walk.visible( piece.centre, piece.radius ) ) { continue; }
        Walk.out.push_back( &piece.shape );
    }
}

void FarTerrainTiles::Update() {

    if( false == opened ) { return; }
    std::vector<Request> asked;
    {
        std::scoped_lock lock { guard };
        asked.swap( requests );
    }
    ++frames;
    // each tile once, at the least distance it was asked for at
    std::ranges::sort( asked, []( Request const &Left, Request const &Right ) {
        return ( Left.tile != Right.tile ) ? ( Left.tile < Right.tile ) : ( Left.distance < Right.distance ); } );
    auto const repeated { std::ranges::unique( asked, []( Request const &Left, Request const &Right ) { return Left.tile == Right.tile; } ) };
    asked.erase( repeated.begin(), repeated.end() );
    std::ranges::sort( asked, []( Request const &Left, Request const &Right ) { return Left.distance < Right.distance; } );

    auto const start { seconds() };
    for( auto const &request : asked ) {
        auto &drawn { tiles[ request.tile ] };
        drawn.touched = frames;
        if( seconds() - start > makeBudget ) { continue; }
        if( drawn.stride > 0 ) {
            // made with a stride the distance still allows
            auto const finer { height_layer::DrawStride( drawn.cells, drawn.spacing, request.distance * ( 1.0 - strideMargin ), detail ) };
            auto const coarser { height_layer::DrawStride( drawn.cells, drawn.spacing, request.distance * ( 1.0 + strideMargin ), detail ) };
            if( ( drawn.stride >= finer ) && ( drawn.stride <= coarser ) ) { continue; }
        }
        if( drawn.stride < 0 ) { continue; } // can't be read
        if( false == make( request, drawn ) ) {
            drawn.stride = -1;
        }
    }
    // the tiles the walks stopped asking for
    for( auto it { tiles.begin() }; it != tiles.end(); ) {
        if( frames - it->second.touched > keptFrames ) {
            release( it->second );
            it = tiles.erase( it );
        }
        else {
            ++it;
        }
    }
}

material_handle FarTerrainTiles::material( std::uint32_t const Name ) {

    if( auto const found { materials.find( Name ) }; found != materials.end() ) {
        return found->second;
    }
    auto const &names { reader.names() };
    auto const handle { ( Name < names.size() ) && ( false == names[ Name ].empty() ) ? GfxRenderer->Fetch_Material( names[ Name ] ) : null_handle };
    materials.emplace( Name, handle );
    return handle;
}

bool FarTerrainTiles::make( Request const &Request, DrawnTile &Drawn ) {

    auto const entry { reader.find( Request.tile, Request.lod ) };
    if( false == entry.has_value() ) { return false; }
    std::vector<world_cache::chunk> chunks;
    if( auto const reason { reader.read_block( file, *entry, chunks ) }; false == reason.empty() ) {
        ErrorLog( std::format( "Bad height layer: a tile can't be read: {}", reason ) );
        file.clear();
        return false;
    }
    height_layer::Tile tile;
    tile.tile = Request.tile;
    if( auto const found { std::ranges::find_if( chunks, []( world_cache::chunk const &Chunk ) { return Chunk.tag == height_layer::heightsTag; } ) };
        ( found == chunks.end() ) || ( false == height_layer::Decode( *found, tile ) ) ) {
        ErrorLog( "Bad height layer: a tile without its heights" );
        return false;
    }
    release( Drawn );
    Drawn.cells = tile.samples - 1;
    Drawn.spacing = tile.spacing;
    auto const stride { height_layer::DrawStride( Drawn.cells, tile.spacing, Request.distance, detail ) };
    Drawn.stride = stride;

    // the materials on top, blended as the heightmap terrain blends its layers
    std::vector<bool> usable( tile.palette.size(), false );
    for( std::size_t entryindex = 0; entryindex < tile.palette.size(); ++entryindex ) {
        usable[ entryindex ] = ( material( tile.palette[ entryindex ] ) != null_handle );
    }
    auto const paint { height_layer::PaintOf( tile, stride, usable, layerLimit ) };
    if( paint.entries.empty() ) { return true; }
    std::vector<gfx::terrain_layer> layers;
    for( auto const entryindex : paint.entries ) {
        layers.emplace_back( material( tile.palette[ entryindex ] ), 0.f, 0.f );
    }
    auto const corner { tile.Corner() };
    auto const side { height_layer::Side( Request.tile.level() ) };
    // the textures repeat from the corners of the packs of the heightmap, as on the heightmap terrain
    auto const texturebase { heightmap::pack_corner( heightmap::pack_of( heightmap::chunk_at( corner.x, corner.y ) ) ) };
    glm::vec3 const placement { static_cast<float>( corner.x - texturebase.x ), static_cast<float>( corner.y - texturebase.y ), static_cast<float>( side ) };
    Drawn.material = GfxRenderer->Terrain_Material( null_handle, layers, paint.samples, paint.weights.empty() ? nullptr : paint.weights.data(), placement );
    if( Drawn.material == null_handle ) { return true; }

    glm::dvec3 const origin { corner.x + side * 0.5, ( tile.yMin + tile.yMax ) * 0.5, corner.y + side * 0.5 };
    if( banks.empty() ) {
        Drawn.bank = GfxRenderer->Create_Bank();
    }
    else {
        Drawn.bank = banks.back();
        banks.pop_back();
    }
    gfx::userdata_array nouserdata;
    for( auto const &piece : height_layer::Pieces( tile, Request.lod == 0 ? EU07_SECTIONSIZE : 0.0 ) ) {
        height_layer::Mesh mesh;
        height_layer::BuildMesh( tile, stride, piece, height_layer::SkirtDepth( tile, stride, piece ), origin, texturebase, mesh );
        if( mesh.indices.empty() ) { continue; }
        auto const geometry { GfxRenderer->Insert( mesh.indices, mesh.vertices, nouserdata, Drawn.bank, GL_TRIANGLES ) };
        if( geometry.chunk == 0 ) { continue; }
        auto &added { Drawn.pieces.emplace_back() };
        std::tie( added.low, added.high ) = height_layer::Bounds( tile, piece );
        added.centre = ( mesh.low + mesh.high ) * 0.5;
        added.radius = glm::length( mesh.high - mesh.low ) * 0.5;
        std::vector<world_vertex> bounds( 2 );
        bounds[ 0 ].position = mesh.low;
        bounds[ 1 ].position = mesh.high;
        added.shape.make_terrain( Drawn.material, std::move( bounds ), origin );
        added.shape.geometry( geometry );
        // seen as far as the side planes of the view allow (Collect()), not cut off by the far plane of the sections drawn
        added.shape.invalidate_radius();
    }
    return true;
}

void FarTerrainTiles::release( DrawnTile &Drawn ) {

    for( auto const &piece : Drawn.pieces ) {
        GfxRenderer->Erase( piece.shape.data().geometry );
    }
    Drawn.pieces.clear();
    if( Drawn.bank.bank != 0 ) {
        // without its emptied chunks, which would pile up in it as it's used again and again
        GfxRenderer->ClearBank( Drawn.bank );
        banks.push_back( Drawn.bank );
        Drawn.bank = { 0, 0 };
    }
    if( Drawn.material != null_handle ) {
        GfxRenderer->Terrain_Release( Drawn.material );
        Drawn.material = null_handle;
    }
    Drawn.stride = 0;
}

} // namespace scene
