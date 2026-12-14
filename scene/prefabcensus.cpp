/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/prefabcensus.h"

#include "model/vertex.h"
#include "scene/shapeblocks.h"
#include "world/worldlogiccache.h"

#include <algorithm>
#include <bit>
#include <cctype>
#include <cmath>
#include <format>

namespace scene::prefab_census {

namespace {

// the bytes of the models of the summary
constexpr std::uint64_t basicVertexBytes { 48 };
constexpr std::uint64_t compactVertexBytes { 28 };
constexpr std::uint64_t instBytes { 32 };
constexpr std::uint64_t shortIndexVertices { 65536 };

template <typename Value_>
void appendBytes( std::string &Bytes, Value_ const &Value ) {
    auto const raw { std::bit_cast<std::array<char, sizeof( Value_ )>>( Value ) };
    Bytes.append( raw.data(), raw.size() );
}

// the vertices of a node told apart as the compact cache welds them: by their position, normal and texture coordinates
std::uint64_t weldedVertices( std::vector<world_vertex> const &Vertices ) {

    std::vector<std::array<std::uint64_t, 6>> distinct;
    distinct.reserve( Vertices.size() );
    for( auto const &vertex : Vertices ) {
        std::array<std::uint64_t, 6> const bits {
            std::bit_cast<std::uint64_t>( vertex.position.x ),
            std::bit_cast<std::uint64_t>( vertex.position.y ),
            std::bit_cast<std::uint64_t>( vertex.position.z ),
            ( std::uint64_t { std::bit_cast<std::uint32_t>( vertex.normal.x ) } << 32 ) | std::bit_cast<std::uint32_t>( vertex.normal.y ),
            ( std::uint64_t { std::bit_cast<std::uint32_t>( vertex.normal.z ) } << 32 ) | std::bit_cast<std::uint32_t>( vertex.texture.x ),
            std::uint64_t { std::bit_cast<std::uint32_t>( vertex.texture.y ) } };
        distinct.push_back( bits );
    }
    std::ranges::sort( distinct );
    auto const duplicates { std::ranges::unique( distinct ) };
    return static_cast<std::uint64_t>( std::distance( distinct.begin(), duplicates.begin() ) );
}

// the rotation the loader turns the vertices of a shape by: about Z, X, then Y (basic_region::insert())
glm::dmat3 rotationOf( glm::vec3 const &Rotation ) {

    auto const angles { glm::radians( Rotation ) };
    glm::dmat3 rotation { 1.0 };
    for( int axis = 0; axis < 3; ++axis ) {
        glm::dvec3 column { 0.0 };
        column[ axis ] = 1.0;
        column = glm::rotateZ<double>( column, angles.z );
        column = glm::rotateX<double>( column, angles.x );
        column = glm::rotateY<double>( column, angles.y );
        rotation[ axis ] = column;
    }
    return rotation;
}

std::string lowercase( std::string_view const Text ) {

    std::string text { Text };
    std::ranges::transform( text, text.begin(), []( unsigned char const Character ) { return static_cast<char>( std::tolower( Character ) ); } );
    return text;
}

double megabytes( std::uint64_t const Bytes ) {
    return static_cast<double>( Bytes ) / 1e6;
}

} // namespace

std::uint64_t GeometryHash( std::vector<world_vertex> const &Vertices, Look const &Appearance ) {

    std::string bytes;
    appendBytes( bytes, shape_blocks::SourceHash( Vertices, {}, glm::dvec3 { 0.0 } ) );
    appendBytes( bytes, Appearance.material.size() );
    bytes += Appearance.material;
    appendBytes( bytes, Appearance.rangeMinSquared );
    appendBytes( bytes, Appearance.rangeMaxSquared );
    appendBytes( bytes, Appearance.diffuse );
    appendBytes( bytes, Appearance.ambient );
    appendBytes( bytes, Appearance.specular );
    return world_logic_cache::fnv1a( bytes );
}

NodeKey MakeNodeKey( std::uint64_t const Geometry, Placement const &Anchor, Placement const &Node ) {

    auto const toAnchor { glm::transpose( rotationOf( Anchor.rotation ) ) };
    auto const rotation { toAnchor * rotationOf( Node.rotation ) };
    auto const offset { toAnchor * ( Node.offset - Anchor.offset ) };
    NodeKey key;
    key.geometry = Geometry;
    for( int column = 0; column < 3; ++column ) {
        for( int row = 0; row < 3; ++row ) {
            key.placement[ column * 3 + row ] = std::llround( rotation[ column ][ row ] * 1e6 );
        }
        key.placement[ 9 + column ] = std::llround( offset[ column ] * 1e3 );
    }
    return key;
}

std::uint64_t InstanceKey( std::vector<NodeKey> Nodes ) {

    std::ranges::sort( Nodes );
    std::string bytes;
    for( auto const &node : Nodes ) {
        appendBytes( bytes, node.geometry );
        appendBytes( bytes, node.placement );
    }
    return world_logic_cache::fnv1a( bytes );
}

bool InstCarries( Placement const &Where ) {

    auto const &scale { Where.scale };
    auto const &rotation { Where.rotation };
    if( scale.x == scale.y && scale.y == scale.z ) { return true; }
    // a turn about X or Z mixes the axes a scale per axis applied after it stretches
    if( rotation.x != 0.f || rotation.z != 0.f ) { return false; }
    if( scale.x == scale.z ) { return true; }
    // a quarter turn swaps x and z, which a scale per axis in the frame of the model gives swapped
    return std::fmod( rotation.y, 90.f ) == 0.f;
}

void Census::Add( std::uint64_t const Instance, std::string_view const Template, std::vector<world_vertex> const &Vertices, Look const &Appearance, Placement const &Where ) {

    if( Instance != instance ) {
        finishInstance();
        instance = Instance;
        file = lowercase( Template );
        nodes.clear();
        count = {};
        carried = true;
    }
    if( Vertices.empty() ) { return; }
    auto const corners { static_cast<std::uint64_t>( Vertices.size() ) };
    if( Instance == 0 ) {
        totals.otherCorners += corners;
        return;
    }
    auto const geometry { GeometryHash( Vertices, Appearance ) };
    auto const [ entry, added ] { nodeGeometries.try_emplace( geometry ) };
    if( added ) {
        entry->second = { corners, weldedVertices( Vertices ) };
    }
    if( nodes.empty() ) {
        anchor = Where;
    }
    nodes.push_back( MakeNodeKey( geometry, anchor, Where ) );
    count.corners += corners;
    count.welded += entry->second.welded;
    carried = carried && InstCarries( Where );
}

void Census::finishInstance() {

    if( ( instance == 0 ) || nodes.empty() ) { return; }
    auto const key { InstanceKey( nodes ) };
    prefabs.try_emplace( key, count );
    ++totals.instances;
    totals.templateCorners += count.corners;
    totals.compactBytes += count.welded * compactVertexBytes + count.corners * 4;
    if( false == carried ) {
        ++totals.uncarried;
    }
    auto &tally { templates[ file ] };
    ++tally.instances;
    tally.corners += count.corners;
    tally.keys.push_back( key );
    nodes.clear();
}

Summary Census::Summarise( std::size_t const Top ) {

    finishInstance();
    instance = 0;
    auto summary { totals };
    summary.geometries = prefabs.size();
    summary.basicBytes = summary.templateCorners * basicVertexBytes;
    summary.prefabBytes = summary.instances * instBytes;
    for( auto const &[ key, geometry ] : prefabs ) {
        auto const indexBytes { geometry.welded < shortIndexVertices ? std::uint64_t { 2 } : std::uint64_t { 4 } };
        summary.prefabBytes += geometry.welded * compactVertexBytes + geometry.corners * indexBytes;
    }
    std::vector<TemplateCount> all;
    for( auto &[ name, tally ] : templates ) {
        std::ranges::sort( tally.keys );
        auto const duplicates { std::ranges::unique( tally.keys ) };
        tally.keys.erase( duplicates.begin(), duplicates.end() );
        all.push_back( { name, tally.instances, tally.keys.size(), tally.corners } );
    }
    std::ranges::stable_sort( all, std::ranges::greater {}, &TemplateCount::corners );
    all.resize( std::min( all.size(), Top ) );
    summary.top = std::move( all );
    return summary;
}

std::vector<std::string> SummaryLines( Summary const &Counts ) {

    auto const allCorners { Counts.templateCorners + Counts.otherCorners };
    auto const share { allCorners > 0 ? 100.0 * static_cast<double>( Counts.templateCorners ) / static_cast<double>( allCorners ) : 0.0 };
    std::vector<std::string> lines;
    lines.push_back( std::format(
        "Prefab census: {} template instances with triangles, {} distinct geometries; their {} triangle corners are {:.2f} % of the {} of the shapes read",
        Counts.instances, Counts.geometries, Counts.templateCorners, share, allCorners ) );
    std::string largest;
    for( auto const &item : Counts.top ) {
        largest += std::format( "{}{} {} instances in {} geometries with {} corners", largest.empty() ? "" : "; ", item.file, item.instances, item.geometries, item.corners );
    }
    if( false == largest.empty() ) {
        lines.push_back( "Prefab census: the largest templates: " + largest );
    }
    lines.push_back( std::format(
        "Prefab census: the shapes of the template instances take {:.1f} MB as basic_vertex ({} B), {:.1f} MB compact ({} B, 28 B a welded vertex and 4 B an index); "
        "as prefabs, each geometry once and an INST of 32 B for each instance, {:.1f} MB ({} B)",
        megabytes( Counts.basicBytes ), Counts.basicBytes, megabytes( Counts.compactBytes ), Counts.compactBytes, megabytes( Counts.prefabBytes ), Counts.prefabBytes ) );
    lines.push_back( std::format(
        "Prefab census: {} instances lie under a scale an INST of 32 B couldn't carry (sx != sz at an angle off 90 degrees); the loader doesn't scale shapes today, so they draw unscaled",
        Counts.uncarried ) );
    return lines;
}

} // namespace scene::prefab_census
