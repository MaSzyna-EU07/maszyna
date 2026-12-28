/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <span>

#include <glm/gtc/type_ptr.hpp>

#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/globalgraphics.h"
#include "world/Track.h"
#include "world/TrackRails.h"
#include "world/worldview.h"

// the rail joints of the tracks as they're drawn, see world/RailJoints.h

namespace {

// how far from the camera the joints get their meshes, m. farther on, what is cut out of the rails is too little to see
double constexpr joint_range { 120.0 };
// the tracks are looked for by where their middle is
double constexpr track_reach { 600.0 };
// between the updates, s, and the time an update has for making the meshes, ms
double constexpr update_interval { 0.1 };
double constexpr update_budget { 1.0 };
// a mesh is made anew once its gap is off by this, m
double constexpr gap_step { 0.00025 };
// the counts of the vertices are rounded up to it, so that joints of rails alike share the chunks
std::size_t constexpr size_step { 96 };

// the chunks the meshes go into: as the camera goes on, those of the joints left behind are taken for the ones ahead, with no
// change of the buffers of their bank
struct mesh_pool {
    struct chunk {
        gfx::geometry_handle handle;
        std::size_t size { 0 };
        bool used { false };
    };
    gfx::geometrybank_handle bank;
    std::vector<chunk> chunks;
    unsigned int stamp { 1 };
    std::chrono::steady_clock::time_point updated;

    // puts the mesh into the chunk of the slot, or into a free one of its size, or a new one. returns: the slot, 0 for none
    std::size_t put( gfx::vertex_array &Vertices, std::size_t Slot );
};

mesh_pool &shared_meshes() {

    static mesh_pool pool;
    return pool;
}

std::size_t mesh_pool::put( gfx::vertex_array &Vertices, std::size_t Slot ) {

    auto const size { Vertices.size() };
    gfx::userdata_array userdata;
    if( Slot != 0 && chunks[ Slot - 1 ].size != size ) {
        chunks[ Slot - 1 ].used = false;
        Slot = 0;
    }
    if( Slot == 0 ) {
        auto const found { std::ranges::find_if( chunks, [ size ]( chunk const &Chunk ) { return false == Chunk.used && Chunk.size == size; } ) };
        if( found == chunks.end() ) {
            if( bank == null_handle ) {
                bank = GfxRenderer->Create_Bank();
            }
            auto const handle { world_geometry::insert_in_world( Vertices, userdata, bank, GL_TRIANGLES ) };
            if( handle == null_handle ) {
                return 0;
            }
            chunks.emplace_back( chunk { handle, size, true } );
            return chunks.size();
        }
        found->used = true;
        Slot = static_cast<std::size_t>( std::distance( chunks.begin(), found ) ) + 1;
    }
    world_geometry::replace_in_world( Vertices, userdata, chunks[ Slot - 1 ].handle, GL_TRIANGLES );
    return Slot;
}

// the model of a fishplate with its bolts, one side of the rail (rail_joints::add_fishplates()), drawn with the texture of the rail.
// the plain ones of the code go in its place where the data doesn't have it
constexpr char const *fishplate_model { "tory/elementy/lubek_60e1_sruby" };

struct fishplate {
    gfx::vertex_array triangles;
    bool looked { false };

    // looks for the model once
    void load();
};

fishplate &shared_fishplate() {

    static fishplate plate;
    return plate;
}

void fishplate::load() {

    if( looked ) {
        return;
    }
    looked = true;
    auto const *model { TModelsManager::GetModel( fishplate_model, false, false ) };
    if( model == nullptr || model->Root == nullptr || model->Root->m_geometry.handle == null_handle ) {
        return;
    }
    auto *submodel { model->Root };
    glm::mat4 transform { 1.f };
    if( ( submodel->iFlags & 0xC000 ) && submodel->GetMatrix() != nullptr ) {
        transform = glm::make_mat4( submodel->GetMatrix()->readArray() );
    }
    auto const &vertices { GfxRenderer->Vertices( submodel->m_geometry.handle ) };
    auto const &indices { GfxRenderer->Indices( submodel->m_geometry.handle ) };
    auto const count { indices.empty() ? vertices.size() : indices.size() };
    for( std::size_t i = 0; i < count - count % 3; ++i ) {
        auto const &vertex { vertices[ indices.empty() ? i : indices[ i ] ] };
        triangles.emplace_back(
            glm::vec3 { transform * glm::vec4 { vertex.position, 1.f } },
            glm::normalize( glm::mat3 { transform } * vertex.normal ),
            vertex.texture );
    }
}

// filled up with its last triangle over again
void round_up( gfx::vertex_array &Triangles ) {

    while( Triangles.size() >= 3 && Triangles.size() % size_step != 0 ) {
        Triangles.push_back( Triangles[ Triangles.size() - 3 ] );
    }
}

// the switch joined with its start has a blade beginning by the joint, where a fishplate would lie: one laid from the very start of the
// switch, with no stretch of plain rail before its tip
bool blades_at_start( TTrack const *Switch, int const Joinedend ) {

    if( Switch == nullptr || Switch->eType != tt_Switch || ( Joinedend & 1 ) != 0 ) {
        return false;
    }
    return std::ranges::any_of( std::array { 0, 1 }, [ Switch ]( int const Path ) {
        auto const &blade { Switch->blade( Path ) };
        return false == blade.valid || blade.tip < rail_joints::half_plate; } );
}

} // namespace

bool TTrack::has_rail_joints() const {

    return Global.gfx_rail_joints
        && eType == tt_Normal && iCategoryFlag == 1
        && false == m_cwr.declared
        && rail_joints::jointed( fSoundDistance );
}

double TTrack::joint_clatter() const {

    return has_rail_joints() || has_switch_joints() ? rail_joints::clatter( rail_joints::gap( fSoundDistance, track_buckle::rail_temperature_now() ) ) : 1.0;
}

bool TTrack::has_switch_joints() const {

    return Global.gfx_rail_joints && eType == tt_Switch && iCategoryFlag == 1 && SwitchExtension != nullptr && rail_joints::jointed( fSoundDistance );
}

SwitchJoint TTrack::joint_of_switch( double const Distance, int const Path ) const {

    auto const nearer = []( SwitchJoint const &Left, SwitchJoint const &Right ) {
        if( Left.track == nullptr || Right.track == nullptr ) {
            return Left.track != nullptr ? Left : Right;
        }
        return std::abs( Left.at ) <= std::abs( Right.at ) ? Left : Right; };
    auto const joined = []( TTrack const *Track, int const End, double const At ) {
        if( Track == nullptr || false == Track->has_switch_joints() ) {
            return SwitchJoint {};
        }
        auto const atend { ( End & 1 ) != 0 };
        return SwitchJoint { Track, atend ? End : 0, At, atend && Track->DoubleSlip() }; };
    if( eType == tt_Switch && SwitchExtension != nullptr ) {
        auto const path { Path == 1 ? 1 : 0 };
        if( false == has_switch_joints() ) {
            // none of its own, but those of the switches joined directly to it are there
            auto const &own { *SwitchExtension };
            return nearer(
                joined( own.pPrevs[ path ], own.iPrevDirection[ path ], -Distance ),
                joined( own.pNexts[ path ], own.iNextDirection[ path ], Distance - own.Segments[ path ]->GetLength() ) );
        }
        SwitchJoint const heel { this, 4 + path, Distance - track_rails::blade_length( *this, path ) };
        return nearer( nearer( { this, 0, Distance }, heel ), { this, 1 + 2 * path, SwitchExtension->Segments[ path ]->GetLength() - Distance, DoubleSlip() } );
    }
    if( eType != tt_Normal ) {
        return {};
    }
    return nearer( joined( trPrev, iPrevDirection, -Distance ), joined( trNext, iNextDirection, Distance - Length() ) );
}

void TTrack::cut_switch_joints( gfx::vertex_array &Strip, std::size_t const Ring, double const Texturelength, double const From, int const Path, int const Side ) {

    // what fills the cut is drawn with texture 1
    if( false == has_switch_joints() || m_material1 == null_handle || false == rail_joints::plate_fits( rail_outline( Ring ) ) ) {
        return;
    }
    auto const heel { track_rails::blade_length( *this, Path ) };
    std::vector<double> joints;
    if( From > 0.0 ) {
        joints.push_back( heel );
    }
    // the next ones, short of the joint at the end of the switch
    auto const last { SwitchExtension->Segments[ Path ]->GetLength() - 2.0 * rail_joints::half_plate };
    auto next { heel + fSoundDistance };
    while( next < last ) {
        joints.push_back( next );
        next += fSoundDistance;
    }
    for( auto &site : rail_joints::cut( Strip, Ring, Texturelength, From, joints ) ) {
        auto const place { m_origin + glm::dvec3 { world_geometry::offset_to_world( site.ring.front().position ) } };
        m_joints.emplace_back( laid_joint { std::move( site ), Side < 0, place, 0, 0.0 } );
    }
}

void TTrack::cut_rail_joints( gfx::vertex_array &Strip, std::size_t const Ring, double const Texturelength, double const From, int const Side ) {

    if( false == has_rail_joints() || joint_phase( 0.0 ) < 0.0 || false == rail_joints::plate_fits( rail_outline( Ring ) ) ) {
        return;
    }
    auto const length { Length() };
    auto joints { rail_joints::places( m_railrun.origin, m_railrun.way, length, fSoundDistance ) };
    auto const bladesbefore { blades_at_start( trPrev, iPrevDirection ) };
    auto const bladesafter { blades_at_start( trNext, iNextDirection ) };
    // one always lies at an end of a switch with a clatter, in place of any too near to it, but none inside of a double slip
    for( auto const end : { 0.0, length } ) {
        if( auto const joint { joint_of_switch( end ) }; joint.track != nullptr && joint.at == 0.0 ) {
            std::erase_if( joints, [ end ]( double const Distance ) { return std::abs( Distance - end ) < 2.0 * rail_joints::half_plate; } );
            if( false == joint.solid ) {
                joints.push_back( end );
            }
        }
    }
    // none in the blade of a switch running on into the track, at an end with no rail past it, nor where its fishplates would lie over the
    // tip of a blade
    std::erase_if( joints, [ this, From, length, bladesbefore, bladesafter ]( double const Distance ) {
        return ( From > 0.0 && Distance < From + rail_joints::half_plate )
            || ( ( trPrev == nullptr || bladesbefore ) && Distance < rail_joints::half_plate )
            || ( ( trNext == nullptr || bladesafter ) && Distance > length - rail_joints::half_plate ); } );
    std::ranges::sort( joints );
    for( auto &site : rail_joints::cut( Strip, Ring, Texturelength, From, joints ) ) {
        auto const place { m_origin + glm::dvec3 { world_geometry::offset_to_world( site.ring.front().position ) } };
        m_joints.emplace_back( laid_joint { std::move( site ), Side < 0, place, 0, 0.0 } );
    }
}

gfx::vertex_array TTrack::joint_mesh( laid_joint const &Joint, double const Gap ) const {

    auto const ring { Joint.site.ring.size() };
    gfx::vertex_array triangles;
    for( auto const after : { false, true } ) {
        auto const end { rail_joints::rail_end( Joint.site, Gap, after ) };
        rail_joints::add_strip( end, ring, triangles );
        // the face of the rail in the gap. it's lit from below, for the sun doesn't get into a gap the shadows are too coarse for
        auto const face { triangles.size() };
        track_rails::cap_loft( end, ring, after, false == after, triangles );
        for( auto &vertex : std::span { triangles }.subspan( face ) ) {
            vertex.normal = { 0.f, -1.f, 0.f };
        }
    }
    if( auto const &plate { shared_fishplate().triangles }; plate.empty() ) {
        rail_joints::add_fishplates( Joint.site, rail_outline( ring ), Joint.mirrored, triangles );
    }
    else {
        rail_joints::add_fishplates( Joint.site, rail_outline( ring ), Joint.mirrored, plate, triangles );
    }
    round_up( triangles );
    return triangles;
}

std::vector<glm::vec2> TTrack::rail_outline( std::size_t const Points ) const {

    auto const &profile { track_rail_profile( m_profile1.second ) };
    std::vector<glm::vec2> outline;
    for( std::size_t i = 0; i < Points && i < profile.size(); ++i ) {
        outline.emplace_back( profile[ i ].position );
    }
    return outline;
}

bool TTrack::has_joint_geometry() const {

    return false == GeometryJoints.empty() && m_jointstamp == shared_meshes().stamp;
}

// an update of the meshes of the joints around the camera
struct TTrack::joint_updater {
    struct near_joint {
        double distance;
        TTrack *track;
        laid_joint *joint;
    };
    mesh_pool &pool;
    glm::dvec3 camera;
    std::vector<near_joint> joints;
    std::vector<TTrack *> tracks;

    // the joints of the track in range, those with a mesh keeping it. the meshes of a track left out of the last update are taken
    void gather( TTrack &Track ) {
        if( Track.m_joints.empty() || glm::length( Track.location() - camera ) > joint_range + Track.radius() ) {
            return;
        }
        auto const kept { Track.m_jointstamp + 1 == pool.stamp };
        Track.m_jointstamp = pool.stamp;
        tracks.push_back( &Track );
        for( auto &joint : Track.m_joints ) {
            auto const distance { glm::length( joint.place - camera ) };
            if( false == kept || distance > joint_range ) {
                joint.slot = 0;
            }
            if( distance > joint_range ) {
                continue;
            }
            if( joint.slot != 0 ) {
                pool.chunks[ joint.slot - 1 ].used = true;
            }
            joints.emplace_back( near_joint { distance, &Track, &joint } );
        }
    }
    void make( double const Temperature ) {
        std::ranges::sort( joints, {}, &near_joint::distance );
        auto const start { std::chrono::steady_clock::now() };
        for( auto const &[ distance, track, joint ] : joints ) {
            auto const gap { rail_joints::gap( track->fSoundDistance, Temperature ) };
            if( joint->slot != 0 && std::abs( joint->gap - gap ) < gap_step ) {
                continue;
            }
            world_geometry::view_scope const view { track->m_origin };
            auto mesh { track->joint_mesh( *joint, gap ) };
            joint->slot = pool.put( mesh, joint->slot );
            joint->gap = gap;
            if( std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - start ).count() > update_budget ) {
                break;
            }
        }
        for( auto *track : tracks ) {
            track->GeometryJoints.clear();
            for( auto const &joint : track->m_joints ) {
                if( joint.slot != 0 ) {
                    track->GeometryJoints.push_back( pool.chunks[ joint.slot - 1 ].handle );
                }
            }
        }
    }
};

void TTrack::update_rail_joints( glm::dvec3 const &Camera ) {

    if( false == Global.gfx_rail_joints || simulation::Region == nullptr ) {
        return;
    }
    auto &pool { shared_meshes() };
    auto const now { std::chrono::steady_clock::now() };
    if( std::chrono::duration<double>( now - pool.updated ).count() < update_interval ) {
        return;
    }
    pool.updated = now;
    ++pool.stamp;
    for( auto &chunk : pool.chunks ) {
        chunk.used = false;
    }
    joint_updater updater { pool, Camera, {}, {} };
    std::vector<scene::basic_section *> sections;
    simulation::Region->sections( Camera, static_cast<float>( track_reach ), sections );
    for( auto const *section : sections ) {
        for( auto const &cell : section->m_cells ) {
            for( auto *track : cell.paths() ) {
                updater.gather( *track );
            }
        }
    }
    if( updater.tracks.empty() ) {
        return;
    }
    shared_fishplate().load();
    updater.make( track_buckle::rail_temperature_now() );
}
