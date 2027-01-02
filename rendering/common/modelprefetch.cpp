/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/modelprefetch.h"

#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/common/modeltextures.h"
#include "world/Track.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/globalgraphics.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace gfx {

namespace {

// the way the data has to arrive from, before the model is drawn (m)
constexpr double prefetch_margin { 500.0 };
// the cells gone through at a frame
constexpr std::size_t cells_per_frame { 32 };
constexpr std::size_t cells_per_section { ( scene::EU07_SECTIONSIZE / scene::EU07_CELLSIZE ) * ( scene::EU07_SECTIONSIZE / scene::EU07_CELLSIZE ) };

// what the instance will need when it's drawn from within the margin: the geometry of a streamed model, asked for by its distance, and
// with Textures its textures, asked for every while so that they stay (texture_bank::mark_as_needed())
bool prefetch_instance( TAnimModel &Instance, glm::dvec3 const &Camera, double const Drawrange, bool const Textures, double const Speed ) {

    auto const *model { Instance.Model() };
    if( ( model == nullptr ) || ( false == Instance.visible() ) ) { return false; }
    // as far as the walk of the scene draws it (scene_walk::Render( TAnimModel * )), and the margin
    auto const reach { std::min( std::sqrt( Instance.m_rangesquaredmax * Global.fDistanceFactor ), Drawrange ) + prefetch_margin };
    auto const distance { glm::length( Instance.location() - Camera ) };
    if( distance > reach ) { return false; }
    if( model->streamed() ) {
        GfxRenderer->Touch_Bank( model->m_geometrybank, static_cast<float>( distance ) );
    }
    auto const gap { std::max( distance - Instance.radius(), 0.0 ) };
    // the camera comes closer by a quarter of the way at most until the instance is asked about again, and by what it goes while the
    // textures are read
    auto const interval { std::chrono::seconds { std::clamp( static_cast<int>( 0.25 * gap / std::max( Speed, 10.0 ) ), 1, static_cast<int>( texture_bank::needed_interval.count() ) ) } };
    if( ( false == Textures ) || ( false == textures_due( Instance, interval ) ) ) { return false; }
    if( false == GfxRenderer->Prefetch_Textures( Instance, Camera, Speed * static_cast<double>( interval.count() ) + 1.5 * Speed ) ) {
        // again the next time the cell is gone through
        Instance.textures_prefetched( 0 );
    }
    return true;
}

// the textures of the shapes and the tracks of the cell read ahead, as the opengl renderer has them read
// (Update_Texture_Prefetch()); asked for each time the cell is gone through, which costs nothing for the data read already
void prefetch_scenery( scene::basic_cell const &Cell, glm::dvec3 const &Camera ) {

    for( auto const *list : { &Cell.m_shapesopaque, &Cell.m_shapestranslucent } ) {
        for( auto const &shape : *list ) {
            GfxRenderer->Prefetch_Material( shape.data().material, Camera );
        }
    }
    for( auto const *track : Cell.m_paths ) {
        GfxRenderer->Prefetch_Material( track->m_material1, Camera );
        GfxRenderer->Prefetch_Material( track->m_material2, Camera );
        GfxRenderer->Prefetch_Material( track->m_sleeper_skin, Camera );
        if( track->SwitchExtension != nullptr ) {
            GfxRenderer->Prefetch_Material( track->SwitchExtension->m_material3, Camera );
        }
    }
}

// returns: the instances whose textures were asked for
std::uint64_t prefetch_instances( scene::basic_cell::instance_sequence const &Instances, glm::dvec3 const &Camera, double const Drawrange, bool const Textures, double const Speed ) {

    std::uint64_t textures { 0 };
    for( auto *instance : Instances ) {
        if( ( instance != nullptr ) && prefetch_instance( *instance, Camera, Drawrange, Textures, Speed ) ) {
            ++textures;
        }
    }
    return textures;
}

} // namespace

model_prefetch &
model_prefetch::instance() {

    static model_prefetch prefetch;
    return prefetch;
}

void
model_prefetch::update( glm::dvec3 const &Camera, bool const Whole ) {

    auto const *region { simulation::Region };
    if( region == nullptr ) { return; }
    auto const start { std::chrono::steady_clock::now() };
    if( auto const passed { std::chrono::duration<double>( start - m_time ).count() }; passed > 0.25 ) {
        // a jump isn't a speed
        auto constexpr fastest { 100.0 };
        auto const speed { glm::length( Camera - m_camera ) / passed };
        m_speed = ( speed > 10.0 * fastest ? 0.0 : std::min( speed, fastest ) );
        m_camera = Camera;
        m_time = start;
    }
    // as far as the walk draws anything (scene_walk::Render( TAnimModel * )): the draw range and the 250 m it adds
    auto const drawrange { static_cast<double>( Global.BaseDrawRange ) * Global.fDistanceFactor + 250.0 };
    auto const prefetchRange { drawrange + prefetch_margin };
    region->sections( Camera, static_cast<float>( prefetchRange ), m_sections );
    auto const cellcount { m_sections.size() * cells_per_section };
    if( cellcount == 0 ) { return; }
    auto const steps { Whole ? cellcount : std::min( cells_per_frame, cellcount ) };
    auto const textures { GfxRenderer->Prefetches_Textures() };
    for( std::size_t step = 0; step < steps; ++step, ++m_cursor ) {
        auto const index { m_cursor % cellcount };
        auto *section { m_sections[ index / cells_per_section ] };
        if( section == nullptr ) { continue; }
        if( textures && ( index % cells_per_section == 0 ) && ( glm::length( section->m_area.center - Camera ) - section->m_area.radius <= prefetchRange ) ) {
            // the shapes of the section, the terrain
            for( auto const &shape : section->m_shapes ) {
                GfxRenderer->Prefetch_Material( shape.data().material, Camera );
            }
        }
        auto const &cell { section->m_cells[ index % cells_per_section ] };
        if( ( false == cell.m_active ) || ( glm::length( cell.m_area.center - Camera ) - cell.m_area.radius > prefetchRange ) ) { continue; }
        if( textures ) {
            prefetch_scenery( cell, Camera );
        }
        m_timing.textures += prefetch_instances( cell.m_instancesopaque, Camera, drawrange, textures, m_speed );
        m_timing.textures += prefetch_instances( cell.m_instancetranslucent, Camera, drawrange, textures, m_speed );
    }
    auto const spent { std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - start ).count() };
    ++m_timing.passes;
    m_timing.total += spent;
    m_timing.longest = std::max( m_timing.longest, spent );
}

model_prefetch::timing
model_prefetch::take_timing() {

    auto const result { m_timing };
    m_timing = {};
    return result;
}

} // namespace gfx
