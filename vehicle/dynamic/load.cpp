/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak, Maciej Czapkiewicz and others

*/

// the load of a vehicle, its exchange at the stops, how it shows

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "vehicle/lightsprogrammer.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "rendering/lightarray.h"
#include "vehicle/Camera.h"
#include "vehicle/Train.h"
#include "vehicle/odometer.h"
#include "vehicle/pulleemode.h"
#include "vehicle/Driver.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <random>
#include <iterator>
#include <numbers>
#include <optional>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "utilities/workerpool.h"
#include "utilities/Logs.h"
#include "utilities/glmHelpers.h"
#include "Console/Console.h"
#include "world/Traction.h"
#include "audio/sound.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "vehicle/doorwings.h"
#include "rendering/renderer.h"
#include "editor/editorTerrainStreamer.hpp"
#include "application/uitranscripts.h"
#include "input/messaging.h"
#include "application/application.h"
#include "vehicle/dynamic/internal.h"
#include "vehicle/continuousload.h"
#include <memory>
#include <mutex>


// initiates load change by specified amounts, with a platform on specified side
void TDynamicObject::LoadExchange( int const Disembark, int const Embark, int const Platforms ) {
    if( Platforms == 0 ) { return; } // edge case, if there's no accessible platforms discard the request

    m_exchange.unload_count += static_cast<float>( Disembark );
    m_exchange.load_count += static_cast<float>( Embark );
    m_exchange.platforms = Platforms;
    m_exchange.time = 0.0;
}

// calculates time needed to complete current load change
float TDynamicObject::LoadExchangeTime( int const Platforms ) {

    m_exchange.platforms = Platforms;
    return LoadExchangeTime();
}

float TDynamicObject::LoadExchangeTime() const {

    if( m_exchange.unload_count < 0.01 && m_exchange.load_count < 0.01 ) { return 0.f; }

    auto const baseexchangetime { m_exchange.unload_count / physics->UnLoadSpeed + m_exchange.load_count / physics->LoadSpeed };
    auto const nominalexchangespeedfactor { ( m_exchange.platforms == 3 ? 2.f : 1.f ) };
    auto const actualexchangespeedfactor { LoadExchangeSpeed() };

    return baseexchangetime / ( actualexchangespeedfactor > 0.f ? actualexchangespeedfactor : nominalexchangespeedfactor );
}

// calculates current load exchange rate
float TDynamicObject::LoadExchangeSpeed() const {
    // platforms (1:left, 2:right, 3:both)
    // with exchange performed on both sides waiting times are halved
    auto exchangespeedfactor { 0.f };
    auto const lewe { DirectionGet() > 0 ? 1 : 2 };
    auto const prawe { 3 - lewe };
    if( m_exchange.platforms & lewe ) {
        exchangespeedfactor += physics->Doors.instances[VehicleSide::left].is_open ? 1.f : 0.f;
    }
    if( m_exchange.platforms & prawe ) {
        exchangespeedfactor += physics->Doors.instances[VehicleSide::right].is_open ? 1.f : 0.f;
    }

    return exchangespeedfactor;
}

namespace {

// the exchange isn't performed at optimal rate, or at all. try to open viable vehicle doors to speed it up
void
openDoorsForExchange( physics::Vehicle &vehicle, TDynamicObject::exchange_data const &exchange, int const direction ) {

    using enum VehicleSide;
    auto const lewe { direction > 0 ? 1 : 2 };
    auto const prawe { 3 - lewe };
    if( exchange.platforms & lewe
     && false == (vehicle.Doors.instances[left].is_open || vehicle.Doors.instances[left].is_opening) ) {
        // try to open left door
        vehicle.OperateDoors( left, true, range_t::local );
    }
    if( exchange.platforms & prawe
     && false == (vehicle.Doors.instances[right].is_open || vehicle.Doors.instances[right].is_opening) ) {
        // try to open right door
        vehicle.OperateDoors( right, true, range_t::local );
    }
}

// the load taken off and then put on the vehicle, a step for each whole second of the exchange
void
exchangeLoad( TDynamicObject &vehicle, TDynamicObject::exchange_data &exchange, float const exchangespeed ) {

    while( exchange.unload_count > 0.01
        && exchange.time >= 1.0 ) {

        exchange.time = static_cast<float>( exchange.time - 1.0 );
        auto const exchangesize = std::min( exchange.unload_count, vehicle.physics->UnLoadSpeed * exchangespeed );
        exchange.unload_count -= exchangesize;
        vehicle.physics->UnloadStep( exchangesize );
        vehicle.update_load_visibility();
    }
    if( exchange.unload_count < 0.01 ) {
        // finish any potential unloading operation before adding new load
        // don't load more than can fit
        exchange.load_count = std::min( exchange.load_count, vehicle.physics->MaxLoad() - vehicle.physics->LoadAmount() );
        while( exchange.load_count > 0.01
            && exchange.time >= 1.0 ) {

            exchange.time = static_cast<float>( exchange.time - 1.0 );
            auto const exchangesize = std::min( exchange.load_count, vehicle.physics->LoadSpeed * exchangespeed );
            exchange.load_count -= exchangesize;
            vehicle.physics->LoadStep( exchangesize );
            vehicle.update_load_visibility();
        }
    }
}

// if the exchange is completed (or canceled) close the door, if applicable
void
closeDoorsAfterExchange( physics::Vehicle &vehicle ) {
    using enum control_t;

    if( ( vehicle.Doors.close_control == passenger
       || vehicle.Doors.close_control == mixed )
     && ( vehicle.Vel > 2.0
       || Random() < (
              // remotely controlled door are more likely to be left open
              vehicle.Doors.close_control == passenger ? 0.75 : 0.50) ) ) {

        vehicle.OperateDoors( VehicleSide::left, false, range_t::local );
        vehicle.OperateDoors( VehicleSide::right, false, range_t::local );
    }
}

} // namespace

// update state of load exchange operation
void TDynamicObject::update_exchange( double const Deltatime ) {

    // TODO: move offset calculation after initial check, when the loading system is all unified
    update_load_offset();

    if( m_exchange.unload_count < 0.01 && m_exchange.load_count < 0.01 ) { return; }

    if( physics->Vel < 2.0 ) {

        auto const exchangespeed { LoadExchangeSpeed() };

        if( exchangespeed < ( m_exchange.platforms == 3 ? 2.f : 1.f ) ) {
            openDoorsForExchange( *physics, m_exchange, DirectionGet() );
        }

        if( exchangespeed > 0.f ) {

            m_exchange.time = static_cast<float>( m_exchange.time + Deltatime );
            exchangeLoad( *this, m_exchange, exchangespeed );
        }
    }

    if( physics->Vel > 2.0 ) {
        // if the vehicle moves too fast cancel the exchange
        m_exchange.unload_count = 0;
        m_exchange.load_count = 0;
    }

    if( m_exchange.unload_count < 0.01
     && m_exchange.load_count < 0.01 ) {

        physics->FinishLoadExchange();
        closeDoorsAfterExchange( *physics );
        // if the vehicle was emptied potentially switch load visualization model
        if( physics->LoadAmount() == 0 ) {
            physics->AssignLoad( "" );
        }
    }
}

void TDynamicObject::LoadUpdate() {

    physics->AcknowledgeLoadExchange(); // po zakończeniu będzie równe zero
    // przeładowanie modelu ładunku
    // whether we succeed or not don't try more than once
    if( physics->TakeLoadTypeChange() ) {
        // bieżąca ścieżka do tekstur to dynamic/...
        Global.asCurrentTexturePath = asBaseDir;
        mdLoad = LoadMMediaFile_mdload( physics->LoadType.name );
        // TODO: discern from vehicle component which merely uses vehicle directory and has no animations, so it can be initialized outright
        // and actual vehicles which get their initialization after their animations are set up
        if( mdLoad != nullptr ) {
            mdLoad->Init();
        }
        // update bindings between lowpoly sections and potential load chunks placed inside them
        update_load_sections();
        // z powrotem defaultowa sciezka do tekstur
        Global.asCurrentTexturePath = std::string( paths::textures );
    }
}

void
TDynamicObject::update_load_sections() {

    SectionLoadOrder.clear();

    for( auto &section : Sections ) {

        section.load = GetSubmodelFromName( mdLoad,  section.compartment->pName );

        if( section.load != nullptr ) {
            // create entry for each load model chunk assigned to the section
            // TBD, TODO: store also pointer to chunk submodel and control its visibility more directly, instead of per-section visibility flag?
            auto loadchunkcount { section.load->count_children() };
            while( loadchunkcount-- ) {
                SectionLoadOrder.push_back( &section );
            }
            // HACK: disable automatic self-illumination threshold, at least until 3d model update
            if( physics->CompartmentLights.start_type == start_t::manual ) {
                section.load->SetSelfIllum( 2.0f, true, false );
            }
        }
    }
    shuffle_load_order();
    // the pieces of a load lying on more than one wagon
    ContinuousLoadPieces.clear();
    ContinuousLoadFarPieces.clear();
    if( mdLoad != nullptr ) {
        for( TSubModel *piece { nullptr }; ( piece = mdLoad->GetFromName( continuous_load::piece_name( ContinuousLoadPieces.size() ) ) ) != nullptr; ) {
            ContinuousLoadFarPieces.push_back( mdLoad->GetFromName( continuous_load::far_piece_name( ContinuousLoadPieces.size() ) ) );
            ContinuousLoadPieces.push_back( piece );
        }
    }
}

namespace {

// the neighbour at the end given, when coupled and carrying the same load lying on more than one wagon
TDynamicObject *continuous_load_neighbour( TDynamicObject const &Vehicle, VehicleEnd const End ) {
    auto *neighbour { End == VehicleEnd::front ? Vehicle.PrevConnected() : Vehicle.NextConnected() };
    if( neighbour == nullptr
     || neighbour->ContinuousLoadPieces.empty()
     || false == Vehicle.physics->Couplers[ End ].CouplingFlag.HasAll( Coupling::coupler )
     || neighbour->physics->LoadType.name != Vehicle.physics->LoadType.name ) {
        return nullptr;
    }
    return neighbour;
}

// the pieces laid out on a row, kept till the row moves: each wagon of the row asks for them, in each pass drawn
struct laid_out_row {
    std::vector<continuous_load::wagon> wagons;
    continuous_load::settings settings;
    std::shared_ptr<std::vector<continuous_load::piece> const> pieces;
};
std::mutex continuous_load_mutex;
std::unordered_map<TDynamicObject const *, laid_out_row> continuous_load_rows;

// shared, not copied: every wagon of the row asks in every pass
std::shared_ptr<std::vector<continuous_load::piece> const>
laid_out( TDynamicObject const *Head, std::vector<continuous_load::wagon> const &Wagons, continuous_load::settings const &Settings ) {

    std::scoped_lock lock { continuous_load_mutex };
    if( continuous_load_rows.size() > 1024 && false == continuous_load_rows.contains( Head ) ) {
        // rows of vehicles long gone
        continuous_load_rows.clear();
    }
    auto &row { continuous_load_rows[ Head ] };
    if( row.pieces == nullptr || row.wagons != Wagons || row.settings != Settings ) {
        row.wagons = Wagons;
        row.settings = Settings;
        row.pieces = std::make_shared<std::vector<continuous_load::piece> const>( continuous_load::lay_out( Wagons, Settings ) );
    }
    return row.pieces;
}

} // namespace

std::vector<TDynamicObject *>
TDynamicObject::continuous_load_row() {

    std::vector<TDynamicObject *> row;
    if( ContinuousLoadPieces.empty() ) { return row; }

    auto const walk = [ this ]( VehicleEnd const End ) {
        std::vector<TDynamicObject *> side;
        TDynamicObject const *previous { this };
        auto *current { continuous_load_neighbour( *this, End ) };
        while( current != nullptr && current != this && side.size() < 1000 ) {
            side.push_back( current );
            // the way on is the end of the neighbour not facing back, whichever way it is turned
            auto *front { continuous_load_neighbour( *current, VehicleEnd::front ) };
            auto *next { front != previous ? front : continuous_load_neighbour( *current, VehicleEnd::rear ) };
            previous = current;
            current = next;
        }
        return side;
    };
    auto const ahead { walk( VehicleEnd::front ) };
    auto const behind { walk( VehicleEnd::rear ) };
    row.assign( ahead.rbegin(), ahead.rend() );
    row.push_back( this );
    row.insert( row.end(), behind.begin(), behind.end() );
    // the same order whichever wagon of the row asks
    if( std::less<TDynamicObject const *>{}( row.back(), row.front() ) ) {
        std::ranges::reverse( row );
    }
    return row;
}

void
TDynamicObject::update_continuous_load() {

    if( ContinuousLoadPieces.empty() ) { return; }

    auto const row { continuous_load_row() };
    std::vector<continuous_load::wagon> wagons;
    wagons.reserve( row.size() );
    for( auto const *vehicle : row ) {
        continuous_load::wagon wagon;
        wagon.centre = vehicle->vPosition;
        wagon.front = vehicle->vFront;
        wagon.up = vehicle->vUp;
        wagon.length = vehicle->physics->Dim.L;
        wagon.support = (
            vehicle->physics->BDist() > 0.0 ?
                0.5 * vehicle->physics->BDist() :
                0.35 * wagon.length );
        wagons.push_back( wagon );
    }
    continuous_load::settings settings;
    settings.bundle_length = continuous_load::bundle_length_of( physics->LoadType.name );
    // the bundles of rails reach up to 1.8 m above the line the load is laid along (the wagon floor and three layers),
    // a metre to either side
    settings.reach = 2.0;
    auto const pieces { laid_out( row.front(), wagons, settings ) };
    auto const self { static_cast<std::size_t>( std::ranges::find( row, this ) - row.begin() ) };
    // the space of the load model: the vehicle's, raised by the load offset
    glm::dmat4 const tomodel {
        glm::translate( glm::dmat4 { 1.0 }, glm::dvec3 { 0.0, -LoadOffset, 0.0 } )
      * glm::inverse( mMatrix )
      * glm::translate( glm::dmat4 { 1.0 }, -vPosition ) };

    std::size_t used { 0 };
    for( auto const &piece : *pieces ) {
        if( piece.wagon != self ) { continue; }
        if( used >= ContinuousLoadPieces.size() ) {
            // the load model has too few pieces for the wagon
            break;
        }
        // a piece shows the ends of its rails at its start only: the next piece covers its end. The last piece of a
        // bundle is laid the other way round, its start at the end of the bundle
        auto const reversed { piece.last && false == piece.first };
        auto const start { glm::dvec3 { tomodel * glm::dvec4 { reversed ? piece.end : piece.start, 1.0 } } };
        auto const end { glm::dvec3 { tomodel * glm::dvec4 { reversed ? piece.start : piece.end, 1.0 } } };
        auto const along { end - start };
        if( glm::length2( along ) < 1e-8 ) { continue; }
        auto const forward { glm::normalize( along ) };
        auto const up { glm::dvec3 { tomodel * glm::dvec4 { piece.up, 0.0 } } };
        auto const upright { glm::normalize( up - forward * glm::dot( up, forward ) ) };
        auto const side { glm::cross( upright, forward ) };
        // the piece runs along +z from its origin: stretched to reach from start to end
        glm::dmat4 const placement {
            glm::dvec4 { side, 0.0 },
            glm::dvec4 { upright, 0.0 },
            glm::dvec4 { along / settings.piece_length, 0.0 },
            glm::dvec4 { start, 1.0 } };
        for( auto *submodel : { ContinuousLoadPieces[ used ], ContinuousLoadFarPieces[ used ] } ) {
            if( submodel == nullptr ) { continue; }
            glm::mat4 const own { submodel->GetMatrix() != nullptr ? glm::make_mat4( submodel->GetMatrix()->readArray() ) : glm::mat4 { 1.f } };
            submodel->SetClipTransform( glm::mat4 { placement } * own );
            submodel->iVisible = 1;
        }
        ++used;
    }
    for( ; used < ContinuousLoadPieces.size(); ++used ) {
        ContinuousLoadPieces[ used ]->iVisible = 0;
        if( ContinuousLoadFarPieces[ used ] != nullptr ) {
            ContinuousLoadFarPieces[ used ]->iVisible = 0;
        }
    }
}

void
TDynamicObject::update_load_visibility() {
    // start with clean load chunk visibility slate
    for( auto &section : Sections ) {
        section.load_chunks_visible = 0;
    }
    // each entry in load order sequence matches a single chunk of the section it points to
    // the length of load order sequence matches total number of load chunks
    auto const loadpercentage { (
        physics->MaxLoad() == 0.f ?
            0.0 :
            physics->LoadAmount() / physics->MaxLoad() ) };
    auto visiblechunkcount { (
        SectionLoadOrder.empty() ?
            0 :
            static_cast<int>( std::ceil( loadpercentage * static_cast<double>( SectionLoadOrder.size() ) - 0.001f ) ) ) };
    for( auto *section : SectionLoadOrder ) {
        if( visiblechunkcount == 0 ) { break; }
        section->load_chunks_visible++;
        --visiblechunkcount;
    }
}

void
TDynamicObject::update_load_offset() {

    if( physics->LoadType.offset_min == 0.f ) { return; }

    auto const loadpercentage { (
        physics->MaxLoad() == 0.f ?
            0.0 :
            100.0 * physics->LoadAmount() / physics->MaxLoad() ) };

    LoadOffset = static_cast<float>( std::lerp( physics->LoadType.offset_min, 0.f, safe_clamp( 0.0, 1.0, loadpercentage * 0.01 ) ) );
}

void
TDynamicObject::shuffle_load_order() {

    // order of visible load chunks, nothing security related -- see the engines in Globals.h
    std::shuffle( std::begin( SectionLoadOrder ), std::end( SectionLoadOrder ), Global.random_engine ); // NOSONAR
    // shift chunks assigned to corridors to the end of the list, so they show up last
    std::ranges::stable_partition(
        SectionLoadOrder,
        []( vehicle_section const *section ) {
            return section->compartment->pName.find("compartment") == 0 || section->compartment->pName.find("przedzial") == 0; } );
    // NOTE: potentially we're left with a mix of corridor and external section loads
    // but that's not necessarily a wrong outcome, so we leave it this way for the time being
}
