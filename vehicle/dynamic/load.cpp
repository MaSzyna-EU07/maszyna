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
#include <ranges>
#include <iterator>
#include <numbers>
#include <optional>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>
#include "utilities/globalsession.h"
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
#include "vehicle/loadoffset.h"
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
    auto const leftside { DirectionGet() > 0 ? 1 : 2 };
    auto const rightside { 3 - leftside };
    if( m_exchange.platforms & leftside ) {
        exchangespeedfactor += physics->Doors.instances[VehicleSide::left].is_open ? 1.f : 0.f;
    }
    if( m_exchange.platforms & rightside ) {
        exchangespeedfactor += physics->Doors.instances[VehicleSide::right].is_open ? 1.f : 0.f;
    }

    return exchangespeedfactor;
}

namespace {

// the exchange isn't performed at optimal rate, or at all. try to open viable vehicle doors to speed it up
void
openDoorsForExchange( physics::Vehicle &vehicle, TDynamicObject::exchange_data const &exchange, int const direction ) {

    using enum VehicleSide;
    auto const leftside { direction > 0 ? 1 : 2 };
    auto const rightside { 3 - leftside };
    if( exchange.platforms & leftside
     && false == (vehicle.Doors.instances[left].is_open || vehicle.Doors.instances[left].is_opening) ) {
        // try to open left door
        vehicle.OperateDoors( left, true, range_t::local );
    }
    if( exchange.platforms & rightside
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

    // before the check of the exchange: the commands of the scenery and a restored state change the load without one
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

    physics->AcknowledgeLoadExchange(); // will be zero after the end
    // reload the model of the load
    // whether we succeed or not don't try more than once
    if( physics->TakeLoadTypeChange() ) {
        // the present path of the textures is dynamic/...
        Global.asCurrentTexturePath = asBaseDir;
        mdLoad = LoadMMediaFile_mdload( physics->LoadType.name );
        // a load has no animations to be set up first, unlike the vehicle itself, so its model is initialized right after it's loaded;
        // one initialized before, for another vehicle, is left as it is
        if( mdLoad != nullptr ) {
            mdLoad->Init();
        }
        // update bindings between lowpoly sections and potential load chunks placed inside them
        update_load_sections();
        // back to the default path of the textures
        Global.asCurrentTexturePath = std::string( paths::textures );
    }
    // the pieces of a new model start hidden, and the commands Load= and UnLoad= of the scenery change the amount without the steps of an
    // exchange (exchangeLoad()), so the pieces follow the amount here
    update_load_visibility();
}

void
TDynamicObject::update_load_sections() {

    SectionLoadOrder.clear();

    for( auto &section : Sections ) {

        section.load = GetSubmodelFromName( mdLoad,  section.compartment->pName );

        if( section.load != nullptr ) {
            // create entry for each load model chunk assigned to the section
            // the entry says only which section shows one chunk more, not which chunk: the model is shared by the vehicles carrying
            // this load, so the chunks are shown from the count of the section just before each vehicle is drawn (update_load_chunks())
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
    findContinuousLoadPieces();
}

namespace {

// the transforms of the submodels above the part, looked for from the submodel given and its siblings down, after the ones
// above these; none when it isn't there
std::optional<glm::mat4> parentsOf( TSubModel const *const part, TSubModel *submodel, glm::mat4 const &above ) {

    for( ; submodel != nullptr; submodel = submodel->NextGet() ) {
        if( submodel == part ) { return above; }
        if( submodel->ChildGet() == nullptr ) { continue; }
        // as the renderer goes down the model
        auto const transformed { ( submodel->iFlags & 0xC000 ) != 0 && submodel->GetMatrix() != nullptr };
        auto const below { transformed ? above * glm::make_mat4( submodel->GetMatrix()->readArray() ) : above };
        if( auto const found { parentsOf( part, submodel->ChildGet(), below ) }; found ) { return found; }
    }
    return std::nullopt;
}

} // namespace

// the pieces of a load lying on more than one wagon
void
TDynamicObject::findContinuousLoadPieces() {

    continuousLoadPieces.clear();
    continuousLoadFarPieces.clear();
    continuousLoadShort = false;
    if( mdLoad == nullptr ) { return; }

    auto const part = [ this ]( std::string const &name ) {
        auto *submodel { mdLoad->GetFromName( name ) };
        return ContinuousLoadPart { submodel, parentsOf( submodel, mdLoad->GetSMRoot(), glm::mat4 { 1.f } ).value_or( glm::mat4 { 1.f } ) };
    };
    for( auto piece { part( continuous_load::PieceName( 0 ) ) }; piece.submodel != nullptr; piece = part( continuous_load::PieceName( continuousLoadPieces.size() ) ) ) {
        continuousLoadFarPieces.push_back( part( continuous_load::FarPieceName( continuousLoadPieces.size() ) ) );
        continuousLoadPieces.push_back( piece );
    }
}

namespace {

// the neighbour at the end given, when coupled and carrying the same load lying on more than one wagon
TDynamicObject *continuousLoadNeighbour( TDynamicObject const &vehicle, VehicleEnd const end ) {
    auto *neighbour { end == VehicleEnd::front ? vehicle.PrevConnected() : vehicle.NextConnected() };
    if( neighbour == nullptr
     || neighbour->continuousLoadPieces.empty()
     || false == vehicle.physics->Couplers[ end ].CouplingFlag.HasAll( Coupling::coupler )
     || neighbour->physics->LoadType.name != vehicle.physics->LoadType.name ) {
        return nullptr;
    }
    return neighbour;
}

// the pieces laid out on a row, kept till the row moves: each wagon of the row asks for them, in each pass drawn
struct LaidOutRow {
    std::vector<continuous_load::Wagon> wagons;
    continuous_load::Settings settings;
    std::shared_ptr<std::vector<continuous_load::Piece> const> pieces;
};

// shared, not copied: every wagon of the row asks in every pass
std::shared_ptr<std::vector<continuous_load::Piece> const>
laidOut( TDynamicObject const *head, std::vector<continuous_load::Wagon> const &wagons, continuous_load::Settings const &settings ) {

    static std::mutex access;
    static std::unordered_map<TDynamicObject const *, LaidOutRow> rows;

    std::scoped_lock const lock { access };
    if( rows.size() > 1024 && false == rows.contains( head ) ) {
        // rows of vehicles long gone
        rows.clear();
    }
    auto &row { rows[ head ] };
    if( row.pieces == nullptr || row.wagons != wagons || row.settings != settings ) {
        row.wagons = wagons;
        row.settings = settings;
        row.pieces = std::make_shared<std::vector<continuous_load::Piece> const>( continuous_load::LayOut( wagons, settings ) );
    }
    return row.pieces;
}

// where the vehicle stands, for the line of the load
continuous_load::Wagon standingWagon( TDynamicObject const &vehicle ) {
    continuous_load::Wagon wagon;
    wagon.centre = vehicle.vPosition;
    wagon.front = vehicle.vFront;
    wagon.up = vehicle.vUp;
    wagon.length = vehicle.physics->Dim.L;
    wagon.support = (
        vehicle.physics->BDist() > 0.0 ?
            0.5 * vehicle.physics->BDist() :
            0.35 * wagon.length );
    return wagon;
}

// the transform which lays a piece of the model, running along +z from its origin, from the start to the end of the piece
// given, stretched to reach; toModel leads from the world to the space of the load model. none for a piece without a length
std::optional<glm::dmat4> placementOf( continuous_load::Piece const &piece, glm::dmat4 const &toModel, double const pieceLength ) {
    // a piece shows the ends of its rails at its start only: the next piece covers its end. The last piece of a
    // bundle is laid the other way round, its start at the end of the bundle
    auto const reversed { piece.last && false == piece.first };
    auto const start { glm::dvec3 { toModel * glm::dvec4 { reversed ? piece.end : piece.start, 1.0 } } };
    auto const end { glm::dvec3 { toModel * glm::dvec4 { reversed ? piece.start : piece.end, 1.0 } } };
    auto const along { end - start };
    if( glm::length2( along ) < 1e-8 ) { return std::nullopt; }
    auto const forward { glm::normalize( along ) };
    auto const up { glm::dvec3 { toModel * glm::dvec4 { piece.up, 0.0 } } };
    auto const upright { glm::normalize( up - forward * glm::dot( up, forward ) ) };
    return glm::dmat4 {
        glm::dvec4 { glm::cross( upright, forward ), 0.0 },
        glm::dvec4 { upright, 0.0 },
        glm::dvec4 { along / pieceLength, 0.0 },
        glm::dvec4 { start, 1.0 } };
}

void place( TDynamicObject::ContinuousLoadPart const &part, glm::dmat4 const &placement ) {
    if( part.submodel == nullptr ) { return; }
    glm::dmat4 const own { part.submodel->GetMatrix() != nullptr ? glm::make_mat4( part.submodel->GetMatrix()->readArray() ) : glm::mat4 { 1.f } };
    glm::dmat4 const parents { part.parents };
    // the placement is in the space of the model, the submodel is posed in the one of its parent
    part.submodel->SetClipTransform( glm::mat4 { glm::inverse( parents ) * placement * parents * own } );
    part.submodel->iVisible = 1;
}

void hide( TDynamicObject::ContinuousLoadPart const &part ) {
    if( part.submodel != nullptr ) {
        part.submodel->iVisible = 0;
    }
}

} // namespace

std::vector<TDynamicObject *>
TDynamicObject::continuousLoadRow() {

    std::vector<TDynamicObject *> row;
    if( continuousLoadPieces.empty() ) { return row; }

    auto const walk = [ this ]( VehicleEnd const end ) {
        std::vector<TDynamicObject *> side;
        TDynamicObject const *previous { this };
        auto *current { continuousLoadNeighbour( *this, end ) };
        while( current != nullptr && current != this && side.size() < 1000 ) {
            side.push_back( current );
            // the way on is the end of the neighbour not facing back, whichever way it is turned
            auto *front { continuousLoadNeighbour( *current, VehicleEnd::front ) };
            auto *next { front != previous ? front : continuousLoadNeighbour( *current, VehicleEnd::rear ) };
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
    std::vector<std::string> names;
    names.reserve( row.size() );
    for( auto const *vehicle : row ) {
        names.push_back( vehicle->name() );
    }
    if( auto const sameBothWays { std::ranges::equal( names, std::views::reverse( names ) ) };
        sameBothWays ?
            std::less<TDynamicObject const *>{}( row.back(), row.front() ) :
            continuous_load::TakenFromRear( names ) ) {
        std::ranges::reverse( row );
    }
    return row;
}

void
TDynamicObject::updateContinuousLoad() {

    if( continuousLoadPieces.empty() ) { return; }

    auto const row { continuousLoadRow() };
    std::vector<continuous_load::Wagon> wagons;
    wagons.reserve( row.size() );
    for( auto const *vehicle : row ) {
        wagons.push_back( standingWagon( *vehicle ) );
    }
    continuous_load::Settings settings;
    settings.bundleLength = continuous_load::BundleLengthOf( physics->LoadType.name );
    // the bundles of rails reach up to 1.8 m above the line the load is laid along (the wagon floor and three layers),
    // a metre to either side
    settings.reach = 2.0;
    auto const pieces { laidOut( row.front(), wagons, settings ) };
    auto const self { static_cast<std::size_t>( std::ranges::find( row, this ) - row.begin() ) };
    // the space of the load model: the vehicle's, raised by the load offset
    glm::dmat4 const toModel {
        glm::translate( glm::dmat4 { 1.0 }, glm::dvec3 { 0.0, -LoadOffset, 0.0 } )
      * glm::inverse( mMatrix )
      * glm::translate( glm::dmat4 { 1.0 }, -vPosition ) };

    std::size_t used { 0 };
    std::size_t needed { 0 };
    for( auto const &piece : *pieces ) {
        if( piece.wagon != self ) { continue; }
        auto const placement { placementOf( piece, toModel, settings.pieceLength ) };
        if( false == placement.has_value() ) { continue; }
        ++needed;
        if( used < continuousLoadPieces.size() ) {
            place( continuousLoadPieces[ used ], *placement );
            place( continuousLoadFarPieces[ used ], *placement );
            ++used;
        }
    }
    for( ; used < continuousLoadPieces.size(); ++used ) {
        hide( continuousLoadPieces[ used ] );
        hide( continuousLoadFarPieces[ used ] );
    }
    if( needed > continuousLoadPieces.size() && false == continuousLoadShort ) {
        continuousLoadShort = true;
        ErrorLog(
            std::format(
                R"(Bad model: the load "{}" of vehicle "{}" needs {} pieces ({} and on), its model has {}: a part of the load isn't drawn)",
                physics->LoadType.name, name(), needed, continuous_load::PieceName( 0 ), continuousLoadPieces.size() ),
            logtype::model );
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

    LoadOffset = load_offset( *physics );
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
