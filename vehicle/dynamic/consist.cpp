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

// a vehicle among the others of its train: the neighbours, the ends, the vehicles found along the couplings

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "vehicle/lightsprogrammer.h"
#include "simulation/simulation.h"
#include "world/Track.h"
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
#include "utilities/globalsimulation.h"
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
#include "vehicle/dynamic/roadzones.h"
#include "vehicle/dynamic/trackwalk.h"
#include "vehicle/crossingyield.h"
#include "world/worldgeometry.h"



namespace {

// the way of a switch a search running onto it from the track From goes over, by the end it runs onto it at (0: point 1,
// the points; 1: point 2, the frog end): the way joined to that track there. from the points both are, and the search
// takes the one the switch is set to. -1 off a switch
int entry_path( TTrack const *Track, TTrack const *From, int const Entry ) {

    if( Track == nullptr || Track->eType != tt_Switch || Track->SwitchExtension == nullptr ) { return -1; }
    auto const first { Track->path_neighbour( 0, Entry ) == From };
    if( auto const second { Track->path_neighbour( 1, Entry ) == From }; first != second ) {
        return first ? 0 : 1;
    }
    return Track->SwitchExtension->CurrentIndex & 1;
}

// the vehicle a walk along the couplings goes on to from the vehicle, out of its end of the given number: none past a
// free end. the number of the end turns over where the next vehicle is coupled the other way round
TDynamicObject *
nextAlongCouplings( TDynamicObject *vehicle, int &coupler ) {

    if (EndOf(coupler) == VehicleEnd::front)
    { // jeżeli szukamy od sprzęgu 0
        if (vehicle->PrevConnected()) // jeśli mamy coś z przodu
        {
            if (EndOf(vehicle->PrevConnectedNo()) == VehicleEnd::front) // jeśli pojazd od strony sprzęgu 0 jest odwrócony
                coupler = 1 - coupler; // to zmieniamy kierunek sprzęgu
            return vehicle->PrevConnected(); // ten jest od strony 0
        }
        return nullptr; // jeśli jednak z przodu nic nie ma
    }
    if (vehicle->NextConnected())
    {
        if (EndOf(vehicle->NextConnectedNo()) == VehicleEnd::rear) // jeśli pojazd od strony sprzęgu 1 jest odwrócony
            coupler = 1 - coupler; // to zmieniamy kierunek sprzęgu
        return vehicle->NextConnected(); // ten pojazd jest od strony 1
    }
    return nullptr; // jeśli jednak z tyłu nic nie ma
}

// adds the pressures of the brake pipes, weighted by the lengths of the vehicles, and those lengths: of the vehicles
// joined by the brake hoses from the given one on, out of its end of the given number
void
addBrakePipes( TDynamicObject *vehicle, int coupler, double &pressureSum, double &lengthSum ) {

    // ograniczenie do 300 na wypadek zapętlenia składu
    // Ra: zabezpieczenie przed ewentaulnymi błędami sprzęgów
    int i = 0;
    while (i < 300 && vehicle != nullptr)
    {
        pressureSum += vehicle->physics->brakePipe.Pressure() * vehicle->physics->Dim.L;
        lengthSum += vehicle->physics->Dim.L;
        if ((vehicle->physics->Couplers[coupler].CouplingFlag & Coupling::brakeHose) != Coupling::brakeHose)
            return; // nic nie ma już dalej podłączone
        vehicle = nextAlongCouplings( vehicle, coupler );
        ++i;
    }
}

// the code of the way through the crossroads the vehicle is on by its leading axle, for a search in the Direction along it; 0 off
// the crossroads (world/crossways.h)
int
wayUnder( TDynamicObject const &Vehicle, int const Direction ) {

    auto const &axle { Vehicle.iAxleFirst ? Vehicle.Axle1 : Vehicle.Axle0 };
    if( axle.GetTrack() == nullptr || axle.GetTrack()->eType != tt_Cross ) {
        return 0;
    }
    auto const way { std::abs( axle.Path() ) };
    return Direction > 0 ? way : -way;
}

// the code of the way the vehicle is to take through the crossroads: the one an axle of it is on already, or the one its driver
// picked when scanning the route (TController::CrossRoute() only reads it); 0 when neither is known
int
wayWished( TDynamicObject const &Vehicle, TTrack const &Crossroads ) {

    for( auto const *axle : { &Vehicle.Axle0, &Vehicle.Axle1 } ) {
        if( axle->GetTrack() == &Crossroads && axle->Path() != 0 ) {
            return axle->Path();
        }
    }
    return Vehicle.Mechanik != nullptr ? Vehicle.Mechanik->CrossRoute( &Crossroads ) : 0;
}

// the path past the fork of a lane beside a bay for the buses: of the lane or of the bay, or the lane before it for a search
// going back. all of these are laid out the way of the traffic, so the direction of the search stays
TTrack const *
past_fork( TTrack const &Fork, int const Direction, bool const Intobay ) {

    auto const &extension { *Fork.SwitchExtension };
    if( Direction < 0 ) {
        return extension.pPrevs[ 0 ];
    }
    return Intobay ? extension.pPrevs[ 1 ] : extension.pNexts[ 0 ];
}

} // namespace

//---------------------------------------------------------------------------
TDynamicObject * TDynamicObject::FirstFind(int &coupler_nr, CouplingSet const cf)
{ // szukanie skrajnego połączonego pojazdu w pociagu
    // od strony sprzegu (coupler_nr) obiektu (start)
    TDynamicObject *temp = this;
    for (int i = 0; i < 300; i++) // ograniczenie do 300 na wypadek zapętlenia składu
    {
        if (!temp)
            return nullptr; // Ra: zabezpieczenie przed ewentaulnymi błędami sprzęgów
        if (false == temp->physics->Couplers[coupler_nr].CouplingFlag.HasAll(cf))
            return temp; // nic nie ma już dalej podłączone sprzęgiem cf
        auto *next { nextAlongCouplings( temp, coupler_nr ) };
        if (next == nullptr)
            return temp; // jeśli jednak z przodu albo z tyłu nic nie ma
        temp = next;
    }
    return nullptr; // to tylko po wyczerpaniu pętli
};

//---------------------------------------------------------------------------
float TDynamicObject::GetEPP()
{ // szukanie skrajnego połączonego pojazdu w pociagu
    // od strony sprzegu (coupler_nr) obiektu (start)
    double eq = 0.0;
    double am = 0.0;

    addBrakePipes( this, 0, eq, am );
    addBrakePipes( this, 1, eq, am );
    eq -= physics->brakePipe.Pressure() * physics->Dim.L;
    am -= physics->Dim.L;
    return static_cast<float>( eq / am );
};

//---------------------------------------------------------------------------
TDynamicObject * TDynamicObject::GetFirstDynamic(VehicleEnd const cpl_type, CouplingSet const cf)
{ // Szukanie skrajnego połączonego pojazdu w pociagu
    // od strony sprzegu (cpl_type) obiektu szukajacego
    // Ra: wystarczy jedna funkcja do szukania w obu kierunkach
    int coupler { NumberOf( cpl_type ) };
    return FirstFind(coupler, cf); // używa referencji
};

int TDynamicObject::DirectionSet(int d)
{ // ustawienie kierunku w składzie (wykonuje AI)
    auto const lastdirection { iDirection };
    iDirection = d > 0 ? 1 : 0; // d: 1 zgodny, -1 przeciwny / iDirection: 1 zgodny, 0 przeciwny

    if( iDirection != lastdirection ) {
        // direction was flipped, switch recorded servicable platform sides for potentially ongoing load exchange
        auto const left { lastdirection > 0 ? 1 : 2 };
        auto const right { 3 - left };
        m_exchange.platforms =
            ( ( m_exchange.platforms & left )  != 0 ? right : 0 )
          + ( ( m_exchange.platforms & right ) != 0 ? left : 0 );
    }

    if (MyTrack)
    { // podczas wczytywania wstawiane jest AI, ale może jeszcze nie być toru
        // AI ustawi kierunek ponownie po uruchomieniu silnika
        update_neighbours();
    }
    // informacja o położeniu następnego
    return 1 - ( iDirection > 0 ? NextConnectedNo() : PrevConnectedNo() );
};

// wskaźnik na poprzedni, nawet wirtualny
TDynamicObject * TDynamicObject::PrevAny() const {
    return physics->Neighbours[ iDirection ^ 1 ].vehicle;
}
TDynamicObject * TDynamicObject::Prev(CouplingSet const couplings) const {
	auto const &neighbour{physics->Neighbours[iDirection ^ 1]};
	if (neighbour.vehicle == nullptr || false == physics->Couplers[iDirection ^ 1].CouplingFlag.HasAny(couplings))
	{
		return nullptr; // gdy sprzęg wirtualny, to jakby nic nie było
	}
	return consist_walk::LeadsBack(neighbour.vehicle->iDirection ^ 1, neighbour.vehicle_end) ? nullptr : neighbour.vehicle;
}
TDynamicObject * TDynamicObject::Next(CouplingSet const couplings) const {
	auto const &neighbour{physics->Neighbours[iDirection]};
	if (neighbour.vehicle == nullptr || false == physics->Couplers[iDirection].CouplingFlag.HasAny(couplings))
	{
		return nullptr; // gdy sprzęg wirtualny, to jakby nic nie było
	}
	return consist_walk::LeadsBack(neighbour.vehicle->iDirection, neighbour.vehicle_end) ? nullptr : neighbour.vehicle;
}

// checks whether there's unbroken connection of specified type to specified vehicle
bool
TDynamicObject::is_connected( TDynamicObject const *Vehicle, CouplingSet const couplings ) const {

    auto *vehicle { this };
    if( vehicle == Vehicle ) {
        // edge case, vehicle is always "connected" with itself
        return true;
    }
    // check ahead, it's more likely the "owner" using this method is located there
    while( ( vehicle = vehicle->Prev( couplings ) ) != nullptr ) {
        if( vehicle == Vehicle ) {
            return true;
        }
        if( vehicle == this ) {
            // edge case, looping consist
            return false;
        }
    }
    // start anew in the other direction
    vehicle = this;
    while( ( vehicle = vehicle->Next( couplings ) ) != nullptr ) {
        if( vehicle == Vehicle ) {
            return true;
        }
    }
    // no luck in either direction, give up
    return false;
}

// ustalenie następnego (1) albo poprzedniego (0) w składzie bez względu na prawidłowość iDirection
TDynamicObject *
TDynamicObject::Neighbour(int &dir, CouplingSet const couplings) {

    auto *neighbour { (
        physics->Couplers[ dir ].CouplingFlag.HasAny( couplings ) ?
            physics->Neighbours[ dir ].vehicle :
            nullptr ) };
    // nowa wartość
    dir = 1 - physics->Neighbours[ dir ].vehicle_end;

    return neighbour;
};

namespace {

// the length of a vehicle found near this one, none when there's no vehicle
double
length_of( TDynamicObject const *Vehicle ) {

    return ( Vehicle != nullptr ? Vehicle->physics->Dim.L : 0.0 );
}

// the potential collision source in the vicinity of an end of the vehicle with no vehicle coupled there
void
scanForNeighbour( TDynamicObject &vehicle, VehicleEnd const end ) {

    auto &neighbour { vehicle.physics->Neighbours[ end ] };
    auto const &coupler { vehicle.physics->Couplers[ end ] };
    // NOTE: we perform a new scan on each update to ensure we always locate the nearest potential source
    neighbour = neighbour_data();
    // 10m ~= 140 km/h at 4 fps + safety margin, potential distance between outer axles of involved vehicles
    auto const scanrange { std::max( 10.0, std::abs( vehicle.physics->V() ) ) + 40.0 };
    // physics.derailment new: a vehicle off the track beside the other one doesn't run into it, the scan goes on
    // past it to the vehicles beyond
    auto const lookup { vehicle.find_vehicle( NumberOf( end ), scanrange, true ) };

    if( false == std::get<bool>( lookup ) ) { return; }

    neighbour.vehicle = std::get<TDynamicObject *>( lookup );
    neighbour.vehicle_end = std::get<int>( lookup );
    neighbour.distance = static_cast<float>( std::get<double>( lookup ) );
    neighbour.other_length = length_of( neighbour.vehicle );

    if( neighbour.vehicle
     && neighbour.distance < (neighbour.vehicle->physics->CategoryFlag == 2 ? 50 : 100) ) {
        // at short distances (re)calculate range between couplers directly
        neighbour.distance = static_cast<float>( physics::Vehicle::CouplerDist( vehicle.physics, neighbour.vehicle->physics ) );
        if( vehicle.physics->OffTrack.active() || neighbour.vehicle->physics->OffTrack.active() ) {
            // physics.derailment new: the ends where they are, as for a coupled pair
            vehicle_dynamic::measure_off_track( neighbour, vehicle, end );
        }
        // take into account potential adapters attached to the couplers
        auto const &othercoupler { neighbour.vehicle->physics->Couplers[ neighbour.vehicle_end ] };
        neighbour.distance = static_cast<float>( neighbour.distance - coupler.adapter_length );
        neighbour.distance = static_cast<float>( neighbour.distance - othercoupler.adapter_length );
    }
}

} // namespace

// updates potential collision sources
void
TDynamicObject::update_neighbours() {

    for (auto const end : VehicleEnds) {

        auto &neighbour { physics->Neighbours[ end ] };
        auto const &coupler { physics->Couplers[ end ] };

        if( coupler.Connected != nullptr
         && neighbour.vehicle != nullptr ) {
            // physical connection with another vehicle locks down collision source on this end
//            neighbour.vehicle = coupler.Connected;
//            neighbour.vehicle_end = coupler.ConnectedNr;
            neighbour.distance = static_cast<float>( physics::Vehicle::CouplerDist( physics, coupler.Connected ) );
            neighbour.other_length = neighbour.vehicle->physics->Dim.L;
            neighbour.off_track = false;
            if( physics->OffTrack.active() || neighbour.vehicle->physics->OffTrack.active() ) {
                // physics.derailment new: off the track the bodies turn against each other, the ends meet where they are
                // (the distance between the middles less the half lengths would press the buffers of a bent pair)
                vehicle_dynamic::measure_off_track( neighbour, *this, end );
            }
            // take into account potential adapters attached to the couplers
            auto const &othercoupler { neighbour.vehicle->physics->Couplers[ neighbour.vehicle_end ] };
            neighbour.distance = static_cast<float>( neighbour.distance - coupler.adapter_length );
            neighbour.distance = static_cast<float>( neighbour.distance - othercoupler.adapter_length );
        }
        else {
            // if there's no connected vehicle check for potential collision sources in the vicinity
            scanForNeighbour( *this, end );
        }
    }
}

bool
TDynamicObject::in_line_with( TDynamicObject const &Other ) const {

    // the middle of the other one off the axis of this one, and this one off the axis of the other one, by less than
    // the half widths of both: their ends can meet
    auto const reach { 0.5 * ( physics->Dim.W + Other.physics->Dim.W ) };
    auto const apart { Other.vPosition - vPosition };
    return std::abs( glm::dot( apart, vLeft ) ) < reach && std::abs( glm::dot( apart, Other.vLeft ) ) < reach;
}

// a search for the nearest vehicle along the tracks from the one of the axle on, find_vehicle(): where it has got to
struct TDynamicObject::VehicleSearch {

    TDynamicObject const *vehicle;
    bool inLine; // only the vehicles in line with this one
    int direction; // along the track, 1 towards its Point2
    int ownCoupler; // numer sprzęgu do podłączenia w obiekcie szukajacym
    vehicle_dynamic::TrackWalk walk; // along the route of the vehicle, also where it turns at a crossroads
    TTrack const *track; // null past the last one
    int coupler { -1 }; // numer sprzęgu w znalezionym obiekcie (znaleziony wypełni)
    double distance { 0.0 }; // przeskanowana odleglość; odległość do zawalidrogi

    VehicleSearch( TDynamicObject const &Vehicle, VehicleEnd const End, bool const InLine );
    // the nearest vehicle on the track of the axle, if any
    TDynamicObject *OnOwnTrack();
    // m from the axle to the end of its track
    double LeftOfOwnTrack() const;
    // goes on to the next track: the nearest vehicle there, if any
    TDynamicObject *OnNextTrack();

private:
    // czy oś jest ustawiona w stronę Point1?
    static int AlongTrack( TDynamicObject const &Vehicle, VehicleEnd const End ) {
        auto const ahead { End == VehicleEnd::front ? 1 : -1 };
        return Vehicle.RaDirectionGet() < 0 ? -ahead : ahead;
    }
};

TDynamicObject::VehicleSearch::VehicleSearch( TDynamicObject const &Vehicle, VehicleEnd const End, bool const InLine ) :
    vehicle { &Vehicle },
    inLine { InLine },
    direction { AlongTrack( Vehicle, End ) },
    ownCoupler { NumberOf( End ) },
    walk { Vehicle.RaTrackGet(), direction, wayUnder( Vehicle, direction ) },
    track { walk.Track() }
{
    if( track->m_busroute != 0 ) {
        // on a fork beside a bay for the buses: along the way of the traffic, as one of its ways is laid out against it
        auto const ahead { End == VehicleEnd::front ? 1 : -1 };
        direction = ( PlaceOnFork( Vehicle.LeadingAxle(), *track ).direction < 0.0 ? -ahead : ahead );
    }
}

TDynamicObject *
TDynamicObject::VehicleSearch::OnOwnTrack() {

    if( track->m_busroute != 0 ) {
        return vehicle->FindOnFork( coupler, distance, *track, vehicle->TakesBay( *track ), direction, ownCoupler, inLine );
    }
    // on a switch, or a crossroads, the way of it the axle is on
    auto const path { track->eType == tt_Switch ? vehicle->path_on( track ) : walk.Way() };
    return vehicle->ABuFindObject( coupler, distance, track, direction, ownCoupler, inLine, path );
}

double
TDynamicObject::VehicleSearch::LeftOfOwnTrack() const {

    if( track->m_busroute != 0 ) {
        auto const place { PlaceOnFork( vehicle->LeadingAxle(), *track ) };
        return direction >= 0 ? place.length - place.along : place.along;
    }
    // uwzględniamy kawalek przeanalizowanego wcześniej toru: odległość osi od Point2 toru albo od Point1
    return direction >= 0 ? walk.Length() - vehicle->RaTranslationGet() : vehicle->RaTranslationGet();
}

TDynamicObject *
TDynamicObject::VehicleSearch::OnNextTrack() {

    auto const *from { track };
    if( track->m_busroute != 0 ) {
        // the way of the fork is told by the bay, not by the codes of a crossroads
        walk = vehicle_dynamic::TrackWalk { past_fork( *track, direction, vehicle->TakesBay( *track ) ), direction, 0 };
    }
    else {
        walk.Next( [ this ]( TTrack const &Crossroads ) { return wayWished( *vehicle, Crossroads ); } );
    }
    track = walk.Track();
    if( track == nullptr ) {
        return nullptr; // jeśli toru nie ma, to wychodzimy
    }
    // jesli jest kolejny odcinek toru
    if( track->m_busroute != 0 ) {
        // the search goes on along the way of the traffic. going back it's come to from the bay or from the lane beside it
        auto const intobay { direction > 0 ? vehicle->TakesBay( *track ) : from == track->SwitchExtension->pPrevs[ 1 ] };
        return vehicle->FindOnFork( coupler, distance, *track, intobay, direction, ownCoupler, inLine );
    }
    direction = walk.Direction();
    auto const entry { direction > 0 ? 0 : 1 };
    auto const path { track->eType == tt_Switch ? entry_path( track, from, entry ) : walk.Way() };
    return vehicle->ABuFindObject( coupler, distance, track, direction, ownCoupler, inLine, path ); // przejrzenie pojazdów tego toru
}

// locates potential collision source within specified range, scanning track in specified direction. returns: true if neighbour was located, false otherwise
std::tuple<TDynamicObject *, int, double, bool>
TDynamicObject::find_vehicle( int const Direction, double const Distance, bool const InLine ) const {

    VehicleSearch search { *this, EndOf( Direction ), InLine };
    auto *found { search.OnOwnTrack() }; // zaczynamy szukać na tym samym torze
    if( found == nullptr ) {
        // jeśli nie ma na tym samym, szukamy po okolicy szukanie najblizszego toru z jakims obiektem
        search.distance = search.LeftOfOwnTrack();
        while( found == nullptr && search.track != nullptr && search.distance < Distance ) {
            found = search.OnNextTrack();
        }
    }
    if( found == nullptr ) { return {}; }
    return { found, search.coupler, search.distance, true };
}

namespace {

// how far [m] the vehicle is short of the nearest of the level crossings of the road track that a train keeps closed and that it
// isn't past yet; Ahead gives the distance along its heading to a point along the road track
template <typename Ahead>
std::optional<double>
nearestClosedCrossing( RoadZones const &Zones, TTrack const &Track, int const Direction, Ahead const &ahead ) {

    auto const *crossings { Zones.CrossingsOf( &Track ) };
    if( crossings == nullptr ) {
        return std::nullopt;
    }
    std::optional<double> result;
    for( auto const *crossing : *crossings ) {
        auto const edges { crossing_yield::EdgesOf( Direction, crossing->roadFrom, crossing->roadTo ) };
        // the end of the room of the rails on the way of the vehicle behind it: it is past this crossing
        if( ahead( Track, edges.exit ) < 0.0
         || false == simulation::Vehicles.contacts().CrossingClosed( *crossing ) ) {
            continue;
        }
        auto const front { ahead( Track, edges.entry ) };
        result = std::min( result.value_or( front ), front );
    }
    return result;
}

} // namespace

std::optional<double>
TDynamicObject::FindClosedCrossing( int const Direction, double const Range ) const {

    // physics.collisions.road.yield, and the road collisions acting, not only watched (monitor), with which the vehicles are to
    // behave as before
    if( false == Global.collisionsRoadYield
     || false == Global.collisionsRoad
     || Global.collisions != GlobalSimulation::collision_model::physical ) {
        return std::nullopt;
    }
    auto const *zones { simulation::Vehicles.contacts().CrossingZones() };
    auto const *track { RaTrackGet() };
    if( zones == nullptr || track == nullptr ) {
        return std::nullopt;
    }
    // along the tracks from the axle, as find_vehicle()
    auto direction { ( EndOf( Direction ) == VehicleEnd::front ? 1 : -1 ) };
    if( RaDirectionGet() < 0 ) {
        direction = -direction;
    }
    // and along the route of the vehicle, also where it turns at a crossroads
    vehicle_dynamic::TrackWalk walk { track, direction, wayUnder( *this, direction ) };
    auto const wished = [ this ]( TTrack const &Crossroads ) { return wayWished( *this, Crossroads ); };
    auto covered { direction > 0 ? walk.Length() - RaTranslationGet() : RaTranslationGet() };
    // and the distances from the end of the vehicle in the plan, along its heading
    auto const end { CouplerPosition( EndOf( Direction ) ) };
    // level at the end, across the vertical there, which isn't the y of the world on a curved body
    auto heading { world_geometry::level_vector( end, end - vPosition ) };
    if( glm::length( heading ) < 1e-6 ) {
        return std::nullopt;
    }
    heading = glm::normalize( heading );
    // but past a crossroads along the road: the heading of a vehicle which is to turn there says nothing of what lies beyond.
    // how far [m] the track starts from the axle then, and the end of the vehicle from the axle
    std::optional<double> beyond;
    auto const reach { glm::dot( end - AxlePositionGet(), heading ) };
    auto const ahead = [ &end, &heading, &beyond, &walk, reach ]( TTrack const &Road, double const Along ) {
        if( beyond.has_value() ) {
            return *beyond + ( walk.Direction() > 0 ? Along : Road.Length() - Along ) - reach;
        }
        glm::dvec3 point;
        glm::vec3 rotation;
        Road.Segment->RaPositionGet( Along, point, rotation );
        return crossing_yield::Ahead( end, heading, point ); };

    // a road of a hundred tracks within the range is a road of pieces shorter than any car
    constexpr int mostTracks { 100 };
    auto count { 0 };
    while( count < mostTracks && track != nullptr ) {
        if( auto const result { nearestClosedCrossing( *zones, *track, direction, ahead ) }; result.has_value() ) {
            return result;
        }
        if( covered >= Range || false == walk.Next( wished ) ) {
            break;
        }
        track = walk.Track();
        direction = walk.Direction();
        beyond = ( walk.Crossed() && walk.Way() == 0 ) ? std::optional { covered } : std::nullopt;
        covered += walk.Length();
        ++count;
    }
    return std::nullopt;
}

TDynamicObject * TDynamicObject::FindPowered()
{ // taka proteza:
    // chcę podłączyć kabinę EN57 bezpośrednio z silnikowym, aby nie robić tego przez ukrotnienie
    // drugi silnikowy i tak musi być ukrotniony, podobnie jak kolejna jednostka
    // lepiej by było przesyłać komendy sterowania, co jednak wymaga przebudowy transmisji komend (LD)
    // problem się robi ze światłami, które będą zapalane w silnikowym, ale muszą świecić się w rozrządczych
    // dla EZT światłą czołowe będą "zapalane w silnikowym", ale widziane z rozrządczych
    // również wczytywanie MMD powinno dotyczyć aktualnego członu
    // problematyczna może być kwestia wybranej kabiny (w silnikowym...)
    // jeśli silnikowy będzie zapięty odwrotnie (tzn. -1), to i tak powinno jeździć dobrze
    // również hamowanie wykonuje się zaworem w członie, a nie w silnikowym...
    auto const coupling { physics->is_multiple_unit() ?
            Coupling::permanent :
            Coupling::control };

    auto *lookup {
        find_vehicle(
            coupling,
            []( TDynamicObject const * vehicle ) {
                return vehicle->physics->Power > 1.0; } ) };

    return lookup != nullptr ? lookup : this; // always return valid vehicle for backward compatibility
}

TDynamicObject *
TDynamicObject::FindPantographCarrier() {

    // try first within a single unit, broaden to all vehicles under our control if first attempt fails
    std::array<Coupling, 2> const couplings = { Coupling::permanent, Coupling::control };

    for( auto const coupling : couplings ) {
        auto *result =
            find_vehicle(
                coupling,
                []( TDynamicObject const * vehicle ) {
                    return vehicle->physics->EnginePowerSource.SourceType == TPowerSource::CurrentCollector && vehicle->physics->EnginePowerSource.CollectorParameters.CollectorsNo > 0; } );
        if( result != nullptr ) {
            return result;
        }
    }
    // if we're still here, admit failure
    return nullptr;
}

//---------------------------------------------------------------------------

int TDynamicObject::RouteWish(TTrack const *tr) const
{ // zapytanie do AI, po którym
    // segmencie (-6..6) jechać na
    // skrzyżowaniu (tr)
    if( Mechanik == nullptr && ctOwner != nullptr && tr->m_busroute != 0 ) {
        // into a bay for the buses the vehicles without a driver of their own follow the one who has it
        return ctOwner->CrossRoute(tr);
    }
    return Mechanik ? Mechanik->CrossRoute(tr) : 0; // wg AI albo prosto
};

// the vehicles coupled at the ends, and the ends of theirs facing this one
TDynamicObject *TDynamicObject::NextConnected() { return physics->Neighbours[ VehicleEnd::rear ].vehicle; }
TDynamicObject *TDynamicObject::PrevConnected() { return physics->Neighbours[ VehicleEnd::front ].vehicle; }
TDynamicObject *TDynamicObject::NextConnected() const { return physics->Neighbours[ VehicleEnd::rear ].vehicle; }
TDynamicObject *TDynamicObject::PrevConnected() const { return physics->Neighbours[ VehicleEnd::front ].vehicle; }
int TDynamicObject::NextConnectedNo() const { return physics->Neighbours[ VehicleEnd::rear ].vehicle_end; }
int TDynamicObject::PrevConnectedNo() const { return physics->Neighbours[ VehicleEnd::front ].vehicle_end; }

void TDynamicObject::ResetdMoveLen() { physics->SetMoveLength(0); }
double TDynamicObject::GetdMoveLen() const { return physics->MoveLength(); }

double TDynamicObject::GetVelocity() const { return physics->Vel; }
double TDynamicObject::GetLength() const { return physics->Dim.L; }
double TDynamicObject::GetWidth() const { return physics->Dim.W; }
