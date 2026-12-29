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

// scanning the route ahead into the speed table, the signals passed

#include "stdafx.h"
#include "vehicle/Driver.h"
#include "physics/vehicle.h"
#include "utilities/globalsimulation.h"
#include "utilities/translation.h"
#include "utilities/Logs.h"
#include "utilities/physicslog.h"
#include "vehicle/Train.h"
#include "vehicle/brakereleaser.h"
#include "vehicle/brakesetting.h"
#include "vehicle/brakingcurve.h"
#include "vehicle/fieldshunting.h"
#include "vehicle/handover.h"
#include "vehicle/signalpassing.h"
#include "vehicle/timetableservice.h"
#include "world/mtable.h"
#include "world/stationnames.h"
#include "vehicle/DynObj.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/RoadOrder.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "simulation/simulationtime.h"
#include "simulation/simulationtest.h"
#include "world/Track.h"
#include "world/station.h"
#include "input/keyboardinput.h"
#include <algorithm>
#include <cmath>
#include <format>
#include <ranges>
#include "vehicle/ai/internal.h"

int TController::TableTrainPath( TTrack const *Track ) const
{
    if( Track == nullptr
     || Track->eType != tt_Switch
     || Track->SwitchExtension == nullptr
     || pVehicles[ VehicleEnd::front ] == nullptr ) {
        return -1;
    }
    // of the axles on the switch, the one nearest the head of the train
    auto const head { pVehicles[ VehicleEnd::front ]->GetPosition() };
    TTrackFollower const *nearest { nullptr };
    auto nearestdistance { 0.0 };
    for( auto const *vehicle { pVehicles[ VehicleEnd::front ] }; vehicle != nullptr; vehicle = vehicle->Next() ) {
        for( auto const *axle : { &vehicle->Axle0, &vehicle->Axle1 } ) {
            if( axle->GetTrack() != Track ) {
                continue;
            }
            auto const distance { glm::length( axle->pPosition - head ) };
            if( nearest == nullptr || distance < nearestdistance ) {
                nearest = axle;
                nearestdistance = distance;
            }
        }
        if( vehicle == pVehicles[ VehicleEnd::rear ] ) {
            break;
        }
    }
    return ( nearest != nullptr ? switch_fork::leaving_path( nearest->GetPath(), Track->SwitchExtension->CurrentIndex ) : -1 );
}

double TController::TableTrackLength( TTrack const *Track ) const
{
    if( auto const path { TableTrainPath( Track ) }; path >= 0 ) {
        return Track->SwitchExtension->Segments[ path ]->GetLength();
    }
    return Track->Length();
}

bool TController::TableSwitchThrownUnder( TTrack const *Track ) const
{
    if( Track == nullptr
     || Track->eType != tt_Switch
     || Track->SwitchExtension == nullptr
     || pVehicles[ VehicleEnd::front ] == nullptr ) {
        return false;
    }
    auto onswitch { false };
    for( auto const *vehicle { pVehicles[ VehicleEnd::front ] }; vehicle != nullptr; vehicle = vehicle->Next() ) {
        onswitch = onswitch || vehicle->Axle0.GetTrack() == Track || vehicle->Axle1.GetTrack() == Track;
        if( vehicle == pVehicles[ VehicleEnd::rear ] ) {
            break;
        }
    }
    if( onswitch ) {
        // the axles on it keep their way: it matters when the one nearest the head is on the other way now. the wheels
        // running onto it from the frog end set it to their own way
        return TableTrainPath( Track ) >= 0;
    }
    // none on it: the head of the train runs onto it yet, unless the train is past it, and then the axles that ran over
    // it last remember it. an axle keeps only the last few switches, so in a long train past a ladder of switches the
    // head may have forgotten one its rear has only just left: the vehicles nearest the switch decide
    for( auto const *vehicle { pVehicles[ VehicleEnd::front ] }; vehicle != nullptr; vehicle = vehicle->Next() ) {
        if( vehicle->Axle0.PathOf( Track ).has_value()
         || vehicle->Axle1.PathOf( Track ).has_value() ) {
            return false;
        }
        if( vehicle == pVehicles[ VehicleEnd::rear ] ) {
            break;
        }
    }
    return true;
}

// finds point of specified track nearest to specified event. returns: distance to that point from the specified end of the track
// GE#665: move this to file with all generic routines, too easy to forget it's here and it may come useful
double
ProjectEventOnTrack( basic_event const *Event, TTrack const *Track, double const Direction ) {

    auto const segment = Track->CurrentSegment();
    auto const nearestpoint = segment->find_nearest_point( Event->input_location() );
    return Direction > 0 ? nearestpoint * segment->GetLength() : // measure from point1
	                       (1.0 - nearestpoint) * segment->GetLength(); // measure from point2
};

double GetDistanceToEvent(TTrack const *track, basic_event const *event, double scan_dir, double start_dist, int iter, bool back);

namespace
{

// walks along the segment in steps, from the end the scan starts at, for as long as it gets nearer the position.
// segmentPosition is left a step past the nearest place found. returns the number of the steps made
int findNearestSample( TSegment const *segment, glm::dvec3 const &eventPosition, double const scanDirection, double const step, double &segmentPosition )
{
    double len1;
    double len2;
    int krok = 0; // krok obliczeniowy do sprawdzania czy odwracamy
	len2 = glm::length2(eventPosition - segment->FastGetPoint(segmentPosition));
    do
    {
        len1 = len2;
        segmentPosition += scanDirection > 0 ? step : -step;
		len2 = glm::length2(eventPosition - segment->FastGetPoint(segmentPosition));
        ++krok;
    } while (len1 > len2 && segmentPosition >= step && segmentPosition <= 1.0 - step);
    return krok;
}

// the distance to the place found on the segment, measured the way the scan goes
double distanceOnSegment( TSegment const *segment, double segmentPosition, double const scanDirection, double const step, double startDistance, bool const back )
{
    segmentPosition -= scanDirection > 0 ? step : -step; //trzeba wrócić do pozycji len1
    segmentPosition = scanDirection < 0 ? 1 - segmentPosition : segmentPosition;
    segmentPosition = back ? 1 - segmentPosition : segmentPosition; // odwracamy jeśli idzie do tyłu
    startDistance -= back ? segment->GetLength() : 0;
    return startDistance + segment->GetLength() * segmentPosition;
}

// the way from the entry of the crossroads to the event beside one of the roads out of it, 0 if there's none beside them.
// the route through the crossroads isn't picked yet, so the road is the one the event lies by, and the way across is taken straight.
// Inner is a place on the road we come by a little before its end at Entry
double distanceBeyondCrossroads( TTrack const &crossroads, glm::dvec3 const &inner, glm::dvec3 const &entry, glm::dvec3 const &eventPosition )
{
    // a signal at the corner before the crossroads lies by a road to the side, too, and is to be stopped at before them: the
    // ones beyond them are well past the end of our road, the way it goes
    auto const beyond { 3.0 }; // [m]
    if( auto const ahead { entry - inner };
        glm::dot( eventPosition - entry, ahead ) < beyond * glm::length( ahead ) ) {
        return 0.0;
    }
    auto const roadside { 15.0 }; // [m] from the axis of a road, how far an event of it may lie
    auto distance { 0.0 };
    auto nearest { roadside };
    auto const &extension { *crossroads.SwitchExtension };
    for( auto const *road : { extension.pPrevs[ 0 ], extension.pNexts[ 0 ], extension.pPrevs[ 1 ], extension.pNexts[ 1 ] } ) {
        if( road == nullptr || road->CurrentSegment() == nullptr ) { continue; }
        auto const segment { road->CurrentSegment() };
        auto const start { segment->FastGetPoint_0() };
        auto const end { segment->FastGetPoint_1() };
        if( std::min( glm::distance( start, entry ), glm::distance( end, entry ) ) < 0.1 ) { continue; } // the road we come by
        auto const frompoint1 { glm::distance( start, entry ) < glm::distance( end, entry ) };
        auto const position { segment->find_nearest_point( eventPosition ) };
        auto const along { ( frompoint1 ? position : 1.0 - position ) * segment->GetLength() };
        auto const aside { glm::distance( segment->FastGetPoint( position ), eventPosition ) };
        if( along < 1.0 || aside >= nearest ) { continue; } // on the crossroads or before it, or beside another road
        nearest = aside;
        distance = glm::distance( entry, frompoint1 ? start : end ) + along;
    }
    return distance;
}

// the event isn't beside the scanned track: the search goes on along the track connected to it
double distanceOnNextTrack( TTrack const *track, basic_event const *event, double const scanDirection, double startDistance, int iteration, int const steps, double const segmentLength )
{
    startDistance += 1 == steps ? 0 : segmentLength;
    if( track != nullptr
     && track->eType == tt_Cross ) {
        // the scan is made before the route through the crossroads is picked, so it doesn't go on past the roads out of them
        // (distanceBeyondCrossroads() adds the way to an event beside one of those)
        return startDistance;
    }
    else {
        return GetDistanceToEvent( track, event, scanDirection, startDistance, ++iteration, 1 == steps ? true : false );
    }
}

} // namespace

double GetDistanceToEvent(TTrack const *track, basic_event const *event, double scan_dir, double start_dist, int iter = 0, bool back = false)
{
    if( track == nullptr ) { return start_dist; }

    auto const segment = track->CurrentSegment();
    auto const pos_event = event->input_location();
    double sd = scan_dir;
    double seg_len = scan_dir > 0 ? 0.0 : 1.0;
    double const dzielnik = 1.0 / segment->GetLength();// rozdzielczosc mniej wiecej 1m
    int const krok { findNearestSample( segment.get(), pos_event, scan_dir, dzielnik, seg_len ) };
    //trzeba sprawdzić czy seg_len nie osiągnął skrajnych wartości, bo wtedy
    // trzeba sprawdzić tor obok
    if (1 == krok)
        sd = -sd; // jeśli tylko jeden krok tzn, że event przy poprzednim sprawdzaym torze
    if ((1 == krok || seg_len <= dzielnik || seg_len > 1.0 - dzielnik) && iter < 3)
    { // przejście na inny tor
        auto const trackend { sd > 0 ? segment->FastGetPoint_1() : segment->FastGetPoint_0() };
        auto const beforeend { segment->FastGetPoint( sd > 0 ? 1.0 - dzielnik : dzielnik ) };
        track = track->Connected(int(sd), sd);
        double const segmentlength { back ? -segment->GetLength() : segment->GetLength() };
        auto const crossed { 1 != krok && track != nullptr && track->eType == tt_Cross ? distanceBeyondCrossroads( *track, beforeend, trackend, pos_event ) : 0.0 };
        // back from the start of the scanned track the distances are negative, and so is the way across
        return ( back ? -crossed : crossed ) + distanceOnNextTrack( track, event, sd, start_dist, iter, krok, segmentlength );
    }
    else
    { // obliczenie mojego toru
        return distanceOnSegment( segment.get(), seg_len, scan_dir, dzielnik, start_dist, back );
    }
};
namespace
{


// the low 4 bits of a number as a number -8..7, as the route of a crossing was read from the top of the flags
int signedNibble(unsigned const value)
{
    auto const nibble{static_cast<int>(value & 0xf)};
    return nibble >= 8 ? nibble - 16 : nibble;
}

} // namespace

//---------------------------------------------------------------------------

bool TController::holds( std::function<bool( TTrack const * )> const &Track, std::function<bool( basic_event const * )> const &Event ) const
{
    auto const track = [ &Track ]( TTrack const *Path ) { return Path != nullptr && Track( Path ); };
    auto const eventHeld = [ &Event ]( basic_event const *Item ) { return Item != nullptr && Event( Item ); };
    return track( tLast ) || eventHeld( eSignSkip ) || eventHeld( eSignNext )
        || std::ranges::any_of( sSpeedTable, [ &track, &eventHeld ]( TSpeedPos const &Point ) { return track( Point.trTrack ) || eventHeld( Point.evEvent ); } );
}

void TController::forget_route()
{
    TableClear();
    eSignNext = nullptr;
}

void TController::TableClear()
{ // wyczyszczenie tablicy
    sSpeedTable.clear();
    iLast = -1;
    iTableDirection = 0; // nieznany
    tLast = nullptr;
    fLastVel = -1.0;
    SemNextIndex = npos;
    SemNextStopIndex = npos;
    eSignSkip = nullptr; // nic nie pomijamy
};

std::vector<basic_event *> TController::CheckTrackEvent( TTrack const *Track, double const fDirection ) const
{ // sprawdzanie eventów na podanym torze do podstawowego skanowania
    std::vector<basic_event *> events;
    auto const &eventsequence { ( fDirection > 0 ? Track->m_events2 : Track->m_events1 ) };
    for( auto const &[ eventname, passingEvent ] : eventsequence ) {
        if( passingEvent != nullptr
         && passingEvent->m_passive ) {
            events.emplace_back( passingEvent );
        }
    }
    return events;
}

void TController::TableAddNew()
{ // zwiększenie użytej tabelki o jeden rekord
    sSpeedTable.emplace_back(); // add a new slot
    iLast = static_cast<int>(sSpeedTable.size() - 1);
};

bool TController::TableNotFound(basic_event const *Event, double const Distance ) const
{ // sprawdzenie, czy nie został już dodany do tabelki (np. podwójne W4 robi problemy)
    auto lookup =
        std::ranges::find_if(sSpeedTable,
            [Event]( TSpeedPos const &speedpoint ){
                return true == speedpoint.flags.HasAll(SpeedPointFlag::enabled | SpeedPointFlag::event) && speedpoint.evEvent == Event; } );

    if (Global.iWriteLogEnabled & 8
     && lookup != sSpeedTable.end() ) {
        WriteLog( "Speed table for " + OwnerName() + " already contains event " + lookup->evEvent->m_name );
    }

    // ignore duplicates which seem to be reasonably apart from each other, on account of looping tracks
    // NOTE: since supplied distance is only rough approximation of distance to the event, we're using large safety margin
    return lookup == sSpeedTable.end() || Distance - lookup->fDist > 100.0;
};

// where TableTraceRoute() is with its scan
struct TController::RouteTraceState {
    TTrack *&track; // zaczynamy od ostatniego analizowanego toru
    double &trackLength; // długość aktualnego toru (krótsza dla pierwszego)
    double &currentDistance; // aktualna przeskanowana długość
    double &lastDirection;
    double &scanDistance;
    int startRoute { 0 }; // the way through the crossroads the scan starts on, its sign the direction; 0 on any other track
};

// the scan starts anew from the track under the vehicle, after a change of the direction
void TController::traceRouteStart( RouteTraceState &state, TDynamicObject *vehicle ) {
    TableClear();
    if( VelSignalLast == 0.0 ) {
        // don't allow potential red light overrun keep us from reversing
        VelSignalLast = -1.0;
    }
    // the signal the speed is from is of the other direction: the speed no longer waits for the next signal to end it
    signalSpeedEnd = signal_scope::SpeedEnd::unknown;
    iTableDirection = iDirection; // ustalenie w jakim kierunku jest wypełniana tabelka względem pojazdu
    state.track = vehicle->GetTrack(); // odcinek, na którym stoi
    state.trackLength = vehicle->RaTranslationGet(); // pozycja na tym torze (odległość od Point1)
    state.lastDirection = vehicle->DirectionGet() * vehicle->RaDirectionGet(); // ustalenie kierunku skanowania na torze
    if( state.track->eType == tt_Cross ) {
        // the way through the crossroads is the one the vehicle is on, not one to pick. the crossroads keeps the way picked last,
        // which may be of another vehicle: it's set back, as the distances below are measured along it
        auto const &axle { vehicle->Axle0.GetTrack() == state.track ? vehicle->Axle0 : vehicle->Axle1 }; // both take the same way
        auto const way { std::max( 1, std::abs( axle.Path() ) ) };
        state.startRoute = ( state.lastDirection < 0.0 ? -way : way );
        state.track->SwitchForced( way - 1, nullptr );
    }
    if( state.lastDirection < 0.0 ) {
        // jeśli w kierunku Point2 toru
        state.trackLength = TableTrackLength( state.track ) - state.trackLength; // przeskanowana zostanie odległość do Point2
    }
    // account for the fact tracing begins from active axle, not the actual front of the vehicle
    // NOTE: position of the couplers is modified by track offset, but the axles ain't, so we need to account for this as well
    state.trackLength -= glm::length(
        vehicle->AxlePositionGet()
        - vehicle->RearPosition()
        + vehicle->VectorLeft() * vehicle->physics->OffsetTrackH() );
    // aktualna odległość ma być ujemna gdyż jesteśmy na końcu składu
    state.currentDistance = -fLength - state.trackLength;
    state.trackLength = TableTrackLength( state.track ); //skasowanie zmian w zmiennej żeby poprawnie liczyło w dalszych krokach
    MoveDistanceReset(); // AI startuje 1s po zaczęciu jazdy i mógł już coś przejechać
}

// resets an index which points past the end of the speed table, and reports it
void TController::dropStaleTableIndex( std::size_t &index, std::string_view const name, double const scanDistance ) const {
    if( index == npos
     || index < sSpeedTable.size() ) {
        return;
    }
    ErrorLog( std::format(
        "Speed table for {}: {} {} points past the end of the table ({} records), last track {} at {:.1f} m, scan range {:.1f} m; reset",
        OwnerName(), name, index, sSpeedTable.size(),
        ( iLast >= 0 && sSpeedTable[ iLast ].trTrack != nullptr ? sSpeedTable[ iLast ].trTrack->name() : "none" ),
        ( iLast >= 0 ? sSpeedTable[ iLast ].fDist : 0.0 ), scanDistance ) );
    index = npos;
}

// the scan goes on from the last track of the speed table. returns false when there's nothing to scan
bool TController::traceRouteContinue( RouteTraceState &state ) {
    if( iTableDirection == 0 ) { return false; }
    // NOTE: belt and braces; TablePurger() used to leave these pointing past the end of the table.
    // nothing is known to do that any more, so say so when it happens
    dropStaleTableIndex( SemNextIndex, "SemNextIndex", state.scanDistance );
    dropStaleTableIndex( SemNextStopIndex, "SemNextStopIndex", state.scanDistance );
    // kontynuacja skanowania od ostatnio sprawdzonego toru (w ostatniej pozycji zawsze jest tor)
    if( SemNextStopIndex != npos
     && sSpeedTable[SemNextStopIndex].fVelNext == 0.0 ) {
        using enum SpeedPointFlag;
        // znaleziono semafor lub tarczę lub tor z prędkością zero, trzeba sprawdzić czy to nadał semafor
        // jeśli jest następny semafor to sprawdzamy czy to on nadał zero
        if( OrderCurrentGet() & DriverOrder::obeyTrain
         && sSpeedTable[SemNextStopIndex].flags & signal ) {
            return false;
        }
        else {
            if( false == OrderCurrentGet().HasAny(trainOrders)
             && sSpeedTable[SemNextStopIndex].flags & (signal | shuntSignal | outsideStation) ) {
                return false;
            }
        }
    }

    auto &lastspeedpoint = sSpeedTable[ iLast ];
    state.track = lastspeedpoint.trTrack;
    assert( state.track != nullptr );
    if( lastspeedpoint.flags.HasAll( SpeedPointFlag::track ) && ( state.track->iCategoryFlag & 1 ) != 0 ) {
        // a simulation saved before the end of the railway had an entry of its own has it as a flag of the last track
        lastspeedpoint.flags = lastspeedpoint.flags.Without( SpeedPointFlag::trackEnd );
    }
    // flaga ustawiona, gdy Point2 toru jest blizej
    state.lastDirection = lastspeedpoint.flags.HasAny(SpeedPointFlag::reverse) ? -1.0 : 1.0;
    state.currentDistance = lastspeedpoint.fDist; // aktualna odleglosc do jego Point1
    state.trackLength = TableTrackLength( state.track );
    return true;
}

// an event found which tells the train to stop: the scan ends at it
void TController::traceRouteStopSignal( RouteTraceState &state, TSpeedPos const &newSpeedPoint ) {
    state.scanDistance = newSpeedPoint.fDist; // jeśli sygnał stop, to nie ma potrzeby dalej skanować
    SemNextStopIndex = iLast;
    if (SemNextIndex == npos)
    {
        SemNextIndex = iLast;
    }
    if (Global.iWriteLogEnabled & 8)
    {
        WriteLog("(stop signal from " + (SemNextStopIndex != npos ? sSpeedTable[SemNextStopIndex].GetName() : "unknown semaphor") + ")");
    }
}

// an event found which lets the train go on
void TController::traceRouteForwardSignal( TSpeedPos const &newSpeedPoint ) {
    if (true == newSpeedPoint.IsProperSemaphor(OrderCurrentGet()) && SemNextIndex == npos)
    {
        SemNextIndex = iLast; // sprawdzamy czy pierwszy na drodze
    }
    if (Global.iWriteLogEnabled & 8)
    {
        WriteLog("(forward signal for " + (SemNextIndex != npos ? sSpeedTable[SemNextIndex].GetName() : "unknown semaphor") + ")");
    }
}

// puts an event of the scanned track into the speed table
void TController::traceRouteEvent( RouteTraceState &state, basic_event *routeEvent ) {
    // jeśli nie ma
    TableAddNew();

    if (Global.iWriteLogEnabled & 8)
    {
        WriteLog("Speed table for " + OwnerName() + " found new event, " + routeEvent->m_name);
    }
    auto &newspeedpoint = sSpeedTable[iLast];
    // an order of a road junction or a level crossing lies on the lane it's on. it's measured along that lane: the search
    // for the events beside the track goes in steps of about a metre, and misplaces the ones on lanes shorter than a few metres
    auto const eventdistance{
        typeid( *routeEvent ) == typeid( road_order ) ?
            state.currentDistance + ProjectEventOnTrack( routeEvent, state.track, state.lastDirection ) :
            GetDistanceToEvent( state.track, routeEvent, state.lastDirection, state.currentDistance ) };
    auto const isstop { newspeedpoint.Set(routeEvent, eventdistance, fLength, OrderCurrentGet(), occupied->Vel < EU07_AI_NOMOVEMENT) };
    auto const isexempt { exempt_from_order( newspeedpoint ) };
    if( isstop && false == isexempt )
    {

        traceRouteStopSignal( state, newspeedpoint );
    }
    else
    {
        traceRouteForwardSignal( newspeedpoint );
    }
}

// puts the events of the scanned track into the speed table
void TController::traceRouteEvents( RouteTraceState &state ) {
    auto const events { CheckTrackEvent( state.track, state.lastDirection ) };
    for( auto *pEvent : events ) {
        if( pEvent != nullptr && TableNotFound(pEvent, state.currentDistance) ) // jeśli jest semafor na tym torze
        { // trzeba sprawdzić tabelkę, bo dodawanie drugi raz tego samego przystanku nie jest korzystne
            traceRouteEvent( state, pEvent );
        }
    } // event dodajemy najpierw, żeby móc sprawdzić, czy tor został dodany po odczytaniu prędkości następnego
}

// picks the way through a crossing just put into the speed table
void TController::traceRouteCrossing( RouteTraceState &state ) {
    // na skrzyżowaniach trzeba wybrać segment, po którym pojedzie pojazd
    // dopiero tutaj jest ustalany kierunek segmentu na skrzyżowaniu
    // NOTE: a human driver no longer picks the route with the arrow keys, as that broke multiplayer;
    // the track draws it from its route weights for everyone
    // at a bay for the buses the ones driven by the AI turn into it, and nobody else does
    auto const stops { state.track->m_busroute != 0 && aiControlled && pVehicle->physics->IsPublicTransport() };
    // with no track before the crossroads the scan starts on them, and the vehicle has its way already
    auto route { state.startRoute };
    if( tLast != nullptr ) {
        auto const entry { state.lastDirection < 0 ? tLast->iPrevDirection : tLast->iNextDirection };
        route = state.track->CrossSegment( entry, stops ? state.track->m_busroute : state.track->RouteDraw() );
    }
    sSpeedTable[iLast].crossRoute = signedNibble( ( static_cast<unsigned>( sSpeedTable[iLast].crossRoute ) | static_cast<unsigned>( route ) ) & 0xf ); // ostatnie 4 bity pola flag
    sSpeedTable[iLast].flags = sSpeedTable[iLast].flags.Without(SpeedPointFlag::reverse); // usunięcie flagi kierunku, bo może być błędna
    if (sSpeedTable[iLast].crossRoute < 0) {
        sSpeedTable[iLast].flags |= SpeedPointFlag::reverse; // ustawienie flagi kierunku na podstawie wybranego segmentu
    }
    if (int(state.lastDirection) * sSpeedTable[iLast].LegacyFlagsValue() < 0) {
        state.lastDirection = -state.lastDirection;
    }
    // read with the track, before the route was picked, it's the length of the way the last vehicle took
    state.trackLength = TableTrackLength( state.track );
}

double TController::curveSpeedLimit( TTrack const &Track ) const {
    if( Global.derailment != GlobalSimulation::derailment_model::physical
     || false == aiControlled
     || ( Track.iCategoryFlag & 1 ) == 0
     || Track.eType != tt_Normal
     || Track.velocity_limit() >= 0.0 ) {
        return -1.0;
    }
    derailment::track_state curve;
    curve.radius = Track.TightestRadius();
    if( curve.radius == 0.0 ) {
        return -1.0;
    }
    // with the cant both ends have at the least, as physics.trackcheck takes it
    auto roll1 { 0.f };
    auto roll2 { 0.f };
    Track.Segment->GetRolls( roll1, roll2 );
    curve.cant = std::min( std::abs( roll1 ), std::abs( roll2 ) );
    curve.gauge = Track.fTrackWidth;
    // a curve which takes the consist at the trusted speed of its top speed needs no limit
    auto const fastest { derailment::trusted_speed( fVelMax ).value_or( 720.0 ) / 3.6 };
    auto limit { -1.0 };
    for( auto const *vehicle = pVehicles[ VehicleEnd::front ]; vehicle != nullptr; vehicle = vehicle->Next() ) {
        auto const speed { derailment::curve_speed( vehicle->physics->DerailmentState(), curve, fastest ) };
        if( false == speed.has_value() ) {
            continue;
        }
        if( auto const vehiclelimit { derailment::curve_limit( *speed * 3.6 ) }; vehiclelimit.has_value() ) {
            limit = min_speed( limit, *vehiclelimit );
        }
    }
    return limit;
}

void TController::limitCurves() {
    for( auto &point : sSpeedTable ) {
        if( point.flags.HasAll( SpeedPointFlag::track ) && point.trTrack != nullptr ) {
            point.LimitCurve( curveSpeedLimit( *point.trTrack ) );
        }
    }
}

// a track the scan gets to for the first time: its events, and the track itself where it matters for the driving
void TController::traceRouteNewTrack( RouteTraceState &state ) {
    using enum SpeedPointFlag;
    if( Global.iWriteLogEnabled & 8 ) {
        WriteLog( "Speed table for " + OwnerName() + " tracing through track " + state.track->name() );
    }

    traceRouteEvents( state );

    // physics.derailment new: a curve without a limit the AI is to slow down for counts like a limit
    auto const curvelimit { curveSpeedLimit( *state.track ) };
    if( state.track->VelocityGet() == 0.0 // zatrzymanie
     || state.track->iAction // jeśli tor ma własności istotne dla skanowania
     || ( Global.AIPowerlessAhead && state.track->fOverhead >= 0.f ) // the current is shut off before it
     || state.track->VelocityGet() != fLastVel ) // następuje zmiana prędkości
    { // odcinek dodajemy do tabelki, gdy jest istotny dla ruchu
        TableAddNew();
        sSpeedTable[ iLast ].Set(
            state.track, state.currentDistance,
            state.lastDirection < 0 ? enabled | reverse : enabled ); // dodanie odcinka do tabelki z flagą kierunku wejścia
        sSpeedTable[ iLast ].LimitCurve( curvelimit );
        if (state.track->eType == tt_Cross) {
            traceRouteCrossing( state );
        }
    }
    else if ( state.track->fRadius != 0.0 // odległość na łuku lepiej aproksymować cięciwami
              || tLast != nullptr && tLast->fRadius != 0.0 // koniec łuku też jest istotny
              || curvelimit >= 0.0)
    { // albo dla liczenia odległości przy pomocy cięciw - te usuwać po przejechaniu
      // dodanie odcinka do tabelki
        TableAddNew();
        sSpeedTable[iLast].Set(state.track, state.currentDistance, state.lastDirection < 0 ? enabled | curve | reverse : enabled | curve);
        sSpeedTable[ iLast ].LimitCurve( curvelimit );
    }
}

// the scan moved on to the next track: the track left behind goes into the speed table where the speed limit rises
void TController::traceRouteNextTrack( RouteTraceState &state ) {
    if( iLast != -1 && sSpeedTable[ iLast ].IsTrackEnd() ) {
        // the railway doesn't end there any more, a turntable has joined it or a switch was thrown
        sSpeedTable.pop_back();
        --iLast;
    }
    if( tLast != nullptr && tLast->VelocityGet() > 0 && (tLast->VelocityGet() < state.track->VelocityGet() || state.track->VelocityGet() < 0) ) {
using enum SpeedPointFlag;

        if (iLast != -1 && sSpeedTable[iLast].trTrack == tLast)
        {
            // if the track is already in the table we only need to mark it as relevant
            sSpeedTable[iLast].flags |= enabled;
        }
        else
        {
            // otherwise add it
            TableAddNew();
            auto const joinedDirection{state.lastDirection > 0 ? state.track->iPrevDirection : state.track->iNextDirection};
            sSpeedTable[iLast].Set(tLast,
                                   state.currentDistance - state.trackLength, // by now the current distance points to beginning of next track
                                   joinedDirection ? enabled : enabled | reverse);
            sSpeedTable[ iLast ].LimitCurve( curveSpeedLimit( *tLast ) );
        }
    }
    // zwiększenie skanowanej odległości tylko jeśli istnieje dalszy tor
    state.trackLength = TableTrackLength( state.track );
}

// no track follows the last one of the railway: the end gets an entry of its own past it, as the place to stop at
void TController::traceRouteRailwayEnd( RouteTraceState const &state ) {
    using enum SpeedPointFlag;
    if( iLast != -1 && sSpeedTable[ iLast ].IsTrackEnd() ) {
        // known already. a switch with nothing past either of its ways may have been thrown
        sSpeedTable[ iLast ].fPointDist = tLast->Length();
        return;
    }
    auto const isreversed { state.lastDirection < 0 };
    if( iLast != -1 && sSpeedTable[ iLast ].trTrack == tLast ) {
        // portals aren't exactly track ends, but teleport devices
        if( TestFlag( tLast->iCategoryFlag, 0x100 ) ) { return; }
        sSpeedTable[ iLast ].flags |= enabled;
    }
    else {
        TableAddNew();
        sSpeedTable[ iLast ].Set(
            tLast, state.currentDistance - state.trackLength, // by now the current distance points past the last track
            isreversed ? enabled | reverse : enabled );
    }
    sSpeedTable[ iLast ].LimitCurve( curveSpeedLimit( *tLast ) );
    auto const lasttrackdistance { sSpeedTable[ iLast ].fDist };
    TableAddNew();
    sSpeedTable[ iLast ].SetTrackEnd( tLast, lasttrackdistance, isreversed );
}

// no track follows: a railway ends with an entry of its own, a road with its last track
void TController::traceRouteEnd( RouteTraceState const &state ) {
    using enum SpeedPointFlag;
    if( ( tLast->iCategoryFlag & 1 ) != 0 ) {
        traceRouteRailwayEnd( state );
        return;
    }
    if( iLast == -1
     || ( false == sSpeedTable[iLast].flags.HasAll(enabled | trackEnd)
       && sSpeedTable[iLast].trTrack != tLast ) ) {
        // only if we haven't already marked end of the track and if the new track doesn't duplicate last one
        // zapisanie ostatniego sprawdzonego toru
        TableAddNew();
        sSpeedTable[iLast].Set(
            tLast, state.currentDistance - state.trackLength, // by now the current distance points to beginning of next track,
            state.lastDirection < 0 ? enabled | trackEnd | reverse : enabled | trackEnd);
        sSpeedTable[ iLast ].LimitCurve( curveSpeedLimit( *tLast ) );
    }
    else if( sSpeedTable[iLast].trTrack == tLast && false == TestFlag(sSpeedTable[iLast].trTrack->iCategoryFlag, 0x100) ) {
        // otherwise just mark the last added track as the final one
        // TODO: investigate exactly how we can wind up not marking the last existing track as actual end
        // don't mark portals, as these aren't exactly track ends, but teleport devices
        sSpeedTable[iLast].flags |= enabled | trackEnd;
        sSpeedTable[ iLast ].LimitCurve( curveSpeedLimit( *sSpeedTable[ iLast ].trTrack ) );
    }
}

void TController::TableTraceRoute(double fDistance, TDynamicObject *scannedVehicle)
{ // skanowanie trajektorii na odległość (fDistance) od (scannedVehicle) w kierunku przodu składu i
    // uzupełnianie tabelki

    TTrack *pTrack{ nullptr }; // zaczynamy od ostatniego analizowanego toru
    double fTrackLength{ 0.0 }; // długość aktualnego toru (krótsza dla pierwszego)
    double fCurrentDistance{ 0.0 }; // aktualna przeskanowana długość
    double fLastDir{ 0.0 };
    RouteTraceState state { pTrack, fTrackLength, fCurrentDistance, fLastDir, fDistance };

    if (iTableDirection != iDirection ) {
        // jeśli zmiana kierunku, zaczynamy od toru ze wskazanym pojazdem
        traceRouteStart( state, scannedVehicle );
    }
    else {
        if( false == traceRouteContinue( state ) ) { return; }
    }

    if( iTableDirection == 0 ) {
        // don't bother
        return;
    }

    while (fCurrentDistance < fDistance)
    {
        if (pTrack != tLast) // ostatni zapisany w tabelce nie był jeszcze sprawdzony
        { // jeśli tor nie był jeszcze sprawdzany
            traceRouteNewTrack( state );
        }

        fCurrentDistance += fTrackLength; // doliczenie kolejnego odcinka do przeskanowanej długości
        tLast = pTrack; // odhaczenie, że sprawdzony
        fLastVel = pTrack->VelocityGet(); // prędkość na poprzednio sprawdzonym odcinku
        // a switch thrown under the train is left by the way the train runs on
        pTrack = pTrack->Connected(
            pTrack->eType == tt_Cross ? sSpeedTable[iLast].crossRoute : static_cast<int>(fLastDir),
            fLastDir, TableTrainPath( pTrack )); // może być NULL

        if (pTrack != nullptr )
        { // jeśli kolejny istnieje
            traceRouteNextTrack( state );
        }
        else
        { // definitywny koniec skanowania, chyba że dalej puszczamy samochód po gruncie...
            traceRouteEnd( state );
            // to ostatnia pozycja, bo NULL nic nie da, a może się podpiąć obrotnica, czy jakieś transportery
            return;
        }
    }
    // zapisanie ostatniego sprawdzonego toru
    TableAddNew();
    sSpeedTable[ iLast ].Set(
        pTrack, fCurrentDistance,
        fLastDir < 0 ? SpeedPointFlag::none | SpeedPointFlag::reverse : SpeedPointFlag::none );
};

// a switch of the speed table changed: drops what the table has behind it and scans from it anew
void TController::tableRescanFrom( int const index, double const scanDistance ) {
    if( Global.iWriteLogEnabled & 8 ) {
        WriteLog( "Speed table for " + OwnerName() + " detected switch change at " + sSpeedTable[ index ].trTrack->name() + " (generating fresh trace)" );
    }
    // usuwamy wszystko za tym torem
    while (sSpeedTable.back().trTrack != sSpeedTable[index].trTrack)
    { // usuwamy wszystko dopóki nie trafimy na tą zwrotnicę
        sSpeedTable.pop_back();
        --iLast;
    }
    // a semaphor recorded beyond the switch went away with the discarded entries
    if( SemNextIndex != npos
     && SemNextIndex >= sSpeedTable.size() ) {
        SemNextIndex = npos;
    }
    if( SemNextStopIndex != npos
     && SemNextStopIndex >= sSpeedTable.size() ) {
        SemNextStopIndex = npos;
    }
    tLast = sSpeedTable[ index ].trTrack;
    TableTraceRoute( scanDistance, pVehicles[ VehicleEnd::rear ] );
    TableSort();
}

// a track or an event of the speed table the train has run past stops counting
void TController::tableCheckPassedPoint( int const index ) {
    using enum SpeedPointFlag;
    auto const &point { sSpeedTable[ index ] };
    if (sSpeedTable[index].flags & track) // jeśli odcinek
    {
        if( sSpeedTable[ index ].fDist + sSpeedTable[ index ].trTrack->Length() < -fLength ) // a skład wyjechał całą długością poza
        { // degradacja pozycji
            sSpeedTable[index].flags = sSpeedTable[index].flags.Without(enabled); // nie liczy się
        }
        else if( sSpeedTable[index].crossRoute == 0 && ( sSpeedTable[index].flags & ( elapsed | switchTrack ) ) == elapsed && sSpeedTable[index].fVelNext < 0
              && powerlessAt( point ) == powerless_section::Running::usual ) {
            // jest z tyłu (najechany) i nie jest zwrotnicą ani skrzyżowaniem
            // a nie ma ograniczenia prędkości
            sSpeedTable[index].ResetFlags(); // to nie ma go po co trzymać (odtykacz usunie ze środka)
        }
    }
    else if (sSpeedTable[index].flags & event && false == sSpeedTable[index].flags.HasAny(pointSpeed) && sSpeedTable[index].fDist < (typeid(*point.evEvent) == typeid(putvalues_event) ? -fLength : 0) && occupied->CategoryFlag == 2 &&
             sSpeedTable[index].fDist < -0.75) // jeśli event
    {
        // jeśli jest z tyłu
        // pociąg staje zawsze, a samochód tylko jeśli nie przejedzie całą długością (może być zaskoczony zmianą)
        sSpeedTable[index].flags = sSpeedTable[index].flags.Without(enabled); // degradacja pozycji dla samochodu;
        release_passed_order( point );
        // semafory usuwane tylko przy sprawdzaniu, bo wysyłają komendy
    }
}

// updates a position of the speed table. returns true when the table was scanned anew, so the positions after it are new
bool TController::tableCheckPoint( int const index, double const scanDistance ) {
    using enum SpeedPointFlag;
    if (sSpeedTable[index].flags & enabled) // jeśli pozycja istotna
    {
        auto const passedbefore { sSpeedTable[ index ].flags.HasAll(elapsed) };
        auto const switchbefore { sSpeedTable[ index ].flags.HasAll( switchState ) };
        auto rescan { sSpeedTable[ index ].Update() };
        exempt_from_order( sSpeedTable[ index ] );
        if( false == rescan
         && sSpeedTable[ index ].flags.HasAll( switchTrack )
         && sSpeedTable[ index ].flags.HasAll( switchState ) != switchbefore ) {
            // a switch the front of the train is past: thrown under it, or before the axles of its head
            rescan = TableSwitchThrownUnder( sSpeedTable[ index ].trTrack );
        }
        if( rescan )
        {
            tableRescanFrom( index, scanDistance );
            // nie kontynuujemy pętli, trzeba doskanować ciąg dalszy
            return true;
        }
        // a switch is a track, the update of a signal never ends the loop above
        CheckSignalPassed( sSpeedTable[ index ], passedbefore );
        tableCheckPassedPoint( index );
    }
    return false;
}

void TController::TableCheck(double fDistance)
{ // przeliczenie odległości w tabelce, ewentualnie doskanowanie (bez analizy prędkości itp.)
    if( iTableDirection != iDirection ) {
        // jak zmiana kierunku, to skanujemy od końca składu
        TableTraceRoute( fDistance, pVehicles[ VehicleEnd::rear ] );
        TableSort();
    }
    else if (iTableDirection)
    { // trzeba sprawdzić, czy coś się zmieniło
        auto const distance = MoveDistanceGet();
        for (auto &sp : sSpeedTable) {
            // aktualizacja odległości dla wszystkich pozycji tabeli
            sp.UpdateDistance(distance);
        }
        MoveDistanceReset(); // kasowanie odległości po aktualizacji tabelki
        for( int i = 0; i < iLast; ++i )
        { // aktualizacja rekordów z wyjątkiem ostatniego
            if( tableCheckPoint( i, fDistance ) ) { break; }
        }
        auto const lastpassedbefore { sSpeedTable[ iLast ].flags.HasAll(SpeedPointFlag::elapsed) };
        sSpeedTable[iLast].Update(); // aktualizacja ostatniego
        exempt_from_order( sSpeedTable[ iLast ] );
        // a signal at stop often is the last, the scan doesn't go past it
        CheckSignalPassed( sSpeedTable[ iLast ], lastpassedbefore );
        if( sSpeedTable[ iLast ].fDist < fDistance ) {
            TableTraceRoute( fDistance, pVehicles[ VehicleEnd::rear ] ); // doskanowanie dalszego odcinka
            TableSort();
        }
        // garbage collection
        TablePurger();
    }
};
namespace
{


// the position is a signal showing stop (SetVelocity 0 0). SetVelocity 0 x on automatic block isn't: it may be passed after a stop
bool is_signal_at_stop( TSpeedPos const &Point )
{
    using enum SpeedPointFlag;
    return Point.flags.HasAll(event)
        && Point.flags.HasAll(signal)
        && false == Point.flags.HasAll(stopOnAutomaticBlock)
        && std::abs( Point.fVelNext ) <= 0.0
        && Point.evEvent != nullptr;
}

// the position is a signal, a main or a shunting one: the aspect comes from its memory cell. putvalues events
// set speed limits by the track, and the flags they get don't make them signals
bool is_signal( TSpeedPos const &Point )
{
    using enum SpeedPointFlag;
    return Point.flags.HasAll(event)
        && ( Point.flags.HasAll(signal) || Point.flags.HasAll(shuntSignal) )
        && Point.evEvent != nullptr
        && typeid( *Point.evEvent ) == typeid( getvalues_event );
}

std::uint8_t passing_flags_of( TSpeedPos const &Point, double const Speedatsignal, bool const Trainmovement )
{
    std::uint8_t flags { 0 };
    auto const shunting { Point.flags.HasAll(SpeedPointFlag::shuntSignal) };
    if( shunting ) {
        flags |= blackbox::passing_flags::shunt;
    }
    // the speeds of the aspects are whole km/h, -1 for no limit; a shunting signal binds only the shunting
    if( std::abs( Speedatsignal ) < 0.5 && ( false == shunting || false == Trainmovement ) ) {
        flags |= ( Point.flags.HasAll(SpeedPointFlag::stopOnAutomaticBlock) ? blackbox::passing_flags::automatic_block : blackbox::passing_flags::at_stop );
    }
    return flags;
}

} // namespace

void TController::CheckSignalPassed( TSpeedPos const &Point, bool const Passedbefore ) const
{
    // not bSeenAhead: found already behind the head, the train stood across it or past it, it didn't pass it
    if( false == signal_passing::passed_now( Passedbefore, Point.flags.HasAll(SpeedPointFlag::elapsed), Point.bSeenAhead )
     || ( occupied->CategoryFlag & 1 ) == 0 ) { // railway only
        return;
    }
    if( is_signal_at_stop( Point ) ) {
        simulation::test().signal_passed_at_danger( OwnerName(), Point.evEvent->m_name );
    }
    if( is_signal( Point ) ) {
        // the aspect the train had of it: the table keeps it once the signal is behind, while the memory cell
        // may already show stop for the train itself, past the signal on the track it guards. the stop of an
        // automatic block signal is kept as the speed allowed after it, with a flag of its own
        auto const speedatsignal { Point.flags.HasAll(SpeedPointFlag::stopOnAutomaticBlock) ? 0.0 : Point.fVelNext };
        simulation::Blackbox.signal_passed(
            pVehicles[ VehicleEnd::front ], *Point.evEvent,
            speedatsignal, Point.evEvent->input_value( 2 ),
            occupied->Vel, -Point.fDist,
            passing_flags_of( Point, speedatsignal, false == OrderCurrentGet().HasAny( DriverOrder::shunt | DriverOrder::looseShunt ) ) );
    }
}

// the margins of the final approach of a train [m], closer than the first of which it stops at once and within the
// second of which it makes its final approach: at a passenger stop, or at a signal and anything else it stops at
std::pair<double, double>
TController::train_proximity_margins( bool const Passengerstop ) const {

    auto minproximity { 0.0 };
    auto maxproximity { 0.0 };
    if( Passengerstop ) {
        // a stop point keeps the margins its W4 parameters (head or middle of the consist,
        // platform length) were set up against
        minproximity = std::clamp(  5 + iVehicles, 10, 15 ) + ( IsCargoTrain ? 10.0 : 0.0 );
        maxproximity = std::clamp( 10 + iVehicles, 15, 40 );
    }
    else {
        // a train stops 8-15 m short of the signal whatever its length; closer than the lower
        // edge it stops at once, the braking aims at the middle of the window, 3.5 m further out
        minproximity = 8.0;
        // the final approach begins far enough out to slow from the coasting speed down to the window,
        // and at the same distance whether the train is moving or standing, so it does not flip
        // between creeping closer and holding still when it comes to a stand short of the window
        maxproximity = 50.0;
    }
    if( IsCargoTrain ) {
        // start the final approach earlier for cargo trains, their brakes react more slowly
        maxproximity += 10.0;
    }
    if( ( Global.FrictionWeatherFactor < 1.f )
     && ( iVehicles > 1 ) ) {
        // take into account weather conditions
        minproximity += 5.0;
        maxproximity += 5.0;
    }
    if( occupied->Vel < 0.1 ) {
        // jak stanie za daleko, to niech nie dociąga paru metrów
        maxproximity = std::max( maxproximity, 50.0 );
    }
    return { minproximity, maxproximity };
}
