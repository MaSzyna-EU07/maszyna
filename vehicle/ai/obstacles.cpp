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

// the obstacles and the signals behind and ahead of the train

#include "stdafx.h"
#include "vehicle/Driver.h"
#include "physics/vehicle.h"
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
#include "world/worldgeometry.h"
#include "input/keyboardinput.h"
#include <algorithm>
#include <format>
#include <ranges>
#include "vehicle/ai/internal.h"

namespace {

// the command a shunt signal behind the train with the given speed is reported as: none for a stop signal, there's no need
// to bother with it, otherwise the shunt signal itself
TCommandType
shunt_signal_behind( double const Velocity ) {

    if( Velocity == 0 ) {
        return TCommandType::cm_Unknown;
    }
    return TCommandType::cm_ShuntVelocity;
}

// the track the scan backwards goes on to from the given one, none where the tracks end. turns the direction of the scan
// round where the two tracks are joined the other way
TTrack *
nextTrackBackward( TTrack *track, double &direction ) {
    if (direction > 0)
    { // jeśli szukanie od Point1 w kierunku Point2
        if (track->iNextDirection)
            direction = -direction;
        track = track->CurrentNext(); // może być NULL
    }
    else // if (fDirection<0)
    { // jeśli szukanie od Point2 w kierunku Point1
        if (!track->iPrevDirection)
            direction = -direction;
        track = track->CurrentPrev(); // może być NULL
    }
    return track;
}

} // namespace


basic_event * TController::CheckTrackEventBackward(double fDirection, TTrack const *Track, TDynamicObject const *Vehicle, int const Eventdirection, VehicleEnd const End)
{ // sprawdzanie eventu w torze, czy jest sygnałowym - skanowanie do tyłu
    // of several signals of the track the nearest is the one which counts, whatever the order of the events of the track (eu07/maszyna#587)
    basic_event *nearest { nullptr };
    auto nearestdistance { std::numeric_limits<double>::max() };
    auto const dir{ Vehicle->VectorFront() * (double)Vehicle->DirectionGet() };
    auto const pos{ End == VehicleEnd::front ? Vehicle->RearPosition() : Vehicle->HeadPosition() };
    auto const &eventsequence { ( fDirection * Eventdirection > 0 ? Track->m_events2 : Track->m_events1 ) };
    for( auto const &[ name, event ] : eventsequence ) {
        if( event != nullptr
         && event->m_passive
         && typeid(*event) == typeid(getvalues_event) ) {
            // since we're checking for events behind us discard the sources in front of the scanning vehicle
            auto const sl{ event->input_location() }; // położenie komórki pamięci
            auto const sem{ sl - pos }; // wektor do komórki pamięci od końca składu
            auto const isahead { world_geometry::plan_dot( dir, sem ) > 0 };
            // iloczyn skalarny jest ujemny, gdy sygnał stoi z tyłu
            if( auto const distance { glm::length2( sem ) }; ( End == VehicleEnd::front ? isahead : !isahead ) && distance < nearestdistance ) {
                nearest = event;
                nearestdistance = distance;
            }
        }
    }
    return nearest;
};

TTrack * TController::BackwardTraceRoute(double &fDistance, double &fDirection, TDynamicObject *Vehicle, basic_event *&Event, int const Eventdirection, VehicleEnd const End, bool const Untiloccupied )
{ // szukanie sygnalizatora w kierunku przeciwnym jazdy (eventu odczytu komórki pamięci)
    auto *Track = Vehicle->GetTrack();
    double fCurrentDistance = Vehicle->RaTranslationGet(); // aktualna pozycja na torze
    if (fDirection > 0) // jeśli w kierunku Point2 toru
        fCurrentDistance = Track->Length() - fCurrentDistance;
    double s = 0;

    if( Track->VelocityGet() == 0.0 ) { // jak prędkosć 0 albo uszkadza, to nie ma po co skanować
        fDistance = s; // to na tym torze stoimy
        return nullptr; // stop, skanowanie nie dało sensownych rezultatów
    }
    // jak tor zajęty innym składem, to nie ma po co skanować
    if( Untiloccupied && IsOccupiedByAnotherConsist( Track, fCurrentDistance * fDirection ) ) {
        fDistance = s; // to na tym torze stoimy
        return nullptr; // stop, skanowanie nie dało sensownych rezultatów
    }
    if ((Event = CheckTrackEventBackward(fDirection, Track, Vehicle, Eventdirection, End)) != nullptr)
    { // jeśli jest semafor na tym torze
        fDistance = s; // to na tym torze stoimy
        return Track;
    }
    TTrack const *pTrackFrom; // odcinek poprzedni, do znajdywania końca dróg
    while (s < fDistance)
    {
        pTrackFrom = Track; // zapamiętanie aktualnego odcinka
        s += fCurrentDistance; // doliczenie kolejnego odcinka do przeskanowanej długości
        Track = nextTrackBackward( Track, fDirection );
        if (Track == pTrackFrom)
            Track = nullptr; // koniec, tak jak dla torów

        // gdy dalej toru nie ma albo zerowa prędkość, albo uszkadza pojazd
        // zwraca NULL, że skanowanie nie dało sensownych rezultatów
        if( Track == nullptr ) {
            fDistance = s;
            return nullptr;
        }
        if( Track->VelocityGet() == 0.0 )
        {
            fDistance = s;
            return nullptr;
        }
        if( Untiloccupied && IsOccupiedByAnotherConsist( Track ) ) {
            fDistance = s;
            return nullptr;
        }
        fCurrentDistance = Track->Length();
        if ((Event = CheckTrackEventBackward(fDirection, Track, Vehicle, Eventdirection, End)) != nullptr)
        { // znaleziony tor z eventem
            fDistance = s;
            return Track;
        }
    }
    Event = nullptr; // jak dojdzie tu, to nie ma semafora
    // zwraca ostatni sprawdzony tor
    fDistance = s;
    return Track;
}

TCommandType TController::BackwardScan( double const Range )
{ // sprawdzanie zdarzeń semaforów z tyłu pojazdu, zwraca komendę
    // dzięki temu będzie można stawać za wskazanym sygnalizatorem, a zwłaszcza jeśli będzie jazda na kozioł
    // ograniczenia prędkości nie są wtedy istotne, również koniec toru jest do niczego nie przydatny
    // zwraca true, jeśli należy odwrócić kierunek jazdy pojazdu
    if( OrderCurrentGet().Without(DriverOrder::shunt | DriverOrder::looseShunt | DriverOrder::connect) ) {
        // skanowanie sygnałów tylko gdy jedzie w trybie manewrowym albo czeka na rozkazy
        return TCommandType::cm_Unknown;
    }
    // kierunek jazdy względem sprzęgów pojazdu na czele
    int const startdir = -pVehicles[0]->DirectionGet();
    if( startdir == 0 ) {
        // jeśli kabina i kierunek nie jest określony nie robimy nic
        return TCommandType::cm_Unknown;
    }
    // szukamy od pierwszej osi w wybranym kierunku
    double scandir = startdir * pVehicles[0]->RaDirectionGet();

    if( scandir == 0.0 ) { return TCommandType::cm_Unknown; }

    // skanowanie toru w poszukiwaniu eventów GetValues (PutValues nie są przydatne)
    // Ra: przy wstecznym skanowaniu prędkość nie ma znaczenia
    double scandist = Range; // zmodyfikuje na rzeczywiście przeskanowane
    basic_event *e = nullptr; // event potencjalnie od semafora
    // opcjonalnie może być skanowanie od "wskaźnika" z przodu, np. W5, Tm=Ms1, koniec toru wg
    // drugiej osi w kierunku ruchu
    BackwardTraceRoute(scandist, scandir, pVehicles[VehicleEnd::front], e);
    auto const dir{(double)startdir *
                   pVehicles[VehicleEnd::front]->VectorFront()}; // wektor w kierunku jazdy/szukania

    // jeśli wstecz wykryto koniec toru to raczej nic się nie da w takiej sytuacji zrobić
    if (e == nullptr)
    {
        return TCommandType::cm_Unknown;
    }
    if (typeid(*e) != typeid(getvalues_event))
    {
        return TCommandType::cm_Unknown;
    }

    // jeśli jest jakiś sygnał na widoku
    double scanvel; // prędkość ustawiona semaforem
#if LOGBACKSCAN
    std::string edir{"Backward scan by " + pVehicle->asName + " - " +
                     ((scandir > 0) ? "Event2 " : "Event1 ")};
    edir += "(" + (e->name()) + ")";
#endif
    {
        // najpierw sprawdzamy, czy semafor czy inny znak został przejechany
        auto const sl{e->input_location()}; // położenie komórki pamięci
        auto const pos{pVehicles[VehicleEnd::rear]->RearPosition()}; // pozycja tyłu
        if (auto const sem{sl - pos}; world_geometry::plan_dot(dir, sem) < 0) // wektor do komórki pamięci od końca składu
        {
            // jeśli został minięty
            // iloczyn skalarny jest ujemny, gdy sygnał stoi z tyłu
#if LOGBACKSCAN
            WriteLog(edir + " - ignored as not passed yet");
#endif
            return TCommandType::cm_Unknown; // nic
        }
        scanvel = e->input_value(1); // prędkość przy tym semaforze
#if LOGBACKSCAN
        // przeliczamy odległość od semafora - potrzebne by były współrzędne początku składu
        scandist = std::max(glm::length(sl - pos) - 2.0, 0.0); // 2m luzu przy manewrach wystarczy, ujemnych nie ma po co wysyłać
#endif
    }

    auto move{false}; // czy AI w trybie manewerowym ma dociągnąć pod S1
    if (e->input_command() == TCommandType::cm_SetVelocity)
    {
        if (scanvel == 0.0 ? OrderCurrentGet() & (DriverOrder::shunt | DriverOrder::looseShunt | DriverOrder::connect) :
                               OrderCurrentGet() & DriverOrder::connect)
        { // przy podczepianiu ignorować wyjazd?
            move = true; // AI w trybie manewerowym ma dociągnąć pod S1
        }
        else
        {
            // jeśli semafor jest daleko, a pojazd jedzie, to informujemy o zmianie prędkości
            // jeśli jedzie manewrowo, musi dostać SetVelocity, żeby sie na pociągowy przełączył
            // w przeciwnym razie ustawiamy prędkość tylko wtedy, gdy ma ruszyć, stanąć albo ma stać
            // ruszać stop trzeba powtarzać, bo inaczej zatrąbi i pojedzie sam
#if LOGBACKSCAN
            if (scandist > fMinProximityDist &&
                occupied->Vel > EU07_AI_NOMOVEMENT && false == OrderCurrentGet().HasAny(DriverOrder::shunt | DriverOrder::looseShunt))
            {
                WriteLog(edir);
            }
            else
            {
                WriteLog(edir + " - [SetVelocity] [" + to_string(scanvel, 2) + "] [" +
                         to_string(e->input_value(2), 2) + "]");
            }
#endif
            return scanvel > 0 ? TCommandType::cm_SetVelocity : TCommandType::cm_Unknown;
        }
    }
    // reakcja AI w trybie manewrowym dodatkowo na sygnały manewrowe
    if ((false == OrderCurrentGet().Empty() ? OrderCurrentGet().HasAny(DriverOrder::shunt | DriverOrder::looseShunt | DriverOrder::connect) : true) && (move || e->input_command() == TCommandType::cm_ShuntVelocity)) // w Wait_for_orders też widzi tarcze
    {
		// jeśli powyżej było SetVelocity 0 0, to dociągamy pod S1
		// open question: request a direction change also when VelNext in the current direction is 0 while the signal behind requests movement?
		return VelNext > 0 ?
                        TCommandType::cm_Unknown : // no need to bother if we can continue in current direction
                        shunt_signal_behind( scanvel ); // otherwise report a relevant shunt signal behind, unless it's a stop signal
		// if (move?...
    } // if (OrderCurrentGet()==Shunt)

    return e->m_passive && e->is_command() ? TCommandType::cm_Command : TCommandType::cm_Unknown;
};

std::string TController::NextStop() const
{ // informacja o następnym zatrzymaniu, wyświetlane pod [F1]
    if (asNextStop == "[End of route]")
        return ""; // nie zawiera nazwy stacji, gdy dojechał do końca
    // dodać godzinę odjazdu
    // the name the way the timetable spells it, in utf-8 as the user interface takes it
    auto nextstop{ TrainParams.station_caption( asNextStop ) };
    auto const *t{ TrainParams.TimeTable.data() + TrainParams.StationIndex };
    if( t->Ah >= 0 ) {
        // przyjazd
        nextstop += std::format( "  przyj.{}:{}", t->Ah, to_minutes_str( t->Am, true, 3 ) );

    }
    if( t->Dh >= 0 ) {
        // jeśli jest godzina odjazdu
        nextstop += std::format( " odj.{}:{}", t->Dh, to_minutes_str( t->Dm, true, 3 ) );
    }
    return nextstop;
};

void TController::UpdateDelayFlag() {

    if( TrainParams.CheckTrainLatency() < 0.0 ) {
        // odnotowano spóźnienie
        drivingFlags.late = true;
    }
    else {
        // przyjazd o czasie
        drivingFlags.late = false;
    }
}

// returns most recently calculated distance to potential obstacle ahead
double
TController::TrackObstacle() const {

    return Obstacle.distance;
}

// check for potential collisions
void
TController::scan_obstacles( double const Range ) {
    // HACK: vehicle order in the consist is based on intended travel direction
    // if our actual travel direction doesn't match that, we should be scanning from the other end of the consist
    // we cast to int to avoid getting confused by microstutters
    auto const *frontvehicle { pVehicles[ static_cast<int>( occupied->V() ) * iDirection >= 0 ? VehicleEnd::front : VehicleEnd::rear ] };

    int routescandirection;
    // for moving vehicle determine heading from velocity; for standing fall back on the set direction
    bool towardsfront;
    if( std::abs(frontvehicle->physics->V()) > 0.5 ) {
        // ignore potential micro-stutters in oposite direction during "almost stop"
        towardsfront = frontvehicle->physics->V() > 0.0;
    }
    else {
        towardsfront = pVehicle->DirectionGet() == frontvehicle->DirectionGet() ? iDirection >= 0 : iDirection <= 0;
    }
    if( towardsfront ) {
        // towards coupler 0
        routescandirection = NumberOf( VehicleEnd::front );
    }
    else {
        // towards coupler 1
        routescandirection = NumberOf( VehicleEnd::rear );
    }
    Obstacle = neighbour_data();
    auto const obstaclescanrange { std::max( is_car() ? 250.0 : 1000.0, Range ) };
    if( auto const lookup { frontvehicle->find_vehicle( routescandirection, obstaclescanrange ) }; std::get<bool>( lookup ) == true ) {

        Obstacle.vehicle = std::get<TDynamicObject *>( lookup );
        Obstacle.vehicle_end = std::get<int>( lookup );
        Obstacle.distance = static_cast<float>( std::get<double>( lookup ) );

        if( Obstacle.distance < ( is_car() ? 50 : 100 ) ) {
            // at short distances (re)calculate range between couplers directly
            Obstacle.distance = static_cast<float>( physics::Vehicle::CouplerDist( frontvehicle->physics, Obstacle.vehicle->physics ) );
        }
    }
    // a car waits at a level crossing while a train comes, also where the road tells it nothing of the trains
    closedCrossing = is_car() ?
        frontvehicle->FindClosedCrossing( routescandirection, obstaclescanrange ) :
        std::nullopt;
}

void
TController::check_route_ahead( double const Range ) {
    using enum DriverOrder;

    auto const comm { TableUpdate( VelDesired, ActualProximityDist, VelNext, AccDesired ) };

    switch (comm) {
    // ustawienie VelSignal - trochę proteza = do przemyślenia
    case TCommandType::cm_Ready: { // W4 zezwolił na jazdę
        // ewentualne doskanowanie trasy za W4, który zezwolił na jazdę
        TableCheck( Range );
        TableUpdate( VelDesired, ActualProximityDist, VelNext, AccDesired ); // aktualizacja po skanowaniu
        if( VelNext == 0.0 ) {
            break; // ale jak coś z przodu zamyka, to ma stać
        }
        if( drivingFlags.stopCloser ) {
            VelSignal = -1.0; // ma czekać na sygnał z sygnalizatora!
        }
        break;
    }
    case TCommandType::cm_SetVelocity: { // od wersji 357 semafor nie budzi wyłączonej lokomotywy
        if( OrderCurrentGet().Without(shunt | looseShunt | obeyTrain | bank).Empty() && std::fabs(VelSignal) >= 1.0 ) { // jedzie w dowolnym trybie albo Wait_for_orders
			// 0.1 nie wysyła się do samochodow, bo potem nie ruszą
			PutCommand("SetVelocity", VelSignal, VelNext, nullptr); // komenda robi dodatkowe operacje
		}
        break;
    }
    case TCommandType::cm_ShuntVelocity: { // od wersji 357 Tm nie budzi wyłączonej lokomotywy
        if( OrderCurrentGet().Without( shunt | looseShunt | obeyTrain | bank ).Empty() ) { // jedzie w dowolnym trybie albo Wait_for_orders
            PutCommand( "ShuntVelocity", VelSignal, VelNext, nullptr );
        }
        else if( false == iCoupler.Empty() ) { // jeśli jedzie w celu połączenia
            SetVelocity( VelSignal, VelNext );
        }
        break;
    }
    case TCommandType::cm_Command: { // komenda z komórki
        if( OrderCurrentGet().Without(shunt | looseShunt | obeyTrain | bank).Empty() && occupied->Vel < 0.1 ) {
            // jedzie w dowolnym trybie albo Wait_for_orders
			// dopiero jak stanie
			eSignNext->send_command(*this);
		}
        break;
    }
    default: {
        break;
    }
    }
}

void
TController::check_route_behind( double const Range ) {
    using enum DriverOrder;

    if( VelNext != 0.0 ) { return; } // not if we can move ahead
    // nor if the signal ahead lets us go up to a farther one at stop: having turned we'd find the same the other way,
    // the signal left behind letting us go, and would turn there and back for good.
    // with no way left to go, e.g. short of vehicles just past the signal, it doesn't matter that the signal lets us go
    if( drivingFlags.signalFound && VelSignalNext != 0.0 && ActualProximityDist > fMaxProximityDist ) { return; }
    if( drivingFlags.connect ) { return; } // not if we're in middle of coupling operation

    if( OrderCurrentGet().Without( shunt | looseShunt | connect ).Empty() ) {
        // jedzie w Shunt albo Connect, albo Wait_for_orders
        // w trybie Connect skanować do tyłu tylko jeśli przed kolejnym sygnałem nie ma taboru do podłączenia
        if( auto const couplinginprogress {
            OrderCurrentGet().HasAll(connect)
         && ( Obstacle.distance < std::min(2000.0, FirstSemaphorDist)
           || drivingFlags.connect ) }; couplinginprogress ) { return; }

        auto const commandbehind { BackwardScan( Range ) };
        if( commandbehind != TCommandType::cm_Unknown ) {
            // jeśli w drugą można jechać
            // należy sprawdzać odległość od znalezionego sygnalizatora,
            // aby w przypadku prędkości 0.1 wyciągnąć najpierw skład za sygnalizator
            // i dopiero wtedy zmienić kierunek jazdy, oczekując podania prędkości >0.5
            if( commandbehind == TCommandType::cm_Command ) {
                // jeśli komenda Shunt to ją odbierz bez przemieszczania się (np. odczep wagony po dopchnięciu do końca toru)
                drivingFlags.stopHere = true;
            }
            iDirectionOrder = -iDirection; // zmiana kierunku jazdy
            // zmiana kierunku bez psucia kolejnych komend
            OrderCurrentSet( OrderCurrentGet() | changeDirection );
        }
    }
}
