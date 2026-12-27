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

// the speed table: what each position of it asks of the driver, the stop points, the speed limits and the signals

#include "stdafx.h"
#include "vehicle/Driver.h"
#include "physics/vehicle.h"
#include "utilities/Globals.h"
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
#include "vehicle/trackend.h"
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
#include <format>
#include <ranges>
#include "vehicle/ai/internal.h"
#include "vehicle/cellcommand.h"

bool WriteTrainLogFlag = false;
namespace
{

void clear_signal_area_end( TSpeedPos &Point )
{
    if( Point.flags.HasAll(SpeedPointFlag::signalAreaEnd) ) {
        Point.Clear();
    }
}

void mark_switch_before_signal( TSpeedPos &Point )
{
    if( Point.flags.HasAll(SpeedPointFlag::switchTrack) ) {
        Point.flags |= SpeedPointFlag::switchBeforeSignal;
    }
}

} // namespace

auto const passengerstopmaxdistance { 400.0 }; // maximum allowed distance between passenger stop point and consist head

// what TableUpdate() has made of the positions of the speed table it went through so far
struct TController::TableUpdateState {
    double &desiredVelocity; // prędkość zadana
    double &targetDistance; // dystans w jakim należy rozważyć ruch
    double &targetVelocity; // prędkość na końcu tego dystansu
    double &targetAcceleration; // zalecane przyspieszenie w chwili obecnej - kryterium wyboru dystansu
    double acceleration { 0.0 }; // przyspieszenie
    double velocity { 0.0 }; // prędkość
    double distance { 0.0 }; // droga
    double signalDistance { 10000.0 }; //ustaiwamy na pewno dalej niż widzi AI
    TCommandType command { TCommandType::cm_Unknown };
    bool speedLimitIsContinuous { true }; // stays true if potential active speed limit is unbroken to the last (relevant) point in scan table
};

// the acceleration towards a position ahead, and the speed held down close to it
void TController::tableUpdateApproach( TableUpdateState &state, bool const isPointLimit ) const {
    // przyspieszenie: ujemne, gdy trzeba hamować
    if( state.velocity >= 0.0 ) {
        state.acceleration = ( state.velocity * state.velocity - occupied->Vel * occupied->Vel ) / ( 25.92 * state.distance );
        if( occupied->Vel < state.velocity
         || state.velocity == 0.0 ) {
            // if we're going slower than the target velocity and there's enough room for safe stop, speed up
            auto const brakingdistance { 1.2 * fBrakeDist * braking_distance_multiplier( static_cast<float>( state.velocity ) ) };
            if( brakingdistance > 0.0 ) {
                // maintain desired acc while we have enough room to brake safely, when close enough start paying attention
                // try to make a smooth transition instead of sharp change
                state.acceleration = std::lerp( state.acceleration, AccPreferred, std::clamp( ( state.distance - brakingdistance ) / brakingdistance, 0.0, 1.0 ) );
            }
        }
        if( state.distance < ( isPointLimit && state.velocity > 0.0 ? point_limit_approach() : fMinProximityDist )
         && state.velocity < state.desiredVelocity ) {
            // jak jest już blisko, ograniczenie aktualnej prędkości
            state.desiredVelocity = state.velocity;
        }
    }
}

// a position ahead of the head of the train
void TController::tableUpdatePointAhead( TableUpdateState &state, TSpeedPos const &point, bool const isPointLimit ) const {
    using SpeedPointFlag::enabled;
    using SpeedPointFlag::passengerStop;
    // sygnał lub ograniczenie z przodu (+32=przejechane)
    // 2014-02: jeśli stoi, a ma do przejechania kawałek, to niech jedzie
    if( occupied->Vel < 0.01
     && true == point.flags.HasAll(enabled | SpeedPointFlag::event | passengerStop)
     && false == IsAtPassengerStop ) {
        // ma podjechać bliżej - czy na pewno w tym miejscu taki warunek?
        state.acceleration = state.distance > passengerstopmaxdistance || drivingFlags.stopCloser ? state.targetAcceleration : 0.0;
    }
    else {
        tableUpdateApproach( state, isPointLimit );
    }
}

// a track behind the head of the train. returns true when there's nothing more to take from the position
bool TController::tableUpdateTrackBehind( TableUpdateState &state, TSpeedPos const &point, bool const railwayTrackEnd ) {
    using SpeedPointFlag::switchTrack;
    using SpeedPointFlag::passengerStop;
    if( state.velocity >= 1.0 && state.distance + point.trTrack->Length() < -fLength && false == railwayTrackEnd ) { // EU06 się zawieszało po dojechaniu na koniec toru postojowego
        // zapętlenie, jeśli już wyjechał za ten odcinek
        return true;
    }
    if( state.velocity < state.desiredVelocity ) {
        // ograniczenie aktualnej prędkości aż do wyjechania za ograniczenie
        state.desiredVelocity = state.velocity;
    }
    if( state.velocity < VelLimitLastDist.first ) {
        VelLimitLastDist.second = state.distance + point.trTrack->Length() + fLength;
    }
    else if( VelLimitLastDist.second > 0 && false == point.flags.HasAny(switchTrack | passengerStop) ) { // the speed limit can potentially start afterwards, so don't mark it as broken too soon
        state.speedLimitIsContinuous = false;
    }
    if( false == railwayTrackEnd ) {
        return true; // i tyle wystarczy
    }
    return false;
}

// the acceleration a position with a speed asks for. returns true when there's nothing more to take from the position
bool TController::tableUpdatePointAcceleration( TableUpdateState &state, TSpeedPos const &point, bool const isPointLimit, bool const railwayTrackEnd ) {
    using SpeedPointFlag::track;
    using SpeedPointFlag::elapsed;
    // points located in front of us can potentially affect our acceleration and target speed
    if( state.distance > 0.0
     && ( false == point.flags.HasAll(elapsed) || isPointLimit ) ) {
        tableUpdatePointAhead( state, point, isPointLimit );
    }
    // points located behind can affect our current speed, but little else
    else if ( point.flags & track) // jeśli tor
    { // tor ogranicza prędkość, dopóki cały skład nie przejedzie,
        if( tableUpdateTrackBehind( state, point, railwayTrackEnd ) ) { return true; }
    }
    else {
        // event trzyma tylko jeśli VelNext=0, nawet po przejechaniu (nie powinno dotyczyć samochodów?)
        if( state.velocity > 0.0 ) {
            state.acceleration = state.targetAcceleration;
        }
        else {
            state.acceleration = occupied->Vel < 0.01 ?
                0.0 : // already standing still so no need to bother with brakes
               -2.0; // ruszanie albo hamowanie
        }
    }
    return false;
}

// the end of the railway track as a place to stop at
void TController::tableUpdateTrackEnd( TableUpdateState &state, TSpeedPos const &point ) const {
    // if the railway track ends here set the velnext accordingly as well
    // TODO: test this with turntables and such
    auto const stopatendacceleration { track_end::stop_acceleration( occupied->Vel, state.distance + point.trTrack->Length() ) };
    // a standing train takes the end as well, see track_end::is_target()
    if( track_end::is_target( stopatendacceleration, state.acceleration ) ) {
        state.acceleration = stopatendacceleration;
        state.velocity = 0.0;
        state.distance += point.trTrack->Length();
        if( state.distance < fMinProximityDist ) {
            // jak jest już blisko, ograniczenie aktualnej prędkości
            state.desiredVelocity = state.velocity;
        }
    }
}

// takes the position for the target of the driving, if it asks for more than the positions before it
void TController::tableUpdateTarget( TableUpdateState &state, TSpeedPos const &point ) {
    using SpeedPointFlag::passengerStop;
    if( ( state.acceleration <= state.targetAcceleration
       && ( state.velocity < state.targetVelocity || state.targetVelocity < 0 ) ) // filter out consecutive, farther out blocks with the same speed limit; they'd make us accelerate slower due to their lower a value
     // we'll pick first scanned target speed as our goal
     // farther scan table points can override it through previous clause, if they require lower acceleration or speed reduction
     || ( state.acceleration > 0 && state.acceleration <= state.targetAcceleration && state.velocity >= 0 && state.targetVelocity < 0 ) ) {
        // mniejsze przyspieszenie to mniejsza możliwość rozpędzenia się albo konieczność hamowania
        // jeśli droga wolna, to może być a>1.0 i się tu nie załapuje
        state.targetAcceleration = state.acceleration; // zalecane przyspieszenie (nie musi być uwzględniane przez AI)
        state.targetVelocity = state.velocity; // istotna jest prędkość na końcu tego odcinka
        state.targetDistance = state.distance; // dlugość odcinka
        bStopTargetIsPassengerStop = ( state.velocity == 0.0 ) && ( point.flags.HasAny(passengerStop) );
    }
}

// how far the speed limit in force reaches, and whether it reaches through the whole table
void TController::tableUpdateSpeedLimitEnd( TableUpdateState &state, TSpeedPos const &point, bool const isPointLimit ) {
    using SpeedPointFlag::track;
    using SpeedPointFlag::switchTrack;
    using SpeedPointFlag::passengerStop;
    using SpeedPointFlag::pointSpeed;
    // potentially update our current speed limit
    // a point limit binds only the head at its point, it neither extends nor breaks a limit over a stretch of the line
    if( false == isPointLimit
     && state.velocity < VelLimitLastDist.first
     && ( state.distance < 0 // the point counts as part of last speed limit either if it's behind us
       || VelLimitLastDist.second > 0 ) ) { // or if we already have the last limit ongoing
        VelLimitLastDist.second = state.distance + fLength;
        if( point.flags.HasAny(track) ) {
            VelLimitLastDist.second += point.trTrack->Length();
        }
    }
    else if( false == point.flags.HasAny(switchTrack | passengerStop | pointSpeed) ) {
        // if we found a point which isn't part of the current speed limit mark the limit as broken
        // NOTE: we exclude switches from this rule, as speed limits generally extend through these
        state.speedLimitIsContinuous = false;
    }
}

// a position with a speed, or the end of the railway track. returns true when there's nothing more to take from it
bool TController::tableUpdatePointSpeed( TableUpdateState &state, TSpeedPos const &point, bool const railwayTrackEnd ) {
    using SpeedPointFlag::pointSpeed;
    // a PointVelocity limit lies fPointDist beyond its entry and stays ahead of us until the head passes it
    auto const isPointLimit { point.flags.HasAll(pointSpeed) };
    state.distance = point.fDist + point.fPointDist;

    if( state.velocity >= 0.0 && tableUpdatePointAcceleration( state, point, isPointLimit, railwayTrackEnd ) ) { return true; }
    // track can potentially end, which creates another virtual point of interest with speed limit of 0 at the end of it
    // TBD, TODO: when tracing the route create a dedicated table entry for it, to simplify the code?
    if( railwayTrackEnd ) {
        tableUpdateTrackEnd( state, point );
    }

    tableUpdateTarget( state, point );
    tableUpdateSpeedLimitEnd( state, point, isPointLimit );
    return false;
}

// the signal the speed target comes from. returns true when the positions after this one don't matter any more
bool TController::tableUpdateNextSignal( TableUpdateState const &state, TSpeedPos const &point ) {
    using SpeedPointFlag::enabled;
    using SpeedPointFlag::pointSpeed;
    if (state.targetVelocity >= 0.0)
    { // jeśli ograniczenie
        if( (point.flags & (enabled | SpeedPointFlag::event)) == (enabled | SpeedPointFlag::event) && false == point.flags.HasAny(pointSpeed) && eSignNext == nullptr ) { // tylko sygnał przypisujemy (a point limit isn't one)
            // jeśli jeszcze nic nie zapisane tam
            eSignNext = point.evEvent; // dla informacji
        }
        if( state.targetVelocity == 0.0 ) {
            return true; // nie ma sensu analizować tabelki dalej
        }
    }
    return false;
}

// a position of the speed table. returns true when the positions after it don't matter any more
bool TController::tableUpdatePoint( TableUpdateState &state, std::size_t const idx ) {
    using SpeedPointFlag::enabled;
    using SpeedPointFlag::switchTrack;
    using SpeedPointFlag::trackEnd;
    using SpeedPointFlag::passengerStop;
    using SpeedPointFlag::pointSpeed;
    // o ile dana pozycja tabelki jest istotna
    if( false == sSpeedTable[ idx ].flags.HasAny(enabled) ) { return false; }

    auto &point { sSpeedTable[ idx ] };

    if( point.flags.HasAll(passengerStop) && TableUpdateStopPoint( state.command, point, state.signalDistance ) ) { return false; }
    state.velocity = point.fVelNext; // odczyt prędkości do zmiennej pomocniczej
    if( point.flags.HasAll(switchTrack) ) {
        // zwrotnice są usuwane z tabelki dopiero po zjechaniu z nich
        drivingFlags.switchFound = true; // rozjazd z przodu/pod ogranicza np. sens skanowania wstecz
        SwitchClearDist = point.fDist + point.trTrack->Length() + fLength;
    }
    else if ( point.flags.HasAll(SpeedPointFlag::event) && TableUpdateEvent(state.velocity, state.command, point, state.signalDistance, static_cast<int>(idx)) ) // W4 może się deaktywować
    { // jeżeli event, może być potrzeba wysłania komendy, aby ruszył
        return false;
    }

    if( auto const railwayTrackEnd { true == point.flags.HasAll(trackEnd) && is_train() }; ( state.velocity >= 0.0 // pozycje z prędkością -1 można spokojnie pomijać
     || railwayTrackEnd ) && tableUpdatePointSpeed( state, point, railwayTrackEnd ) ) { return false; }
    // finding a point which doesn't impose speed limit means any potential active speed limit can't extend through entire scan table
    // NOTE: we test actual speed value for the given point, as events may receive (v = -1) as a way to disable them in irrelevant modes
    if( point.fVelNext < 0 && false == point.flags.HasAny(switchTrack | passengerStop | pointSpeed) ) {
        // NOTE: we exclude switches from this rule, as speed limits generally extend through these
        // and point limits, which say nothing of the line they lie on
        state.speedLimitIsContinuous = false;
    }
    return tableUpdateNextSignal( state, point );
}

TCommandType TController::TableUpdate(double &fVelDes, double &fDist, double &fNext, double &fAcc)
{ // ustalenie parametrów, zwraca typ komendy, jeśli sygnał podaje prędkość do jazdy
    // fVelDes - prędkość zadana
    // fDist - dystans w jakim należy rozważyć ruch
    // fNext - prędkość na końcu tego dystansu
    // fAcc - zalecane przyspieszenie w chwili obecnej - kryterium wyboru dystansu
    TableUpdateState state { fVelDes, fDist, fNext, fAcc };
    eSignNext = nullptr;
    IsAtPassengerStop = false;
    bStopTargetIsPassengerStop = false;
    IsScheduledPassengerStopVisible = false;
    occupied->SecuritySystem.set_cabsignal_lock(false);
    // te flagi są ustawiane tutaj, w razie potrzeby
    drivingFlags.trackEnd = false;
    drivingFlags.switchFound = false;
    drivingFlags.signalFound = false;
    drivingFlags.stopPointFound = false;
    SignalAreaEndDist = -1.0;
    update_point_limits();

    for( std::size_t idx = 0; idx < sSpeedTable.size(); ++idx ) {
        if( tableUpdatePoint( state, idx ) ) {
            break;
        }
    }

    // the point limits latched before, which aren't in the table any more
    apply_point_limits( fVelDes, fDist, fNext, fAcc );

    updateSignalSwitches();
    // jeśli mieliśmy ograniczenie z semafora i nie ma przed nami
    if( VelSignalLast >= 0.0
     && signalSpeedEnd != signal_scope::SpeedEnd::nextSignal
     && ( false == drivingFlags.signalFound && false == drivingFlags.switchFound && false == drivingFlags.stopPointFound )
       && true == OrderCurrentGet().HasAll(DriverOrder::obeyTrain) ) {
        VelSignalLast = -1.0;
    }
    // if there's unbroken speed limit through our scan table take a note of it
    if( VelLimitLastDist.second > 0
     && state.speedLimitIsContinuous ) {
        VelLimitLastDist.second = EU07_AI_SPEEDLIMITEXTENDSBEYONDSCANRANGE;
    }
    // take into account the effect switches have on duration of signal-imposed speed limit, in calculation of speed limit end point
    // a reduced speed ends where the interlocking area does, if that is marked, and not past the switches farther on
    if( auto const signallimitend { VelSignalLast > 0.0 && SignalAreaEndDist >= 0.0 ? SignalAreaEndDist : SwitchClearDist };
        VelSignalLast >= 0.0 && signallimitend >= 0.0 ) {
        VelLimitLastDist.second = std::max( VelLimitLastDist.second, signallimitend );
    }

    //analiza spisanych z tabelki ograniczeń i nadpisanie aktualnego
    // if stopped at a valid passenger stop, hold there
    if( true == IsAtPassengerStop && occupied->Vel < 0.01 ) {
        fVelDes = 0.0;
    }
    else {
        fVelDes = min_speed( fVelDes, VelSignalLast );
        fVelDes = min_speed( fVelDes, VelLimitLast );
        fVelDes = min_speed( fVelDes, VelRoad );
        fVelDes = min_speed( fVelDes, VelRestricted );
    }
    // nastepnego semafora albo zwrotnicy to uznajemy, że mijamy W5
    FirstSemaphorDist = state.signalDistance; // przepisanie znalezionej wartosci do zmiennej
    return state.command;
};

// a stop point of another station than the next one of the timetable
void TController::tableUpdateOtherStopPoint( TSpeedPos &point ) {
    if( false == IsScheduledPassengerStopVisible // check if our next scheduled stop didn't show up earlier in the scan
     && point.fDist < 1.15 * fBrakeDist + 300
     && point.fDist > 0 ) // tylko jeśli W4 jest blisko, przy dwóch może zaczać szaleć
    {
        // porównuje do następnej stacji, więc trzeba przewinąć do poprzedniej
        // nastepnie ustawić następną na aktualną tak żeby prawidłowo ją obsłużył w następnym kroku
        if( true == TrainParams.RewindTimeTable( point.evEvent->input_text() ) ) {
            asNextStop = TrainParams.NextStop();
            TrainParams.StationStart = TrainParams.StationIndex;
        }
    }
    else if( point.fDist < -fLength ) {
        // jeśli został przejechany
        point.ResetFlags(); // to można usunąć (nie mogą być usuwane w skanowaniu)
    }
}

// the radio channel the timetable gives for the station
void TController::tableUpdateStationRadioChannel() {
    if( OrderCurrentGet().HasAny( DriverOrder::obeyTrain | DriverOrder::bank ) ) {
        // check whether the station specifies radio channel change
        // NOTE: we don't do it in shunt mode, as shunting operations tend to use dedicated radio channel
        // NOTE: there's a risk radio channel change was specified by a station which we skipped during timetable rewind
        // we ignore this for the time being as it's not a high priority error
        auto const radiochannel { TrainParams.radio_channel() };
        if( radiochannel > 0 ) {
            if( iGuardRadio != 0 ) {
                iGuardRadio = radiochannel;
            }
            if( iRadioChannel != radiochannel ) {
                cue_action( driver_hint::radiochannel, static_cast<float>( radiochannel ) );
            }
        }
    }
}

// a station of the timetable the train doesn't stop at. returns true when the train is counted as past it
bool TController::tableUpdateStationPassed( TSpeedPos &point ) {
    point.fVelNext = -1; // maksymalna prędkość w tym miejscu
    // przy 160km/h jedzie 44m/s, to da dokładność rzędu 5 sekund
    if (point.fDist < passengerstopmaxdistance * 0.5 ) {
        // zaliczamy posterunek w pewnej odległości przed (choć W4 nie zasłania już semafora)
#if LOGSTOPS
        WriteLog(std::format(
            "{} as {}: at {}:{} passed {}",
            pVehicle->asName, TrainParams.TrainName, simulation::Time.data().wHour, simulation::Time.data().wMinute, asNextStop)); // informacja
#endif
        // przy jakim dystansie (stanie licznika) ma przesunąć na następny postój
        fLastStopExpDist = occupied->DistCounter() + 0.250 + 0.001 * fLength;
        TrainParams.UpdateMTable( simulation::Time, asNextStop );
        record_station( point, blackbox::station_kinds::passed );
        UpdateDelayFlag();
        TrainParams.StationIndexInc(); // przejście do następnej
        asNextStop = TrainParams.NextStop(); // pobranie kolejnego miejsca zatrzymania
        point.ResetFlags(); // nie liczy się już
        return true; // table entry recognized and handled
    }
    return false;
}

// moves the place to stop at within the platform, as the parameters of the stop point say
void TController::tableShiftStopPoint( TSpeedPos &point, double const stopMinProximity ) const {
    // potentially shift the stop point in accordance with its defined parameters
    /*
    https://rainsted.com/pl/Wersja/18.2.133#Okr.C4.99gi_dla_W4_i_W32
    Pierwszy parametr ujemny - preferowane zatrzymanie czoła składu (np. przed przejściem).
    Pierwszy parametr dodatni - preferowane zatrzymanie środka składu (np. przy wiacie, przejściu podziemnym).
    Drugi parametr ujemny - wskazanie zatrzymania dla krótszych składów (W32).
    Drugi paramer dodatni - długość peronu (W4).
    */
    auto L = 0.0;
    auto Par1 = point.evEvent->input_value(1);
    auto Par2 = point.evEvent->input_value(2);
    if (Par2 >= 0 || fLength < -Par2) { //użyj tego W4
        if (Par1 < 0) {
            L = -Par1;
        }
        else {
            //środek
            L = Par1 - stopMinProximity - fLength * 0.5;
        }
        // the train comes to a stand anywhere up to the margin of a passenger stop short of this point, not
        // that of the signals it may be making for when it first sees the W4, so the tail is to keep that far
        // inside the platform
        L = std::max(0.0, std::min(L, std::abs(Par2) - stopMinProximity - fLength));
        point.UpdateDistance(L);
        point.bMoved = true;
        point.fMoved = L;
    }
    else {
        point.ResetFlags();
    }
}

// done once, as the train comes to a stand at the station. returns true when the stop point is done with
bool TController::tableUpdateStationArrival( TSpeedPos &point ) {
    // to się wykona tylko raz po zatrzymaniu na W4
    record_station( point, blackbox::station_kinds::stopped );
    // the service flags of this stop hold for its doors and departure
    m_stopflags = TrainParams.stop_flags();
    if( TrainParams.StationIndex < TrainParams.StationCount ) {
        // jeśli są dalsze stacje, bez trąbienia przed odjazdem
        // also ignore any horn cue that may be potentially set below 1 km/h and before the actual full stop
        drivingFlags.startHorn = false;
        drivingFlags.startHornNow = false;
    }
    UpdateDelayFlag();

    // perform loading/unloading
    // HACK: manual check if we didn't already do load exchange at this stop
    // TODO: remove the check once the station system is in place
    if( m_lastexchangestop != asNextStop ) {
        m_lastexchangestop = asNextStop;
        m_lastexchangedirection = pVehicle->DirectionGet();
        m_lastexchangeplatforms = static_cast<int>( std::floor( std::abs( point.evEvent->input_value( 2 ) ) ) ) % 10;
        auto const exchangetime { simulation::Station.update_load( pVehicles[ VehicleEnd::front ], TrainParams, m_lastexchangeplatforms ) };
        WaitingSet( exchangetime );
        // announce the stop name while at it
        announce( announcement_t::current );
        m_makenextstopannouncement = true;
    }

    if (TrainParams.DirectionChange()) {
        // jeśli "@" w rozkładzie, to wykonanie dalszych komend
        // wykonanie kolejnej komendy, nie dotyczy ostatniej stacji
        if (drivingFlags.pushPull) {
            using enum DriverOrder;
            // SN61 ma się też nie ruszać, chyba że ma wagony
            drivingFlags.stopHere = true; // EZT ma stać przy peronie
            if (OrderNextGet() != changeDirection) {
                OrderPush(changeDirection); // zmiana kierunku
                OrderPush(
                    TrainParams.StationIndex < TrainParams.StationCount ?
                        obeyTrain :
                        shunt); // to dalej wg rozkładu
            }
        }
        else {
            // a dla lokomotyw...
            // pozwolenie na przejechanie za W4 przed czasem i nie ma stać
            drivingFlags.stopPoint = false;
            drivingFlags.stopHere = false;
        }
        // przejście do kolejnego rozkazu (zmiana kierunku, odczepianie)
        JumpToNextOrder();
        // ma nie podjeżdżać pod W4 po przeciwnej stronie
        drivingFlags.stopCloser = false;
        // ten W4 nie liczy się już zupełnie (nie wyśle SetVelocity)
        point.ResetFlags();
        // jechać
        point.fVelNext = -1;
        // nie analizować prędkości
        return true;
    }
    return false;
}

// the train leaves the station for the next one of its timetable
void TController::tableUpdateStationDeparture( TCommandType &command, TSpeedPos &point ) {
    // z dalszą akcją czekamy do godziny odjazdu
    // cargo trains and passenger trains at maintenance stop don't need to wait
    IsAtPassengerStop = false;
    record_station( point, blackbox::station_kinds::ready );
    // przy jakim dystansie (stanie licznika) ma przesunąć na następny postój
    fLastStopExpDist = occupied->DistCounter() + 0.050 + 0.001 * fLength;
    TrainParams.StationIndexInc(); // przejście do następnej
    asNextStop = TrainParams.NextStop(); // pobranie kolejnego miejsca zatrzymania
#if LOGSTOPS
    WriteLog(std::format(
        "{} as {}: at {}:{} next {}",
        pVehicle->asName, TrainParams.TrainName, simulation::Time.data().wHour, simulation::Time.data().wMinute, asNextStop)); // informacja
#endif
    // update consist weight, brake settings and ai braking tables
    // NOTE: this calculation is expected to run after completing loading/unloading
    CheckVehicles(); // nastawianie hamulca do jazdy pociągowej

    if( static_cast<int>( std::floor( std::abs( point.evEvent->input_value( 1 ) ) ) ) % 2 ) {
        // nie podjeżdżać do semafora, jeśli droga nie jest wolna
        drivingFlags.stopHere = true;
    }
    else {
        //po czasie jedź dalej
        drivingFlags.stopHere = false;
    }
    drivingFlags.stopCloser = true; // do następnego W4 podjechać blisko (z dociąganiem)
    point.ResetFlags(); // nie liczy się już zupełnie (nie wyśle SetVelocity)
    point.fVelNext = -1; // można jechać za W4
    if( point.fDist <= 0.0 && eSignNext == point.evEvent ) {
        // sanity check, if we're held by this stop point, let us go
        VelSignalLast = -1;
    }
    if( command == TCommandType::cm_Unknown ) { // jeśli nie było komendy wcześniej
        command = TCommandType::cm_Ready; // gotów do odjazdu z W4 (semafor może zatrzymać)
    }
    if( false == tsGuardSignal.empty()
     && true == timetable::has_conductor( m_stopflags ) ) {
        // jeśli mamy głos kierownika, to odegrać
        drivingFlags.guardSignal = true;
    }
}

// the train waits at the station for its departure time
void TController::tableUpdateDepartureWait() {
    cue_action(driver_hint::waitdeparturetime);
    if (timetable::has_conductor(m_stopflags) // no conductor, no door kept open for him
     && TrainParams.IsTimeToGo(simulation::Time.data().wHour, simulation::Time.data().wMinute + simulation::Time.data().wSecond*0.0167 + 0.1)) { //if is less than 6 sec to departure
        drivingFlags.guardOpenDoor = true;
        GuardOpenDoor();
    }
}

// the train stands at the last station of its timetable
void TController::tableUpdateEndOfRoute( TSpeedPos &point ) {
    // jeśli dojechaliśmy do końca rozkładu
#if LOGSTOPS
    WriteLog(std::format(
        "{} as {}: at {}:{} end of route.",
        pVehicle->asName, TrainParams.TrainName, simulation::Time.data().wHour, simulation::Time.data().wMinute)); // informacja
#endif
    asNextStop = TrainParams.NextStop(); // informacja o końcu trasy
    TrainParams.NewName("none"); // czyszczenie nieaktualnego rozkładu
    // koniec kursu, gasimy wyświetlacze relacji (tablice blaszane zostają)
    for( auto *vehicle { pVehicles[ VehicleEnd::front ] }; vehicle != nullptr; vehicle = vehicle->Next() ) {
        vehicle->DestinationClear();
    }
    // ma nie podjeżdżać pod W4 i ma je pomijać
    drivingFlags.stopCloser = false;
    if( false == drivingFlags.pushPull ) {
        // if the consist can change direction through a simple cab change it doesn't need fiddling with recognition of passenger stops
        drivingFlags.stopPoint = false;
    }
    fLastStopExpDist = -1.0f; // nie ma rozkładu, nie ma usuwania stacji
    point.ResetFlags(); // W4 nie liczy się już (nie wyśle SetVelocity)
    point.fVelNext = -1; // można jechać za W4
    if( point.fDist <= 0.0 && eSignNext == point.evEvent ) {
        // sanity check, if we're held by this stop point, let us go
        VelSignalLast = -1;
    }
    // wykonanie kolejnego rozkazu (Change_direction albo Shunt)
    JumpToNextOrder();
    // ma się nie ruszać aż do momentu podania sygnału
    drivingFlags.stopHere = true;
    drivingFlags.startHorn = true;
}

// the train stands at the stop point of the station. returns true when the stop point is done with
bool TController::tableUpdateStandingAtStop( TCommandType &command, TSpeedPos &point ) {
    // jeśli się zatrzymał przy W4, albo stał w momencie zobaczenia W4
    if( !aiControlled ) {
        // w razie przełączenia na AI ma nie podciągać do W4, gdy użytkownik zatrzymał za daleko
        drivingFlags.stopCloser = false;
    }
    if (TrainParams.UpdateMTable( simulation::Time, asNextStop) && tableUpdateStationArrival( point ) ) { return true; }

    if (OrderCurrentGet() & ( DriverOrder::shunt | DriverOrder::looseShunt )) {
        OrderNext(DriverOrder::obeyTrain); // uruchomić jazdę pociągową
        CheckVehicles(); // zmienić światła
    }

    if (TrainParams.StationIndex < TrainParams.StationCount) {
        // jeśli są dalsze stacje, czekamy do godziny odjazdu
        if ( true == IsCargoTrain
          || true == TrainParams.IsMaintenance()
          || TrainParams.IsTimeToGo(simulation::Time.data().wHour, simulation::Time.data().wMinute + simulation::Time.data().wSecond * 0.0167) ) {
            tableUpdateStationDeparture( command, point );
            return true; // nie analizować prędkości
        } // koniec startu z zatrzymania
        else {
            tableUpdateDepartureWait();
        }
    } // koniec obsługi początkowych stacji
    else {
        tableUpdateEndOfRoute( point );
        return true; // nie analizować prędkości
    } // koniec obsługi ostatniej stacji
    return false;
}

// a station of the timetable the train stops at. returns true when the stop point is done with
bool TController::tableUpdateStationStop( TCommandType &command, TSpeedPos &point, double const signalDistance ) {
    // zatrzymanie na W4
    // the margins of a passenger stop, whether the train is already making for it or not: the present ones
    // depend on this very flag, and a check against them would turn it on and off every other scan
    auto const [ stopminproximity, stopmaxproximity ] {
        is_train() ?
            train_proximity_margins( true ) :
            std::pair{ fMinProximityDist, fMaxProximityDist } };
    if ( false == point.bMoved ) {
        tableShiftStopPoint( point, stopminproximity );
    }
    // for human-driven vehicles discard the stop point if they leave it far enough behind
    if( false == aiControlled
     && point.fDist < -1 * std::max(fLength + 100, 250.0) - point.fMoved ) {
        record_station( point, blackbox::station_kinds::missed );
        point.ResetFlags(); // nie liczy się już zupełnie (nie wyśle SetVelocity)
        point.fVelNext = -1; // można jechać za W4
        if( point.fDist <= 0.0 && eSignNext == point.evEvent ) {
            // sanity check, if we're held by this stop point, let us go
            VelSignalLast = -1;
        }
        return true;
    }

    IsAtPassengerStop = point.fDist <= passengerstopmaxdistance
                        // Ra 2F1I: odległość plus długość pociągu musi być mniejsza od długości
                        // peronu, chyba że pociąg jest dłuższy, to wtedy minimalna.
                        // jeśli długość peronu ((sSpeedTable[i].evEvent->ValueGet(2)) nie podana,
                        // przyjąć odległość fMinProximityDist
                        && (drivingFlags.stopCloser ?
                                point.fDist + fLength + (point.fMoved - stopminproximity * 0.5f) <= std::max(std::abs(point.evEvent->input_value(2)),
                                                                                                              2.0 * stopmaxproximity + fLength) :
                                point.fDist < signalDistance);

    if( !eSignNext ) {
        //jeśli nie widzi następnego sygnału ustawia dotychczasową
        eSignNext = point.evEvent;
    }
    if( occupied->Vel > EU07_AI_MOVEMENT ) {
        // jeśli jedzie (nie trzeba czekać, aż się drgania wytłumią - drzwi zamykane od 1.0) to będzie zatrzymanie
        point.fVelNext = 0;
        // potentially announce pending stop
        if( m_lastannouncement != announcement_t::approaching
         && point.fDist < 750
         && point.fDist > 250 ) {
            announce( announcement_t::approaching );
        }
    } else if( true == IsAtPassengerStop ) {
        if( tableUpdateStandingAtStop( command, point ) ) { return true; }
    } // vel 0, at passenger stop
    else {
        // HACK: momentarily deactivate W4 to trick the controller into moving closer
        point.fVelNext = -1;
    } // vel 0, outside of passenger stop
    return false;
}

bool
TController::TableStandsAtStopPoint() const {
    return std::ranges::any_of( sSpeedTable, [ this ]( TSpeedPos const &point ) {
        return point.flags.HasAll( SpeedPointFlag::enabled | SpeedPointFlag::passengerStop )
            && point.fDist <= passengerstopmaxdistance
            && point.fDist >= -fLength
            && timetable::stop_point_is_for( point.evEvent->input_text(), asNextStop ); } );
}

bool
TController::TableUpdateStopPoint( TCommandType &Command, TSpeedPos &Point, double const Signaldistance ) {
    // stop points are irrelevant when not in one of the basic modes
    if( false == OrderCurrentGet().HasAny( DriverOrder::shunt | DriverOrder::looseShunt | DriverOrder::obeyTrain | DriverOrder::bank ) ) { return true; }
    // jeśli przystanek, trzeba obsłużyć wg rozkładu
    drivingFlags.stopPointFound = true;
    // the W4 and the timetable name the station each in its own file, so the two spellings are compared by their key:
    // with or without the polish letters, in any case, with spaces or underscores
    if( false == timetable::stop_point_is_for( Point.evEvent->input_text(), asNextStop ) )
    { // jeśli nazwa nie jest zgodna
        tableUpdateOtherStopPoint( Point );
        return true; // ignorowanie jakby nie było tej pozycji
    }
    if( drivingFlags.shuntPastStop ) {
        // the W4 neither holds the shunting driver nor makes them one of a train, and stays in the table for the train they
        // may be again at it, unless left behind. pick_optimal_speed() ends this as soon as they drive a train
        if( Point.fDist < -fLength ) {
            Point.ResetFlags();
        }
        Point.fVelNext = -1;
        return true;
    }
    if (drivingFlags.stopPoint) // jeśli pomijanie W4, to nie sprawdza czasu odjazdu
    { // tylko gdy nazwa zatrzymania się zgadza
        tableUpdateStationRadioChannel();
        IsScheduledPassengerStopVisible = true; // block potential timetable rewind if the next stop shows up later in the scan
        if (false == TrainParams.IsStop())
        { // jeśli nie ma tu postoju
            if( tableUpdateStationPassed( Point ) ) { return true; }
        } // koniec obsługi przelotu na W4
        else {
            if( tableUpdateStationStop( Command, Point, Signaldistance ) ) { return true; }
        } // koniec obsługi zatrzymania na W4
    } // koniec warunku pomijania W4 podczas zmiany czoła
    else
    { // skoro pomijanie, to jechać i ignorować W4
        Point.ResetFlags(); // W4 nie liczy się już (nie zatrzymuje jazdy)
        Point.fVelNext = -1;
        return true; // nie analizować prędkości
    }

    return false; //
}

// a road speed sign (W27/W27a) passed by the head stays in the table until the rear is past it too. not for cars: their
// passed events leave the table at the latest when the rear passes them (TableCheck), before the table update sees that
bool
TController::is_road_velocity_held( TSpeedPos const &Point ) const {

    return Point.flags.HasAll(SpeedPointFlag::roadSpeed)
        && occupied->CategoryFlag != 2
        && Point.fDist >= -fLength;
}

// a passed event is handled once and then dropped from the table, except a road speed sign held for the rear
void
TController::TableDropPassedEvent( TSpeedPos &Point ) const {

    if( is_road_velocity_held( Point ) ) {
        Point.flags |= SpeedPointFlag::roadSpeedHeld;
        return;
    }
    Point.Clear();
}

// the lowest road speed of the signs past the given one that the head has passed: held until the rear is past them too,
// or passed in this very tick and not marked as held yet; -1 if there's none
double
TController::held_road_velocity_beyond( TSpeedPos const &Point ) const {

    auto lowest { -1.0 };
    for( auto const &held : sSpeedTable ) {
        using SpeedPointFlag::enabled;
        using SpeedPointFlag::roadSpeed;
        if( ( held.flags & ( enabled | roadSpeed ) ) != ( enabled | roadSpeed )
         || held.fDist >= 0.0
         || held.fDist <= Point.fDist ) {
            continue;
        }
        lowest = min_speed( lowest, held.fVelNext );
    }
    return lowest;
}

// a road speed (W27/W27a) lower than the one in force holds once the head passes the sign, a higher one only once the
// whole train is past it (a car takes it from the head). the first pass after the head handles the sign as before, the
// entry is then only held for the rear: returns true for it, so the rest of the table update leaves it out
bool
TController::TableUpdateRoadVelocity( TSpeedPos &Point ) {

    if( Point.fDist >= 0.0 ) { return false; }

    if( occupied->CategoryFlag == 2 ) {
        VelRoad = Point.fVelNext;
        return false;
    }

    auto const isrearpast { Point.fDist < -fLength };
    if( isrearpast ) {
        // the rear past it, but not past a sign after it the head has passed too: none of those may be exceeded, so a
        // lower one (W27a 60 within a train's length after a 120) stays in force
        VelRoad = min_speed( Point.fVelNext, held_road_velocity_beyond( Point ) );
    }
    else if( Point.fVelNext == min_speed( Point.fVelNext, VelRoad ) ) {
        VelRoad = Point.fVelNext;
    }
    if( false == Point.flags.HasAll(SpeedPointFlag::roadSpeedHeld) ) {
        return false;
    }
    if( isrearpast ) {
        Point.Clear();
    }
    return true;
}

// a reduced speed shown by a signal holds to the end of the interlocking area the signal guards (Ie-1), and that end is
// marked on the main track with a SignalAreaEnd event. on a track without the marker the speed holds as it did before:
// until the next signal, or until no signal, switch or stop point is left in the scan
void
TController::TableUpdateSignalAreaEnd( TSpeedPos &Point ) {

    // the switches lie in front of the marker, so the whole train has left them once its rear end is past it
    if( Point.fDist >= -fLength ) {
        if( SignalAreaEndDist < 0.0
         && OrderCurrentGet().HasAll(DriverOrder::obeyTrain) ) {
            // the table is sorted by distance, so the first marker is the nearest one
            SignalAreaEndDist = Point.fDist + fLength;
        }
        return;
    }

    // in shunting the marker stays, a train order given before the next signal still finds it
    if( false == OrderCurrentGet().HasAll(DriverOrder::obeyTrain) ) { return; }

    // a passed signal at stop (0) keeps holding the train, only a reduced speed ends here
    if( VelSignalLast > 0.0 && signalSpeedEnd != signal_scope::SpeedEnd::nextSignal ) {
        if( Global.iWriteLogEnabled & 8 ) {
            WriteLog( "Speed table update for " + OwnerName() + ", left the interlocking area at " + Point.evEvent->m_name );
        }
        VelSignalLast = -1.0;
    }
    Point.Clear();
}

bool TController::point_limit_latched( basic_event const *Cell ) const {

    return std::ranges::any_of(
        m_pointlimits,
        [&]( point_limit const &Limit ) { return Limit.source == Cell; } );
}

double TController::point_limit_end( glm::dvec3 const &Heading ) const {

    auto const origin { pVehicle->GetPosition() };
    auto result { 0.0 };
    auto first { true };
    for( auto const *vehicle : { pVehicles[ VehicleEnd::front ], pVehicles[ VehicleEnd::rear ] } ) {
        if( vehicle == nullptr ) { continue; }
        for (auto const side : VehicleEnds) {
            auto const along { glm::dot( vehicle->CouplerPosition( side ) - origin, Heading ) };
            result = ( first ? along : std::max( result, along ) );
            first = false;
        }
    }
    return result;
}

void TController::latch_point_limit( TSpeedPos const &Point ) {

    if( point_limit_latched( Point.evEvent ) ) { return; }
    m_pointlimits.emplace_back(
        Point.evEvent, Point.fVelNext, Point.fDist + Point.fPointDist, Point.fPointDist, travel_direction() );
    if( Global.iWriteLogEnabled & 8 ) {
        WriteLog( "Speed table update for " + OwnerName() + ", latched point limit of " + Point.evEvent->m_name
            + ": " + to_string( Point.fVelNext, 0 ) + " in " + to_string( m_pointlimits.back().distance, 0 ) + " m" );
    }
}

// moves the latched point limits by the movement of the measured vehicle since the last update
void TController::movePointLimits( glm::dvec3 const &position ) {
    auto const movement { position - m_pointlimitsposition };
    auto const length { glm::length( movement ) };
    if( length >= 200.0 ) {
        // a longer jump between two updates isn't driving: the consist was moved elsewhere
        m_pointlimits.clear();
    }
    else if( length > 0.0 ) {
        auto const step { movement / length };
        for( auto &limit : m_pointlimits ) {
            if( glm::length( limit.heading ) < 0.5 ) {
                // the way wasn't known when the limit was latched, the head was passing the cell
                limit.heading = step;
            }
            auto const along { glm::dot( step, limit.heading ) };
            limit.distance += ( along >= 0.0 ? -length : length );
            // the way towards the point follows the line, step by step; a step far off it
            // (a jolt of a standing vehicle) doesn't turn it
            if( std::abs( along ) > 0.5 ) {
                limit.heading = ( along >= 0.0 ? step : -step );
            }
        }
    }
}

// whether a latched point limit is to be dropped: passed, left behind, or read anew by the speed table
bool TController::isPointLimitDone( point_limit const &limit, glm::dvec3 const &travel ) const {
    // passed by the head
    if( limit.distance < 0.0 ) {
        if( Global.iWriteLogEnabled & 8 ) {
            WriteLog( "Speed table update for " + OwnerName() + ", passed point limit of " + limit.source->m_name );
        }
        return true;
    }
    // the head backed up behind the cell: the speed table reads it again if it is ahead
    if( limit.distance > limit.celldistance + 1.0 ) {
        if( Global.iWriteLogEnabled & 8 ) {
            WriteLog( "Speed table update for " + OwnerName() + ", left behind point limit of " + limit.source->m_name );
        }
        return true;
    }
    // the cell ahead of the head again, going towards the point after backing up past the cell: it is read anew
    // (not while backing up: the cell may as well be scanned from the other side)
    return glm::dot( travel, limit.heading ) > 0.0
        && std::ranges::any_of(
        sSpeedTable,
        [&]( TSpeedPos const &Point ) {
            using enum SpeedPointFlag;
            return Point.evEvent == limit.source
                && Point.flags.HasAll(enabled | event | pointSpeed)
                && Point.fDist > 0.0; } );
}

void TController::update_point_limits() {

    if( pVehicle == nullptr ) { return; }
    auto const position { pVehicle->GetPosition() };
    if( m_pointlimitsvehicle == pVehicle ) {
        movePointLimits( position );
    }
    // a change of the vehicle (another cab) starts the measure from its place
    auto const vehiclechanged { m_pointlimitsvehicle != pVehicle };
    auto const previousposition { m_pointlimitsposition };
    m_pointlimitsvehicle = pVehicle;
    m_pointlimitsposition = position;
    // the consist, as its end vehicles and its length
    auto const *front { pVehicles[ VehicleEnd::front ] };
    auto const *rear { pVehicles[ VehicleEnd::rear ] };
    auto const consistchanged {
        false == ( ( front == m_pointlimitsends[ 0 ] && rear == m_pointlimitsends[ 1 ] )
                || ( front == m_pointlimitsends[ 1 ] && rear == m_pointlimitsends[ 0 ] ) )
        || std::abs( fLength - m_pointlimitslength ) > 0.5 };
    m_pointlimitsends[ 0 ] = front;
    m_pointlimitsends[ 1 ] = rear;
    m_pointlimitslength = fLength;
    // vehicles coupled or uncoupled at the end towards the point move the head towards it or away. only a change of
    // the consist counts, as the end measured from the vehicle shifts on curves. another vehicle measured from (a cab
    // change, which may come with a coupling in the same order) moves the end measured before to its place
    for( auto &limit : m_pointlimits ) {
        if( glm::length( limit.heading ) < 0.5 ) { continue; }
        auto const consistend { point_limit_end( limit.heading ) };
        if( limit.endknown && consistchanged ) {
            auto const previousend {
                vehiclechanged ?
                    limit.end + glm::dot( previousposition - position, limit.heading ) :
                    limit.end };
            limit.distance -= consistend - previousend;
        }
        limit.end = consistend;
        limit.endknown = true;
    }

    auto const travel { travel_direction() };
    std::erase_if(
        m_pointlimits,
        [this, &travel]( point_limit const &Limit ) { return isPointLimitDone( Limit, travel ); } );
}

void TController::apply_point_limits( double &Velocity, double &Distance, double &Next, double &Acceleration ) {

    auto const travel { travel_direction() };
    for( auto const &limit : m_pointlimits ) {
        // latched with no limit, or passed (dropped at the next update)
        if( limit.velocity < 0.0 || limit.distance <= 0.0 ) { continue; }
        // going away from the point, or the way isn't known
        if( glm::dot( travel, limit.heading ) <= 0.0 ) { continue; }
        // the same as for a point of the speed table ahead
        auto const v { limit.velocity };
        auto const d { limit.distance };
        auto a { ( v * v - occupied->Vel * occupied->Vel ) / ( 25.92 * d ) };
        if( occupied->Vel < v ) {
            auto const brakingdistance { 1.2 * fBrakeDist * braking_distance_multiplier( static_cast<float>( v ) ) };
            if( brakingdistance > 0.0 ) {
                a = std::lerp( a, AccPreferred, std::clamp( ( d - brakingdistance ) / brakingdistance, 0.0, 1.0 ) );
            }
        }
        if( d < point_limit_approach() && v < Velocity ) {
            Velocity = v;
        }
        if( a <= Acceleration
         && ( v < Next || Next < 0 ) ) {
            Acceleration = a;
            Next = v;
            Distance = d;
            bStopTargetIsPassengerStop = false;
        }
    }
}

double TController::point_limit_approach() const {
    // a point limit holds at its point and not a metre beyond, so the braking curve alone leaves a slow consist
    // coasting above it (the deceleration asked for is below what makes the driver brake). within the final
    // approach, and five seconds of the present speed before it, the speed is held down to it already
    return fMaxProximityDist + occupied->Vel / 3.6 * 5.0;
}

glm::dvec3 TController::travel_direction() const {

    if( pVehicle == nullptr || iDirection == 0 ) { return glm::dvec3 { 0.0 }; }
    // the direction is given against the couplers of the vehicle the driver is in, which is the vehicle measured;
    // along its own length it follows the track, where the chord of a long consist on a curve doesn't
    auto const along { pVehicle->CouplerPosition( VehicleEnd::front ) - pVehicle->CouplerPosition( VehicleEnd::rear ) };
    auto const length { glm::length( along ) };
    if( length < 0.001 ) { return glm::dvec3 { 0.0 }; }
    return ( iDirection > 0 ? along : -along ) / length;
}

// a PointVelocity limit. returns true when the position is done with
bool TController::tableUpdatePointLimit( TSpeedPos &point ) {
    // PointVelocity: no signal, no command, only the limit at its point
    // done once the head passes the point
    if( point.fDist + point.fPointDist < 0.0 ) {
        if( Global.iWriteLogEnabled & 8 ) {
            WriteLog( "Speed table update for " + OwnerName() + ", passed point limit of " + point.GetName() );
        }
        point.Clear();
        return true;
    }
    if( point.fDist < 0.0 ) {
        if( point_limit_latched( point.evEvent ) ) {
            // a table built anew found under the consist a cell whose state holds already
            point.Clear();
            return true;
        }
        if( point.fVelNext != 0.0 ) {
            // the head passed the cell: what it says now holds at the point, whatever happens to the table.
            // a stop at 0 stays in the table, where the cell can still release it
            latch_point_limit( point );
            point.Clear();
            return true;
        }
    }
    return false;
}

// an event behind the head of the train. returns true when the event is done with
bool TController::tableUpdatePassedEvent( TSpeedPos &point, int const pointIndex ) {
    if( SemNextIndex == pointIndex ) {
        if( Global.iWriteLogEnabled & 8 ) {
            WriteLog( "Speed table update for " + OwnerName() + ", passed semaphor " + sSpeedTable[ SemNextIndex ].GetName() );
        }
        SemNextIndex = npos; // jeśli minęliśmy semafor od ograniczenia to go kasujemy ze zmiennej sprawdzającej dla skanowania w przód
    }
    if( SemNextStopIndex == pointIndex ) {
        if( Global.iWriteLogEnabled & 8 ) {
            WriteLog( "Speed table update for " + OwnerName() + ", passed semaphor " + sSpeedTable[ SemNextStopIndex ].GetName() );
        }
        SemNextStopIndex = npos; // jeśli minęliśmy semafor od ograniczenia to go kasujemy ze zmiennej sprawdzającej dla skanowania w przód
    }
    switch( point.evEvent->input_command() ) {
        // TBD, TODO: expand emergency_brake handling to a more generic security system signal
        case TCommandType::cm_EmergencyBrake: {
            pVehicle->RadioStop();
            point.Clear(); // signal received, deactivate
            return true;
        }
        case TCommandType::cm_SecuritySystemMagnet: {
            // the magnet of the occupied vehicle, behind the head of the train by the vehicles it pushes (eu07/maszyna#592)
            auto magnetlocation { occupied->SecuritySystem.MagnetLocation };
            for( auto const *vehicle { pVehicles[ VehicleEnd::front ] }; vehicle != nullptr && vehicle != pVehicle; vehicle = vehicle->Next() ) {
                magnetlocation += vehicle->physics->Dim.L;
            }
            auto const magnetrange { 1.0 };
            auto const ismagnetpassed { point.fDist < -( magnetlocation + magnetrange ) };
            if( point.fDist < -magnetlocation && (occupied->Vel > EU07_AI_NOMOVEMENT || false == ismagnetpassed) ) {
                // NOTE: normally we'd activate the magnet once the leading vehicle passes it
                // but on a fresh scan after direction change it would be detected as long as it's under consist, and meet the (simple) activation condition
                // thus we're doing a more precise check in such situation (we presume direction change takes place only if the vehicle is standing still)
                occupied->SecuritySystem.set_cabsignal_lock(!aiControlled); // don't make life difficult for the ai, but a human driver is a fair game
                PutCommand(point.evEvent->input_text(), point.evEvent->input_value(1), point.evEvent->input_value(2), nullptr);
            }
            if( ismagnetpassed ) {
                point.Clear();
                occupied->SecuritySystem.set_cabsignal_lock(false);
            }
            return true;
        }
        default: {
            break;
        }
    }
    return false;
}

// an event ahead of the head of the train. returns true when the event is done with
bool TController::tableUpdateEventAhead( TSpeedPos &point, int const pointIndex ) {
    // bail out early for signals which activate when passed
    // TBD: make it an event method?
    switch( point.evEvent->input_command() ) {
        case TCommandType::cm_EmergencyBrake: {
            return true;
        }
        case TCommandType::cm_SecuritySystemMagnet: {
            return true;
        }
        default: {
            break;
        }
    }

    if( point.IsProperSemaphor( OrderCurrentGet() ) ) {
        // special rule for cars: ignore stop signals at distance too short to come to a stop
        // as trying to stop in such situation is likely to place the car on train tracks
        if( is_car()
         && point.fVelNext != -1.0
         && point.fVelNext < 1.0
         && point.fDist < -0.5 + std::min(fBrakeDist * 0.2, occupied->Vel * 0.2) ) {
            point.Clear();
            return true;
        }
        // jeśli jest mienięty poprzedni semafor a wcześniej
        // byl nowy to go dorzucamy do zmiennej, żeby cały czas widział najbliższy
        if( SemNextIndex == npos ) { // NOSONAR
            SemNextIndex = pointIndex;
            if( Global.iWriteLogEnabled & 8 ) {
                WriteLog( "Speed table update for " + OwnerName() + ", next semaphor is " + sSpeedTable[ SemNextIndex ].GetName() );
            }
        }
        if( SemNextStopIndex == npos
         || ( sSpeedTable[SemNextStopIndex].fVelNext != 0
           && point.fVelNext == 0 ) ) {
            SemNextStopIndex = pointIndex;
        }
    }
    return false;
}

// the end of shunting (W5)
void TController::tableUpdateOutsideStation( double &velocity, TSpeedPos const &point ) {
    if (OrderCurrentGet() & DriverOrder::obeyTrain)
    { // w trybie pociągowym: można przyspieszyć do wskazanej prędkości (po zjechaniu z rozjazdów)
        velocity = -1.0; // ignorować?
        if( VelSignalLast > 0.0 && signalSpeedEnd == signal_scope::SpeedEnd::nextSignal ) {
            // the signal holds past the board
        }
        else if ( point.fDist < 0.0) { // jeśli wskaźnik został minięty
            VelSignalLast = velocity; //ustawienie prędkości na -1
        }
        else if( false == drivingFlags.switchFound ) { // jeśli rozjazdy już minięte
            VelSignalLast = velocity; //!!! to też koniec ograniczenia
        }
    }
    else
    { // w trybie manewrowym: skanować od niego wstecz, stanąć po wyjechaniu za sygnalizator i zmienić kierunek
        velocity = 0.0; // zmiana kierunku może być podanym sygnałem, ale wypadało by zmienić światło wcześniej
        if( false == drivingFlags.switchFound ) { // jeśli nie ma rozjazdu
            // check for presence of a signal facing the opposite direction
            // if there's one, we'll want to pass it before changing direction
            basic_event *foundevent = nullptr;
            if( point.fDist - fMaxProximityDist > 0 ) {
                auto scandistance{ point.fDist + fLength - fMaxProximityDist };
                auto *scanvehicle{ pVehicles[ VehicleEnd::rear ] };
                auto scandirection{ scanvehicle->DirectionGet() * scanvehicle->RaDirectionGet() };
                BackwardTraceRoute( scandistance, scandirection, scanvehicle, foundevent, -1, VehicleEnd::front, false );
            }
            if( foundevent == nullptr ) {
                drivingFlags.trackEnd = true; // to dalsza jazda trwale ograniczona (W5, koniec toru)
            }
        }
    }
}

// a signal of the automatic block at stop
void TController::tableUpdateAutomaticBlockStop( double &velocity, TSpeedPos const &point ) {
    // jeśli S1 na SBL
    if( occupied->Vel < 2.0 && point.fDist < fMaxProximityDist && Obstacle.distance > 1000 ) {
        // stanąć nie musi, ale zwolnić przynajmniej
        // jest w maksymalnym zasięgu to można go pominąć (wziąć drugą prędkosć)
        // as long as there isn't any obstacle in arbitrary view range
        eSignSkip = point.evEvent;
        // jazda na widoczność - skanować możliwość kolizji i nie podjeżdżać zbyt blisko
        // usunąć flagę po podjechaniu blisko semafora zezwalającego na jazdę
        // ostrożnie interpretować sygnały - semafor może zezwalać na jazdę pociągu z przodu!
        drivingFlags.visibility = true;
        // store the ordered restricted speed and don't exceed it until the flag is cleared
        VelRestricted = point.evEvent->input_value(2);
    }
    if( eSignSkip != point.evEvent ) {
        // jeśli ten SBL nie jest do pominięcia to ma 0 odczytywać
        velocity = point.evEvent->input_value( 1 );
    }
}

// a signal behind the head of the train. returns true when the signal is done with
bool TController::tableUpdateSignalPassed( TSpeedPos &point, int const pointIndex ) {
    // the speed a road asks for ahead of a place (a bus coming back from its bay) ends there: nothing farther on would end it, as a
    // signal does, and the vehicle would keep to it for as long as there's a junction ahead
    if( point.fVelNext > 0.0 && typeid( *point.evEvent ) == typeid( road_order ) ) {
        if( VelSignalLast == 0.0 ) {
            // it told the vehicle to stop before that
            VelSignalLast = -1.0;
        }
        point.Clear();
        return true;
    }
    // for human-driven vehicles ignore the signal if it was passed by sufficient distance
    if( false == aiControlled
     && point.fDist < -1 * std::max(fLength + 100, 250.0) ) {
        VelSignal = -1.0;
        point.Clear();
        return true;
    }
    // for ai-driven vehicles always play by the rules
    else {
        VelSignalLast = point.fVelNext; //minięty daje prędkość obowiązującą
        signalSpeedEnd = point.speedEnd;
        signalSwitches.Enter();
        // a marker before this signal ends the interlocking area of an earlier signal, not the area of this one
        // (a train longer than the way between the two, or one which started standing over the marker)
        std::ranges::for_each( sSpeedTable | std::views::take( pointIndex ), clear_signal_area_end );
        if( signalSpeedEnd == signal_scope::SpeedEnd::switches ) {
            // a long train may still be on them
            std::ranges::for_each( sSpeedTable | std::views::take( pointIndex ), mark_switch_before_signal );
        }
    }
    return false;
}

// the switches the signal passed last protects: a reduced speed which holds up to them ends once the train has left them,
// whatever lies ahead (Ie-1 par. 4 ust. 8). the end of the interlocking area marked in the scenery works beside it
void TController::updateSignalSwitches() {
    if( VelSignalLast <= 0.0 || signalSpeedEnd != signal_scope::SpeedEnd::switches ) { return; }
    auto switchahead { false };
    // the table is sorted by distance
    for( auto const &point : sSpeedTable ) {
        if( point.flags.HasAll(SpeedPointFlag::event) && point.flags.HasAll(SpeedPointFlag::signal) && point.fDist > 0.0 ) {
            // the switches past the next signal are of that one
            break;
        }
        if( point.flags.HasAll(SpeedPointFlag::switchTrack) && false == point.flags.HasAny(SpeedPointFlag::switchBeforeSignal)
         && point.fDist + point.trTrack->Length() + fLength > 0.0 ) {
            switchahead = true;
            SwitchClearDist = point.fDist + point.trTrack->Length() + fLength;
        }
    }
    if( signalSwitches.Left( switchahead ) ) {
        if( Global.iWriteLogEnabled & 8 ) {
            WriteLog( "Speed table update for " + OwnerName() + ", left the switches of the last signal" );
        }
        VelSignalLast = -1.0;
    }
}

// a signal ahead of the head of the train
void TController::tableUpdateSignalAhead( double &velocity, TSpeedPos const &point, double &signalDistance ) {
    //jeśli z przodu to dajemy flagę, że jest
    drivingFlags.signalFound = true;
    signalDistance = std::min( point.fDist, signalDistance );
    // if there's another vehicle closer to the signal, then it's likely its intended recipient
    // HACK: if so, make it a stop point, to prevent non-signals farther down affect us
    auto const isforsomeoneelse { is_train() && Obstacle.distance < point.fDist };
    if( point.fDist <= signalDistance ) {
        if( isforsomeoneelse ) {
            VelSignalNext = 0.0;
            velocity = 0.0;
        }
        else {
            VelSignalNext = point.fVelNext;
            if( velocity < 0 ) {
                velocity = fVelMax;
                VelSignal = fVelMax;
            }
        }
    }
}

// a speed limit of a given length (W9) behind the head of the train
void TController::tableUpdateSectionSpeedLength( TSpeedPos &point ) {
    if (point.fVelNext == min_speed(point.fVelNext, VelLimitLast) && point.fVelNext != VelLimitLast)
    {
        // jeśli ograniczenie jest mniejsze niż obecne to obowiązuje od zaraz
        VelLimitLast = point.fVelNext;
    }
    else if (point.fDist < -fLength && point.fVelNext != VelLimitLast)
    {
        // jeśli większe to musi wyjechać za poprzednie
        VelLimitLast = point.fVelNext;
    }
    else if (point.fDist < -fLength - point.fSectionVelocityDist)
    {
        VelLimitLast = -1.0;
        if (Global.iWriteLogEnabled & 8)
        {
            WriteLog("TableUpdate: Event is behind. SVD > 0: " + point.evEvent->m_name);
        }
        point.Clear(); // wyjechaliśmy poza poprzednie, można skasować
    }
}

// a speed limit over a section (W9) behind the head of the train
void TController::tableUpdateSectionSpeed( TSpeedPos &point ) {
    // teraz trzeba sprawdzić inne warunki
    if (point.fSectionVelocityDist == 0.0)
    {
        if (Global.iWriteLogEnabled & 8)
        {
            WriteLog("TableUpdate: Event is behind. SVD = 0: " + point.evEvent->m_name);
        }
        point.Clear(); // jeśli punktowy to kasujemy i nie dajemy ograniczenia na stałe
    }
    else if (point.fSectionVelocityDist < 0.0)
    {
        // ograniczenie obowiązujące do następnego
        if (point.fVelNext == min_speed(point.fVelNext, VelLimitLast) && point.fVelNext != VelLimitLast)
        {
            // jeśli ograniczenie jest mniejsze niż obecne to obowiązuje od zaraz
            VelLimitLast = point.fVelNext;
        }
        else if (point.fDist < -fLength)
        {
            // jeśli większe to musi wyjechać za poprzednie
            VelLimitLast = point.fVelNext;
            if (Global.iWriteLogEnabled & 8)
            {
                WriteLog("TableUpdate: Event is behind. SVD < 0: " + point.evEvent->m_name);
            }
            point.Clear(); // wyjechaliśmy poza poprzednie, można skasować
        }
    }
    else
    { // jeśli większe to ograniczenie ma swoją długość
        tableUpdateSectionSpeedLength( point );
    }
}

// what the kind of the event asks for. returns true when the event is done with
bool TController::tableUpdateEventKind( double &velocity, TSpeedPos &point, double &signalDistance, int const pointIndex ) {
    if (point.flags & SpeedPointFlag::outsideStation)
    { // jeśli W5, to reakcja zależna od trybu jazdy
        tableUpdateOutsideStation( velocity, point );
    }
    else if ( point.flags & SpeedPointFlag::stopOnAutomaticBlock) {
        tableUpdateAutomaticBlockStop( velocity, point );
    }
    else if ( point.IsProperSemaphor(OrderCurrentGet()))
    { // to semaphor
        if( point.fDist < 0 ) {
            if( tableUpdateSignalPassed( point, pointIndex ) ) { return true; }
        }
        else {
            tableUpdateSignalAhead( velocity, point, signalDistance );
        }
    }
    else if ( point.flags & SpeedPointFlag::roadSpeed)
    { // to W27/W27a
        if( TableUpdateRoadVelocity( point ) ) {
            return true;
        }
    }
    else if ( point.flags & SpeedPointFlag::sectionSpeed && point.fDist < 0)
    { // to W9
        tableUpdateSectionSpeed( point );
	}
    return false;
}

// a shunting signal (Tm)
void TController::tableUpdateShuntSignal( double &velocity, TCommandType &command, TSpeedPos &point ) {
    if( velocity == 0.0
     && true == OrderCurrentGet().HasAll(DriverOrder::obeyTrain) ) {
        // jeśli tryb pociągowy a tarcze ma ShuntVelocity 0 0
        velocity = -1; // ignorować, chyba że prędkość stanie się niezerowa
        if( true == point.flags.HasAll(SpeedPointFlag::elapsed) ) {
            // a jak przejechana to można usunąć, bo podstawowy automat usuwa tylko niezerowe
            point.Clear();
        }
    }
    else if( command == TCommandType::cm_Unknown && velocity != 0.0 ) {
        // jeśli jeszcze nie ma komendy
        // komenda jest tylko gdy ma jechać, bo stoi na podstawie tabelki
        // jeśli nie było komendy wcześniej - pierwsza się liczy - ustawianie VelSignal
        command = TCommandType::cm_ShuntVelocity; // w trybie pociągowym tylko jeśli włącza tryb manewrowy (v!=0.0)
        // Ra 2014-06: (VelSignal) nie może być tu ustawiane, bo Tm może być daleko
        if (VelSignal == 0.0)
        {
            // aby stojący ruszył
            VelSignal = velocity;
        }
        if (point.fDist < 0.0)
        {
            // jeśli przejechany
            //!!! ustawienie, gdy przejechany jest lepsze niż wcale, ale to jeszcze nie to
            VelSignal = velocity;
            // to można usunąć (nie mogą być usuwane w skanowaniu)
            point.Clear();
        }
    }
}

// a signal which lets the train go
void TController::tableUpdateGoSignal( double const velocity, TCommandType &command, TSpeedPos &point ) {
    // bo wartość 0.1 służy do hamowania tylko
    command = TCommandType::cm_SetVelocity; // może odjechać
    // Ra 2014-06: (VelSignal) nie może być tu ustawiane, bo semafor może być daleko
    // VelSignal=v; //nie do końca tak, to jest druga prędkość; -1 nie wpisywać...
    if (VelSignal == 0.0)
    {
        // aby stojący ruszył
        VelSignal = -1.0;
    }
    if (point.fDist < 0.0)
    {
        // jeśli przejechany
        VelSignal = velocity == 0.0 ? 0.0 : -1.0;
        // ustawienie, gdy przejechany jest lepsze niż wcale, ale to jeszcze nie to
        if (point.flags & SpeedPointFlag::event && (point.evEvent != eSignSkip || point.fVelNext != VelRestricted))
        {
            // jeśli event
            // ale inny niż ten, na którym minięto S1, chyba że się już zmieniło
            // sygnał zezwalający na jazdę wyłącza jazdę na widoczność (po S1 na SBL)
            drivingFlags.visibility = false;
            // remove restricted speed
            VelRestricted = -1.0;
        }
        // jeśli nie jest ograniczeniem prędkości to można usunąć
        // (nie mogą być usuwane w skanowaniu)
        TableDropPassedEvent( point );
    }
}

// a memory cell with a command, to be done once the train stands at it
void TController::tableUpdateCellCommand( TCommandType &command, TSpeedPos const &point ) {
    // jeśli prędkość jest zerowa, a komórka zawiera komendę
    eSignNext = point.evEvent; // dla informacji
    // make sure the command isn't for someone else
    auto const *vehicleahead { Obstacle.vehicle };
    cell_command::obstacle const ahead {
        Obstacle.distance,
        vehicleahead != nullptr && ( vehicleahead->ctOwner != nullptr || vehicleahead->Mechanik != nullptr ) };
    auto const ispushing { OrderCurrentGet().HasAny( DriverOrder::looseShunt | DriverOrder::bank ) };
    if (cell_command::is_for_driver( point.fDist, ahead, ispushing ))
    {
        if (true == drivingFlags.stopHere)
        {
            // jeśli ma stać, dostaje komendę od razu
            command = TCommandType::cm_Command; // komenda z komórki, do wykonania po zatrzymaniu
        }
        // NOTE: human drivers are likely to stop wherever and expect things to still work, so we give them more leeway
        else if (point.fDist <= (aiControlled ? fMaxProximityDist : std::max(250.0, fMaxProximityDist)))
        {
            // jeśli ma dociągnąć, to niech dociąga
            // (moveStopCloser dotyczy dociągania do W4, nie semafora)
            command = TCommandType::cm_Command; // komenda z komórki, do wykonania po zatrzymaniu
        }
    }
}

// the command the event gives the driver
void TController::tableUpdateEventCommand( double &velocity, TCommandType &command, TSpeedPos &point ) {
    if ( point.flags & SpeedPointFlag::shuntSignal) // jeśli Tm - w zasadzie to sprawdzić komendę!
    { // jeśli podana prędkość manewrowa
        tableUpdateShuntSignal( velocity, command, point );
    }
    else if( false == point.flags.HasAny(SpeedPointFlag::sectionSpeed) ) {
        //jeśli jakiś event pasywny ale nie ograniczenie
        if( command != TCommandType::cm_Unknown )
        {
            // an earlier command counts first
        }
        else
        {
            // jeśli nie było komendy wcześniej - pierwsza się liczy - ustawianie VelSignal
            if (velocity < 0.0 || velocity >= 1.0)
            {
                tableUpdateGoSignal( velocity, command, point );
            }
            else if (point.fDist > 0.0 && typeid(*point.evEvent) == typeid(road_order))
            {
                // a level crossing or a junction which holds the vehicle ahead: the road orders past it, which let the traffic
                // through, aren't for this vehicle yet. without this the first of them would tell the standing vehicle to drive on
                command = TCommandType::cm_SetProximityVelocity; // taken, and not acted on
            }
            else if (point.evEvent->is_command())
            {
                tableUpdateCellCommand( command, point );
            }
        }
    }
}

bool
TController::TableUpdateEvent( double &Velocity, TCommandType &Command, TSpeedPos &Point, double &Signaldistance, int const Pointindex ) {

    if( Point.flags.HasAll(SpeedPointFlag::signalAreaEnd) ) {
        // not a signal: it neither sends a command nor counts as the end of a speed limit in the scan
        TableUpdateSignalAreaEnd( Point );
        return true;
    }

    if( Point.flags.HasAll(SpeedPointFlag::pointSpeed) ) {
        return tableUpdatePointLimit( Point );
    }

    // sprawdzanie eventów pasywnych miniętych
    if( Point.fDist < 0.0 && tableUpdatePassedEvent( Point, Pointindex ) ) { return true; }
    // check signals ahead
    if( Point.fDist > 0.0 && tableUpdateEventAhead( Point, Pointindex ) ) { return true; }
    if( tableUpdateEventKind( Velocity, Point, Signaldistance, Pointindex ) ) { return true; }

    //sprawdzenie eventów pasywnych przed nami
    { // zawalidrogi nie ma (albo pojazd jest samochodem), sprawdzić sygnał
        tableUpdateEventCommand( Velocity, Command, Point );
    } // jeśli nie ma zawalidrogi

    return false;
}

void TController::TablePurger()
{ // odtykacz: usuwa mniej istotne pozycje ze środka tabelki, aby uniknąć zatkania
    //(np. brak ograniczenia pomiędzy zwrotnicami, usunięte sygnały, minięte odcinki łuku)
    if( sSpeedTable.size() < 2 ) {
        return;
    }
    // simplest approach should be good enough for start -- just copy whatever is still relevant, then swap
    auto const isexpendable = []( TSpeedPos const &Speedpoint ) {
        using enum SpeedPointFlag;
        return
            false == Speedpoint.flags.HasAny( enabled )
         || ( ( Speedpoint.flags & ( elapsed | track | curve | switchTrack ) ) == ( elapsed | track | curve )
           && Speedpoint.fVelNext < 0.0 ); };
    // do a trial run first, to see if we need to bother at all
    std::size_t trimcount{ 0 };
    for( std::size_t idx = 0; idx < sSpeedTable.size() - 1; ++idx ) {
        // NOTE: we could break out early here, but running through entire thing gives us exact size needed for new table
        if( isexpendable( sSpeedTable[ idx ] ) ) {
            ++trimcount;
        }
    }
    if( trimcount == 0 ) {
        // there'd be no gain, may as well bail
        return;
    }
    std::vector<TSpeedPos> trimmedtable; trimmedtable.reserve( sSpeedTable.size() - trimcount );
    // the indices are only valid for the old table, so the new placements are recorded separately
    // and assigned once the new table is complete
    auto semnextindex { std::size_t( -1 ) };
    auto semnextstopindex { std::size_t( -1 ) };
    auto const trackplacement = [&]( std::size_t const Index, bool const Kept ) {
        // a trimmed point leaves the index invalid, a kept one lands where the new table ends
        if( Index == SemNextIndex ) {
            semnextindex = ( Kept ? trimmedtable.size() : std::size_t( -1 ) );
        }
        if( Index == SemNextStopIndex ) {
            semnextstopindex = ( Kept ? trimmedtable.size() : std::size_t( -1 ) );
        } };

    for( std::size_t idx = 0; idx < sSpeedTable.size() - 1; ++idx ) {
        auto const &speedpoint = sSpeedTable[ idx ];
        auto const kept { false == isexpendable( speedpoint ) };
        trackplacement( idx, kept );
        if( false == kept ) { continue; }
        // we're left with useful speed point record we should copy
        trimmedtable.emplace_back( speedpoint );
    }
    // always copy the last entry; an index pointing at it has to follow it as well
    trackplacement( sSpeedTable.size() - 1, true );
    trimmedtable.emplace_back( sSpeedTable.back() );

    SemNextIndex = semnextindex;
    SemNextStopIndex = semnextstopindex;

    if( Global.iWriteLogEnabled & 8 ) {
        WriteLog( std::format( "Speed table garbage collection for {} cut away {}{}", OwnerName(), trimcount, trimcount == 1 ? " record" : " records" ) );
    }
    // update the data
    std::swap( sSpeedTable, trimmedtable );
    iLast = static_cast<int>( sSpeedTable.size() - 1 );
};

void TController::TableSort() {

    if( sSpeedTable.size() < 3 ) {
        // we skip last slot and no point in checking if there's only one other entry
        return;
    }
    // the last slot holds the track the scan stopped at and stays where it is.
    // a single bubble pass is not enough: TableTraceRoute() adds the events of a track before the
    // track itself, so a track with k scanned events lands k places too far and needs k passes
    auto const sortedcount { static_cast<std::size_t>( iLast ) };
    auto const inrange = [&]( std::size_t const Index ) {
        return Index < sortedcount; };
    // the placements point at semaphor entries; remember which ones, the sort moves them around
    auto const *semnextevent { inrange( SemNextIndex ) ? sSpeedTable[ SemNextIndex ].evEvent : nullptr };
    auto const *semnextstopevent { inrange( SemNextStopIndex ) ? sSpeedTable[ SemNextStopIndex ].evEvent : nullptr };

    std::stable_sort(
        std::begin( sSpeedTable ), std::begin( sSpeedTable ) + sortedcount,
        []( TSpeedPos const &Left, TSpeedPos const &Right ) {
            return Left.fDist < Right.fDist; } );

    auto const relocate = [&]( basic_event const *Event, std::size_t &Index ) {
        if( Event == nullptr ) { return; }
        auto const lookup {
            std::find_if(
                std::begin( sSpeedTable ), std::begin( sSpeedTable ) + sortedcount,
                [Event]( TSpeedPos const &Point ) {
                    return Point.evEvent == Event; } ) };
        Index = (
            lookup != std::begin( sSpeedTable ) + sortedcount ?
                static_cast<std::size_t>( std::distance( std::begin( sSpeedTable ), lookup ) ) :
                std::size_t( -1 ) );
    };
    relocate( semnextevent, SemNextIndex );
    relocate( semnextstopevent, SemNextStopIndex );
}
