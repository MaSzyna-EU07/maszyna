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

// a position of the speed table: a track, a switch or an event ahead and the speed it asks for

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
#include "world/mtable.h"
#include "world/stationnames.h"
#include "world/roadturn.h"
#include "vehicle/DynObj.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/RoadOrder.h"
#include "simulation/signals.h"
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


TSpeedPos::TSpeedPos(TTrack *track, double dist, SpeedPointFlags flag)
{
    Set(track, dist, flag);
};

TSpeedPos::TSpeedPos(basic_event *sourceEvent, double dist, double length, DriverOrders order)
{
    Set(sourceEvent, dist, length, order);
};

void TSpeedPos::Clear()
{
    ResetFlags(); // brak flag to brak reakcji
    fVelNext = -1.0; // prędkość bez ograniczeń
	fSectionVelocityDist = 0.0; //brak długości
    fPointDist = 0.0;
    fDist = 0.0;
    bSeenAhead = false;
    curveLimit = -1.0;
    speedEnd = signal_scope::SpeedEnd::unknown;
    vPos = glm::dvec3(0, 0, 0);
    trTrack = nullptr; // brak wskaźnika
};

namespace {

// where the speed the signal of the event gives ends
signal_scope::SpeedEnd
speedEndOf( basic_event const &Event ) {
    auto const *cell { Global.AISignalScope ? Event.input_cell() : nullptr };
    if( cell == nullptr ) { return signal_scope::SpeedEnd::unknown; }
    auto const told { simulation::Signals().ToldBy( cell->name(), { cell->Text(), cell->Value1(), cell->Value2() } ) };
    return told.has_value() ? signal_scope::EndOf( told->indication, told->head ) : signal_scope::SpeedEnd::unknown;
}

} // namespace

void TSpeedPos::CommandCheck()
{ // sprawdzenie typu komendy w evencie i określenie prędkości
    using SpeedPointFlag::passengerStop;
    using SpeedPointFlag::stopOnAutomaticBlock;
    using SpeedPointFlag::shuntSignal;
    using SpeedPointFlag::outsideStation;
    using SpeedPointFlag::signal;
    using SpeedPointFlag::roadSpeed;
    using SpeedPointFlag::sectionSpeed;
    using SpeedPointFlag::proximitySpeed;
    using SpeedPointFlag::pointSpeed;
    using SpeedPointFlag::signalAreaEnd;
    TCommandType command = evEvent->input_command();
    double value1 = evEvent->input_value(1);
    double value2 = evEvent->input_value(2);
    // the point of a PointVelocity limit is taken anew from the current command
    flags = flags.Without(pointSpeed);
    fPointDist = 0.0;
    speedEnd = signal_scope::SpeedEnd::unknown;
    switch (command)
    {
    case TCommandType::cm_ShuntVelocity:
        // prędkość manewrową zapisać, najwyżej AI zignoruje przy analizie tabelki
        fVelNext = value1; // powinno być value2, bo druga określa "za"?
        flags |= shuntSignal;
        break;
    case TCommandType::cm_SetVelocity:
        // w semaforze typu "m" jest ShuntVelocity dla Ms2 i SetVelocity dla S1
        // SetVelocity * 0    -> można jechać, ale stanąć przed
        // SetVelocity 0 20   -> stanąć przed, potem można jechać 20 (SBL)
        // SetVelocity -1 100 -> można jechać, przy następnym ograniczenie (SBL)
        // SetVelocity 40 -1  -> PutValues: jechać 40 aż do minięcia (koniec ograniczenia(
        fVelNext = value1;
        speedEnd = speedEndOf( *evEvent );
        flags = flags.Without(shuntSignal | passengerStop | stopOnAutomaticBlock);
        flags |= signal;// nie manewrowa, nie przystanek, nie zatrzymać na SBL, ale semafor
        if (value1 == 0.0 && value2 != 0.0) // jeśli pierwsza zerowa
		// a druga nie
		{ // S1 na SBL, można przejechać po zatrzymaniu (tu nie mamy prędkości ani odległości)
			fVelNext = value2; // normalnie będzie zezwolenie na jazdę, aby się usunął z tabelki
			flags |= stopOnAutomaticBlock; // flaga, że ma zatrzymać; na pewno nie zezwoli na manewry
		}
		break;
    case TCommandType::cm_SectionVelocity:
        // odcinek z ograniczeniem prędkości
        fVelNext = value1;
        fSectionVelocityDist = value2;
        flags |= sectionSpeed;
        break;
    case TCommandType::cm_RoadVelocity:
        // prędkość drogowa (od tej pory będzie jako domyślna najwyższa)
        fVelNext = value1;
        flags |= roadSpeed;
        break;
    case TCommandType::cm_PassengerStopPoint:
        // nie ma dostępu do rozkładu
        // przystanek, najwyżej AI zignoruje przy analizie tabelki
        fVelNext = 0.0;
        flags |= passengerStop; // niestety nie da się w tym miejscu współpracować z rozkładem
        // NOTE: a stop flagged to ignore speed limits could lift the limit here (velocity -1); not done for now
        // as it might be unnecessary
        break;
    case TCommandType::cm_SetProximityVelocity:
        // musi zostać gdyż inaczej nie działają manewry
        fVelNext = -1;
        flags |= proximitySpeed;
        break;
    case TCommandType::cm_PointVelocity:
        // PointVelocity v d: the head has to be at v (-1: no limit) at the point d metres beyond the cell,
        // the limit ends when the head passes that point. the cell is read until the head passes the cell,
        // what it says then holds for the point (the warning disc of a level crossing, Osp1/Osp2)
        fVelNext = value1;
        fPointDist = std::max( value2, 0.0 );
        flags = flags.Without(shuntSignal | passengerStop | stopOnAutomaticBlock | signal); // not a signal, even if the cell was one before
        flags |= pointSpeed;
        break;
    case TCommandType::cm_OutsideStation:
        // w trybie manewrowym: skanować od niej wstecz i stanąć po wyjechaniu za sygnalizator i
        // zmienić kierunek
        // w trybie pociągowym: można przyspieszyć do wskazanej prędkości (po zjechaniu z rozjazdów)
        fVelNext = -1;
        flags |= outsideStation; // W5
        break;
    case TCommandType::cm_EmergencyBrake:
        fVelNext = -1;
        break;
    case TCommandType::cm_SecuritySystemMagnet:
        fVelNext = -1;
        break;
    case TCommandType::cm_SignalAreaEnd:
        // imposes no speed of its own, it only ends the reduced speed of the signal passed last
        fVelNext = -1;
        flags |= signalAreaEnd;
        break;
    default:
        // inna komenda w evencie skanowanym powoduje zatrzymanie i wysłanie tej komendy
        // nie manewrowa, nie przystanek, nie zatrzymać na SBL
        // jak nieznana komenda w komórce sygnałowej, to zatrzymujemy
        fVelNext = 0.0;
        // TODO: check whether clearing the shuntSignal flag doesn't cause problems
        // potentially it can invalidate a shunt signal used to transmit timetable or similar command
        flags = flags.Without(shuntSignal | passengerStop | stopOnAutomaticBlock);
    }
};

namespace {

// a point of a track or a road: takes its speed anew and looks at its switch again. returns true when the switch has
// moved under a point not passed yet, so that the route has to be scanned from it again
bool
updateTrackPoint( TSpeedPos &point ) {
    // może być NULL, jeśli koniec toru (???)
    if( point.trTrack == nullptr ) { return false; }
    point.fVelNext = point.trTrack->VelocityGet(); // aktualizacja prędkości (może być zmieniana eventem)
    if( point.fVelNext < 0.0 && point.curveLimit >= 0.0 ) {
        point.fVelNext = point.curveLimit;
    }

    if( point.trTrack->iCategoryFlag & 1 ) {
        using SpeedPointFlag::switchTrack;
        using SpeedPointFlag::switchState;
        using SpeedPointFlag::elapsed;
        // railways
        if( point.flags & switchTrack && (point.trTrack->GetSwitchState() & 1) != 0 != (point.flags.HasAny(switchState)) ) {
            // jeśli odcinek zmienny
            // czy stan się zmienił?
            // Ra: zakładam, że są tylko 2 możliwe stany
            point.flags ^= switchState;
            if (false == point.flags.HasAny(elapsed))
            {
                // jeszcze trzeba skanowanie wykonać od tego toru
                // problem jest chyba, jeśli zwrotnica się przełoży zaraz po zjechaniu z niej
                // na Mydelniczce potrafi skanować na wprost mimo pojechania na bok
                return true;
            }
        }
    }
    else {
        // roads and others
        // jeśli skrzyżowanie, ograniczyć prędkość przy skręcaniu
        // ±1 to jazda na wprost, ±2 nieby też, ale z przecięciem głównej drogi - chyba że jest równorzędne...
        // the route as the top 4 bits read without the sign: -1 counts as turning
        point.fVelNext = road_turn::Limit( point.fVelNext, point.crossRoute, point.trTrack->CrossingWay( point.crossRoute ) );
    }
    return false;
}

} // namespace

bool TSpeedPos::Update()
{
    using enum SpeedPointFlag;
    if( fDist < 0.0 ) {
        // trzeba zazanaczyć, że minięty
        flags |= elapsed;
    }
    bSeenAhead = signal_passing::seen_ahead_on_update( fDist, bSeenAhead );
    if (flags & track) {
        // road/track
        return updateTrackPoint( *this );
    }
    else if (flags & event && (false == flags.HasAny(elapsed) || fVelNext == 0.0)) {
        // jeśli event
		// ignore already passed signals, but keep an eye on overrun stops
		// (a PointVelocity cell is latched when the head passes it, except at 0, which has to be released by the cell)
		// odczyt komórki pamięci najlepiej by było zrobić jako notyfikację,
		// czyli zmiana komórki wywoła jakąś podaną funkcję
		CommandCheck(); // sprawdzenie typu komendy w evencie i określenie prędkości
	}
    return false;
};

std::string TSpeedPos::GetName() const
{
    if( flags & SpeedPointFlag::track ) // jeśli tor
        return trTrack->name();
    else if( IsTrackEnd() )
        return "end of " + trTrack->name();
    else if( flags & SpeedPointFlag::event ) // jeśli event
        return std::format( "{} [{}, {}]", evEvent->m_name, static_cast<int>( evEvent->input_value( 1 ) ), static_cast<int>( evEvent->input_value( 2 ) ) );
    else
        return "";
}

std::string TSpeedPos::TableText() const
{ // pozycja tabelki pr?dko?ci
    if (flags & SpeedPointFlag::enabled)
    { // o ile pozycja istotna
		return to_hex_str(LegacyFlagsValue(), 8) + "   " + to_string(fDist, 1, 6) +
               "   " + (fVelNext == -1.0 ? "  -" : to_string(static_cast<int>(fVelNext), 0, 3)) + "   " + GetName();
    }
    return "Empty";
}

bool TSpeedPos::IsProperSemaphor(DriverOrders order) const
{ // sprawdzenie czy semafor jest zgodny z trybem jazdy
	using SpeedPointFlag::shuntSignal;
	using SpeedPointFlag::outsideStation;
	using SpeedPointFlag::signal;
	if (false == order.HasAny(trainOrders)) // Wait_for_orders, Prepare_engine, Change_direction, Connect, Disconnect, Shunt
    {
        if (flags & (signal | shuntSignal))
            return true;
        else if (flags & outsideStation)
            return true;
    }
    else if (order & DriverOrder::obeyTrain && flags & signal)
    {
		return true;
	}
	return false; // true gdy zatrzymanie, wtedy nie ma po co skanować dalej
}

bool TSpeedPos::Set(basic_event *sourceEvent, double dist, double length, DriverOrders order, bool const Standing)
{ // zapamiętanie zdarzenia
    using enum SpeedPointFlag;
    fDist = dist;
    // an event already behind the head when found (under a train set across a signal) wasn't passed by it. a moving
    // train may be just passing it, and the distance is found in steps of a metre, so for a moving train an event a
    // little behind the head still counts as seen ahead. a standing train passes nothing: an event found behind its
    // head counts only once an update finds it ahead
    bSeenAhead = signal_passing::seen_ahead_when_found( dist, Standing );
    flags = event;
    crossRoute = 0;
    evEvent = sourceEvent;
    vPos = sourceEvent->input_location(); // współrzędne eventu albo komórki pamięci (zrzutować na tor?)
    // ignore events located behind the consist, but with exception of stop points which may be needed to update freshly received timetable
    if( dist + length < 0
     && sourceEvent->input_command() != TCommandType::cm_PassengerStopPoint ) {
        return false;
    }
    flags |= enabled;
    CommandCheck(); // sprawdzenie typu komendy w evencie i określenie prędkości
	// zależnie od trybu sprawdzenie czy jest tutaj gdzieś semafor lub tarcza manewrowa
	// jeśli wskazuje stop wtedy wystawiamy true jako koniec sprawdzania
	if (false == order.HasAny(trainOrders)) // Wait_for_orders, Prepare_engine, Change_direction, Connect, Disconnect, Shunt
    {
        if (flags & (signal | shuntSignal) && fVelNext == 0.0)
            return true;
        else if (flags & outsideStation)
            return true;
    }
    else if (order & DriverOrder::obeyTrain && flags & signal && fVelNext == 0.0)
    {
		return true;
	}
    return false; // true gdy zatrzymanie, wtedy nie ma po co skanować dalej
};

void TSpeedPos::Set(TTrack *track, double dist, SpeedPointFlags flag)
{ // zapamiętanie zmiany prędkości w torze
    fDist = dist; // odległość do początku toru
    trTrack = track;
    curveLimit = -1.0;
    if (trTrack)
    {
        crossRoute = 0;
        flags = flag | (trTrack->eType == tt_Normal ? SpeedPointFlag::track : SpeedPointFlag::track | SpeedPointFlag::switchTrack ); // zapamiętanie kierunku wraz z typem
        if (flags & SpeedPointFlag::switchTrack && trTrack->GetSwitchState() & 1)
			flags |= SpeedPointFlag::switchState;
		fVelNext = trTrack->VelocityGet();
        if (trTrack->iDamageFlag & 128)
            fVelNext = 0.0; // jeśli uszkodzony, to też stój
        if (flags & SpeedPointFlag::trackEnd)
            fVelNext = 20.0; // the end of a road: slow down. a railway ends with an entry of its own, SetTrackEnd()
        vPos =
            flags & SpeedPointFlag::reverse ?
                trTrack->CurrentSegment()->FastGetPoint_1() :
                trTrack->CurrentSegment()->FastGetPoint_0();
    }
};

void TSpeedPos::SetTrackEnd( TTrack *lastTrack, double const dist, bool const reversed ) {
    using enum SpeedPointFlag;
    // the distance is that of the last track, as the scan goes on from there: a turntable may join the end
    fDist = dist;
    fPointDist = lastTrack->Length();
    trTrack = lastTrack;
    crossRoute = 0;
    curveLimit = -1.0;
    fVelNext = 0.0;
    flags = enabled | trackEnd;
    if( reversed ) {
        flags |= reverse;
    }
    vPos = reversed ?
        lastTrack->CurrentSegment()->FastGetPoint_0() :
        lastTrack->CurrentSegment()->FastGetPoint_1();
}

void TSpeedPos::LimitCurve( double const Limit ) {
    curveLimit = Limit;
    // a point the scan only marks its place by isn't driven by, nor updated
    if( flags.HasAll( SpeedPointFlag::enabled ) && fVelNext < 0.0 && curveLimit >= 0.0 ) {
        fVelNext = curveLimit;
    }
}
