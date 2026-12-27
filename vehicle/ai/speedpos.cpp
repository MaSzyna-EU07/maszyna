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
    ResetFlags(); // no flag means no reaction
    fVelNext = -1.0; // no speed limit
	fSectionVelocityDist = 0.0; // no length
    fPointDist = 0.0;
    fDist = 0.0;
    bSeenAhead = false;
    curveLimit = -1.0;
    speedEnd = signal_scope::SpeedEnd::unknown;
    vPos = glm::dvec3(0, 0, 0);
    trTrack = nullptr; // no pointer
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
{ // checks the type of the command in the event and sets the speed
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
        // keep the shunting speed, the AI will ignore it when it goes through the table
        fVelNext = value1; // should it be value2, as the second one gives the speed "after"?
        flags |= shuntSignal;
        break;
    case TCommandType::cm_SetVelocity:
        // in a semaphore of the type "m" there is ShuntVelocity for Ms2 and SetVelocity for S1
        // SetVelocity * 0    -> may run, but has to stop before
        // SetVelocity 0 20   -> stop before, then may run at 20 (automatic block signal)
        // SetVelocity -1 100 -> may run, a limit at the next one (automatic block signal)
        // SetVelocity 40 -1  -> PutValues: run at 40 until it is passed (end of the limit)
        fVelNext = value1;
        speedEnd = speedEndOf( *evEvent );
        flags = flags.Without(shuntSignal | passengerStop | stopOnAutomaticBlock);
        flags |= signal;// not a shunting one, not a passenger stop, no stop at an automatic block signal, but a signal
        if (value1 == 0.0 && value2 != 0.0) // if the first one is zero
		// and the second one is not
		{ // S1 of an automatic block signal, may be passed after a stop (neither speed nor distance is known here)
			fVelNext = value2; // there will be a permission to run as usual, so that it leaves the table
			flags |= stopOnAutomaticBlock; // flag of the stop; it certainly gives no permission to shunt
		}
		break;
    case TCommandType::cm_SectionVelocity:
        // section with a speed limit
        fVelNext = value1;
        fSectionVelocityDist = value2;
        flags |= sectionSpeed;
        break;
    case TCommandType::cm_RoadVelocity:
        // road speed (from now on the highest one by default)
        fVelNext = value1;
        flags |= roadSpeed;
        break;
    case TCommandType::cm_PassengerStopPoint:
        // no access to the timetable here
        // passenger stop, the AI will ignore it when it goes through the table
        fVelNext = 0.0;
        flags |= passengerStop; // unfortunately there is no way to work with the timetable here
        // NOTE: a stop flagged to ignore speed limits could lift the limit here (velocity -1); not done for now
        // as it might be unnecessary
        break;
    case TCommandType::cm_SetProximityVelocity:
        // has to stay, shunting doesn't work without it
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
        // shunting: scan back from it, stop after passing the signal and change the direction
        // running as a train: may accelerate to the given speed (once off the switches)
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
        // any other command in a scanned event makes the train stop and the command is sent
        // not a shunting one, not a passenger stop, no stop at an automatic block signal
        // an unknown command in the cell of a signal means a stop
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
    // may be null at the end of the track (???)
    if( point.trTrack == nullptr ) { return false; }
    point.fVelNext = point.trTrack->VelocityGet(); // update the speed (an event can change it)
    if( point.fVelNext < 0.0 && point.curveLimit >= 0.0 ) {
        point.fVelNext = point.curveLimit;
    }

    if( point.trTrack->iCategoryFlag & 1 ) {
        using SpeedPointFlag::switchTrack;
        using SpeedPointFlag::switchState;
        using SpeedPointFlag::elapsed;
        // railways
        if( point.flags & switchTrack && (point.trTrack->GetSwitchState() & 1) != 0 != (point.flags.HasAny(switchState)) ) {
            // if the track can be switched
            // has the state changed?
            // assumes that only 2 states are possible
            point.flags ^= switchState;
            if (false == point.flags.HasAny(elapsed))
            {
                // the scan has to be done again from this track on
                // there may be a problem if the switch is thrown right after the train leaves it
                // on Mydelniczka it can scan straight on although the train went to the side
                return true;
            }
        }
    }
    else {
        // roads and others
        // on a crossroad limit the speed for turning
        // ±1 is straight on, ±2 seemingly too, but across the main road, unless the roads are equal...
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
        // has to be marked as passed
        flags |= elapsed;
    }
    bSeenAhead = signal_passing::seen_ahead_on_update( fDist, bSeenAhead );
    if (flags & track) {
        // road/track
        return updateTrackPoint( *this );
    }
    else if (flags & event && (false == flags.HasAny(elapsed) || fVelNext == 0.0)) {
        // if it is an event
		// ignore already passed signals, but keep an eye on overrun stops
		// (a PointVelocity cell is latched when the head passes it, except at 0, which has to be released by the cell)
		// reading of a memory cell would be best done as a notification,
		// i.e. a change of the cell would call a given function
		CommandCheck(); // check the type of the command in the event and set the speed
	}
    return false;
};

std::string TSpeedPos::GetName() const
{
    if( flags & SpeedPointFlag::track ) // if it is a track
        return trTrack->name();
    else if( IsTrackEnd() )
        return "end of " + trTrack->name();
    else if( flags & SpeedPointFlag::event ) // if it is an event
        return std::format( "{} [{}, {}]", evEvent->m_name, static_cast<int>( evEvent->input_value( 1 ) ), static_cast<int>( evEvent->input_value( 2 ) ) );
    else
        return "";
}

std::string TSpeedPos::TableText() const
{ // a position of the speed table
    if (flags & SpeedPointFlag::enabled)
    { // if the position matters
		return to_hex_str(LegacyFlagsValue(), 8) + "   " + to_string(fDist, 1, 6) +
               "   " + (fVelNext == -1.0 ? "  -" : to_string(static_cast<int>(fVelNext), 0, 3)) + "   " + GetName();
    }
    return "Empty";
}

bool TSpeedPos::IsProperSemaphor(DriverOrders order) const
{ // checks if the signal fits the mode of driving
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
	return false; // true for a stop, there is no point in scanning further then
}

bool TSpeedPos::Set(basic_event *sourceEvent, double dist, double length, DriverOrders order, bool const Standing)
{ // remembers an event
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
    vPos = sourceEvent->input_location(); // the location of the event or of the memory cell (project it onto the track?)
    // ignore events located behind the consist, but with exception of stop points which may be needed to update freshly received timetable
    if( dist + length < 0
     && sourceEvent->input_command() != TCommandType::cm_PassengerStopPoint ) {
        return false;
    }
    flags |= enabled;
    CommandCheck(); // check the type of the command in the event and set the speed
	// depending on the mode check if there is a semaphore or a shunting signal here
	// if it shows stop, return true as the end of the search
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
    return false; // true for a stop, there is no point in scanning further then
};

void TSpeedPos::Set(TTrack *track, double dist, SpeedPointFlags flag)
{ // remembers a change of speed on a track
    fDist = dist; // distance to the start of the track
    trTrack = track;
    curveLimit = -1.0;
    if (trTrack)
    {
        crossRoute = 0;
        flags = flag | (trTrack->eType == tt_Normal ? SpeedPointFlag::track : SpeedPointFlag::track | SpeedPointFlag::switchTrack ); // remember the direction along with the type
        if (flags & SpeedPointFlag::switchTrack && trTrack->GetSwitchState() & 1)
			flags |= SpeedPointFlag::switchState;
		fVelNext = trTrack->VelocityGet();
        if (trTrack->iDamageFlag & 128)
            fVelNext = 0.0; // a damaged track means a stop too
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
