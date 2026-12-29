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

// the doors, the stops and the departure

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
#include "input/keyboardinput.h"
#include <algorithm>
#include <format>
#include <ranges>
#include "vehicle/ai/internal.h"


namespace {

// closes the doors the passengers operate by hand, in the vehicles from the given one to the end of the consist
void
closeManualDoors( TDynamicObject const *front ) {
    const auto *vehicle = front; // vehicle at the head of the consist
    while( vehicle != nullptr ) {
        // close the doors of the vehicles - a permission flag would be better
        if( auto const ismanualdoor {
            vehicle->physics->Doors.auto_velocity == -1.f
         && ( vehicle->physics->Doors.close_control == control_t::passenger
           || vehicle->physics->Doors.close_control == control_t::mixed ) }; true == ismanualdoor
         && ( vehicle->LoadExchangeTime() == 0.f
           || vehicle->physics->Vel > EU07_AI_MOVEMENT ) ) {
            vehicle->physics->OperateDoors( VehicleSide::right, false, range_t::local );
            vehicle->physics->OperateDoors( VehicleSide::left, false, range_t::local );
        }
        vehicle = vehicle->Next(); // vehicle coupled behind (looking from the head)
    }
}

} // namespace

// the doors opened on the given sides
void TController::openDoors( int const side ) {
    using driver_hint::doorrightopen;
    using driver_hint::doorleftopen;
    using driver_hint::doorrightpermiton;
    using driver_hint::doorleftpermiton;
    using driver_hint::doorstepon;
    using driver_hint::doorstepoff;

    auto const leftside = pVehicle->DirectionGet() > 0 ? 1 : 2;
    auto const rightside = 3 - leftside;
    // doorsteps as the timetable asks, before the doors open (eu07/maszyna#95)
    if( auto const doorstep { timetable::doorstep( m_stopflags ) };
        doorstep.has_value() && occupied->Doors.step_enabled != *doorstep ) {
        cue_action( *doorstep ? doorstepon : doorstepoff );
    }
    // grant door control permission if it's not automatic
    // TBD: stricter requirements?
    if( true == pVehicle->physics->Doors.permit_needed ) {
        if( side & rightside ) {
            cue_action( doorrightpermiton );
        }
        if( side & leftside ) {
            cue_action( doorleftpermiton );
        }
    }
    // consist-wide remote signals to open doors doors
    // NOTE: mixed controls are left up to passengers to open doors by themselves, unless the timetable has
    // the driver open all the doors
    if( true == timetable::opens_doors( *pVehicle->physics, m_stopflags ) ) {
        if( side & rightside ) {
            cue_action( doorrightopen );
        }
        if( side & leftside ) {
            cue_action( doorleftopen );
        }
    }
}

// the doors closed, after the departure signal where the vehicle has one
void TController::closeDoors() {
    // if the doors are already closed and locked then there's nothing to do
    if( false == doors_permit_active()
     && false == doors_open() ) {
        drivingFlags.doorOpened = false;
        drivingFlags.departureWarned = false;
        return;
    }

    if (occupied->Doors.has_warning && !drivingFlags.departureWarned)
    {
        if (!occupied->DepartureSignal())
        {
            // Not warned yet, not warning yet - start the warning signal.
            cue_action( driver_hint::departuresignalon ); // turn on the buzzer
            fActionTime = Random( -0.8, -0.3 ); // 0.3-0.8 second buzzer
            return;
        }
        // Not warned yet, warning now - stop the warning signal and mark it as done.
        cue_action( driver_hint::departuresignaloff );
        fActionTime = Random( -0.2, 0.0 ); // Wait just a bit more before departing
        drivingFlags.departureWarned = true;
        return;
    }

    if( true == doors_open() && (pVehicle->physics->Doors.close_control == control_t::conductor || pVehicle->physics->Doors.close_control == control_t::driver ||
                                 pVehicle->physics->Doors.close_control == control_t::mixed) ) {
        // consist-wide remote signals to close doors
        cue_action(driver_hint::doorrightclose);
        cue_action(driver_hint::doorleftclose);
    }
    if( true == doors_permit_active() ) {
        cue_action( driver_hint::doorrightpermitoff );
        cue_action( driver_hint::doorleftpermitoff );
    }
    // if applicable close manually-operated doors in vehicles which may ignore remote signals
    closeManualDoors( pVehicles[ VehicleEnd::front ] );
    fActionTime = Random(-3.5, -1.0); // 1.0-3.5 sec wait
    drivingFlags.doorOpened = false; // they have been closed - don't do it again
    drivingFlags.departureWarned = false;
}

// opens or closes the doors of the consist or (AI only) of the EMU
void TController::Doors( bool const Open, int const Side ) {
    // opening
    if( true == Open ) {
        openDoors( Side );
    }
    // closing
    else {
        closeDoors();
    }
}

// returns true if any vehicle in the consist has open doors
bool
TController::doors_open() const {

    return IsAnyDoorOpen[VehicleSide::right] || IsAnyDoorOpen[VehicleSide::left];
}

bool
TController::doors_permit_active() const {

    return IsAnyDoorPermitActive[VehicleSide::right] || IsAnyDoorPermitActive[VehicleSide::left];
}

void
TController::announce( announcement_t const Announcement ) {

    m_lastannouncement = Announcement;

    if( IsCargoTrain ) {
        // cargo trains aren't likely to have announcement systems, so we can skip the procedure altogether
        return;
    }

    auto *vehicle { pVehicles[ VehicleEnd::front ] };
    while( vehicle ) {
        vehicle->announce( Announcement );
        vehicle = vehicle->Next();
    }
}

void
TController::control_doors() {

    if( false == doors_open() ) { return; }
    // if it is moving
    // don't close the doors because of vibrations, as low speeds are accepted for a stop at W4
    if( occupied->Vel > EU07_AI_MOVEMENT ) {
        Doors( false );
        return;
    }
    // HACK: crude way to deal with automatic door opening on W4 preventing further ride
    // for human-controlled vehicles with no door control and dynamic brake auto-activating with door open
    // TODO: check if this situation still happens and the hack is still needed
    if( false == aiControlled && (mvControlling->EngineType == TEngineType::DieselEngine ? mvControlling->RList[mvControlling->MainCtrlPos()].Mn > 0 : mvControlling->MainCtrlPowerPos() > 0) ) {
        // for diesel engines react when engine is put past idle revolutions
        // for others straightforward master controller check
		Doors(false);
		return;
	}
}

void
TController::check_departure() {
    using enum DriverOrder;

    if(false == OrderCurrentGet().HasAny( shunt | looseShunt | obeyTrain | bank | connect ) ) { return; }
    // may depart by itself only in one of the driving modes
    // automatic start after a wait or from an automatic block signal
    if( VelSignal == 0.0
     && WaitingTime > 0.0
     && occupied->RunningTrack.Velmax != 0.0 ) {
        // if it stands, the waiting time is over and the track has a speed other than zero
        if( OrderCurrentGet() & (shunt | looseShunt | obeyTrain | bank)
         && drivingFlags.stopHere ) {
            // may not start without a clear signal
            WaitingTime = -WaitingExpireTime;
        }
        else if( occupied->CategoryFlag & 1 ) { // if it is a train
            PrepareDirection(); // will change the set direction
            SetVelocity( 20, 20 ); // it has waited long enough, let it go at 20km/h
            WaitingTime = 0.0;
            fWarningDuration = 1.5; // and blow the horn a little
        }
        // a car has to stand until it gets a permission, unless a collision holds it
        else if( eStopReason == TStopReason::stopBlock
              && Obstacle.distance > fDriverDist ) {
            PrepareDirection(); // will change the set direction
            SetVelocity( -1, -1 ); // it has waited long enough, let it go
            WaitingTime = 0.0;
        }
    }
    else if( VelSignal == 0.0 && VelNext > 0.0 && occupied->Vel < 1.0 && (false == iCoupler.Empty() || ( false == drivingFlags.stopHere )) ) {
		// something is wrong here, as without this condition it started in the shunting mode !!!!
		SetVelocity(VelNext, VelNext, TStopReason::stopSem); // passing of an automatic block signal
	}
}

// verify progress of load exchange
void
TController::check_load_exchange() {

    ExchangeTime = 0.f;
    DoesAnyDoorNeedOpening = false;

    if( fStopTime > 0 ) { return; }

    // waiting time before going on (e.g. at a passenger stop)
    auto const *vehicle { pVehicles[ VehicleEnd::front ] };
    while( vehicle != nullptr ) {
        auto const vehicleexchangetime { vehicle->LoadExchangeTime() };
        DoesAnyDoorNeedOpening |= vehicleexchangetime > 0 && vehicle->LoadExchangeSpeed() == 0;
        ExchangeTime = std::max( ExchangeTime, vehicleexchangetime );
        vehicle = vehicle->Next();
    }

    if( pVehicle->DirectionGet() != m_lastexchangedirection ) {
        // generally means the ai driver moved to the opposite end of the consist
        // TODO: investigate whether user playing with the reverser can mess this up
        auto const left { m_lastexchangedirection > 0 ? 1 : 2 };
        auto const right { 3 - left };
        m_lastexchangeplatforms =
            ( ( m_lastexchangeplatforms & left )  != 0 ? right : 0 )
            + ( ( m_lastexchangeplatforms & right ) != 0 ? left : 0 );
        m_lastexchangedirection = pVehicle->DirectionGet();
    }
    if( false == TrainParams.IsMaintenance()
     && ( false == drivingFlags.doorOpened
       || true == DoesAnyDoorNeedOpening ) ) {
        drivingFlags.doorOpened = true; // don't do it again
        remove_hint( driver_hint::doorleftopen );
        remove_hint( driver_hint::doorrightopen );
        Doors( true, m_lastexchangeplatforms );
    }
}

void
TController::GuardOpenDoor() {
	if (drivingFlags.guardOpenDoor) {
		auto *vehicle{ pVehicles[VehicleEnd::front] };
		while (vehicle != nullptr && vehicle->physics->Doors.range == 0) {
			vehicle = vehicle->Next();
		}
		if (vehicle != nullptr && vehicle->physics->Doors.range > 0) {
			auto const leftside = vehicle->DirectionGet() > 0 ? 1 : 2;
			auto const rightside = 3 - leftside;
			if (m_lastexchangeplatforms & leftside) {
				vehicle->physics->OperateDoors(VehicleSide::left, true, range_t::local);
			}
			if (m_lastexchangeplatforms & rightside) {
				vehicle->physics->OperateDoors(VehicleSide::right, true, range_t::local);
			}
		}
		else {
			drivingFlags.guardOpenDoor = false;
		}
	}
}
