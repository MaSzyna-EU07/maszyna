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

// the traction and the brakes the driver applies for the speed it aims for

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
#include "vehicle/enginelessbraking.h"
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

const double FSOverchargePipePress = 5.2;
const double FSOverchargeTime = 2.0;
const double FSOverchargeCRP = 0.05;
const double FSMaxTime = 10.0;
const double DepartBlockedFSDelay = 10.0;

void
TController::control_tractive_and_braking_force() {

#if LOGVELOCITY
    WriteLog("Dist=" + FloatToStrF(ActualProximityDist, ffFixed, 7, 1) +
                ", VelDesired=" + FloatToStrF(VelDesired, ffFixed, 7, 1) +
                ", AccDesired=" + FloatToStrF(AccDesired, ffFixed, 7, 3) +
                ", VelSignal=" + AnsiString(VelSignal) + ", VelNext=" +
                AnsiString(VelNext));
#endif

    if (iDriverFailCount > maxdriverfails) {
        Psyche = Easyman;
        if (iDriverFailCount > maxdriverfails * 2)
            SetDriverPsyche();
    }

    control_relays();
    control_motor_connectors();
    control_motor_current();
    control_overspeed_relay();

    // if the radio-stop was issued don't waste effort trying to fight it
    if( true == occupied->RadioStopFlag() // radio-stop
     && occupied->Vel > EU07_AI_NOMOVEMENT ) { // and still moving
        cue_action( driver_hint::mastercontrollersetzerospeed ); // just throttle down...
        return; // ...and don't touch any other controls
    }
    // if we're slipping leave the controls alone, there's a separate logic section trying to deal with it
    if( true == mvControlling->SlippingWheels() ) {
        return;
    }

    control_brake_pipe();
    control_tractive_force();
    control_braking_force();

#if LOGVELOCITY
    WriteLog("BrakePos=" + AnsiString(occupied->brakes.HandlePosition()) + ", MainCtrl=" +
                AnsiString(mvControlling->MainCtrlPos()));
#endif
}

// the switch of the field shunting of a diesel-electric that has one (AutoRelay=Optional with FieldShuntSwitch=Yes): off,
// the field stays full. checked while running too, since a vehicle taken over with its engine running doesn't go through
// PrepareEngine(). a diesel-electric with AutoRelay=Optional alone is left as before, shunting by hand with the switch off
void TController::control_field_shunting() {

    if( aiControlled
     && mvControlling->EngineType == TEngineType::DieselElectric
     && fieldshunting::has_switch( mvControlling->AutoRelayType(), mvControlling->FieldShuntSwitch() )
     && false == mvControlling->AutoRelayFlag() ) {
        mvControlling->AutoRelaySwitch( true );
    }
}

// ensure relays are active
void TController::control_relays() {
    using driver_hint::maincircuitgroundreset;
    using driver_hint::tractionnmotoroverloadreset;
    using driver_hint::mastercontrollersetzerospeed;

    control_field_shunting();

    if( fActionTime < 0.0 ) { return; }

    if( IsAnyMotorOverloadRelayOpen ) {
        cue_action( mastercontrollersetzerospeed );
        cue_action( tractionnmotoroverloadreset );
        ++iDriverFailCount;
    }
    if( IsAnyGroundRelayOpen ) {
        cue_action( mastercontrollersetzerospeed );
        cue_action( maincircuitgroundreset );
        ++iDriverFailCount;
    }
}

void TController::control_motor_connectors() {
    // ensure motor connectors are active
    if( (mvControlling->EngineType == TEngineType::ElectricSeriesMotor || mvControlling->EngineType == TEngineType::DieselElectric || is_emu()) && Need_TryAgain ) {
		// true, jeśli druga pozycja w elektryku nie załapała
		cue_action(driver_hint::mastercontrollersetzerospeed);
		Need_TryAgain = false;
	}
}

// a diesel-electric whose main circuit has overcurrent relays of its own: the driver watches the ammeter, and takes the
// controller a position back before the current of a group reaches the setting of its relay (ai_notching)
void TController::control_motor_current() {

    auto share { 0.0 };
    pVehicle->for_each(
        Coupling::control,
        [&share]( TDynamicObject const *Vehicle ) {
            auto const *circuit { Vehicle->physics->DieselCircuit() };
            if( circuit == nullptr ) { return; }
            if( auto const threshold { circuit->OvercurrentThreshold() }; threshold > 0.0 ) {
                share = std::max( share, std::abs( circuit->GreatestMotorCurrent() ) / threshold );
            } } );
    motorAmmeter.update( share, ElapsedTime );
    if( false == aiControlled ) { return; }
    if( motorAmmeter.advice() != ai_notching::step::down ) { return; }
    if( mvControlling->EngineType != TEngineType::DieselElectric ) { return; }
    // not below the first position: the power stays on, the current of that position is the circuit's own
    if( mvControlling->MainCtrlPowerPos() > 1 ) {
        mvControlling->DecMainCtrl( 1 );
    }
}

// what the speed leaves of the controller on a diesel-electric with an overspeed relay on its excitation
ai_notching::step TController::overspeed_relay_advice() const {

    if( mvControlling->EngineType != TEngineType::DieselElectric ) { return ai_notching::step::up; }
    return ai_notching::by_speed( mvControlling->Vel, AbsAccS, mvControlling->ExcitationGuard().config.overspeed );
}

// near the speed of that relay the driver takes the controller back a position at a time, down to 0 if it takes that
void TController::control_overspeed_relay() {

    if( false == aiControlled ) { return; }
    if( overspeed_relay_advice() != ai_notching::step::down ) { return; }
    if( mvControlling->IsMainCtrlNoPowerPos() ) { return; }
    if( ElapsedTime < overspeedStepBackTime ) {
        // the time went back, as after a snapshot is loaded
        overspeedStepBackTime = -1.0;
    }
    if( overspeedStepBackTime >= 0.0 && ElapsedTime - overspeedStepBackTime < ai_notching::overspeed_back_interval ) { return; }
    mvControlling->DecMainCtrl( 1 );
    overspeedStepBackTime = ElapsedTime;
}

void TController::control_tractive_force() {

    control_uphill_start();

    auto const velocity { DirectionalVel() };
    // jeśli przyspieszenie pojazdu jest mniejsze niż żądane oraz...
    if( AccDesired > EU07_AI_NOACCELERATION // don't add power if not asked for actual speed-up
	    && (AbsAccS < AccDesired /*- std::min( 0.05, 0.01 * iDriverFailCount )*/ || occupied->SpeedCtrlUnit.IsActive && velocity < occupied->SpeedCtrlUnit.FullPowerVelocity) &&
	    false == drivingFlags.press &&
	    // starting uphill against the releasing brake, no more power than holds the train
	    uphill_start::may_add_power( uphillStart.IsReleasing(), uphillStart.tractiveForce, uphillStart.holdingForce ) &&
	    // nor while the train brake is still being applied further to hold the train
	    false == uphillStart.toppingUp &&
	    velocity < (VelDesired == 1.0 ? // work around for trains getting stuck on tracks with speed limit = 1
	                    VelDesired :
	                    VelDesired - fVelMinus) &&
	    (ActualProximityDist > (is_car() ? fMinProximityDist : // cars are allowed to move within min proximity distance
	                                       fMaxProximityDist) // other vehicle types keep wider margin
	         || velocity + 1.0 < VelNext
	             // uphill, a train told to hold its speed on the way to a stop needs the power to do it
	             || VelNext == 0.0 && OrderCurrentGet().HasAny(DriverOrder::obeyTrain) && AccDesired >= 0.0 && fAccGravity < -0.025 && ActualProximityDist > fMinProximityDist) ) {
        // ...jeśli prędkość w kierunku czoła jest mniejsza od dozwolonej o margines...
		// within proximity margin don't exceed next scheduled speed, outside of the margin accelerate as you like
		// ...to można przyspieszyć
		increase_tractive_force();
	}
    // zmniejszanie predkosci
    // margines dla prędkości jest doliczany tylko jeśli oczekiwana prędkość jest większa od 5km/h
    if( false == drivingFlags.press ) {
		double SpeedCtrlMargin = mvControlling->SpeedCtrlUnit.IsActive && VelDesired > 5 ? 3 : 0;
        // jeśli nie dociskanie
        if( ( AccDesired <= EU07_AI_NOACCELERATION )
         || occupied->RoadSimple() ) {
            cue_action( driver_hint::mastercontrollersetzerospeed );
        }
        else if( velocity > VelDesired + SpeedCtrlMargin
              || ( fAccGravity < -0.01 ? is_too_fast_uphill() : AbsAccS > AccDesired + 10.05 )
               || IsAnyCouplerStretched ) {
                // jak za bardzo przyspiesza albo prędkość przekroczona
				// dodany wyjatek na "pelna w przod"
                cue_action( driver_hint::tractiveforcedecrease );
        }
    }

    control_handles();
    SpeedSet(); // ciągla regulacja prędkości
}

bool TController::is_too_fast_uphill() const {

    if( AccDesired < 0.0 ) { return true; }
    // holding the speed uphill on the way to a stop asks for no speeding up
    return ( VelNext == 0.0 && ActualProximityDist <= fMaxProximityDist && AbsAccS > AccDesired + 0.05 );
}

// starting uphill a driver of a heavy train keeps the train brake applied, lets the locomotive's own brake off (the
// independent brake, and its share of the train brake with the releaser), applies the power, and releases the train
// brake only once the power holds the train. releasing everything first lets the train roll back before the power is
// there, and holding the train on the locomotive brake is no way out where that brake cuts the power (asynchronous
// drives, the control pressure switch)
void TController::control_uphill_start() {

    auto const velocity { DirectionalVel() };
    if( auto const uphill {
            ( BrakeSystem == TBrakeSystem::Pneumatic )
         && is_train()
         && ( false == is_emu() ) && ( false == is_dmu() ) // a multiple unit has no locomotive to hold a train behind it
         && ( fAccGravity < EU07_AI_UPHILLGRAVITY ) };
        false == uphill ) {
        end_uphill_start();
        return;
    }
    uphillStart.tractiveForce = 0.0;
    for( auto const *vehicle { pVehicles[ VehicleEnd::front ] }; vehicle != nullptr; vehicle = vehicle->Next() ) {
        // Ft is signed in the vehicle's own frame, and turned into the direction of travel as AbsAccS is
        uphillStart.tractiveForce += std::max( 0.0, vehicle->physics->Ft() * ( vehicle->DirectionGet() == iDirection ? 1 : -1 ) * ( iDirection >= 0 ? 1 : -1 ) );
    }
    uphillStart.holdingForce = fMass * -fAccGravity;
    uphill_start::situation const now {
        .standing = std::abs( velocity ) < EU07_AI_NOMOVEMENT,
        .velocity = velocity,
        .consist_velocity = fConsistVelocity,
        .speed_up = AccDesired > EU07_AI_NOACCELERATION,
        .speed_asked = VelDesired > 0.0,
        .train_brake_applied = BrakeCtrlPosition > 0.0,
        .tractive_force = uphillStart.tractiveForce,
        .grade_force = uphillStart.holdingForce,
        .consist_released = IsConsistReleased,
        .consist_charged = IsConsistCharged };
    if( false == uphillStart.IsActive() ) {
        if( false == uphill_start::begins( now ) ) {
            return;
        }
        uphillStart.Begin( ElapsedTime );
    }
    if( false == now.speed_up ) {
        // no longer to start: the standing rules take over
        end_uphill_start();
        return;
    }
    if( uphill_start::rolls_back( now ) ) {
        // the rules for a train slipping back take over and apply the brakes
        end_uphill_start();
        return;
    }
    uphillStart.toppingUp = false;
    if( false == uphillStart.IsReleasing() ) {
        uphillStart.toppingUp = uphill_brake_top_up();
        if( uphillStart.toppingUp ) {
            return;
        }
        if( ( occupied->brakes.config.localKind != TLocalBrake::ManualBrake )
         && ( occupied->brakes.IndependentPosition() > 0.0 ) ) {
            cue_action( driver_hint::independentbrakerelease );
        }
        if( uphill_start::power_holds( now, ElapsedTime - uphillStart.startTime ) ) {
            // the power holds the train: the train brake can be released
            uphillStart.Release( ElapsedTime );
        }
        return;
    }
    // the train brake is being released with the power on. the start ends once the brakes are off: ended before,
    // the brake still on takes the power off, the train rolls back and has to be braked to a stand again
    if( uphill_start::released( now, ElapsedTime - uphillStart.releaseTime ) ) {
        end_uphill_start();
    }
}

// the locomotive brake comes off only once the brake of the rest of the train holds the train on its own: a train
// stopped on a light application stands on the locomotive brake too, and rolls back as soon as it is off. until then
// the train brake is applied further, a step at a time; true while it is
bool TController::uphill_brake_top_up() {

    auto trainbrakeforce { 0.0 };
    auto haswagons { false };
    for( auto const *vehicle { pVehicles[ VehicleEnd::front ] }; vehicle != nullptr; vehicle = vehicle->Next() ) {
        if( vehicle->physics->Power < 0.01 ) {
            trainbrakeforce += vehicle->physics->Fb();
            haswagons = true;
        }
    }
    if( false == haswagons ) {
        return false;
    }
    auto const action { uphill_start::brake_top_up(
        uphillStart.brakeTopUp, trainbrakeforce, uphillStart.holdingForce, BrakeCtrlPosition, fBrakeHeldTime,
        occupied->brakes.config.delays[ occupied->brakes.delaySetting > bdelay_G ? 1 : 3 ] ) };
    if( action == uphill_start::top_up_action::none ) {
        return false;
    }
    // the time for the power to hold the train starts once the brake does
    uphillStart.startTime = ElapsedTime;
    if( action == uphill_start::top_up_action::step ) {
        BrakeLevelAdd( BrakingLevelIncrease );
    }
    return true;
}

void TController::end_uphill_start() {

    uphillStart.End();
}

// standing, a train is prepared as a driver does it: the locomotive brake first, then the brake pipe is filled. the pipe
// filled at once releases the distributors while the auxiliary reservoirs are still empty: the train has no brake left,
// and on a gradient rolls away as it releases. where the locomotive brake alone doesn't hold the train, the train brake
// is applied lightly, so the reservoirs charge with the train held. the locomotive brake comes off only once the train
// is charged and to start (DecBrake())
void TController::secure_standing_train() {

    if( BrakeSystem != TBrakeSystem::Pneumatic ) {
        // the electro-pneumatic brake of a multiple unit is released as before: nothing there takes the locomotive
        // brake off again when the unit starts
        cue_action( driver_hint::trainbrakerelease );
        return;
    }
    // the first start of a train that hasn't run yet waits for the brakes to charge. one that has run, prepared again
    // (a change of direction, an engine started anew), has its reservoirs charged from the run and starts as before
    if( false == bHasRun ) {
        bBrakeChargeStart = true;
    }
    if( occupied->brakes.config.localKind != TLocalBrake::ManualBrake ) {
        cue_action( driver_hint::independentbrakeapply );
    }
    if( false == brake_charge::locomotive_brake_holds( locomotive_brake_force(), fMass * fAccGravity ) ) {
        // the first service position: the pipe and the reservoirs charge to a little below the working pressure, the
        // distributors keep a light application. a stronger application already there is left as it is, but not
        // the emergency one or an empty pipe's, which don't charge
        if( aiControlled
         && ( ( BrakeCtrlPosition < 1.0 ) || ( BrakeCtrlPosition > uphill_start::top_up_position ) ) ) {
            BrakeLevelSet( 1.0 );
        }
        bBrakeChargeHold = true;
        return;
    }
    bBrakeChargeHold = false;
    cue_action( driver_hint::trainbrakerelease );
}

// the brake force of the locomotive brake at full application [N]. of the occupied vehicle alone: its handle acts on
// no other, not on a second section or a locomotive in multiple control either, let alone one hauled dead
double TController::locomotive_brake_force() const {

    if( ( occupied->brakes.config.localKind == TLocalBrake::ManualBrake )
     || ( occupied->brakes.config.maxCylinderPressure[ 0 ] <= 0.0 ) ) {
        return 0.0;
    }
    return brake_charge::locomotive_brake_force(
        occupied->BrakeForceP( occupied->brakes.config.maxCylinderPressure[ 0 ], 0.0 ),
        occupied->TotalMassxg );
}

void TController::increase_tractive_force() {

    if( fActionTime < 0.0 )     { return; } // gdy jest nakaz poczekać z jazdą, to nie ruszać
    if( IsAnyCouplerStretched ) { return; } // train is already stretched past its limits, don't pull even harder

    if( occupied->brakes.spring.activate ) {
        cue_action( driver_hint::springbrakeoff );
    }
    if( VelDesired > 0.0 // to prevent door shuffle on stop
     && ( doors_open() || doors_permit_active() ) ) {
        // zamykanie drzwi - tutaj wykonuje tylko AI (zmienia fActionTime)
        Doors( false );
        // Doors() call can potentially adjust fActionTime
        if( fActionTime < 0.0 ) { return; }
    }
    if( true == occupied->DepartureSignal() ) {
        cue_action( driver_hint::departuresignaloff );
    }
    // physics.roadsimple: the light model goes by handRoadDemand(), not by the controllers. they stay at zero, so that the forces
    // taking the vehicle back start from there (control_tractive_force()), not from the position a driver adding power all the
    // time it speeds up would have left them at
    if( occupied->RoadSimple() ) { return; }

    cue_action( driver_hint::tractiveforceincrease );
}

// how far the deceleration may fall short of the demand before the brake is applied harder. approaching a lower
// speed, a pneumatic brake given a full step only once that much is missing acts too late: the demand
// creeps up meanwhile, and in a long G train the next step takes many seconds to act, so half a step is enough
double
TController::brake_increase_margin() const {

    if( ( BrakeSystem == TBrakeSystem::Pneumatic )
     && ( VelNext > 0.0 )
     && ( VelNext < DirectionalVel() ) ) {
        return 0.5 * fBrake_a1[ 0 ];
    }
    return fBrake_a1[ 0 ];
}

// a train coming to a stand with at least part of it on an up gradient: a long train brake released now cannot be
// applied again before the train stops and starts to roll back, so the train brake is not released any further, and the
// locomotive brake, which acts at once, helps to hold the train
bool
TController::uphill_stop_hold() const {

    return (
        ( BrakeSystem == TBrakeSystem::Pneumatic ) && is_train() && ( OrderCurrentGet().HasAny(DriverOrder::obeyTrain) )
     && ( VelNext == 0.0 )
     && ( ActualProximityDist <= fMaxProximityDist )
     && ( fAccGravity < EU07_AI_UPHILLGRAVITY )
     && ( std::abs( DirectionalVel() ) < 10.0 )
     // not while the train is to be driven on
     && ( AccDesired <= 0.0 ) );
}

// uphill with the train brake applied, the gradient brings a slow train to a stand sooner than the brake of the consist
// can be released: letting the train roll on (or pulling up) at this speed only releases the brake for nothing, and the
// train stands with the brake on its way off instead
bool
TController::uphill_brake_committed( double const Velocity ) const {

    return (
        ( BrakeSystem == TBrakeSystem::Pneumatic )
     && ( BrakeCtrlPosition > 0.0 )
     && ( fAccGravity < EU07_AI_UPHILLGRAVITY )
     && ( Velocity / 3.6 / -fAccGravity < vehicle_ai::brake_response_horizon( occupied, BrakeSystem, -1.0, fBrake_a0[ 0 ] ) ) );
}

bool
TController::keepsBrake() const {

    return is_train()
        && ( false == iEngineActive )
        && engineless_braking::KeepsBrake( {
            .main_reservoir = std::max( occupied->air.MainReservoirPressure(), mvControlling->air.MainReservoirPressure() ),
            .worked_by_air = occupied->brakes.config.kind != TBrakeSystem::Individual,
            .electro_pneumatic = BrakeSystem == TBrakeSystem::ElectroPneumatic,
            .slow_brake = occupied->brakes.delaySetting <= bdelay_G,
            .stop_ahead = VelNext == 0.0,
            .distance = ActualProximityDist } );
}

// the braking force of a multiple unit braking with its electro-pneumatic brake
void TController::controlBrakingForceMultipleUnit( double const velocity, double const accDesiredResultant ) {
    // właściwie, to warunek powinien być na działający EP
    // Ra: to dobrze hamuje EP w EZT
    auto const accthreshold { (
        fAccGravity < 0.025 ? // HACK: when going downhill be more responsive to desired deceleration
            fAccThreshold :
            std::max( -0.2, fAccThreshold ) ) };
    auto const AccMax{ std::min(fBrake_a0[0] + 12 * fBrake_a1[0], occupied->brakes.blending.maxDeceleration) };
    auto const accmargin = AccMax > 1.1 * AccDesired && fAccGravity < 0.025 ?
                        0.05 : 0.0;
    if( ( AccDesired < accthreshold // jeśli hamować - u góry ustawia się hamowanie na fAccThreshold
       && ( AbsAccS > accDesiredResultant + accmargin
         || BrakeCtrlPosition < 0 ) )
     || ( fAccGravity < -0.05 && velocity < -0.1 && AccDesired < 0.0 ) ) { // also brake if uphill and slipping back
        // hamować bardziej, gdy aktualne opóźnienie hamowania mniejsze niż (AccDesired)
        cue_action( driver_hint::brakingforceincrease );
    }
    else if( OrderCurrentGet() != DriverOrder::disconnect ) { // przy odłączaniu nie zwalniamy tu hamulca
        if( ( AbsAccS < accDesiredResultant - 0.05 )
         && ( false == keepsBrake() ) ) {
            // jeśli opóźnienie większe od wymaganego (z histerezą) luzowanie, gdy za dużo
            // TBD: check if the condition isn't redundant with the DecBrake() code
            if( BrakeCtrlPosition >= 0 && VelDesired > 0.0 ) {
                // sanity check to prevent unintended brake release on sharp slopes
                cue_action(driver_hint::brakingforcedecrease);
            }
        }
        else {
            cue_action( driver_hint::brakingforcelap );
        }
    }
}

// time [s] the independent brake takes to act when it is worked by time and is the one a vehicle running alone brakes with,
// otherwise 0: shunting a train with it, the vehicle has no brake to spare for a wait
double TController::independentBrakeFillTime() const {

    if( ( false == occupied->brakes.independentValve->Time )
     || ( pVehicles[ VehicleEnd::front ] != pVehicles[ VehicleEnd::rear ] )
     || ( ( BrakeSystem != TBrakeSystem::Individual ) && ( false == brakesAsLightEngine() ) ) ) {
        return 0.0;
    }
    return braking_curve::fill_time( occupied->brakes.config.maxCylinderPressure[ 0 ] );
}

// whether an independent brake worked by time, put on already, is to act before more of it is asked for: asked for more at
// every look until it did, it came on in full for a demand of 0.1 m/s2 and stopped an EP01 188 m before the signal
bool TController::waitsForIndependentBrake() const {

    auto const filltime { independentBrakeFillTime() };
    return ( filltime > 0.0 )
        && ( occupied->brakes.IndependentPosition() > 0.0 )
        && braking_curve::waits_for_fill( occupied->Vel, VelNext, ActualProximityDist, filltime );
}

// the train brake applied further, when the train falls short of the deceleration asked for
void TController::controlBrakingForceIncrease( double const accDesiredResultant, bool const slippingBackUphill ) {
    auto const filltime { independentBrakeFillTime() };
    if( (accDesiredResultant < fAccGravity - 0.1 && AbsAccS > accDesiredResultant + brake_increase_margin() // regular braking
         || slippingBackUphill) && // also brake if uphill and slipping back
        (fBrakeTime < 0.0
         // the size of the brake demand decides whether to skip the reaction time, so the brake-only part
         // (on a descent a heavy train needs its brake built up at once, the gravity does not help it slow)
         || AccDesired < fAccGravity - 0.5
         || ( BrakeCtrlPosition <= 0 && ( slippingBackUphill || false == waitsForIndependentBrake() ) )) ) {
        // u góry ustawia się hamowanie na fAccThreshold
        // jeśli upłynął czas reakcji hamulca, chyba że nagłe albo luzował
        // TODO: check whether brake delay variable still has any purpose
        cue_action(driver_hint::brakingforceincrease,
                   filltime > 0.0 ? static_cast<float>( filltime ) :
                   // Ra: ten czas należy zmniejszyć, jeśli czas dojazdu do zatrzymania jest mniejszy
                   static_cast<float>((3.0 + 0.5 * ((occupied->brakes.delaySetting > bdelay_G ? occupied->brakes.config.delays[1] : occupied->brakes.config.delays[3]) - 3.0)) * 0.5)); // Ra: tymczasowo, bo przeżyna S1
    }
    else if( ( BrakeSystem == TBrakeSystem::Pneumatic )
          && ( AccDesired < 0.0 )
          && ( BrakeCtrlPosition > 0.0 )
          && ( brakingShortfall.value > 0.02 )
          && ( brakingShortfall.growth >= 2 )
          && ( fBrakeHeldTime > vehicle_ai::brake_response_horizon( occupied, BrakeSystem, 1.0, fBrake_a0[ 0 ] ) ) ) {
        // the train has been falling further behind the demand for a while at a handle left alone for longer than
        // the brake takes to respond: a small step now, while it still is small, rather than the deep one the
        // margin above would allow only once the train is far behind
        cue_action( driver_hint::brakingforceincrease );
        brakingShortfall.growth = 0;
    }
}

// the train brake released, when the train slows down more than asked for
void TController::controlBrakingForceDecrease( double const accDesiredResultant ) {
    if( keepsBrake() ) { return; }
    if ( (accDesiredResultant < fAccGravity - 0.05
          || AccDesired >= EU07_AI_NOACCELERATION) // no braking asked for, yet the train is slowing down more than that
        && accDesiredResultant - fBrake_a1[0] * 0.51 - AbsAccS > 0.05 && OrderCurrentGet() != DriverOrder::disconnect && VelDesired > 0.0
        // a human driver standing with the train not charged yet keeps the locomotive brake on, told so by the
        // waitbrakecharge hint; the ai is held back in DecBrake()
        && ( aiControlled
          || ( false == brake_charge::release_waits(
                  IsConsistCharged,
                  occupied->Vel < EU07_AI_NOMOVEMENT,
                  occupied->brakes.HandlePositionSmooth() > occupied->brakes.driverValve->GetPos( bh_RP ) + 0.2 ) ) ) ) { // the human driver's handle
        // jak hamuje, to nie tykaj kranu za często
        // yB: luzuje hamulec dopiero przy różnicy opóźnień rzędu 0.2
        // przy odłączaniu nie zwalniamy tu hamulca
        // sanity check to prevent unintended brake release on sharp slopes
        // TODO: check whether brake delay variable still has any purpose
        cue_action(driver_hint::brakingforcedecrease,
                   static_cast<float>((occupied->brakes.delaySetting > bdelay_G ? occupied->brakes.config.delays[0] : occupied->brakes.config.delays[2]) / 3.0 * 0.5)); // Ra: tymczasowo, bo przeżyna S1
    }
}

// the locomotive brake of a train coming to a stand, or rolling back, uphill
void TController::controlUphillIndependentBrake( double const velocity ) {
    // uphill, the locomotive brake acts at once while the train brake of a long train takes many seconds to apply:
    // put it on as the train comes to a stand, and at once if the train has started to roll back
    if( ( occupied->brakes.config.localKind != TLocalBrake::ManualBrake )
     && ( occupied->brakes.IndependentPosition() < 1.0 )
     && ( ( uphill_stop_hold() && ( std::abs( velocity ) < 3.0 )
         // a train that has slowed down short of where it is to stop and is to pull up further does not get it
         && ( VelDesired <= std::abs( velocity ) + 0.5 )
         && ( ActualProximityDist - vehicle_ai::uphill_stopping_distance( std::abs( velocity ), fAccGravity ) <= stopping_margin() ) )
       || ( ( BrakeSystem == TBrakeSystem::Pneumatic ) && ( fAccGravity < EU07_AI_UPHILLGRAVITY ) && ( velocity < -0.1 ) && ( AccDesired <= 0.0 ) ) ) ) {
        cue_action( driver_hint::independentbrakeapply );
    }
}

// the braking force of the other trains
void TController::controlBrakingForceTrain( double const velocity, double const accDesiredResultant, bool const slippingBackUphill ) {
    // a stara wersja w miarę dobrze działa na składy wagonowe
    controlBrakingForceIncrease( accDesiredResultant, slippingBackUphill );
    controlBrakingForceDecrease( accDesiredResultant );
    controlUphillIndependentBrake( velocity );
    // stop-gap measure to ensure cars actually brake to stop even when above calculactions go awry
    // instead of releasing the brakes and creeping into obstacle at 1-2 km/h
    if( is_car() && VelDesired == 0.0 && velocity > VelDesired && ActualProximityDist <= fMinProximityDist && occupied->brakes.IndependentPosition() < 0.01 ) {
        cue_action(driver_hint::brakingforceincrease);
    }
}

// the brakes of a train which has stopped
void TController::releaseBrakesAfterStop() {
    // odhamowywanie składu po zatrzymaniu i zabezpieczanie lokomotywy
    if( occupied->Vel < EU07_AI_NOMOVEMENT
     && ( VelDesired == 0.0
       || AccDesired <= EU07_AI_NOACCELERATION ) ) {
        using enum DriverOrder;

        if( false == OrderCurrentGet().HasAny(disconnect | connect | changeDirection) // przy (p)odłączaniu nie zwalniamy tu hamulca
         && std::abs(fAccGravity) < 0.01 ) { // only do this on flats, on slopes keep applied the train brake
            apply_independent_brake_only();
        }
        // if told to change direction don't confuse human driver with request to leave applied brake in the cab they're about to leave
        if( OrderCurrentGet().HasAny(changeDirection) ) {
            cue_action( driver_hint::independentbrakerelease );
        }
    }
}

void TController::control_braking_force() {

    // don't touch the brakes when compressing buffers during coupling/uncoupling
    if( drivingFlags.press ) { return; }

    auto const velocity { DirectionalVel() };
    // a train slipping back uphill is braked, also when it is to go on: released now it only rolls back further.
    // its head, or the train as a whole: the locomotive may stop for a moment while the rest of the train runs into it
    auto const slippingbackuphill {
        ( fAccGravity < -0.05 )
     && ( std::min( velocity, fConsistVelocity ) < -0.1 )
     && ( false == uphillStart.IsActive() ) };

    // jeśli przyspieszamy, to nie hamujemy
    if( AccDesired > 0.0 && OrderCurrentGet() != DriverOrder::disconnect // przy odłączaniu nie zwalniamy tu hamulca
	    && false == drivingFlags.press
	    && false == slippingbackuphill
	    && false == keepsBrake() ) {
		cue_action(driver_hint::brakingforcesetzero);
	}

    // AbsAccS is the resultant acceleration, gravity included, so it is compared with the
    // resultant the AI asks for, not with the brake-only demand AccDesired holds on a descent
    auto const accdesiredresultant { AccDesired + fAccDesiredGravity };

    // every few seconds, note how far the train falls short of the demand and whether that is getting worse: a brake
    // still filling, or blocks gripping harder as the train slows down, make up a shortfall on their own, but a
    // shortfall that keeps growing at a constant handle means the train is falling further behind its braking curve
    if( ElapsedTime - brakingShortfall.time >= 3.0 ) {
        auto const shortfall { AbsAccS - accdesiredresultant };
        brakingShortfall.growth = (
            ( ( AccDesired < 0.0 ) && ( shortfall > brakingShortfall.value + 0.005 ) ) ?
                brakingShortfall.growth + 1 :
                0 );
        brakingShortfall.value = shortfall;
        brakingShortfall.time = ElapsedTime;
    }

    if( is_emu() && !ForcePNBrake ) {
        controlBrakingForceMultipleUnit( velocity, accdesiredresultant );
    } // type & dt_ezt
    else {
        controlBrakingForceTrain( velocity, accdesiredresultant, slippingbackuphill );
    }

    releaseBrakesAfterStop();
}

// what the train brake needs before it can brake: the handle out of the neutral position, the releaser let go and the high
// pressure filling of the pipe ended. none of it needs the engine
void TController::control_brake_pipe() {

    // ensure train brake isn't locked
    if( BrakeCtrlPosition == gbh_NP ) {
        cue_action( driver_hint::trainbrakerelease );
    }
    control_releaser();
    control_main_pipe();
}

void TController::apply_independent_brake_only() {

    if( occupied->brakes.config.localKind != TLocalBrake::ManualBrake ) {
        if( false == occupied->ShuntMode // no need for independent brake if autobrake is active
         && is_equal(occupied->brakes.HandlePositionSmooth(), occupied->brakes.driverValve->GetPos(bh_RP), 0.2) ) {
            cue_action( driver_hint::independentbrakeapply );
        }
        else {
            cue_action( driver_hint::trainbrakerelease );
        }
    }
}

void TController::control_releaser() {
    // HACK: don't immediately touch releaser in inert vehicle, in case the simulation is about to replace us with human driver
    if( occupied->Vel < 1.0 && fActionTime < 0.0 ) { return; }
    // TODO: combine all releaser handling in single decision tree instead of having bits all over the place
    // TODO: replace handle and system conditions with flag indicating releaser presence
    if( BrakeSystem != TBrakeSystem::Pneumatic ) { return; }

    if( auto const hasreleaser {
        false == (is_dmu() || is_emu()) // TODO: a more refined test than rejecting these types wholesale
     && ( occupied->brakes.config.driverValveType == TBrakeHandle::FV4a
       || occupied->brakes.config.driverValveType == TBrakeHandle::MHZ_6P
       || occupied->brakes.config.driverValveType == TBrakeHandle::MHZ_K5P
       || occupied->brakes.config.driverValveType == TBrakeHandle::MHZ_K8P
       || occupied->brakes.config.driverValveType == TBrakeHandle::M394 ) }; false == hasreleaser ) { return; }

    brake_releaser::conditions state;
    state.acceleration_desired = AccDesired;
    state.pipe_pressure = occupied->brakePipe.Pressure();
    state.cylinder_pressure = occupied->brakes.cylinderPressure;
    state.control_pressure = occupied->brakes.distributor->GetCRP();
    state.velocity = occupied->Vel;
    state.uphill_start = uphillStart.IsActive();
    state.pressing = drivingFlags.press;
    // stage 3 of uncoupling (UpdateDisconnect), from the direction change until the coupler lets go
    state.compressing_buffers =
        state.pressing && OrderCurrentGet().HasAny(DriverOrder::disconnect) && iVehicleCount >= 0 && iDirection == iDirectionOrder;
    // a train prepared standing charges its brakes before its first start. a pipe left below the lock of the driver's
    // brake valve (a train placed cold, as after an emergency application) is unlocked as the train stands, not only
    // once it is to go: else it charges only after the order to go, and starts on what the reservoirs got by then.
    // a handle which has to be moved to unlock is left where it holds the train with the train brake
    state.charging_standing =
        bBrakeChargeStart
     && ( occupied->Vel < EU07_AI_NOMOVEMENT )
     && ( ( occupied->brakes.pipeLock.unlockHandlePosition == -3 ) || ( BrakeCtrlPosition <= 0.0 ) );
    // determine_consist_state() releases such a vehicle too, but the releaser of this one is worked here, and let go below
    // before the brake has seen it
    state.overcharged_electrodynamic =
        aiControlled
     && ( BrakeCtrlPosition == gbh_RP )
     && ( false == TestFlag( occupied->brakes.distributor->GetBrakeStatus(), b_dmg ) )
     && brake_releaser::holds_overcharged_electrodynamic( {
            .electrodynamic_pressure = occupied->brakes.distributor->GetEDBCP(),
            .pipe_pressure = occupied->brakePipe.Pressure(),
            .valve_pressure = occupied->brakes.driverValve->GetRP(),
            .control_pressure = occupied->brakes.distributor->GetCRP(),
            .electrodynamic_brake = occupied->brakes.electrodynamic.on } );
    auto const wanted { brake_releaser::decide( state ) };
    // the locomotive brake kept with the brake of the train
    auto const actuate {
        wanted.actuate
     && ( false == keepsBrake() ) };
    auto isbrakehandleinrightposition { true };

    // some vehicles require brake handle to be moved to specific position to fill up the brake pipe
    if( wanted.fill_pipe
     && occupied->brakes.pipeLock.unlockHandlePosition != -3 ) {
        cue_action( driver_hint::trainbrakesetpipeunlock );
        isbrakehandleinrightposition = ( BrakeCtrlPosition == occupied->brakes.pipeLock.unlockHandlePosition );
    }

    if( actuate ) {
        // some vehicles may require master controller in neutral position
        cue_action( driver_hint::mastercontrollersetzerospeed );
        if( false == occupied->brakes.distributor->Releaser()
         && isbrakehandleinrightposition ) {
            cue_action( driver_hint::releaseron );
        }
    }
    else {
        if( true == occupied->brakes.distributor->Releaser() ) {
            cue_action( driver_hint::releaseroff );
        }
    }
}

void TController::control_main_pipe() {

    // unlocking main pipe
	if( ( AccDesired > -0.03
       // standing to charge before the first start, as in control_releaser()
       || ( bBrakeChargeStart && ( occupied->Vel < EU07_AI_NOMOVEMENT ) ) )
     && true == occupied->brakes.pipeLock.locked ) {
		UniversalBrakeButtons |= TUniversalBrake::ub_UnlockPipe;
	}
	else if (false == occupied->brakes.pipeLock.locked ) {
		UniversalBrakeButtons &= ~TUniversalBrake::ub_UnlockPipe;
	}

    // napełnianie uderzeniowe
    if( BrakeSystem != TBrakeSystem::Pneumatic ) { return; }

    if( occupied->brakes.config.driverValveType == TBrakeHandle::FV4a
     || occupied->brakes.config.driverValveType == TBrakeHandle::MHZ_6P
     || occupied->brakes.config.driverValveType == TBrakeHandle::MHZ_K5P
     || occupied->brakes.config.driverValveType == TBrakeHandle::MHZ_K8P
     || occupied->brakes.config.driverValveType == TBrakeHandle::M394 ) {

        if( auto const departblocked { is_departure_blocked( DepartBlockedFSDelay ) }; (drivingFlags.oerlikons || true == IsCargoTrain || departblocked) && BrakeCtrlPosition == gbh_RP && AbsAccS < 0.03 && AccDesired > -0.03 && VelDesired - occupied->Vel > 2.0 && fReady > 0.35 &&
		    ( occupied->brakes.equivalentPipePressure < 4.5 || departblocked ) // don't charge with a risk of overcharging the main pipe
		    && occupied->air.MainReservoirPressure() >= 7.5 // don't charge without sufficient pressure in the tank
		    && iEngineActive // nor with no compressor to give the air back
		    && BrakeChargingCooldown >= 0.0 // don't charge while cooldown is active
		    && (ActualProximityDist > 100.0 // don't charge if we're about to be braking soon
		        || min_speed(occupied->Vel, VelNext) >= occupied->Vel) ) {

			BrakeLevelSet(gbh_FS);
			// don't charge the brakes too often, or we risk overcharging
			BrakeChargingCooldown = -1 * std::clamp(iVehicles * 3, 30, 90);
		}

        update_brake_charging();

        // a train on the move keeps its brake with the tank low, too: let off here each time, it never got past the first step
        if( ( ( occupied->air.MainReservoirPressure() < 5.0
             && ( BrakeCtrlPosition < gbh_RP || occupied->Vel < EU07_AI_NOMOVEMENT ) )
           || ( BrakeCtrlPosition < gbh_RP
             && ( occupied->brakes.equivalentPipePressure > (fReady < 0.25 ? 5.1 : 5.2) || is_brake_charging_done() )
             && ( false == holds_handle_unlocking_pipe() ) ) )
         // the light application a charging train stands on stays, as in DecBrake()
         && ( false == brake_charge::holds_application(
                bBrakeChargeHold, IsConsistCharged, occupied->Vel < EU07_AI_NOMOVEMENT, BrakeCtrlPosition ) ) ) {
            cue_action( driver_hint::trainbrakerelease );
        }
    }
}

void TController::update_brake_charging() {

    if( std::abs( BrakeCtrlPosition - gbh_FS ) >= 0.5 ) {
        BrakeChargingStart = -1.0;
        BrakeChargingPipeOverchargeStart.clear();
        return;
    }
    if( BrakeChargingStart < 0.0 ) {
        BrakeChargingStart = ElapsedTime;
    }
    for( auto const *vehicle { pVehicles[ VehicleEnd::front ] }; vehicle != nullptr; vehicle = vehicle->Next() ) {
        auto const isovercharged {
            vehicle->physics != occupied
         && vehicle->physics->brakePipe.Pressure() > FSOverchargePipePress };
        if( isovercharged ) {
            BrakeChargingPipeOverchargeStart.try_emplace( vehicle, ElapsedTime );
        }
        else {
            BrakeChargingPipeOverchargeStart.erase( vehicle );
        }
    }
}

bool TController::is_departure_blocked( double const Delay ) const {

    return DepartBlockedStart >= 0.0
        && ElapsedTime - DepartBlockedStart > Delay;
}

double TController::consist_max_crp() const {

    auto result { 0.0 };
    for( auto const *vehicle { pVehicles[ VehicleEnd::front ] }; vehicle != nullptr; vehicle = vehicle->Next() ) {
        result = std::max( result, vehicle->physics->brakes.distributor->GetCRP() );
    }
    return result;
}

bool TController::holds_handle_unlocking_pipe() const {

    auto const hasbutton { std::ranges::any_of(
        occupied->brakes.config.universalButtonActions,
        []( int const Actions ) { return ( Actions & TUniversalBrake::ub_UnlockPipe ) != 0; } ) };
    return brake_charge::holds_unlocking(
        occupied->brakes.pipeLock.locked, hasbutton, BrakeCtrlPosition, occupied->brakes.pipeLock.unlockHandlePosition, gbh_RP );
}

bool TController::is_brake_charging_done() const {

    if( BrakeChargingStart < 0.0 ) {
        return false;
    }
    return ElapsedTime - BrakeChargingStart > FSMaxTime
        || consist_max_crp() > occupied->brakes.config.pipeHighPressure + FSOverchargeCRP
        || std::ranges::any_of(
            BrakeChargingPipeOverchargeStart,
            [this]( auto const &Vehicle ) { return ElapsedTime - Vehicle.second > FSOverchargeTime; } );
}

// physics.roadsimple: what the driver of a road vehicle asks for, handed to the vehicle (physics::Vehicle::SetRoadDemand()), which
// goes by it in each step of the physics till the next decision when the light model of physics/roadmotion.h takes it. it gives
// power as increase_tractive_force() would, asked to speed up, once the doors are closed and the warning and the wait after it are
// over (road_motion::GivesPower()); and it may speed up to the speed it may go at, within the least distance of a stop to the
// speed there at the most
void TController::handRoadDemand() {

    if( false == is_car() ) { return; }
    road_motion::Demand demand;
    auto const acceleration { DesiredAcceleration() };
    auto const withinstop { ActualProximityDist <= fMinProximityDist };
    auto allowed { std::max( VelDesired, 0.0 ) };
    if( withinstop ) {
        allowed = std::min( allowed, std::max( VelNext, 0.0 ) );
    }
    demand.speed = allowed / 3.6;
    demand.acceleration = acceleration;
    road_motion::Driver driver;
    driver.engine = iEngineActive;
    driver.asks = ( acceleration > EU07_AI_NOACCELERATION );
    driver.pressing = drivingFlags.press;
    driver.waiting = ( fActionTime < 0.0 );
    driver.doors = ( doors_open() || doors_permit_active() );
    demand.power = road_motion::GivesPower( driver );
    occupied->SetRoadDemand( demand, iDirection );
    roadDemandHanded = roadDemandHanded || iEngineActive;
}
