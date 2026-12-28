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

// what the driver sees and keeps an eye on: the consist, the braking distance, the pantographs, the lights, the horns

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
#include <format>
#include <ranges>
#include "vehicle/ai/internal.h"

double const deltalog = 0.05; // przyrost czasu

void
TController::update_timers( double dt ) {
    using enum DriverOrder;

    ElapsedTime += dt;
    WaitingTime += dt;
    fBrakeTime -= dt; // wpisana wartość jest zmniejszana do 0, gdy ujemna należy zmienić nastawę hamulca
    fBrakeHeldTime += dt;
    if( occupied->brakes.HandlePositionSmooth() != occupied->brakes.driverValve->GetPos( bh_FS ) ) {
        // brake charging timeout starts after charging ends
        BrakeChargingCooldown += dt;
    }
    fStopTime += dt; // zliczanie czasu postoju, nie ruszy dopóki ujemne
    fActionTime += dt; // czas używany przy regulacji prędkości i zamykaniu drzwi
    LastReactionTime += dt;
    if( occupied->Vel < 0.05
     && OrderCurrentGet().HasAny(shunt | looseShunt | obeyTrain | bank) ) {
        IdleTime += dt;
    }
    else {
        IdleTime = 0.0;
    }
    fWarningDuration -= dt; // horn activation while the value is positive
}

void
TController::update_logs( double const dt ) {
    // log vehicle data
    if( false == writes_physicslog() ) {
        // not counted while it isn't logged (the driver of a road vehicle, or no logs on): were the logs turned on,
        // it would write a line every 0.05 s from then on, not one each update to make up for the time before
        LastUpdatedTime = 0.0;
        return;
    }
    LastUpdatedTime += dt;
    if( LastUpdatedTime > deltalog ) {
        // zapis do pliku DAT
        if( false == PhysicsLogBegun ) {
            begin_physicslog();
        }
        PhysicsLog();
        LastUpdatedTime -= deltalog;
    }
}

void
TController::control_wheelslip() {
    using driver_hint::sandingon;
    using driver_hint::sandingoff;
    using driver_hint::tractiveforcedecrease;
    using driver_hint::brakingforcedecrease;
    using driver_hint::antislip;
    // a start that has slipped once keeps the sand on until the train is under way. with the sand off as soon as the
    // wheels grip again, the next notch slips again, and a heavy train on poor rails slips, grips and snatches over
    // and over, and may never get going (#187). a vehicle without sand starts as before
    if( auto const velocity { std::abs( occupied->Vel ) }; mvControlling->SlippingWheels()
     && velocity < EU07_AI_SANDEDSTARTVELOCITY
     && false == mvControlling->IsMainCtrlNoPowerPos()
     && mvControlling->Sand > 0.0 ) {
        sandedStart.active = true;
    }
    else if( velocity >= EU07_AI_SANDEDSTARTVELOCITY
          || ( velocity < EU07_AI_NOMOVEMENT && VelDesired == 0.0 ) ) {
        sandedStart.active = false;
    }
    // wheel slip
    if( mvControlling->SlippingWheels() ) {
        cue_action( sandingon ); // piasku!
        if( false == sandedStart.active ) {
            cue_action( tractiveforcedecrease );
            cue_action( antislip );
        }
        else if( ElapsedTime - sandedStart.decreaseTime >= 1.0 ) {
            // starting, a step down at a time, and no anti-slip brake: taking the power off at once and braking the
            // locomotive brings a heavy train that has just got moving to a stand again, and the start begins anew
            cue_action( tractiveforcedecrease );
            sandedStart.decreaseTime = ElapsedTime;
        }
        cue_action( brakingforcedecrease );
        ++iDriverFailCount;
    }
    else if( ( std::fabs( mvControlling->Im ) > 0.75 * mvControlling->ImaxHi() )
          || ( sandedStart.active && false == mvControlling->IsMainCtrlNoPowerPos() ) ) {
        cue_action( sandingon ); // piaskujemy tory, coby się nie ślizgać
    }
    else {
        // deactivate sandbox if we aren't slipping
        if( mvControlling->SandDose() ) {
            cue_action( sandingoff );
        }
    }
}

// running on the rear pantograph: raises the pantograph behind, as the vehicle runs
void TController::raisePantographBehind( bool const useRegularPantographLayout ) {
    if( iDirection >= 0 && useRegularPantographLayout ) {
        // jak jedzie w kierunku sprzęgu 0
        if( pantographUnit->pantographCircuit.RearVoltage() == 0.0
            // filter out cases with single _other_ working pantograph so we don't try to raise something we can't
         && ( pantographUnit->pantographCircuit.SupplyVoltage() == 0.0
           || pantographUnit->EnginePowerSource.CollectorParameters.CollectorsNo > 1 ) ) {
            cue_action( driver_hint::rearpantographvalveon );
        }
    }
    else {
        // jak jedzie w kierunku sprzęgu 0
        if( pantographUnit->pantographCircuit.FrontVoltage() == 0.0
            // filter out cases with single _other_ working pantograph so we don't try to raise something we can't
         && ( pantographUnit->pantographCircuit.SupplyVoltage() == 0.0
           || pantographUnit->EnginePowerSource.CollectorParameters.CollectorsNo > 1 ) ) {
            cue_action( driver_hint::frontpantographvalveon );
        }
    }
}

// running on the rear pantograph: lowers the pantograph ahead once the vehicle is up to speed, if it has more than one
void TController::lowerPantographAhead( bool const useRegularPantographLayout ) {
    if( occupied->Vel > 5 && pantographUnit->EnginePowerSource.CollectorParameters.CollectorsNo > 1 ) {
        // opuszczenie przedniego po rozpędzeniu się o ile jest więcej niż jeden
        if (iDirection >= 0 && useRegularPantographLayout) // jak jedzie w kierunku sprzęgu 0
        { // poczekać na podniesienie tylnego
            if (pantographUnit->pantographCircuit.FrontVoltage() != 0.0 && pantographUnit->pantographCircuit.RearVoltage() != 0.0)
            { // czy jest napięcie zasilające na tylnym?
                cue_action(driver_hint::frontpantographvalveoff); // opuszcza od sprzęgu 0
            }
        }
        else
        { // poczekać na podniesienie przedniego
            if (pantographUnit->pantographCircuit.RearVoltage() != 0.0 && pantographUnit->pantographCircuit.FrontVoltage() != 0.0)
            { // czy jest napięcie zasilające na przednim?
                cue_action(driver_hint::rearpantographvalveoff); // opuszcza od sprzęgu 1
            }
        }
    }
}

// the pantographs of a moving vehicle which doesn't have to keep them down
void TController::controlPantographsRaised( int const shuntPantographSetup, bool const useRegularPantographLayout ) {
    if( fActionTime > 0.0 ) {
        if( shuntPantographSetup != 0 ) {
            // shunting with the pantograph setup the .fiz suggests for it
            control_pantographs_setup( shuntPantographSetup );
        }
        else if( occupied->AIHintPantstate() == 0 ) {
            // jazda na tylnym
            raisePantographBehind( useRegularPantographLayout );

            lowerPantographAhead( useRegularPantographLayout );

        }
        else {
            // use suggested pantograph setup
            if( occupied->Vel > 5 ) {
                using driver_hint::frontpantographvalveon;
                using driver_hint::frontpantographvalveoff;
                using driver_hint::rearpantographvalveon;
                using driver_hint::rearpantographvalveoff;
                auto const pantographsetup{ occupied->AIHintPantstate() };
                cue_action(
                    pantographsetup & 1 << 0 ? frontpantographvalveon : frontpantographvalveoff );
                cue_action(
                    pantographsetup & 1 << 1 ? rearpantographvalveon : rearpantographvalveoff );
            }
        }
    }
}

// the pantographs of a moving vehicle
void TController::controlPantographsMoving( int const shuntPantographSetup, bool const useRegularPantographLayout ) {
    if( runsWithoutCurrent() && false == runsOnGenset() ) {
        // jeśli jazda bezprądowa albo z opuszczonym pantografem
        cue_action( driver_hint::mastercontrollersetzerospeed );
    }

    if( runsWithPantographsDown() ) {
        // jazda z opuszczonymi pantografami
        if( pantographUnit->pantographs[ VehicleEnd::front ].is_active ) {
            cue_action( driver_hint::frontpantographvalveoff );
        }
        if( pantographUnit->pantographs[ VehicleEnd::rear ].is_active ) {
            cue_action( driver_hint::rearpantographvalveoff );
        }
    }
    else {
        // jeśli nie trzeba opuszczać pantografów
        // TODO: check if faction alone reduces frequency enough
        controlPantographsRaised( shuntPantographSetup, useRegularPantographLayout );
    }
}

// the pantographs of a vehicle standing for longer
void TController::controlPantographsIdle( bool const useRegularPantographLayout ) {
    if( !occupied->AIHintPantUpIfIdle || IdleTime <= 45.0 || std::abs(fStopTime) <= 15.0 || pantographUnit->EnginePowerSource.CollectorParameters.CollectorsNo <= 1 )
    {
        // the pantographs stay as they are
        return;
    }
    // spending a longer at a stop, raise also front pantograph
    if (iDirection >= 0 && useRegularPantographLayout)
    {
        // jak jedzie w kierunku sprzęgu 0
        if (pantographUnit->pantographCircuit.FrontVoltage() == 0.0)
        {
            cue_action(driver_hint::frontpantographvalveon, 5); // discard the hint if speed exceeds 5 km/h
        }
    }
    else
    {
        if (pantographUnit->pantographCircuit.RearVoltage() == 0.0)
        {
            cue_action(driver_hint::rearpantographvalveon, 5); // discard the hint if speed exceeds 5 km/h
        }
    }
}

void
TController::control_pantographs() {

    if( pantographUnit->EnginePowerSource.SourceType != TPowerSource::CurrentCollector ) { return; }

    if( m_gensettakeover.HasTaken() || ( m_gensettakeover.HeatingOff() && false == mvControlling->GensetSelected() ) ) {
        // looks for the wire to go back to, and to the heating
        control_genset( ai_power::stall::not_stalled );
    }
    else if( aiControlled && mvControlling->AIHintGensetTakeover() && mvControlling->GensetSelected() ) {
        // whether to start one selected by somebody else is up to PrepareEngine(), which knows how long the vehicle waits
        control_heating_on_genset();
    }
    if( aiControlled && iEngineActive && m_gensettakeover.HeatingDue() ) {
        // left off by a player who took the vehicle off the genset
        m_gensettakeover.SetHeatingDue( false );
        control_train_heating();
    }

    if( false == pantographUnit->pantographAir.config.autoValve
     && occupied->mainPipe.Pressure() > 4.3 ) {
        // gdy główna sprężarka bezpiecznie nabije ciśnienie to można przestawić kurek na zasilanie pantografów z głównej pneumatyki
        cue_action( driver_hint::pantographairsourcesetmain );
    }

    // uśrednione napięcie sieci: przy spadku poniżej wartości minimalnej opóźnić rozruch o losowy czas
    fVoltage = 0.5 * (fVoltage + traction_voltage() );
    if( fVoltage < traction_min_voltage() && fActionTime >= PrepareTime ) {
        // gdy rozłączenie WS z powodu niskiego napięcia
		// jeśli czas oczekiwania nie został ustawiony, losowy czas oczekiwania przed ponownym załączeniem jazdy
		fActionTime = -2.0 - Random(10);
	}

    if( m_gensettakeover.HasTaken() ) {
        // on the genset the pantographs are of no use, but to try the wire over a stop
        control_pantographs_on_genset();
        return;
    }

    // the pantograph setup the .fiz suggests for shunting (AI: ShuntPantstate=, eu07/maszyna#461), 0 when there's none
    // or the vehicle isn't shunting
    auto const shuntpantographsetup {
        OrderCurrentGet().HasAny( DriverOrder::shunt | DriverOrder::looseShunt ) ?
            occupied->AIHintShuntPantstate() :
            0 };

    // raise/lower pantographs as needed
    auto const useregularpantographlayout {
        pVehicle->Next(Coupling::control) == nullptr // standalone
     || is_emu() // special case
     || mvControlling->TrainType() == train_type::et41 }; // special case

    if( occupied->Vel > EU07_AI_NOMOVEMENT ) {

        controlPantographsMoving( shuntpantographsetup, useregularpantographlayout );
    }
    else if( shuntpantographsetup != 0 ) {
        // shunting with the suggested setup, also while standing, and without raising more pantographs when idling
        if( fOverhead2 <= 0.0 && iOverheadDown == 0 ) {
            control_pantographs_setup( shuntpantographsetup );
        }
    }
    else {
        controlPantographsIdle( useregularpantographlayout );
	}
}

// raises the pantographs of the suggested setup (bit 0: front, bit 1: rear) and lowers the others, these only once
// a pantograph of the setup collects the voltage, so the vehicle doesn't lose its power on the way
void
TController::control_pantographs_setup( int const Setup ) {
    using driver_hint::frontpantographvalveon;
    using driver_hint::frontpantographvalveoff;
    using driver_hint::rearpantographvalveon;
    using driver_hint::rearpantographvalveoff;

    auto const front { ( Setup & 1 << 0 ) != 0 };
    auto const rear { ( Setup & 1 << 1 ) != 0 };
    if( front ) {
        cue_action( frontpantographvalveon );
    }
    if( rear ) {
        cue_action( rearpantographvalveon );
    }
    if( auto const setuplive { ( front && pantographUnit->pantographCircuit.FrontVoltage() != 0.0 ) || ( rear && pantographUnit->pantographCircuit.RearVoltage() != 0.0 ) };
        false == setuplive ) {
        return;
    }
    if( false == front ) {
        cue_action( frontpantographvalveoff );
    }
    if( false == rear ) {
        cue_action( rearpantographvalveoff );
    }
}

void
TController::control_horns( [[maybe_unused]] double const Timedelta ) {
    // horn control
    if( fWarningDuration > 0.0 ) {
        // jeśli pozostało coś do wytrąbienia trąbienie trwa nadal
        if( occupied->WarningSignal() == 0 ) {
            cue_action( driver_hint::hornon, 1 ); // low tone horn by default
        }
    }
    else {
        if( occupied->WarningSignal() != 0 ) {
            cue_action( driver_hint::hornoff ); // a tu się kończy
        }
    }
    if( occupied->Vel > EU07_AI_MOVEMENT ) {
        // jesli jedzie, można odblokować trąbienie, bo się wtedy nie włączy
        drivingFlags.startHornDone = false; // zatrąbi dopiero jak następnym razem stanie
        drivingFlags.startHorn = true; // i trąbić przed następnym ruszeniem
    }

    if( true == drivingFlags.startHornNow
     && true == Ready
     && true == iEngineActive
     && mvControlling->MainCtrlPowerPos() > 0 ) {
        // uruchomienie trąbienia przed ruszeniem
        fWarningDuration = 0.3; // czas trąbienia
        cue_action( driver_hint::hornon, static_cast<float>( pVehicle->iHornWarning ) ); // wysokość tonu (2=wysoki)
        drivingFlags.startHornDone = true; // nie trąbić aż do ruszenia
        drivingFlags.startHornNow = false; // trąbienie zostało zorganizowane
    }
}

// the radio turned off after the radio-stop has stopped the vehicle
void TController::controlRadioStop( double const timeDelta ) {
    // basic emergency stop handling, while at it
    if( true == occupied->RadioStopFlag() // radio-stop
     && occupied->Vel < 0.01 // and actual stop
     && true == occupied->Radio() ) { // and we didn't touch the radio yet
        // turning off the radio should reset the flag, during security system check
        if( m_radiocontroltime > 5.0 ) { // arbitrary delay between stop and disabling the radio
            cue_action( driver_hint::radiooff );
        }
        else {
            m_radiocontroltime += timeDelta;
        }
    }
}

// the radio turned back on
void TController::controlRadioRestore( double const timeDelta ) {
    if( iEngineActive
     && ( false == occupied->Radio() || false == occupied->RadioFuse() )
     && false == occupied->RadioStopFlag() ) {
        // otherwise if it's safe to do so, turn the radio back on
        // arbitrary 5 sec delay before switching radio back on
        m_radiocontroltime = std::min( m_radiocontroltime, 5.0 );
        if( m_radiocontroltime < 0.0 ) {
            // hint at whichever of the two is open, the radio's switch or the cut-off in its power supply
            if( false == occupied->RadioFuse() ) {
                cue_action( driver_hint::radiofuseon );
            }
            if( false == occupied->Radio() ) {
                cue_action( driver_hint::radioon );
            }
        }
        else {
            m_radiocontroltime -= timeDelta;
        }
    }
}

void
TController::control_security_system( double const Timedelta ) {
    if( aiControlled
     && occupied->SecuritySystem.is_passive_device()
     && false == occupied->SecuritySystem.is_pressed() ) {
        // a passive vigilance device is held pressed the whole drive (AwareSystem=Passive); a person holds it himself
        occupied->SecuritySystem.acknowledge_press();
    }
    if( occupied->SecuritySystem.is_cabsignal_blinking() && occupied->SecuritySystem.has_separate_acknowledge()) {
        using driver_hint::trainbrakerelease;
        using driver_hint::directionforward;
        using driver_hint::shpsystemreset;
        // jak zadziałało SHP
        if( false == is_emu()
         && occupied->DirActive == 0 ) {
            cue_action( directionforward );
        }
        cue_action( shpsystemreset ); // to skasuj
        if( BrakeCtrlPosition == 0 // TODO: verify whether it's 0 in all vehicle types
         && AccDesired > 0.0
         && occupied->SecuritySystem.is_braking() ) {
            cue_action( trainbrakerelease );
        }
    }

    if( occupied->SecuritySystem.is_blinking() ) {
        using driver_hint::trainbrakerelease;
        using driver_hint::directionforward;
        using driver_hint::securitysystemreset;
        // jak zadziałało CA/SHP
        if( false == is_emu()
         && occupied->DirActive == 0 ) {
            cue_action( directionforward );
        }
        cue_action( securitysystemreset ); // to skasuj
        if( BrakeCtrlPosition == 0 // TODO: verify whether it's 0 in all vehicle types
         && AccDesired > 0.0
         && occupied->SecuritySystem.is_braking() ) {
            cue_action( trainbrakerelease );
        }
    }
    controlRadioStop( Timedelta );
    controlRadioRestore( Timedelta );
}

void
TController::control_handles() {

    switch( mvControlling->EngineType ) {
    case TEngineType::ElectricSeriesMotor: {
        // styczniki liniowe rozłączone    yBARC
        if( false == mvControlling->lineContactors.IsClosed()
         && false == mvControlling->DelayCtrlFlag()
         && mvControlling->MainCtrlPowerPos() > 1 ) {
            cue_action( driver_hint::mastercontrollersetzerospeed );
        }
        // if the power station is heavily burdened drop down to series mode to reduce the load
        if( auto const useseriesmodevoltage {
            std::lerp(
                mvControlling->EnginePowerSource.CollectorParameters.MinV,
                mvControlling->EnginePowerSource.CollectorParameters.MaxV,
                IsHeavyCargoTrain ? 0.35 : 0.40 ) }; fVoltage <= useseriesmodevoltage ) {
            cue_action( driver_hint::mastercontrollersetseriesmode );
        }
        // sanity check
        if( false == Ready
         && mvControlling->MainCtrlPowerPos() > 1 ) {
            cue_action( driver_hint::mastercontrollersetzerospeed );
        }
        break;
    }
    case TEngineType::DieselElectric: {
        // styczniki liniowe rozłączone    yBARC
        // over the position which closes them (the first; the X of the SM41)
        if( false == mvControlling->lineContactors.IsClosed()
         && false == mvControlling->DelayCtrlFlag()
         && mvControlling->MainCtrlPowerPos() > mvControlling->LineContactorsPosition() ) {
            cue_action( driver_hint::mastercontrollersetzerospeed );
        }
        // sanity check
        if( false == Ready
         && mvControlling->MainCtrlPowerPos() > 1 ) {
            cue_action( driver_hint::mastercontrollersetzerospeed );
        }
        break;
    }
    default: {
        break;
    } } // enginetype
}

// moves the light preset selector to the position matching the lights set directly by the AI,
// otherwise the next SetLights() call (e.g. from CheckVehicles()) reverts them to the untouched selector position
void
TController::sync_lights_selector() {
    using enum VehicleEnd;

    if( occupied->LightsPosNo <= 0 ) { return; }

    auto const *headvehicle { pVehicles[ front ] };
    if( headvehicle == nullptr ) { return; }
    // same choice of the light table as in TDynamicObject::SetLights()
    auto const lightstable { ( occupied->CabOccupied() * pVehicle->DirectionGet() >= 0 ? front : rear ) };
    // same choice of the lit vehicle end as in TDynamicObject::RaLightsSet()
    auto const headend { ( headvehicle->iDirection > 0 ? front : rear ) };
    auto const position { handover::light_selector_position(
        *occupied, NumberOf( lightstable ), headvehicle->physics->LitLights()[ headend ], headvehicle->LightList( headend ) ) };
    if( position == occupied->LightsPos() ) { return; }

    occupied->SetLightsPos(position);
    // visual feedback
    auto *train { simulation::Trains.find( pVehicle->name() ) };
    if( train != nullptr ) {
        train->ggLightsButton.PutValue( static_cast<float>( position - 1 ) );
    }
}

// re-applies the headlight dimmer state after the AI handed the vehicle over to the human driver,
// moving the dimmer out of the off position if it'd hide the head lights set by the AI
void
TController::sync_lights_dimmer() {

    if( occupied->dimPositions.empty() ) { return; }

    auto const *headvehicle { pVehicles[ VehicleEnd::front ] };
    auto const headend { ( headvehicle != nullptr && headvehicle->iDirection > 0 ? VehicleEnd::front : VehicleEnd::rear ) };
    auto const headlightson {
        headvehicle != nullptr
     && ( headvehicle->physics->LitLights()[ headend ] & ( light::headlight_left | light::headlight_right | light::headlight_upper ) ) != 0 };

    auto const position { handover::dimmer_position( *occupied, headlightson ) };
    if( position != occupied->DimmerPosition() ) {
        occupied->SetDimmerPosition(position);
        // visual feedback
        auto *train { simulation::Trains.find( pVehicle->name() ) };
        if( train != nullptr ) {
            train->ggModernLightDimSw.PutValue( static_cast<float>( position ) );
        }
    }
    if( position < 0 || position >= static_cast<int>( occupied->dimPositions.size() ) ) { return; } // SetLightDimmings() doesn't check the range
    pVehicle->SetLightDimmings();
}

// activate consist lamp codes
void
TController::control_lights() {

    if( is_train() ) {
        // jeśli jazda pociągowa
        if( true == OrderCurrentGet().HasAll(DriverOrder::obeyTrain) ) {
            using enum VehicleEnd;
            // head lights
            if( m_lighthints[ front ] == -1 ) {
                cue_action( driver_hint::headcodepc1 );
            }
            else if( m_lighthints[ front ] == ( light::redmarker_left | light::headlight_right | light::headlight_upper ) ) {
                cue_action( driver_hint::headcodepc2 );
            }
            else if( aiControlled ) {
                // custom light pattern
                pVehicles[ front ]->RaLightsSet( m_lighthints[ front ], -1 );
            }
            // tail lights
            if( m_lighthints[ rear ] == -1 ) {
                cue_action( driver_hint::headcodepc5 );
            }
            else if( aiControlled ) {
                pVehicles[ rear ]->RaLightsSet( -1, m_lighthints[ rear ] );
            }
        }
        // for shunting mode
        else if( OrderCurrentGet() & ( DriverOrder::shunt | DriverOrder::looseShunt | DriverOrder::connect ) ) {
            cue_action( driver_hint::headcodetb1 );
        }
    }
    else if( is_car() ) {
        Lights(
            light::headlight_left | light::headlight_right,
            light::redmarker_left | light::redmarker_right );
    }
}

void
TController::control_compartment_lights() {
    // compartment lights
    if( occupied->CompartmentLights.start_type != start_t::manual ) { return; }

    auto const currentlightstate { occupied->CompartmentLights.is_enabled };
    auto const lightlevel { Global.fLuminance * ConsistShade };
    auto const desiredlightstate{ (
        currentlightstate ?
            lightlevel < 0.40 : // turn off if lighting level goes above 0.4
            lightlevel < 0.35 ) }; // turn on if lighting level goes below 0.35
    if( desiredlightstate != currentlightstate ) {
        cue_action( desiredlightstate ? driver_hint::consistlightson : driver_hint::consistlightsoff );
    }
}

void
TController::UpdateCommand() {

    if( occupied->CommandIn.Command != VehicleCommand::none && false == occupied->RunInternalCommand() ) {
		// rozpoznaj komende bo lokomotywa jej nie rozpoznaje
		RecognizeCommand(); // samo czyta komendę wstawioną do pojazdu?
	}
}

void
TController::UpdateNextStop() {

    if( fLastStopExpDist > 0.0
     && occupied->DistCounter() > fLastStopExpDist ) {
        // zaktualizować wyświetlanie rozkładu
        TrainParams.StationStart = TrainParams.StationIndex;
        fLastStopExpDist = -1.0; // usunąć licznik
        if( true == m_makenextstopannouncement ) {
            announce( announcement_t::next );
            m_makenextstopannouncement = false; // keep next stop announcements suppressed until another scheduled stop
        }
    }
}

void
TController::determine_braking_distance() {
    // przybliżona droga hamowania
    // NOTE: we're ensuring some minimal braking distance to reduce ai flipping states between starting and braking
    auto const velceil { std::max( 2.0, std::ceil( occupied->Vel ) ) };
    fBrakeDist = fDriverBraking * velceil * ( 40.0 + velceil );
    if( fMass > 1000000.0 ) {
        // korekta dla ciężkich, bo przeżynają - da to coś?
        fBrakeDist *= 2.0;
    }
    if( -fAccThreshold > 0.05
     && occupied->CategoryFlag == 1 ) {
        fBrakeDist = velceil *	velceil / 25.92 / -fAccThreshold;
    }
    if( occupied->brakes.delaySetting == bdelay_G ) {
        // dla nastawienia G koniecznie należy wydłużyć drogę na czas reakcji
        fBrakeDist += 2 * velceil;
    }
    if( occupied->Vel > 15.0
     && mvControlling->EngineType == TEngineType::ElectricInductionMotor
     && is_emu() ) {
        // HACK: make the induction motor powered EMUs start braking slightly earlier
        fBrakeDist += 10.0;
    }
    // gravity is left out here; a disabled variant lengthened the distance downhill only, to stay on the safe side:
    // braking distance * (1 + gravity acceleration) when that acceleration exceeds 0.025
}

void
TController::scan_route( double const Range ) {

    TableCheck( Range );
    scanPowerlessSection();
}

bool
TController::holdsPowerOff() const {

    return Global.AIPowerlessAhead
        && pantographUnit->EnginePowerSource.SourceType == TPowerSource::CurrentCollector
        && runsWithoutCurrent()
        && false == runsOnGenset()
        && powerless_section::Before( powerless_section::Running::coasting, 0.0, occupied->Vel ) != powerless_section::Running::usual;
}

powerless_section::Running
TController::powerlessUnderTrain() const {
    // We8 and We2 hold from the head of the train on, wherever its pantographs are (Ie-1 par. 17 ust. 20). driven from a control car, the
    // head can be long past the section when the pantographs get to it
    auto passed { powerless_section::Running::usual };
    auto asked { powerless_section::Running::usual };
    for( auto const *vehicle { pVehicles[ VehicleEnd::front ] }; vehicle != nullptr; vehicle = vehicle->Next() ) {
        if( auto const *track { vehicle->RaTrackGet() }; track != nullptr ) {
            passed = std::max( passed, powerless_section::AskedBy( track->fOverhead ) );
        }
        // an engine hauled dead takes no power, and one banking the train has its own driver
        if( vehicle->iOverheadMask != 0 && vehicle->is_connected( pVehicle, Coupling::control ) ) {
            asked = passed;
        }
    }
    return asked;
}

powerless_section::Running
TController::powerlessAt( TSpeedPos const &Point ) const {

    if( false == Global.AIPowerlessAhead
     || false == Point.flags.HasAll( SpeedPointFlag::track )
     || Point.trTrack == nullptr
     || Point.fDist <= -pVehicles[ VehicleEnd::front ]->physics->Dim.L ) {
        return powerless_section::Running::usual;
    }
    return powerless_section::AskedBy( Point.trTrack->fOverhead );
}

void
TController::scanPowerlessSection() {

    powerlessAhead = powerless_section::Running::usual;
    if( false == Global.AIPowerlessAhead
     || pantographUnit->EnginePowerSource.SourceType != TPowerSource::CurrentCollector ) {
        return;
    }
    powerlessAhead = powerless_section::Before( powerlessUnderTrain(), 0.0, occupied->Vel );
    // a stretch with the pantographs down can follow one without current only, and they need more time to come down
    for( auto const &point : sSpeedTable ) {
        powerlessAhead = std::max( powerlessAhead, powerless_section::Before( powerlessAt( point ), point.fDist, occupied->Vel ) );
    }
}

void
TController::determine_proximity_ranges() {
     // ustalenie dystansów w pozostałych przypadkach
    switch (SingleOrder(OrderCurrentGet()))
    {
    case DriverOrder::connect: {
        // podłączanie do składu
        if (drivingFlags.connect) {
            // jeśli stanął już blisko, unikając zderzenia i można próbować podłączyć
            fMinProximityDist = -1.0;
            fMaxProximityDist =  0.0; //[m] dojechać maksymalnie
            fVelPlus = 1.0; // dopuszczalne przekroczenie prędkości na ograniczeniu bez hamowania
            fVelMinus = 0.5; // margines prędkości powodujący załączenie napędu
        }
        else {
            // jak daleko, to jazda jak dla Shunt na kolizję
            fMinProximityDist = 2.0;
            fMaxProximityDist = 5.0; //[m] w takim przedziale odległości powinien stanąć
            fVelPlus = 2.0; // dopuszczalne przekroczenie prędkości na ograniczeniu bez hamowania
            fVelMinus = 1.0; // margines prędkości powodujący załączenie napędu
        }
        break;
    }
    case DriverOrder::disconnect: {
        // 20.07.03 - manewrowanie wagonami
        fMinProximityDist = 1.0;
        fMaxProximityDist = 10.0; //[m]
        fVelPlus = 1.0; // dopuszczalne przekroczenie prędkości na ograniczeniu bez hamowania
        fVelMinus = 0.5; // margines prędkości powodujący załączenie napędu
        break;
    }
    case DriverOrder::shunt: {
        // na jaką odleglość i z jaką predkością ma podjechać
        // TODO: test if we can use the distances calculation of DriverOrder::obeyTrain
        fMinProximityDist = std::min( 5 + iVehicles, 25 );
        fMaxProximityDist = std::min( 10 + iVehicles, 50 );
        // HACK: modern vehicles might brake slower at low speeds, increase safety margin as crude counter
        if( mvControlling->EIMCtrlType > 0 ) {
            fMinProximityDist += 5.0;
            fMaxProximityDist += 5.0;
        }
        // take into account weather conditions
        if (Global.FrictionWeatherFactor < 1.f
         && iVehicles > 1 ) {
            fMinProximityDist += 5.0;
            fMaxProximityDist += 5.0;
        }
        fVelPlus = 2.0; // dopuszczalne przekroczenie prędkości na ograniczeniu bez hamowania
        // margines prędkości powodujący załączenie napędu
        // były problemy z jazdą np. 3km/h podczas ładowania wagonów
        fVelMinus = std::min( 0.1 * fShuntVelocity, 3.0 );
        break;
    }
    case DriverOrder::looseShunt: {
        fMinProximityDist = -1.0;
        fMaxProximityDist = 0.0; //[m] dojechać maksymalnie
        fVelPlus = 2.0; // dopuszczalne przekroczenie prędkości na ograniczeniu bez hamowania
        fVelMinus = 0.5; // margines prędkości powodujący załączenie napędu
        break;
    }
    // banking the train ends where a run as a train does; the ranges of the order before it, e.g. of coupling, let it run
    // past a signal at stop and into the vehicles ahead (eu07/maszyna#589)
    case DriverOrder::bank:
    case DriverOrder::obeyTrain: {
        // na jaka odleglosc i z jaka predkoscia ma podjechac do przeszkody
        // jeśli pociąg
        if( is_train() ) {
            auto const [ minproximity, maxproximity ] { train_proximity_margins( IsAtPassengerStop ) };
            fMinProximityDist = minproximity;
            fMaxProximityDist = maxproximity;

            if( drivingFlags.late ) {
                // jeśli spóźniony, to gna
                fVelMinus = 1.0;
                // dopuszczalne przekroczenie prędkości na ograniczeniu bez hamowania
                fVelPlus = 5.0;
            }
            else {
                // gdy nie musi się sprężać
                // margines prędkości powodujący załączenie napędu; min 1.0 żeby nie ruszał przy 0.1
                fVelMinus = std::clamp( std::round( 0.05 * VelDesired ), 1.0, 5.0 );
                // normalnie dopuszczalne przekroczenie to 5% prędkości ale nie więcej niż 5km/h
                // bottom margin raised to 2 km/h to give the AI more leeway at low speed limits
                fVelPlus = std::clamp( std::ceil( 0.05 * VelDesired ), 2.0, 5.0 );
            }
        }
        // samochod (sokista też)
        else {
            fMinProximityDist = std::max( 3.5, occupied->Vel * 0.2   );
            fMaxProximityDist = std::max( 9.5, occupied->Vel * 0.375 ); //[m]
            if( Global.FrictionWeatherFactor < 1.f ) {
                // take into account weather conditions
                fMinProximityDist += 0.75;
                fMaxProximityDist += 0.75;
            }
            // margines prędkości powodujący załączenie napędu
            fVelMinus = 2.0;
            // dopuszczalne przekroczenie prędkości na ograniczeniu bez hamowania
            fVelPlus = std::min( 10.0, occupied->Vel * 0.1 );
        }
        break;
    }
    default: {
        fMinProximityDist = 5.0;
        fMaxProximityDist = 10.0; //[m]
        fVelPlus = 2.0; // dopuszczalne przekroczenie prędkości na ograniczeniu bez hamowania
        fVelMinus = 5.0; // margines prędkości powodujący załączenie napędu
    }
    } // switch OrderList[OrderPos]
}
