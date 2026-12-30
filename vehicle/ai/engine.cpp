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

// preparing the vehicle and shutting it down: the engine, the heating, the direction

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
#include "vehicle/multipletraction.h"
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


// closes the line breaker, or starts the engine, the relays reset first
void TController::close_line_breaker()
{
    using enum driver_hint;
    cue_action( mastercontrollersetzerospeed );
    // consist-wide ground relay reset
    cue_action( maincircuitgroundreset );
    cue_action( tractionnmotoroverloadreset );
    if( occupied->EngineType == TEngineType::DieselEngine ) {
        // specjalnie dla SN61 żeby nie zgasł
        cue_action( mastercontrollersetidle );
    }
    cue_action( linebreakerclose );
}

// the oil, the heating and the fuel of a diesel engine, before it is started
void TController::prepare_diesel_engine()
{
    using enum driver_hint;
    cue_action( oilpumpon );
    PrepareHeating();
    if( true == IsHeatingTemperatureOK ) {
        cue_action( fuelpumpon );
    }
    else {
        cue_action( waittemperaturetoolow );
    }
}

// the small compressor fills the air of the pantographs
void TController::pump_pantograph_air()
{
    using enum driver_hint;
    // załączenie małej sprężarki
    if( false == pantographUnit->pantographAir.config.autoValve ) {
        // odłączenie zbiornika głównego, bo z nim nie da rady napompować
        cue_action( pantographairsourcesetauxiliary );
    }
    cue_action( pantographcompressoron ); // załączenie sprężarki pantografów
    if( pantographUnit->pantographAir.IsCompressorRunning() ) {
        cue_action( waitpantographpressuretoolow );
    }
}

// the air the pantographs need to rise, Pantographpressure, and their valves
void TController::prepare_pantographs( double const Pantographpressure )
{
    using enum driver_hint;
    // if our pantograph unit isn't a pantograph-devoid fallback
    if( pantographUnit->pantographAir.Pressure() < Pantographpressure ) {
        pump_pantograph_air();
    }
    else {
        // jeżeli jest wystarczające ciśnienie w pantografach
        if( false == pantographUnit->pantographAir.IsConnectedToMainReservoir()
         || pantographUnit->pantographAir.Pressure() <= pantographUnit->mainPipe.Pressure() ) { // kurek przełączony albo główna już pompuje
            cue_action( pantographcompressoroff ); // sprężarkę pantografów można już wyłączyć
        }
    }
    // TODO: make pantograph setup a part of control_pantographs() and call it here instead
    if( fOverhead2 == -1.0 && iOverheadDown == 0 ) {
        cue_action( pantographsvalveon );
        cue_action( frontpantographvalveon, iDirection >= 0 ? 5 : 0 );
        cue_action( rearpantographvalveon, iDirection >= 0 ? 0 : 5 );
    }
}

// the converter overload relay went off: what the converter supplies is switched off, and the relay reset
void TController::reset_converter_overload()
{
    using enum driver_hint;
    // wywalił bezpiecznik nadmiarowy przetwornicy
    auto compressorneedsconverter { false };
    pVehicle->for_each(
        Coupling::control,
        [ &compressorneedsconverter ]( TDynamicObject const *Vehicle ) {
            auto const &compressor { Vehicle->physics->air.compressor };
            compressorneedsconverter |= compressor.IsFitted() && compressor.NeedsConverter(); } );
    if( compressorneedsconverter ) {
        cue_action( compressoroff );
    }
    cue_action( converteroff );
    cue_action( primaryconverteroverloadreset ); // reset nadmiarowego
}

// the converter and what runs once it does, with the main circuit or the engine on
void TController::prepare_devices()
{
    using enum driver_hint;
    if( IsAnyConverterPresent ) {
        cue_action( converteron );
    }
    // w EN57 sprężarka w ra jest zasilana z silnikowego
    // a consist with a converter gets it on first; with none there's nothing to wait for
    if( IsAnyCompressorPresent && ( IsAnyConverterEnabled || false == IsAnyConverterPresent ) ) {
        cue_action( compressoron );
    }
    if( mvControlling->mainPipe.Pressure() < 4.5 && mvControlling->air.config.mainReservoirVolume > 0.0 ) {
        cue_action( waitpressuretoolow );
    }
    // enable motor blowers
    if( occupied->MotorBlowers[ VehicleEnd::front ].speed != 0 ) {
        cue_action( frontmotorblowerson );
    }
    if( occupied->MotorBlowers[ VehicleEnd::rear ].speed != 0 ) {
        cue_action( rearmotorblowerson );
    }
}

// the brakes of the consist, with the main circuit or the engine on
void TController::prepare_brakes()
{
    using enum driver_hint;
    // sync virtual brake state with the 'real' one
    if( occupied->brakes.config.driverValveType != TBrakeHandle::NoHandle ) {
        std::unordered_map<int, int> const brakepositions{
            { static_cast<int>( occupied->brakes.driverValve->GetPos( bh_RP ) ), gbh_RP },
            { static_cast<int>( occupied->brakes.driverValve->GetPos( bh_NP ) ), gbh_NP },
            { static_cast<int>( occupied->brakes.driverValve->GetPos( bh_FS ) ), gbh_FS } };
        auto const lookup{ brakepositions.find( static_cast<int>( occupied->brakes.HandlePositionSmooth() ) ) };
        if( lookup != brakepositions.end() ) {
            BrakeLevelSet( lookup->second ); // GBH
        }
    }
    // set up train brake
    if( occupied->Vel < EU07_AI_NOMOVEMENT ) {
        // standing: the locomotive brake first, then the pipe is filled
        secure_standing_train();
    }
    else if( ( occupied->brakes.HandlePositionSmooth() != occupied->brakes.driverValve->GetPos( bh_RP ) )
          && ( ( false == occupied->brakes.driverValve->Time )
            || ( occupied->brakes.driverValve->GetCP() < occupied->brakes.config.pipeHighPressure - 0.05 ) ) ) {
        cue_action( trainbrakerelease );
    }
    // sync spring brake state across consist
    cue_action(
        occupied->brakes.spring.activate ?
            springbrakeon :
            springbrakeoff );
}

// the vehicle is ready to run: everything PrepareEngine() switches on is on
bool TController::is_engine_prepared() const
{
    return false == IsAnyConverterOverloadRelayOpen
        && occupied->DirActive != 0
        && false == IsAnyLineBreakerOpen
        && ( false == IsAnyConverterPresent || true == IsAnyConverterEnabled )
        && ( false == IsAnyCompressorPresent || true == IsAnyCompressorEnabled )
        && ( mvControlling->mainPipe.Pressure() > 4.5 || mvControlling->air.config.mainReservoirVolume == 0.0 );
}

// the main circuit or the engine started, and then what it supplies; with a warm enough engine and the voltage there. true: all of it is on
bool TController::start_engine()
{
    // najpierw ustalamy kierunek, jeśli nie został ustalony
    PrepareDirection();

    if( IsAnyConverterOverloadRelayOpen ) {
        reset_converter_overload();
    }
    if( IsAnyLineBreakerOpen ) {
        // activate main circuit or engine
        close_line_breaker();
    }
    else {
        // main circuit or engine is on, set up vehicle devices and controls
        if( false == IsAnyConverterOverloadRelayOpen ) {
            prepare_devices();
        }
        control_field_shunting();
        prepare_brakes();
    }
    return is_engine_prepared();
}

bool TController::PrepareEngine()
{ // odpalanie silnika
    using enum driver_hint;
    // HACK: don't immediately activate inert vehicle in case the simulation is about to replace us with human driver
    if( occupied->Vel < 1.0 && fActionTime < 0.0 ) {
        // with the engine on nobody asks again, and the AI given the controls back at a stand (TakeControl()) would be left without
        // the direction, taking its speed for zero
        if( iEngineActive && iDirection == 0 ) {
            PrepareDirection();
        }
        return false;
    }

    LastReactionTime = 0.0;
    ReactionTime = occupied->Vel < 5 ? PrepareTime : EasyReactionTime; // react faster with rolling start

    cue_action( batteryon );
	cue_action( cabactivation);
    cue_action( radiofuseon );
    cue_action( radioon );

    if( has_diesel_engine() ) {
        prepare_diesel_engine();
    }

    if( mvControlling->lineBreaker.config.pantographsRequireIt
     && IsAnyLineBreakerOpen ) {
        // the pantographs rise only through the closed line breaker, which closes without their voltage
        PrepareDirection();
        close_line_breaker();
    }

    auto const sufficientpantographpressure { (
        is_emu() ?
            2.5 : // Ra 2013-12: Niebugocław mówi, że w EZT podnoszą się przy 2.5
            3.5 )
        + 0.1 }; // leeway margin

    if( pantographUnit->EnginePowerSource.SourceType == TPowerSource::CurrentCollector
     && pantographUnit->EnginePowerSource.CollectorParameters.CollectorsNo > 0
     && false == m_gensettakeover.KeepsPantographsDown() ) {
        prepare_pantographs( sufficientpantographpressure );
    }

    // from the wire, or from the genset of a dual-mode vehicle with its traction selector there
    auto const ispoweravailable =
        mvControlling->EnginePowerSource.SourceType != TPowerSource::CurrentCollector
     || traction_voltage() > traction_min_voltage();
    // standing with the pantographs up and no voltage, nothing the driver does starts the vehicle, unless it has a genset.
    // it says so, and keeps trying: towed back under the wire, or with the power switched on, the vehicle gets prepared
    // after all
    auto const stall { power_stall( ispoweravailable, sufficientpantographpressure ) };
    report_power_stall( stall );
    control_genset( stall );

    bool isready = false;

    if( IsHeatingTemperatureOK
     && ispoweravailable ) {
        isready = start_engine();
    }

    if( true == isready ) {
        // jeśli dotychczas spał teraz nie ma powodu do stania
        eAction = TAction::actUnknown;
        if( eStopReason == TStopReason::stopSleep ) {
            eStopReason = TStopReason::stopNone;
        }
        // może skanować sygnały i reagować na komendy
        drivingFlags.active = true;
    }

    iEngineActive = isready;

    return iEngineActive;
}

// standing with the pantographs up and no voltage at them, past the end of the overhead wire or under a wire switched off
// (eu07/maszyna#421). Poweravailable is what PrepareEngine() found, Pantographpressure the air the pantographs need to rise
ai_power::stall
TController::power_stall( bool const Poweravailable, double const Pantographpressure ) const {

    ai_power::state state;
    // on a genset the AI may take, running or starting, the vehicle doesn't wait for the wire, unless an engine in multiple
    // can't do without it
    auto const isongenset { runsOnGenset() };
    auto const waitsforwire { isongenset && false == multiple_traction::runs_on_genset( *mvControlling ) };
    state.collector =
        mvControlling->EnginePowerSource.SourceType == TPowerSource::CurrentCollector
     && false == (
            isongenset
         && false == waitsforwire
         && ( mvControlling->Genset.is_active || mvControlling->Genset.is_cranking ) );
    state.power = Poweravailable && false == waitsforwire;
    state.standing = occupied->Vel < EU07_AI_NOMOVEMENT;
    if( pantographUnit->pantographAir.Pressure() >= Pantographpressure ) {
        state.pantographs_up =
            pantographUnit->pantographs[ VehicleEnd::front ].is_active
         || pantographUnit->pantographs[ VehicleEnd::rear ].is_active;
    }
    // the pantographs of the vehicle carrying them hold the wire they found above them
    if( auto const *carrier { pVehicle->FindPantographCarrier() };
        carrier != nullptr && carrier->physics == pantographUnit ) {
        auto const pantographcount { std::min<int>( carrier->iAnimType[ ANIM_PANTS ], static_cast<int>( carrier->physics->pantographs.size() ) ) };
        for( auto index { 0 }; index < pantographcount; ++index ) {
            if( true == carrier->physics->pantographs[ index ].is_active
             && carrier->pants[ index ].fParamPants->hvPowerWire != nullptr ) {
                state.wire = true;
            }
        }
    }
    return ai_power::check( state );
}

// tells of it in the log, once
void
TController::report_power_stall( ai_power::stall const Stall ) {

    // a user driving the vehicle sees the voltmeters for themselves
    if( auto const stall { m_powerstall.update( aiControlled ? Stall : ai_power::stall::waiting, ElapsedTime ) };
        stall.has_value() ) {
        ErrorLog( ai_power::message( *stall, pVehicle->asName, pVehicle->GetPosition() ), logtype::traction );
    }
}

// wyłączanie silnika (test wyłączenia, a część wykonawcza tylko jeśli steruje komputer)
bool TController::ReleaseEngine() {
    using enum driver_hint;
    // don't bother with the rest until we're standing still
    if( occupied->Vel > EU07_AI_NOMOVEMENT ) { return false; }

    LastReactionTime = 0.0;
    ReactionTime = PrepareTime;

    cue_action( releaseroff );
    // release train brake if on flats...
    if( std::abs( fAccGravity ) < 0.01 ) {
        apply_independent_brake_only();
    }
    // ... but on slopes engage train brake
    else {
        cue_action( trainbrakeapply );
    }

    cue_action( mastercontrollersetreverserunlock );
    cue_action( directionnone );
    // zamykanie drzwi
    cue_action( doorrightclose );
    cue_action( doorleftclose );
    // heating
    cue_action( consistheatingoff );
    // devices
    cue_action( compressoroff );
    cue_action( converteroff );
    // line breaker/engine
    cue_action( linebreakeropen );
    // the genset it runs on by its own choice; the selector moves once the line breaker is open
    if( aiControlled && m_gensettakeover.HasTaken() ) {
        switch_traction_source( false, "the vehicle is shut down" );
    }
    // pantographs
    cue_action( frontpantographvalveoff );
    cue_action( rearpantographvalveoff );

    if( false == mvControlling->lineBreaker.IsClosed() ) {
        // finish vehicle shutdown
        if( has_diesel_engine() ) {
            // heating/cooling subsystem
            cue_action( waterheateroff );
            // optionally turn off the water pump as well
            if( mvControlling->WaterPump.start_type != start_t::battery ) {
                cue_action( waterpumpoff );
            }
            // fuel and oil subsystems
            cue_action( fuelpumpoff );
            cue_action( oilpumpoff );
        }
        // gasimy światła
        cue_action( lightsoff );
        // activate parking brake
        // TBD: do it earlier?
        cue_action( springbrakeon );
        if( occupied->brakes.config.localKind == TLocalBrake::ManualBrake
         || occupied->brakes.config.hasHandBrake == true ) {
            cue_action( manualbrakon );
        }
        // switch off remaining power
        cue_action( radiooff );
        cue_action( batteryoff );
    }

    auto const OK {
               occupied->DirActive == 0
            && false == mvControlling->lineBreaker.IsClosed()
            && false == occupied->lowVoltage.Is24vAvailable() };

    if (OK) {
        // jeśli się zatrzymał
        iEngineActive = false;
        eStopReason = TStopReason::stopSleep; // stoimy z powodu wyłączenia
        eAction = TAction::actSleep; //śpi (wygaszony)

        OrderNext(DriverOrder::waitForOrders); //żeby nie próbował coś robić dalej
        drivingFlags.active = false; // ma nie skanować sygnałów i nie reagować na komendy
        TableClear(); // zapominamy ograniczenia
        VelSignalLast = -1.0;
    }
    return OK;
}

// configures vehicle heating given current situation; returns: true if vehicle can be operated normally, false otherwise
bool
TController::PrepareHeating() {

    switch( mvControlling->EngineType ) {

        case TEngineType::DieselElectric:
        case TEngineType::DieselEngine: {
            using enum driver_hint;

            auto const &heat { mvControlling->diesel.heat };

            // determine whether there's need to enable the water heater
            // if the heater has configured maximum temperature, it'll disable itself automatically, so we can leave it always running
            // otherwise enable the heater only to maintain minimum required temperature
            auto const lowtemperature { (
                ( heat.water.config.temp_min > 0 && heat.temperatura1 < heat.water.config.temp_min + (mvControlling->WaterHeater.is_active ? 5 : 0) )
             || ( heat.water_aux.config.temp_min > 0 && heat.temperatura2 < heat.water_aux.config.temp_min + (mvControlling->WaterHeater.is_active ? 5 : 0) )
             || ( heat.oil.config.temp_min > 0 && heat.To < heat.oil.config.temp_min + (mvControlling->WaterHeater.is_active ? 5 : 0) ) ) };
            if( auto const heateron { (
                    mvControlling->WaterHeater.config.temp_max > 0
                 || true == lowtemperature ) };
                true == heateron ) {
                // make sure the water pump is running before enabling the heater
                if( false == mvControlling->WaterPump.is_active ) {
                    cue_action( waterpumpbreakeron );
                    cue_action( waterpumpon );
                }
                if( true == mvControlling->WaterPump.is_active ) {
                    cue_action( waterheaterbreakeron );
                    cue_action( waterheateron );
                    cue_action( watercircuitslinkon );
                }
            }
            else {
                // no need to heat anything up, switch the heater off
                cue_action( watercircuitslinkoff );
                cue_action( waterheateroff );
                cue_action( waterheaterbreakeroff );
                // optionally turn off the water pump as well
                if( mvControlling->WaterPump.start_type != start_t::battery ) {
                    cue_action( waterpumpoff );
                    cue_action( waterpumpbreakeroff );
                }
            }

            IsHeatingTemperatureTooLow = lowtemperature;
            break;
        }
        default: {
            IsHeatingTemperatureTooLow = false;
            break;
        }
    }
    // TBD, GE#627: potentially pay attention to too high temperature as well?
    IsHeatingTemperatureOK = false == IsHeatingTemperatureTooLow;

    return IsHeatingTemperatureOK;
}

void
TController::PrepareDirection() {

    if( iDirection == 0 ) {
        // jeśli nie ma ustalonego kierunku
        if( occupied->Vel < EU07_AI_NOMOVEMENT ) { // ustalenie kierunku, gdy stoi
            iDirection = occupied->CabActive; // wg wybranej kabiny
        }
        else {
            // ustalenie kierunku, gdy jedzie
            iDirection = occupied->V() >= 0 ? 1 : // jazda w kierunku sprzęgu 0
			                                  -1; // jazda w kierunku sprzęgu 1
        }
    }
    cue_action( driver_hint::mastercontrollersetreverserunlock );
    cue_action(
        iDirection > 0 ?
            driver_hint::directionforward :
            driver_hint::directionbackward );
}
