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
    cue_action( driver_hint::mastercontrollersetzerospeed );
    // consist-wide ground relay reset
    cue_action( driver_hint::maincircuitgroundreset );
    cue_action( driver_hint::tractionnmotoroverloadreset );
    if( occupied->EngineType == TEngineType::DieselEngine ) {
        // specjalnie dla SN61 żeby nie zgasł
        cue_action( driver_hint::mastercontrollersetidle );
    }
    cue_action( driver_hint::linebreakerclose );
}

// the line breaker of the vehicle, for the AI: a steam locomotive has its boiler in steam instead
bool TController::is_line_breaker_open( physics::Vehicle const &Vehicle ) {

    if( Vehicle.EngineType == TEngineType::SteamEngine ) {
        return Vehicle.Steam.pressure() < steam_ready_pressure;
    }
    return false == Vehicle.lineBreaker.IsClosed();
}

// the cutoff of a steam locomotive the AI drives: full gear starting, notched up with the speed, the boiler kept in steam
// by notching up further when its pressure falls. a notch a call, the secondary controller from full gear (0)
void TController::set_steam_cutoff() {

    auto const notches { mvControlling->ScndCtrlPosNo() };
    if( notches <= 0 ) { return; }
    // full gear up to 10 km/h, the shortest cutoff from 60 km/h
    auto target { static_cast<int>( std::lround( std::clamp( ( mvControlling->Vel - 10.0 ) / 50.0, 0.0, 1.0 ) * notches ) ) };
    auto const pressure { mvControlling->Steam.pressure() };
    auto const working { mvControlling->Steam.Parameters.working_pressure };
    if( pressure < working - 4.0e5 ) {
        // the boiler can't keep up: less steam
        target = std::min( notches, target + 2 );
    }
    if( mvControlling->ScndCtrlPos() < target ) {
        mvControlling->IncScndCtrl( 1 );
    }
    else if( mvControlling->ScndCtrlPos() > target ) {
        mvControlling->DecScndCtrl( 1 );
    }
}

bool TController::PrepareEngine()
{ // odpalanie silnika
    // HACK: don't immediately activate inert vehicle in case the simulation is about to replace us with human driver
    if( occupied->Vel < 1.0 && fActionTime < 0.0 ) { return false; }

    LastReactionTime = 0.0;
    ReactionTime = occupied->Vel < 5 ? PrepareTime : EasyReactionTime; // react faster with rolling start

    cue_action( driver_hint::batteryon );
	cue_action( driver_hint::cabactivation);
    cue_action( driver_hint::radiofuseon );
    cue_action( driver_hint::radioon );

    if( has_diesel_engine() ) {
        cue_action( driver_hint::oilpumpon );
        PrepareHeating();
        if( true == IsHeatingTemperatureOK ) {
            cue_action( driver_hint::fuelpumpon );
        }
        else {
            cue_action( driver_hint::waittemperaturetoolow );
        }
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
     && pantographUnit->EnginePowerSource.CollectorParameters.CollectorsNo > 0 ) {
        // if our pantograph unit isn't a pantograph-devoid fallback
        if (pantographUnit->pantographAir.Pressure() < sufficientpantographpressure) {
            // załączenie małej sprężarki
            if( false == pantographUnit->pantographAir.config.autoValve ) {
                // odłączenie zbiornika głównego, bo z nim nie da rady napompować
                cue_action( driver_hint::pantographairsourcesetauxiliary );
            }
            cue_action( driver_hint::pantographcompressoron ); // załączenie sprężarki pantografów
            if( pantographUnit->pantographAir.IsCompressorRunning() ) {
                cue_action( driver_hint::waitpantographpressuretoolow );
            }
        }
        else {
            // jeżeli jest wystarczające ciśnienie w pantografach
            if( false == pantographUnit->pantographAir.IsConnectedToMainReservoir()
             || pantographUnit->pantographAir.Pressure() <= pantographUnit->mainPipe.Pressure() ) { // kurek przełączony albo główna już pompuje
                cue_action( driver_hint::pantographcompressoroff ); // sprężarkę pantografów można już wyłączyć
            }
        }
        // TODO: make pantograph setup a part of control_pantographs() and call it here instead
        if( fOverhead2 == -1.0 && iOverheadDown == 0 ) {
            cue_action( driver_hint::pantographsvalveon );
            cue_action( driver_hint::frontpantographvalveon, iDirection >= 0 ? 5 : 0 );
            cue_action( driver_hint::rearpantographvalveon, iDirection >= 0 ? 0 : 5 );
        }
    }

    auto const ispoweravailable =
        mvControlling->EnginePowerSource.SourceType != TPowerSource::CurrentCollector
     || std::max(mvControlling->GetTrainsetHighVoltage(), mvControlling->pantographCircuit.SupplyVoltage()) > mvControlling->EnginePowerSource.CollectorParameters.MinV;
    // standing with the pantographs up and no voltage, nothing the driver does starts the vehicle. it says so, and keeps
    // trying: towed back under the wire, or with the power switched on, the vehicle gets prepared after all
    report_power_stall( ispoweravailable, sufficientpantographpressure );

    bool isready = false;

    if( IsHeatingTemperatureOK
     && ispoweravailable ) {
        // najpierw ustalamy kierunek, jeśli nie został ustalony
        PrepareDirection();

        if( IsAnyConverterOverloadRelayOpen ) {
            // wywalił bezpiecznik nadmiarowy przetwornicy
            cue_action( driver_hint::compressoroff ); // TODO: discern whether compressor needs converter to operate
            cue_action( driver_hint::converteroff );
            cue_action( driver_hint::primaryconverteroverloadreset ); // reset nadmiarowego
        }
        if( IsAnyLineBreakerOpen ) {
            // activate main circuit or engine
            close_line_breaker();
        }
        else {
            // main circuit or engine is on, set up vehicle devices and controls
            if( false == IsAnyConverterOverloadRelayOpen ) {
                if( IsAnyConverterPresent ) {
                    cue_action( driver_hint::converteron );
                }
                // w EN57 sprężarka w ra jest zasilana z silnikowego
                // TODO: change condition to presence of required voltage type
                // the air pump of a steam locomotive runs on steam from its boiler, it waits for no converter
                if( IsAnyCompressorPresent
                 && ( IsAnyConverterEnabled || mvControlling->EngineType == TEngineType::SteamEngine ) ) {
                    cue_action( driver_hint::compressoron );
                }
                if( mvControlling->mainPipe.Pressure() < 4.5 && mvControlling->air.config.mainReservoirVolume > 0.0 ) {
                    cue_action( driver_hint::waitpressuretoolow );
                }
                // enable motor blowers
                if( occupied->MotorBlowers[ VehicleEnd::front ].speed != 0 ) {
                    cue_action( driver_hint::frontmotorblowerson );
                }
                if( occupied->MotorBlowers[ VehicleEnd::rear ].speed != 0 ) {
                    cue_action( driver_hint::rearmotorblowerson );
                }
            }
            control_field_shunting();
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
                cue_action( driver_hint::trainbrakerelease );
            }
            // sync spring brake state across consist
            cue_action(
                occupied->brakes.spring.activate ?
                    driver_hint::springbrakeon :
                    driver_hint::springbrakeoff );
        }
        isready = false == IsAnyConverterOverloadRelayOpen
               && occupied->DirActive != 0
               && false == IsAnyLineBreakerOpen
               && ( false == IsAnyConverterPresent || true == IsAnyConverterEnabled )
               && ( false == IsAnyCompressorPresent || true == IsAnyCompressorEnabled )
               && ( mvControlling->mainPipe.Pressure() > 4.5 || mvControlling->air.config.mainReservoirVolume == 0.0 );
    }

    if( true == isready ) {
        // jeśli dotychczas spał teraz nie ma powodu do stania
        eAction = TAction::actUnknown;
        if( eStopReason == stopSleep ) {
            eStopReason = stopNone;
        }
        // może skanować sygnały i reagować na komendy
        drivingFlags.active = true;
    }

    iEngineActive = isready;

    return iEngineActive;
}

// tells in the log, once, of standing with the pantographs up and no voltage at them, past the end of the overhead
// wire or under a wire switched off (eu07/maszyna#421). Poweravailable is what PrepareEngine() found, Pantographpressure
// the air the pantographs need to rise
void
TController::report_power_stall( bool const Poweravailable, double const Pantographpressure ) {

    ai_power::state state;
    state.collector = mvControlling->EnginePowerSource.SourceType == TPowerSource::CurrentCollector;
    state.power = Poweravailable;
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
    // a user driving the vehicle sees the voltmeters for themselves
    if( auto const stall { m_powerstall.update( aiControlled ? ai_power::check( state ) : ai_power::stall::waiting, ElapsedTime ) };
        stall.has_value() ) {
        ErrorLog( ai_power::message( *stall, pVehicle->asName, pVehicle->GetPosition() ), logtype::traction );
    }
}

// wyłączanie silnika (test wyłączenia, a część wykonawcza tylko jeśli steruje komputer)
bool TController::ReleaseEngine() {
/*
    if( occupied->Vel > 0.01 ) {
        VelDesired = 0.0;
        AccDesired = std::min( AccDesired, -1.25 ); // hamuj solidnie
        if( true == aiControlled ) {
            // TBD, TODO: make a dedicated braking procedure out of it for potential reuse
            ZeroSpeed();
            IncBrake();
            ReactionTime = 0.1;
        }
        // don't bother with the rest until we're standing still
        return false;
    }
*/
    // don't bother with the rest until we're standing still
    if( occupied->Vel > EU07_AI_NOMOVEMENT ) { return false; }

    LastReactionTime = 0.0;
    ReactionTime = PrepareTime;

    cue_action( driver_hint::releaseroff );
    // release train brake if on flats...
    if( std::abs( fAccGravity ) < 0.01 ) {
        apply_independent_brake_only();
    }
    // ... but on slopes engage train brake
    else {
//        AccDesired = std::min( AccDesired, -0.9 );
        cue_action( driver_hint::trainbrakeapply );
    }

    cue_action( driver_hint::mastercontrollersetreverserunlock );
    cue_action( driver_hint::directionnone );
    // zamykanie drzwi
    cue_action( driver_hint::doorrightclose );
    cue_action( driver_hint::doorleftclose );
    // heating
    cue_action( driver_hint::consistheatingoff );
    // devices
    cue_action( driver_hint::compressoroff );
    cue_action( driver_hint::converteroff );
    // line breaker/engine
    cue_action( driver_hint::linebreakeropen );
    // pantographs
    cue_action( driver_hint::frontpantographvalveoff );
    cue_action( driver_hint::rearpantographvalveoff );

    if( false == mvControlling->lineBreaker.IsClosed() ) {
        // finish vehicle shutdown
        if( has_diesel_engine() ) {
            // heating/cooling subsystem
            cue_action( driver_hint::waterheateroff );
            // optionally turn off the water pump as well
            if( mvControlling->WaterPump.start_type != start_t::battery ) {
                cue_action( driver_hint::waterpumpoff );
            }
            // fuel and oil subsystems
            cue_action( driver_hint::fuelpumpoff );
            cue_action( driver_hint::oilpumpoff );
        }
        // gasimy światła
        cue_action( driver_hint::lightsoff );
        // activate parking brake
        // TBD: do it earlier?
        cue_action( driver_hint::springbrakeon );
        if( occupied->brakes.config.localKind == TLocalBrake::ManualBrake
         || occupied->brakes.config.hasHandBrake == true ) {
            cue_action( driver_hint::manualbrakon );
        }
        // switch off remaining power
        cue_action( driver_hint::radiooff );
        cue_action( driver_hint::batteryoff );
    }

    auto const OK {
               occupied->DirActive == 0
//            && ( false == IsAnyCompressorEnabled )
//            && ( false == IsAnyConverterEnabled )
            && false == mvControlling->lineBreaker.IsClosed()
            && false == occupied->lowVoltage.Is24vAvailable() };

    if (OK) {
        // jeśli się zatrzymał
        iEngineActive = false;
        eStopReason = stopSleep; // stoimy z powodu wyłączenia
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

            auto const &heat { mvControlling->diesel.heat };

            // determine whether there's need to enable the water heater
            // if the heater has configured maximum temperature, it'll disable itself automatically, so we can leave it always running
            // otherwise enable the heater only to maintain minimum required temperature
            auto const lowtemperature { (
                ( heat.water.config.temp_min > 0 && heat.temperatura1 < heat.water.config.temp_min + (mvControlling->WaterHeater.is_active ? 5 : 0) )
             || ( heat.water_aux.config.temp_min > 0 && heat.temperatura2 < heat.water_aux.config.temp_min + (mvControlling->WaterHeater.is_active ? 5 : 0) )
             || ( heat.oil.config.temp_min > 0 && heat.To < heat.oil.config.temp_min + (mvControlling->WaterHeater.is_active ? 5 : 0) ) ) };
            auto const heateron { (
                mvControlling->WaterHeater.config.temp_max > 0
             || true == lowtemperature ) };
            if( true == heateron ) {
                // make sure the water pump is running before enabling the heater
                if( false == mvControlling->WaterPump.is_active ) {
                    cue_action( driver_hint::waterpumpbreakeron );
                    cue_action( driver_hint::waterpumpon );
                }
                if( true == mvControlling->WaterPump.is_active ) {
                    cue_action( driver_hint::waterheaterbreakeron );
                    cue_action( driver_hint::waterheateron );
                    cue_action( driver_hint::watercircuitslinkon );
                }
            }
            else {
                // no need to heat anything up, switch the heater off
                cue_action( driver_hint::watercircuitslinkoff );
                cue_action( driver_hint::waterheateroff );
                cue_action( driver_hint::waterheaterbreakeroff );
                // optionally turn off the water pump as well
                if( mvControlling->WaterPump.start_type != start_t::battery ) {
                    cue_action( driver_hint::waterpumpoff );
                    cue_action( driver_hint::waterpumpbreakeroff );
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
    // TBD, TODO: potentially pay attention to too high temperature as well?
    IsHeatingTemperatureOK = false == IsHeatingTemperatureTooLow;

    return IsHeatingTemperatureOK;
}

void
TController::PrepareDirection() {

    if( iDirection == 0 ) {
        // jeśli nie ma ustalonego kierunku
        if( occupied->Vel < EU07_AI_NOMOVEMENT ) { // ustalenie kierunku, gdy stoi
            iDirection = occupied->CabActive; // wg wybranej kabiny
/*
            if( iDirection == 0 ) {
                // jeśli nie ma ustalonego kierunku
                if( occupied->Couplers[ VehicleEnd::rear ].Connected == nullptr ) {
                    // jeśli z tyłu nie ma nic
                    iDirection = -1; // jazda w kierunku sprzęgu 1
                }
                if( occupied->Couplers[ VehicleEnd::front ].Connected == nullptr ) {
                    // jeśli z przodu nie ma nic
                    iDirection = 1; // jazda w kierunku sprzęgu 0
                }
            }
*/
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
