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

// the sounds of a vehicle

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "vehicle/lightsprogrammer.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "rendering/lightarray.h"
#include "vehicle/Camera.h"
#include "vehicle/Train.h"
#include "vehicle/odometer.h"
#include "vehicle/pulleemode.h"
#include "vehicle/Driver.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <random>
#include <iterator>
#include <numbers>
#include <optional>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "utilities/workerpool.h"
#include "utilities/Logs.h"
#include "utilities/glmHelpers.h"
#include "Console/Console.h"
#include "world/Traction.h"
#include "audio/sound.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "vehicle/doorwings.h"
#include "rendering/renderer.h"
#include "editor/editorTerrainStreamer.hpp"
#include "application/uitranscripts.h"
#include "input/messaging.h"
#include "application/application.h"
#include "vehicle/dynamic/internal.h"


// przeliczanie dźwięków, bo będzie słychać bez wyświetlania sektora z pojazdem
void TDynamicObject::RenderSounds() {

    if( false == simulation::is_ready ) { return; }
    if( Global.iPause != 0 )            { return; }

    if( m_startjoltplayed
     && ( std::abs(physics->AccSVBased()) < 0.01
       || GetVelocity() < 0.01 ) ) {
        // if the vehicle comes to a stop set the movement jolt to play when it starts moving again
        m_startjoltplayed = false;
    }

    auto const dt{ Timer::GetDeltaRenderTime() };
    m_powertrainsounds.render( *physics, dt );

    renderAuxiliarySounds();

    // brake system and braking sounds:

    // brake cylinder piston
    auto const brakepressureratio { std::max( 0.0, physics->brakes.cylinderPressure ) / std::max( 1.0, physics->brakes.config.maxCylinderPressure[ 3 ] ) };
    renderBrakeCylinderSounds( brakepressureratio );
    renderEpBrakeSounds( dt );
    renderEmergencyBrakeSound();
    renderAirReleaseSounds( dt, brakepressureratio );
    renderSlipAndSandSounds();
    auto const brakeforceratio { renderBrakeFrictionSounds( dt ) };
    renderSpringBrakeSounds();

    // other sounds
    renderLoadExchangeSounds();
    renderDepartureSignalSounds();
    renderAnnouncementSounds();
    renderDoorSounds();
    renderHornSounds();
    renderRunningNoise( brakeforceratio );
    renderWheelFlatSound();
    renderCurveSound();
    renderStartJoltSound();

    // McZapkie! - to wazne - SoundFlag wystawiane jest przez moje moduly gdy zachodza pewne wydarzenia komentowane dzwiekiem.
    renderPhysicsEventSounds();
    renderCouplerSounds();

    physics->ClearSoundFlags();
    // McZapkie! - koniec obslugi dzwiekow z physics.pas

    renderDerailmentSounds();
}

// the sounds of the converter, the braking resistor fans, the compressors, the heater and the battery
void TDynamicObject::renderAuxiliarySounds() {

    auto frequency{ 1.0 };

    // NBMX dzwiek przetwornicy
    if( physics->converter.IsRunning() ) {
        if( physics->EngineType == TEngineType::ElectricSeriesMotor ) {
            auto const voltage { std::max( physics->GetTrainsetHighVoltage(), physics->pantographCircuit.SupplyVoltage() ) };
            if( voltage > 0.0 ) {
                // NOTE: we do sound modulation here to avoid sudden jump on voltage loss
                frequency = voltage / (physics->NominalVoltage * physics->RList[physics->RlistSize].Mn);
                frequency *= sConverter.m_frequencyfactor + sConverter.m_frequencyoffset;
                sConverter.pitch( static_cast<float>( std::clamp( frequency, 0.75, 1.25 ) ) ); // arbitrary limits )
            }
        }
        else {
            frequency = sConverter.m_frequencyoffset + sConverter.m_frequencyfactor * frequency;
            sConverter.pitch( static_cast<float>( std::clamp( frequency, 0.75, 1.25 ) ) ); // arbitrary limits )
        }
        sConverter.play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        sConverter.stop();
    }

    // Odtworzenie dzwieku wentylatora rezystora hamowania

	if (physics->brakes.electrodynamic.resistorFansRunning)
	{
		sBRVent.play(sound_flags::exclusive | sound_flags::looping);
	}
	else
	{
		sBRVent.stop();
	}





    if( physics->air.compressor.config.speed > 0.0 ) {
        // McZapkie! - dzwiek compressor.wav tylko gdy dziala sprezarka
        if( physics->air.compressor.IsRunning() ) {
            // for compressor coupled with the diesel engine sound pitch is driven by engine revolutions
            if( physics->air.compressor.config.supply == physics::CompressorSupply::engine ) {
                // presume the compressor sound is recorded for idle revolutions
                // increase the pitch according to increase of engine revolutions
                auto const enginefactor {
                    std::clamp( // try to keep the sound pitch in semi-reasonable range
                        physics->EngineMaxRPM() / physics->EngineIdleRPM() * physics->EngineRPMRatio(),
                        0.5, 2.5 ) };
                sCompressor.pitch( static_cast<float>( enginefactor ) );
                sCompressorIdle.pitch( static_cast<float>( enginefactor ) );
            }
            if( sCompressorIdle.empty() ) {
                // legacy sound path, if there's no dedicated idle sound
                sCompressor.play( sound_flags::exclusive | sound_flags::looping );
            }
            else {
                // enhanced sound path, with dedicated sound for idling compressor
                if( physics->air.compressor.IsGovernorLocked() ) {
                    sCompressor.stop();
                    sCompressorIdle.play( sound_flags::exclusive | sound_flags::looping );
                }
                else {
                    sCompressor.play( sound_flags::exclusive | sound_flags::looping );
                    sCompressorIdle.stop();
                }
            }
        }
        else {
            sCompressor.stop();
            sCompressorIdle.stop();
        }
    }

    // Winger 160404 - dzwiek malej sprezarki
    if( physics->pantographAir.IsCompressorRunning() ) {
        sSmallCompressor.play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        sSmallCompressor.stop();
    }

    // heater sound
    {
        auto const isdieselenginepowered { physics->EngineType == TEngineType::DieselElectric || physics->EngineType == TEngineType::DieselEngine };
        if( true == physics->trainHeating.IsOn()
         && ( false == isdieselenginepowered
           || std::abs(physics->enrot) > 0.01 ) ) {
            sHeater
                .pitch( true == sHeater.is_combined() ?
                    static_cast<float>( std::abs( physics->enrot ) * 60.f * 0.01f ) :
                    1.f )
                .play( sound_flags::exclusive | sound_flags::looping );
        }
        else {
            sHeater.stop();
        }
    }

    // battery sound
    if( physics->lowVoltage.IsBatteryOn() ) {
        m_batterysound.play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        m_batterysound.stop();
    }
}

// the sounds of the brake cylinder piston as the pressure in the cylinder rises or falls
void TDynamicObject::renderBrakeCylinderSounds( double const brakepressureratio ) {

    if( m_lastbrakepressure != -1.f ) {
        // HACK: potentially reset playback of opening bookend sounds
        if( false == m_brakecylinderpistonadvance.is_playing() ) {
            m_brakecylinderpistonadvance.stop();
        }
        if( false == m_brakecylinderpistonrecede.is_playing() ) {
            m_brakecylinderpistonrecede.stop();
        }
        // actual sound playback
        auto const quantizedratio { static_cast<int>( 15 * brakepressureratio ) };
        auto const lastbrakepressureratio { std::max( 0.f, m_lastbrakepressure ) / std::max( 1.0, physics->brakes.config.maxCylinderPressure[ 3 ] ) };
        auto const quantizedratiochange { quantizedratio - static_cast<int>( 15 * lastbrakepressureratio ) };
        if( quantizedratiochange > 0 ) {
            m_brakecylinderpistonadvance
                .pitch(
                    true == m_brakecylinderpistonadvance.is_combined() ?
                        static_cast<float>( quantizedratio ) * 0.01f :
                        m_brakecylinderpistonadvance.m_frequencyoffset + m_brakecylinderpistonadvance.m_frequencyfactor * 1.f )
                .play();
        }
        else if( quantizedratiochange < 0 ) {
            m_brakecylinderpistonrecede
                .pitch( true == m_brakecylinderpistonrecede.is_combined() ?
                        static_cast<float>( quantizedratio ) * 0.01f :
                        m_brakecylinderpistonrecede.m_frequencyoffset + m_brakecylinderpistonrecede.m_frequencyfactor * 1.f )
                .play();
        }
    }
}

// the sounds of the electro-pneumatic brake as its pressure rises or falls
void TDynamicObject::renderEpBrakeSounds( double const dt ) {

	// epbrake - epcompact
	if (physics->brakes.config.kind == TBrakeSystem::ElectroPneumatic && physics->brakes.independentValve) {
		auto const epbrakepressureratio{ std::min( std::max( 0.0, physics->brakes.independentValve->GetCP() ) / std::max( 1.0, physics->brakes.config.maxCylinderPressure[0] ),
												   m_epbrakepressurechangedectimer > -1.0f ?
													   std::max( physics->brakes.IndependentPositionEim(), physics->brakes.distributor->GetEDBCP() / physics->brakes.config.maxCylinderPressure[3]) :
														1.0 ) };
		if ( m_lastepbrakepressure != -1.f ) {
			// HACK: potentially reset playback of opening bookend sounds
			if ( false == m_epbrakepressureincrease.is_playing() ) {
				m_epbrakepressureincrease.stop();
			}
			if ( false == m_epbrakepressuredecrease.is_playing() ) {
				m_epbrakepressuredecrease.stop();
			}
			m_epbrakepressurechangeinctimer = static_cast<float>( m_epbrakepressurechangeinctimer + dt );
			m_epbrakepressurechangedectimer = static_cast<float>( m_epbrakepressurechangedectimer + dt );
			// actual sound playback
			auto const epquantizedratio{ static_cast<int>( 50 * epbrakepressureratio) };
			auto const lastepbrakepressureratio { std::max( 0.f, m_lastepbrakepressure ) / std::max( 1.0, physics->brakes.config.maxCylinderPressure[0] ) };
			auto const epquantizedratiochange { epquantizedratio - static_cast<int>( 50 * lastepbrakepressureratio ) };
			if ( epquantizedratiochange > 0 && m_epbrakepressurechangeinctimer > 0.05f) {
				m_epbrakepressureincrease
					.pitch(
						true == m_epbrakepressureincrease.is_combined() ?
						static_cast<float>( epquantizedratio ) * 0.01f :
						m_epbrakepressureincrease.m_frequencyoffset + m_epbrakepressureincrease.m_frequencyfactor * 1.f )
					.play();
				m_epbrakepressurechangeinctimer = 0;
			}
			else if ( epquantizedratiochange < 0 && m_epbrakepressurechangedectimer > 0.3f) {
				m_epbrakepressuredecrease
					.pitch(true == m_epbrakepressuredecrease.is_combined() ?
						-static_cast<float>( epquantizedratiochange ) * 0.01f :
						m_epbrakepressuredecrease.m_frequencyoffset + m_epbrakepressuredecrease.m_frequencyfactor * 1.f )
					.play();
				m_epbrakepressurechangedectimer = 0;
			}
		}
		if ( m_epbrakepressurechangeinctimer == 0 || m_epbrakepressurechangedectimer == 0 )
		m_lastepbrakepressure = static_cast<float>( std::min( physics->brakes.independentValve->GetCP(),
										  physics->brakes.IndependentPositionEim() * std::max( 1.0, physics->brakes.config.maxCylinderPressure[0] ) ) );
	}
}

// the sound of the air flowing out through the emergency brake valve
void TDynamicObject::renderEmergencyBrakeSound() {

    // emergency brake
    if( physics->brakes.emergencyValve.flow > 0.025 ) {
        // smooth out air flow rate
        m_emergencybrakeflow = m_emergencybrakeflow == 0.0 ? physics->brakes.emergencyValve.flow : std::lerp(m_emergencybrakeflow, physics->brakes.emergencyValve.flow, 0.1);
        // scale volume based on the flow rate and on the pressure in the main pipe
        auto const flowpressure { std::clamp( m_emergencybrakeflow, 0.0, 1.0 ) + std::clamp( 0.1 * physics->brakePipe.Pressure(), 0.0, 0.5 ) };
         m_emergencybrake
            .pitch( static_cast<float>( m_emergencybrake.m_frequencyoffset + 1.0 * m_emergencybrake.m_frequencyfactor ) )
            .gain( static_cast<float>( m_emergencybrake.m_amplitudeoffset + std::clamp( flowpressure, 0.0, 1.0 ) * m_emergencybrake.m_amplitudefactor ) )
            .play( sound_flags::exclusive | sound_flags::looping );
   }
    else if( physics->brakes.emergencyValve.flow < 0.015 ) {
        m_emergencybrakeflow = 0.0;
        m_emergencybrake.stop();
    }
}

// the sounds of the air released from the brake cylinder and of the releaser
void TDynamicObject::renderAirReleaseSounds( double const dt, double const brakepressureratio ) {

    auto volume{ 0.0 };

    // air release
    if( m_lastbrakepressure != -1.f ) {
        // calculate rate of pressure drop in brake cylinder, once it's been initialized
        auto const brakepressuredifference{ m_lastbrakepressure - physics->brakes.cylinderPressure };
        m_brakepressurechange = static_cast<float>( std::lerp( m_brakepressurechange, brakepressuredifference / dt, 0.05f ) );
    }
    m_lastbrakepressure = static_cast<float>( physics->brakes.cylinderPressure );
    // ensure some basic level of volume and scale it up depending on pressure in the cylinder; scale this by the air release rate
    volume = rsUnbrake.m_amplitudefactor * m_brakepressurechange * ( 0.25 + 0.75 * brakepressureratio );
    if( m_brakepressurechange > 0.05 && brakepressureratio > 0.05 ) {
        rsUnbrake
            .gain( static_cast<float>( volume ) )
            .play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        // don't stop the sound too abruptly
        volume = std::max( 0.0, rsUnbrake.gain() - 0.5 * dt );
        rsUnbrake.gain( static_cast<float>( volume ) );
        if( volume < 0.05 ) {
            rsUnbrake.stop();
        }
    }

    // Dzwiek odluzniacza
    if( physics->brakes.distributor->Releaser() ) {
        sReleaser
            .gain( static_cast<float>(
                std::clamp(
                    physics->brakes.cylinderPressure * 1.25, // arbitrary multiplier
                    0., 1. ) ) )
            .play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        sReleaser.stop();
    }
}

// the sounds of the slipping wheels and of the sander
void TDynamicObject::renderSlipAndSandSounds() {

    // slipping wheels
    if( physics->SlippingWheels() ) {

        if( physics->brakes.unitForce > 100.0
            && GetVelocity() > 1.0 ) {

            auto const velocitydifference{ GetVelocity() / physics->Vmax() };
            rsSlippery
                .gain( static_cast<float>( rsSlippery.m_amplitudeoffset + rsSlippery.m_amplitudefactor * velocitydifference ) )
                .play( sound_flags::exclusive | sound_flags::looping );
        }
    }
    else {
        rsSlippery.stop();
    }

    // Dzwiek piasecznicy
    if( physics->SandDose() ) {
        sSand.play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        sSand.stop();
    }
}

// the sounds of the brake shoes, of the brake accelerator and the squeal of tight brakes; returns the brake force ratio
double TDynamicObject::renderBrakeFrictionSounds( double const dt ) {

    auto volume{ 0.0 };

    // brakes
    auto brakeforceratio{ 0.0 };
    if(
        physics->brakes.unitForce > 10.0
     && physics->Vel > 0.05 ) {

        brakeforceratio =
            std::clamp(
                physics->brakes.unitForce / std::max( 1.0, physics->BrakeForceR( 1.0, physics->Vel ) / ( physics->NAxles() * std::max( 1, physics->brakes.config.blocksPerAxle ) ) ),
                0.0, 1.0 );
        rsBrake
            .pitch( static_cast<float>( rsBrake.m_frequencyoffset + physics->Vel * rsBrake.m_frequencyfactor ) )
            .gain( static_cast<float>( rsBrake.m_amplitudeoffset + std::sqrt( brakeforceratio * std::lerp( 0.4, 1.0, physics->Vel / (1 + physics->Vmax()) ) ) * rsBrake.m_amplitudefactor ) )
            .play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        rsBrake.stop();
    }

    // yB: przyspieszacz (moze zadziala, ale dzwiek juz jest)
    if( true == bBrakeAcc ) {
        if( true == TestFlag( physics->brakes.distributor->GetSoundFlag(), sf_Acc ) ) {
            sBrakeAcc.play( sound_flags::exclusive );
        }
    }

    // McZapkie-280302 - pisk mocno zacisnietych hamulcow
    if( physics->Vel > 2.5 ) {

        volume = rsPisk.m_amplitudeoffset + std::lerp( -1.0, 1.0, brakeforceratio ) * rsPisk.m_amplitudefactor;
        if( volume > 0.075 ) {
            rsPisk
                .pitch(
                    true == rsPisk.is_combined() ?
                        static_cast<float>( physics->Vel * 0.01f ) :
                        rsPisk.m_frequencyoffset + rsPisk.m_frequencyfactor * 1.f )
                .gain( static_cast<float>( volume ) )
                .play( sound_flags::exclusive | sound_flags::looping );
        }
    }
    else {
        // don't stop the sound too abruptly
        volume = std::max( 0.0, rsPisk.gain() - rsPisk.gain() * 2.5 * dt );
        rsPisk.gain( static_cast<float>( volume ) );
    }
    if( volume < 0.05 ) {
        rsPisk.stop();
    }

    return brakeforceratio;
}

// the sounds of the spring brake being activated or released
void TDynamicObject::renderSpringBrakeSounds() {

    // spring brake
    if( m_springbrakesounds.state != physics->brakes.spring.activate ) {
        m_springbrakesounds.state = physics->brakes.spring.activate;
        if( m_springbrakesounds.state ) {
            m_springbrakesounds.activate.play( sound_flags::exclusive );
            m_springbrakesounds.release.stop();
        }
        else {
            m_springbrakesounds.activate.stop();
            m_springbrakesounds.release.play( sound_flags::exclusive );
        }
    }
}

// the sounds of the load being loaded or unloaded
void TDynamicObject::renderLoadExchangeSounds() {

    // load exchange
    if( physics->LoadStatus() & 1 ) {
        m_exchangesounds.unloading.play( sound_flags::exclusive );
    }
    else {
        m_exchangesounds.unloading.stop();
    }
    if( physics->LoadStatus() & 2 ) {
        m_exchangesounds.loading.play( sound_flags::exclusive );
    }
    else {
        m_exchangesounds.loading.stop();
    }
}

// the departure signal of the door speakers
void TDynamicObject::renderDepartureSignalSounds() {

    // NBMX sygnal odjazdu
    if( physics->Doors.has_warning ) {
        auto const lowvoltagepower { physics->lowVoltage.Is24vAvailable() || physics->lowVoltage.Is110vAvailable() };
        for( auto &doorspeaker : m_doorspeakers ) {
            // TBD, TODO: per-location door state triggers?
            if( physics->DepartureSignal()
             && lowvoltagepower
                 ) {
                // for the autonomous doors play the warning automatically whenever a door is closing
                // MC: pod warunkiem ze jest zdefiniowane w chk
                doorspeaker.departure_signal.play( sound_flags::exclusive | sound_flags::looping );
            }
            else {
                doorspeaker.departure_signal.stop();
            }
        }
    }
}

// the queued announcements of the passenger information system
void TDynamicObject::renderAnnouncementSounds() {

    // announcements
    {
        auto const lowvoltagepower { physics->lowVoltage.Is24vAvailable() || physics->lowVoltage.Is110vAvailable() };
        if( lowvoltagepower ) {
            // system is powered up, can play queued announcements
            if( false == m_pasystem.announcement_queue.empty()
             && false == m_pasystem.announcement.is_playing() ) {
                // pull first sound from the queue
                m_pasystem.announcement = m_pasystem.announcement_queue.front();
                m_pasystem.announcement.owner( this );
                m_pasystem.announcement.range( static_cast<float>( 0.5 * physics->Dim.L * -1 ) );
                if( m_pasystem.soundproofing ) {
                    if( !m_pasystem.announcement.soundproofing() ) {
                        m_pasystem.announcement.soundproofing() = m_pasystem.soundproofing;
                    }
                }
                m_pasystem.announcement.play();
                m_pasystem.announcement_queue.pop_front();
            }
        }
        else {
            m_pasystem.announcement.stop();
            m_pasystem.announcement_queue.clear();
        }
    }
}

// the sounds of the doors, the doorsteps and the door locks
void TDynamicObject::renderDoorSounds() {

    // NBMX Obsluga drzwi, MC: zuniwersalnione
    auto const &sides { VehicleSides };
    for( auto const side : sides ) {

        auto const &door { physics->Doors.instances[ side ] };

        if( true == door.is_opening ) {
            // door sounds
            if( false == door.step_unfolding // no wait if no doorstep
             || physics->Doors.step_type == 2 ) { // no wait for rotating doorstep
                if( door.position < 0.5f ) { // safety measure, to keep slightly too short sounds from repeating
                    for( auto &doorsounds : m_doorsounds ) {
                        if( doorsounds.placement == side ) {
                            // determine left side doors from their offset
                            doorsounds.rsDoorOpen.play( sound_flags::exclusive );
                            doorsounds.rsDoorClose.stop();
                        }
                    }
                }
            }
        }
        if( true == door.is_closing ) {
            // door sounds can start playing before the door begins moving but shouldn't cease once the door closes
            if( door.position > 0.f ) {
                for( auto &doorsounds : m_doorsounds ) {
                    if( doorsounds.placement == side ) {
                        // determine left side doors from their offset
                        doorsounds.rsDoorClose.play( sound_flags::exclusive );
                        doorsounds.rsDoorOpen.stop();
                    }
                }
            }
        }
        // doorstep sounds
        if( door.step_unfolding ) {
            for( auto &doorsounds : m_doorsounds ) {
                if( doorsounds.placement == side ) {
                    doorsounds.step_open.play( sound_flags::exclusive );
                    doorsounds.step_close.stop();
                }
            }
        }
        if( door.step_folding ) {
            if( door.step_position < 1.0f ) { // sanity check, the vehicles may keep the doorstep unfolded until the door close
                for( auto &doorsounds : m_doorsounds ) {
                    if( doorsounds.placement == side ) {
                        // determine left side doors from their offset
                        doorsounds.step_close.play( sound_flags::exclusive );
                        doorsounds.step_open.stop();
                    }
                }
            }
        }
    }
    // door locks
    if( physics->Doors.is_locked != m_doorlocks ) {
        // toggle state of the locks...
        m_doorlocks = !m_doorlocks;
        // ...and play relevant sounds
        for( auto &door : m_doorsounds ) {
            if( m_doorlocks ) {
                door.lock.play( sound_flags::exclusive );
            }
            else {
                door.unlock.play( sound_flags::exclusive );
            }
        }
    }
}

// the sounds of the horns
void TDynamicObject::renderHornSounds() {

    // horns
    {
        // for moving vehicle combine regular horn activation flag with emergency brake horn activation flag, if the brake is active;
        // the horns without the air or the voltage they need stay silent
        auto const warningsignal { physics->SoundingHorns(
            ( physics->Vel > 0.5 && physics->brakes.alarmChain ?
                physics->EmergencyBrakeWarningSignal :
                0 )
            | physics->WarningSignal() ) };

        if( TestFlag( warningsignal, 1 ) ) {
            sHorn1.play( sound_flags::exclusive | sound_flags::looping );
        }
        else {
            sHorn1.stop();
        }
        if( TestFlag( warningsignal, 2 ) ) {
            sHorn2.play( sound_flags::exclusive | sound_flags::looping );
        }
        else {
            sHorn2.stop();
        }
        if( TestFlag( warningsignal, 4 ) ) {
            sHorn3.play( sound_flags::exclusive | sound_flags::looping );
        }
        else {
            sHorn3.stop();
        }
    }
}

// the outer noise of the running vehicle, louder with the brakes applied by brakeforceratio
void TDynamicObject::renderRunningNoise( double const brakeforceratio ) {

    auto volume{ 0.0 };
    auto frequency{ 1.0 };

    // szum w czasie jazdy
    if( GetVelocity() > 0.5
#ifdef EU07_SOUND_BOGIESOUNDS
     && false == m_bogiesounds.empty()
#endif
     && ( // compound test whether the vehicle belongs to user-driven consist (as these don't emit outer noise in cab view)
            FreeFlyModeFlag ? true : // in external view all vehicles emit outer noise
            simulation::Train == nullptr ? true : // no player train, e.g. it went through a portal and the view isn't switched yet
            ctOwner == nullptr ? true : // standalone vehicle, can't be part of user-driven train
            ctOwner != simulation::Train->Dynamic()->ctOwner ? true : // confirmed isn't a part of the user-driven train
            Global.CabWindowOpen ? true : // sticking head out we get to hear outer noise
            false ) ) {
#ifdef EU07_SOUND_BOGIESOUNDS
        auto const &bogiesound { m_bogiesounds.front() };
#else
        auto const &bogiesound { m_outernoise };
#endif
        // frequency calculation
        auto const normalizer { (
            true == bogiesound.is_combined() ?
                physics->Vmax() * 0.01f :
                1.f ) };
        frequency =
            bogiesound.m_frequencyoffset
            + bogiesound.m_frequencyfactor * physics->Vel * normalizer;

        // volume calculation
        volume =
            bogiesound.m_amplitudeoffset
            + bogiesound.m_amplitudefactor * physics->Vel;
        if( brakeforceratio > 0.0 ) {
            // hamulce wzmagaja halas
            volume *= 1 + 0.125 * brakeforceratio;
        }
        // scale volume by track quality
        // TODO: track quality and/or environment factors as separate subroutine
        volume *=
            std::lerp(
                0.8, 1.2,
                std::clamp(
                    MyTrack->iQualityFlag / 20.0,
                    0.0, 1.0 ) );
        // for single sample sounds muffle the playback at low speeds
        if( false == bogiesound.is_combined() ) {
            volume *=
                std::lerp(
                    0.0, 1.0,
                    std::clamp(
                        physics->Vel / 40.0,
                        0.0, 1.0 ) );
        }
                        switch( MyTrack->eEnvironment ) {
                    case e_tunnel: {
                        volume *= 1.3;
                        break;
                    }
                    case  e_bridge: {
                        volume *= 1.5;
                        break;
                    }
                    default: {
                        break;
                    }
                }

        if( volume > 0.05 ) {
            // apply calculated parameters to all motor instances
#ifdef EU07_SOUND_BOGIESOUNDS
            for( auto &bogiesound : m_bogiesounds ) {
                bogiesound
                    .pitch( static_cast<float>( frequency ) ) // arbitrary limits to prevent the pitch going out of whack
                    .gain( static_cast<float>( volume ) )
                    .play( sound_flags::exclusive | sound_flags::looping );
            }
#else
            m_outernoise
                .pitch( frequency ) // arbitrary limits to prevent the pitch going out of whack
                .gain( volume )
                .play( sound_flags::exclusive | sound_flags::looping );
#endif
        }
        else {
            // stop all noise instances
#ifdef EU07_SOUND_BOGIESOUNDS
            for( auto &bogiesound : m_bogiesounds ) {
                bogiesound.stop();
            }
#else
            m_outernoise.stop();
#endif
        }
    }
    else {
        // don't play the optional ending sound if the listener switches views
#ifdef EU07_SOUND_BOGIESOUNDS
        for( auto &bogiesound : m_bogiesounds ) {
            bogiesound.stop( false == FreeFlyModeFlag );
        }
#else
        m_outernoise.stop( false == FreeFlyModeFlag );
#endif
    }
}

// the sound of the flat spots on the wheels
void TDynamicObject::renderWheelFlatSound() {

    // flat spot sound
    if( physics->CategoryFlag == 1 ) {
        // trains only
        if( GetVelocity() > 1.0
         && physics->WheelFlat() > 5.0 ) {
            m_wheelflat
                .pitch( static_cast<float>( m_wheelflat.m_frequencyoffset + std::abs( physics->nrot() ) * m_wheelflat.m_frequencyfactor ) )
                .gain( static_cast<float>( m_wheelflat.m_amplitudeoffset + m_wheelflat.m_amplitudefactor * ( ( 1.0 + physics->Vel / physics->Vmax() + std::clamp( physics->WheelFlat() / 60.0, 0.0, 1.0 ) ) / 3.0 ) ) )
                .play( sound_flags::exclusive | sound_flags::looping );
        }
        else {
            m_wheelflat.stop();
        }
    }
}

// the squeal of the wheels in sharp curves and on switches
void TDynamicObject::renderCurveSound() {

    auto volume{ 0.0 };

    // youBy: dzwiek ostrych lukow i ciasnych zwrotek
    if( physics->Vel > 5.0
     && ts.R * ts.R > 1.0
     && std::abs(ts.R) < 15000.0 ) {
        // scale volume with curve radius and vehicle speed
        volume =
            std::abs( physics->AccN() ) // * physics->AccN()
            * std::lerp(
                0.5, 1.0,
                std::clamp(
                    physics->Vel / 40.0,
                    0.0, 1.0 ) )
            * ( MyTrack->eType == tt_Switch && std::abs(ts.R) < 1500.0 ? 100.0 : 1.0 );
    }
    else {
        volume = 0;
    }
    if( volume > 0.05 ) {
        rscurve
            .pitch(
                true == rscurve.is_combined() ?
                    static_cast<float>( physics->Vel * 0.01f ) :
                    rscurve.m_frequencyoffset + rscurve.m_frequencyfactor * 1.f )
            .gain( static_cast<float>( 2.5 * volume ) )
            .play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        rscurve.stop();
    }
}

// the jolt of the vehicle starting to move
void TDynamicObject::renderStartJoltSound() {

    // movement start jolt
    if( false == m_startjoltplayed ) {
        auto const velocity { GetVelocity() };
        if( ( physics->V() > 0.0 ? physics->AccSVBased() > 0.1 : physics->AccSVBased() < 0.1 )
         && velocity > 1.0
         && velocity < 15.0 ) {
            m_startjolt.play( sound_flags::exclusive );
            m_startjoltplayed = true;
        }
    }
}

// the sounds of the pneumatic relay and of the door permit, set in the sound flags of the physics
void TDynamicObject::renderPhysicsEventSounds() {

    // pneumatic relay
    if( TestFlag( physics->SoundFlag(), sound::pneumatic ) ) {
        dsbPneumaticRelay
            .gain(
                true == TestFlag( physics->SoundFlag(), sound::loud ) ?
                    1.0f :
                    0.8f )
            .play();
    }
    // door permit
    if( TestFlag( physics->SoundFlag(), sound::doorpermit ) ) {
        // NOTE: current implementation doesn't discern between permit for left/right side,
        // which may be undesired in weird setups with doors only on one side
        // TBD, TODO: rework into dedicated sound event flag for each door location instance?
        for( auto &door : m_doorsounds ) {
            door.permit_granted.play( sound_flags::exclusive );
        }
    }
}

// the sounds of the buffers, of the couplers stretching and of the couplings attached or detached, and clears their sound flags
void TDynamicObject::renderCouplerSounds() {

    // couplers
    int couplerindex { 0 };
    for( auto &couplersounds : m_couplersounds ) {

        auto &coupler { physics->Couplers[ couplerindex ] };

        if( coupler.sounds == sound::none ) {
            ++couplerindex;
            continue;
        }

        if( true == TestFlag( coupler.sounds, sound::bufferclash ) ) {
            // zderzaki uderzaja o siebie
            if( true == TestFlag( coupler.sounds, sound::loud ) ) {
                // loud clash
                if( false == couplersounds.dsbBufferClamp_loud.empty() ) {
                    // dedicated sound for loud clash
                    couplersounds.dsbBufferClamp_loud
                        .gain( 1.f )
                        .play( sound_flags::exclusive );
                }
                else {
                    // fallback on the standard sound
                    couplersounds.dsbBufferClamp
                        .gain( 1.f )
                        .play( sound_flags::exclusive );
                }
            }
            else {
                // basic clash
                couplersounds.dsbBufferClamp
                    .gain( 1.f )
                    .play( sound_flags::exclusive );
            }
        }

        if( true == TestFlag( coupler.sounds, sound::couplerstretch ) ) {
            // sprzegi sie rozciagaja
            if( true == TestFlag( coupler.sounds, sound::loud ) ) {
                // loud stretch
                if( false == couplersounds.dsbCouplerStretch_loud.empty() ) {
                    // dedicated sound for loud stretch
                    couplersounds.dsbCouplerStretch_loud
                        .gain( 1.f )
                        .play( sound_flags::exclusive );
                }
                else {
                    // fallback on the standard sound
                    couplersounds.dsbCouplerStretch
                        .gain( 1.f )
                        .play( sound_flags::exclusive );
                }
            }
            else {
                // basic clash
                couplersounds.dsbCouplerStretch
                    .gain( 1.f )
                    .play( sound_flags::exclusive );
            }
        }
        // attach/detach sounds
        if( ( coupler.sounds & sound::detach ) == 0 ) {
            // potentially added some couplings
            if( ( coupler.sounds & sound::attachcoupler ) != 0 ) {
                couplersounds.attach_coupler.play();
            }
            if( ( coupler.sounds & sound::attachbrakehose ) != 0 ) {
                couplersounds.attach_brakehose.play();
            }
            if( ( coupler.sounds & sound::attachmainhose ) != 0 ) {
                couplersounds.attach_mainhose.play();
            }
            if( ( coupler.sounds & sound::attachcontrol ) != 0 ) {
                couplersounds.attach_control.play();
            }
            if( ( coupler.sounds & sound::attachgangway ) != 0 ) {
                couplersounds.attach_gangway.play();
            }
            if( ( coupler.sounds & sound::attachheating ) != 0 ) {
                couplersounds.attach_heating.play();
            }
        }
        else {
            // potentially removed some couplings
            if( ( coupler.sounds & sound::attachcoupler ) != 0 ) {
                couplersounds.detach_coupler.play();
            }
            if( ( coupler.sounds & sound::attachbrakehose ) != 0 ) {
                couplersounds.detach_brakehose.play();
            }
            if( ( coupler.sounds & sound::attachmainhose ) != 0 ) {
                couplersounds.detach_mainhose.play();
            }
            if( ( coupler.sounds & sound::attachcontrol ) != 0 ) {
                couplersounds.detach_control.play();
            }
            if( ( coupler.sounds & sound::attachgangway ) != 0 ) {
                couplersounds.detach_gangway.play();
            }
            if( ( coupler.sounds & sound::attachheating ) != 0 ) {
                couplersounds.detach_heating.play();
            }
        }
        if( true == TestFlag( coupler.sounds, sound::attachadapter ) ) {
            couplersounds.dsbAdapterAttach.play();
        }
        if( true == TestFlag( coupler.sounds, sound::removeadapter ) ) {
            couplersounds.dsbAdapterRemove.play();
        }

        ++couplerindex;
        coupler.sounds = 0;
    }
}

// the scraping of the vehicle off the track and the sounds of the special events (derailment), and clears the event flag
void TDynamicObject::renderDerailmentSounds() {

    // physics.derailment new: off the track the vehicle scrapes along the ground until it stops, or until it is put back
    // on the rails (rerail()) while still sliding
    if( physics->OffTrack.active() && false == physics->OffTrack.at_rest() ) {
        if( false == rsDerailment.is_playing() ) {
            rsDerailment.play( sound_flags::exclusive | sound_flags::looping );
        }
        m_offtrackscraping = true;
    }
    else if( std::exchange( m_offtrackscraping, false ) && rsDerailment.is_playing() ) {
        rsDerailment.stop();
    }

// special events
    if( physics->EventFlag() ) {
        // McZapkie: w razie wykolejenia
        if( true == physics->DamageFlag.HasAll(VehicleDamage::derailed) ) {
            rsDerailment.play( sound_flags::exclusive );
        }

        physics->ClearEventFlag();
    }
}

void TDynamicObject::play_mirror_sounds( VehicleSide const Side, mirror_moves::event const Event ) {

    if( Event == mirror_moves::event::none ) { return; }
    // as UpdateMirror(), only the mirrors of the occupied cab move
    if( physics->CabOccupied() == 0 ) { return; }
    auto const cabend { physics->CabOccupied() > 0 ? VehicleEnd::front : VehicleEnd::rear };
    for( auto &mirror : m_mirrorsounds ) {
        if( mirror.placement != Side || mirror.end != cabend ) { continue; }
        auto &sound { Event == mirror_moves::event::unfolding ? mirror.unfold : mirror.fold };
        auto &other { Event == mirror_moves::event::unfolding ? mirror.fold : mirror.unfold };
        other.stop();
        sound.play( sound_flags::exclusive );
    }
}

void
TDynamicObject::powertrain_sounds::position( glm::vec3 const Location ) {

    auto const nullvector { glm::vec3() };
    std::vector<sound_source *> enginesounds = {
        &inverter,
        &motor_relay, &dsbWejscie_na_bezoporow, &motor_parallel, &motor_shuntfield, &rsWentylator,
        &engine, &engine_ignition, &engine_shutdown, &engine_revving, &engine_turbo, &oil_pump, &fuel_pump, &water_pump, &water_heater, &radiator_fan, &radiator_fan_aux,
        &transmission, &rsEngageSlippery, &retarder,
        &genset_engine, &genset_revving, &genset_ignition, &genset_shutdown
    };
    for( auto sound : enginesounds ) {
        if( sound->offset() == nullvector ) {
            sound->offset( Location );
        }
    }
}

void
TDynamicObject::powertrain_sounds::render( physics::Vehicle const &Vehicle, double const Deltatime ) {

    if( Vehicle.Power == 0 ) { return; }

    renderPumpSounds( Vehicle );
    renderIgnitionSounds( Vehicle );
    renderEngineSounds( Vehicle, Deltatime );
    renderTurboSound( Vehicle, Deltatime );
    renderClutchSound( Vehicle );
    renderRetarderSound( Vehicle );
    renderTractionMotorSounds( Vehicle, Deltatime );
    renderMotorBlowerSounds( Vehicle );
    renderInverterSound( Vehicle );
    renderFanSounds( Vehicle );
    renderRelaySounds( Vehicle );
    renderTransmissionSound( Vehicle );
    if( Vehicle.Genset.fitted() ) {
        renderGensetSounds( Vehicle, Deltatime );
    }
}

// the sounds of the genset of a dual-mode vehicle: the starter, the stop, the running engine mixed by its revolutions
// (as engine: of a diesel) and their rise. the sounds of the electric part, the line breaker's too, are as without it
void
TDynamicObject::powertrain_sounds::renderGensetSounds( physics::Vehicle const &Vehicle, double const Deltatime ) {

    auto const &genset { Vehicle.Genset };
    // the starter
    if( genset.is_cranking && false == genset_cranking_last ) {
        genset_shutdown.stop();
        genset_ignition
            .pitch( genset_ignition.m_frequencyoffset + genset_ignition.m_frequencyfactor * 1.f )
            .gain( genset_ignition.m_amplitudeoffset + genset_ignition.m_amplitudefactor * 1.f )
            .play( sound_flags::exclusive );
    }
    genset_cranking_last = genset.is_cranking;
    // stopped (switched off, or out of fuel)
    if( genset_running_last && false == genset.is_active ) {
        genset_ignition.stop();
        genset_shutdown
            .pitch( genset_shutdown.m_frequencyoffset + genset_shutdown.m_frequencyfactor * 1.f )
            .gain( genset_shutdown.m_amplitudeoffset + genset_shutdown.m_amplitudefactor * 1.f )
            .play( sound_flags::exclusive );
    }
    genset_running_last = genset.is_active;

    // the running engine: pitched by the revolutions while it runs and while it coasts down, its volume fading out
    // once it stopped
    auto const normalizer { (
        true == genset_engine.is_combined() ?
            // a combined sound takes its sound point in rpm, 1/100th of it as for engine:
            60.f * 0.01f :
            1.f ) };
    auto const frequency { genset_engine.m_frequencyoffset + genset_engine.m_frequencyfactor * genset.revolutions * normalizer };
    auto const volume { (
        genset.is_active ?
            genset_engine.m_amplitudeoffset + genset_engine.m_amplitudefactor * genset.sound_share() :
            0.0 ) };
    // eased towards the volume it heads for by the time gone, not by the frame, so it fades the same at any frame
    // rate: a quarter of the way in a frame at 60 fps, as 1 - exp( -(1/60) / 0.058 ) is
    genset_volume = std::lerp( genset_volume, volume, 1.0 - std::exp( -Deltatime / 0.058 ) );

    // the revolutions rising, which may take the place of the running engine
    auto revvolume { 0.0 };
    if( genset.is_active ) {
        auto const revolutionsperminute { genset.sound_rpm() };
        if( genset_revs_last != -1.f ) {
            auto const revolutionsdifference { revolutionsperminute - genset_revs_last };
            genset_revs_change = static_cast<float>( std::max( 0.0, genset_revs_change - 2.5 * Deltatime ) );
            if( revolutionsperminute > 1.01 * genset.revolutions_idle * 60.0
             && revolutionsdifference > 1.0 * Deltatime ) {
                genset_revs_change = static_cast<float>( std::clamp( genset_revs_change + 5.0 * Deltatime, 0.0, 1.25 ) );
            }
            revvolume = 0.8 * genset_revs_change;
        }
        genset_revs_last = static_cast<float>( revolutionsperminute );
    }
    else {
        genset_revs_last = -1.f;
        genset_revs_change = 0.f;
    }
    if( revvolume > 0.02 ) {
        genset_revving
            .pitch( static_cast<float>( true == genset_revving.is_combined() ? frequency : genset_revving.m_frequencyoffset + 1.f * genset_revving.m_frequencyfactor ) )
            .gain( static_cast<float>( revvolume ) )
            .play( sound_flags::exclusive );
    }
    else {
        genset_revving.stop();
    }

    if( genset_volume >= 0.05 ) {
        genset_engine
            .pitch( static_cast<float>( frequency ) )
            .gain( static_cast<float>( revvolume > 0.02 && true == genset_revving.is_combined() ? std::max( 0.0, genset_volume - revvolume ) : genset_volume ) )
            .play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        genset_engine.stop();
    }
}

// the sounds of the oil, fuel and water pumps and of the water heater
void
TDynamicObject::powertrain_sounds::renderPumpSounds( physics::Vehicle const &Vehicle ) {

    // oil pump
    if( true == Vehicle.OilPump.is_active ) {
        oil_pump
            .pitch( oil_pump.m_frequencyoffset + oil_pump.m_frequencyfactor * 1.f )
            .gain( oil_pump.m_amplitudeoffset + oil_pump.m_amplitudefactor * 1.f )
            .play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        oil_pump.stop();
    }
    // fuel pump
    if( true == Vehicle.FuelPump.is_active ) {
        fuel_pump
            .pitch( fuel_pump.m_frequencyoffset + fuel_pump.m_frequencyfactor * 1.f )
            .gain( fuel_pump.m_amplitudeoffset + fuel_pump.m_amplitudefactor * 1.f )
            .play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        fuel_pump.stop();
    }
    // water pump
    if( true == Vehicle.WaterPump.is_active ) {
        water_pump
            .pitch( water_pump.m_frequencyoffset + water_pump.m_frequencyfactor * 1.f )
            .gain( water_pump.m_amplitudeoffset + water_pump.m_amplitudefactor * 1.f )
            .play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        water_pump.stop();
    }
    // water heater
    if( true == Vehicle.WaterHeater.is_active ) {
        water_heater
            .pitch( water_heater.m_frequencyoffset + water_heater.m_frequencyfactor * 1.f )
            .gain( water_heater.m_amplitudeoffset + water_heater.m_amplitudefactor * 1.f )
            .play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        water_heater.stop();
    }
}

// the sounds of the engine and the main circuit being switched on or off
void
TDynamicObject::powertrain_sounds::renderIgnitionSounds( physics::Vehicle const &Vehicle ) {

    // engine sounds
    // ignition
    if( engine_state_last != Vehicle.lineBreaker.IsClosed() ) {

        if( true == Vehicle.lineBreaker.IsClosed() ) {
           // TODO: separate engine and main circuit
           // engine activation
            engine_shutdown.stop();
            engine_ignition
                .pitch( engine_ignition.m_frequencyoffset + engine_ignition.m_frequencyfactor * 1.f )
                .gain( engine_ignition.m_amplitudeoffset + engine_ignition.m_amplitudefactor * 1.f )
                .play( sound_flags::exclusive );
            // main circuit activation
            linebreaker_close
                .pitch( linebreaker_close.m_frequencyoffset + linebreaker_close.m_frequencyfactor * 1.f )
                .gain( linebreaker_close.m_amplitudeoffset + linebreaker_close.m_amplitudefactor * 1.f )
                .play();
        }
        else {
            // engine deactivation
            engine_ignition.stop();
            engine_shutdown.pitch( engine_shutdown.m_frequencyoffset + engine_shutdown.m_frequencyfactor * 1.f )
                .gain( engine_shutdown.m_amplitudeoffset + engine_shutdown.m_amplitudefactor * 1.f )
                .play( sound_flags::exclusive );
            // main circuit deactivation
            linebreaker_open
                .pitch( linebreaker_open.m_frequencyoffset + linebreaker_open.m_frequencyfactor * 1.f )
                .gain( linebreaker_open.m_amplitudeoffset + linebreaker_open.m_amplitudefactor * 1.f )
                .play();
        }
        engine_state_last = Vehicle.lineBreaker.IsClosed();
    }
}

// the sounds of the running engine, of its revving and of the fake engine, and the smoothed engine volume
void
TDynamicObject::powertrain_sounds::renderEngineSounds( physics::Vehicle const &Vehicle, double const Deltatime ) {

    double frequency { 1.0 };
    double volume { 0.0 };

    // main engine sound
    if( true == Vehicle.lineBreaker.IsClosed() ) {

        if( std::abs(Vehicle.enrot) > 0.01
            // McZapkie-280503: zeby dla dumb dzialal silnik na jalowych obrotach
         || Vehicle.EngineType == TEngineType::Dumb ) {

            // frequency calculation
            auto const normalizer { (
                true == engine.is_combined() ?
                    // for combined engine sound we calculate sound point in rpm, to make .mmd files setup easier
                    // NOTE: we supply 1/100th of actual value, as the sound module converts does the opposite, converting received (typically) 0-1 values to 0-100 range
                    60.f * 0.01f :
                    // for legacy single-piece sounds the standard frequency calculation is left untouched
                    1.f ) };
            frequency =
                engine.m_frequencyoffset
                + engine.m_frequencyfactor * std::abs( Vehicle.enrot ) * normalizer;

            if( Vehicle.EngineType == TEngineType::Dumb ) {
                frequency -= 0.2 * Vehicle.EnginePower / ( 1 + Vehicle.Power * 1000 );
            }

            // base volume calculation
            switch( Vehicle.EngineType ) {
                // TODO: check calculated values
                case TEngineType::DieselElectric: {

                    volume =
                        engine.m_amplitudeoffset
                        + engine.m_amplitudefactor * (
                            0.25 * ( Vehicle.EnginePower / Vehicle.Power )
                          + 0.75 * Vehicle.EngineRPMRatio() );
                    break;
                }
                case TEngineType::DieselEngine: {
                    if( Vehicle.enrot > 0.0 ) {
                        volume = Vehicle.EnginePower > 0 ? engine.m_amplitudeoffset + engine.m_amplitudefactor * Vehicle.diesel.fill :
					                                       engine.m_amplitudeoffset + engine.m_amplitudefactor * std::fabs(Vehicle.enrot / Vehicle.diesel.maxRevolutions);
                    }
                    break;
                }
                default: {
                    volume =
                        engine.m_amplitudeoffset
                        + engine.m_amplitudefactor * ( Vehicle.EnginePower + std::fabs( Vehicle.enrot ) * 60.0 );
                    break;
                }
            }

            if( engine_volume >= 0.05 ) {

                auto enginerevvolume { 0.f };
                if( Vehicle.EngineType == TEngineType::DieselElectric
                 || Vehicle.EngineType == TEngineType::DieselEngine ) {
                    // diesel engine revolutions increase; it can potentially decrease volume of base engine sound
                    if( engine_revs_last != -1.f ) {
                        // calculate potential recent increase of engine revolutions
                        auto const revolutionsperminute { Vehicle.enrot * 60 };
                        auto const revolutionsdifference { revolutionsperminute - engine_revs_last };
                        auto const idlerevolutionsthreshold { 1.01 * Vehicle.EngineIdleRPM() };
                        engine_revs_change = static_cast<float>( std::max( 0.0, engine_revs_change - 2.5 * Deltatime ) );
                        if( revolutionsperminute > idlerevolutionsthreshold
                         && revolutionsdifference > 1.0 * Deltatime ) {
                            engine_revs_change = static_cast<float>( std::clamp( engine_revs_change + 5.0 * Deltatime, 0.0, 1.25 ) );
                        }
                        enginerevvolume = static_cast<float>( 0.8 * engine_revs_change );
                    }
                    engine_revs_last = static_cast<float>( Vehicle.enrot * 60 );

                    auto const enginerevfrequency { (
                        true == engine_revving.is_combined() ?
                            // if the sound contains multiple samples we reuse rpm-based calculation from the engine
                            frequency :
                            engine_revving.m_frequencyoffset + 1.f * engine_revving.m_frequencyfactor ) };

                    if( enginerevvolume > 0.02 ) {
                        engine_revving
                            .pitch( static_cast<float>( enginerevfrequency ) )
                            .gain( enginerevvolume )
                            .play( sound_flags::exclusive );
                    }
                    else {
                        engine_revving.stop();
                    }
                } // diesel engines

                // multi-part revving sound pieces replace base engine sound, single revving simply gets mixed with the base
                auto const enginevolume { (
                    enginerevvolume > 0.02 && true == engine_revving.is_combined() ?
                        std::max( 0.0, engine_volume - enginerevvolume ) :
                        engine_volume ) };
                engine
                    .pitch( static_cast<float>( frequency ) )
                    .gain( static_cast<float>( enginevolume ) )
                    .play( sound_flags::exclusive | sound_flags::looping );
            } // enginevolume > 0.05
        }
        else {
            engine.stop();
        }
    }

	if (Vehicle.lineBreaker.IsClosed()) {
		float power = static_cast<float>( std::clamp(Vehicle.inductionMotor.forceShare, 0.0, 1.0) );

		fake_engine
		        .pitch(fake_engine.m_frequencyoffset + power * fake_engine.m_frequencyfactor)
		        .gain(fake_engine.m_amplitudeoffset + power * fake_engine.m_amplitudefactor)
		        .play(sound_flags::exclusive | sound_flags::looping);
	}
	else {
		fake_engine.stop();
	}

    engine_volume = std::lerp( engine_volume, volume, 0.25 );
    if( engine_volume < 0.05 ) {
        engine.stop();
    }
}

// the sound of the turbocharger
void
TDynamicObject::powertrain_sounds::renderTurboSound( physics::Vehicle const &Vehicle, double const Deltatime ) {

    double volume { 0.0 };

    // youBy - przenioslem, bo diesel tez moze miec turbo
    if( Vehicle.TurboTest > 0 ) {
        // udawanie turbo:
		auto const pitch_diesel{Vehicle.EngineType == TEngineType::DieselEngine || Vehicle.EngineType == TEngineType::DieselElectric ? Vehicle.enrot / Vehicle.diesel.maxRevolutions * Vehicle.diesel.fill : 1};
        auto const goalpitch { std::max( 0.025, ( pitch_diesel + engine_turbo.m_frequencyoffset ) * engine_turbo.m_frequencyfactor ) };
        auto const goalvolume { (
            Vehicle.MainCtrlPos() >= Vehicle.TurboTest && Vehicle.enrot > 0.1 ?
                std::max( 0.0, ( engine_turbo_pitch + engine_turbo.m_amplitudeoffset ) * engine_turbo.m_amplitudefactor ) :
                0.0 ) };
        auto const currentvolume { engine_turbo.gain() };
        auto const changerate { 0.4 * Deltatime };

        engine_turbo_pitch = engine_turbo_pitch > goalpitch ? std::max(goalpitch, engine_turbo_pitch - changerate * 0.5) : std::min(goalpitch, engine_turbo_pitch + changerate);

        volume = currentvolume > goalvolume ? std::max(goalvolume, currentvolume - changerate) : std::min(goalvolume, currentvolume + changerate);

        engine_turbo
            .pitch( static_cast<float>( 0.4 + engine_turbo_pitch * 0.4 ) )
            .gain( static_cast<float>( volume ) );

        if( volume > 0.05 ) {
            engine_turbo.play( sound_flags::exclusive | sound_flags::looping );
        }
        else {
            engine_turbo.stop();
        }
    }
}

// the sound of the slipping clutch
void
TDynamicObject::powertrain_sounds::renderClutchSound( physics::Vehicle const &Vehicle ) {

    double frequency { 1.0 };
    double volume { 0.0 };

    if( Vehicle.diesel.clutchPressure > 0.1 ) {
        if( std::abs( Vehicle.diesel.clutchSlip ) > 0.2 ) {
            frequency = rsEngageSlippery.m_frequencyoffset + rsEngageSlippery.m_frequencyfactor * std::fabs( Vehicle.diesel.clutchSlip );
            volume = rsEngageSlippery.m_amplitudeoffset + rsEngageSlippery.m_amplitudefactor * Vehicle.diesel.clutchPressure;
        }
        else {
            frequency = 1.f;
            volume = Vehicle.diesel.clutchPressure > 0.2 ? rsEngageSlippery.m_amplitudeoffset + 0.2 * rsEngageSlippery.m_amplitudefactor * (Vehicle.enrot / Vehicle.nmax) : 0.f;
        }

        rsEngageSlippery
            .pitch( static_cast<float>( frequency ) )
            .gain( static_cast<float>( volume ) )
            .play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        rsEngageSlippery.stop();
    }
}

// the sound of the retarder
void
TDynamicObject::powertrain_sounds::renderRetarderSound( physics::Vehicle const &Vehicle ) {

	if (Vehicle.retarder.present) {
		float speed = static_cast<float>( std::abs(Vehicle.retarder.revolutions) );

		retarder
			.pitch(retarder.m_frequencyoffset + speed * retarder.m_frequencyfactor)
			.gain( static_cast<float>( retarder.m_amplitudeoffset + Vehicle.retarder.fill * retarder.m_amplitudefactor ) );

		if (retarder.gain() > 0.01 && speed > 1 && Vehicle.retarder.clutchActive) {
			retarder.play(sound_flags::exclusive | sound_flags::looping);
		}
		else {
			retarder.stop();
		}
	}
}

// the sounds of the traction motors, the generic ones and the inverter-specific ones
void
TDynamicObject::powertrain_sounds::renderTractionMotorSounds( physics::Vehicle const &Vehicle, double const Deltatime ) {

    double frequency { 1.0 };
    double volume { 0.0 };

    // motor sounds
    volume = 0.0;
    // generic traction motor sounds
    if( false == motors.empty() ) {

        if( std::abs( Vehicle.nrot() ) > 0.01 ) {

            auto const &motor { motors.front() };
            // frequency calculation
            auto normalizer { 1.f };
            if( true == motor.is_combined() ) {
                // for combined motor sound we calculate sound point in rpm, to make .mmd files setup easier
                // NOTE: we supply 1/100th of actual value, as the sound module converts does the opposite, converting received (typically) 0-1 values to 0-100 range
                normalizer = 60.f * 0.01f;
            }
            auto const motorrevolutions { std::abs( Vehicle.nrot() ) * Vehicle.Transmision.Ratio };
            frequency =
                motor.m_frequencyoffset
                + motor.m_frequencyfactor * motorrevolutions * normalizer;

            // base volume calculation
            switch( Vehicle.EngineType ) {
                case TEngineType::ElectricInductionMotor: {
                    volume =
                        motor.m_amplitudeoffset
                        + motor.m_amplitudefactor * ( Vehicle.EnginePower + motorrevolutions * 2 );
                    break;
                }
                case TEngineType::ElectricSeriesMotor: {
                    volume =
                        motor.m_amplitudeoffset
                        + motor.m_amplitudefactor * ( Vehicle.EnginePower + motorrevolutions * 60.0 );
                    break;
                }
                default: {
                    volume =
                        motor.m_amplitudeoffset
                        + motor.m_amplitudefactor * motorrevolutions * 60.0;
                    break;
                }
            }

            if( Vehicle.EngineType == TEngineType::ElectricSeriesMotor ) {
                // volume variation
                if( volume < 1.0
                    && Vehicle.EnginePower < 100 ) {

                    auto const volumevariation { LocalRandom( 100 ) * Vehicle.enrot / ( 1 + Vehicle.nmax ) };
                    if( volumevariation < 2 ) {
                        volume += volumevariation / 200;
                    }
                }

                if( Vehicle.brakes.electrodynamic.on
                    && Vehicle.EnginePower > 0.1 ) {
                    // Szociu - 29012012 - jeżeli uruchomiony jest hamulec elektrodynamiczny, odtwarzany jest dźwięk silnika
                    volume += 0.8;
                }
            }
            // scale motor volume based on whether they're active
            motor_momentum =
                static_cast<float>( std::clamp(
                    motor_momentum
                    - 1.0 * Deltatime // smooth out decay
                    + std::abs( Vehicle.Mm() ) / 60.0 * Deltatime,
                    0.0, 1.25 ) );
            volume *= std::max( 0.25f, motor_momentum );
            motor_volume = std::lerp( motor_volume, volume, 0.25 );
            if( motor_volume >= 0.05 ) {
                // apply calculated parameters to all motor instances
                for( auto &motor : motors ) {
                    motor
                        .pitch( static_cast<float>( frequency ) )
                        .gain( static_cast<float>( motor_volume ) )
                        .play( sound_flags::exclusive | sound_flags::looping );
                }
            }
            else {
                // stop all motor instances
                for( auto &motor : motors ) {
                    motor.stop();
                }
            }
        }
        else {
            // stop all motor instances
            motor_volume = 0.0;
            for( auto &motor : motors ) {
                motor.stop();
            }
        }
    }
    // inverter-specific traction motor sounds
    if( false == acmotors.empty() ) {

        if( Vehicle.EngineType == TEngineType::ElectricInductionMotor ) {
            if( Vehicle.inductionMotor.inverterFrequency > 0.001 ) {

                for( auto &motor : acmotors ) {
                    motor
                        .pitch( static_cast<float>( motor.m_frequencyoffset + motor.m_frequencyfactor * Vehicle.inductionMotor.inverterFrequency ) )
                        .gain( static_cast<float>( motor.m_amplitudeoffset + motor.m_amplitudefactor * std::sqrt( std::abs( Vehicle.inductionMotor.forceShare ) ) ) )
                        .play( sound_flags::exclusive | sound_flags::looping );
                }
            }
            else {
                for( auto &motor : acmotors ) {
                    motor.stop();
                }
            }
        }
    }
}

// the sounds of the motor blowers, each matched with the blower at its end of the vehicle
void
TDynamicObject::powertrain_sounds::renderMotorBlowerSounds( physics::Vehicle const &Vehicle ) {

    // motor blowers
    if( false == motorblowers.empty() ) {
        for( auto &blowersound : motorblowers ) {
            // match the motor blower and the sound source based on whether they're located in the front or the back of the vehicle
            auto const &blower { Vehicle.MotorBlowers[ ( blowersound.offset().z > 0 ? VehicleEnd::front : VehicleEnd::rear ) ] };
            // TODO: for the sounds with provided bookends invoke stop() when the stop is triggered and revolutions start dropping, instead of after full stop
            if( blower.revolutions > 1 ) {
                // NOTE: for motorblowers with fixed speed if the sound has defined bookends we skip revolutions-based part of frequency/volume adjustments
                auto const revolutionmodifier { blower.speed < 0.f && blowersound.has_bookends() ? 1.f : blower.revolutions };
                blowersound
                    .pitch(
                        true == blowersound.is_combined() ?
                            blower.revolutions * 0.01f :
                            blowersound.m_frequencyoffset + blowersound.m_frequencyfactor * revolutionmodifier )
                    .gain( blowersound.m_amplitudeoffset + blowersound.m_amplitudefactor * revolutionmodifier )
                    .play( sound_flags::exclusive | sound_flags::looping );
            }
            else {
                blowersound.stop();
            }
        }
    }
}

// the sound of the inverter
void
TDynamicObject::powertrain_sounds::renderInverterSound( physics::Vehicle const &Vehicle ) {

    double volume { 0.0 };

    // inverter sounds
    if( Vehicle.EngineType == TEngineType::ElectricInductionMotor ) {
        if( Vehicle.inductionMotor.inverterFrequency > 0.001 ) {

            volume = inverter.m_amplitudeoffset + inverter.m_amplitudefactor * std::sqrt( std::abs( Vehicle.inductionMotor.forceShare) );

            inverter
                .pitch( static_cast<float>( inverter.m_frequencyoffset + inverter.m_frequencyfactor * Vehicle.inductionMotor.inverterFrequency ) )
                .gain( static_cast<float>( volume ) )
                .play( sound_flags::exclusive | sound_flags::looping );
        }
        else {
            inverter.stop();
        }
    }
}

// the sounds of the ventilator and of the radiator fans
void
TDynamicObject::powertrain_sounds::renderFanSounds( physics::Vehicle const &Vehicle ) {

    // ventillator sounds
    if( Vehicle.RventRot > 0.1 ) {

        rsWentylator
            .pitch( static_cast<float>( rsWentylator.m_frequencyoffset + rsWentylator.m_frequencyfactor * Vehicle.RventRot ) )
            .gain( static_cast<float>( rsWentylator.m_amplitudeoffset + rsWentylator.m_amplitudefactor * Vehicle.RventRot ) )
            .play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        // ...otherwise shut down the sound
        rsWentylator.stop();
    }
    // radiator fan sounds
    if( Vehicle.EngineType == TEngineType::DieselEngine
     || Vehicle.EngineType == TEngineType::DieselElectric ) {

        if( Vehicle.diesel.heat.rpmw > 0.1 ) {
            // NOTE: fan speed tends to max out at ~100 rpm; by default we try to get pitch range of 0.5-1.5 and volume range of 0.5-1.0
            radiator_fan
                .pitch( static_cast<float>( 0.5 + radiator_fan.m_frequencyoffset + radiator_fan.m_frequencyfactor * Vehicle.diesel.heat.rpmw * 0.01 ) )
                .gain( static_cast<float>( 0.5 + radiator_fan.m_amplitudeoffset + 0.5 * radiator_fan.m_amplitudefactor * Vehicle.diesel.heat.rpmw * 0.01 ) )
                .play( sound_flags::exclusive | sound_flags::looping );
        }
        else {
            // ...otherwise shut down the sound
            radiator_fan.stop();
        }

        if( Vehicle.diesel.heat.rpmw2 > 0.1 ) {
            // NOTE: fan speed tends to max out at ~100 rpm; by default we try to get pitch range of 0.5-1.5 and volume range of 0.5-1.0
            radiator_fan_aux
                .pitch( static_cast<float>( 0.5 + radiator_fan_aux.m_frequencyoffset + radiator_fan_aux.m_frequencyfactor * Vehicle.diesel.heat.rpmw2 * 0.01 ) )
                .gain( static_cast<float>( 0.5 + radiator_fan_aux.m_amplitudeoffset + 0.5 * radiator_fan_aux.m_amplitudefactor * Vehicle.diesel.heat.rpmw2 * 0.01 ) )
                .play( sound_flags::exclusive | sound_flags::looping );
        }
        else {
            // ...otherwise shut down the sound
            radiator_fan_aux.stop();
        }
    }
}

// the sounds of the relays, set in the sound flags of the vehicle
void
TDynamicObject::powertrain_sounds::renderRelaySounds( physics::Vehicle const &Vehicle ) {

    // relay sounds
    auto const soundflags { Vehicle.SoundFlag() };
    if( TestFlag( soundflags, sound::relay ) ) {
        // przekaznik - gdy bezpiecznik, automatyczny rozruch itp
        if( true == TestFlag( soundflags, sound::shuntfield ) ) {
            // shunt field
            motor_shuntfield
                .pitch(
                    true == motor_shuntfield.is_combined() ?
                        static_cast<float>( Vehicle.ScndCtrlActualPos ) * 0.01f :
                        motor_shuntfield.m_frequencyoffset + motor_shuntfield.m_frequencyfactor * 1.f )
                .gain(
                    motor_shuntfield.m_amplitudeoffset + (
                        true == TestFlag( soundflags, sound::loud ) ?
                            1.0f :
                            0.8f )
                        * motor_shuntfield.m_amplitudefactor )
                .play();
        }
        else if( true == TestFlag( soundflags, sound::parallel ) ) {
            // parallel mode
            if( TestFlag( soundflags, sound::loud ) ) {
                dsbWejscie_na_bezoporow.play();
            }
            else {
                motor_parallel.play();
            }
        }
        else {
            // series mode
            motor_relay
                .pitch(
                    true == motor_relay.is_combined() ?
                        static_cast<float>( Vehicle.MainCtrlActualPos ) * 0.01f :
                        motor_relay.m_frequencyoffset + motor_relay.m_frequencyfactor * 1.f )
                .gain(
                    motor_relay.m_amplitudeoffset + (
                        true == TestFlag( soundflags, sound::loud ) ?
                            1.0f :
                            0.8f )
                        * motor_relay.m_amplitudefactor )
                .play();
        }
    }
}

// the sound of the transmission
void
TDynamicObject::powertrain_sounds::renderTransmissionSound( physics::Vehicle const &Vehicle ) {

    if( Vehicle.Vel > 0.1 ) {
        transmission
            .pitch( static_cast<float>( transmission.m_frequencyoffset + transmission.m_frequencyfactor * Vehicle.Vel ) )
            .gain( static_cast<float>( transmission.m_amplitudeoffset + transmission.m_amplitudefactor * Vehicle.Vel ) )
            .play( sound_flags::exclusive | sound_flags::looping );
    }
    else {
        transmission.stop();
    }
}
