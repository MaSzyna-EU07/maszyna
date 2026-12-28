/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the driver of a dual-mode vehicle (eu07/maszyna#536) changing between the overhead wire and its genset. when to do it is
// worked out in vehicle/gensettakeover.h, here is what the driver looks at and what it does

#include "stdafx.h"
#include "vehicle/Driver.h"
#include "physics/vehicle.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "vehicle/DynObj.h"
#include "vehicle/aiwire.h"
#include "vehicle/multipletraction.h"
#include "vehicle/ai/internal.h"

#include <algorithm>
#include <format>

namespace {

// how high over its base a pantograph reaches for the wire, more than any does [m]
constexpr double pantographReach { 3.5 };

} // namespace

// whether there's a wire over one of the pantographs, up or down, which they may be raised to here
bool TController::is_wire_overhead() const {

    if( fOverhead2 > 0.0 || iOverheadDown != 0 || simulation::Region == nullptr ) { return false; }

    auto const *carrier { pVehicle->FindPantographCarrier() };
    if( carrier == nullptr || carrier->physics != pantographUnit ) { return false; }

    for( auto index { 0 }; index < carrier->iAnimType[ ANIM_PANTS ]; ++index ) {
        auto const *pantograph { carrier->pants[ index ].fParamPants };
        auto const place { ai_wire::place_on_vehicle( carrier->GetPosition(), carrier->VectorFront(), carrier->VectorUp(), carrier->VectorLeft(), pantograph->vPos ) };
        if( simulation::Region->wire_over( place.base, place.front, pantograph->fWidth, 0.0, pantographReach ) ) {
            return true;
        }
    }
    return false;
}

// the voltage the traction has [V], as the AI sees it: of the wire, and where it may take the genset, of the genset with the
// traction selector there
double TController::traction_voltage() const {

    return mvControlling->AIHintGensetTakeover() ?
        mvControlling->TractionSupplyVoltage() :
        std::max( mvControlling->GetTrainsetHighVoltage(), mvControlling->pantographCircuit.SupplyVoltage() );
}

// and the least it needs [V]
double TController::traction_min_voltage() const {

    return mvControlling->AIHintGensetTakeover() ?
        mvControlling->TractionSupplyMinVoltage() :
        mvControlling->EnginePowerSource.CollectorParameters.MinV;
}

bool TController::runsOnGenset() const {

    return mvControlling->AIHintGensetTakeover() && mvControlling->GensetSelected();
}

// looks whether to change the source of the traction, and does it
void TController::control_genset( ai_power::stall const Stall ) {

    if( false == aiControlled || false == mvControlling->AIHintGensetTakeover() ) {
        // a player at the controls, or a vehicle whose genset isn't for the AI to take
        auto const heatingwasoff { m_gensettakeover.HeatingOff() };
        m_gensettakeover.Leave( mvControlling->GensetSelected() );
        if( heatingwasoff && false == m_gensettakeover.HeatingOff() ) {
            // off the genset: the coaches the AI has left cold are heated again, no switch of the player's reaches them
            control_train_heating();
        }
        return;
    }

    using enum ai_power::stall;
    auto state { genset_takeover::vehicle_state( *mvControlling, *pantographUnit ) };
    state.standing = occupied->Vel < EU07_AI_NOMOVEMENT;
    // where the pantographs have to stay down there's no voltage to wait for either
    state.stalled = Stall == no_wire || Stall == no_voltage || ( Stall == waiting && state.standing && ( fOverhead2 > 0.0 || iOverheadDown != 0 ) );
    // there the vehicle would coast on the catenary, and on the genset it keeps its power
    state.coasting = runsWithoutCurrent();
    state.wire = m_gensettakeover.HasTaken() && state.standing && is_wire_overhead();

    switch( m_gensettakeover.Look( state, ElapsedTime ) ) {
        using enum genset_takeover::Step;
        case to_genset: { switch_traction_source( true, "no voltage from the wire" ); break; }
        case start: {
            WriteLog( std::format( "AI [{}]: the genset selected isn't running, it's started", pVehicle->asName ) );
            mvControlling->GensetSwitch( true );
            break;
        }
        case to_catenary: { switch_traction_source( false, state.runnable ? "the wire has voltage" : "the genset can't run the train" ); break; }
        case none: { break; }
    }
    control_heating_on_genset();
}

// the heating of a long train may take most of what the genset gives: the driver switches it off to go on, and on again once
// the vehicle is back on the catenary
void TController::control_heating_on_genset() {

    auto const heating { train_heating_power() };
    if( false == m_gensettakeover.HeatingOff() && genset_takeover::heating_takes_too_much( *mvControlling, heating ) ) {
        WriteLog( std::format( "AI [{}]: the heating takes {:.0f} kW of the {:.0f} kW of the genset, it's switched off", pVehicle->asName, genset_takeover::heating_on_genset( *mvControlling, heating ), mvControlling->Genset.power ) );
        m_gensettakeover.SetHeatingOff( true );
        control_train_heating();
    }
    else if( m_gensettakeover.HeatingOff() && false == mvControlling->GensetSelected() ) {
        WriteLog( std::format( "AI [{}]: off the genset, the heating is switched on again", pVehicle->asName ) );
        m_gensettakeover.SetHeatingOff( false );
        control_train_heating();
    }
}

// the heating switched on in the train [kW]
double TController::train_heating_power() const {

    auto power { 0.0 };
    for( auto const *vehicle { pVehicles[ VehicleEnd::front ] }; vehicle != nullptr; vehicle = vehicle->Next() ) {
        auto const &heating { vehicle->physics->trainHeating };
        power += heating.IsOn() ? heating.config.power : 0.0;
    }
    return power;
}

// the heating of the coaches and of the engine by what CheckVehicles() goes by, without waiting for it to look at the train
void TController::control_train_heating() {

    auto hasheaters { false };
    auto isheatingcoupled { false };
    for( auto *vehicle { pVehicles[ VehicleEnd::front ] }; vehicle != nullptr; vehicle = vehicle->Next() ) {
        if( vehicle == pVehicle || vehicle->is_connected( pVehicle, Coupling::control ) || vehicle->physics->trainHeating.config.power <= 0 ) { continue; }
        vehicle->physics->trainHeating.Allow( false == m_gensettakeover.HeatingOff() );
        hasheaters = true;
        isheatingcoupled = isheatingcoupled || vehicle->is_connected( pVehicle, Coupling::heating );
    }
    switch_engine_heating( hasheaters, isheatingcoupled );
}

// opens the line breaker, moves the traction selector, and starts or stops the genset. a selector which doesn't move, as the
// line breaker of the vehicle is still closed, is tried again at the next look
void TController::switch_traction_source( bool const Genset, std::string_view const Reason ) {

    using enum physics::Vehicle::traction_mode;
    cue_action( driver_hint::mastercontrollersetzerospeed );
    cue_action( driver_hint::linebreakeropen );
    mvControlling->TractionModeSwitch( Genset ? genset : catenary );
    if( mvControlling->GensetSelected() != Genset ) { return; }

    mvControlling->GensetSwitch( Genset );
    if( Genset ) {
        m_gensettakeover.Took();
    }
    else {
        m_gensettakeover.GaveBack();
    }
    WriteLog( std::format( "AI [{}]: {}, it goes {}", pVehicle->asName, Reason, Genset ? "on with the genset" : "back from the genset to the catenary" ) );
}

// running on the genset the driver has taken: the pantographs down, or up to try the wire over the standing vehicle
void TController::control_pantographs_on_genset() {

    // a player who has taken over may well raise them, to go back to the wire
    if( false == aiControlled ) { return; }

    using enum driver_hint;
    if( m_gensettakeover.KeepsPantographsDown() ) {
        if( pantographUnit->pantographs[ VehicleEnd::front ].is_active ) {
            cue_action( frontpantographvalveoff );
        }
        if( pantographUnit->pantographs[ VehicleEnd::rear ].is_active ) {
            cue_action( rearpantographvalveoff );
        }
        return;
    }
    cue_action( pantographsvalveon );
    cue_action( frontpantographvalveon, iDirection >= 0 ? 5 : 0 );
    cue_action( rearpantographvalveon, iDirection >= 0 ? 0 : 5 );
}
