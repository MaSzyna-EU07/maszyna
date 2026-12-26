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
#include "vehicle/ai/internal.h"

#include <algorithm>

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

// looks whether to change the source of the traction, and does it
void TController::control_genset( ai_power::stall const Stall ) {

    if( false == aiControlled || false == mvControlling->Genset.fitted() ) {
        // a player at the controls, whose genset it is from here on, or the driver went over to a vehicle without one
        m_gensettakeover.Restore( false );
        m_gensettakeover.SetHeatingOff( false );
        return;
    }

    using enum ai_power::stall;
    auto state { genset_takeover::vehicle_state( *mvControlling, *pantographUnit ) };
    state.standing = occupied->Vel < EU07_AI_NOMOVEMENT;
    // where the pantographs have to stay down there's no voltage to wait for either
    state.stalled = Stall == no_wire || Stall == no_voltage || ( Stall == waiting && state.standing && ( fOverhead2 > 0.0 || iOverheadDown != 0 ) );
    state.wire = m_gensettakeover.HasTaken() && state.standing && is_wire_overhead();

    switch( m_gensettakeover.Look( state, ElapsedTime ) ) {
        using enum genset_takeover::Step;
        case to_genset: { switch_traction_source( true ); break; }
        case to_catenary: { switch_traction_source( false ); break; }
        case none: { break; }
    }
    control_heating_on_genset();
}

// the heating of a long train may take all the genset gives: the driver switches it off to go on, and on again once the
// vehicle is back on the catenary
void TController::control_heating_on_genset() {

    if( mvControlling->trainHeating.IsAllowed() && genset_takeover::heating_leaves_nothing( *mvControlling ) ) {
        cue_action( driver_hint::consistheatingoff );
        m_gensettakeover.SetHeatingOff( true );
        WriteLog( "AI [" + pVehicle->asName + "]: the heating takes all the power of the genset, it's switched off" );
    }
    else if( m_gensettakeover.HeatingOff() && false == mvControlling->GensetSelected() ) {
        cue_action( driver_hint::consistheatingon );
        m_gensettakeover.SetHeatingOff( false );
    }
}

// opens the line breaker, moves the traction selector, and starts or stops the genset. a selector which doesn't move, as the
// line breaker of the vehicle is still closed, is tried again at the next look
void TController::switch_traction_source( bool const Genset ) {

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
    WriteLog( "AI [" + pVehicle->asName + "]: " + ( Genset ? "no voltage from the wire, it goes on with the genset" : "it goes back from the genset to the catenary" ) );
}

// running on the genset the driver has taken: the pantographs down, or up to try the wire over the standing vehicle
void TController::control_pantographs_on_genset() {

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
