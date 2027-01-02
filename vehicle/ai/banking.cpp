/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the driver of a bank engine: the order Bank in a train another driver leads (eu07/maszyna#49)

#include "stdafx.h"
#include "vehicle/Driver.h"

#include "utilities/Logs.h"
#include "vehicle/DynObj.h"
#include "vehicle/ai/internal.h"
#include "vehicle/banking.h"

#include <algorithm>
#include <cmath>
#include <glm/glm.hpp>

namespace {

// the vehicle with the physics given, among those coupled to Vehicle and itself
TDynamicObject *coupled_vehicle( TDynamicObject &Vehicle, physics::Vehicle const *Physics )
{
    for( auto const end : { 0, 1 } ) {
        auto direction{ end };
        for( auto *vehicle{ &Vehicle }; vehicle != nullptr; vehicle = vehicle->Neighbour( direction ) ) {
            if( vehicle->physics == Physics ) { return vehicle; }
        }
    }
    return nullptr;
}

// uncouples the whole engine Vehicle belongs to from its train. false when it's still coupled
bool uncouple_engine( TDynamicObject &Vehicle )
{
    // one inside the train can't come off it
    auto const end{ banking::train_end( *Vehicle.physics ) };
    if( false == end.has_value() ) { return false; }
    auto *section{ coupled_vehicle( Vehicle, end->vehicle ) };
    return section != nullptr && section->Dettach( NumberOf( end->end ) ) == 0;
}

} // namespace

// the order Bank is being carried out, or is what comes after getting the engine ready and coupling it to the train
bool TController::has_bank_order() const {
    using enum DriverOrder;

    for( auto index{ static_cast<std::size_t>( std::max( 0, OrderPos ) ) }; index < OrderList.size(); ++index ) {
        if( OrderList[ index ] == bank ) { return true; }
        if( OrderList[ index ] != prepareEngine && OrderList[ index ] != connect ) { return false; }
    }
    return false;
}

// this driver leaves the train to Leader and works the power controller alone from now on
void TController::begin_banking() {

    primary( false );
    if( false == aiControlled ) {
        // the player in the bank engine works it himself, only the train isn't his
        banks = false;
        return;
    }
    ZeroLocalBrake();
    occupied->BrakeLevelSet( occupied->brakes.driverValve->GetPos( bh_NP ) ); // the brake valve cut out
    BrakeLevelSet( occupied->brakes.HandlePosition() );
    if( false == banks ) {
        banks = true;
        WriteLog( "Bank engine [" + occupied->Name + "]: helps the train of another driver" );
    }
}

// the driver who leads the train, or nobody
TController *TController::bank_leader() const {

    // from the bank engine on, as the train is now: its vehicles may have been uncoupled since the last CheckVehicles()
    for( auto const end : { 0, 1 } ) {
        auto direction{ end };
        for( auto *vehicle{ pVehicle->Neighbour( direction ) }; vehicle != nullptr; vehicle = vehicle->Neighbour( direction ) ) {
            if( vehicle->Mechanik != nullptr && vehicle->Mechanik->primary() ) {
                return vehicle->Mechanik;
            }
        }
    }
    return nullptr;
}

// the direction which takes the bank engine the way the train of Leader goes, 0 while that has none
int TController::bank_direction( TController const &Leader ) const {

    if( Leader.occupied->DirAbsolute == 0 ) { return 0; }
    auto const ahead{ Leader.pVehicle->VectorFront() * static_cast<double>( Leader.occupied->DirAbsolute ) };
    return glm::dot( ahead, pVehicle->VectorFront() ) >= 0.0 ? 1 : -1;
}

void TController::update_banking( double const Timedelta ) {

    if( false == aiControlled || false == simulation::is_ready ) { return; }
    update_timers( Timedelta );
    update_logs( Timedelta );
    if( iEngineActive ) {
        // the one of coming up to the train to couple is left from before, ten looks a second: the controller went that much faster
        // than the camshaft after it, and the current came too high for the overload relay once that caught up
        ReactionTime = EasyReactionTime;
    }
    auto const reactiontime{ std::min( ReactionTime, 2.0 ) };
    if( LastReactionTime < reactiontime ) { return; }
    LastReactionTime -= reactiontime;
    update_hints();

    auto const *leader{ bank_leader() };
    if( leader == nullptr || ( false == has_bank_order() && occupied->Vel < EU07_AI_NOMOVEMENT ) ) {
        // let go of the train, or told to do something else, once the train stands
        end_banking();
        return;
    }
    if( OrderCurrentGet() == DriverOrder::connect ) {
        UpdateConnect(); // coupled a moment ago, what is left of it
    }
    CheckVehicles(); // the train may have changed at its other end
    determine_consist_state();
    control_security_system( reactiontime );
    if( auto const direction{ bank_direction( *leader ) };
        direction != 0 && occupied->Vel < EU07_AI_NOMOVEMENT ) {
        iDirection = direction;
    }
    handle_engine();
    if( iEngineActive ) {
        control_wheelslip();
        control_pantographs();
        // as for a driver who leads, before the power: a relay open is reset with the controller at zero
        control_relays();
        control_motor_connectors();
        control_motor_current();
        control_overspeed_relay();
        bank_power( *leader );
    }
    SetTimeControllers();
}

// the power controller of the bank engine
void TController::bank_power( TController const &Leader ) {

    using enum banking::action;
    using enum driver_hint;

    banking::view view;
    view.velocity = occupied->Vel;
    view.limit = min_speed( Leader.VelDesired, fVelMax );
    VelDesired = view.limit; // the steps of the controller go by it
    // the force on the wheels tells it of an ai and a human leader alike, whatever the kind of the power controller
    view.leader_pulls = banking::leader_pulls( Leader.mvControlling->Ft(), Leader.mvControlling->V() );
    view.cylinder = occupied->brakes.cylinderPressure;
    view.pipe_drop = std::max( 0.0, occupied->brakes.driverValve->GetRP() - occupied->brakePipe.Pressure() );
    // an engine of several sections pushes with the one next to the train, which needn't be the one of the driver
    if( auto const end{ banking::train_end( *occupied ) };
        end.has_value() && end->vehicle->Couplers[ end->end ].CouplingFlag.HasAny( Coupling::brakeHose ) ) {
        auto const &coupler{ end->vehicle->Couplers[ end->end ] };
        view.push = ( end->end == VehicleEnd::front ? -1.0 : 1.0 ) * coupler.CForce;
        view.push_allowed = banking::allowed_push(
            fMass, -fAccGravity, banking::engine_power( *mvControlling ), banking::engine_power( *Leader.mvControlling ), coupler.FmaxB );
    }
    // the reverser set against the train, told to come off, no brake pipe to follow the leader by, or nothing to push
    if( auto const direction{ bank_direction( Leader ) };
        direction == 0 || direction != occupied->DirAbsolute || view.push_allowed <= 0.0 || false == has_bank_order() || true == occupied->RadioStopFlag() ) {
        cue_action( mastercontrollersetzerospeed );
        return;
    }
    if( true == mvControlling->SlippingWheels() ) { return; } // control_wheelslip() deals with it
    if( IsAnyMotorOverloadRelayOpen || IsAnyGroundRelayOpen ) { return; } // and control_relays() with these

    auto const action{ banking::decide( view ) };
    AccDesired = action == push ? AccPreferred : 0.0; // and by this one in the asynchronous drives
    switch( action ) {
    case push: {
        cue_action( tractiveforceincrease );
        break;
    }
    case ease: {
        cue_action( tractiveforcedecrease );
        break;
    }
    case power_off: {
        cue_action( mastercontrollersetzerospeed );
        break;
    }
    case hold: {
        break;
    }
    }
}

// the train stands and the orders changed, or its leader is gone: the bank engine comes off and its driver leads it again
void TController::end_banking() {

    ZeroSpeed( true );
    auto *leader{ bank_leader() };
    if( leader != nullptr ) {
        // two drivers can't lead: one still coupled stays with the power off
        if( false == uncouple_engine( *pVehicle ) ) { return; } // tried again at the next look
    }
    banks = false;
    primary( true );
    WriteLog( "Bank engine [" + occupied->Name + "]: off the train" );
    // the uncoupling is done, what comes after it is left
    iDirectionOrder = iDirection;
    if( OrderCurrentGet() == DriverOrder::changeDirection && OrderNextGet() == DriverOrder::disconnect ) {
        JumpToNextOrder();
    }
    if( OrderCurrentGet() == DriverOrder::disconnect ) {
        JumpToNextOrder();
    }
    CheckVehicles();
    if( leader != nullptr ) {
        leader->CheckVehicles();
    }
}
