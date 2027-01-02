/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/consistbraking.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <string>

#include "physics/vehicle.h"
#include "physics/brakes.h"
#include "utilities/utilities.h"
#include "utilities/physicslog.h"

// the state shared by the steps of the blending
struct physics::ConsistBrakeBlending::Step {
    int np { 0 };
    double mass { 0.0 };
    double FrED { 0.0 };
    double massAtMaxPressure { 0.0 };
    double FmaxPN { 0.0 };
    double FfulED { 0.0 };
    double FmaxED { 0.0 };
    int axles { 0 };
    double eimic { 0.0 };
    double LBR { 0.0 };
    double eim_lb { 0.0 };
    double amax { 0.0 };
    bool doorisopen { false };
    double demand { 0.0 };
    double edDemand { 0.0 };
    double pnDemand { 0.0 };
    float saturatedCount { 0.f };
    struct HandingOver {
        double fadeSpeed { 0.0 }; // the most of the speeds the ED brakes of the consist give their full force above [km/h]
        double wantedED { 0.0 }; // what the demand leaves to the ED brakes, before their delays and the handing over [N]
        bool fading { false }; // the ED brake is handed over by time
    };
    HandingOver handingOver; // of the ED brake to the EP one
    double tractionLimit { 1.0 }; // the share of their force the motors may give, less than 1 with the holding brake on
};

// the consist with induction motors driven and braked as a whole, its braking split between the ED and the EP brakes
double physics::ConsistBrakeBlending::Update(Vehicle &Lead, std::vector<Vehicle *> const &Consist, Inputs const &Given, double const dt1)
{
    Step state;
    SetControl( state, Lead, Given, dt1 );
    SumForces( state, Consist );
    ComputeDeceleration( state, Lead );
    UpdateShuntMode( state, Lead );
    ComputeDemand( state, Lead, dt1 );
    OpenLog( state, Lead );
    ComputeElectrodynamicDemand( state, Lead, dt1 );
    DistributeForces( state, Lead, Consist, dt1 );
    Record( state, Lead, Consist, dt1 );

    lastEdDemand = state.edDemand;
    return state.amax;
}

// step 0a of the blending: the demand of the integrated controller read and passed down the consist
void physics::ConsistBrakeBlending::SetControl(Step &state, Vehicle &Lead, Inputs const &Given, double const dt1)
{
    // 0a. set the present demand of the driving and the braking force
    if( Lead.Power < 1
     && Given.owner != nullptr ) {
        Lead.SetMainCtrlPos(Given.owner->MainCtrlPos()*Lead.MainCtrlPosNo / std::max(1, Given.owner->MainCtrlPosNo));
        Lead.SpeedCtrlValue = Given.owner->SpeedCtrlValue;
        Lead.SpeedCtrlUnit.IsActive = Given.owner->SpeedCtrlUnit.IsActive;
    }
    Lead.CheckEIMIC(dt1);
    Lead.CheckSpeedCtrl(dt1);

    state.eimic = std::min(Lead.eimic, Lead.eimicSpeedCtrl());
    Lead.SetEimicReal(state.eimic);
    Lead.SendCtrlToNext(VehicleCommand::integratedController, std::max(0., state.eimic), Lead.CabActive);
    state.LBR = std::max(-state.eimic, 0.);
    if( Lead.brakes.config.independentTraxx ) {
        // the AI asks with the handle for a share of the braking, not for its three positions. it goes to the motors, or straight to
        // the air where they have a lever of their own (SplitEDPneumaticBrake)
        if( false == Given.aiDriving ) {
            state.eim_lb = Lead.eim_localbrake;
        }
        else {
            state.eim_lb = Lead.brakes.electrodynamic.splitFromPneumatic ? std::clamp( Lead.brakes.IndependentPosition(), 0.0, 1.0 ) : 0.0;
        }
    }
}

// steps 1-2 of the blending: the masses and the most braking forces, pneumatic and ED, summed over the consist
void physics::ConsistBrakeBlending::SumForces(Step &state, std::vector<Vehicle *> const &Consist)
{
    auto FED { 0.0 };
    auto Frj { 0.0 };

    // 1. set the required braking force of the whole train
    //   - the deceleration can be set by the characteristic
    //   - the deceleration can be set by the masses and the limit pressures
    //

    // 2. set the ED braking force which is possible
    //   - in particular it should take the various braking forces into account
    for (auto *vehicle : Consist)
    {
        ++state.np;
        state.massAtMaxPressure +=
            vehicle->brakes.config.maxPressureMass
            + ( vehicle->brakes.config.maxPressureMass > 1.0 ?
                0.0 :
                vehicle->Mass() )
            + vehicle->Mred();
        auto const Nmax = ((vehicle->brakes.config.pressureToForce * vehicle->brakes.config.maxCylinderPressure[0] -
                       vehicle->brakes.config.cylinders.springForce) *
                          vehicle->brakes.config.cylinders.leverRatio[0] -
                      vehicle->brakes.config.cylinders.slackAdjusterForce) *
                     vehicle->brakes.config.cylinders.count * vehicle->brakes.config.cylinders.riggingEfficiency;
        state.FmaxPN += Nmax * vehicle->brakes.distributor->GetFC(
                      Nmax / (vehicle->NAxles() * vehicle->brakes.config.blocksPerAxle),
                      vehicle->brakes.blending.referenceSpeed) *
                  1000; // pneumatic braking force
        state.FmaxED += vehicle->lineBreaker.IsClosed() && vehicle->DirActive != 0 && false == vehicle->inductionMotor.BrakingOffInEmergency(vehicle->brakePipe.Pressure()) &&
                          vehicle->inductionMotor.braking.maxForce * vehicle->NPoweredAxles() > 0 ?
                      vehicle->inductionMotor.braking.maxForce * 1000 * vehicle->inductionMotor.BrakingShare() :
                      0; // momentary max ED -> for the distribution of the forces
        if( vehicle->inductionMotor.braking.maxForce * vehicle->NPoweredAxles() > 0 ) {
            state.handingOver.fadeSpeed = std::max( state.handingOver.fadeSpeed, vehicle->inductionMotor.braking.fullSpeed );
        }
        FED -= std::min(vehicle->inductionMotor.state.maxForce, 0.0) *
               1000; // momentary max ED -> for the distribution of the forces
        state.FfulED = std::min(vehicle->inductionMotor.state.fullForce, 0.0) *
            1000; // momentary max ED -> for the distribution of the forces
        state.FrED -= std::min(vehicle->inductionMotor.state.maxForce, 0.0) *
                1000; // momentary ED in use -> for the pneumatic brake
        Frj += std::max(vehicle->inductionMotor.state.maxForce, 0.0) *
            1000;// momentary traction in use -> for the holding brake
        state.mass += vehicle->TotalMass();
        state.axles += vehicle->NAxles();
    }
}

// the most deceleration of the service braking of the consist, given to the driver too
void physics::ConsistBrakeBlending::ComputeDeceleration(Step &state, Vehicle const &Lead)
{
    double RapidMult = 1.0;
    if ((Lead.brakes.config.availableDelays & bdelay_P + bdelay_R) == bdelay_P + bdelay_R
        && Lead.brakes.delaySetting & bdelay_P)
        RapidMult = Lead.brakes.config.rapidRatio;

    state.amax = RapidMult * std::min(state.FmaxPN / state.massAtMaxPressure, Lead.brakes.blending.maxDeceleration);

}

// the doors open or closed, and from them, the demand and the speed the shunting mode (the holding brake) of the consist
void physics::ConsistBrakeBlending::UpdateShuntMode(Step &state, Vehicle &Lead)
{
    state.doorisopen =
        false == Lead.Doors.instances[VehicleSide::left].is_closed
     || false == Lead.Doors.instances[VehicleSide::right].is_closed
     || ( Lead.Doors.permit_needed
       && ( Lead.Doors.instances[ VehicleSide::left ].open_permit
         || Lead.Doors.instances[ VehicleSide::right ].open_permit ) );
    state.doorisopen &= !(Lead.brakes.spring.releasesParkingWithDoorOpen && Lead.brakes.spring.isActive);

    auto const holdingspeed { Lead.brakes.holding.speed };
    if (Lead.Vel < holdingspeed && (state.eimic < 0 || state.doorisopen || static_cast<bool>(Lead.brakes.distributor->GetEDBCP())))
    {
        Lead.ShuntMode = true;
    }
    if (Lead.ShuntMode)
    {
        Lead.ShuntModeAllow = false == state.doorisopen &&
                                          state.LBR < 0.01;
    }
    if( Lead.Vel > 2 * holdingspeed && false == state.doorisopen )
    {
        Lead.ShuntMode = false;
        Lead.ShuntModeAllow = Lead.brakes.cylinderPressure > 0.2 &&
                                          state.LBR < 0.01;
    }
}
// the braking force demanded of the whole consist
void physics::ConsistBrakeBlending::ComputeDemand(Step &state, Vehicle &Lead, double const dt1)
{
    state.demand = state.amax * state.LBR * state.mass;
    if ((Lead.brakes.HandlePosition() == Lead.brakes.driverValve->GetPos(bh_EB)
        && Lead.inductionMotor.braking.cylinderPressureGain < 0.001) ||
        Lead.brakes.emergencyValve.flow > 0)
        state.demand = state.amax * state.mass; // safety loop - full service braking
    if (Lead.IsMainCtrlEmergencyLoop())
        // the emergency brake position of a controller which leaves the brake pipe charged: the friction brakes without the limit of
        // the service braking (MED_amax)
        state.demand = std::max(state.demand, state.FmaxPN / state.massAtMaxPressure * state.mass);
    // not while the ED brake is handed over: the EP one has to give the whole demand until it comes back
    else if (Lead.ScndS && Lead.brakes.blending.edFadeTime < 0.0 &&
        Lead.Vel > Lead.inductionMotor.braking.fullSpeed && state.FmaxED > 0)
    {
        state.demand = std::min(state.LBR * state.FmaxED, state.FfulED);
    }
    // the holding brake lets go once power has been demanded for its delay (SBDReleaseDelay, none by default)
    // and the motors hold the train on the grade, where it has to wait for that (HoldingRelease)
    if( auto const holdingbrakereleased { Lead.UpdateStopBrakeRelease( state.eimic, dt1 ) && HoldsGrade( Lead ) }; ( Lead.ShuntMode && false == holdingbrakereleased ) || state.doorisopen )
    {
        auto const sbd { ( Lead.brakes.spring.isActive && Lead.brakes.spring.releasesParking ? 0.0 : Lead.brakes.holding.deceleration ) };
        state.demand = std::max( state.demand, sbd * state.mass );
    }
    // under way (ShuntMode off) the brake is out of it, and the motors follow the demand at once
    state.tractionLimit = Lead.ShuntMode ? Lead.brakes.holding.TractionAllowed() : 1.0;
}

bool physics::ConsistBrakeBlending::HoldsGrade(Vehicle const &Lead)
{
    using enum VehicleEnd;
    auto const release { Lead.brakes.holding.releaseForce };
    if( release <= 0.0 ) {
        return true;
    }
    // all of the train, a vehicle hauled among it too. one prepared for hauling has no direction of its own, so the way each
    // stands comes from the couplers, from the lead vehicle on
    auto tractive { Lead.Ft() * Lead.DirAbsolute }; // the force of the motors on the wheels, the way the train is to go [N]
    auto rollback { -Lead.TotalMassxg * Lead.RunningShape.dHtrack * Lead.DirAbsolute }; // what the grade pulls it back with [N]
    for( auto const end : { front, rear } ) {
        auto const *vehicle { &Lead };
        auto way { Lead.DirAbsolute };
        auto ahead { end }; // the end of the vehicle the next one is at
        while( vehicle->Couplers[ ahead ].CouplingFlag.HasAny( Coupling::coupler ) && vehicle->Couplers[ ahead ].Connected != nullptr ) {
            auto const &coupler { vehicle->Couplers[ ahead ] };
            auto const joined { coupler.ConnectedEnd() };
            vehicle = coupler.Connected;
            if( vehicle == &Lead ) {
                return tractive >= release * rollback; // a ring, all of it counted
            }
            if( joined == ahead ) {
                way = -way; // turned the other way round
            }
            tractive += vehicle->Ft() * way;
            rollback -= vehicle->TotalMassxg * vehicle->RunningShape.dHtrack * way;
            ahead = joined == front ? rear : front;
        }
    }
    return tractive >= release * rollback;
}

// the log of the braking of the consist opened, once it brakes while moving
void physics::ConsistBrakeBlending::OpenLog(Step const &state, Vehicle const &Lead)
{
    if (state.demand > 1 && !log.is_open() && false == logUnavailable && Lead.Vel > 1)
    {
        log.open(
            std::format( "MEDLOGS/{}_{}.csv", vehicle_log_name( Lead.Name ), ++logCount ),
            std::ios::in | std::ios::out | std::ios::trunc );
        if( false == log.is_open() ) {
            // no MEDLOGS folder (the usual case, the game doesn't come with one): not tried again for this vehicle.
            // an attempt costs a file system call, and it used to be made on every step of the braking
            logUnavailable = true;
            return;
        }
        log << "t\tVel\tMasa\tOsie\tFmaxPN\tFmaxED\tFfulED\tFrED\tFzad\tFzadED\tFzadPN";
        for(int k=1;k<=state.np;k++)
        {
            log << "\tBP" << k;
        }
        log << "\n";
        log.flush();
        logInactiveTime = 0;
        logTime = 0;
    }
}

// the part of the demand the ED brake takes, brought in with a delay, and the rest left to the pneumatic brake
void physics::ConsistBrakeBlending::ComputeElectrodynamicDemand(Step &state, Vehicle &Lead, double const dt1) const
{
    state.edDemand = 0.0;
    if( state.LBR > Lead.brakes.blending.minEdDemand
     && ( Lead.brakes.config.driverValveType == TBrakeHandle::MHZ_EN57 ?
            (Lead.brakes.operatingMode & bom_MED) != 0 :
            Lead.EpFuse() ) ) {
        state.edDemand = std::min( state.demand, state.FmaxED );
    }
    state.handingOver.wantedED = state.edDemand;
    // delay of the ED brake
    auto const everyBraking { Lead.brakes.blending.edDelayEachBraking };
    if( everyBraking && state.edDemand <= 0.0 ) {
        Lead.brakes.blending.edDelayTimer = 1.0; // over, so that the next braking starts it anew
    }
    if (state.edDemand > lastEdDemand)
    {
        if (Lead.brakes.blending.edDelayTimer <= 0) {
            Lead.brakes.blending.edDelayTimer += dt1;
            if (Lead.brakes.blending.edDelayTimer <= 0) {
                state.edDemand = std::min(state.edDemand, lastEdDemand);
            }
        }
        else
        {
            state.edDemand = std::min(state.edDemand, lastEdDemand);
            auto const brakingForce { everyBraking ? lastEdDemand : state.FrED };
            Lead.brakes.blending.edDelayTimer = brakingForce > 0 ? -Lead.brakes.blending.edNextDelay : -Lead.brakes.blending.edFirstDelay;
        }
    }
    if ((Lead.brakes.HandlePosition() == Lead.brakes.driverValve->GetPos(bh_EB) || Lead.IsMainCtrlEmergencyLoop())
        && Lead.inductionMotor.braking.cylinderPressureGain < 0.001) {
        state.edDemand = 0; // safety loop - without ED
        state.handingOver.wantedED = 0;
    }
    state.pnDemand = state.demand - FadeElectrodynamic( state, Lead, dt1 ) * Lead.brakes.blending.edForceFactor;
}

double physics::ConsistBrakeBlending::FadeElectrodynamic(Step &state, Vehicle &Lead, double const dt1)
{
    // how much faster than where it's handed over the unit has to be for the ED brake to come back, so that one held at that
    // speed on a falling grade doesn't change its brakes all the time [km/h]
    constexpr double comeback { 2.0 };
    auto &blending { Lead.brakes.blending };
    if( blending.edFadeRate <= 0.0
     || state.handingOver.wantedED <= 0.0
     || Lead.Vel > state.handingOver.fadeSpeed + ( blending.edFadeTime < 0.0 ? 0.0 : comeback ) ) {
        // not before a stop, or not braking with the ED brake
        blending.edFadeTime = -1.0;
        return state.FrED;
    }
    if( blending.edFadeTime < 0.0 ) {
        blending.edFadeTime = 0.0;
        blending.edFadeForce = state.FrED;
    }
    state.handingOver.fading = true;
    auto const rate { blending.edFadeRate * state.mass };
    auto const left = [ &blending, rate ]( double const Time ) {
        return std::max( 0.0, blending.edFadeForce - rate * std::max( 0.0, Time ) );
    };
    state.edDemand = std::min( state.edDemand, left( blending.edFadeTime - blending.edFadeDelay ) );
    // the EP brake is ahead of the ED one by the delay, so that its cylinders fill in the meantime
    auto const counted { std::min( state.FrED, left( blending.edFadeTime ) ) };
    blending.edFadeTime += dt1;
    return counted;
}
// steps 3-6 of the blending: the ED and the pneumatic braking forces set to the vehicles of the consist
void physics::ConsistBrakeBlending::DistributeForces(Step &state, Vehicle const &Lead, std::vector<Vehicle *> const &Consist, double const dt1)
{
    auto &saturated { distribution.saturated };
    saturated.assign( state.np, false );
    state.saturatedCount = 0;
    auto &edShare { distribution.ed };
    edShare.assign( state.np, 0.f );
    auto &epForces { distribution.ep };
    epForces.assign( state.np, 0.f );
    auto &FmaxEP { distribution.maxEp };
    FmaxEP.assign( state.np, 0.f );
    // 3. set the ED braking force of the vehicles
    //   - in proportion to what each of them can do

    // 4. set the pneumatic braking which is still needed
    //   - the force of ED has to be subtracted from the demanded one
    // 5. turn on the holding brake if needed
    //   - when the train is braked below 2 km/h
    // 6. set the ep braking force of the vehicles
    //   - in proportion to the mass, to the number of axles, equal pressures - any
    //   of these will do
    //// ALGORITHM 2 - THE SAME FOR EACH, but not more than eped * mass
    // 1. first give the same to each of them
    int i = 0;
    for (auto *vehicle : Consist)
    {
        auto const Nmax = ((vehicle->brakes.config.pressureToForce * vehicle->brakes.config.maxCylinderPressure[0] -
                       vehicle->brakes.config.cylinders.springForce) *
                          vehicle->brakes.config.cylinders.leverRatio[0] -
                      vehicle->brakes.config.cylinders.slackAdjusterForce) *
                     vehicle->brakes.config.cylinders.count * vehicle->brakes.config.cylinders.riggingEfficiency;
        FmaxEP[i] = static_cast<float>(Nmax *
                    vehicle->brakes.distributor->GetFC(
                        Nmax / (vehicle->NAxles() * vehicle->brakes.config.blocksPerAxle),
                        vehicle->brakes.blending.referenceSpeed) *
                    1000); // pneumatic braking force

        saturated[i] = false;
        edShare[i] = static_cast<float>(state.FmaxED > 0 ? state.edDemand / state.FmaxED : 0);
        vehicle->SetAnPos(Lead.ScndS && false == Lead.IsMainCtrlEmergencyLoop() && false == state.handingOver.fading ? state.LBR : edShare[i]);
        vehicle->brakes.blending.SetFading( state.handingOver.fading );
        epForces[ i ] = static_cast<float>( state.pnDemand * vehicle->NAxles() ) / static_cast<float>( state.axles );
        ++i;
        vehicle->ShuntMode = Lead.ShuntMode;
        vehicle->ShuntModeAllow = Lead.ShuntModeAllow;
        vehicle->brakes.holding.tractionLimit = state.tractionLimit;
    }
    SpreadOverLimits( state, Consist );
    i = 0;
    for (auto *vehicle : Consist)
    {
        SetIndependentPosition( *vehicle, state, epForces[ i ], dt1 );
        ++i;
    }
}

void physics::ConsistBrakeBlending::SpreadOverLimits(Step &state, std::span<Vehicle *const> const Consist)
{
    auto &saturated { distribution.saturated };
    auto &epForces { distribution.ep };
    bool test = true;
    while (test)
    {
        test = false;
        int i = 0;
        float excess = 0;
        for (auto const *vehicle : Consist)
        {
            if (epForces[i] > 0.01 &&
                epForces[i] > vehicle->TotalMass() * vehicle->inductionMotor.braking.maxEpDeceleration + std::min(vehicle->inductionMotor.state.maxForce, 0.) * 1000 &&
                !saturated[i])
            {
                auto ownExcess = static_cast<float>(-std::min(vehicle->inductionMotor.state.maxForce, 0.) * 1000 +
                               epForces[i] -
                               vehicle->TotalMass() *
                                   vehicle->inductionMotor.braking.maxEpDeceleration * 0.999);
                saturated[i] = true;
                test = true;
                state.saturatedCount++;
                ownExcess = std::min(ownExcess, epForces[i]);
                epForces[i] -= ownExcess;
                // not below zero (a NaN stays a NaN)
                epForces[i] = std::max(epForces[i], 0.f);
                excess += ownExcess;
            }
            ++i;
        }
        i = 0;
        excess = excess / (static_cast<float>(state.np) - state.saturatedCount);
        for ([[maybe_unused]] auto const *vehicle : Consist)
        {
            if (!saturated[i])
            {
                epForces[i] += excess;
            }
            ++i;
        }
    }
}

void physics::ConsistBrakeBlending::SetIndependentPosition(Vehicle &Unit, Step const &state, float const Force, double const dt1)
{
    auto *vehicle { &Unit };
    auto Nmax = static_cast<float>(((vehicle->brakes.config.pressureToForce * vehicle->brakes.config.maxCylinderPressure[0] -
                   vehicle->brakes.config.cylinders.springForce) *
                      vehicle->brakes.config.cylinders.leverRatio[0] -
                  vehicle->brakes.config.cylinders.slackAdjusterForce) *
                 vehicle->brakes.config.cylinders.count * vehicle->brakes.config.cylinders.riggingEfficiency);
    if (state.FrED > 0.1)
        vehicle->brakes.blending.epCorrectionTimer = 0;
    else
        vehicle->brakes.blending.epCorrectionTimer += dt1;
    bool EPVC = vehicle->brakes.blending.epCorrection && (vehicle->brakes.blending.epCorrectionTime < 0 || vehicle->brakes.blending.epCorrectionTimer <= vehicle->brakes.blending.epCorrectionTime);
    auto VelC = static_cast<float>(EPVC ? safe_clamp(vehicle->Vel, vehicle->brakes.blending.minSpeed, vehicle->brakes.blending.maxSpeed) : vehicle->brakes.blending.referenceSpeed);// correction of EP by the speed
    auto FmaxVehicle = static_cast<float>(Nmax *
        vehicle->brakes.distributor->GetFC(
            Nmax / static_cast<float>(vehicle->NAxles() * vehicle->brakes.config.blocksPerAxle), VelC) *
        1000); // pneumatic braking force
    vehicle->brakes.SetIndependentPositionEim(Force / FmaxVehicle);
    if (vehicle->brakes.IndependentPositionEim()>0.009)
        if (vehicle->brakes.config.pressureToForce * vehicle->brakes.config.cylinders.leverRatio[0] *
            vehicle->brakes.config.maxCylinderPressure[0] != 0)
        {
            auto x = static_cast<float>((vehicle->brakes.config.cylinders.slackAdjusterForce / vehicle->brakes.config.cylinders.leverRatio[0] +
                vehicle->brakes.config.cylinders.springForce) / (vehicle->brakes.config.pressureToForce *
                    vehicle->brakes.config.maxCylinderPressure[0]));
            vehicle->brakes.SetIndependentPositionEim(x + (1 - x) * vehicle->brakes.IndependentPositionEim());
        }
        else
            vehicle->brakes.SetIndependentPositionEim(vehicle->brakes.IndependentPositionEim());
    else
        vehicle->brakes.SetIndependentPositionEim(0);
    if (vehicle->brakes.config.independentTraxx)
    {
        vehicle->eim_localbrake = state.eim_lb;
        vehicle->brakes.SetIndependentPositionEim(std::max(vehicle->brakes.IndependentPositionEim(), state.eim_lb));
    }
}

// the state of the blending kept for the debug screen, and written to the log of the braking while it is open
void physics::ConsistBrakeBlending::Record(Step const &state, Vehicle const &Lead, std::span<Vehicle *const> const Consist, double const dt1)
{
    figures[0] = state.mass*0.001;
    figures[1] = state.amax;
    figures[2] = state.demand*0.001;
    figures[3] = state.FmaxPN*0.001;
    figures[4] = state.FmaxED*0.001;
    figures[5] = state.FrED*0.001;
    figures[6] = state.pnDemand*0.001;
    figures[7] = state.saturatedCount;

    if (log.is_open())
    {
        log << logTime << "\t" << Lead.Vel << "\t" << state.mass*0.001 << "\t" << state.axles << "\t" << state.FmaxPN*0.001 << "\t" << state.FmaxED*0.001 << "\t"
            << state.FfulED*0.001 << "\t" << state.FrED*0.001 << "\t" << state.demand*0.001 << "\t" << state.edDemand*0.001 << "\t" << state.pnDemand*0.001;
        for (auto const *vehicle : Consist)
        {
            log << "\t" << vehicle->brakes.cylinderPressure;
        }
        log << "\n";
        if (floor(logTime + dt1) > floor(logTime))
        {
            log.flush();
        }
        logTime += dt1;

        if (Lead.Vel < 0.1 || Lead.MainCtrlPowerPos() > 0)
        {
            logInactiveTime += dt1;
        }
        else
        {
            logInactiveTime = 0;
        }
        if (logInactiveTime > 5)
        {
            log.flush();
            log.close();
        }

    }
}

