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
    double masa { 0.0 };
    double FrED { 0.0 };
    double masamax { 0.0 };
    double FmaxPN { 0.0 };
    double FfulED { 0.0 };
    double FmaxED { 0.0 };
    int osie { 0 };
    double eimic { 0.0 };
    double LBR { 0.0 };
    double eim_lb { 0.0 };
    double amax { 0.0 };
    bool doorisopen { false };
    double Fzad { 0.0 };
    double FzadED { 0.0 };
    double FzadPN { 0.0 };
    float nPrzekrF { 0.f };
    double fadeSpeed { 0.0 }; // the most of the speeds the ED brakes of the consist give their full force above [km/h]
    double wantedED { 0.0 }; // what the demand leaves to the ED brakes, before their delays and the handing over [N]
    bool fading { false }; // the ED brake is handed over by time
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

    lastEdDemand = state.FzadED;
    return state.amax;
}

// step 0a of the blending: the demand of the integrated controller read and passed down the consist
void physics::ConsistBrakeBlending::SetControl(Step &state, Vehicle &Lead, Inputs const &Given, double const dt1)
{
    // 0a. ustal aktualna nastawe zadania sily napedowej i hamowania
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
    // Elf: full braking at once in the lowest position, and in the emergency brake position below it
    if (Lead.EIMCtrlType == 2 && Lead.MainCtrlPos() <= Lead.EIMCtrlEmergencyPositions())
        state.eimic = -1.0;
    Lead.SendCtrlToNext(VehicleCommand::integratedController, std::max(0., state.eimic), Lead.CabActive);
    state.LBR = std::max(-state.eimic, 0.);
    state.eim_lb = Given.aiDriving || !Lead.brakes.config.independentTraxx ? 0 : Lead.eim_localbrake;
}

// steps 1-2 of the blending: the masses and the most braking forces, pneumatic and ED, summed over the consist
void physics::ConsistBrakeBlending::SumForces(Step &state, std::vector<Vehicle *> const &Consist)
{
    auto FED { 0.0 };
    auto Frj { 0.0 };

    // 1. ustal wymagana sile hamowania calego pociagu
    //   - opoznienie moze byc ustalane na podstawie charakterystyki
    //   - opoznienie moze byc ustalane na podstawie mas i cisnien granicznych
    //

    // 2. ustal mozliwa do realizacji sile hamowania ED
    //   - w szczegolnosci powinien brac pod uwage rozne sily hamowania
    for (auto *vehicle : Consist)
    {
        ++state.np;
        state.masamax +=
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
                  1000; // sila hamowania pn
        state.FmaxED += vehicle->lineBreaker.IsClosed() && vehicle->DirActive != 0 && vehicle->inductionMotor.inverterRatio == 1.0 &&
                          vehicle->inductionMotor.braking.maxForce * vehicle->NPoweredAxles() > 0 ?
                      vehicle->inductionMotor.braking.maxForce * 1000 :
                      0; // chwilowy max ED -> do rozdzialu sil
        if( vehicle->inductionMotor.braking.maxForce * vehicle->NPoweredAxles() > 0 ) {
            state.fadeSpeed = std::max( state.fadeSpeed, vehicle->inductionMotor.braking.fullSpeed );
        }
        FED -= std::min(vehicle->inductionMotor.state.maxForce, 0.0) *
               1000; // chwilowy max ED -> do rozdzialu sil
        state.FfulED = std::min(vehicle->inductionMotor.state.fullForce, 0.0) *
            1000; // chwilowy max ED -> do rozdzialu sil
        state.FrED -= std::min(vehicle->inductionMotor.state.maxForce, 0.0) *
                1000; // chwilowo realizowane ED -> do pneumatyki
        Frj += std::max(vehicle->inductionMotor.state.maxForce, 0.0) *
            1000;// chwilowo realizowany napęd -> do utrzymującego
        state.masa += vehicle->TotalMass();
        state.osie += vehicle->NAxles();
    }
}

// the most deceleration of the service braking of the consist, given to the driver too
void physics::ConsistBrakeBlending::ComputeDeceleration(Step &state, Vehicle const &Lead)
{
    double RapidMult = 1.0;
    if ((Lead.brakes.config.availableDelays & bdelay_P + bdelay_R) == bdelay_P + bdelay_R
        && Lead.brakes.delaySetting & bdelay_P)
        RapidMult = Lead.brakes.config.rapidRatio;

    state.amax = RapidMult * std::min(state.FmaxPN / state.masamax, Lead.brakes.blending.maxDeceleration);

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
    state.Fzad = state.amax * state.LBR * state.masa;
    if ((Lead.brakes.HandlePosition() == Lead.brakes.driverValve->GetPos(bh_EB)
        && Lead.inductionMotor.braking.cylinderPressureGain < 0.001) ||
        Lead.brakes.emergencyValve.flow > 0)
        state.Fzad = state.amax * state.masa; //pętla bezpieczeństwa - pełne służbowe
    // not while the ED brake is handed over: the EP one has to give the whole demand until it comes back
    if (Lead.ScndS && Lead.brakes.blending.edFadeTime < 0.0 &&
        Lead.Vel > Lead.inductionMotor.braking.fullSpeed && state.FmaxED > 0)
    {
        state.Fzad = std::min(state.LBR * state.FmaxED, state.FfulED);
    }
    // the holding brake lets go once power has been demanded for its delay (SBDReleaseDelay, none by default)
    // and the motors hold the train on the grade, where it has to wait for that (HoldingRelease)
    auto const demanded { Lead.UpdateStopBrakeRelease( state.eimic, dt1 ) };
    auto const holdingbrakereleased { demanded && HoldsGrade( Lead ) };
    if (Lead.ShuntMode && false == holdingbrakereleased || state.doorisopen)
    {
        auto const sbd { ( Lead.brakes.spring.isActive && Lead.brakes.spring.releasesParking ? 0.0 : Lead.brakes.holding.deceleration ) };
        state.Fzad = std::max( state.Fzad, sbd * state.masa );
    }
}

bool physics::ConsistBrakeBlending::HoldsGrade(Vehicle const &Lead)
{
    auto const release { Lead.brakes.holding.releaseForce };
    if( release <= 0.0 ) {
        return true;
    }
    // all of the train, a vehicle hauled among it too. one prepared for hauling has no direction of its own, so the way each
    // stands comes from the couplers, from the lead vehicle on
    auto tractive { Lead.Ft() * Lead.DirAbsolute }; // the force of the motors on the wheels, the way the train is to go [N]
    auto rollback { -Lead.TotalMassxg * Lead.RunningShape.dHtrack * Lead.DirAbsolute }; // what the grade pulls it back with [N]
    for( auto const end : { VehicleEnd::front, VehicleEnd::rear } ) {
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
            ahead = joined == VehicleEnd::front ? VehicleEnd::rear : VehicleEnd::front;
        }
    }
    return tractive >= release * rollback;
}

// the log of the braking of the consist opened, once it brakes while moving
void physics::ConsistBrakeBlending::OpenLog(Step const &state, Vehicle const &Lead)
{
    if (state.Fzad > 1 && !log.is_open() && false == logUnavailable && Lead.Vel > 1)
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
    state.FzadED = 0.0;
    if( state.LBR > Lead.brakes.blending.minEdDemand
     && ( Lead.brakes.config.driverValveType == TBrakeHandle::MHZ_EN57 ?
            (Lead.brakes.operatingMode & bom_MED) != 0 :
            Lead.EpFuse() ) ) {
        state.FzadED = std::min( state.Fzad, state.FmaxED );
    }
    state.wantedED = state.FzadED;
    //opoznienie wdrazania ED
    if (state.FzadED > lastEdDemand)
    {
        if (Lead.brakes.blending.edDelayTimer <= 0) {
            Lead.brakes.blending.edDelayTimer += dt1;
            if (Lead.brakes.blending.edDelayTimer <= 0) {
                state.FzadED = std::min(state.FzadED, lastEdDemand);
            }
        }
        else
        {
            state.FzadED = std::min(state.FzadED, lastEdDemand);
            Lead.brakes.blending.edDelayTimer = state.FrED > 0 ? -Lead.brakes.blending.edNextDelay : -Lead.brakes.blending.edFirstDelay;
        }
    }
    if (Lead.brakes.HandlePosition() == Lead.brakes.driverValve->GetPos(bh_EB)
        && Lead.inductionMotor.braking.cylinderPressureGain < 0.001) {
        state.FzadED = 0; //pętla bezpieczeństwa - bez ED
        state.wantedED = 0;
    }
    state.FzadPN = state.Fzad - FadeElectrodynamic( state, Lead, dt1 ) * Lead.brakes.blending.edForceFactor;
}

double physics::ConsistBrakeBlending::FadeElectrodynamic(Step &state, Vehicle &Lead, double const dt1)
{
    // how much faster than where it's handed over the unit has to be for the ED brake to come back, so that one held at that
    // speed on a falling grade doesn't change its brakes all the time [km/h]
    constexpr double comeback { 2.0 };
    auto &blending { Lead.brakes.blending };
    if( blending.edFadeRate <= 0.0
     || state.wantedED <= 0.0
     || Lead.Vel > state.fadeSpeed + ( blending.edFadeTime < 0.0 ? 0.0 : comeback ) ) {
        // not before a stop, or not braking with the ED brake
        blending.edFadeTime = -1.0;
        return state.FrED;
    }
    if( blending.edFadeTime < 0.0 ) {
        blending.edFadeTime = 0.0;
        blending.edFadeForce = state.FrED;
    }
    state.fading = true;
    auto const rate { blending.edFadeRate * state.masa };
    auto const left = [ &blending, rate ]( double const Time ) {
        return std::max( 0.0, blending.edFadeForce - rate * std::max( 0.0, Time ) );
    };
    state.FzadED = std::min( state.FzadED, left( blending.edFadeTime - blending.edFadeDelay ) );
    // the EP brake is ahead of the ED one by the delay, so that its cylinders fill in the meantime
    auto const counted { std::min( state.FrED, left( blending.edFadeTime ) ) };
    blending.edFadeTime += dt1;
    return counted;
}
// steps 3-6 of the blending: the ED and the pneumatic braking forces set to the vehicles of the consist
void physics::ConsistBrakeBlending::DistributeForces(Step &state, Vehicle const &Lead, std::vector<Vehicle *> const &Consist, double const dt1)
{
    auto &PrzekrF { distribution.saturated };
    PrzekrF.assign( state.np, false );
    state.nPrzekrF = 0;
    auto &FzED { distribution.ed };
    FzED.assign( state.np, 0.f );
    auto &FzEP { distribution.ep };
    FzEP.assign( state.np, 0.f );
    auto &FmaxEP { distribution.maxEp };
    FmaxEP.assign( state.np, 0.f );
    // 3. ustaw pojazdom sile hamowania ED
    //   - proporcjonalnie do mozliwosci

    // 4. ustal potrzebne dohamowanie pneumatyczne
    //   - od sily zadanej trzeba odjac realizowana przez ED
    // 5. w razie potrzeby wlacz hamulec utrzymujacy
    //   - gdy zahamowany ma ponizej 2 km/h
    // 6. ustaw pojazdom sile hamowania ep
    //   - proporcjonalnie do masy, do liczby osi, rowne cisnienia - jak
    //   bedzie, tak bedzie dobrze
    ////ALGORYTM 2 - KAZDEMU PO ROWNO, ale nie wiecej niz eped * masa
    // 1. najpierw daj kazdemu tyle samo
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
                    1000); // sila hamowania pn

        PrzekrF[i] = false;
        FzED[i] = static_cast<float>(state.FmaxED > 0 ? state.FzadED / state.FmaxED : 0);
        vehicle->SetAnPos(Lead.ScndS && false == state.fading ? state.LBR : FzED[i]);
        vehicle->brakes.blending.SetFading( state.fading );
        FzEP[ i ] = static_cast<float>( state.FzadPN * vehicle->NAxles() ) / static_cast<float>( state.osie );
        ++i;
        vehicle->ShuntMode = Lead.ShuntMode;
        vehicle->ShuntModeAllow = Lead.ShuntModeAllow;
    }
    SpreadOverLimits( state, Consist );
    i = 0;
    for (auto *vehicle : Consist)
    {
        SetIndependentPosition( *vehicle, state, FzEP[ i ], dt1 );
        ++i;
    }
}

void physics::ConsistBrakeBlending::SpreadOverLimits(Step &state, std::span<Vehicle *const> const Consist)
{
    auto &PrzekrF { distribution.saturated };
    auto &FzEP { distribution.ep };
    bool test = true;
    while (test)
    {
        test = false;
        int i = 0;
        float przek = 0;
        for (auto const *vehicle : Consist)
        {
            if (FzEP[i] > 0.01 &&
                FzEP[i] > vehicle->TotalMass() * vehicle->inductionMotor.braking.maxEpDeceleration + std::min(vehicle->inductionMotor.state.maxForce, 0.) * 1000 &&
                !PrzekrF[i])
            {
                auto przek1 = static_cast<float>(-std::min(vehicle->inductionMotor.state.maxForce, 0.) * 1000 +
                               FzEP[i] -
                               vehicle->TotalMass() *
                                   vehicle->inductionMotor.braking.maxEpDeceleration * 0.999);
                PrzekrF[i] = true;
                test = true;
                state.nPrzekrF++;
                przek1 = std::min(przek1, FzEP[i]);
                FzEP[i] -= przek1;
                // not below zero (a NaN stays a NaN)
                FzEP[i] = std::max(FzEP[i], 0.f);
                przek += przek1;
            }
            ++i;
        }
        i = 0;
        przek = przek / (static_cast<float>(state.np) - state.nPrzekrF);
        for ([[maybe_unused]] auto const *vehicle : Consist)
        {
            if (!PrzekrF[i])
            {
                FzEP[i] += przek;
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
    bool EPVC = vehicle->brakes.blending.epCorrection && (vehicle->brakes.blending.epCorrectionTime < 0 || vehicle->brakes.blending.epCorrectionTimer < vehicle->brakes.blending.epCorrectionTime);
    auto VelC = static_cast<float>(EPVC ? safe_clamp(vehicle->Vel, vehicle->brakes.blending.minSpeed, vehicle->brakes.blending.maxSpeed) : vehicle->brakes.blending.referenceSpeed);//korekcja EP po prędkości
    auto FmaxPoj = static_cast<float>(Nmax *
        vehicle->brakes.distributor->GetFC(
            Nmax / static_cast<float>(vehicle->NAxles() * vehicle->brakes.config.blocksPerAxle), VelC) *
        1000); // sila hamowania pn
    vehicle->brakes.SetIndependentPositionEim(Force / FmaxPoj);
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
    figures[0] = state.masa*0.001;
    figures[1] = state.amax;
    figures[2] = state.Fzad*0.001;
    figures[3] = state.FmaxPN*0.001;
    figures[4] = state.FmaxED*0.001;
    figures[5] = state.FrED*0.001;
    figures[6] = state.FzadPN*0.001;
    figures[7] = state.nPrzekrF;

    if (log.is_open())
    {
        log << logTime << "\t" << Lead.Vel << "\t" << state.masa*0.001 << "\t" << state.osie << "\t" << state.FmaxPN*0.001 << "\t" << state.FmaxED*0.001 << "\t"
            << state.FfulED*0.001 << "\t" << state.FrED*0.001 << "\t" << state.Fzad*0.001 << "\t" << state.FzadED*0.001 << "\t" << state.FzadPN*0.001;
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

