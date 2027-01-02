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

// the controllers and the brake handles the driver works

#include "stdafx.h"
#include "vehicle/Driver.h"
#include "vehicle/timebrakevalve.h"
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
#include "vehicle/lightenginebrake.h"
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
#include "vehicle/universalpositions.h"


// one step more of the train brake, sized from the consist brake table against the deceleration asked for
bool
TController::increase_train_brake() {

    // dodane dla towarowego
    float pos_corr = 0;

    TDynamicObject const *d;
    d = pVehicles[0]; // pojazd na czele składu
    while (d)
    { // przeliczanie dodatkowego potrzebnego spadku ciśnienia
        if( ( d->physics->brakes.distributor->GetBrakeStatus() & b_dmg ) == 0 ) {
            pos_corr = static_cast<float>( pos_corr - ( ( std::min( 5.0, d->physics->brakes.distributor->GetCRP() ) - 5.0 ) * d->physics->TotalMass() ) );
        }
        d = d->Next(); // kolejny pojazd, podłączony od tyłu (licząc od czoła)
    }
    pos_corr = static_cast<float>( pos_corr / fMass * 2.5 );

    if (occupied->brakes.config.driverValveType == TBrakeHandle::FV4a)
    {
        pos_corr = static_cast<float>( pos_corr + ( occupied->brakes.driverValve->GetCP()*0.2 ) );

    }
    if( double const deltaAcc = -AccDesired*BrakeAccFactor() - (fBrake_a0[0] + 4.0 * (/*GBH occupied->BrakeCtrlPosR*/BrakeCtrlPosition - 1 - pos_corr)*fBrake_a1[0]);
        deltaAcc > brake_increase_margin() )
    {
        if( /*GBH occupied->BrakeCtrlPosR*/BrakeCtrlPosition < 0.1 ) {
            auto const OK { /*occupied->*/BrakeLevelAdd( BrakingInitialLevel ) }; //GBH
            // HACK: stronger braking to overcome SA134 engine behaviour
            if( is_dmu()
             && VelNext == 0.0
             && fBrakeDist < 200.0 ) {
                BrakeLevelAdd(
                    fBrakeDist / ActualProximityDist < 0.8 ?
                        0.5 :
                        1.0 );
            }
            return OK;
        }
        auto const OK { /*occupied->*/BrakeLevelAdd( BrakingLevelIncrease ) }; //GBH
        // brake harder if the acceleration is much higher than desired
        if( deltaAcc > 2 * fBrake_a1[0]
         && BrakeCtrlPosition + BrakingLevelIncrease <= 5.0 ) {
            /*occupied->*/BrakeLevelAdd( BrakingLevelIncrease );
        }
        return OK;
    }
    if( BrakeCtrlPosition > 0.0
     && AccDesired < 0.0 // only while braking is asked for, not when called for a train slipping back while starting
     && ( fBrakeHeldTime > (
             occupied->brakes.delaySetting > bdelay_G ?
                 occupied->brakes.config.delays[ 1 ] :
                 occupied->brakes.config.delays[ 3 ] )
       // a train falling further behind needs no full fill time to be seen not to get enough
       || ( ( brakingShortfall.value > 0.02 )
         && ( fBrakeHeldTime > vehicle_ai::brake_response_horizon( occupied, BrakeSystem, 1.0, fBrake_a0[ 0 ] ) ) ) ) ) {
        // the table says the present position is enough, but the brake has had its full fill
        // time since the handle last moved and the train is still not slowing down as asked:
        // believe the train rather than the table
        return BrakeLevelAdd( BrakingLevelIncrease );
    }
    return false;
}

namespace {

// a vehicle with a working train brake, as the charge check of a start counts them (TController::determine_consist_state())
bool hasWorkingTrainBrake( physics::Vehicle const &Vehicle )
{
    return ( Vehicle.brakes.config.kind != TBrakeSystem::Individual )
        && ( Vehicle.brakes.config.maxCylinderPressure[ 3 ] > 0.0 )
        && ( false == TestFlag( Vehicle.brakes.distributor->GetBrakeStatus(), b_dmg ) );
}

// whether the train brake acts on the vehicle, the pipe being charged to the Working pressure [bar]; a brake cut out
// doesn't count
bool trainBrakeActs( physics::Vehicle const &Vehicle, double const Working )
{
    auto &distributor { *Vehicle.brakes.distributor };
    return ( false == hasWorkingTrainBrake( Vehicle ) )
        || light_engine_brake::TrainBrakeActs(
            { distributor.GetCRP(), distributor.HasControlReservoir(), TestFlag( distributor.GetBrakeStatus(), b_hld ) },
            Working );
}

// the field shunted by the driver's button (ShuntButtonFirst), as the SM42's: the controller back to the last position the
// button works on, the button pressed at a later reaction, once the engine is down to the revolutions of that position
// (pressed at once, the motors would take the current its relay picks up at), and notched up again from there. returns
// whether the step was the button's. Attempt is the driver's own, kept between the steps: the controller is back for the
// button, which he then presses also with the train somewhat slower (FieldShuntButton::speedKept); and the relay took
// back the field he had shunted (TController::Update()), so he begins again only from a higher speed
// (FieldShuntButton::speedAgain), until a press of his closes the contactors again
bool shuntByButton(physics::Vehicle &Controlling, physics::FieldShuntButton::Attempt &Attempt) {
	using enum physics::FieldShuntButton::Step;
	switch (Controlling.FieldShuntButtonStep(Attempt)) {
	case notchBack:
		while (Controlling.MainCtrlPos() > Controlling.ShuntButton().config.lastPosition && Controlling.DecMainCtrl(1)) {
			// all work is done in the condition loop
		}
		Attempt.begun = true;
		return true;
	case wait:
		return true;
	case press:
		if (Controlling.IncScndCtrl(1)) {
			Attempt.refused = false;
		}
		Attempt.begun = false;
		return true;
	default:
		Attempt.begun = false;
		return false;
	}
}

} // namespace

// whether the AI brakes the consist as a light engine, with the independent brake of the occupied vehicle, rather than with
// the train brake (IncBrake())
bool TController::brakesAsLightEngine() const
{
    using enum VehicleEnd;
    if( occupied->TrainType() == train_type::et41
     || occupied->TrainType() == train_type::et42 ) {
        // NOTE: we're doing simplified checks full of presuptions here.
        // they'll break if someone does strange thing like turning around the second unit
        auto const unitcoupled { [ this ]( VehicleEnd const End ) {
            return ( occupied->Couplers[ End ].CouplingFlag & Coupling::permanent )
                && occupied->Couplers[ End ].Connected->Couplers[ End ].Connected != nullptr; } };
        return ( false == unitcoupled( rear ) ) && ( false == unitcoupled( front ) );
    }
    if( is_dmu() ) {
        // enforce use of train brake for DMUs
        return false;
    }
    if( OrderCurrentGet().HasAny( DriverOrder::looseShunt )
     && occupied->Vel - VelDesired < fVelPlus + fVelMinus ) {
        // try to reduce train brake use in loose shunting mode
        return true;
    }
    if( pVehicles[ front ] == pVehicles[ rear ] ) {
        // NOTE: can't perform just test whether connected vehicle == nullptr, due to virtual couplers formed with nearby vehicles
        return true;
    }
    auto const side { []( auto const &Coupler ) {
        return light_engine_brake::Neighbour {
            Coupler.Connected != nullptr,
            Coupler.CouplingFlag.HasAny( Coupling::control ),
            Coupler.Connected != nullptr && Coupler.Connected->Power > 1 }; } };
    auto const working { std::min( occupied->brakes.driverValve->GetRP(), 5.0 ) };
    auto trainbrakeacts { true };
    for( auto const *vehicle = pVehicles[ front ]; vehicle != nullptr; vehicle = vehicle->Next() ) {
        // NOTE: we could simplify this by doing only check of the rear coupler, but this can be quite tricky in itself
        auto const &physics { *vehicle->physics };
        if( ( false == light_engine_brake::LightEngineSide( side( physics.Couplers[ front ] ) ) )
         || ( false == light_engine_brake::LightEngineSide( side( physics.Couplers[ rear ] ) ) ) ) {
            return false;
        }
        trainbrakeacts = trainbrakeacts && trainBrakeActs( physics, working );
    }
    // powered vehicles coupled by control: the independent brake of the occupied one reaches the others only when it
    // has induction motors, which blend its braking over them (eu07/maszyna#733)
    return light_engine_brake::IndependentBrake( occupied->EngineType == TEngineType::ElectricInductionMotor, trainbrakeacts );
}

bool TController::IncBrake()
{ // zwiększenie hamowania
    auto OK { false };
    switch( auto const bs {
                BrakeSystem == TBrakeSystem::ElectroPneumatic && ForcePNBrake ?
                    TBrakeSystem::Pneumatic :
                    BrakeSystem };
            bs ) {
        case TBrakeSystem::Individual: {
            if( occupied->brakes.config.localKind == TLocalBrake::ManualBrake ) {
                OK = occupied->IncManualBrakeLevel( 1 + static_cast<int>( std::floor( 0.5 + std::fabs( AccDesired ) ) ) );
            }
            else {
                OK = occupied->IncLocalBrakeLevel( static_cast<float>( std::floor( 1.5 + std::abs( AccDesired ) ) ) );
            }
            break;
        }
        case TBrakeSystem::Pneumatic: {
			using enum VehicleEnd;
			if (bs != occupied->brakes.config.kind)
			{
				while (occupied->brakes.operatingMode > bom_PN)
				{
					occupied->brakes.operatingMode >>= 1;
				}
			}
            if( light_engine_brake::TakesIndependentBrake(
                    brakesAsLightEngine(), ForcePNBrake, mvControlling->EIMCtrlType > 0,
                    light_engine_brake::IndependentBrakeActs( occupied->brakes.config.localKind, occupied->brakes.config.independentValveType ) ) ) {
                if( mvControlling->EIMCtrlType > 0 ) {
                    OK = IncBrakeEIM();
                }
                else {
                    OK = occupied->IncLocalBrakeLevel( static_cast<float>(
                        1 + static_cast<int>( std::floor( 0.5 + std::fabs( AccDesired ) ) ) ) ); // hamowanie lokalnym bo luzem jedzie
                }
            }
            else {
                if( /*GBH occupied->BrakeCtrlPos*/ BrakeCtrlPosition + 1 == gbh_MAX ) {
					if (AccDesired < -1.5) // hamowanie nagle
						OK = /*occupied->*/BrakeLevelAdd(1.0); //GBH
                    else
                        OK = false;
                }
                else {
                    OK = increase_train_brake();
                }
            }
            if( /*GBH occupied->BrakeCtrlPos*/
		        /*GBH occupied->BrakeCtrlPos*/ BrakeCtrlPosition > 0 && occupied->brakes.distributor->Releaser() ) {
			    occupied->BrakeReleaser(0);
		    }
            break;
        }
        case TBrakeSystem::ElectroPneumatic: {
            while( occupied->brakes.operatingMode << 1 <= occupied->brakes.config.availableOperatingModes ) {
                occupied->brakes.operatingMode <<= 1;
            }
            if( occupied->EngineType == TEngineType::ElectricInductionMotor ) {
				if (occupied->brakes.config.driverValveType == TBrakeHandle::MHZ_EN57) {
					if (occupied->brakes.HandlePosition() < occupied->brakes.driverValve->GetPos(bh_FB))
						OK = occupied->BrakeLevelAdd(1.0);
				}
				else {
					OK = IncBrakeEIM();
				}
            }
            else if( occupied->brakes.driverValve->TimeEP == false ) {
                auto const initialbrakeposition { occupied->brakes.HandlePositionSmooth() };
                auto const AccMax { std::min( fBrake_a0[ 0 ] + 12 * fBrake_a1[ 0 ], occupied->brakes.blending.maxDeceleration ) };
                occupied->BrakeLevelSet(
                    std::lerp(
                        occupied->brakes.driverValve->GetPos( bh_EPR ),
                        occupied->brakes.driverValve->GetPos( bh_EPB ),
                        std::clamp( -AccDesired / AccMax * occupied->AIHintLocalBrakeAccFactor(), 0.0, 1.0 ) ) );
                OK = occupied->brakes.HandlePositionSmooth() != initialbrakeposition;
            }
            else if( occupied->brakes.HandlePositionSmooth() != occupied->brakes.driverValve->GetPos( bh_EPB ) ) {
                occupied->BrakeLevelSet( occupied->brakes.driverValve->GetPos( bh_EPB ) );
                if( occupied->brakes.driverValve->GetPos( bh_EPR ) - occupied->brakes.driverValve->GetPos( bh_EPN ) < 0.1 )
                    occupied->SwitchEPBrake( 1 ); // to nie chce działać
                OK = true;
            }
            else if( ( occupied->brakes.driverValve->GetPos( bh_EPR ) - occupied->brakes.driverValve->GetPos( bh_EPN ) < 0.1 )
                  && ( occupied->EpForce <= 0.0 )
                  && ( occupied->EPBrakeControlPowered() ) ) {
                // the handle already in the EP brake position, but the EP brake dropped out with the control's
                // supply (e.g. the EP fuse off in the running brake test): switch it on again
                occupied->SwitchEPBrake( 1 );
                OK = ( occupied->EpForce > 0.0 );
            }
            else
                OK = false;
            break;
        }
        default: { break; }
    }
    return OK;
}

bool TController::IncBrakeEIM()
{ // zwiększenie hamowania
	bool OK = false;
	switch (occupied->EIMCtrlType)
	{
        case 0: {
            if( occupied->brakes.blending.maxDeceleration != 9.81 ) {
                auto const maxpos{occupied->EIMCtrlEmergency() ? 0.9 : 1.0 };
                auto const brakelimit{ -2.2 * AccDesired / fMedAmax - 1.0}; //additional limit when hinted is too low
				auto const brakehinted{ -1.0 * occupied->AIHintLocalBrakeAccFactor() * AccDesired / fMedAmax }; //preffered by AI
                auto const brakeposition{ maxpos * std::clamp(std::max(brakelimit, brakehinted), 0.0, 1.0)};
                OK = brakeposition != occupied->brakes.IndependentPosition();
                occupied->brakes.SetIndependentPosition(brakeposition);
            }
            else {
                OK = occupied->IncLocalBrakeLevel( 1 );
            }
            break;
        }
        case 1: {
            OK = occupied->MainCtrlPos() > 0;
            if( OK )
                occupied->SetMainCtrlPos(0);
            break;
        }
        case 2: {
            // the braking position, above the emergency brake one where the controller has it
            auto const brakepos{1 + occupied->EIMCtrlEmergencyPositions()};
            OK = occupied->MainCtrlPos() > brakepos;
            if( OK )
                occupied->SetMainCtrlPos(brakepos);
            break;
        }
        case 3: {
            if( occupied->UniCtrlIntegratedLocalBrakeCtrl() ) {
                auto const brakepos{ universalpositions::FullBrake( *occupied ) };
                OK = occupied->MainCtrlPos() > brakepos;
                if( OK )
                    occupied->SetMainCtrlPos(brakepos);
            }
            else {
                OK = occupied->IncLocalBrakeLevel( 1 );
            }
            break;
        }
        default: {
            break;
        }
	}
	return OK;
}

// zmniejszenie siły hamowania
bool TController::DecBrake() {

    auto OK { false };
    switch( auto const bs {
                BrakeSystem == TBrakeSystem::ElectroPneumatic && ForcePNBrake ?
                    TBrakeSystem::Pneumatic :
                    BrakeSystem };
            bs ) {
        case TBrakeSystem::Individual: {
            auto const positionchange { 1 + std::floor( 0.5 + std::abs( AccDesired ) ) };
            OK = occupied->brakes.config.localKind == TLocalBrake::ManualBrake ? occupied->DecManualBrakeLevel(static_cast<int>(positionchange)) : occupied->DecLocalBrakeLevel(static_cast<float>(positionchange));
            break;
        }
        case TBrakeSystem::Pneumatic: {
            auto deltaAcc { -1.0 };
            if( fBrake_a0[0] != 0.0
             || fBrake_a1[0] != 0.0 ) {
                auto const pos_diff { ( is_dmu() ? 0.25 : 1.0 ) };
                // a distributor applied at all gives at least its minimum stage, about what the first position does, so
                // a position short of the first one brakes no weaker than that
                deltaAcc = -AccDesired * BrakeAccFactor() - ( fBrake_a0[ 0 ] + 4 * std::max( 0.0, BrakeCtrlPosition - pos_diff ) * fBrake_a1[ 0 ] );
            }
            if( uphillStart.IsHolding() ) {
                // starting uphill the train brake holds the train until the power does
                break;
            }
            if( ( BrakeCtrlPosition > 0.0 )
             && ( uphill_stop_hold() ) ) {
                // any release now raises the pipe, and a long train releases more than the handle is moved back, too late
                // to apply again before the train stands: keep the brake as it is, and the locomotive brake with it
                break;
            }
            if( brake_charge::holds_application(
                    bBrakeChargeHold, IsConsistCharged, occupied->Vel < EU07_AI_NOMOVEMENT, BrakeCtrlPosition ) ) {
                // the order to go came while the train still charges: released now, the wagons let go as their
                // reservoirs fill and the train stands on a locomotive brake that doesn't hold it. the locomotive
                // brake stays on with it
                break;
            }
		    if (deltaAcc < 0 && /*GBH occupied->BrakeCtrlPosR*/ BrakeCtrlPosition > 0) {
			    OK = /*occupied->*/ BrakeLevelAdd(-0.25);
			    if (BrakeCtrlPosition < 0.74)
				    /*occupied->*/ BrakeLevelSet(gbh_RP);
		    }
            // standing, the locomotive brake holds the train until its brakes are charged: off before, a train
            // released on a gradient rolls with no air to brake with. nor through DecBrakeEIM(), which takes it off
            // as well (the locomotive brake of a vehicle without the integrated handle)
            auto const holdlocomotive {
                ( false == IsConsistCharged )
             && ( occupied->Vel < EU07_AI_NOMOVEMENT ) };
            if( ( !OK ) && ( false == holdlocomotive ) ) {
                OK = occupied->DecLocalBrakeLevel(2);
            }
            if( ( !OK ) && ( false == holdlocomotive ) ) {
			    OK = DecBrakeEIM();
		    }
            break;
        }
        case TBrakeSystem::ElectroPneumatic: {
            if( occupied->EngineType == TEngineType::ElectricInductionMotor ) {
                if( occupied->brakes.config.driverValveType == TBrakeHandle::MHZ_EN57 ) {
                    if( occupied->brakes.HandlePosition() > occupied->brakes.driverValve->GetPos( bh_RP ) ) {
                        OK = occupied->BrakeLevelAdd( -1.0 );
                    }
                }
                else {
                    OK = DecBrakeEIM();
                }
            }
            else if( occupied->brakes.driverValve->TimeEP == false ) {
                auto const initialbrakeposition { occupied->brakes.HandlePositionSmooth() };
                auto const AccMax { std::min( fBrake_a0[ 0 ] + 12 * fBrake_a1[ 0 ], occupied->brakes.blending.maxDeceleration ) };
                occupied->BrakeLevelSet(
                    std::lerp(
                        occupied->brakes.driverValve->GetPos( bh_EPR ),
                        occupied->brakes.driverValve->GetPos( bh_EPB ),
                        std::clamp( -AccDesired / AccMax * occupied->AIHintLocalBrakeAccFactor(), 0.0, 1.0 ) ) );
                OK = occupied->brakes.HandlePositionSmooth() != initialbrakeposition;
            }
            else {
				OK = false;
				if (occupied->brakes.HandlePositionSmooth() != occupied->brakes.driverValve->GetPos(bh_EPR)) {
					occupied->BrakeLevelSet(occupied->brakes.driverValve->GetPos(bh_EPR));
					OK = true;
				}
				if (occupied->brakes.driverValve->GetPos(bh_EPR) - occupied->brakes.driverValve->GetPos(bh_EPN) < 0.1) {
					OK = OK || occupied->SwitchEPBrake(1);
				}
            }
            if( !OK ) {
                OK = occupied->DecLocalBrakeLevel( 2 );
            }
            break;
        }
        default: {
            break;
        }
    }
    return OK;
}

void TController::LapBrake() {

    if( occupied->brakes.driverValve->TimeEP ) {
        if( occupied->brakes.driverValve->GetPos( bh_EPR ) - occupied->brakes.driverValve->GetPos( bh_EPN ) < 0.1 ) {
            occupied->SwitchEPBrake( 0 );
        }
        else {
            occupied->BrakeLevelSet( occupied->brakes.driverValve->GetPos( bh_EPN ) );
        }
    }
}

void TController::ZeroLocalBrake() {

    // an independent brake the AI still asks for of a valve worked by time goes too: zeroed from outside the update (a
    // driver made passive), it would come back as the AI's own once the driver is active again
    independentBrakeAsked.reset();
    if( occupied->UniCtrlIntegratedLocalBrakeCtrl() ) {
        while( DecBrakeEIM() ) {
            // all work is done in the loop condition
        }
    }
    else {
        occupied->DecLocalBrakeLevel( LocalBrakePosNo );
    }
}

bool TController::DecBrakeEIM()
{ // zmniejszenie siły hamowania
	bool OK = false;
	switch (occupied->EIMCtrlType)
	{
        case 0: {
            if( occupied->brakes.blending.maxDeceleration != 9.81 ) {
                auto const desiredacceleration { ( occupied->Vel > EU07_AI_NOMOVEMENT ? AccDesired : std::max( 0.0, AccDesired ) ) };
                auto const brakeposition { std::clamp( -1.0 * occupied->AIHintLocalBrakeAccFactor() * desiredacceleration / occupied->brakes.blending.maxDeceleration, 0.0, 1.0 ) };
                OK = brakeposition != occupied->brakes.IndependentPosition();
                occupied->brakes.SetIndependentPosition(brakeposition);
            }
            else {
                OK = occupied->DecLocalBrakeLevel( 1 );
            }
            break;
        }
        case 1: {
            OK = occupied->MainCtrlPos() < 2;
            if( OK )
                occupied->SetMainCtrlPos(2);
            break;
        }
        case 2: {
            auto const neutralpos{occupied->MainCtrlNoPowerPos()};
            OK = occupied->MainCtrlPos() < neutralpos;
            if( OK )
                occupied->SetMainCtrlPos(neutralpos);
            break;
        }
        case 3: {
            OK = occupied->MainCtrlPos() < occupied->MainCtrlMaxDirChangePos();
            if( OK )
                occupied->SetMainCtrlPos(occupied->MainCtrlMaxDirChangePos());
            break;
        }
        default:
            break;
    }
	return OK;
}

bool TController::IncSpeed()
{ // zwiększenie prędkości; zwraca false, jeśli dalej się nie da zwiększać
    auto OK { false };
    if( holdsPowerOff() ) { return false; }
    switch (occupied->EngineType)
    {
    case TEngineType::None: // McZapkie-041003: wagon sterowniczy
        if (mvControlling->MainCtrlPosNo > 0) // jeśli ma czym kręcić
            drivingFlags.incSpeed = true; // ustawienie flagi jazdy
        return false;
    case TEngineType::ElectricSeriesMotor:
        if( pantographUnit->EnginePowerSource.SourceType == TPowerSource::CurrentCollector && runsWithoutCurrent() ) {
            // jazda bezprądowa: ustawiana eventami, z poziomu toru albo przed odcinkiem
            return false;
        }
        // TODO: move all fVoltage assignments to a single, more generic place
        if( mvControlling->EnginePowerSource.SourceType == TPowerSource::Accumulator ) {
            fVoltage = mvControlling->lowVoltage.BatteryVoltage();
        }
        if (!IsAnyMotorOverloadRelayOpen && !mvControlling->protection.PressureSwitchTripped() && (mvControlling->IsMainCtrlNoPowerPos() || mvControlling->lineContactors.IsClosed()) && (Ready || drivingFlags.press)) {
			// youBy polecił dodać 2012-09-08 v367
			// na pozycji 0 przejdzie, a na pozostałych będzie czekać, aż się załączą liniowe (zgaśnie DelayCtrlFlag)
			auto const usehighoverloadrelaythreshold{mvControlling->TrainType() != train_type::et42 // ET42 uses these variables for different purpose. TODO: fix this
			                                         && mvControlling->ImaxHi() > mvControlling->ImaxLo() && occupied->Vel < (mvControlling->IsMotorOverloadRelayHighThresholdOn() ? 30.0 : 20.0) &&
			                                         iVehicles - ControlledEnginesCount > 0
			                                         && mvControlling->Imax * mvControlling->EngineVoltage * ControlledEnginesCount /
			                                                    (fMass * (fAccGravity == 0.025 ? -0.01 : // prevent div/0
			                                                                                     fAccGravity - 0.025)) <
			                                                -2.8};
			// use series mode:
			// if high threshold is set for motor overload relay,
			// if the power station is heavily burdened,
			// if it generates enough traction force
			// to build up speed to 30/40 km/h for passenger/cargo train (10 km/h less if going uphill)
			auto const sufficienttractionforce{std::abs(mvControlling->Ft()) * ControlledEnginesCount > (IsHeavyCargoTrain ? 75 : 50) * 1000.0};
			auto const lightertrainacceleration{IsCargoTrain ? 0.06 : 0.09};
			auto const sufficientacceleration{AbsAccS >= (IsHeavyCargoTrain ? 0.03 : lightertrainacceleration)};
			auto const seriesmodefieldshunting{mvControlling->ScndCtrlPos() > 0 && mvControlling->RList[mvControlling->MainCtrlPos()].Bn == 1};
			auto const parallelmodefieldshunting{mvControlling->ScndCtrlPos() > 0 && mvControlling->RList[mvControlling->MainCtrlPos()].Bn > 1};
			auto const minvoltage{(pantographUnit->EnginePowerSource.SourceType == TPowerSource::CurrentCollector ? pantographUnit->EnginePowerSource.CollectorParameters.MinV : 0.0)};
			auto const maxvoltage{(pantographUnit->EnginePowerSource.SourceType == TPowerSource::CurrentCollector ? pantographUnit->EnginePowerSource.CollectorParameters.MaxV : 0.0)};
			auto const seriesmodevoltage{std::lerp(minvoltage, maxvoltage, IsHeavyCargoTrain ? 0.35 : 0.40)};
			auto const useseriesmode = mvControlling->Imax > mvControlling->ImaxLo() || true == usehighoverloadrelaythreshold || fVoltage < seriesmodevoltage ||
			                           (true == sufficientacceleration && true == sufficienttractionforce &&
			                            occupied->Vel <= (IsCargoTrain ? 40 : 30) + (seriesmodefieldshunting ? 5 : 0) - (fAccGravity < -0.025 ? 10 : 0));
			// when not in series mode use the first available parallel mode configuration until 50/60 km/h for passenger/cargo train
			// (if there's only one parallel mode configuration it'll be used regardless of current speed)
			auto const usefirstparallelmode{true == sufficientacceleration && true == sufficienttractionforce && occupied->Vel <= (IsCargoTrain ? 60 : 50) + (parallelmodefieldshunting ? 5 : 0)};
			auto const isparallelmodereached{usefirstparallelmode ? mvControlling->RList[mvControlling->MainCtrlPos()].Bn > 1 : mvControlling->MainCtrlPos() == mvControlling->MainCtrlPosNo};
			auto const usefieldshunting = mvControlling->lineContactors.IsClosed() && mvControlling->RList[mvControlling->MainCtrlPos()].R < 0.01 && false == mvControlling->IsScndCtrlLockedByMainCtrl() &&
			                              (useseriesmode ? mvControlling->RList[mvControlling->MainCtrlPos()].Bn == 1 : isparallelmodereached);

			// if needed enable high threshold for overload relay...
			if (mvControlling->TrainType() != train_type::et42)
			{ // ET42 uses these variables for different purpose. TODO: fix this
				if (usehighoverloadrelaythreshold)
				{
					if (mvControlling->Imax < mvControlling->ImaxHi())
					{
						// to enable this setting we'll typically need the main controller in series mode (which is not guaranteed)
						if (mvControlling->RList[mvControlling->MainCtrlPos()].Bn > 1)
						{
							if (false == mvControlling->IsScndCtrlNoPowerPos())
							{
								mvControlling->DecScndCtrl(2);
							}
							while (false == mvControlling->IsMainCtrlNoPowerPos() && mvControlling->RList[mvControlling->MainCtrlPos()].Bn > 1)
							{
								mvControlling->DecMainCtrl(1); // kręcimy nastawnik jazdy o 1 wstecz
							}
						}
						mvControlling->CurrentSwitch(true); // rozruch wysoki (za to może się ślizgać)
					}
				}
				// ...or disable high threshold for overload relay if no longer needed
				else
				{
					if (mvControlling->IsMotorOverloadRelayHighThresholdOn() && std::fabs(mvControlling->Im) < mvControlling->ImaxLo())
					{
						mvControlling->CurrentSwitch(false); // rozruch wysoki wyłącz
					}
				}
			}

			double Vs = 99999;
			if (usefieldshunting ? mvControlling->ScndCtrlPos() < mvControlling->ScndCtrlPosNo() : mvControlling->MainCtrlPos() < mvControlling->MainCtrlPosNo)
			{
				Vs = ESMVelocity(!usefieldshunting);
			}

			if (std::abs(mvControlling->Im) < (fReady < 0.4 ? mvControlling->Imin() : mvControlling->IminLo) || mvControlling->Vel > Vs)
			{
				// Ra: wywalał nadmiarowy, bo Im może być ujemne; jak nie odhamowany, to nie przesadzać z prądem
				if (usefieldshunting)
				{
					// to dać bocznik
					// engage the shuntfield only if there's sufficient power margin to draw from
					auto const sufficientpowermargin{fVoltage - seriesmodevoltage > (IsHeavyCargoTrain ? 100.0 : 75.0) * ControlledEnginesCount};

					OK = sufficientpowermargin ? mvControlling->IncScndCtrl(1) : true;
				}
				else
				{
					// jeśli ustawiony bocznik to bocznik na zero po chamsku
					if (mvControlling->ScndCtrlPos())
					{
						mvControlling->DecScndCtrl(2);
					}
					// kręcimy nastawnik jazdy
					// don't draw too much power;
					// keep from dropping into series mode when entering/using parallel mode, and from shutting down in the series mode
					auto const sufficientpowermargin{fVoltage -
					                                     (mvControlling->RList[std::min(mvControlling->MainCtrlPos() + 1, mvControlling->MainCtrlPosNo)].Bn == 1 ? minvoltage : seriesmodevoltage) >
					                                 (IsHeavyCargoTrain ? 100.0 : 75.0) * ControlledEnginesCount};

					OK = sufficientpowermargin && false == mvControlling->DelayCtrlFlag() ? mvControlling->IncMainCtrl(1) : true;
					// czekaj na 1 pozycji, zanim się nie włączą liniowe
					if (true == mvControlling->lineContactors.IsClosed())
					{
						drivingFlags.incSpeed = true;
					}
					else
					{
						drivingFlags.incSpeed = false;
					}

					if (mvControlling->Im == 0 && mvControlling->MainCtrlPowerPos() > 1)
					{
						// brak prądu na dalszych pozycjach
						// nie załączona lokomotywa albo wywalił nadmiarowy
						Need_TryAgain = true;
					}
				}
			}
			else
			{
				OK = false;
			}
		}
        break;
    case TEngineType::Dumb:
        if (!IsAnyMotorOverloadRelayOpen && (Ready || drivingFlags.press))
		{
			OK = IncSpeedEIM();
			if (!OK)
				OK = mvControlling->IncMainCtrl(1);
			if (!OK)
				OK = mvControlling->IncScndCtrl(1);
		}
		break;
    case TEngineType::DieselElectric:
        // up to the position which closes the line contactors the controller goes on; from it on, only with them closed
        // nor further up once the current of the motor groups is near the setting of their overcurrent relays (ai_notching)
        if (!IsAnyMotorOverloadRelayOpen && !mvControlling->protection.PressureSwitchTripped() && (mvControlling->IsUnderLineContactorsPosition() || mvControlling->lineContactors.IsClosed()) && (Ready || drivingFlags.press) &&
            motorAmmeter.advice() == ai_notching::step::up && overspeed_relay_advice() == ai_notching::step::up) {
			if (shuntByButton(*mvControlling, shuntButton)) {
				OK = true;
				break;
			}
			// youBy polecił dodać 2012-09-08 v367
			// na pozycji 0 przejdzie, a na pozostałych będzie czekać, aż się załączą liniowe (zgaśnie DelayCtrlFlag)
			OK = IncSpeedEIM();
			if (!OK)
				OK = mvControlling->IncMainCtrl(1);
			if (!OK)
				OK = mvControlling->IncScndCtrl(1);
		}
        break;
    case TEngineType::ElectricInductionMotor:
        if( multiple_traction::drives_wait_for_zero( *mvControlling ) ) {
            ZeroSpeed();
            break;
        }
        if( !IsAnyMotorOverloadRelayOpen && (Ready || drivingFlags.press || occupied->ShuntMode) ) {
			OK = IncSpeedEIM();
			if (mvControlling->SpeedCtrl() && mvControlling->lineBreaker.IsClosed())
			{
				// cruise control
				auto const couplinginprogress{true == drivingFlags.connect && true == OrderCurrentGet().HasAll(DriverOrder::connect)};
				auto const SpeedCntrlVel{(ActualProximityDist > std::max(50.0, fMaxProximityDist) || couplinginprogress ? VelDesired : min_speed(VelDesired, VelNext))};
				if (SpeedCntrlVel >= mvControlling->SpeedCtrlUnit.MinVelocity &&
				    SpeedCntrlVel - mvControlling->SpeedCtrlUnit.MinVelocity == quantize(SpeedCntrlVel - mvControlling->SpeedCtrlUnit.MinVelocity, mvControlling->SpeedCtrlUnit.VelocityStep))
				{
					SpeedCntrl(SpeedCntrlVel);
				}
				else if (SpeedCntrlVel > 0.1)
				{
					SpeedCntrl(0.0);
					mvControlling->DecScndCtrl(2);
				}
			}
		}
        break;
    case TEngineType::WheelsDriven:
        if (!mvControlling->CabActive)
            mvControlling->CabActivisation();
        if (sin(mvControlling->eAngle()) > 0)
            mvControlling->IncMainCtrl(static_cast<int>(3 + 3 * floor(0.5 + fabs(AccDesired))));
        else
            mvControlling->DecMainCtrl(static_cast<int>(3 + 3 * floor(0.5 + fabs(AccDesired))));
        break;
    case TEngineType::DieselEngine:
        if (mvControlling->ShuntModeAllow)
        { // dla 2Ls150 można zmienić tryb pracy, jeśli jest w liniowym i nie daje rady (wymaga zerowania kierunku)
            // mvControlling->ShuntMode=(OrderList[OrderPos]&Shunt)||(fMass>224000.0);
        }
		if (mvControlling->SpeedCtrl() && mvControlling->lineBreaker.IsClosed()) {// cruise control
            auto const couplinginprogress { true == drivingFlags.connect && true == OrderCurrentGet().HasAll(DriverOrder::connect) };
            auto const SpeedCntrlVel { (
                ActualProximityDist > std::max(50.0, fMaxProximityDist) || couplinginprogress ?
                    VelDesired :
                    min_speed( VelDesired, VelNext ) ) };
            if( SpeedCntrlVel >= mvControlling->SpeedCtrlUnit.MinVelocity
             && SpeedCntrlVel - mvControlling->SpeedCtrlUnit.MinVelocity == quantize(SpeedCntrlVel - mvControlling->SpeedCtrlUnit.MinVelocity, mvControlling->SpeedCtrlUnit.VelocityStep) ) {
                SpeedCntrl(SpeedCntrlVel);
            }
            else if (SpeedCntrlVel > 0.1) {
                SpeedCntrl(0.0);
                mvControlling->DecScndCtrl( 2 );
            }
		}
		if (mvControlling->EIMCtrlType > 0) {
			if (true == Ready)
			{
				bool max = mvControlling->Vel > mvControlling->diesel.fullEngageMinVelocity
				    	|| (mvControlling->SpeedCtrl() && mvControlling->ScndCtrlPos() > 0);
				DizelPercentage = max ? 100 : 1;
			}
			break;
		}
        else {
            if( true == Ready ) {
                if( mvControlling->Vel > mvControlling->diesel.fullEngageMinVelocity
                 && mvControlling->RList[mvControlling->MainCtrlPos()].Mn > 0 ) {
                    OK = mvControlling->IncMainCtrl( 1 );
                }
                if( mvControlling->RList[ mvControlling->MainCtrlPos() ].Mn == 0 ) {
                    OK = mvControlling->IncMainCtrl( 1 );
                }
            }
        }
        // TODO: move this check to a more suitable place, or scrap it
        if( false == mvControlling->lineBreaker.IsClosed() ) {
			using enum driver_hint;
			SpeedCntrl(0.0);
            mvControlling->DecScndCtrl( 2 );
            cue_action( linebreakerclose );
            cue_action( converteron );
            cue_action( compressoron );
        }
		break;
    default:
        break;
    }
    return OK;
}

void TController::ZeroSpeed( bool const Enforce ) {

    while( DecSpeed( Enforce ) ) {
        // all work is done in the loop condition
    }
}

bool TController::DecSpeed(bool force)
{ // zmniejszenie prędkości (ale nie hamowanie)
    bool OK = false; // domyślnie false, aby wyszło z pętli while
    switch (occupied->EngineType)
    {
    case TEngineType::None: // McZapkie-041003: wagon sterowniczy
        drivingFlags.incSpeed = false; // usunięcie flagi jazdy
        if (force && mvControlling->MainCtrlPosNo > 0) // przy aktywacji kabiny jest potrzeba natychmiastowego wyzerowania
		                                               // McZapkie-041003: wagon sterowniczy, np. EZT
			universalpositions::StepDown(*mvControlling, std::min(mvControlling->MainCtrlPowerPos(), 2));
        return false;
    case TEngineType::ElectricSeriesMotor:
        OK = mvControlling->DecScndCtrl(2); // najpierw bocznik na zero
        if (!OK)
            OK = mvControlling->DecMainCtrl( std::min( mvControlling->MainCtrlPowerPos(), 2 ) );
        break;
    case TEngineType::Dumb:
    case TEngineType::DieselElectric:
        OK = mvControlling->DecScndCtrl(2);
        if (!OK)
            OK = universalpositions::StepDown( *mvControlling, std::min( mvControlling->MainCtrlPowerPos(), 2 + mvControlling->MainCtrlPowerPos() / 2 ) );
        break;
	case TEngineType::ElectricInductionMotor:
		OK = DecSpeedEIM();
		break;
    case TEngineType::WheelsDriven:
        if (!mvControlling->CabActive)
            mvControlling->CabActivisation();
        if (sin(mvControlling->eAngle()) < 0)
            mvControlling->IncMainCtrl(static_cast<int>(3 + 3 * floor(0.5 + fabs(AccDesired))));
        else
            mvControlling->DecMainCtrl(static_cast<int>(3 + 3 * floor(0.5 + fabs(AccDesired))));
        break;
    case TEngineType::DieselEngine:
		if (mvControlling->EIMCtrlType > 0)
		{
			DizelPercentage = 0;
			if (force) {
				SpeedCntrl(0.0); //wylacz od razu tempomat
				mvControlling->DecScndCtrl(2);
			}
			if (VelDesired > 0.1 && mvControlling->SpeedCtrlUnit.MinVelocity > VelDesired) {
				SpeedCntrl(0.0); //wylacz od razu tempomat
				mvControlling->DecScndCtrl(2);
			}
			break;
		}

        if (mvControlling->Vel > mvControlling->diesel.fullEngageMinVelocity)
        {
            if (mvControlling->RList[mvControlling->MainCtrlPos()].Mn > 0)
                OK = mvControlling->DecMainCtrl(1);
        }
        else {
            // the first position keeps a loco creeping with the clutch slipping; asked to brake or for no power, that one
            // goes too, or it drives against the brake
            while( mvControlling->RList[mvControlling->MainCtrlPos()].Mn > 0
                && ( mvControlling->MainCtrlPowerPos() > 1 || AccDesired <= EU07_AI_NOACCELERATION )
                && mvControlling->DecMainCtrl( 1 ) ) {
                OK = true;
            }
        }
		if (force) { // przy aktywacji kabiny jest potrzeba natychmiastowego wyzerowania
			OK = mvControlling->DecMainCtrl(mvControlling->MainCtrlPowerPos() > 2 ? 2 : 1);
			SpeedCntrl(0.0); //wylacz od razu tempomat
			mvControlling->DecScndCtrl( 2 );
		}
        break;
    default:
        break;
    }
    return OK;
};

bool TController::IncSpeedEIM() {

    bool OK = false; // domyślnie false, aby wyszło z pętli while
    switch( mvControlling->EIMCtrlType ) {
        case 0:
            OK = mvControlling->IncMainCtrl( 1 );
            break;
        case 1:
            OK = mvControlling->MainCtrlPos() < 6;
            if( OK ) {
                mvControlling->SetMainCtrlPos(6);
            }
            break;
        case 2: {
            auto const powerpos{4 + mvControlling->EIMCtrlEmergencyPositions()};
            OK = mvControlling->MainCtrlPos() < powerpos;
            if( OK ) {
                mvControlling->SetMainCtrlPos(powerpos);
            }
            break;
        }
        default:
            break;
    }
    return OK;
}

bool TController::DecSpeedEIM( int const Amount )
{ // zmniejszenie prędkości (ale nie hamowanie)
	bool OK = false; // domyślnie false, aby wyszło z pętli while
    switch( mvControlling->EIMCtrlType ) {
        case 0: {
            OK = mvControlling->DecMainCtrl( Amount );
            break;
        }
        case 1: {
            OK = mvControlling->MainCtrlPos() > 4;
            if( OK ) {
                mvControlling->SetMainCtrlPos(4);
            }
            break;
        }
        case 2: {
            if( AccDesired > 0
             && mvControlling->SpeedCtrlUnit.IsActive
             && mvControlling->SpeedCtrlUnit.PowerStep > 0
             && mvControlling->SpeedCtrlUnit.DesiredPower > mvControlling->SpeedCtrlUnit.MinPower ) {
                mvControlling->SpeedCtrlPowerDec();
            }
            else {
                auto const holdpos{2 + mvControlling->EIMCtrlEmergencyPositions()};
                OK = mvControlling->MainCtrlPos() > holdpos;
                if( OK ) {
                    mvControlling->SetMainCtrlPos(holdpos);
                }
            }
            break;
        }
        default: {
            break;
        }
	}
	return OK;
}

void TController::BrakeLevelSet(double b)
{ // ustawienie pozycji hamulca na wartość (b) w zakresie od -2 do BrakeCtrlPosNo
  // jedyny dopuszczalny sposób przestawienia hamulca zasadniczego
	if (BrakeCtrlPosition == b)
		return; // nie przeliczać, jak nie ma zmiany
	BrakeCtrlPosition = std::clamp(b, (double)gbh_MIN, (double)gbh_MAX);
	fBrakeHeldTime = 0.0;
}

bool TController::BrakeLevelAdd(double b)
{ // dodanie wartości (b) do pozycji hamulca (w tym ujemnej)
  // zwraca false, gdy po dodaniu było by poza zakresem
	BrakeLevelSet(BrakeCtrlPosition + b);
	return b > 0.0 ? BrakeCtrlPosition < gbh_MAX :
		BrakeCtrlPosition > -1.0; // true, jeśli można kontynuować
}

// Ra: regulacja prędkości, wykonywana w każdym przebłysku świadomości AI
// ma dokręcać do bezoporowych i zdejmować pozycje w przypadku przekroczenia prądu
void TController::SpeedSet() {

    if( false == aiControlled ) { return; }

    switch (occupied->EngineType)
    {
    case TEngineType::None: { // McZapkie-041003: wagon sterowniczy
        if (mvControlling->MainCtrlPosNo > 0)
        { // jeśli ma czym kręcić
            auto const powerOff{ universalpositions::PowerOff( *mvControlling ) };
            // TODO: sprawdzanie innego czlonu //if (!FuseFlagCheck())
            if( false == drivingFlags.incSpeed ) {
                // przetok rozłączać od razu (no dependency on fActionTime)
                universalpositions::SwitchPowerOff( *mvControlling );
                if( fActionTime >= 0.0 ) {
                    fActionTime = -5.0; // niech trochę potrzyma
                }
            }
            else {
                // jak ma jechać
                if( fActionTime < 0.0 ) { break; }
                if( false == Ready )    { break; }

                if( occupied->DirActive > 0 ) {
                    occupied->DirectionForward(); //żeby EN57 jechały na drugiej nastawie
                }

                while( mvControlling->MainCtrlPos() < powerOff
                    && mvControlling->IncMainCtrl( 1 ) ) {
                    // from the braking positions of a controller with the emergency brake one
                }
                if( mvControlling->MainCtrlPos() > powerOff
                 && false == mvControlling->lineContactors.IsClosed() ) {
                    // jak niby jedzie, ale ma rozłączone liniowe to na zero i czekać na przewalenie kułakowego
                    universalpositions::StepDown( *mvControlling, 2 );
                }
                else {
                    // ruch nastawnika uzależniony jest od aktualnie ustawionej pozycji
                    switch( mvControlling->MainCtrlPos() - powerOff ) {
                        case 0:
                            if( mvControlling->MainCtrlActualPos > powerOff ) {
                                // jeśli kułakowy nie jest wyzerowany to czekać na wyzerowanie
                                break;
                            }
                            mvControlling->IncMainCtrl( 1 ); // przetok; bez "break", bo nie ma czekania na 1. pozycji
                        case 1:
                            if( VelDesired >= 20 )
                                mvControlling->IncMainCtrl( 1 ); // szeregowa
                        case 2:
                            if( VelDesired >= 50 )
                                mvControlling->IncMainCtrl( 1 ); // równoległa
                        case 3:
                            if( VelDesired >= 80 )
                                mvControlling->IncMainCtrl( 1 ); // bocznik 1
                        case 4:
                            if( VelDesired >= 90 )
                                mvControlling->IncMainCtrl( 1 ); // bocznik 2
                        case 5:
                            if( VelDesired >= 100 )
                                mvControlling->IncMainCtrl( 1 ); // bocznik 3
                            break;
                        default:
                            break;
                    }
                }
                if( mvControlling->MainCtrlPos() != powerOff ) // jak załączył pozycję
                {
                    fActionTime = -5.0; // niech trochę potrzyma
//                    mvControlling->AutoRelayCheck(); // sprawdzenie logiki sterowania
                }
            }
        }
        break;
    }
    case TEngineType::ElectricSeriesMotor: {
        break;
    }
    case TEngineType::Dumb: {
        break;
    }
    case TEngineType::DieselElectric: {
        break;
    }
    case TEngineType::ElectricInductionMotor: {
        break;
    }
    case TEngineType::DieselEngine: {
        // Ra 2014-06: "automatyczna" skrzynia biegów...
        auto const &motorparams { mvControlling->MotorParam[ mvControlling->ScndCtrlPos() ] };
        auto const velocity { ( mvControlling->ShuntMode ? mvControlling->AnPos() : 1.0 ) * mvControlling->Vel };
        if( false == motorparams.AutoSwitch ) {
            // gdy biegi ręczne
            // jak prędkość większa niż procent maksymalnej na danym biegu, wrzucić wyższy
            if( velocity > 0.75 * motorparams.mfi ) {
                // ...presuming there is a higher gear
                if( mvControlling->ScndCtrlPos() < mvControlling->ScndCtrlPosNo() ) {
                    universalpositions::StepDown( *mvControlling, 2 );
                    while( mvControlling->IncScndCtrl(1)
                        && mvControlling->MotorParam[mvControlling->ScndCtrlPos()].mIsat == 0.0 ) { // jeśli bieg jałowy to kolejny
                        // all work is done in the loop condition
                    }
                }
            }
            // jak prędkość mniejsza niż minimalna na danym biegu, wrzucić niższy
            else if( velocity < motorparams.fi && mvControlling->ScndCtrlPos() > 1 ) {
                // ... but ensure we don't switch all way down to 0
				universalpositions::StepDown(*mvControlling, 2);
				while (mvControlling->ScndCtrlPos() > 1 // repeat the entry check as we're working in a loop
				       && mvControlling->DecScndCtrl(1) && mvControlling->MotorParam[mvControlling->ScndCtrlPos()].mIsat == 0.0)
				{ // jeśli bieg jałowy to kolejny
					// all work is done in the loop condition
				}
			}
        }
        break;
    }
    default: {
        break;
    }
    } // enginetype
};

void TController::SpeedCntrl(double DesiredSpeed)
{
    if( false == mvControlling->SpeedCtrl() ) { return; }

	if (mvControlling->IsSpeedCtrlSeparate())
	{
		// a switch of its own, the secondary controller left to the field shunting (eu07/maszyna#69)
		if (DesiredSpeed < 0.1) {
			DesiredSpeed = 0;
		}
		mvControlling->SpeedCtrlSwitch(DesiredSpeed > 0);
		mvControlling->RunCommand(VehicleCommand::speedControl, DesiredSpeed, mvControlling->CabActive);
	}
	else if (mvControlling->EngineType == TEngineType::DieselEngine)
	{
		if (DesiredSpeed < 0.1) {
			mvControlling->DecScndCtrl(2);
			DesiredSpeed = 0;
        }
		else if (mvControlling->ScndCtrlPos() < 1) {
			mvControlling->IncScndCtrl(1);
		}
		mvControlling->RunCommand(VehicleCommand::speedControl, DesiredSpeed, mvControlling->CabActive);
	}
	else
	if (mvControlling->ScndCtrlPosNo() == 1)
	{
		mvControlling->IncScndCtrl(1);
		mvControlling->RunCommand(VehicleCommand::speedControl, DesiredSpeed, mvControlling->CabActive);
	}
	else if (mvControlling->ScndCtrlPosNo() > 1 && !occupied->SpeedCtrlTypeTime())
	{
		auto DesiredPos = static_cast<int>( 1 + mvControlling->ScndCtrlPosNo() * ((DesiredSpeed - 1.0) / mvControlling->Vmax()) );
        while( mvControlling->ScndCtrlPos() > DesiredPos && true == mvControlling->DecScndCtrl(1) ) { // all work is done in the condition loop
        }
        while( mvControlling->ScndCtrlPos() < DesiredPos && true == mvControlling->IncScndCtrl(1) ) { // all work is done in the condition loop
        }
	}

    if( mvControlling->SpeedCtrlUnit.PowerStep > 0 && mvControlling->IsSpeedCtrlEngaged() ) {
		while (mvControlling->SpeedCtrlUnit.DesiredPower < mvControlling->SpeedCtrlUnit.MaxPower)
		{
			mvControlling->SpeedCtrlPowerInc();
		}
	}
};

void TController::SetTimeControllers()
{
    // how the ai works the handles held for a time and the controllers of steps in time. nothing here is for the human driver, whose
    // hints name the effect to reach
    if( false == aiControlled || 0 == occupied->CabActive ) { return; }

	//1. Check the type of Main Brake Handle
    if( BrakeSystem == TBrakeSystem::Pneumatic || ForcePNBrake )
    {
		if (occupied->brakes.driverValve->Time)
		{
            auto const pressuredifference { occupied->brakes.driverValve->GetCP() - ( occupied->brakes.config.pipeHighPressure - BrakeCtrlPosition * 0.25*occupied->brakes.config.pipePressureRange ) };
			if (BrakeCtrlPosition > 0 && pressuredifference > 0.05)
				occupied->BrakeLevelSet(occupied->brakes.driverValve->GetPos(bh_FB));
			else if (BrakeCtrlPosition > 0 && pressuredifference < -0.05)
				occupied->BrakeLevelSet(occupied->brakes.driverValve->GetPos(bh_RP));
			else if (BrakeCtrlPosition == 0)
				occupied->BrakeLevelSet(occupied->brakes.driverValve->GetPos(bh_RP));
			else if (BrakeCtrlPosition == -1)
				occupied->BrakeLevelSet(occupied->brakes.driverValve->GetPos(bh_FS));
			else if (BrakeCtrlPosition == -2)
				occupied->BrakeLevelSet(occupied->brakes.driverValve->GetPos(bh_NP));
		}
        if( occupied->brakes.config.driverValveType == TBrakeHandle::FV4a ) {
            occupied->BrakeLevelSet( BrakeCtrlPosition );
        }
        if( occupied->brakes.config.driverValveType == TBrakeHandle::MHZ_K8P
         || occupied->brakes.config.driverValveType == TBrakeHandle::MHZ_EN57 ) {
            if( BrakeCtrlPosition == 0 ) {
                occupied->BrakeLevelSet( occupied->brakes.driverValve->GetPos( bh_RP ) );
            }
            else if( BrakeCtrlPosition == -1 ) {
                occupied->BrakeLevelSet( occupied->brakes.driverValve->GetPos( bh_FS ) );
            }
            else if( BrakeCtrlPosition == -2 ) {
                occupied->BrakeLevelSet( occupied->brakes.driverValve->GetPos( bh_NP ) );
            }
            else if( BrakeCtrlPosition > 4.5 ) {
                occupied->BrakeLevelSet( 10 );
            }
            else if( BrakeCtrlPosition > 3.70 ) {
                occupied->BrakeLevelSet( 9 );
            }
            else {
                occupied->BrakeLevelSet( round( ( BrakeCtrlPosition * 0.4 - 0.1 ) / 0.15 ) );
            }
		}
	}
	//2. Check the type of Secondary Brake Handle

	//3. Check the type od EIMCtrlType
    // not while the buffers are pressed in to uncouple: the driver has just taken this brake off, and with it put back on
    // the locomotive never reaches the wagons
    if( occupied->UniCtrlIntegratedLocalBrakeCtrl()
     && false == drivingFlags.press
     && occupied->brakes.IndependentPosition() > 0.95 ) {
        while( IncBrakeEIM() ) { /* all work is done in the loop condition */ }
    }

	//4. Check Speed Control System
	if (occupied->EngineType == TEngineType::ElectricInductionMotor && occupied->ScndCtrlPosNo() > 1 && occupied->SpeedCtrlTypeTime())
	{
		double SpeedCntrlVel =
			ActualProximityDist > std::max(50.0, fMaxProximityDist) ?
			VelDesired :
			min_speed(VelDesired, VelNext);
		SpeedCntrlVel = 10 * std::floor(SpeedCntrlVel*0.1);
		if (occupied->ScndCtrlPosNo() == 4)
		{
			if (occupied->NewSpeed() + 0.1 < SpeedCntrlVel)
				occupied->SetScndCtrlPos(3);
			if (occupied->NewSpeed() - 0.1 > SpeedCntrlVel)
				occupied->SetScndCtrlPos(1);
		}
	}
	//5. Check Main Controller in Dizels
	//5.1. Digital controller in DMUs with hydro
	if (mvControlling->EngineType == TEngineType::DieselEngine && mvControlling->EIMCtrlType == 3)
	{

        DizelPercentage_Speed = DizelPercentage; //wstepnie procenty
		auto MinVel{ std::min(mvControlling->torqueConverter.lockupSpeed, mvControlling->Vmax() / 6) }; //minimal velocity
		//when speed controll unit is active - start with the procedure
		if (mvControlling->SpeedCtrl() && mvControlling->ScndCtrlPos() > 0) {
			if (mvControlling->ScndCtrlPos() > 0 && mvControlling->Vel < 1 + mvControlling->SpeedCtrlUnit.StartVelocity && DizelPercentage > 0)
				DizelPercentage_Speed = 101; //keep last position to start
		}
		else if (VelDesired > MinVel) //more power for faster ride
		{
			auto const Factor{ 10 * mvControlling->Vmax() / (mvControlling->Vmax() + 3 * mvControlling->Vel) };
			auto DesiredPercentage{ std::clamp(
				VelDesired > mvControlling->Vel ? (VelDesired - mvControlling->Vel) / Factor : 0,
				0.0, 1.0) }; //correction for reaching desired velocity
			if (VelDesired < 0.5 * mvControlling->Vmax() //low velocity and reaching desired
				&& VelDesired - mvControlling->Vel < 10) {
				DesiredPercentage = std::min(DesiredPercentage, 0.75);
			}
			DizelPercentage_Speed = static_cast<int>( std::round(DesiredPercentage * DizelPercentage) );
		}
		else //slow acceleration during shunting wth minimal velocity
		{
			DizelPercentage_Speed = std::min(DizelPercentage, mvControlling->Vel < 0.99 * VelDesired ? 1 : 0);
		}

        auto const DizelActualPercentage { int(100.4 * mvControlling->EimicReal()) };

        auto const PosInc { mvControlling->MainCtrlPosNo };
        auto PosDec { universalpositions::PowerDown( *mvControlling ) };

        if( std::abs( DizelPercentage_Speed - DizelActualPercentage ) > 0 ) {

            if( DizelActualPercentage - DizelPercentage_Speed > 50
             || ( DizelPercentage_Speed == 0
               && DizelActualPercentage > 10 ) ) {
                //one position earlier should be fast decreasing
                PosDec = universalpositions::PowerDownFast( *mvControlling );
            }
            auto const DesiredPos { (
                DizelPercentage_Speed > DizelActualPercentage ?
                    PosInc :
                    PosDec ) };
            while( mvControlling->MainCtrlPos() > DesiredPos ) { mvControlling->DecMainCtrl( 1 ); }
            while( mvControlling->MainCtrlPos() < DesiredPos ) { mvControlling->IncMainCtrl( 1 ); }
		}
		if (BrakeCtrlPosition < 0.1) //jesli nie hamuje
			occupied->BrakeLevelSet(mvControlling->UniCtrlList[mvControlling->MainCtrlPos()].mode); //zeby nie bruzdzilo machanie zespolonym
	}
	//5.2. Analog direct controller
	else if (mvControlling->EngineType == TEngineType::DieselEngine && mvControlling->Vmax() > 30)
	{
		int MaxPos = mvControlling->MainCtrlPosNo;
		int MinPos = MaxPos;
		for (int i = MaxPos; i > 1 && mvControlling->RList[i].Mn > 0; i--) MinPos = i;
		if (MaxPos > MinPos && mvControlling->MainCtrlPos() > 0 && AccDesired > 0)
		{
			double Factor = 5 * mvControlling->Vmax() / (mvControlling->Vmax() + mvControlling->Vel);
			auto DesiredPos = static_cast<int>(MinPos + (MaxPos - MinPos)*(VelDesired > mvControlling->Vel ? (VelDesired - mvControlling->Vel) / Factor : 0));
			if (DesiredPos > MaxPos) DesiredPos = MaxPos;
			if (DesiredPos < MinPos) DesiredPos = MinPos;
			if (!mvControlling->SlippingWheels())
			{
				while (mvControlling->MainCtrlPos() > DesiredPos) mvControlling->DecMainCtrl(1);
				if (mvControlling->Vel>mvControlling->diesel.fullEngageMinVelocity)
				  while (mvControlling->MainCtrlPos() < DesiredPos) mvControlling->IncMainCtrl(1);
			}
		}
	}
    // 5.5 universal control for diesel electric vehicles
	if (mvControlling->EngineType == TEngineType::DieselElectric && mvControlling->EIMCtrlType == 3 && AccDesired >= 0.0 && mvControlling->lineContactors.IsClosed())
	{
        // NOTE: partial implementation for speedinc/dec
        // TBD, TODO: implement fully?
		auto const PosInc{mvControlling->MainCtrlPosNo};
		auto const settling{universalpositions::PowerSettling(*mvControlling)};

		auto const PosNoInc{AccDesired < AbsAccS - 0.05 ? settling.down : settling.keep};
		auto const DesiredPos{AccDesired > AbsAccS + 0.05 ? PosInc : PosNoInc};

		while (mvControlling->MainCtrlPos() > DesiredPos && mvControlling->DecMainCtrl(1))
		{
			// all work is done in the loop condition
		}
		while (mvControlling->MainCtrlPos() < DesiredPos && mvControlling->IncMainCtrl(1))
		{
			// all work is done in the loop condition
		}
	}
	//6. UniversalBrakeButtons
	//6.1. Checking flags for Over pressure
	if (std::abs(BrakeCtrlPosition - gbh_FS)<0.5) {
		UniversalBrakeButtons |= TUniversalBrake::ub_HighPressure | TUniversalBrake::ub_Overload;
	}
	else {
		UniversalBrakeButtons &= ~(TUniversalBrake::ub_HighPressure | TUniversalBrake::ub_Overload);
	}
	//6.2. Setting buttons
	for (int i = 0; i < 3; i++) {
		occupied->UniversalBrakeButton(i, UniversalBrakeButtons & occupied->brakes.config.universalButtonActions[i]);
	}
	//7. the independent brake valve worked by time, last: the checks above read the position the AI asks for
	workIndependentValveByTime();
};

// an independent brake valve worked by time (LocBrakeHandle=Knorr) sets how fast its cylinder fills, not the pressure:
// worked like the position of a valve that sets the pressure, it released until past the middle and filled seconds
// late. the AI moves it to fill, lap or release towards the pressure of the position it asks for, and has that
// position back for its own decisions at the next update (restoreIndependentValve())
void TController::workIndependentValveByTime()
{
    if( false == occupied->brakes.independentValve->Time ) { return; }
    // an asked position not yet put back is the AI's own; the handle's position is not
    if( false == independentBrakeAsked.has_value() ) {
        independentBrakeAsked = occupied->brakes.IndependentPosition();
    }
    auto const maxpressure { occupied->brakes.config.maxCylinderPressure[ 0 ] };
    occupied->brakes.SetIndependentPosition( time_brake_valve::HandlePosition(
        *independentBrakeAsked * maxpressure,
        occupied->brakes.independentValve->GetCP(),
        // braked with the train brake, what the cylinder has isn't too much of this one
        independentBrakeFillTime() > 0.0 ? occupied->brakes.cylinderPressure : 0.0,
        maxpressure / LocalBrakePosNo ) );
}

// the position of the independent brake the AI asked for, which workIndependentValveByTime() turned into the
// fill, lap or release of a valve worked by time
void TController::restoreIndependentValve()
{
    if( false == independentBrakeAsked.has_value() ) { return; }
    occupied->brakes.SetIndependentPosition( *independentBrakeAsked );
    independentBrakeAsked.reset();
}

// handing over, the handle of a valve worked by time stays at lap while it holds a pressure the AI asks for, and the asked position
// isn't put back: in the release half of the handle, it would let the cylinder down
void TController::handOverIndependentValve()
{
    if( false == independentBrakeAsked.has_value() ) { return; }
    occupied->brakes.SetIndependentPosition(
        time_brake_valve::HandOverPosition(
            *independentBrakeAsked * occupied->brakes.config.maxCylinderPressure[ 0 ],
            occupied->brakes.independentValve->GetCP() ) );
    independentBrakeAsked.reset();
}

// taking over, the handle of a valve worked by time isn't the AI's ask: anywhere up to the middle it releases, and
// above it the cylinder holds or fills to the pressure there is now
void TController::takeOverIndependentValve()
{
    if( false == occupied->brakes.independentValve->Time ) { return; }
    independentBrakeAsked = time_brake_valve::TakeOverPosition(
        occupied->brakes.IndependentPosition(),
        occupied->brakes.independentValve->GetCP(),
        occupied->brakes.config.maxCylinderPressure[ 0 ] );
}

// changing cab into another vehicle within the update, its handle of a valve worked by time isn't an ask either; set as
// the position asked for, SetTimeControllers() at the end of this update works the valve towards it
void TController::adoptIndependentValve()
{
    // an ask still held is that of the vehicle left
    independentBrakeAsked.reset();
    if( false == occupied->brakes.independentValve->Time ) { return; }
    occupied->brakes.SetIndependentPosition( time_brake_valve::TakeOverPosition(
        occupied->brakes.IndependentPosition(),
        occupied->brakes.independentValve->GetCP(),
        occupied->brakes.config.maxCylinderPressure[ 0 ] ) );
}

void TController::CheckTimeControllers()
{
    // the counterpart of SetTimeControllers(), for the ai alone as well
    if( false == aiControlled || 0 == mvControlling->CabActive ) { return; }

	//1. Check the type of Main Brake Handle
    if( BrakeSystem == TBrakeSystem::ElectroPneumatic && occupied->brakes.driverValve->TimeEP && !ForcePNBrake )
    {
		occupied->BrakeLevelSet(occupied->brakes.driverValve->GetPos(bh_EPN));
	}
    if( ( BrakeSystem == TBrakeSystem::Pneumatic || ForcePNBrake ) && occupied->brakes.driverValve->Time )
    {
		if (BrakeCtrlPosition > 0)
			occupied->BrakeLevelSet(occupied->brakes.driverValve->GetPos(bh_MB));
		else
			occupied->BrakeLevelSet(occupied->brakes.driverValve->GetPos(bh_RP));
	}
	//2. Check the type of Secondary Brake Handle

	//3. Check the type od EIMCtrlType
	if (occupied->EIMCtrlType > 0)
	{
		if (occupied->EIMCtrlType == 1) //traxx
		{
			// the position which holds would keep the power of before, with the cruise control drawing from it
			if (occupied->MainCtrlPos() > 3) occupied->SetMainCtrlPos(holdsPowerOff() ? 3 : 5);
			if (occupied->MainCtrlPos() < 3) occupied->SetMainCtrlPos(1);
		}
		else if (occupied->EIMCtrlType == 2) //elf
		{
			auto const emergencypositions{occupied->EIMCtrlEmergencyPositions()};
			if (occupied->eimic > 0) occupied->SetMainCtrlPos((holdsPowerOff() ? 2 : 3) + emergencypositions);
			if (occupied->eimic < 0) occupied->SetMainCtrlPos(2 + emergencypositions);
		}
	}
	//4. Check Speed Control System
	if (occupied->EngineType == TEngineType::ElectricInductionMotor && occupied->ScndCtrlPosNo() > 1 && occupied->SpeedCtrlTypeTime() && occupied->ScndCtrlPosNo() == 4)
	{
		occupied->SetScndCtrlPos(2);
	}

	//5. Check Main Controller in Dizels
	//5.1. Digital controller in DMUs with hydro
	if (mvControlling->EngineType == TEngineType::DieselEngine && mvControlling->EIMCtrlType == 3)
	{
		auto DizelActualPercentage = static_cast<int>( 100.4 * mvControlling->EimicReal() );
		auto const NeutralPos{universalpositions::PowerHold(*mvControlling)};
		if (BrakeCtrlPosition < 0.1) //jesli nie hamuje
		{
			if (DizelActualPercentage >= DizelPercentage_Speed && mvControlling->MainCtrlPos() > NeutralPos)
				while (mvControlling->MainCtrlPos() > NeutralPos) mvControlling->DecMainCtrl(1);
			if (DizelActualPercentage <= DizelPercentage_Speed && mvControlling->MainCtrlPos() < NeutralPos)
				while (mvControlling->MainCtrlPos() < NeutralPos) mvControlling->IncMainCtrl(1);
			occupied->BrakeLevelSet(mvControlling->UniCtrlList[mvControlling->MainCtrlPos()].mode); //zeby nie bruzdzilo machanie zespolonym
		}
	}
};
