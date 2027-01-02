/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the master and the secondary controllers, the automatic relay and the camshaft, the integrated controller, the speed control

#include "stdafx.h"
#include "physics/vehicle.h"
#include "physics/oerlikonest.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "simulation/simulation.h"
#include "vehicle/fieldshunting.h"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <functional>
#include <limits>
#include <utility>
#include <vector>
#include "physics/components/internal.h"
#include "physics/components/drive.h"

namespace
{

// the shunt controller at Position moved up by Speed: a notch, or from 2 on all the way to the Last position
int shuntRaised(int const Position, int const Last, int const Speed)
{
	if (Speed == 1)
		return Position + 1;
	if (Speed > 1)
		return Last; // takie chamskie, potem poprawie
	return Position;
}

// the shunt controller at Position moved down by Speed: a notch, or from 2 on all the way to zero
int shuntLowered(int const Position, int const Speed)
{
	if (Speed == 1)
		return Position - 1;
	if (Speed > 1)
		return 0; // takie chamskie, potem poprawie
	return Position;
}

// the speed control waits (Standby) with the master controller at Position below the last but two of Last, and works
// again past the last but one
bool speedCtrlStandby(bool const Standby, int const Position, int const Last)
{
	if (Position < Last - 2)
		return true;
	if (Position > Last - 1)
		return false;
	return Standby;
}

// the power the speed control without its regulator asks for: from the error of the speed, of twice the speed set from
// 250 km/h of Vmax on
double plainSpeedCtrlValue(double const Vmax, double const Wanted, double const Velocity)
{
	if (Vmax < 250)
		return std::clamp(0.5 * (Wanted - Velocity), -1.0, 1.0);
	return std::clamp(0.5 * (Wanted * 2 - Velocity), -1.0, 1.0);
}

} // namespace

// *************************************************************************************************
// queuedEU
// *************************************************************************************************

// *************************************************************************************************
// Q: 20160710
// zwiększenie nastawinika
// *************************************************************************************************

bool physics::Vehicle::IncMainCtrl(int CtrlSpeed)
{
	// basic fail conditions:
	if (MainCtrlPosNo <= 0 || CabActive == 0)
	{
		// nie ma sterowania
		return false;
	}
	if (trainType == train_type::et22 && scndCtrlPos != 0)
	{
		// w ET22 nie da się kręcić nastawnikiem przy włączonym boczniku
		return false;
	}
	if (trainType == train_type::emu && DirActive == 0)
	{
		// w EZT nie da się załączyć pozycji bez ustawienia kierunku
		return false;
	}

	bool OK = false;
	if (mainCtrlPos < MainCtrlPosNo)
	{
		OK = IncMainCtrlByEngine(CtrlSpeed);
	}
	else
	{ // mainCtrlPos>=MainCtrlPosNo
		if (true == CoupledCtrl)
		{
			// wspólny wał nastawnika jazdy i bocznikowania
			if (scndCtrlPos < scndCtrlPosNo)
			{ // 3<3 -> false
				++scndCtrlPos;
				OK = true;
			}
			else
			{
				OK = false;
			}
		}
	}

	if (true == OK)
	{
		ScndCtrlResistiveLockCheck(); // e.g. from the last series position on to the resistive parallel ones
		SendCtrlToNext(VehicleCommand::mainController, MainCtrlPosForCoupled(), CabActive); //???
		SendCtrlToNext(VehicleCommand::secondaryController, scndCtrlPos, CabActive);
	}

	// hunter-101012: poprawka
	// poprzedni warunek byl niezbyt dobry, bo przez to przy trzymaniu +
	// styczniki tkwily na tej samej pozycji (LastRelayTime byl caly czas 0 i rosl
	// po puszczeniu plusa)

	if (OK)
	{
		if (delayCtrlFlag)
		{
			if (lineContactors.TimeSinceSwitch() >= initialCtrlDelay && mainCtrlPos == 1)
				lineContactors.RestartSwitchTimer();
		}
		else if (lineContactors.TimeSinceSwitch() > CtrlDelay)
			lineContactors.RestartSwitchTimer();
	}
	return OK;
}

// a notch up, as the kind of the engine takes it; returns whether the controller moved
bool physics::Vehicle::IncMainCtrlByEngine(int const CtrlSpeed)
{
	return Drive().IncreaseMainController(*this, CtrlSpeed);
}

// a notch up of the series motors' controller: CtrlSpeed over 1 runs it to the first position without resistors;
// returns whether it moved as asked
bool physics::Vehicle::IncMainCtrlSeriesMotor(int const CtrlSpeed)
{
	bool OK = false;
	if (DirActive == 0)
	{
		return false;
	}

	if (CtrlSpeed > 1)
	{
		// szybkie przejœcie na bezoporow¹
		if (trainType == train_type::et40)
		{
			return false; // this means ET40 won't react at all to fast acceleration command. should it issue just IncMainCtrl(1) instead?
		}
		while (RList[mainCtrlPos].R > 0.0 && IncMainCtrl(1))
		{
			// all work is done in the loop header
		}
		OK = false; // shouldn't this be part of the loop above?
	}
	else
	{ // CtrlSpeed == 1
		++mainCtrlPos;
		OK = true;
		// NOTE: relay configuration was moved to compute_movement_
		if (Imax == imaxHi && RList[mainCtrlPos].Bn > 1 && trainType == train_type::et42)
		{
			--mainCtrlPos;
			OK = false;
		}
	}

	if (trainType == train_type::et42 && true == brakes.electrodynamic.on && mainCtrlPos > 20)
	{
		mainCtrlPos = 20;
		OK = false;
	}
	return OK;
}

// *****************************************************************************
// Q: 20160710
// zmniejszenie nastawnika
// *****************************************************************************
bool physics::Vehicle::DecMainCtrl(int CtrlSpeed)
{
	// basic fail conditions: nie ma sterowania, or no move asked for
	if (MainCtrlPosNo <= 0 || CabActive == 0 || CtrlSpeed == 0)
	{
		return false;
	}
	bool OK = false;
	if (mainCtrlPos > 0)
	{
		if (trainType != train_type::et22 || scndCtrlPos == 0) // Ra: ET22 blokuje nastawnik przy boczniku
		{
			if (CoupledCtrl && scndCtrlPos > 0)
			{
				scndCtrlPos--; // wspolny wal
				OK = true;
			}
			else
				OK = DecMainCtrlByEngine(CtrlSpeed);
		}
	}
	else if (EngineType == TEngineType::WheelsDriven)
		OK = AddPulseForce(-CtrlSpeed);
	else
		OK = false;

	if (OK)
	{
		ScndCtrlResistiveLockCheck(); // the shunt drops when the master controller leaves a resistance-free position
		/*OK:=*/SendCtrlToNext(VehicleCommand::mainController, MainCtrlPosForCoupled(), CabActive); // hmmmm...???!!!
		/*OK:=*/SendCtrlToNext(VehicleCommand::secondaryController, scndCtrlPos, CabActive);
	}
	// if OK then LastRelayTime:=0;
	// hunter-101012: poprawka
	if (OK)
	{
		if (delayCtrlFlag)
		{
			if (lineContactors.TimeSinceSwitch() >= initialCtrlDelay)
				lineContactors.RestartSwitchTimer();
		}
		else if (lineContactors.TimeSinceSwitch() > CtrlDownDelay)
			lineContactors.RestartSwitchTimer();
	}
	return OK;
}

// a notch down, as the kind of the engine takes it; returns whether the controller moved
bool physics::Vehicle::DecMainCtrlByEngine(int const CtrlSpeed)
{
	return Drive().DecreaseMainController(*this, CtrlSpeed);
}

// a notch down of the series motors' controller: CtrlSpeed over 1 runs it down to the first position without resistors
bool physics::Vehicle::DecMainCtrlSeriesMotor(int const CtrlSpeed)
{
	bool OK = false;
	if (CtrlSpeed == 1) /*and (scndCtrlPos=0)*/
	{
		mainCtrlPos--;
		OK = true;
	}
	else if (CtrlSpeed > 1) /*and (scndCtrlPos=0)*/
	{
		OK = true;
		if (RList[mainCtrlPos].R == 0) // Q: tu zrobilem = ;]
			DecMainCtrl(1);
		while (RList[mainCtrlPos].R > 0 && DecMainCtrl(1))
			; // takie chamskie, potem poprawie}
	}
	return OK;
}

bool physics::Vehicle::IsMainCtrlActualNoPowerPos() const
{
	// TODO: wrap controller pieces into a class for potential specializations, similar to brake subsystems
	return MainCtrlActualPos <= MainCtrlNoPowerPos();
}

bool physics::Vehicle::IsMainCtrlNoPowerPos() const
{
	// TODO: wrap controller pieces into a class for potential specializations, similar to brake subsystems
	return mainCtrlPos <= MainCtrlNoPowerPos();
}

bool physics::Vehicle::IsMainCtrlMaxPowerPos() const
{
	// TODO: wrap controller pieces into a class for potential specializations, similar to brake subsystems
	return mainCtrlPos == MainCtrlPosNo;
}

int physics::Vehicle::MainCtrlNoPowerPos() const
{

	switch (EIMCtrlType)
	{
	case 1:
	{
		return 3;
	}
	case 2:
	{
		return 3 + EIMCtrlEmergencyPositions();
	}
	case 3:
	{
		return UniCtrlNoPowerPos;
	}
	default:
	{
		return 0;
	}
	}
}

int physics::Vehicle::MainCtrlReturnPos() const
{
	if (EIMCtrlType != 3 || false == uniCtrlReturnPositions || mainCtrlPos < 0 || mainCtrlPos > MainCtrlPosNo)
	{
		return mainCtrlPos;
	}
	return std::clamp(UniCtrlList[mainCtrlPos].ReturnPosition, 0, MainCtrlPosNo);
}

int physics::Vehicle::MainCtrlPowerPos() const
{

	return mainCtrlPos - MainCtrlNoPowerPos();
}

int physics::Vehicle::EIMCtrlEmergencyPositions() const
{
	return (EIMCtrlType == 2 && eimCtrlMainEmergency) ? 1 : 0;
}

int physics::Vehicle::UniCtrlEmergencyPositions() const
{
	return (EIMCtrlType == 3 && uniCtrlEmergency != UniversalEmergency::none) ? 1 : 0;
}

bool physics::Vehicle::IsMainCtrlEmergencyLoop() const
{
	return mainCtrlPos < UniCtrlEmergencyPositions() && uniCtrlEmergency == UniversalEmergency::blending;
}

bool physics::Vehicle::IsMainCtrlEmergencyPos() const
{
	return mainCtrlPos < EIMCtrlEmergencyPositions() + UniCtrlEmergencyPositions();
}

int physics::Vehicle::MainCtrlPosForCoupled() const
{
	// the emergency brake itself reaches the train through the brake pipe, vented by the vehicle driven from
	return std::max(0, mainCtrlPos - EIMCtrlEmergencyPositions());
}

int physics::Vehicle::MainCtrlPosFromCoupled(int const Position) const
{
	return Position + EIMCtrlEmergencyPositions();
}

// *************************************************************************************************
// Q: 20160710
// zwiększenie bocznika
// *************************************************************************************************
bool physics::Vehicle::IncScndCtrl(int CtrlSpeed)
{
	bool OK = false;

	if (brakes.electrodynamic.on && trainType == train_type::et42 && CabActive != 0 && IsMainCtrlNoPowerPos() && scndCtrlPos == 0)
	{
		OK = DynamicBrakeSwitch(false);
	}
	else if (scndCtrlPosNo > 0 && CabActive != 0 && !(trainType == train_type::et42 && (Imax == imaxHi || (brakes.electrodynamic.on && MainCtrlPowerPos() > 0))))
	{
		//     if (RList[mainCtrlPos].R=0) and (mainCtrlPos>0) and (scndCtrlPos<ScndCtrlPosNo) and
		//     (not CoupledCtrl) then
		// otherwise nie mozna zmienic
		// TBD, TODO: refactor this validation as part of relay check routine (currently in tractionforce()
		// TBD, TODO: diesel electric engine utilize scndctrlactualpos like the other types?
		if (scndCtrlPos < scndCtrlPosNo && !CoupledCtrl && !IsScndCtrlLockedByMainCtrl() &&
		    !(EngineType == TEngineType::DieselElectric &&
		      (IsMainCtrlNoPowerPos() || fieldshunting::diesel_electric(autoRelayType, fieldShuntSwitch, autoRelayFlag) != fieldshunting::control::manual || ShuntMode || false == lineBreaker.IsClosed() ||
		       false == fieldShuntButtonCloses())))
		{
			scndCtrlPos = shuntRaised(scndCtrlPos, scndCtrlPosNo, CtrlSpeed);
			OK = true;
		}
		if (OK)
		{
			/*OK:=*/SendCtrlToNext(VehicleCommand::mainController, MainCtrlPosForCoupled(), CabActive); //???
			/*OK:=*/SendCtrlToNext(VehicleCommand::secondaryController, scndCtrlPos, CabActive);
		}
	}
	// otherwise nie ma sterowania
	// if OK then LastRelayTime:=0;
	// hunter-101012: poprawka
	if (OK && lineContactors.TimeSinceSwitch() > CtrlDelay)
		lineContactors.RestartSwitchTimer();

	if (OK && EngineType == TEngineType::ElectricInductionMotor && scndCtrlPosNo == 1 && mainCtrlPos > 0)
	{
		SpeedCtrlValue = Vel;
		if (EIMCtrlType == 0 && (SpeedCtrlAutoTurnOffFlag & 1) == 1)
		{
			MainCtrlActualPos = mainCtrlPos;
		}
		SpeedCtrlUnit.IsActive = true;
	}

	if (OK && speedCtrl && scndCtrlPos == 1 && EngineType == TEngineType::DieselEngine)
	{
		// NOTE: round() already adds 0.5, are the ones added here as well correct?
		SpeedCtrlValue = static_cast<double>(Round(Vel));
		SpeedCtrlUnit.IsActive = true;
	}

	return OK;
}

// *************************************************************************************************
// Q: 20160710
// zmniejszenie bocznika
// *************************************************************************************************
bool physics::Vehicle::DecScndCtrl(int CtrlSpeed)
{
	bool OK = false;

	if (IsMainCtrlNoPowerPos() && CabActive != 0 && trainType == train_type::et42 && scndCtrlPos == 0 && !brakes.electrodynamic.on && CtrlSpeed == 1)
	{
		// Ra: AI wywołuje z CtrlSpeed=2 albo gdy scndCtrlPos>0
		OK = DynamicBrakeSwitch(true);
	}
	else if (scndCtrlPosNo > 0 && CabActive != 0)
	{
		if (scndCtrlPos > 0 && !CoupledCtrl && (EngineType != TEngineType::DieselElectric || !autoRelayFlag) && !IsScndCtrlLockedByMainCtrl())
		{
			scndCtrlPos = shuntLowered(scndCtrlPos, CtrlSpeed);
			OK = true;
		}
		if (OK)
		{
			/*OK:=*/SendCtrlToNext(VehicleCommand::mainController, MainCtrlPosForCoupled(), CabActive); //???
			/*OK:=*/SendCtrlToNext(VehicleCommand::secondaryController, scndCtrlPos, CabActive);
		}
	}
	// if OK then LastRelayTime:=0;
	// hunter-101012: poprawka
	if (OK && lineContactors.TimeSinceSwitch() > CtrlDownDelay)
		lineContactors.RestartSwitchTimer();

	if (OK && EngineType == TEngineType::ElectricInductionMotor && scndCtrlPosNo == 1)
	{
		SpeedCtrlValue = 0;
		SpeedCtrlUnit.IsActive = false;
		if (SpeedCtrlUnit.ManualStateOverride)
		{
			eimic = 0.0;
		}
	}

	if (OK && speedCtrl && scndCtrlPos == 0 && EngineType == TEngineType::DieselEngine)
	{
		SpeedCtrlValue = 0;
		SpeedCtrlUnit.IsActive = false;
		if (SpeedCtrlUnit.ManualStateOverride)
		{
			eimic = 0.0;
		}
	}

	return OK;
}

// the driver's button of the shunting closes the contactors of its stage: always, without the button of ShuntButtonFirst;
// with it, on its positions of the master controller, the current relay released, running on all the motors
bool physics::Vehicle::fieldShuntButtonCloses() const
{
	if (false == fieldShuntButton.Enabled())
	{
		return true;
	}
	return scndCtrlPos == 0 && false == motorDisconnector.IsOn() && fieldShuntButton.Closes(mainCtrlPos, shuntRelay.IsBlocked());
}

physics::FieldShuntButton::Step physics::Vehicle::FieldShuntButtonStep(FieldShuntButton::Attempt const &Attempt) const
{
	using enum FieldShuntButton::Step;
	if (false == fieldShuntButton.Enabled() || scndCtrlPos > 0 || scndCtrlPosNo <= 0 || ShuntMode || motorDisconnector.IsOn() || false == lineContactors.IsClosed() ||
	    shuntRelay.IsBlocked() || MPTRelay[0].Iup <= 0.0)
	{
		return none;
	}
	// the speed he shunts from: higher once the relay has taken the field back
	auto const shuntingSpeed{(Attempt.refused ? FieldShuntButton::speedAgain : 1.0) * MPTRelay[0].Iup};
	if (mainCtrlPos > fieldShuntButton.config.lastPosition)
	{
		// back to the button only from the last position, once he can't notch further
		return mainCtrlPos == MainCtrlPosNo && std::abs(Vel) >= shuntingSpeed ? notchBack : none;
	}
	if (mainCtrlPos < fieldShuntButton.config.firstPosition || std::abs(Vel) < (Attempt.begun ? FieldShuntButton::speedKept : 1.0) * shuntingSpeed)
	{
		return none;
	}
	// with the engine still at the revolutions of a higher position the generator gives more than the position's voltage,
	// and the motors shunted then would take the current the relay picks up at
	return 60.0 * enrot <= DElist[mainCtrlPos].RPM + DieselGenerator::raiseSpeedBand ? press : wait;
}

bool physics::Vehicle::IsScndCtrlLockedByMainCtrl() const
{
	// ET21, ET22, EP09: the field shunting engages only on the resistance-free positions of the master controller (eu07/maszyna#402)
	return ScndCtrlResistiveLock && (IsMainCtrlNoPowerPos() || RList[mainCtrlPos].R >= 0.01);
}

void physics::Vehicle::ScndCtrlResistiveLockCheck()
{
	// the shunt controller, locked in both directions on zero and the resistive positions, would otherwise stay engaged there once the
	// master controller is taken back (or set from elsewhere, e.g. by the AI or another vehicle of the consist) with the shunt on
	if (scndCtrlPos > 0 && !CoupledCtrl && IsScndCtrlLockedByMainCtrl())
	{
		scndCtrlPos = 0;
	}
}

int physics::Vehicle::GetVirtualScndPos() const
{
	if (trainType == train_type::et42 && brakes.electrodynamic.on && !scndCtrlPos)
		return -1;
	return scndCtrlPos;
}

bool physics::Vehicle::IsScndCtrlNoPowerPos() const
{
	// TODO: refine the check on account of potential electric series vehicles with speed control
	return scndCtrlPos == 0 || true == speedCtrl;
}

bool physics::Vehicle::IsScndCtrlMaxPowerPos() const
{
	// TODO: refine the check on account of potential electric series vehicles with speed control
	return scndCtrlPos == scndCtrlPosNo || true == speedCtrl;
}

// *************************************************************************************************
// Q: 20160713
// Włączenie / wyłączenie automatycznego rozruchu
// *************************************************************************************************
bool physics::Vehicle::AutoRelaySwitch(bool State)
{
	bool ARS;
	if (autoRelayType == 2 && autoRelayFlag != State)
	{
		autoRelayFlag = State;
		ARS = true;
		SendCtrlToNext(VehicleCommand::autoRelaySwitch, int(State), CabActive);
	}
	else
		ARS = false;

	return ARS;
}

// *************************************************************************************************
// Q: 20160724
// Sprawdzenie warunków pracy automatycznego rozruchu
// *************************************************************************************************

bool physics::Vehicle::AutoRelayCheck(void)
{
	bool OK = false;

	auto const motorconnectorsoff{false == MotorConnectorsCheck()};

	// Ra 2014-06: dla SN61 nie działa prawidłowo
	// yBARC - rozlaczenie stycznikow liniowych
	if (motorconnectorsoff || (HasCamshaft ? IsMainCtrlActualNoPowerPos() : IsMainCtrlNoPowerPos()))
	{
		lineContactors.Open();
		if (false == brakes.electrodynamic.on)
		{
			Im = 0;
			Itot = 0;
			ResistorsFlag = false;
		}
	}

	// sprawdzenie wszystkich warunkow (AutoRelayFlag, AutoSwitch, Im<Imin)
	auto const ARFASI2{(false == autoRelayFlag || (motor_param(ScndCtrlActualPos).AutoSwitch && abs(Im) < imin))};
	auto const ARFASI{
	    (false == autoRelayFlag || (RList[MainCtrlActualPos].AutoSwitch && abs(Im) < imin) || (!RList[MainCtrlActualPos].AutoSwitch && RList[MainCtrlActualPos].Relay < mainCtrlPos))};
	// brak PSR                   na tej pozycji działa PSR i prąd poniżej progu
	// na tej pozycji nie działa PSR i pozycja walu ponizej
	//                         chodzi w tym wszystkim o to, żeby można było zatrzymać rozruch na
	//                         jakiejś pozycji wpisując Autoswitch=0 i wymuszać
	//                         przejście dalej przez danie nastawnika na dalszą pozycję - tak to do
	//                         tej pory działało i na tym się opiera fizyka ET22-2k
	{
		if (lineContactors.IsClosed())
		{
			if (RList[MainCtrlActualPos].R == 0 && (ScndCtrlActualPos > 0 || scndCtrlPos > 0) && (!CoupledCtrl || RList[MainCtrlActualPos].Relay == mainCtrlPos))
			{ // zmieniaj scndctrlactualpos
				OK = AutoRelayShuntStep(ARFASI2);
			}
			else
			{ // zmieniaj mainctrlactualpos
				OK = AutoRelayMainStep(ARFASI);
			}
		}
		else // not StLinFlag
		{
			OK = AutoRelayLineContactorsStep(motorconnectorsoff);
		}
		if (OK)
			lineContactors.RestartSwitchTimer();

		return OK;
	}
}

// a step of the shunt field on a position without resistors, up or down to the second controller
bool physics::Vehicle::AutoRelayShuntStep(bool const ARFASI2)
{
	bool OK = false;
		// scnd bez samoczynnego rozruchu
		if (ScndCtrlActualPos < scndCtrlPos)
		{
			if (lineContactors.TimeSinceSwitch() > CtrlDelay && ARFASI2)
			{
				++ScndCtrlActualPos;
				SetFlag(soundFlag, sound::shuntfield);
				OK = true;
			}
		}
		else if (ScndCtrlActualPos > scndCtrlPos)
		{
			if (lineContactors.TimeSinceSwitch() > CtrlDownDelay && trainType != train_type::emu)
			{
				--ScndCtrlActualPos;
				SetFlag(soundFlag, sound::shuntfield);
				OK = true;
			}
		}
		else
			OK = false;
	return OK;
}

// a step of the main controller's relays, up or down to its position, or the shunt field off on the resistors
bool physics::Vehicle::AutoRelayMainStep(bool const ARFASI)
{
	bool OK = false;
	// running backwards, the motors don't get joined in more branches than allowed (the series connection
	// alone, usually); the camshaft still goes back down from there (eu07/maszyna#393: it stayed where it
	// was, the line contactors closed, whatever the driver did with the master controller)
	// main bez samoczynnego rozruchu
	if (auto const backwardslimit{DirActive < 0 && trainType != train_type::pseudodiesel && RList[MainCtrlActualPos + 1].Bn > BackwardsBranchesAllowed};
	    false == backwardslimit && MainCtrlActualPos < std::size(RList) - 1 // crude guard against running out of current fixed table
	    && (RList[MainCtrlActualPos].Relay < mainCtrlPos || (RList[MainCtrlActualPos + 1].Relay == mainCtrlPos && MainCtrlActualPos < RlistSize) ||
	        (trainType == train_type::et22 && delayCtrlFlag)))
	{
		OK = AutoRelayMainUp(ARFASI);
	}
	else if (RList[MainCtrlActualPos].Relay > mainCtrlPos)
	{
		OK = AutoRelayMainDown();
	}
	else if (RList[MainCtrlActualPos].R > 0 && ScndCtrlActualPos > 0)
	{
		if (lineContactors.TimeSinceSwitch() > CtrlDownDelay)
		{
			--ScndCtrlActualPos; // boczniki nie dzialaja na poz. oporowych
			SetFlag(soundFlag, sound::shuntfield);
			OK = true;
		}
	}
	else
		OK = false;
	return OK;
}

// a step of the main relays up to the controller's position, at once to the parallel position without resistors
// on a fast serial circuit (303E); returns whether the relays moved, never into parallel with the overload relay high
bool physics::Vehicle::AutoRelayMainUp(bool const ARFASI)
{
	bool OK = false;
	// prevent switch to parallel mode if motor overload relay is set to high threshold mode
	if (IsMotorOverloadRelayHighThresholdOn() && RList[MainCtrlActualPos + 1].Bn > 1)
	{
		return false;
	}

	if (RList[mainCtrlPos].R == 0 && mainCtrlPos > 0 && mainCtrlPos != MainCtrlPosNo && FastSerialCircuit == 1)
	{
		// szybkie wchodzenie na bezoporowa (303E)
		// MainCtrlActualPos:=mainCtrlPos; //hunter-111012:
		++MainCtrlActualPos;
		if (mainCtrlPos - MainCtrlActualPos == 1)
		{
			// HACK: ensure we play only single sound of basic relays for entire trasition; return false
			// for all but last step despite configuration change, to prevent playback of the basic relay sound
			// TBD, TODO: move the basic sound event here and enable it with call parameter
			OK = true;
		}
		if (RList[MainCtrlActualPos].R == 0)
		{
			SetFlag(soundFlag, sound::parallel | sound::loud);
			OK = true;
		}
	}
	else if (lineContactors.TimeSinceSwitch() > CtrlDelay && ARFASI)
	{
		OK = AutoRelayMainNotchUp();
	}
	return OK;
}

// a notch up of the main relays after their delay, through the group switch of the ET22, and the sounds of the
// parallel positions; returns whether they moved
bool physics::Vehicle::AutoRelayMainNotchUp()
{
	bool OK = false;
	if (trainType == train_type::et22 && mainCtrlPos > 1 && (RList[MainCtrlActualPos].Bn < RList[MainCtrlActualPos + 1].Bn || delayCtrlFlag))
	{
		// et22 z walem grupowym
		if (!delayCtrlFlag) // najpierw przejscie
		{
			++MainCtrlActualPos;
			delayCtrlFlag = true; // tryb przejscia
			OK = true;
		}
		else if (lineContactors.TimeSinceSwitch() > 4 * CtrlDelay) // przejscie
		{

			delayCtrlFlag = false;
			OK = true;
		}
	}
	else // nie ET22 z wałem grupowym
	{
		++MainCtrlActualPos;
		OK = true;
	}
	//---------
	// hunter-111211: poprawki
	if (MainCtrlActualPos > 0)
	{
		if (RList[MainCtrlActualPos].R == 0 && MainCtrlActualPos != MainCtrlPosNo)
		{
			// wejscie na bezoporowa
			SetFlag(soundFlag, sound::parallel | sound::loud);
		}
		else if (RList[MainCtrlActualPos].R > 0 && RList[MainCtrlActualPos - 1].R == 0)
		{
			// wejscie na drugi uklad
			SetFlag(soundFlag, sound::parallel);
		}
	}
	return OK;
}

// a step of the main relays down to the controller's position; returns whether they moved
bool physics::Vehicle::AutoRelayMainDown()
{
	bool OK = false;
	if (RList[mainCtrlPos].R == 0 && mainCtrlPos > 0 && !(mainCtrlPos == MainCtrlPosNo) && FastSerialCircuit == 1)
	{
		// szybkie wchodzenie na bezoporowa (303E)
		// MainCtrlActualPos:=mainCtrlPos; //hunter-111012:
		--MainCtrlActualPos;
		OK = true;
		if (RList[MainCtrlActualPos].R == 0)
		{
			SetFlag(soundFlag, sound::parallel);
		}
	}
	else if (lineContactors.TimeSinceSwitch() > CtrlDownDelay)
	{
		if (trainType != train_type::emu) // tutaj powinien być tryb sterowania wałem
		{
			--MainCtrlActualPos;
			OK = true;
		}
		// hunter-111211: poprawki
		if (MainCtrlActualPos > 0 && RList[MainCtrlActualPos].R == 0)
		{
			// dzwieki schodzenia z bezoporowej}
			SetFlag(soundFlag, sound::parallel);
		}
	}
	return OK;
}

// the line contactors closed at the first position, or, open, the camshaft run back to zero
bool physics::Vehicle::AutoRelayLineContactorsStep(bool const motorconnectorsoff)
{
	bool OK = false;
	// ybARC - zalaczenie stycznikow liniowych
	if (false == motorconnectorsoff && MainCtrlActualPos == 0 && (trainType == train_type::emu || HasCamshaft ? MainCtrlPowerPos() > 0 : MainCtrlPowerPos() == 1))
	{

		delayCtrlFlag = true;
		if (lineContactors.TimeSinceSwitch() >= initialCtrlDelay)
		{
			lineContactors.Close();
			MainCtrlActualPos = 1;
			delayCtrlFlag = false;
			SetFlag(soundFlag, sound::relay | sound::loud);
			OK = true;
		}
	}
	else
	{
		delayCtrlFlag = false;
	}

	if (false == lineContactors.IsClosed() && (MainCtrlActualPos > 0 || ScndCtrlActualPos > 0))
	{
		OK |= CamshaftRunDown();
	}
	return OK;
}

// the camshaft, the line contactors open, run back to its zero position a step at a time, or at once without one;
// returns whether it moved
bool physics::Vehicle::CamshaftRunDown()
{
	bool OK = false;

	if (CoupledCtrl)
	{

		if (trainType == train_type::emu)
		{
			OK = CamshaftRunDownEMU();
		}
		else if (lineContactors.TimeSinceSwitch() > CtrlDownDelay) // wal kulakowy dwukierunkowy
		{
			if (ScndCtrlActualPos > 0)
			{
				--ScndCtrlActualPos;
				SetFlag(soundFlag, sound::shuntfield);
			}
			else
			{
				--MainCtrlActualPos;
			}
			OK = true;
		}
	}
	else if (HasCamshaft)
	{
		// wal kulakowy dwukierunkowy
		if (lineContactors.TimeSinceSwitch() > CtrlDownDelay)
		{
			if (MainCtrlActualPos > 0)
			{
				--MainCtrlActualPos;
			}
			ScndCtrlActualPos = 0;
			OK = true;
		}
	}
	else
	{
		MainCtrlActualPos = 0;
		ScndCtrlActualPos = 0;
		OK = true;
	}
	return OK;
}

// the one way camshaft of the EN57 run on to its end and round to zero; returns whether it moved
bool physics::Vehicle::CamshaftRunDownEMU()
{
	bool OK = false;
	// EN57 wal jednokierunkowy calosciowy
	if (MainCtrlActualPos == 1)
	{

		MainCtrlActualPos = 0;
		OK = true;
	}
	else
	{

		if (lineContactors.TimeSinceSwitch() > CtrlDownDelay)
		{

			if (MainCtrlActualPos < RlistSize)
			{
				// dojdz do konca
				++MainCtrlActualPos;
			}
			else if (ScndCtrlActualPos < scndCtrlPosNo)
			{
				// potem boki
				++ScndCtrlActualPos;
				SetFlag(soundFlag, sound::shuntfield);
			}
			else
			{
				// i sie przewroc na koniec
				MainCtrlActualPos = 0;
				ScndCtrlActualPos = 0;
			}
			OK = true;
		}
	}
	return OK;
}

bool physics::Vehicle::MotorConnectorsCheck()
{

	// hunter-111211: wylacznik cisnieniowy
	// (on some vehicles it watches the brake pipe alone)
	protection.UpdatePressureSwitch(brakes.cylinderPressure, brakePipe.Pressure());

	if (true == protection.PressureSwitchTripped() && false == protection.config.excitationOnly)
	{
		return false;
	}

	// a line breaker closed ahead of the pantographs holds without voltage; what cuts the motors off there is its
	// undervoltage relay, which elsewhere opens the line breaker
	auto const undervoltage{lineBreaker.config.pantographsRequireIt && false == protection.UndervoltageHolds()};

	auto const connectorsoff{false == lineBreaker.IsClosed() || undervoltage || true == FuseFlag || true == lineContactors.IsForcedOpen() || DirActive == 0};

	return false == connectorsoff && LineContactorsInterlockReleased();
}

bool physics::Vehicle::LineContactorsInterlockReleased() const
{
	switch (lineContactors.config.interlock)
	{
	case line_contactors_interlock::converter:
		// the converter of this very vehicle, not the 110 V of the trainset: a section with its fans off doesn't start
		return converter.IsRunning();
	case line_contactors_interlock::motor_blowers:
		return std::ranges::all_of(MotorBlowers, [this](auto const &Blower) {
			if (Blower.min_start_velocity < 0)
			{
				return Blower.is_active;
			}
			// a blower which starts with the speed and the motor current (MotorBlowersStartVelocity) can't run before
			// the contactors close, nor after a stop longer than it keeps running for: it's enough that it's
			// switched on and has power, so it starts once the vehicle moves
			return MotorBlowerPowerIsAvailable(Blower) && false == Blower.is_disabled && (Blower.start_type == start_t::manual ? Blower.is_enabled : true);
		});
	default:
		return true;
	}
}
namespace
{

// the setting of the universal controller one UniCtrlValStep further from Value towards Limit, never past it
double next_uc_step(double const Value, double const Limit, double const Step)
{
	constexpr double epsilon{1e-6};
	if (Limit > Value)
	{
		return std::min((std::floor(Value / Step + epsilon) + 1.0) * Step, Limit);
	}
	return std::max((std::ceil(Value / Step - epsilon) - 1.0) * Step, Limit);
}

// the universal controller with UniCtrlValStep: the setting the continuous ramp got to (Ramped) turned into whole steps.
// a move of the controller onto a position which changes the setting makes one step at once, the ramp then one step each
// time it covers a step's length; the steps stop at the position's set value (or its bound, past which the ramp doesn't go)
double stepped_uc_value(double const Current, double const Ramped, TUniversalCtrl const &Position, double const Step, bool const Moved, double &Progress)
{
	if (Moved)
	{
		Progress = 0.0;
	}
	double const delta{Ramped - Current};
	if (std::abs(delta) < 1e-9)
	{
		Progress = 0.0;
		return Ramped;
	}
	double limit{0.0};
	if (delta > 0.0)
	{
		limit = Position.SetCtrlVal > Current ? Position.SetCtrlVal : Position.MaxCtrlVal;
	}
	else
	{
		limit = Position.SetCtrlVal < Current ? Position.SetCtrlVal : Position.MinCtrlVal;
	}
	Progress = Moved ? Step : Progress + std::abs(delta);
	double value{Current};
	bool reached{std::abs(value - limit) < 1e-9};
	while (!reached && Progress >= Step - 1e-9)
	{
		value = next_uc_step(value, limit, Step);
		Progress -= Step;
		reached = std::abs(value - limit) < 1e-9;
	}
	if (reached)
	{
		Progress = 0.0;
	}
	// added after the move to std::clamp: bounds given the other way round are put in order, as master did it
	auto const [lowest, highest] = std::minmax(Position.MinCtrlVal, Position.MaxCtrlVal);
	return std::clamp(value, lowest, highest);
}

} // namespace

void physics::Vehicle::CheckEIMIC(double dt)
{
	double offset = EIMCtrlAdditionalZeros ? 1.0 : 0.0;
	double multiplier = (eimCtrlEmergency ? 1.0 : 0.0) + offset;
	// gdy SplitEDPneumaticBrake jest wlaczone, sterowanie ujemne (hamowanie ED) bierzemy
	// z osobnego nastawnika DynamicBrakeCtrl, a nie z hamulca pomocniczego (LocalBrake).
	// Dodatkowo zapotrzebowanie ED jest ograniczone przez strefe Vh0..Vh1: powyzej Vh1 - pelny ED,
	// pomiedzy Vh1 a Vh0 - liniowe zanikanie, ponizej Vh0 - zerowe (brak hamowania pneumatycznego
	// jako uzupelnienia, poniewaz LocalBrake jest oddzielny i operuje wylacznie pneumatyka).
	double brakeDemand = brakes.electrodynamic.splitFromPneumatic ? DynamicBrakeRatio() : LocalBrakeRatio();
	if (brakes.electrodynamic.splitFromPneumatic)
	{
		double const vh0 = inductionMotor.braking.offSpeed;
		double const vh1 = inductionMotor.braking.fullSpeed;
		if (vh1 > vh0 + 0.001)
		{
			double const vhRamp = std::clamp((Vel - vh0) / (vh1 - vh0), 0.0, 1.0);
			brakeDemand *= vhRamp;
		}
	}
	switch (EIMCtrlType)
	{
	case 0:
		EIMICFromController(brakeDemand, offset, multiplier);
		break;
	case 1:
		EIMICFromSteps(dt);
		break;
	case 2:
		EIMICFromFourPositions(dt);
		break;
	case 3:
		EIMICFromUniversalController(dt, brakeDemand);
		break;
	default:
		break;
	}
	if (brakes.config.independentTraxx)
	{
		EIMICTraxxLocalBrake(dt);
	}

	EIMICLimit();
}

// the controller (EIMCtrlType 0): the position of the main controller, or the analog one, or the brake asked
void physics::Vehicle::EIMICFromController(double const brakeDemand, double const offset, double const multiplier)
{
	if (brakeDemand > 0.01)
	{
		eimic = -brakeDemand;
	}
	else if (eimicAnalog > 0.01)
	{
		eimic = eimicAnalog;
	}
	else
	{
		eimic = (double)mainCtrlPos / (double)MainCtrlPosNo;
	}
	if (EIMCtrlAdditionalZeros || eimCtrlEmergency)
	{
		if (eimic > 0.001)
			eimic = std::max(0.002, eimic * (double)MainCtrlPosNo / ((double)MainCtrlPosNo - offset) - offset / ((double)MainCtrlPosNo - offset));
		if (eimic < -0.001 && brakes.config.driverValveType != TBrakeHandle::MHZ_EN57)
			eimic = std::min(-0.002, eimic * (double)LocalBrakePosNo / ((double)LocalBrakePosNo - multiplier) + offset / ((double)LocalBrakePosNo - multiplier));
	}
	if (eimic > 0.001 && SpeedCtrlUnit.IsActive)
		eimic = std::max(eimic, SpeedCtrlUnit.MinPower);
}

// EIMCtrlType 1: the positions B+ to TMax move the value at a steady pace
void physics::Vehicle::EIMICFromSteps(double dt)
{
	switch (mainCtrlPos)
	{
	case 0: // B+
		eimic -= std::clamp(1.0 + eimic, 0.0, dt * 0.14); // odejmuj do -1
		break;
	case 1: // B
		eimic -= std::clamp(0.0 + eimic, 0.0, dt * 0.14); // odejmuj do 0
		break;
	case 2: // B-
	case 3: // 0
	case 4: // T-
		eimic -= std::clamp(0.0 + eimic, 0.0, dt * 0.14); // odejmuj do 0
		eimic += std::clamp(0.0 - eimic, 0.0, dt * 0.14); // dodawaj do 0
		break;
	case 5: // T
		eimic += std::clamp(0.0 - eimic, 0.0, dt * 0.14); // dodawaj do 0
		break;
	case 6: // T+
		eimic += std::clamp(1.0 - eimic, 0.0, dt * 0.14); // dodawaj do 1
		break;
	case 7: // TMax
		eimic += std::clamp(1.0 - eimic, 0.0, dt * 0.14); // dodawaj do 1, max
		break;
	default:
		break;
	}
	if (mainCtrlPos >= 3 && eimic < 0)
		eimic = 0;
	if (mainCtrlPos <= 3 && eimic > 0)
		eimic = 0;
}

// EIMCtrlType 2: the position 0 brakes in full at once, and so does the emergency brake position below it, where the
// controller has one; the positions 1 to 4 move the value towards -1, 0 or 1, from the controller's delay on. the full braking
// stays in the positions 1 and 2 and goes down in 3 (eu07/maszyna#738)
void physics::Vehicle::EIMICFromFourPositions(double dt)
{
	if (mainCtrlPos <= EIMCtrlEmergencyPositions())
	{
		// full braking at once. the brake pipe is vented by UpdatePipePressure(), in the emergency brake position only
		eimic = -1.0;
	}
	else if (MainCtrlActualPos != mainCtrlPos || lineContactors.TimeSinceSwitch() > initialCtrlDelay)
	{
		double delta = MainCtrlActualPos == mainCtrlPos ? dt * CtrlDelay : 0.01;
		// the positions below are those of the controller without the emergency brake position
		switch (mainCtrlPos - EIMCtrlEmergencyPositions())
		{
		case 1:
			eimic -= safe_clamp(1.0 + eimic, 0.0, delta); // odejmuj do -1
			if (eimic > 0)
				eimic = 0;
			break;
		case 2:
			eimic -= safe_clamp(0.0 + eimic, 0.0, delta); // odejmuj do 0
			break;
		case 3:
			eimic += safe_clamp(0.0 - eimic, 0.0, delta); // dodawaj do 0
			break;
		case 4:
			eimic += safe_clamp(1.0 - eimic, 0.0, delta); // dodawaj do 1
			if (eimic < 0)
				eimic = 0;
			break;
		default:
			break;
		}
	}
	if (MainCtrlActualPos == mainCtrlPos)
		lineContactors.AdvanceSwitchTimer(dt);
	else
	{
		lineContactors.RestartSwitchTimer();
		MainCtrlActualPos = mainCtrlPos;
	}
}

// EIMCtrlType 3: the universal controller of UniCtrlList, with the train brake built in or not
void physics::Vehicle::EIMICFromUniversalController(double dt, double const brakeDemand)
{
	if (UniCtrlIntegratedBrakePNCtrl)
	{
		UniversalControllerTrainBrake();
	}

	if (IsMainCtrlEmergencyPos())
	{
		// the emergency brake position (UniCtrlEmergency) brakes in full at once, whatever the steps of its row
		eimic = -1.0;
	}
	else if (MainCtrlActualPos != mainCtrlPos || lineContactors.TimeSinceSwitch() > initialCtrlDelay)
	{
		auto const &position{UniCtrlList[mainCtrlPos]};
		double ramped{eimic};
		ramped -= safe_clamp(-position.SetCtrlVal + ramped, 0.0,
		               MainCtrlActualPos == mainCtrlPos ? dt * position.SpeedDown : sign(position.SpeedDown) * 0.01); // odejmuj do X
		ramped += safe_clamp(position.SetCtrlVal - ramped, 0.0,
		               MainCtrlActualPos == mainCtrlPos ? dt * position.SpeedUp : sign(position.SpeedUp) * 0.01); // dodawaj do X
		ramped = safe_clamp(ramped, position.MinCtrlVal, position.MaxCtrlVal);
		eimic = uniCtrlValStep > 0.0 ? stepped_uc_value(eimic, ramped, position, uniCtrlValStep, MainCtrlActualPos != mainCtrlPos, eimic_step_progress) : ramped;
	}
	if (MainCtrlActualPos == mainCtrlPos)
		lineContactors.AdvanceSwitchTimer(dt);
	else
	{
		lineContactors.RestartSwitchTimer();
		MainCtrlActualPos = mainCtrlPos;
	}
	if (IsMainCtrlEmergencyLoop())
	{
		return; // the demand is the emergency brake itself, whatever the pneumatic brake or the local one does
	}
	if (brakes.distributor->GetEDBCP() > 0.3 && eimic < 0 && !uniCtrlIntegratedLocalBrakeCtrl) // when braking with pneumatic brake
		eimic = 0; // shut off retarder
	// with LocalBrakeED=No the handle of the independent brake is left to the air brake; a lever of the dynamic brake
	// of its own (SplitEDPneumaticBrake) asks for it all the same
	if (UniCtrlIntegratedBrakeCtrl == false && uniCtrlIntegratedLocalBrakeCtrl == false && (uniCtrlLocalBrakeED || brakes.electrodynamic.splitFromPneumatic))
	{
		// w trybie SplitEDPneumaticBrake hamowanie ED przychodzi z osobnego nastawnika,
		// LocalBrake operuje wylacznie pneumatycznym hamulcem lokomotywy
		eimic = brakeDemand > 0.01 ? -brakeDemand : eimic;
	}
}

// the train brake built into the universal controller: the handle set to the controller's position, or the
// controller, at a brake handle moved alone, to the nearest position of the handle's
void physics::Vehicle::UniversalControllerTrainBrake()
{
	if (UniCtrlList[mainCtrlPos].mode != brakes.HandlePosition() && MainCtrlActualPos == mainCtrlPos) // there was no move of controller, but brake only
	{
		if (brakes.HandlePosition() < UniCtrlList[MainCtrlPosNo].mode)
			BrakeLevelSet(UniCtrlList[MainCtrlPosNo].mode); // bottom clamping
		if (brakes.HandlePosition() > UniCtrlList[0].mode)
			BrakeLevelSet(UniCtrlList[0].mode); // top clamping
		if (IsCabMaster())
		{
			while (brakes.HandlePosition() > UniCtrlList[mainCtrlPos].mode)
				DecMainCtrl(1); // find nearest position
			while (brakes.HandlePosition() < UniCtrlList[mainCtrlPos].mode)
				IncMainCtrl(1); // find nearest position
		}
	}
	else // controller was moved
		BrakeLevelSet(UniCtrlList[mainCtrlPos].mode);
}

// the local brake of the TRAXX locomotives, by time: released, held or applied, which cuts the drive off
void physics::Vehicle::EIMICTraxxLocalBrake(double dt)
{
	if (LocalBrakeRatio() < 0.4) // pozycja 0, odhamowywanie
	{
		eim_localbrake -= dt * brakes.config.independentTraxxRate;
	}

	if (LocalBrakeRatio() > 0.6) // pozycja 2, zahamowywanie
	{
		eim_localbrake += dt * brakes.config.independentTraxxRate;
		eim_localbrake = std::max(eim_localbrake, brakes.cylinderPressure / brakes.config.maxCylinderPressure[0]);
	}
	else // pozycja 1, utrzymanie cisnienia
	{
		if (eim_localbrake < brakes.distributor->GetEDBCP() / brakes.config.maxCylinderPressure[0])
			eim_localbrake = 0;
	}
	eim_localbrake = std::clamp(eim_localbrake, 0.0, 1.0);
	auto const applied{eim_localbrake > 0.04};
	// LocalBrakeTraxxAck: the controller moved from 0 into traction acknowledges the brake applied, for a while
	if (brakes.independentWatch.UpdateTractionAck(applied, eimic > 0, brakes.config.independentTraxxAck, dt))
		eimic = 0;
	brakes.independentWatch.Update(applied, Vel / 3.6, dt);
}

// the value limited by the power, the spring brake, the pipe lock, the direction and the doors' permits
void physics::Vehicle::EIMICLimit()
{
	auto const eimicpowerenabled{(MainCircuitPowered() || Power == 0.0) && (!brakes.spring.isActive || !brakes.spring.cutsOffDrive) && !brakes.pipeLock.locked && DirAbsolute != 0};
	auto const eimicdoorenabled{(brakes.spring.isActive && brakes.spring.releasesParkingWithDoorOpen)};
	double eimic_max = 0.0;
	if (Doors.instances[VehicleSide::left].open_permit == false && Doors.instances[VehicleSide::right].open_permit == false)
	{
		if (eimicpowerenabled)
		{
			eimic_max = 1.0;
		}
		else
		{
			eimic_max = 0.001;
		}
	}
	else
	{
		if (eimicdoorenabled)
		{
			eimic_max = 0.001;
		}
	}
	eimic = safe_clamp(eimic, -1.0, eimicpowerenabled ? eimic_max : 0.0);
	// the train protection cuts the traction off: the brake stays
	if (atp.Demand().tractionCutOff)
		eimic = std::min(eimic, 0.0);
}

void physics::Vehicle::CheckSpeedCtrl(double dt)
{
	if (EIMCtrlType == 0)
	{
		SpeedCtrlUnit.DesiredPower = std::max(eimic, 0.0);
	}
	double accfactor = SpeedCtrlUnit.DesiredPower;
	if (EIMCtrlType >= 2)
	{
		SpeedCtrlUnit.Standby = speedCtrlStandby(SpeedCtrlUnit.Standby, mainCtrlPos, MainCtrlPosNo);
		if (!SpeedCtrlUnit.BrakeIntervention && (brakes.distributor->GetEDBCP() > 0.4 || brakePipe.Pressure() < brakes.config.pipeHighPressure - 0.2))
			SpeedCtrlUnit.Standby = true;
		if (EIMCtrlType >= 3 && UniCtrlList[mainCtrlPos].SpeedUp <= 0)
		{
			accfactor = 0.0;
			eimicSpeedCtrlValue = 0;
		}
	}
	if (SpeedCtrlUnit.IsActive)
	{ // speed control
		if (true)
		{
			if (!SpeedCtrlUnit.Standby)
			{
				SpeedCtrlRegulator(dt, accfactor);
			}
			else
			{
				eimicSpeedCtrlValue = 0;
				eimicSpeedCtrlIntegral = 0;
			}
			SpeedCtrlUnit.Parking = Vel == 0.0 && eimic <= 0 && EngineType != TEngineType::ElectricInductionMotor;
			SendCtrlToNext(VehicleCommand::speedControlParking, SpeedCtrlUnit.Parking, CabActive);
		}
		else
		{
			eimicSpeedCtrlValue = plainSpeedCtrlValue(vmax, SpeedCtrlValue, Vel);
		}
		if ((SpeedCtrlAutoTurnOffFlag & 2) == 2 && brakes.distributor->GetEDBCP() > 0.25)
		{
			SpeedCtrlSwitch(false);
			SpeedCtrlUnit.IsActive = false;
		}
	}
	else
	{
		eimicSpeedCtrlValue = 1;
		eimicSpeedCtrlIntegral = 0;
		SpeedCtrlUnit.Parking = false;
		SendCtrlToNext(VehicleCommand::speedControlParking, SpeedCtrlUnit.Parking, CabActive);
	}
}

// the PI regulator of the speed control: the power asked of the drive, or its brake intervention, from the error of
// the speed; accfactor, the most power it may ask
void physics::Vehicle::SpeedCtrlRegulator(double dt, double const accfactor)
{
		if (SpeedCtrlUnit.ManualStateOverride && eimic > 0.0009)
			eimic = 1.0;
		double error = std::max(SpeedCtrlValue + SpeedCtrlUnit.Offset, 0.0) - Vel;
		double factorP = error > 0 ? SpeedCtrlUnit.FactorPpos : SpeedCtrlUnit.FactorPneg;
		double eSCP = std::clamp(factorP * error, -1.2, 1.0); // P module
		bool retarder_not_work = EngineType != TEngineType::DieselEngine || Vel < SpeedCtrlUnit.BrakeInterventionVel;
		if (eSCP < -1.0)
		{
			SpeedCtrlUnit.BrakeInterventionBraking = eSCP < -1.1 && retarder_not_work && eimicSpeedCtrlValue < -0.99 * SpeedCtrlUnit.DesiredPower;
			eSCP = -1.0;
		}
		SpeedCtrlUnit.BrakeInterventionUnbraking = eSCP > 0.0 || Vel == 0.0;
		if (abs(eSCP) < 0.999)
		{
			// TODO: check how to disable integral part when braking in smart way
			// double factorI = eimicSpeedCtrlIntegral >= 0 ? SpeedCtrlUnit.FactorIpos : SpeedCtrlUnit.FactorIneg;
			double factorI = eimicSpeedCtrlIntegral >= 0 ? SpeedCtrlUnit.FactorIpos : SpeedCtrlUnit.FactorIneg;
			eimicSpeedCtrlIntegral = safe_clamp(eimicSpeedCtrlIntegral + factorI * eSCP * dt, -1.0 + eSCP, 1.0 - eSCP);
		}
		else
		{
			eimicSpeedCtrlIntegral = 0;
		}
		auto const DesiredeimicSpeedCtrl{safe_clamp(eimicSpeedCtrlIntegral + eSCP, -SpeedCtrlUnit.DesiredPower, accfactor)};
		eimicSpeedCtrlValue = safe_clamp(DesiredeimicSpeedCtrl, eimicSpeedCtrlValue - SpeedCtrlUnit.PowerDownSpeed * dt, eimicSpeedCtrlValue + SpeedCtrlUnit.PowerUpSpeed * dt);
		if (Vel < SpeedCtrlUnit.FullPowerVelocity)
		{
			eimicSpeedCtrlValue = std::min(eimicSpeedCtrlValue, SpeedCtrlUnit.InitialPower);
		}
		if (Vel < SpeedCtrlUnit.StartVelocity && mainCtrlPos < MainCtrlPosNo)
		{
			eimicSpeedCtrlValue = 0;
			eimic = 0;
		}
}

bool physics::Vehicle::IsSpeedCtrlSeparate() const
{
	// no secondary controller, or one of these engines', which shunts the field of the traction motors (eu07/maszyna#69)
	return speedCtrl && (scndCtrlPosNo == 0 || EngineType == TEngineType::ElectricSeriesMotor || EngineType == TEngineType::DieselElectric);
}

bool physics::Vehicle::IsSpeedCtrlEngaged() const
{
	return IsSpeedCtrlSeparate() ? SpeedCtrlUnit.IsActive : scndCtrlPos > 0;
}

bool physics::Vehicle::SpeedCtrlSwitch(bool const State)
{
	if (false == IsSpeedCtrlSeparate())
	{
		return State ? IncScndCtrl(1) : DecScndCtrl(2);
	}
	// its own switch, the secondary controller left to the field shunting
	if (State)
	{
		if (CabActive == 0 || SpeedCtrlUnit.IsActive)
		{
			return false;
		}
		SpeedCtrlValue = static_cast<double>(Round(Vel));
		SpeedCtrlUnit.IsActive = true;
		return true;
	}
	auto const wasactive{SpeedCtrlUnit.IsActive};
	SpeedCtrlValue = 0;
	SpeedCtrlUnit.IsActive = false;
	if (wasactive && SpeedCtrlUnit.ManualStateOverride)
	{
		eimic = 0.0;
	}
	return wasactive;
}

void physics::Vehicle::SpeedCtrlButton(int button)
{
	if (speedCtrl && IsSpeedCtrlEngaged())
	{
		SpeedCtrlValue = SpeedCtrlButtons[button];
	}
}

void physics::Vehicle::SpeedCtrlInc()
{
	if (speedCtrl && IsSpeedCtrlEngaged())
	{
		double x = floor(SpeedCtrlValue / SpeedCtrlUnit.VelocityStep) + 1.0;
		SpeedCtrlValue = std::min(x * SpeedCtrlUnit.VelocityStep, SpeedCtrlUnit.MaxVelocity);
	}
}

void physics::Vehicle::SpeedCtrlDec()
{
	if (speedCtrl && IsSpeedCtrlEngaged())
	{
		double x = ceil(SpeedCtrlValue / SpeedCtrlUnit.VelocityStep) - 1.0;
		SpeedCtrlValue = std::max(x * SpeedCtrlUnit.VelocityStep, SpeedCtrlUnit.MinVelocity);
	}
}

bool physics::Vehicle::SpeedCtrlPowerInc()
{
	if (!(speedCtrl && IsSpeedCtrlEngaged()))
		return false;

	if (SpeedCtrlUnit.DesiredPower == SpeedCtrlUnit.MaxPower)
		return false;

	SpeedCtrlUnit.DesiredPower = std::min(SpeedCtrlUnit.DesiredPower + SpeedCtrlUnit.PowerStep, SpeedCtrlUnit.MaxPower);
	return true;
}

bool physics::Vehicle::SpeedCtrlPowerDec()
{
	if (!(speedCtrl && IsSpeedCtrlEngaged()))
		return false;

	if (SpeedCtrlUnit.DesiredPower == SpeedCtrlUnit.MinPower)
		return false;

	SpeedCtrlUnit.DesiredPower = std::max(SpeedCtrlUnit.DesiredPower - SpeedCtrlUnit.PowerStep, SpeedCtrlUnit.MinPower);
	return true;
}
