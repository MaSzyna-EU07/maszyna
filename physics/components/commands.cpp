/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the commands passed between the vehicles of a train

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


// *************************************************************************************************
// Q: 20160714
// Wstawia komendę z parametrem, od sprzęgu i w lokalizacji do pojazdu
// *************************************************************************************************
void physics::Vehicle::PutCommand(std::string const &NewCommand, double NewValue1, double NewValue2, const TLocation &NewLocation)
{
	auto const parsed{ParseVehicleCommand(NewCommand)};
	auto const waits{CommandIn.Command == parsed.command && CommandIn.Argument == parsed.argument && CommandIn.Value1 == NewValue1 && CommandIn.Value2 == NewValue2 &&
	                 CommandIn.Location.X == NewLocation.X && CommandIn.Location.Y == NewLocation.Y && CommandIn.Location.Z == NewLocation.Z};
	EndReplacedLoadExchange(parsed.command);
	CommandIn.Command = parsed.command;
	CommandIn.Text = NewCommand;
	CommandIn.Argument = parsed.argument;
	CommandIn.Value1 = NewValue1;
	CommandIn.Value2 = NewValue2;
	CommandIn.Location = NewLocation;
	// czy uruchomic tu RunInternalCommand? nie wiem
	if (false == waits && CommandIn.Command != VehicleCommand::none && CommandIn.Command != VehicleCommand::unknown)
	{
		// the commands are run by the movement, which a vehicle whose physics sleeps doesn't come to. it's awake for the 5 s of
		// LastSwitchingTime, and on until the end of the exchange if that's what the command began (exchanging_load_by_command()).
		// the command which waits already, sent again (eventall0 of a track repeats it), had its try: the vehicle sleeps on
		switch_physics(true, wake_cause::command);
	}
}

// *************************************************************************************************
// Q: 20160714
// Ustawienie komendy wraz z parametrami
// *************************************************************************************************
bool physics::Vehicle::SetInternalCommand(VehicleCommand const NewCommand, double NewValue1, double NewValue2, CouplingSet const Couplertype)
{
	bool SIC;
	if (CommandIn.Command == NewCommand && CommandIn.Argument.empty() && CommandIn.Value1 == NewValue1 && CommandIn.Value2 == NewValue2 && CommandIn.couplings == Couplertype)
		SIC = false;
	else
	{
		EndReplacedLoadExchange(NewCommand);
		CommandIn.Command = NewCommand;
		CommandIn.Text = VehicleCommandName(NewCommand);
		CommandIn.Argument.clear();
		CommandIn.Value1 = NewValue1;
		CommandIn.Value2 = NewValue2;
		CommandIn.couplings = Couplertype;
		SIC = true;
		LastLoadChangeTime = 0; // zerowanie czasu (roz)ładowania
	}

	return SIC;
}

// *************************************************************************************************
// Q: 20160714
// wysyłanie komendy w kierunku dir (1=przód, -1=tył) do kolejnego pojazdu (jednego)
// *************************************************************************************************
bool physics::Vehicle::SendCtrlToNext(VehicleCommand const CtrlCommand, double const ctrlvalue, double const dir, CouplingSet const Couplertype)
{
	bool OK;
	int d; // numer sprzęgu w kierunku którego wysyłamy

	// Ra: był problem z propagacją, jeśli w składzie jest pojazd wstawiony odwrotnie
	// Ra: problem jest również, jeśli AI będzie na końcu składu
	OK = true; // ( dir != 0 ); // experimentally disabled
	d = (1 + static_cast<int>(Sign(dir))) / 2; // dir=-1=>d=0, dir=1=>d=1 - wysyłanie tylko w tył
	// musi być wybrana niezerowa kabina
	if (OK && Couplers[d].Connected != nullptr && Couplers[d].CouplingFlag.HasAll(Couplertype))
	{

		if (Couplers[d].ConnectedNr != d)
		{
			// jeśli ten nastpęny jest zgodny z aktualnym
			if (Couplers[d].Connected->SetInternalCommand(CtrlCommand, ctrlvalue, dir, Couplertype))
				OK = Couplers[d].Connected->RunInternalCommand() && OK; // tu jest rekurencja
		}
		else
		{
			// jeśli następny jest ustawiony przeciwnie, zmieniamy kierunek
			if (Couplers[d].Connected->SetInternalCommand(CtrlCommand, ctrlvalue, -dir, Couplertype))
				OK = Couplers[d].Connected->RunInternalCommand() && OK; // tu jest rekurencja
		}
	}
	return OK;
}

// *************************************************************************************************
// Q: 20160723
// *************************************************************************************************
// wysłanie komendy otrzymanej z kierunku CValue2 (względem sprzęgów: 1=przod,-1=tył)
// Ra: Jest tu problem z rekurencją. Trzeba by oddzielić wykonywanie komend od mechanizmu
// ich propagacji w składzie. Osobnym problemem może być propagacja tylko w jedną stronę.
// Jeśli jakiś człon jest wstawiony odwrotnie, to również odwrotnie musi wykonywać
// komendy związane z kierunkami (PantFront, PantRear, DoorLeft, DoorRight).
// Komenda musi być zdefiniowana tutaj, a jeśli się wywołuje funkcję, to ona nie może
// sama przesyłać do kolejnych pojazdów. Należy też się zastanowić, czy dla uzyskania
// jakiejś zmiany (np. IncMainCtrl) lepiej wywołać funkcję, czy od razu wysłać komendę.
bool physics::Vehicle::RunCommand(VehicleCommand const Command, double CValue1, double CValue2, CouplingSet const Couplertype, std::string_view const Argument)
{
	// the group of the command sets OK; a command none of them knows isn't done
	if (bool OK{false}; RunControllerCommand(Command, CValue1, CValue2, Couplertype, OK) || RunRelaysCommand(Command, CValue1, CValue2, Couplertype, OK) ||
	                    RunCabCommand(Command, CValue1, CValue2, Couplertype, OK) ||
	                    RunBrakeCommand(Command, CValue1, CValue2, Couplertype, OK) ||
	                    RunBrakeEquipmentCommand(Command, CValue1, CValue2, Couplertype, OK) ||
	                    RunAuxiliariesCommand(Command, CValue1, CValue2, Couplertype, OK) ||
	                    RunPumpsCommand(Command, CValue1, CValue2, Couplertype, OK) ||
	                    RunBlowersCommand(Command, CValue1, CValue2, Couplertype, OK) ||
	                    RunPowerCommand(Command, CValue1, CValue2, Couplertype, OK) ||
	                    RunDoorsCommand(Command, CValue1, CValue2, Couplertype, OK) ||
	                    RunLoadCommand(Command, CValue1, CValue2, Argument, OK))
	{
		return OK; // dla true komenda będzie usunięta, dla false wykonana ponownie
	}
	return false;
}

namespace
{

// restarts the timer of the line contactors as the main controller moves, once the delay of its steps is over
void restartTimerOnMainStep(physics::LineContactors &contactors, bool const delayed, bool const firstPosition, double const initialDelay, double const delay)
{
	if (delayed)
	{
		if (contactors.TimeSinceSwitch() >= initialDelay && firstPosition)
			contactors.RestartSwitchTimer();
	}
	else if (contactors.TimeSinceSwitch() > delay)
		contactors.RestartSwitchTimer();
}

} // namespace

// RunCommand() for the controllers; returns whether the command is one of them
bool physics::Vehicle::RunControllerCommand(VehicleCommand const Command, double CValue1, double CValue2, CouplingSet const Couplertype, bool &OK)
{
	if (Command == VehicleCommand::mainController)
	{
		// sent as MainCtrlPosForCoupled(), passed on unchanged. an event of a scenery can give any number: the position is an
		// index of the tables of the controller, so one below zero isn't taken, as one above the last isn't
		if (auto const requested{std::floor(CValue1)}; requested >= 0 && requested <= MainCtrlPosNo - EIMCtrlEmergencyPositions())
		{
			SetMainCtrlPos(MainCtrlPosFromCoupled(static_cast<int>(requested)));
			restartTimerOnMainStep(lineContactors, delayCtrlFlag, mainCtrlPos == 1, initialCtrlDelay, CtrlDelay);
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::secondaryController)
	{
		if (auto const requested{std::floor(CValue1)}; requested >= 0 && requested <= scndCtrlPosNo)
		{
			scndCtrlPos = static_cast<int>(requested);
			if (lineContactors.TimeSinceSwitch() > CtrlDelay)
				lineContactors.RestartSwitchTimer();
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	/*  else if command='BrakeCtrl' then
	begin
	if BrakeCtrlPosNo>=Trunc(CValue1) then
	begin
	BrakeCtrlPos:=Trunc(CValue1);
	OK:=SendCtrlToNext(command,CValue1,CValue2);
	end;
	end */
	else if (Command == VehicleCommand::integratedController) // ElectricInductionMotor Integrated Control - propulsion and brakes in relative values
	{
		eimicReal = CValue1;
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else
	{
		return false;
	}
	return true;
}

// RunCommand() for the direction, the automatic start and the current relays; returns whether the command is one of them
bool physics::Vehicle::RunRelaysCommand(VehicleCommand const Command, double CValue1, double CValue2, CouplingSet const Couplertype, bool &OK)
{
	if (Command == VehicleCommand::direction)
	{
		DirActive = static_cast<int>(floor(CValue1));
		DirAbsolute = DirActive * CabActive;
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::autoRelaySwitch)
	{
		if (CValue1 == 1 && autoRelayType == 2)
			autoRelayFlag = true;
		else
			autoRelayFlag = false;
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::maxCurrentSwitch)
	{
		MaxCurrentSwitch(CValue1 == 1, range_t::local);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::minCurrentSwitch)
	{
		// done also where the vehicle has the setting already or has no such switch: a command left waiting would set it
		// back in every step
		MinCurrentSwitch(CValue1 == 1);
		OK = true;
	}
	/*test komend oddzialywujacych na tabor*/
	else
	{
		return false;
	}
	return true;
}

// RunCommand() for the cab and the speed control; returns whether the command is one of them
bool physics::Vehicle::RunCabCommand(VehicleCommand const Command, double CValue1, double CValue2, CouplingSet const Couplertype, bool &OK)
{
	if (Command == VehicleCommand::cabActivation)
	{
		switch (static_cast<int>(CValue1 * CValue2))
		{ // CValue2 ma zmieniany znak przy niezgodności sprzęgów
		case 1:
		{
			CabActive = 1;
			break;
		}
		case -1:
		{
			CabActive = -1;
			break;
		}
		default:
		{
			CabActive = 0; // gdy CValue1==0
			break;
		}
		}
		if (pulleeMode)
		{
			// a vehicle prepared for hauling takes no cab, the command only passes through it
			CabActive = 0;
		}
		DirAbsolute = DirActive * CabActive;
		cabMaster = false;
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::speedControl)
	{
		if (EngineType == TEngineType::ElectricInductionMotor || speedCtrl)
			SpeedCtrlValue = static_cast<int>(round(CValue1));
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::speedControlParking)
	{
		SpeedCtrlUnit.Parking = static_cast<bool>(CValue1);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else
	{
		return false;
	}
	return true;
}

// RunCommand() for the train brake, the releaser and the emergency brake; returns whether the command is one of them
bool physics::Vehicle::RunBrakeCommand(VehicleCommand const Command, double CValue1, double CValue2, CouplingSet const Couplertype, bool &OK)
{
	if (Command == VehicleCommand::brake) // youBy - jak sie EP hamuje, to trza sygnal wyslac...
	{
		if (CValue1 < 0.001)
			brakes.electrodynamic.emuWorking = true;
		double temp1 = CValue1;
		if (brakes.emuDynamic.epMaxSpeed > 0.001 && Vel > brakes.emuDynamic.epMaxSpeed && brakes.electrodynamic.emuWorking)
			temp1 = 0;
		if (brakes.emuDynamic.epMinCurrent > 0.001 && abs(Im) > brakes.emuDynamic.epMinCurrent && brakes.electrodynamic.emuWorking)
			temp1 = 0;
		brakes.distributor->SetEPS(temp1);
		TUHEX_StageActual = static_cast<int>(CValue1);
		TUHEX_Active = TUHEX_StageActual > 0;
		if (CValue1 < 0.001)
			brakes.electrodynamic.emuWorking = true;
		brakes.actualPressure = brakes.config.pressureTable[brakes.HandlePosition()];
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	} // youby - odluzniacz hamulcow, przyda sie
	else if (Command == VehicleCommand::brakeReleaser)
	{
		OK = BrakeReleaser(static_cast<int>(Round(CValue1))); // samo się przesyła dalej
		                                    // OK:=SendCtrlToNext(command,CValue1,CValue2); //to robiło kaskadę 2^n
	}
	else if (Command == VehicleCommand::emergencyBrake)
	{
		if (RadiostopSwitch(floor(CValue1) == 1)) // YB: czy to jest potrzebne?
			OK = true;
		else
			OK = false;
	}
	else
	{
		return false;
	}
	return true;
}

// RunCommand() for the brake delays, the spring brake, the sand and the cab signalling; returns whether the command is one of them
bool physics::Vehicle::RunBrakeEquipmentCommand(VehicleCommand const Command, double CValue1, double CValue2, CouplingSet const Couplertype, bool &OK)
{
	if (Command == VehicleCommand::brakeDelay)
	{
		if (auto const brakesetting = static_cast<int>(std::floor(CValue1)); true == brakes.distributor->SetBDF(brakesetting))
		{
			brakes.delaySetting = brakesetting;
			OK = true;
		}
		else
		{
			OK = false;
		}
		SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::springBrakeActivate)
	{
		if (lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable())
		{
			brakes.spring.activate = CValue1 > 0;
			OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
		}
		else
			OK = true;
	}

	else if (Command == VehicleCommand::sandbox)
	{
		OK = Sandbox(CValue1 == 1, range_t::local);
	}
	else if (Command == VehicleCommand::cabSignal) /*SHP,Indusi*/
	{ // Ra: to powinno działać tylko w członie obsadzonym
		// an SHP event of the scenery acts while SHP does: not under the ETCS of the vehicle, but as its national system
		if (atp.ShpActive())
			SecuritySystem.set_cabsignal();
		OK = true; // true, gdy można usunąć komendę
	}
	else
	{
		return false;
	}
	return true;
}

// RunCommand() for the heating, the converter, the battery and the compressor; returns whether the command is one of them
bool physics::Vehicle::RunAuxiliariesCommand(VehicleCommand const Command, double CValue1, double CValue2, CouplingSet const Couplertype, bool &OK)
{
	if (Command == VehicleCommand::heatingSwitch)
	{
		HeatingSwitch_(CValue1 > 0.0);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::converterSwitch) /*NBMX*/
	{
		converter.Switch(CValue1 > 0.0);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::batterySwitch) /*NBMX*/
	{
		// the battery of a vehicle prepared for hauling (PulleeMode) stays off
		if (false == pulleeMode || CValue1 <= 0.0)
		{
			lowVoltage.SwitchBattery(CValue1 > 0.0);
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::compressorSwitch) /*NBMX*/
	{
		CompressorSwitch(CValue1 == 1, range_t::local);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::compressorPreset)
	{
		air.compressor.SetListPosition(static_cast<int>(CValue1));
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else
	{
		return false;
	}
	return true;
}

// RunCommand() for the water, fuel and oil pumps and the water heater; returns whether the command is one of them
bool physics::Vehicle::RunPumpsCommand(VehicleCommand const Command, double CValue1, double CValue2, CouplingSet const Couplertype, bool &OK)
{
	if (Command == VehicleCommand::waterPumpBreakerSwitch)
	{
		WaterPump.breaker = CValue1 == 1;
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::waterPumpSwitch)
	{

		if (WaterPump.start_type != start_t::battery)
		{
			// automatic fuel pump ignores 'manual' state commands
			WaterPump.is_enabled = CValue1 == 1;
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::waterPumpSwitchOff)
	{

		if (WaterPump.start_type != start_t::battery)
		{
			// automatic fuel pump ignores 'manual' state commands
			WaterPump.is_disabled = CValue1 == 1;
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::waterHeaterBreakerSwitch)
	{
		WaterHeater.breaker = CValue1 == 1;
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::waterHeaterSwitch)
	{
		WaterHeater.is_enabled = CValue1 == 1;
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::waterCircuitsLinkSwitch)
	{
		if (true == diesel.heat.auxiliary_water_circuit)
		{
			// can only link circuits if the vehicle has more than one of them
			waterCircuitsLink = CValue1 == 1;
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::fuelPumpSwitch)
	{
		if (FuelPump.start_type != start_t::automatic)
		{
			// automatic fuel pump ignores 'manual' state commands
			FuelPump.is_enabled = CValue1 == 1;
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::fuelPumpSwitchOff)
	{
		if (FuelPump.start_type != start_t::automatic)
		{
			// automatic fuel pump ignores 'manual' state commands
			FuelPump.is_disabled = CValue1 == 1;
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::oilPumpSwitch)
	{
		if (OilPump.start_type != start_t::automatic)
		{
			// automatic pump ignores 'manual' state commands
			OilPump.is_enabled = CValue1 == 1;
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::oilPumpSwitchOff)
	{
		if (OilPump.start_type != start_t::automatic)
		{
			// automatic pump ignores 'manual' state commands
			OilPump.is_disabled = CValue1 == 1;
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else
	{
		return false;
	}
	return true;
}

// RunCommand() for the motor blowers and the compartment lights; returns whether the command is one of them
bool physics::Vehicle::RunBlowersCommand(VehicleCommand const Command, double CValue1, double CValue2, CouplingSet const Couplertype, bool &OK)
{
	using enum VehicleEnd;
	if (Command == VehicleCommand::motorBlowersFrontSwitch)
	{
		if (MotorBlowers[front].start_type == start_t::manual || MotorBlowers[front].start_type == start_t::manualwithautofallback)
		{
			// automatic device ignores 'manual' state commands
			MotorBlowers[front].is_enabled = CValue1 == 1;
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::motorBlowersFrontSwitchOff)
	{
		if (MotorBlowers[front].start_type == start_t::manual || MotorBlowers[front].start_type == start_t::manualwithautofallback)
		{
			// automatic device ignores 'manual' state commands
			MotorBlowers[front].is_disabled = CValue1 == 1;
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::motorBlowersRearSwitch)
	{
		if (MotorBlowers[rear].start_type == start_t::manual || MotorBlowers[rear].start_type == start_t::manualwithautofallback)
		{
			// automatic device ignores 'manual' state commands
			MotorBlowers[rear].is_enabled = CValue1 == 1;
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::motorBlowersRearSwitchOff)
	{
		if (MotorBlowers[rear].start_type == start_t::manual || MotorBlowers[rear].start_type == start_t::manualwithautofallback)
		{
			// automatic device ignores 'manual' state commands
			MotorBlowers[rear].is_disabled = CValue1 == 1;
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::compartmentLightsSwitch)
	{

		if (CompartmentLights.start_type != start_t::automatic)
		{
			// automatic lights ignore 'manual' state commands
			CompartmentLights.is_enabled = CValue1 == 1;
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == VehicleCommand::compartmentLightsSwitchOff)
	{

		if (CompartmentLights.start_type != start_t::automatic)
		{
			// automatic lights ignore 'manual' state commands
			CompartmentLights.is_disabled = CValue1 == 1;
		}
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else
	{
		return false;
	}
	return true;
}

namespace {

// the end of the vehicle a pantograph valve command is meant for, with the order of the ends of the consist taken into account
VehicleEnd pantographValveEnd(physics::Vehicle const &Vehicle, double const CValue1, double const CValue2)
{
	auto const inputend{(static_cast<int>(CValue1) & 0x80) != 0 ? 1 : 0};
	auto const inputcab{(static_cast<int>(CValue1) & 0x40) != 0 ? 1 : 0};
	auto const noswap{Vehicle.TrainType() == train_type::emu || Vehicle.TrainType() == train_type::et41};
	auto swap{false == noswap && Vehicle.Couplers[CValue2 == -1 ? VehicleEnd::rear : VehicleEnd::front].CouplingFlag.HasAll(Coupling::control)};
	if (auto const reversed{inputcab != (Vehicle.CabActive != -1 ? 1 : 0)}; reversed)
	{
		swap = !swap;
	} // TODO: check whether this part has RL equivalent
	return static_cast<VehicleEnd>(swap ? 1 - inputend : inputend);
}

} // namespace

// RunCommand() for the line breaker, the relays and the pantographs; returns whether the command is one of them
bool physics::Vehicle::RunPowerCommand(VehicleCommand const Command, double CValue1, double CValue2, CouplingSet const Couplertype, bool &OK)
{
	using enum VehicleCommand;
	if (Command == mainSwitch)
	{
		MainSwitch_(CValue1 > 0.0);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == relayReset)
	{
		RelayReset(static_cast<int>(CValue1), range_t::local);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == pantographValve) // Winger 160204
	{ // Ra: uwzględnić trzeba jeszcze zgodność sprzęgów
		auto const inputoperation{static_cast<int>(CValue1) & ~(0x80 | 0x40)};
		OperatePantographValve(pantographValveEnd(*this, CValue1, CValue2), static_cast<operation_t>(inputoperation), range_t::local);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == pantographsValve)
	{
		OperatePantographsValve(static_cast<operation_t>(static_cast<int>(CValue1)), range_t::local);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == pantographsAllDown)
	{
		DropAllPantographs(CValue1 == 1, range_t::local);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == tractionMode)
	{
		TractionModeSwitch(CValue1 > 0.5 ? traction_mode::genset : traction_mode::catenary, range_t::local);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == gensetSwitch)
	{
		GensetSwitch(CValue1 > 0.5, range_t::local);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == lineCurrentLimit)
	{
		SetLineCurrentLimit(CValue1);
		if (CValue2 == 0.0)
		{
			// from a scenery, which has no direction to give: to both ends, through the control cables alone. the couplings of
			// the command aren't set then, and none of them would let it through any coupler
			SendCtrlToNext(Command, CValue1, 1.0, Coupling::control);
			OK = SendCtrlToNext(Command, CValue1, -1.0, Coupling::control);
		}
		else
		{
			OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
		}
	}
	else if (Command == gensetFuel)
	{
		// for this vehicle only, as a scenery refuels it
		OK = GensetFuel(CValue1);
	}
	else
	{
		return false;
	}
	return true;
}

// RunCommand() for the doors and the departure signal; returns whether the command is one of them
bool physics::Vehicle::RunDoorsCommand(VehicleCommand const Command, double CValue1, double CValue2, CouplingSet const Couplertype, bool &OK)
{
	using enum VehicleCommand;
	if (Command == doorPermit)
	{
		DoorPermitCommand(CValue1, CValue2);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == doorOpen || Command == doorClose) /*NBMX*/
	{ // Ra: uwzględnić trzeba jeszcze zgodność sprzęgów
		DoorRemoteCommand(Command == doorOpen, CValue1, CValue2);
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == doorLock)
	{
		Doors.lock_enabled = CValue1 == 1 ? true : false;
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == doorStep)
	{
		Doors.step_enabled = CValue1 == 1 ? true : false;
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == doorMode)
	{
		Doors.remote_only = CValue1 == 1 ? true : false;
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else if (Command == departureSignal)
	{
		departureSignalOn = CValue1 == 1 ? true : false;
		OK = SendCtrlToNext(Command, CValue1, CValue2, Couplertype);
	}
	else
	{
		return false;
	}
	return true;
}

// the doors' permits, on the sides the command names: CValue1 the sides, negative to take the permit back, CValue2 the
// direction the command comes from
void physics::Vehicle::DoorPermitCommand(double const CValue1, double const CValue2)
{
	auto const leftside{CValue2 > 0 ? 1 : 2};
	if (auto const rightside{3 - leftside}; std::abs(static_cast<int>(CValue1)) & rightside)
	{
		PermitDoors_(VehicleSide::right, CValue1 > 0);
	}
	if (std::abs(static_cast<int>(CValue1)) & leftside)
	{
		PermitDoors_(VehicleSide::left, CValue1 > 0);
	}
}

// the doors opened or closed from afar on the sides the command names, unless they're only worked locally
void physics::Vehicle::DoorRemoteCommand(bool const Open, double const CValue1, double const CValue2)
{
	using enum VehicleSide;
	using enum control_t;
	if (auto const doorcontrol{Open ? Doors.open_control : Doors.close_control};
	    (doorcontrol != conductor && doorcontrol != driver && doorcontrol != mixed) || (false == lowVoltage.Is24vAvailable() && false == lowVoltage.Is110vAvailable()))
	{
		return;
	}
	auto const leftside{CValue2 > 0 ? 1 : 2};
	if (auto const rightside{3 - leftside}; static_cast<int>(CValue1) & rightside)
	{
		Doors.instances[right].remote_open = Open;
		Doors.instances[right].remote_close = false == Open;
	}
	if (static_cast<int>(CValue1) & leftside)
	{
		Doors.instances[left].remote_open = Open;
		Doors.instances[left].remote_close = false == Open;
	}
}

namespace
{

// the number of SetDamage on the set of the damage, as SetFlag() did on the number: a positive one adds its values, a
// negative one takes them away where all of them are there; returns whether it changed the set
bool setOrClear(DamageSet &damage, int const number)
{
	if (number > 0)
	{
		return damage.Set(DamageSet::FromBits(number));
	}
	if (number < 0)
	{
		return damage.Clear(DamageSet::FromBits(-number));
	}
	return false;
}

// the damage command: CValue2 tells whether the damage is set (1) or taken away (-1), CValue1 which one
void RunDamageCommand(physics::Vehicle &Vehicle, double const CValue1, double const CValue2, bool &OK)
{
	if (CValue2 == 1)
		OK = setOrClear(Vehicle.DamageFlag, static_cast<int>(floor(CValue1)));
	if (CValue2 == -1)
	{
		auto const derailed{Vehicle.DamageFlag.HasAll(VehicleDamage::derailed)};
		OK = setOrClear(Vehicle.DamageFlag, static_cast<int>(-floor(CValue1)));
		// taking the derailment off puts the vehicle back on the rails, with what the criteria of derailment held
		if (derailed && false == Vehicle.DamageFlag.HasAll(VehicleDamage::derailed))
			Vehicle.rerail();
	}
}

} // namespace

// the load can't be exchanged for now: the time of a step counts anew
void physics::Vehicle::HoldLoadExchange()
{
	LastLoadChangeTime = 0.0;
	if (Vel >= 0.1)
	{
		// left before the end: the exchange under way stops. a standing vehicle may be exchanging passengers
		// (TDynamicObject::update_exchange()) with the command still waiting. one which has just ended (4) stays until
		// TDynamicObject::LoadUpdate() takes it up with the model of the load
		loadStatus &= 4;
	}
}

namespace
{

bool is_load_command(VehicleCommand const Command)
{
	return Command == VehicleCommand::load || Command == VehicleCommand::unload;
}

} // namespace

// whether a command of the load is being carried out. one only waiting (away from its place, or for a load the vehicle doesn't take)
// may wait for good, so it doesn't count
bool physics::Vehicle::exchanging_load_by_command() const
{
	return is_load_command(CommandIn.Command) && (loadStatus & (1 | 2)) != 0;
}

// whether the next step of the physics can change the load. a command waiting counts before it begins: the step which begins it sets the
// kind of the load, and the vehicle takes its new model right after that step (TDynamicObject::LoadUpdate())
bool physics::Vehicle::may_change_load() const
{
	return loadStatus != 0 || is_load_command(CommandIn.Command);
}

// a command other than one of the load takes the place of the one waiting: the exchange it ran won't be ended by it, so it stops here.
// an exchange of passengers sets its state anew at each step
void physics::Vehicle::EndReplacedLoadExchange(VehicleCommand const NewCommand)
{
	if (is_load_command(CommandIn.Command) && false == is_load_command(NewCommand))
	{
		loadStatus &= 4;
	}
}

// RunCommand() for the load and the damage; returns whether the command is one of them
// naladunek/rozladunek
// GE#639: have these commands leverage load exchange system instead
// GE#639: CValue1 defines amount to load/unload
bool physics::Vehicle::RunLoadCommand(VehicleCommand const Command, double CValue1, double CValue2, std::string_view const Argument, bool &OK)
{
	if (Command == VehicleCommand::load)
	{
		OK = false; // będzie powtarzane aż się załaduje
		if (Vel < 0.1 // tolerance margin for small vehicle movements in the consist
		    && maxLoad > 0 && loadAmount < maxLoad * (1.0 + OverLoadFactor) && Distance(location, CommandIn.Location, Dim, Dim) < (CValue2 > 1.0 ? CValue2 : 10.0))
		{ // ten peron/rampa

			auto const loadname{ToLower(std::string{Argument})};
			if (loadAmount == 0.f)
			{
				AssignLoad(loadname);
			}
			OK = LoadingDone(LoadSpeed,
			                 loadname); // zmienia loadStatus
		}
		else
		{
			// no loading can be done if conditions aren't met
			HoldLoadExchange();
		}
	}
	else if (Command == VehicleCommand::unload)
	{
		OK = false; // będzie powtarzane aż się rozładuje
		if (Vel < 0.1 // tolerance margin for small vehicle movements in the consist
		    && loadAmount > 0 // czy jest co rozladowac?
		    && Distance(location, CommandIn.Location, Dim, Dim) < (CValue2 > 1.0 ? CValue2 : 10.0))
		{ // ten peron
			/*mozna to rozladowac*/
			OK = LoadingDone(-1.f * LoadSpeed, ToLower(std::string{Argument}));
		}
		else
		{
			// no loading can be done if conditions aren't met
			HoldLoadExchange();
		}
	}
	else if (Command == VehicleCommand::setDamage)
	{
		RunDamageCommand(*this, CValue1, CValue2, OK);
	}
	else
	{
		return false;
	}
	return true;
}

// *************************************************************************************************
// Q: 20160714
// Uruchamia funkcję RunCommand aż do skutku. Jeśli będzie pozytywny to kasuje komendę.
// *************************************************************************************************
bool physics::Vehicle::RunInternalCommand()
{
	bool OK;

	if (CommandIn.Command != VehicleCommand::none)
	{
		OK = RunCommand(CommandIn.Command, CommandIn.Value1, CommandIn.Value2, CommandIn.couplings, CommandIn.Argument);
		if (OK)
		{

			CommandIn.Command = VehicleCommand::none; // kasowanie bo rozkaz wykonany
			CommandIn.Text.clear();
			CommandIn.Argument.clear();
			CommandIn.Value1 = 0;
			CommandIn.Value2 = 0;
			CommandIn.couplings = {};
			CommandIn.Location.X = 0;
			CommandIn.Location.Y = 0;
			CommandIn.Location.Z = 0;
			switch_physics(true, wake_cause::command);
		}
	}
	else
		OK = false;
	return OK;
}

// tries the command waiting in the vehicle, for its driver; returns whether one is left which the driver is to read and clear. a load
// being exchanged is no such command: the movement runs it on until it's done, or until the vehicle leaves and the exchange stops
bool physics::Vehicle::command_left_for_driver()
{
	return CommandIn.Command != VehicleCommand::none && false == RunInternalCommand() && false == exchanging_load_by_command();
}
