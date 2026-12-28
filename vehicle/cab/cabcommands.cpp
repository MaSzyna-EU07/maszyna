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

// the commands of the cab itself: the reverser, the battery, its activation, changing it

#include "stdafx.h"
#include "vehicle/Train.h"
#include "network/mp_client.h"
#include "input/commandbounds.h"
#include "vehicle/horn.h"
#include "vehicle/linebreaker.h"
#include "vehicle/holdcoillever.h"
#include "vehicle/compartmentlightsswitch.h"
#include "vehicle/odometer.h"
#include "vehicle/mainctrlact.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "world/Event.h"
#include "simulation/simulationtime.h"
#include "vehicle/Camera.h"
#include "utilities/Logs.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "utilities/Timer.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "world/mtable.h"
#include "Console/Console.h"
#include "application/application.h"
#include "rendering/renderer.h"
#include "physics/vehicle.h"
#include <future>
#include <thread>
#include <cmath>
#include <algorithm>
#include <format>
#include "vehicle/cab/internal.h"


void TTrain::OnCommand_wiperswitchincrease(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_PRESS)
	{
		Train->occupied->wipers.StepSelector(1);

		// Visual feedback
		Train->ggWiperSw.UpdateValue(static_cast<float>(Train->occupied->wipers.SelectorPosition()), Train->dsbSwitch);
	}
}
void TTrain::OnCommand_wiperswitchdecrease(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_PRESS)
	{
		Train->occupied->wipers.StepSelector(-1);

		// visual feedback
		Train->ggWiperSw.UpdateValue(static_cast<float>(Train->occupied->wipers.SelectorPosition()), Train->dsbSwitch);
	}
}

// the switch of a wiper of its own (wiperNswitchincrease / decrease, N as in the model): a valve or a knob; where the
// wipers have one switch, that one. the gauge wiperN_sw: (or wipers_sw:) follows it, with the click of a switch where the
// cab gives the control no sound of its own
void TTrain::stepWiperSwitch(int const wiper, int const delta)
{
	auto &wipers{occupied->wipers};
	wipers.StepSelector(wiper, delta);
	if (wipers.HasOwnSwitch(wiper))
	{
		wiperSwitchGauges[wiper].UpdateValue(static_cast<float>(wipers.SelectorPosition(wiper)), dsbSwitch);
	}
	else
	{
		ggWiperSw.UpdateValue(static_cast<float>(wipers.SelectorPosition()), dsbSwitch);
	}
}
void TTrain::OnCommand_wiperownswitchincrease(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_PRESS)
	{
		Train->stepWiperSwitch(static_cast<int>(Command.command) - static_cast<int>(user_command::wiper1switchincrease), 1);
	}
}
void TTrain::OnCommand_wiperownswitchdecrease(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_PRESS)
	{
		Train->stepWiperSwitch(static_cast<int>(Command.command) - static_cast<int>(user_command::wiper1switchdecrease), -1);
	}
}

// the valve (or the isolating switch) that cuts a wiper off its drive; the gauge wiperNcutoff_sw: follows it, with the click
// of a switch where the cab gives the control no sound of its own
void TTrain::OnCommand_wipercutofftoggle(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_PRESS)
	{
		auto const wiper{static_cast<int>(Command.command) - static_cast<int>(user_command::wiper1cutofftoggle)};
		Train->occupied->wipers.ToggleCutOff(wiper);
		Train->wiperCutOffGauges[wiper].UpdateValue(Train->occupied->wipers.IsCutOff(wiper) ? 1.f : 0.f, Train->dsbSwitch);
	}
}

// the handle on the drive of a pneumatic wiper, held to move the wiper by hand; the gauge wiperNdrive: turns with the wiper
void TTrain::OnCommand_wiperhandle(TTrain *Train, command_data const &Command)
{
	auto const wiper{static_cast<int>(Command.command) - static_cast<int>(user_command::wiper1handle)};
	if (Command.action == GLFW_PRESS)
	{
		Train->occupied->wipers.HoldHandle(wiper, true);
	}
	else if (Command.action == GLFW_RELEASE)
	{
		Train->occupied->wipers.HoldHandle(wiper, false);
	}
}

// the handle on the drive of a pneumatic wiper dragged with the mouse (drag: of its wiperNdrive:) to the position in param1,
// 0 parked .. 1 at the far end; the wiper follows it, and stays where the handle is let go
void TTrain::OnCommand_wiperhandleset(TTrain *Train, command_data const &Command)
{
	auto const wiper{static_cast<int>(Command.command) - static_cast<int>(user_command::wiper1handleset)};
	if (Command.action == GLFW_RELEASE)
	{
		Train->occupied->wipers.DragHandle(wiper, std::nullopt);
		return;
	}
	Train->occupied->wipers.DragHandle(wiper, std::clamp(Command.param1, 0.0, 1.0));
}

universal_drag::direction TTrain::WiperHandleDragDirection(int const Wiper) const
{
	if (Wiper < 0 || Wiper >= physics::Wipers::controlCount || wiperDriveGauges[Wiper].SubModel == nullptr)
	{
		return universal_drag::direction::none;
	}
	return wiperDriveGauges[Wiper].drag();
}

float TTrain::WiperHandlePosition(int const Wiper) const
{
	return static_cast<float>(occupied->wipers.Position(Wiper));
}

// the knob of the reducer valve of a pneumatic wiper: it keeps turning for as long as it is held, see turnWiperReducers()
void TTrain::OnCommand_wiperreducerincrease(TTrain *Train, command_data const &Command)
{
	auto const wiper{static_cast<int>(Command.command) - static_cast<int>(user_command::wiper1reducerincrease)};
	Train->wiperReducerChanges[wiper] = Command.action == GLFW_RELEASE ? 0 : 1;
}

void TTrain::OnCommand_wiperreducerdecrease(TTrain *Train, command_data const &Command)
{
	auto const wiper{static_cast<int>(Command.command) - static_cast<int>(user_command::wiper1reducerdecrease)};
	Train->wiperReducerChanges[wiper] = Command.action == GLFW_RELEASE ? 0 : -1;
}

// the knob of the reducer of a wiper set to the position in param1, 0 closed .. 1 its full outlet: dragged with the mouse
// (drag: of its wiperNreducer:), or by an axis of a gamepad
void TTrain::OnCommand_wiperreducerset(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_RELEASE)
	{
		return;
	}
	auto const wiper{static_cast<int>(Command.command) - static_cast<int>(user_command::wiper1reducerset)};
	Train->occupied->wipers.SetReducer(wiper, Command.param1);
}

universal_drag::direction TTrain::WiperReducerDragDirection(int const Wiper) const
{
	if (Wiper < 0 || Wiper >= physics::Wipers::controlCount || wiperReducerGauges[Wiper].SubModel == nullptr)
	{
		return universal_drag::direction::none;
	}
	return wiperReducerGauges[Wiper].drag();
}

float TTrain::WiperReducerSetting(int const Wiper) const
{
	return static_cast<float>(occupied->wipers.ReducerSetting(Wiper));
}

void TTrain::OnCommand_reverserincrease(TTrain *Train, command_data const &Command)
{
	if (network::SessionClient::Instance().IsAdminStopped())
		return;

	if (Command.action == GLFW_PRESS)
	{

		// HACK: master controller position isn't set in occupied vehicle in E(D)MUs
		// so we do a manual check in relevant vehicle here
		if (false == Train->controlled->EIMDirectionChangeAllow())
		{
			return;
		}

		// aktualizacja skrajnych pojazdów w składzie
		if (Train->occupied->DirectionForward() && Train->occupied->DirActive && Train->DynamicObject->Mechanik)
		{

			Train->DynamicObject->Mechanik->DirectionChange();
		}
	}
}

void TTrain::OnCommand_reverserdecrease(TTrain *Train, command_data const &Command)
{
	if (network::SessionClient::Instance().IsAdminStopped())
		return;

	if (Command.action == GLFW_PRESS)
	{

		// HACK: master controller position isn't set in occupied vehicle in E(D)MUs
		// so we do a manual check in relevant vehicle here
		if (false == Train->controlled->EIMDirectionChangeAllow())
		{
			return;
		}

		// aktualizacja skrajnych pojazdów w składzie
		if (Train->occupied->DirectionBackward() && Train->occupied->DirActive && Train->DynamicObject->Mechanik)
		{

			Train->DynamicObject->Mechanik->DirectionChange();
		}
	}
}

void TTrain::OnCommand_reverserforwardhigh(TTrain *Train, command_data const &Command)
{
	if (network::SessionClient::Instance().IsAdminStopped())
		return;

	if (Command.action == GLFW_PRESS)
	{

		// HACK: master controller position isn't set in occupied vehicle in E(D)MUs
		// so we do a manual check in relevant vehicle here
		if (false == Train->controlled->EIMDirectionChangeAllow())
		{
			return;
		}

		// HACK: try to move the reverser one position back, in case it's set to "high forward"
		OnCommand_reverserdecrease(Train, Command);

		if (Train->occupied->DirActive < 1)
		{

			while (Train->occupied->DirActive < 1 && true == Train->occupied->DirectionForward())
			{
				// all work is done in the header
			}
			// aktualizacja skrajnych pojazdów w składzie
			if (Train->occupied->DirActive == 1 && Train->DynamicObject->Mechanik)
			{

				Train->DynamicObject->Mechanik->DirectionChange();
			}
		}
		OnCommand_reverserincrease(Train, Command);
	}
}

void TTrain::OnCommand_reverserforward(TTrain *Train, command_data const &Command)
{
	if (network::SessionClient::Instance().IsAdminStopped())
		return;

	if (Command.action == GLFW_PRESS)
	{

		// HACK: master controller position isn't set in occupied vehicle in E(D)MUs
		// so we do a manual check in relevant vehicle here
		if (false == Train->controlled->EIMDirectionChangeAllow())
		{
			return;
		}

		// HACK: try to move the reverser one position back, in case it's set to "high forward"
		// OnCommand_reverserdecrease( Train, Command );
		// visual feedback
		Train->ggDirForwardButton.UpdateValue(1.0, Train->dsbSwitch);

		if (Train->occupied->DirActive == 0)
		{

			while (Train->occupied->DirActive < 1 && true == Train->occupied->DirectionForward())
			{
				// all work is done in the header
			}
			// aktualizacja skrajnych pojazdów w składzie
			if (Train->occupied->DirActive == 1 && Train->DynamicObject->Mechanik)
			{

				Train->DynamicObject->Mechanik->DirectionChange();
			}
		}
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// release
		// visual feedback
		Train->ggDirForwardButton.UpdateValue(0.0, Train->dsbSwitch);
	}
}

void TTrain::OnCommand_reverserneutral(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{

		// HACK: master controller position isn't set in occupied vehicle in E(D)MUs
		// so we do a manual check in relevant vehicle here
		if (false == Train->controlled->EIMDirectionChangeAllow())
		{
			return;
		}
		// visual feedback
		Train->ggDirNeutralButton.UpdateValue(1.0, Train->dsbSwitch);
		while (Train->occupied->DirActive < 0 && true == Train->occupied->DirectionForward())
		{
			// all work is done in the header
		}
		while (Train->occupied->DirActive > 0 && true == Train->occupied->DirectionBackward())
		{
			// all work is done in the header
		}
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// release
		// visual feedback
		Train->ggDirNeutralButton.UpdateValue(0.0, Train->dsbSwitch);
	}
}

void TTrain::OnCommand_reverserbackward(TTrain *Train, command_data const &Command)
{
	if (network::SessionClient::Instance().IsAdminStopped())
		return;

	if (Command.action == GLFW_PRESS)
	{

		// HACK: master controller position isn't set in occupied vehicle in E(D)MUs
		// so we do a manual check in relevant vehicle here
		if (false == Train->controlled->EIMDirectionChangeAllow())
		{
			return;
		}
		Train->ggDirBackwardButton.UpdateValue(1.0, Train->dsbSwitch);
		if (Train->occupied->DirActive == 0)
		{

			while (Train->occupied->DirActive > -1 && true == Train->occupied->DirectionBackward())
			{
				// all work is done in the header
			}
			// aktualizacja skrajnych pojazdów w składzie
			if (Train->occupied->DirActive == -1 && Train->DynamicObject->Mechanik)
			{

				Train->DynamicObject->Mechanik->DirectionChange();
			}
		}
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// release
		// visual feedback
		Train->ggDirBackwardButton.UpdateValue(0.0, Train->dsbSwitch);
	}
}

void TTrain::OnCommand_alerteracknowledge(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggSecurityResetButton.UpdateValue(1.0, Train->dsbSwitch);

		// a passive device (AwareSystem=Passive) is held before the reverser leaves neutral, too
		if (Train->occupied->TrainType() == train_type::emu || Train->occupied->DirActive != 0 || Train->occupied->SecuritySystem.is_passive_device())
			Train->occupied->SecuritySystem.acknowledge_press();
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// visual feedback
		Train->ggSecurityResetButton.UpdateValue(0.0);

		// whatever the reverser is set to now, it could have been moved to neutral with the button held down
		Train->occupied->SecuritySystem.acknowledge_release();
	}
}

void TTrain::OnCommand_etcsdmi(TTrain *Train, command_data const &Command)
{
	if (Command.action != GLFW_PRESS)
		return;
	Train->occupied->AtpDmi(static_cast<physics::EtcsRequest>(static_cast<int>(Command.param1)), static_cast<int>(Command.param2));
	if (Train->etcsClickSound)
	{
		Train->etcsClickSound->gain(Train->etcsClickSound->m_amplitudeoffset + Train->etcsClickSound->m_amplitudefactor);
		Train->etcsClickSound->play(sound_flags::exclusive);
	}
}

void TTrain::OnCommand_cabsignalacknowledge(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_PRESS)
	{
		if (Train->occupied->SecuritySystem.has_separate_acknowledge())
		{
			Train->occupied->SecuritySystem.cabsignal_reset();
			Train->ggSHPResetButton.UpdateValue(1.0, Train->dsbSwitch);
		}
	}
	else if (Command.action == GLFW_RELEASE)
	{
		Train->ggSHPResetButton.UpdateValue(0.0);
	}
}

void TTrain::OnCommand_batterytoggle(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_RELEASE)
	{
		// the press has already switched the battery over, so its state doesn't tell which of the buttons is held down
		OnCommand_batteryenable(Train, Command);
		OnCommand_batterydisable(Train, Command);
		return;
	}
	if (Train->allowBatteryToggle || Command.action != GLFW_REPEAT)
	{
		// keep the switch from flipping back and forth if key is held down
		if (false == Train->occupied->lowVoltage.Is24vAvailable())
		{
			// turn on
			OnCommand_batteryenable(Train, Command);
		}
		else
		{
			// turn off
			OnCommand_batterydisable(Train, Command);
		}
	}
}

namespace
{
// the lights depend on the state of the battery, so they are set again right after it has been switched
void refreshLightsAfterBatterySwitch(TTrain *const Train)
{
	if (Train->Occupied()->LightsPosNo > 0)
	{
		Train->Dynamic()->SetLights();
	}
}
} // namespace

void TTrain::OnCommand_batteryenable(TTrain *Train, command_data const &Command)
{
	if (!Train->occupied->lowVoltage.config.batteryButtonImpulse)
	{ // regular button behavior
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggBatteryButton.UpdateValue(1.0f, Train->dsbSwitch);
			Train->ggBatteryOnButton.UpdateValue(1.0f, Train->dsbSwitch);

			Train->occupied->BatterySwitch(true);
			Train->allowBatteryToggle = false;
			// side-effects
			refreshLightsAfterBatterySwitch(Train);
		}
		else if (Command.action == GLFW_RELEASE)
		{
			if (Train->ggBatteryButton.type() == TGaugeType::push)
			{
				// return the switch to neutral position
				Train->ggBatteryButton.UpdateValue(0.5f);
			}
			Train->ggBatteryOnButton.UpdateValue(0.0f, Train->dsbSwitch);
			Train->allowBatteryToggle = true;
		}
	}
	else // impulse button behavior
	{
		if (Command.action == GLFW_PRESS)
		{
			if (Train->occupied->lowVoltage.config.batteryButtonHeld)
			{
				// jesli przycisk trzeba przytrzymac
				Train->ggBatteryButton.UpdateValue(1.0f, Train->dsbSwitch);
				Train->ggBatteryOnButton.UpdateValue(1.0f, Train->dsbSwitch);
				Train->fBatteryTimer = Train->occupied->lowVoltage.config.batteryButtonHoldTime; // start timer
			}
			else
			{
				// jesli przycisk dziala od razu
				Train->occupied->BatterySwitch(true);
				Train->allowBatteryToggle = false;
				// side-effects
				refreshLightsAfterBatterySwitch(Train);

				// visual feedback
				Train->ggBatteryButton.UpdateValue(1.0f, Train->dsbSwitch);
				Train->ggBatteryOnButton.UpdateValue(1.0f, Train->dsbSwitch);
			}
		}
		else if (Command.action == GLFW_RELEASE)
		{
			// visual feedback
			Train->ggBatteryButton.UpdateValue(0.0f, Train->dsbSwitch);
			Train->ggBatteryOnButton.UpdateValue(0.0f, Train->dsbSwitch);
			Train->fBatteryTimer = -1.f; //
			Train->allowBatteryToggle = true;
			Train->batteryButtonFired = false;
		}
		else if (Command.action == GLFW_REPEAT && Train->occupied->lowVoltage.config.batteryButtonHeld && Train->fBatteryTimer <= 0.0 && Train->occupied->lowVoltage.IsBatteryOn() == false &&
		         !Train->batteryButtonFired)
		{
			// trzymamy przycisk
			Train->occupied->BatterySwitch(true);
			Train->batteryButtonFired = true;

			// side-effects
			refreshLightsAfterBatterySwitch(Train);
			Train->allowBatteryToggle = false;
		}
	}
}

void TTrain::OnCommand_batterydisable(TTrain *Train, command_data const &Command)
{
	if (!Train->occupied->lowVoltage.config.batteryButtonImpulse)
	{ // regular button behavior
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggBatteryButton.UpdateValue(0.0f, Train->dsbSwitch);
			Train->ggBatteryOffButton.UpdateValue(1.0f, Train->dsbSwitch);

			Train->occupied->BatterySwitch(false);

			// side-effects
			refreshLightsAfterBatterySwitch(Train);
		}
		else if (Command.action == GLFW_RELEASE)
		{
			if (Train->ggBatteryButton.type() == TGaugeType::push)
			{
				// return the switch to neutral position
				Train->ggBatteryButton.UpdateValue(0.5f);
			}
			Train->ggBatteryOffButton.UpdateValue(0.0f, Train->dsbSwitch);
		}
	}
	else // impulse button behavior
	{
		if (Command.action == GLFW_PRESS)
		{
			if (Train->occupied->lowVoltage.config.batteryButtonHeld)
			{
				// jesli przycisk trzeba przytrzymac
				Train->ggBatteryButton.UpdateValue(1.0f, Train->dsbSwitch);
				Train->ggBatteryOffButton.UpdateValue(1.0f, Train->dsbSwitch);
				Train->fBatteryTimer = Train->occupied->lowVoltage.config.batteryButtonHoldTime; // start timer
			}
			else
			{
				// jesli przycisk dziala od razu
				Train->occupied->BatterySwitch(false);
				Train->allowBatteryToggle = false;

				// side-effects
				refreshLightsAfterBatterySwitch(Train);
				// visual feedback
				Train->ggBatteryButton.UpdateValue(1.0f, Train->dsbSwitch);
				Train->ggBatteryOffButton.UpdateValue(1.0f, Train->dsbSwitch);
			}
		}
		else if (Command.action == GLFW_RELEASE)
		{
			// visual feedback
			Train->ggBatteryButton.UpdateValue(0.0f, Train->dsbSwitch);
			Train->ggBatteryOffButton.UpdateValue(0.0f, Train->dsbSwitch);
			Train->allowBatteryToggle = true;
			Train->batteryButtonFired = false;
		}
		else if (Command.action == GLFW_REPEAT && Train->occupied->lowVoltage.config.batteryButtonHeld && Train->fBatteryTimer <= 0.0 && Train->occupied->lowVoltage.IsBatteryOn() == true &&
		         !Train->batteryButtonFired)
		{
			// trzymamy przycisk
			Train->occupied->BatterySwitch(false);
			Train->batteryButtonFired = true;

			// side-effects
			refreshLightsAfterBatterySwitch(Train);
			Train->allowBatteryToggle = false;
		}
	}
}

void TTrain::OnCommand_cabactivationtoggle(TTrain *Train, command_data const &Command)
{

	if (Command.action != GLFW_REPEAT)
	{
		// keep the switch from flipping back and forth if key is held down
		if (0 == Train->occupied->CabActive)
		{
			// turn on
			OnCommand_cabactivationenable(Train, Command);
		}
		else
		{
			// turn off
			OnCommand_cabactivationdisable(Train, Command);
		}
	}
}

void TTrain::OnCommand_cabactivationenable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		if (Train->ggCabActivationButton.type() == TGaugeType::push)
		{
			Train->ggCabActivationButton.UpdateValue(1.0f, Train->dsbSwitch);
		}

		Train->occupied->CabActivisation();

		// side-effects
		if (Train->occupied->LightsPosNo > 0)
		{
			Train->Dynamic()->SetLights();
		}
	}
	else if (Command.action == GLFW_RELEASE && Train->ggCabActivationButton.type() == TGaugeType::push)
	{
		// return the switch to neutral position
		Train->ggCabActivationButton.UpdateValue(0.5f);
	}
}

void TTrain::OnCommand_cabactivationdisable(TTrain *Train, command_data const &Command)
{
	// TBD, GE#673: ewentualnie zablokować z FIZ, np. w samochodach się nie odłącza akumulatora
	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		if (Train->ggCabActivationButton.type() == TGaugeType::push)
		{
			Train->ggCabActivationButton.UpdateValue(0.0f, Train->dsbSwitch);
		}

		Train->occupied->CabDeactivisation();
		if (Train->occupied->LightsPosNo > 0 && Train->occupied->InactiveCabFlag & activation::redmarkers)
		{
			Train->Dynamic()->SetLights();
		}
	}
	else if (Command.action == GLFW_RELEASE && Train->ggCabActivationButton.type() == TGaugeType::push)
	{
		// return the switch to neutral position
		Train->ggCabActivationButton.UpdateValue(0.5f);
	}
}

void TTrain::OnCommand_cabchangeforward(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		if (auto const movedirection{1}; false == Train->CabChange(movedirection))
		{
			using enum VehicleEnd;
			auto const exitdirection{(movedirection > 0 ? front : rear)};
			if (Train->occupied->Couplers[exitdirection].CouplingFlag.HasAll(Coupling::gangway))
			{
				// przejscie do nastepnego pojazdu
				auto *targetvehicle = exitdirection == front ? Train->DynamicObject->PrevConnected() : Train->DynamicObject->NextConnected();
				targetvehicle->physics->SetCabOccupied(Train->occupied->Neighbours[exitdirection].vehicle_end ? -1 : 1);
				Train->MoveToVehicle(targetvehicle);
			}
		}
		// HACK: match consist door permit state with the preset in the active cab
		if (Train->ggDoorPermitPresetButton.SubModel != nullptr)
		{
			Train->occupied->ChangeDoorPermitPreset(0);
		}
		// HACK: update lights state
		if (Train->occupied->LightsPosNo > 0)
		{
			Train->DynamicObject->SetLights();
		}
	}
}

void TTrain::OnCommand_cabchangebackward(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		if (auto const movedirection{-1}; false == Train->CabChange(movedirection))
		{
			using enum VehicleEnd;
			// current vehicle doesn't extend any farther in this direction, check if we there's one connected we can move to
			auto const exitdirection{(movedirection > 0 ? front : rear)};
			if (Train->occupied->Couplers[exitdirection].CouplingFlag.HasAll(Coupling::gangway))
			{
				// przejscie do nastepnego pojazdu
				auto *targetvehicle = exitdirection == front ? Train->DynamicObject->PrevConnected() : Train->DynamicObject->NextConnected();
				targetvehicle->physics->SetCabOccupied(Train->occupied->Neighbours[exitdirection].vehicle_end ? -1 : 1);
				Train->MoveToVehicle(targetvehicle);
			}
		}
		// HACK: match consist door permit state with the preset in the active cab
		if (Train->ggDoorPermitPresetButton.SubModel != nullptr)
		{
			Train->occupied->ChangeDoorPermitPreset(0);
		}
		// HACK: update lights state
		if (Train->occupied->LightsPosNo > 0)
		{
			Train->DynamicObject->SetLights();
		}
	}
}

void TTrain::OnCommand_vehiclemoveforwards(TTrain *Train, const command_data &Command)
{
	if (Command.action == GLFW_RELEASE || !DebugModeFlag || network::SessionClient::Instance().RefuseMove())
		return;

	Train->DynamicObject->move_set(100.0);
}

void TTrain::OnCommand_vehiclemovebackwards(TTrain *Train, const command_data &Command)
{
	if (Command.action == GLFW_RELEASE || !DebugModeFlag || network::SessionClient::Instance().RefuseMove())
		return;

	Train->DynamicObject->move_set(-100.0);
}

void TTrain::OnCommand_vehicleboost(TTrain *Train, const command_data &Command)
{
	if (Command.action == GLFW_RELEASE || !DebugModeFlag)
		return;

	double const boost{Command.param1 != 0.0 ? command_bounds::Boost(Command.param1) : 2.78};

	if (Train->DynamicObject == nullptr)
	{
		return;
	}

	auto *vehicle{Train->DynamicObject};
	while (vehicle)
	{
		vehicle->physics->SetV(vehicle->physics->V() + vehicle->DirectionGet() * boost);
		vehicle = vehicle->Next(); // pozostałe też
	}
	vehicle = Train->DynamicObject->Prev();
	while (vehicle)
	{
		vehicle->physics->SetV(vehicle->physics->V() + vehicle->DirectionGet() * boost);
		vehicle = vehicle->Prev(); // w drugą stronę też
	}
}
