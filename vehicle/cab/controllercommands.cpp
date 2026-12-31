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

// the commands of the controllers: the master, the secondary and the dynamic brake one, the speed regulator

#include "stdafx.h"
#include "vehicle/Train.h"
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
#include "vehicle/crew.h"
#include "vehicle/cab/internal.h"

namespace
{

// the secondary controller increased:
// HACK: potentially animate push or pushtoggle control
void animateSecondControllerIncrease(TTrain *train, command_data const &command)
{
	if (train->ggScndCtrl.is_push())
	{
		auto const activeposition{1.f};
		auto const neutralposition{train->ggScndCtrl.is_toggle() ? 0.5f : 0.f};
		train->ggScndCtrl.UpdateValue(command.action == GLFW_RELEASE ? neutralposition : activeposition, train->dsbSwitch);
	}
}

// the secondary controller increased:
// potentially animate tempomat button, unless the cruise control has its own
void animateTempomatButtonIncrease(TTrain *train, command_data const &command)
{
	if (train->ggScndCtrlButton.is_push() && train->Controlled()->ScndCtrlPos() <= 1 && false == train->Controlled()->IsSpeedCtrlSeparate())
	{
		train->ggScndCtrlButton.UpdateValue(command.action == GLFW_RELEASE ? 0.f : 1.f, train->dsbSwitch);
	}
}

// the secondary controller decreased:
// HACK: potentially animate push or pushtoggle control
void animateSecondControllerDecrease(TTrain *train, command_data const &command)
{
	if (train->ggScndCtrl.is_push())
	{
		auto const activeposition{train->ggScndCtrl.is_toggle() ? 0.f : 1.f};
		auto const neutralposition{train->ggScndCtrl.is_toggle() ? 0.5f : 0.f};
		train->ggScndCtrl.UpdateValue(command.action == GLFW_RELEASE ? neutralposition : activeposition, train->dsbSwitch);
	}
}

// the secondary controller decreased:
// potentially animate tempomat button, unless the cruise control has its own
void animateTempomatButtonDecrease(TTrain *train, command_data const &command, control_mapper const &controlMapper)
{
	if (train->ggScndCtrlButton.is_push() && train->Controlled()->ScndCtrlPos() <= 1 && false == train->Controlled()->IsSpeedCtrlSeparate())
	{
		if (controlMapper.contains("tempomatoff_sw:"))
		{
			train->ggScndCtrlOffButton.UpdateValue(command.action == GLFW_RELEASE ? 0.f : 1.f, train->dsbSwitch);
		}
		else
		{
			train->ggScndCtrlButton.UpdateValue(command.action == GLFW_RELEASE ? 0.f : 1.f, train->dsbSwitch);
		}
	}
}

} // namespace

// command handlers
void TTrain::OnCommand_aidriverenable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// on press
		if (Train->DynamicObject->Mechanik == nullptr)
		{
			return;
		}

		if (true == Train->DynamicObject->Mechanik->AIControllFlag())
		{
			// so that it doesn't have to be turned off to be reset
			Train->DynamicObject->Mechanik->TakeControl(false);
		}
		Train->DynamicObject->Mechanik->TakeControl(true);
	}
}

void TTrain::OnCommand_aidriverdisable(TTrain *Train, command_data const &Command)
{

	// on press
	if (Command.action == GLFW_PRESS && Train->DynamicObject->Mechanik)
		Train->DynamicObject->Mechanik->TakeControl(false);
}
auto const EU07_CONTROLLER_KEYBOARDETURNDELAY{1.5f};

void TTrain::OnCommand_jointcontrollerset(TTrain *Train, command_data const &Command)
{

	if (Command.action != GLFW_RELEASE)
	{
		// on press or hold
		// value controls brake in range 0-0.5, master controller in range 0.5-1.0
		if (Command.param1 >= 0.5)
		{
			Train->set_master_controller((Command.param1 * 2 - 1) *
			                             (Train->controlled->CoupledCtrl ? Train->controlled->MainCtrlPosNo + Train->controlled->ScndCtrlPosNo() : Train->controlled->MainCtrlPosNo));
			Train->m_mastercontrollerinuse = true;
			// when SplitEDPneumaticBrake is active the joint controller's negative range
			// commands the dedicated dynamic-brake lever instead of the local pneumatic brake
			if (Train->controlled->brakes.electrodynamic.splitFromPneumatic)
			{
				Train->controlled->DynamicBrakeLevelSet(0.0);
			}
			else
			{
				Train->occupied->brakes.SetIndependentPosition(0);
			}
		}
		else
		{
			auto const negativeRange{std::clamp(1.0 - Command.param1 * 2, 0.0, 1.0)};
			if (Train->controlled->brakes.electrodynamic.splitFromPneumatic)
			{
				// negative range of jointctrl drives only ED braking, local pneumatic brake stays untouched.
				// snap to DBPN discrete stops so the lever animates step-by-step
				auto const stepCount{std::max(1, Train->controlled->brakes.electrodynamic.controllerPositions)};
				auto const snapped{std::round(negativeRange * stepCount) / stepCount};
				Train->controlled->DynamicBrakeLevelSet(snapped);
			}
			else
			{
				Train->occupied->brakes.SetIndependentPosition(negativeRange);
			}
			if (Train->controlled->MainCtrlPowerPos() > 0)
			{
				Train->set_master_controller(Train->controlled->MainCtrlNoPowerPos());
			}
		}
	}
	else
	{
		// release
		Train->m_mastercontrollerinuse = false;
		Train->m_mastercontrollerreturndelay = EU07_CONTROLLER_BASERETURNDELAY; // NOTE: keyboard return delay is omitted for other input sources
	}
}

void TTrain::OnCommand_mastercontrollerincrease(TTrain *Train, command_data const &Command)
{

	if (Command.action != GLFW_RELEASE)
	{
		// on press or hold
		auto const splitMode{Train->controlled->brakes.electrodynamic.splitFromPneumatic};
		// when SplitEDPneumaticBrake is true the joint controller's negative range maps
		// to the dedicated dynamic-brake lever (DynamicBrakeCtrl) rather than to LocalBrake
		auto const negativeRangeActive{splitMode ? Train->controlled->brakes.electrodynamic.controllerPosition > 0.0 : Train->occupied->brakes.IndependentPosition() > 0.0};
		if (Train->ggJointCtrl.SubModel != nullptr && negativeRangeActive)
		{
			if (splitMode)
			{
				OnCommand_DynamicBrakeControllerDecrease(Train, Command);
				Train->m_mastercontrollerinuse = true;
			}
			else
			{
				OnCommand_independentbrakedecrease(Train, Command);
			}
		}
		else
		{
			Train->controlled->IncMainCtrl(1);
			Train->m_mastercontrollerinuse = true;
		}
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// release
		Train->m_mastercontrollerinuse = false;
		Train->m_mastercontrollerreturndelay = EU07_CONTROLLER_KEYBOARDETURNDELAY + EU07_CONTROLLER_BASERETURNDELAY;
	}
}

void TTrain::OnCommand_mastercontrollerincreasefast(TTrain *Train, command_data const &Command)
{

	if (Command.action != GLFW_RELEASE)
	{
		// on press or hold
		auto const splitMode{Train->controlled->brakes.electrodynamic.splitFromPneumatic};
		auto const negativeRangeActive{splitMode ? Train->controlled->brakes.electrodynamic.controllerPosition > 0.0 : Train->occupied->brakes.IndependentPosition() > 0.0};
		if (Train->ggJointCtrl.SubModel != nullptr && negativeRangeActive)
		{
			if (splitMode)
			{
				OnCommand_DynamicBrakeControllerDecreaseFast(Train, Command);
				Train->m_mastercontrollerinuse = true;
			}
			else
			{
				OnCommand_independentbrakedecreasefast(Train, Command);
			}
		}
		else
		{
			Train->controlled->IncMainCtrl(Train->controlled->MainCtrlPosNo);
			Train->m_mastercontrollerinuse = true;
		}
	}
	else
	{
		// release
		Train->m_mastercontrollerinuse = false;
		Train->m_mastercontrollerreturndelay = EU07_CONTROLLER_KEYBOARDETURNDELAY + EU07_CONTROLLER_BASERETURNDELAY;
	}
}

void TTrain::OnCommand_mastercontrollerdecrease(TTrain *Train, command_data const &Command)
{

	if (Command.action != GLFW_RELEASE)
	{
		// on press or hold
		auto const splitMode{Train->controlled->brakes.electrodynamic.splitFromPneumatic};
		if (Train->ggJointCtrl.SubModel != nullptr && Train->controlled->IsMainCtrlNoPowerPos())
		{
			// negative range of jointctrl: ED brake when split, otherwise pneumatic local brake
			if (splitMode)
			{
				OnCommand_DynamicBrakeControllerIncrease(Train, Command);
				Train->m_mastercontrollerinuse = true;
			}
			else
			{
				OnCommand_independentbrakeincrease(Train, Command);
			}
		}
		else
		{
			Train->controlled->DecMainCtrl(1);
			Train->m_mastercontrollerinuse = true;
		}
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// release
		Train->m_mastercontrollerinuse = false;
		Train->m_mastercontrollerreturndelay = EU07_CONTROLLER_KEYBOARDETURNDELAY + EU07_CONTROLLER_BASERETURNDELAY;
	}
}

void TTrain::OnCommand_mastercontrollerdecreasefast(TTrain *Train, command_data const &Command)
{

	if (Command.action != GLFW_RELEASE)
	{
		// on press or hold
		auto const splitMode{Train->controlled->brakes.electrodynamic.splitFromPneumatic};
		if (Train->ggJointCtrl.SubModel != nullptr && Train->controlled->IsMainCtrlNoPowerPos())
		{
			if (splitMode)
			{
				OnCommand_DynamicBrakeControllerIncreaseFast(Train, Command);
				Train->m_mastercontrollerinuse = true;
			}
			else
			{
				OnCommand_independentbrakeincreasefast(Train, Command);
			}
		}
		else
		{
			Train->controlled->DecMainCtrl(Train->controlled->MainCtrlPowerPos());
			Train->m_mastercontrollerinuse = true;
		}
	}
	else
	{
		// release
		Train->m_mastercontrollerinuse = false;
		Train->m_mastercontrollerreturndelay = EU07_CONTROLLER_KEYBOARDETURNDELAY + EU07_CONTROLLER_BASERETURNDELAY;
	}
}

void TTrain::OnCommand_mastercontrollerset(TTrain *Train, command_data const &Command)
{

	if (Command.action != GLFW_RELEASE)
	{
		// on press or hold
		Train->set_master_controller(Command.param1);
		Train->m_mastercontrollerinuse = true;
	}
	else
	{
		// release
		Train->m_mastercontrollerinuse = false;
		Train->m_mastercontrollerreturndelay = EU07_CONTROLLER_BASERETURNDELAY; // NOTE: keyboard return delay is omitted for other input sources
	}
}
void TTrain::OnCommand_DynamicBrakeControllerIncrease(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_RELEASE)
	{
		return;
	}
	if (false == Train->controlled->brakes.electrodynamic.splitFromPneumatic)
	{
		return;
	}

	// step exactly one stop (1 / DBPN) per command, matching the discrete behaviour of jointctrl
	Train->controlled->IncDynamicBrakeLevel(1.0f);
}

void TTrain::OnCommand_DynamicBrakeControllerIncreaseFast(TTrain *Train, command_data const &Command)
{
	if (Command.action != GLFW_PRESS)
	{
		return;
	}
	if (false == Train->controlled->brakes.electrodynamic.splitFromPneumatic)
	{
		return;
	}

	Train->controlled->IncDynamicBrakeLevel(static_cast<float>(Train->controlled->brakes.electrodynamic.controllerPositions));
}

void TTrain::OnCommand_DynamicBrakeControllerDecrease(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_RELEASE)
	{
		return;
	}
	if (false == Train->controlled->brakes.electrodynamic.splitFromPneumatic)
	{
		return;
	}

	// step exactly one stop (1 / DBPN) per command, matching the discrete behaviour of jointctrl
	Train->controlled->DecDynamicBrakeLevel(1.0f);
}

void TTrain::OnCommand_DynamicBrakeControllerDecreaseFast(TTrain *Train, command_data const &Command)
{
	if (Command.action != GLFW_PRESS)
	{
		return;
	}
	if (false == Train->controlled->brakes.electrodynamic.splitFromPneumatic)
	{
		return;
	}

	Train->controlled->DecDynamicBrakeLevel(static_cast<float>(Train->controlled->brakes.electrodynamic.controllerPositions));
}

void TTrain::OnCommand_DynamicBrakeControllerSet(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_RELEASE)
	{
		return;
	}
	if (false == Train->controlled->brakes.electrodynamic.splitFromPneumatic)
	{
		return;
	}

	// when input source uses raw 0..1 value, snap to nearest DBPN step
	auto const target{std::clamp(Command.param1, 0.0, 1.0)};
	auto const stepCount{std::max(1, Train->controlled->brakes.electrodynamic.controllerPositions)};
	auto const snapped{std::round(target * stepCount) / stepCount};
	Train->controlled->DynamicBrakeLevelSet(snapped);
}

void TTrain::OnCommand_secondcontrollerincrease(TTrain *Train, command_data const &Command)
{

	if (Train->controlled->EngineType == TEngineType::DieselElectric && true == Train->controlled->ShuntModeAllow && true == Train->controlled->ShuntMode)
	{
		if (Command.action != GLFW_RELEASE)
		{
			Train->controlled->SetAnPos(std::clamp(Train->controlled->AnPos() + 0.025, 0.0, 1.0));
		}
	}
	else
	{
		// regular mode
		// push or pushtoggle control type
		if (Train->ggScndCtrl.is_push())
		{
			if (Command.action == GLFW_PRESS)
			{
				// activate on press
				Train->controlled->IncScndCtrl(1);
			}
		}
		// toggle control type
		else
		{
			if (Command.action != GLFW_RELEASE)
			{
				Train->controlled->IncScndCtrl(1);
			}
		}
		// HACK: potentially animate push or pushtoggle control
		animateSecondControllerIncrease(Train, Command);
		// potentially animate tempomat button, unless the cruise control has its own
		animateTempomatButtonIncrease(Train, Command);
	}
}

void TTrain::OnCommand_secondcontrollerincreasefast(TTrain *Train, command_data const &Command)
{

	if (Command.action != GLFW_RELEASE)
	{
		// on press or hold
		if (Train->controlled->EngineType == TEngineType::DieselElectric && true == Train->controlled->ShuntMode)
		{
			Train->controlled->SetAnPos(1.0);
		}
		else
		{
			Train->controlled->IncScndCtrl(2);
		}
	}
}

void TTrain::OnCommand_notchingrelaytoggle(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// only reacting to press, so the switch doesn't flip back and forth if key is held down
		if (false == Train->occupied->AutoRelayFlag())
		{
			// turn on
			Train->occupied->AutoRelaySwitch(true);
		}
		else
		{
			// turn off
			Train->occupied->AutoRelaySwitch(false);
		}
		// visual feedback
		Train->ggAutoRelayButton.UpdateValue(Train->occupied->AutoRelayFlag() ? 1.f : 0.f, Train->dsbSwitch);
	}
}

void TTrain::OnCommand_tempomattoggle(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggScndCtrlButton.is_push())
	{
		// impulse switch
		if (Command.action == GLFW_RELEASE)
		{
			// just move the button(s) back to default position
			// visual feedback
			Train->ggScndCtrlButton.UpdateValue(0.0, Train->dsbSwitch);
			Train->ggScndCtrlOffButton.UpdateValue(0.0, Train->dsbSwitch);
			return;
		}
		// glfw_press
		if (false == Train->controlled->IsSpeedCtrlEngaged())
		{
			// turn on if it's not active
			Train->controlled->SpeedCtrlSwitch(true);
			// visual feedback
			Train->ggScndCtrlButton.UpdateValue(1.0, Train->dsbSwitch);
		}
		else
		{
			// otherwise turn off
			Train->controlled->SpeedCtrlSwitch(false);
			// visual feedback
			if (Train->m_controlmapper.contains("tempomatoff_sw:"))
			{
				Train->ggScndCtrlOffButton.UpdateValue(1.0, Train->dsbSwitch);
			}
			else
			{
				Train->ggScndCtrlButton.UpdateValue(1.0, Train->dsbSwitch);
			}
		}
	}
	else
	{
		// two-state switch
		if (Command.action == GLFW_RELEASE)
		{
			return;
		}

		if (false == Train->controlled->IsSpeedCtrlEngaged())
		{
			// turn on
			Train->controlled->SpeedCtrlSwitch(true);
			// visual feedback
			Train->ggScndCtrlButton.UpdateValue(1.0, Train->dsbSwitch);
		}
		else
		{
			// turn off
			Train->controlled->SpeedCtrlSwitch(false);
			// visual feedback
			Train->ggScndCtrlButton.UpdateValue(0.0, Train->dsbSwitch);
		}
	}
}

// the off button of the cruise control: a press with the cruise control off changes nothing
void TTrain::OnCommand_tempomatdisable(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_REPEAT)
	{
		return;
	}
	if (Command.action == GLFW_PRESS && Train->controlled->IsSpeedCtrlEngaged())
	{
		Train->controlled->SpeedCtrlSwitch(false);
	}
	// visual feedback
	Train->ggScndCtrlOffButton.UpdateValue(Command.action == GLFW_PRESS ? 1.0 : 0.0, Train->dsbSwitch);
}

// it acts on the vehicle, not by its handles: those may be locked in an inactive cab, or hold what was asked for before
void TTrain::OnCommand_controllerpoweroff(TTrain *Train, command_data const &Command)
{
	if (Command.action != GLFW_PRESS)
	{
		return;
	}
	Train->m_mastercontrollerinuse = false;
	// in a car without motors the demand of its controller is worked out there, not in the powered one
	if (false == crew::gives_power(*Train->controlled) && false == crew::gives_power(*Train->occupied))
	{
		return;
	}
	crew::cut_power(*Train->controlled);
	if (Train->occupied != Train->controlled)
	{
		crew::cut_power(*Train->occupied);
	}
	WriteLog("the power is taken off, as who set the controller is gone");
}

void TTrain::OnCommand_distancecounteractivate(TTrain *Train, command_data const &Command)
{
	// NOTE: distance meter activation button is presumed to be of impulse type
	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggDistanceCounterButton.UpdateValue(1.0, Train->dsbSwitch);
		// activate or start anew
		if (Train->occupied->isDoubleClickForMeasureNeeded)
		{
			// the measurement started with a double click
			if (Train->trainLengthMeasureTimer >= 0.f) // the second click came in time
				Train->m_distancecounter = 0.f; // start the measurement
			else
				Train->trainLengthMeasureTimer = Train->occupied->DistanceCounterDoublePressPeriod; // start the timer anew
		}
		else
		{
			// a single click
			Train->m_distancecounter = 0.f;
		}
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// visual feedback
		Train->ggDistanceCounterButton.UpdateValue(0.0, Train->dsbSwitch);
	}
}

void TTrain::OnCommand_mucurrentindicatorothersourceactivate(TTrain *Train, command_data const &Command)
{

	if (Train->ggNextCurrentButton.SubModel == nullptr)
	{
		if (Command.action == GLFW_PRESS)
		{
			WriteLog("Current Indicator Source switch is missing, or wasn't defined");
		}
		return;
	}

	if (Command.action == GLFW_PRESS)
	{
		// turn on
		Train->ShowNextCurrent = true;
		// visual feedback
		Train->ggNextCurrentButton.UpdateValue(1.0, Train->dsbSwitch);
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// turn off
		Train->ShowNextCurrent = false;
		// visual feedback
		Train->ggNextCurrentButton.UpdateValue(0.0, Train->dsbSwitch);
	}
}

void TTrain::OnCommand_secondcontrollerdecrease(TTrain *Train, command_data const &Command)
{

	if (Train->controlled->EngineType == TEngineType::DieselElectric && true == Train->controlled->ShuntMode)
	{
		if (Command.action != GLFW_RELEASE)
		{
			Train->controlled->SetAnPos(std::clamp(Train->controlled->AnPos() - 0.025, 0.0, 1.0));
		}
	}
	else
	{
		// regular mode
		// push or pushtoggle control type
		if (Train->ggScndCtrl.is_push())
		{
			// basic push control can't decrease state, but pushtoggle can
			if (true == Train->ggScndCtrl.is_toggle() && Command.action == GLFW_PRESS)
			{
				// activate on press
				Train->controlled->DecScndCtrl(1);
			}
		}
		// toggle control type
		else
		{
			if (Command.action != GLFW_RELEASE)
			{
				Train->controlled->DecScndCtrl(1);
			}
		}
		// HACK: potentially animate push or pushtoggle control
		animateSecondControllerDecrease(Train, Command);
		// potentially animate tempomat button, unless the cruise control has its own
		animateTempomatButtonDecrease(Train, Command, Train->m_controlmapper);
	}
}

void TTrain::OnCommand_secondcontrollerdecreasefast(TTrain *Train, command_data const &Command)
{

	if (Command.action != GLFW_RELEASE)
	{
		// on press or hold
		if (Train->controlled->EngineType == TEngineType::DieselElectric && true == Train->controlled->ShuntMode)
		{
			Train->controlled->SetAnPos(0.0);
		}
		else
		{
			Train->controlled->DecScndCtrl(2);
		}
	}
}

void TTrain::OnCommand_secondcontrollerset(TTrain *Train, command_data const &Command)
{

	auto const targetposition{std::min<int>(static_cast<int>(Command.param1), Train->controlled->ScndCtrlPosNo())};
	// HACK: potentially animate push or pushtoggle control
	if (Train->ggScndCtrl.is_push())
	{
		auto const activeposition{[Train, targetposition]() {
			if (false == Train->ggScndCtrl.is_toggle())
			{
				return targetposition == 0 ? 0.f : 1.f;
			}
			if (targetposition < Train->controlled->ScndCtrlPos())
			{
				return 0.f;
			}
			if (targetposition > Train->controlled->ScndCtrlPos())
			{
				return 1.f;
			}
			// leave the control in its current position if it hits the limit
			return Train->ggScndCtrl.GetDesiredValue();
		}()};
		auto const neutralposition{Train->ggScndCtrl.is_toggle() ? 0.5f : 0.f};
		Train->ggScndCtrl.UpdateValue(Command.action == GLFW_RELEASE ? neutralposition : activeposition, Train->dsbSwitch);
	}
	// update control value
	if (Command.action != GLFW_RELEASE)
	{
		// on press or hold
		while (targetposition < Train->controlled->GetVirtualScndPos() && true == Train->controlled->DecScndCtrl(1))
		{
			// all work is done in the header
		}
		while (targetposition > Train->controlled->GetVirtualScndPos() && true == Train->controlled->IncScndCtrl(1))
		{
			// all work is done in the header
		}
	}
}
