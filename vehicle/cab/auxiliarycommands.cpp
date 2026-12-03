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

// the commands of the auxiliaries: the pumps, the genset, the water, the converter, the compressor, the blowers

#include "stdafx.h"
#include "vehicle/Train.h"
#include "vehicle/horn.h"
#include "vehicle/linebreaker.h"
#include "vehicle/holdcoillever.h"
#include "vehicle/compartmentlightsswitch.h"
#include "vehicle/odometer.h"
#include "vehicle/mainctrlact.h"
#include "utilities/Globals.h"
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
#include "Console.h"
#include "application/application.h"
#include "rendering/renderer.h"
#include "physics/vehicle.h"
#include <future>
#include <thread>
#include <cmath>
#include <algorithm>
#include <format>
#include "vehicle/cab/internal.h"


void TTrain::OnCommand_fuelpumptoggle(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggFuelPumpButton.type() == TGaugeType::push)
	{
		// impulse switch
		// currently there's no off button so we always try to turn it on
		OnCommand_fuelpumpenable(Train, Command);
	}
	else
	{
		// two-state switch
		if (Command.action == GLFW_RELEASE)
		{
			return;
		}

		if (false == Train->controlled->FuelPump.is_enabled)
		{
			// turn on
			OnCommand_fuelpumpenable(Train, Command);
		}
		else
		{
			// turn off
			OnCommand_fuelpumpdisable(Train, Command);
		}
	}
}

void TTrain::OnCommand_fuelpumpenable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggFuelPumpButton.type() == TGaugeType::push)
	{
		// impulse switch
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggFuelPumpButton.UpdateValue(1.0, Train->dsbSwitch);
			Train->controlled->FuelPumpSwitch(true);
		}
		else if (Command.action == GLFW_RELEASE)
		{
			// visual feedback
			Train->ggFuelPumpButton.UpdateValue(0.0, Train->dsbSwitch);
			Train->controlled->FuelPumpSwitch(false);
		}
	}
	else
	{
		// two-state switch, only cares about press events
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggFuelPumpButton.UpdateValue(1.0, Train->dsbSwitch);
			Train->controlled->FuelPumpSwitch(true);
			Train->controlled->FuelPumpSwitchOff(false);
		}
	}
}

void TTrain::OnCommand_fuelpumpdisable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggFuelPumpButton.type() == TGaugeType::push)
	{
		// impulse switch
		// currently there's no disable return type switch
		return;
	}
	else
	{
		// two-state switch, only cares about press events
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggFuelPumpButton.UpdateValue(0.0, Train->dsbSwitch);
			Train->controlled->FuelPumpSwitch(false);
			Train->controlled->FuelPumpSwitchOff(true);
		}
	}
}

void TTrain::OnCommand_oilpumptoggle(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggOilPumpButton.type() == TGaugeType::push)
	{
		// impulse switch
		// currently there's no off button so we always try to turn it on
		OnCommand_oilpumpenable(Train, Command);
	}
	else
	{
		// two-state switch
		if (Command.action == GLFW_RELEASE)
		{
			return;
		}

		if (false == Train->controlled->OilPump.is_enabled)
		{
			// turn on
			OnCommand_oilpumpenable(Train, Command);
		}
		else
		{
			// turn off
			OnCommand_oilpumpdisable(Train, Command);
		}
	}
}

void TTrain::OnCommand_oilpumpenable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggOilPumpButton.type() == TGaugeType::push)
	{
		// impulse switch
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggOilPumpButton.UpdateValue(1.0, Train->dsbSwitch);
			Train->controlled->OilPumpSwitch(true);
		}
		else if (Command.action == GLFW_RELEASE)
		{
			// visual feedback
			Train->ggOilPumpButton.UpdateValue(0.0, Train->dsbSwitch);
			Train->controlled->OilPumpSwitch(false);
		}
	}
	else
	{
		// two-state switch, only cares about press events
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggOilPumpButton.UpdateValue(1.0, Train->dsbSwitch);
			Train->controlled->OilPumpSwitch(true);
			Train->controlled->OilPumpSwitchOff(false);
		}
	}
}

void TTrain::OnCommand_oilpumpdisable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggOilPumpButton.type() == TGaugeType::push)
	{
		// impulse switch
		// currently there's no disable return type switch
		return;
	}
	else
	{
		// two-state switch, only cares about press events
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggOilPumpButton.UpdateValue(0.0, Train->dsbSwitch);
			Train->controlled->OilPumpSwitch(false);
			Train->controlled->OilPumpSwitchOff(true);
		}
	}
}

void TTrain::OnCommand_oilfuelpumptoggle(TTrain *Train, command_data const &Command)
{
	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	auto *vehicle{Train->controlled};
	if (Train->ggOilFuelPumpButton.type() == TGaugeType::push)
	{
		// impulse switch, as the separate ones: held to start both pumps
		auto const pressed{Command.action == GLFW_PRESS};
		Train->ggOilFuelPumpButton.UpdateValue(pressed ? 1.0 : 0.0, Train->dsbSwitch);
		vehicle->FuelPumpSwitch(pressed);
		vehicle->OilPumpSwitch(pressed);
		return;
	}
	// two-state switch, only cares about press events
	if (Command.action != GLFW_PRESS)
	{
		return;
	}
	// both pumps go off if both were on, otherwise both go on; a pump started automatically doesn't take part
	auto const enable{false == vehicle->OilFuelPumpsEnabled()};
	Train->ggOilFuelPumpButton.UpdateValue(enable ? 1.0 : 0.0, Train->dsbSwitch);
	vehicle->FuelPumpSwitch(enable);
	vehicle->FuelPumpSwitchOff(false == enable);
	vehicle->OilPumpSwitch(enable);
	vehicle->OilPumpSwitchOff(false == enable);
}

// the traction selector of a dual-mode vehicle (eu07/maszyna#536), a two-state switch
void TTrain::OnCommand_tractionmodetoggle(TTrain *Train, command_data const &Command)
{
	if (Command.action != GLFW_PRESS)
	{
		return;
	}
	if (Train->controlled->GensetSelected())
	{
		OnCommand_tractionmodecatenary(Train, Command);
	}
	else
	{
		OnCommand_tractionmodegenset(Train, Command);
	}
}

void TTrain::OnCommand_tractionmodecatenary(TTrain *Train, command_data const &Command)
{
	if (Command.action != GLFW_PRESS)
	{
		return;
	}
	// refused with the line breaker closed: then the switch doesn't move
	Train->controlled->TractionModeSwitch(physics::Vehicle::traction_mode::catenary, range_t::consist);
	if (false == Train->controlled->GensetSelected())
	{
		Train->ggTractionModeSwitch.UpdateValue(0.0, Train->dsbSwitch);
	}
}

void TTrain::OnCommand_tractionmodegenset(TTrain *Train, command_data const &Command)
{
	if (Command.action != GLFW_PRESS)
	{
		return;
	}
	// refused with the line breaker closed, or without a genset: then the switch doesn't move
	Train->controlled->TractionModeSwitch(physics::Vehicle::traction_mode::genset, range_t::consist);
	if (Train->controlled->GensetSelected())
	{
		Train->ggTractionModeSwitch.UpdateValue(1.0, Train->dsbSwitch);
	}
}

// the start request of the genset of a dual-mode vehicle: a two-state switch (genset_sw:), or push buttons, which
// latch the request (genset_on_bt:, genset_off_bt:, or genset_sw: of the push type, which only starts it)
void TTrain::OnCommand_gensettoggle(TTrain *Train, command_data const &Command)
{
	if (Train->ggGensetButton.type() == TGaugeType::push)
	{
		// a push button: no off position, so it always asks for the start
		OnCommand_gensetenable(Train, Command);
		return;
	}
	if (Command.action != GLFW_PRESS)
	{
		return;
	}
	if (false == Train->controlled->Genset.is_enabled)
	{
		OnCommand_gensetenable(Train, Command);
	}
	else
	{
		OnCommand_gensetdisable(Train, Command);
	}
}

void TTrain::OnCommand_gensetenable(TTrain *Train, command_data const &Command)
{
	// only the controls the cab has: an update of one it hasn't plays the fallback sound, which a switch moved
	// with it would play a second time. a cab with neither still sounds the switch once
	auto const hasbutton{Train->ggGensetOnButton.SubModel != nullptr};
	auto const updateswitch{Train->ggGensetButton.SubModel != nullptr || false == hasbutton};
	if (Command.action == GLFW_RELEASE)
	{
		// the push buttons spring back, the request stays
		if (hasbutton)
		{
			Train->ggGensetOnButton.UpdateValue(0.0, Train->dsbSwitch);
		}
		if (updateswitch && Train->ggGensetButton.type() == TGaugeType::push)
		{
			Train->ggGensetButton.UpdateValue(0.0, Train->dsbSwitch);
		}
		return;
	}
	if (Command.action != GLFW_PRESS)
	{
		return;
	}
	if (hasbutton)
	{
		Train->ggGensetOnButton.UpdateValue(1.0, Train->dsbSwitch);
	}
	// ignored by a genset which starts on its own: then the switch doesn't move
	Train->controlled->GensetSwitch(true, range_t::consist);
	if (updateswitch && (Train->controlled->Genset.is_enabled || Train->ggGensetButton.type() == TGaugeType::push))
	{
		Train->ggGensetButton.UpdateValue(1.0, Train->dsbSwitch);
	}
}

void TTrain::OnCommand_gensetdisable(TTrain *Train, command_data const &Command)
{
	// as for the start: only the controls the cab has
	auto const hasbutton{Train->ggGensetOffButton.SubModel != nullptr};
	auto const updateswitch{Train->ggGensetButton.SubModel != nullptr || false == hasbutton};
	if (Command.action == GLFW_RELEASE)
	{
		if (hasbutton)
		{
			Train->ggGensetOffButton.UpdateValue(0.0, Train->dsbSwitch);
		}
		return;
	}
	if (Command.action != GLFW_PRESS)
	{
		return;
	}
	if (hasbutton)
	{
		Train->ggGensetOffButton.UpdateValue(1.0, Train->dsbSwitch);
	}
	Train->controlled->GensetSwitch(false, range_t::consist);
	if (updateswitch && false == Train->controlled->Genset.is_enabled && Train->ggGensetButton.type() != TGaugeType::push)
	{
		Train->ggGensetButton.UpdateValue(0.0, Train->dsbSwitch);
	}
}

void TTrain::OnCommand_waterheaterbreakertoggle(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// only reacting to press, so the switch doesn't flip back and forth if key is held down
		if (false == Train->controlled->WaterHeater.breaker)
		{
			// turn on
			OnCommand_waterheaterbreakerclose(Train, Command);
		}
		else
		{
			// turn off
			OnCommand_waterheaterbreakeropen(Train, Command);
		}
	}
}

void TTrain::OnCommand_waterheaterbreakerclose(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggWaterHeaterBreakerButton.UpdateValue(1.0, Train->dsbSwitch);

		if (true == Train->controlled->WaterHeater.breaker)
		{
			return;
		} // already enabled

		Train->controlled->WaterHeaterBreakerSwitch(true);
	}
}

void TTrain::OnCommand_waterheaterbreakeropen(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggWaterHeaterBreakerButton.UpdateValue(0.0, Train->dsbSwitch);

		if (false == Train->controlled->WaterHeater.breaker)
		{
			return;
		} // already enabled

		Train->controlled->WaterHeaterBreakerSwitch(false);
	}
}

void TTrain::OnCommand_waterheatertoggle(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// only reacting to press, so the switch doesn't flip back and forth if key is held down
		if (false == Train->controlled->WaterHeater.is_enabled)
		{
			// turn on
			OnCommand_waterheaterenable(Train, Command);
		}
		else
		{
			// turn off
			OnCommand_waterheaterdisable(Train, Command);
		}
	}
}

void TTrain::OnCommand_waterheaterenable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggWaterHeaterButton.UpdateValue(1.0, Train->dsbSwitch);

		if (true == Train->controlled->WaterHeater.is_enabled)
		{
			return;
		} // already enabled

		Train->controlled->WaterHeaterSwitch(true);
	}
}

void TTrain::OnCommand_waterheaterdisable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggWaterHeaterButton.UpdateValue(0.0, Train->dsbSwitch);

		if (false == Train->controlled->WaterHeater.is_enabled)
		{
			return;
		} // already disabled

		Train->controlled->WaterHeaterSwitch(false);
	}
}

void TTrain::OnCommand_waterpumpbreakertoggle(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// only reacting to press, so the switch doesn't flip back and forth if key is held down
		if (false == Train->controlled->WaterPump.breaker)
		{
			// turn on
			OnCommand_waterpumpbreakerclose(Train, Command);
		}
		else
		{
			// turn off
			OnCommand_waterpumpbreakeropen(Train, Command);
		}
	}
}

void TTrain::OnCommand_waterpumpbreakerclose(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggWaterPumpBreakerButton.UpdateValue(1.0, Train->dsbSwitch);

		if (true == Train->controlled->WaterPump.breaker)
		{
			return;
		} // already enabled

		Train->controlled->WaterPumpBreakerSwitch(true);
	}
}

void TTrain::OnCommand_waterpumpbreakeropen(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggWaterPumpBreakerButton.UpdateValue(0.0, Train->dsbSwitch);

		if (false == Train->controlled->WaterPump.breaker)
		{
			return;
		} // already enabled

		Train->controlled->WaterPumpBreakerSwitch(false);
	}
}

void TTrain::OnCommand_waterpumptoggle(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggWaterPumpButton.type() == TGaugeType::push)
	{
		// impulse switch
		// currently there's no off button so we always try to turn it on
		OnCommand_waterpumpenable(Train, Command);
	}
	else
	{
		// two-state switch
		if (Command.action == GLFW_RELEASE)
		{
			return;
		}

		if (false == Train->controlled->WaterPump.is_enabled)
		{
			// turn on
			OnCommand_waterpumpenable(Train, Command);
		}
		else
		{
			// turn off
			OnCommand_waterpumpdisable(Train, Command);
		}
	}
}

void TTrain::OnCommand_waterpumpenable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggWaterPumpButton.type() == TGaugeType::push)
	{
		// impulse switch
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggWaterPumpButton.UpdateValue(1.0, Train->dsbSwitch);
			Train->controlled->WaterPumpSwitch(true);
		}
		else if (Command.action == GLFW_RELEASE)
		{
			// visual feedback
			Train->ggWaterPumpButton.UpdateValue(0.0, Train->dsbSwitch);
			Train->controlled->WaterPumpSwitch(false);
		}
	}
	else
	{
		// two-state switch, only cares about press events
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggWaterPumpButton.UpdateValue(1.0, Train->dsbSwitch);
			Train->controlled->WaterPumpSwitch(true);
			Train->controlled->WaterPumpSwitchOff(false);
		}
	}
}

void TTrain::OnCommand_waterpumpdisable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggWaterPumpButton.type() == TGaugeType::push)
	{
		// impulse switch
		// currently there's no disable return type switch
		return;
	}
	else
	{
		// two-state switch, only cares about press events
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggWaterPumpButton.UpdateValue(0.0, Train->dsbSwitch);
			Train->controlled->WaterPumpSwitch(false);
			Train->controlled->WaterPumpSwitchOff(true);
		}
	}
}

void TTrain::OnCommand_watercircuitslinktoggle(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// only reacting to press, so the switch doesn't flip back and forth if key is held down
		if (false == Train->controlled->WaterCircuitsLink())
		{
			// turn on
			OnCommand_watercircuitslinkenable(Train, Command);
		}
		else
		{
			// turn off
			OnCommand_watercircuitslinkdisable(Train, Command);
		}
	}
}

void TTrain::OnCommand_watercircuitslinkenable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggWaterCircuitsLinkButton.UpdateValue(1.0, Train->dsbSwitch);

		if (true == Train->controlled->WaterCircuitsLink())
		{
			return;
		} // already enabled

		Train->controlled->WaterCircuitsLinkSwitch(true);
	}
}

void TTrain::OnCommand_watercircuitslinkdisable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggWaterCircuitsLinkButton.UpdateValue(0.0, Train->dsbSwitch);

		if (false == Train->controlled->WaterCircuitsLink())
		{
			return;
		} // already disabled

		Train->controlled->WaterCircuitsLinkSwitch(false);
	}
}

void TTrain::OnCommand_convertertoggle(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// only reacting to press, so the switch doesn't flip back and forth if key is held down
		auto const overloadrelayisopen{(Train->Dynamic()->Mechanik != nullptr ? Train->Dynamic()->Mechanik->ConsistConverterOverloaded() : Train->occupied->converter.IsOverloaded())};

		if (Train->occupied->converter.config.switchType != "impulse" ? Train->ggConverterButton.GetValue() < 0.5 : false == Train->occupied->lowVoltage.Is110vAvailable() && false == overloadrelayisopen)
		{
			// turn on
			OnCommand_converterenable(Train, Command);
		}
		else
		{
			// turn off
			OnCommand_converterdisable(Train, Command);
		}
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// on button release...
		if (Train->occupied->converter.config.switchType == "impulse")
		{
			// ...return switches to start position if applicable
			Train->ggConverterButton.UpdateValue(0.0, Train->dsbSwitch);
			Train->ggConverterOffButton.UpdateValue(0.0, Train->dsbSwitch);
		}
	}
}

void TTrain::OnCommand_converterenable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggConverterButton.UpdateValue(1.0, Train->dsbSwitch);

		// impulse type switch has no effect if there's no power
		// NOTE: this is most likely setup wrong, but the whole thing is smoke and mirrors anyway
		if (Train->occupied->converter.config.switchType != "impulse" || Train->controlled->lineBreaker.IsClosed())
		{
			// won't start if the line breaker button is still held
			Train->occupied->ConverterSwitch(true);
		}
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// potentially reset impulse switch position, using shared code branch
		OnCommand_convertertoggle(Train, Command);
	}
}

void TTrain::OnCommand_converterdisable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggConverterButton.UpdateValue(0.0, Train->dsbSwitch);
		if (Train->ggConverterOffButton.SubModel != nullptr)
		{
			Train->ggConverterOffButton.UpdateValue(1.0, Train->dsbSwitch);
		}

		Train->occupied->ConverterSwitch(false);
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// potentially reset impulse switch position, using shared code branch
		OnCommand_convertertoggle(Train, Command);
	}
}

void TTrain::OnCommand_convertertogglelocal(TTrain *Train, command_data const &Command)
{

	if (Train->occupied->converter.config.start == start_t::automatic)
	{
		// let the automatic thing do its automatic thing...
		return;
	}
	if (Train->ggConverterLocalButton.SubModel == nullptr)
	{
		return;
	}

	if (Command.action == GLFW_PRESS)
	{
		// only reacting to press, so the switch doesn't flip back and forth if key is held down
		if (false == Train->occupied->converter.LocalSwitchOn() && Train->ggConverterLocalButton.GetValue() < 0.5)
		{
			// turn on
			// visual feedback
			Train->ggConverterLocalButton.UpdateValue(1.0, Train->dsbSwitch);
			// effect
			Train->occupied->converter.SetLocalSwitch(true);
			/*
			            if( true == Train->controlled->ConverterSwitch( true, range::local ) ) {
			                // side effects
			                // control the compressor, if it's paired with the converter
			                if( Train->controlled->CompressorPower == 2 ) {
			                    // hunter-091012: tak jest poprawnie
			                    Train->controlled->CompressorSwitch( true, range::local );
			                }
			            }
			*/
		}
		else
		{
			// turn off
			//  visual feedback
			Train->ggConverterLocalButton.UpdateValue(0.0, Train->dsbSwitch);
			// effect
			Train->occupied->converter.SetLocalSwitch(false);
			/*
			            if( true == Train->controlled->ConverterSwitch( false, range::local ) ) {
			                // side effects
			                // control the compressor, if it's paired with the converter
			                if( Train->controlled->CompressorPower == 2 ) {
			                    // hunter-091012: tak jest poprawnie
			                    Train->controlled->CompressorSwitch( false, range::local );
			                }
			                // if there's no (low voltage) power source left, drop pantographs
			                if( false == Train->controlled->Battery ) {
			                    Train->controlled->PantFront( false, range::local );
			                    Train->controlled->PantRear( false, range::local );
			                }
			            }
			*/
		}
	}
}

void TTrain::OnCommand_converteroverloadrelayreset(TTrain *Train, command_data const &Command)
{

	if (Train->ggConverterFuseButton.SubModel == nullptr)
	{
		if (Command.action == GLFW_PRESS)
		{
			WriteLog("Converter Overload Relay Reset button is missing, or wasn't defined");
		}
		//        return;
	}

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggConverterFuseButton.UpdateValue(1.0, Train->dsbSwitch);

		Train->controlled->RelayReset(relay_t::primaryconverteroverload);
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// visual feedback
		Train->ggConverterFuseButton.UpdateValue(0.0, Train->dsbSwitch);
	}
}

void TTrain::OnCommand_compressortoggle(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// only reacting to press, so the switch doesn't flip back and forth if key is held down
		auto const compressorisenabled{(Train->Dynamic()->Mechanik ? Train->Dynamic()->Mechanik->ConsistCompressorEnabled() : Train->occupied->air.compressor.IsAllowed())};

		if (false == compressorisenabled)
		{
			// turn on
			OnCommand_compressorenable(Train, Command);
		}
		else
		{
			// turn off
			OnCommand_compressordisable(Train, Command);
		}
	}
	/*
	    // disabled because we don't have yet support for compressor switch type definition
	    else if( Command.action == GLFW_RELEASE ) {
	        // on button release...
	        if( Train->occupied->CompSwitchType == "impulse" ) {
	            // ...return switches to start position if applicable
	            Train->ggCompressorButton.UpdateValue( 0.0, Train->dsbSwitch );
	            Train->ggCompressorOffButton.UpdateValue( 0.0, Train->dsbSwitch );
	        }
	    }
	*/
}

void TTrain::OnCommand_compressorenable(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggCompressorButton.UpdateValue(1.0, Train->dsbSwitch);

		// impulse type switch has no effect if there's no power
		// NOTE: this is most likely setup wrong, but the whole thing is smoke and mirrors anyway
		//        if( ( Train->occupied->CompSwitchType != "impulse" )
		//         || ( Train->controlled->Mains ) ) {

		Train->occupied->CompressorSwitch(true);
		//        }
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// potentially reset impulse switch position, using shared code branch
		OnCommand_compressortoggle(Train, Command);
	}
}

void TTrain::OnCommand_compressordisable(TTrain *Train, command_data const &Command)
{

	if (Train->controlled->air.compressor.config.supply >= physics::CompressorSupply::converter)
	{
		return;
	}

	if (Command.action == GLFW_PRESS)
	{
		// visual feedback
		Train->ggCompressorButton.UpdateValue(0.0, Train->dsbSwitch);
		/*
		        if( Train->ggCompressorOffButton.SubModel != nullptr ) {
		            Train->ggCompressorOffButton.UpdateValue( 1.0, Train->dsbSwitch );
		        }
		*/
		Train->occupied->CompressorSwitch(false);
	}
	else if (Command.action == GLFW_RELEASE)
	{
		// potentially reset impulse switch position, using shared code branch
		OnCommand_compressortoggle(Train, Command);
	}
}

void TTrain::OnCommand_compressortogglelocal(TTrain *Train, command_data const &Command)
{

	if (Train->occupied->air.compressor.config.supply >= physics::CompressorSupply::converter)
	{
		return;
	}
	if (Train->ggCompressorLocalButton.SubModel == nullptr)
	{
		return;
	}

	if (Command.action == GLFW_PRESS)
	{
		// only reacting to press, so the switch doesn't flip back and forth if key is held down
		if (false == Train->occupied->air.compressor.LocalSwitchOn())
		{
			// turn on
			// visual feedback
			Train->ggCompressorLocalButton.UpdateValue(1.0, Train->dsbSwitch);
			// effect
			Train->occupied->air.compressor.SetLocalSwitch(true);
		}
		else
		{
			// turn off
			// visual feedback
			Train->ggCompressorLocalButton.UpdateValue(0.0, Train->dsbSwitch);
			// effect
			Train->occupied->air.compressor.SetLocalSwitch(false);
		}
	}
}

void TTrain::OnCommand_compressorpresetactivatenext(TTrain *Train, command_data const &Command)
{

	if (Train->occupied->air.compressor.config.listPositions == 0)
	{
		return;
	}
	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggCompressorListButton.type() == TGaugeType::push)
	{
		// impulse switch
		if (Train->occupied->air.compressor.config.listPositions < Train->occupied->air.compressor.config.listDefaultPosition + 1)
		{
			return;
		}

		Train->occupied->ChangeCompressorPreset(Command.action == GLFW_PRESS ? Train->occupied->air.compressor.config.listDefaultPosition + 1 : Train->occupied->air.compressor.config.listDefaultPosition);
		// visual feedback
		Train->ggCompressorListButton.UpdateValue(static_cast<float>(Train->occupied->air.compressor.ListPosition() - 1), Train->dsbSwitch);
	}
	else
	{
		// multi-state switch
		if (Command.action == GLFW_RELEASE)
		{
			return;
		}

		if (Train->occupied->air.compressor.ListPosition() < Train->occupied->air.compressor.config.listPositions || true == Train->occupied->air.compressor.config.listWraps)
		{
			// active light preset is stored as value in range 1-LigthPosNo
			Train->occupied->ChangeCompressorPreset(Train->occupied->air.compressor.ListPosition() < Train->occupied->air.compressor.config.listPositions ? Train->occupied->air.compressor.ListPosition() + 1 : 1); // wrap mode
			// visual feedback
			Train->ggCompressorListButton.UpdateValue(static_cast<float>(Train->occupied->air.compressor.ListPosition() - 1), Train->dsbSwitch);
		}
	}
}

void TTrain::OnCommand_compressorpresetactivateprevious(TTrain *Train, command_data const &Command)
{

	if (Train->occupied->air.compressor.config.listPositions == 0)
	{
		return;
	}
	if (Command.action != GLFW_PRESS)
	{
		return;
	} // one change per key press

	if (Train->ggCompressorListButton.type() == TGaugeType::push)
	{
		// impulse switch toggles only between positions 'default' and 'default+1'
		return;
	}

	if (Train->occupied->air.compressor.ListPosition() > 1 || true == Train->occupied->air.compressor.config.listWraps)
	{
		// active light preset is stored as value in range 1-LigthPosNo
		Train->occupied->ChangeCompressorPreset(Train->occupied->air.compressor.ListPosition() > 1 ? Train->occupied->air.compressor.ListPosition() - 1 : Train->occupied->air.compressor.config.listPositions); // wrap mode

		// visual feedback
		if (Train->ggCompressorListButton.SubModel != nullptr)
		{
			Train->ggCompressorListButton.UpdateValue(static_cast<float>(Train->occupied->air.compressor.ListPosition() - 1), Train->dsbSwitch);
		}
	}
}

void TTrain::OnCommand_compressorpresetactivatedefault(TTrain *Train, command_data const &Command)
{

	if (Train->occupied->air.compressor.config.listPositions == 0)
	{
		return;
	}
	if (Command.action != GLFW_PRESS)
	{
		return;
	} // one change per key press

	Train->occupied->ChangeCompressorPreset(Train->occupied->air.compressor.config.listDefaultPosition);

	// visual feedback
	if (Train->ggCompressorListButton.SubModel != nullptr)
	{
		Train->ggCompressorListButton.UpdateValue(static_cast<float>(Train->occupied->air.compressor.ListPosition() - 1), Train->dsbSwitch);
	}
}

void TTrain::OnCommand_motorblowerstogglefront(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggMotorBlowersFrontButton.type() == TGaugeType::push)
	{
		// impulse switch
		// currently there's no off button so we always try to turn it on
		OnCommand_motorblowersenablefront(Train, Command);
	}
	else
	{
		// two-state switch
		if (Command.action == GLFW_RELEASE)
		{
			return;
		}

		if (false == Train->controlled->MotorBlowers[VehicleEnd::front].is_enabled)
		{
			// turn on
			OnCommand_motorblowersenablefront(Train, Command);
		}
		else
		{
			// turn off
			OnCommand_motorblowersdisablefront(Train, Command);
		}
	}
}

void TTrain::OnCommand_motorblowersenablefront(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggMotorBlowersFrontButton.type() == TGaugeType::push)
	{
		// impulse switch
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggMotorBlowersFrontButton.UpdateValue(1.f, Train->dsbSwitch);
			Train->controlled->MotorBlowersSwitch(true, VehicleEnd::front);
		}
		else if (Command.action == GLFW_RELEASE)
		{
			// visual feedback
			Train->ggMotorBlowersFrontButton.UpdateValue(0.f, Train->dsbSwitch);
			Train->controlled->MotorBlowersSwitch(false, VehicleEnd::front);
		}
	}
	else
	{
		// two-state switch, only cares about press events
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggMotorBlowersFrontButton.UpdateValue(1.f, Train->dsbSwitch);
			Train->controlled->MotorBlowersSwitch(true, VehicleEnd::front);
			Train->controlled->MotorBlowersSwitchOff(false, VehicleEnd::front);
		}
	}
}

void TTrain::OnCommand_motorblowersdisablefront(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggMotorBlowersFrontButton.type() == TGaugeType::push)
	{
		// impulse switch
		// currently there's no disable return type switch
		return;
	}
	else
	{
		// two-state switch, only cares about press events
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggMotorBlowersFrontButton.UpdateValue(0.f, Train->dsbSwitch);
			Train->controlled->MotorBlowersSwitch(false, VehicleEnd::front);
			Train->controlled->MotorBlowersSwitchOff(true, VehicleEnd::front);
		}
	}
}

void TTrain::OnCommand_motorblowerstogglerear(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggMotorBlowersRearButton.type() == TGaugeType::push)
	{
		// impulse switch
		// currently there's no off button so we always try to turn it on
		OnCommand_motorblowersenablerear(Train, Command);
	}
	else
	{
		// two-state switch
		if (Command.action == GLFW_RELEASE)
		{
			return;
		}

		if (false == Train->controlled->MotorBlowers[VehicleEnd::rear].is_enabled)
		{
			// turn on
			OnCommand_motorblowersenablerear(Train, Command);
		}
		else
		{
			// turn off
			OnCommand_motorblowersdisablerear(Train, Command);
		}
	}
}

void TTrain::OnCommand_motorblowersenablerear(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggMotorBlowersRearButton.type() == TGaugeType::push)
	{
		// impulse switch
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggMotorBlowersRearButton.UpdateValue(1.f, Train->dsbSwitch);
			Train->controlled->MotorBlowersSwitch(true, VehicleEnd::rear);
		}
		else if (Command.action == GLFW_RELEASE)
		{
			// visual feedback
			Train->ggMotorBlowersRearButton.UpdateValue(0.f, Train->dsbSwitch);
			Train->controlled->MotorBlowersSwitch(false, VehicleEnd::rear);
		}
	}
	else
	{
		// two-state switch, only cares about press events
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggMotorBlowersRearButton.UpdateValue(1.f, Train->dsbSwitch);
			Train->controlled->MotorBlowersSwitch(true, VehicleEnd::rear);
			Train->controlled->MotorBlowersSwitchOff(false, VehicleEnd::rear);
		}
	}
}

void TTrain::OnCommand_motorblowersdisablerear(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggMotorBlowersRearButton.type() == TGaugeType::push)
	{
		// impulse switch
		// currently there's no disable return type switch
		return;
	}
	else
	{
		// two-state switch, only cares about press events
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggMotorBlowersRearButton.UpdateValue(0.f, Train->dsbSwitch);
			Train->controlled->MotorBlowersSwitch(false, VehicleEnd::rear);
			Train->controlled->MotorBlowersSwitchOff(true, VehicleEnd::rear);
		}
	}
}

void TTrain::OnCommand_motorblowersdisableall(TTrain *Train, command_data const &Command)
{

	if (Command.action == GLFW_REPEAT)
	{
		return;
	}

	if (Train->ggMotorBlowersAllOffButton.type() == TGaugeType::push)
	{
		// impulse switch
		if (Command.action == GLFW_PRESS)
		{
			// visual feedback
			Train->ggMotorBlowersAllOffButton.UpdateValue(1.f, Train->dsbSwitch);
			Train->controlled->MotorBlowersSwitchOff(true, VehicleEnd::front);
			Train->controlled->MotorBlowersSwitchOff(true, VehicleEnd::rear);
		}
		else if (Command.action == GLFW_RELEASE)
		{
			// visual feedback
			Train->ggMotorBlowersAllOffButton.UpdateValue(0.f, Train->dsbSwitch);
			Train->controlled->MotorBlowersSwitchOff(false, VehicleEnd::front);
			Train->controlled->MotorBlowersSwitchOff(false, VehicleEnd::rear);
		}
	}
	else
	{
		// two-state switch, only cares about press events
		// NOTE: generally this switch doesn't come in two-state form
		if (Command.action == GLFW_PRESS)
		{
			if (Train->ggMotorBlowersAllOffButton.GetDesiredValue() < 0.5f)
			{
				// switch is off, activate
				Train->controlled->MotorBlowersSwitchOff(true, VehicleEnd::front);
				Train->controlled->MotorBlowersSwitchOff(true, VehicleEnd::rear);
				// visual feedback
				Train->ggMotorBlowersRearButton.UpdateValue(1.f, Train->dsbSwitch);
			}
			else
			{
				// deactivate
				Train->controlled->MotorBlowersSwitchOff(false, VehicleEnd::front);
				Train->controlled->MotorBlowersSwitchOff(false, VehicleEnd::rear);
				// visual feedback
				Train->ggMotorBlowersRearButton.UpdateValue(0.f, Train->dsbSwitch);
			}
		}
	}
}

void TTrain::OnCommand_coolingfanstoggle(TTrain *Train, command_data const &Command)
{

	if (Command.action != GLFW_PRESS)
	{
		return;
	}

	Train->controlled->SetRVentForceOn(!Train->controlled->RVentForceOn());
}
