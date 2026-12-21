/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what of a diesel-electric whose generator is excited by an amplistat and its selective node is the vehicle's: the
// protections of its engine, its starter, its cooling by the heat balance and its relays of field shunting by U/I; its
// main circuit is physics/components/st44/maincircuit.h.
// the ST44 (M62) by its book, E. Domański, Z. Ożóg, "Lokomotywy spalinowe serii ST44", WKiŁ 1984

#include "stdafx.h"
#include "physics/vehicle.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>

namespace
{

constexpr double radiansARevolution{2.0 * std::numbers::pi};

// the switch of the cooling on the desk
bool &coolingSwitchOf(physics::Vehicle::CoolingSwitches &Switches, physics::Vehicle::CoolingSwitchKind const Which)
{
	using enum physics::Vehicle::CoolingSwitchKind;
	switch (Which)
	{
	case automatic:
		return Switches.automatic;
	case waterShutters:
		return Switches.waterShutters;
	case oilShutters:
		return Switches.oilShutters;
	case fan:
		break;
	}
	return Switches.fan;
}

// a thermostatic relay at its temperature less the margin: 0, none
bool overTemperature(double const Value, double const Limit, double const Margin)
{
	return Limit > 0.0 && Value >= Limit - Margin;
}

} // namespace

void physics::Vehicle::completeSelectiveDefinition() const
{
	// the relays of ShuntResistanceOn: each stage picks up over 0 and drops out under its pick-up, or it and those after it
	// have no relays
	if (shuntResistanceRelay.Enabled())
	{
		auto const &relays{shuntResistanceRelay.config};
		auto given{0};
		while (given < ShuntResistanceRelay::stages && relays.pickUp[given] != 0.0)
		{
			++given;
		}
		if (auto const working{shuntResistanceRelay.Stages()}; working < given)
		{
			WriteLog(std::format("ShuntResistanceOn: stage {} picks up at {} and drops out at {}, not under it: it and the stages after it have no relays", working + 1,
			                     relays.pickUp[working], relays.dropOut[working]));
		}
	}
}

double physics::Vehicle::selectiveAuxiliaryPower(double const Rpm) const
{
	auto const &guard{engineGuard};
	// the rated revolutions: those of the last position of WWList
	auto const rated{DElist[MainCtrlPosNo].RPM};
	if (rated <= 0.0 || Rpm <= 0.0)
	{
		return 0.0;
	}
	auto const ratio{Rpm / rated};
	auto power{1000.0 * (guard.auxiliaryCubic * ratio * ratio * ratio + guard.auxiliaryLinear * ratio)};
	// the compressor turns with the engine whenever it runs: loaded while it pumps, running light with its suction valves
	// lifted once its governor has cut it out at the top pressure (an engine driven one keeps turning then)
	if (guard.compressorPower > 0.0 && air.compressor.IsRunning())
	{
		power += 1000.0 * guard.compressorPower * ratio * (air.compressor.IsGovernorLocked() ? guard.compressorLightShare : 1.0);
	}
	// the exciter and the fan of the radiators, whatever they take now
	if (auto const *circuit{DieselCircuit()})
	{
		power += circuit->ExciterPower();
	}
	if (auto const *cooling{CoolingInUse()})
	{
		power += cooling->FanPower();
	}
	return power;
}

void physics::Vehicle::selectiveEngineGuard()
{
	auto const &guard{engineGuard};
	// the thermostatic relays of the water and the oil take the load off: the engine idles until they cool down
	auto const *cooling{CoolingInUse()};
	auto const water{cooling != nullptr ? cooling->EngineWater() : diesel.heat.Twy};
	auto const oil{cooling != nullptr ? cooling->Oil() : diesel.heat.To};
	// picked up, they drop out LoadSheddingHysteresis under their temperatures
	auto const margin{loadShed ? guard.loadOffHysteresis : 0.0};
	loadShed = overTemperature(water, guard.waterLoadOff, margin) || overTemperature(oil, guard.oilLoadOff, margin);
	// the safety governor stops the engine over its speed, and keeps it from starting again until it has stopped
	if (guard.overspeedRpm > 0.0 && 60.0 * enrot >= guard.overspeedRpm)
	{
		engineOverspeed = true;
	}
	else if (enrot <= 0.0)
	{
		engineOverspeed = false;
	}
	if (engineOverspeed && lineBreaker.IsClosed())
	{
		MainSwitch(false, range_t::local);
	}
}

bool physics::Vehicle::EmergencyExcitationSwitch(bool const State)
{
	if (false == HasEmergencyExcitation() || State == emergencyExcitation)
	{
		return false;
	}
	emergencyExcitation = State;
	return true;
}

bool physics::Vehicle::CoolingSwitch(CoolingSwitchKind const Which, bool const State)
{
	if (CoolingInUse() == nullptr)
	{
		return false;
	}
	auto &target{coolingSwitchOf(coolingSwitches, Which)};
	if (target == State)
	{
		return false;
	}
	target = State;
	return true;
}

double physics::Vehicle::selectiveStarterMoment(double const Revolutions)
{
	auto const &guard{engineGuard};
	if (guard.starterFluxA <= 0.0)
	{
		starterCurrent = 0.0;
		return 0.0;
	}
	// the battery's voltage against what it is made for: a run down battery turns the engine over slower
	// (and a flat one not at all); a battery of no nominal voltage taken as charged
	auto const nominal{lowVoltage.config.nominalBatteryVoltage};
	auto charge{1.0};
	if (nominal > 0.0f)
	{
		charge = std::clamp(lowVoltage.BatteryVoltage() / nominal, 0.0, 1.2);
	}
	auto const emf{guard.starterBatteryEmf * charge};
	auto const omega{radiansARevolution * std::max(Revolutions, 0.0)};
	// the current at which the battery, less the drop on the circuit and the brushes, meets the counter force of the
	// generator turning as a series motor
	auto low{0.0};
	auto high{emf / guard.starterResistance};
	for (int i = 0; i < 50; ++i)
	{
		auto const middle{0.5 * (low + high)};
		auto const margin{emf - middle * guard.starterResistance - 2.0 - guard.starterFluxA * std::tanh(middle / guard.starterFluxB) * omega};
		(margin > 0.0 ? low : high) = middle;
	}
	starterCurrent = 0.5 * (low + high);
	return guard.starterFluxA * std::tanh(starterCurrent / guard.starterFluxB) * starterCurrent;
}

// the relays of type 4: the stage by the resistance the generator works into, U/I
void physics::Vehicle::shuntFieldRelaysType4(double const dt)
{
	ShuntResistanceRelay::Inputs const inputs{
	    .voltage = std::abs(EngineVoltage),
	    .current = std::abs(Im),
	    .stage = scndCtrlPos,
	    .lastStage = scndCtrlPosNo,
	    .dt = dt,
	};
	scndCtrlPos = shuntResistanceRelay.Update(inputs);
}

physics::EngineCooling const *physics::Vehicle::CoolingInUse() const
{
	if (auto const *const own{dieselMainCircuit ? dieselMainCircuit->OwnCooling() : nullptr})
	{
		return own;
	}
	return dieselCooling.config.enabled ? &dieselCooling : nullptr;
}

physics::EngineCooling *physics::Vehicle::coolingInUse()
{
	if (auto *const own{dieselMainCircuit ? dieselMainCircuit->OwnCooling() : nullptr})
	{
		return own;
	}
	return dieselCooling.config.enabled ? &dieselCooling : nullptr;
}

bool physics::Vehicle::heaterOwnPump() const
{
	auto const *const cooling{CoolingInUse()};
	return cooling != nullptr && cooling->HeaterOwnPump();
}

// the cooling by the heat balance: the temperatures of the heat model taken from it, so the gauges, the thermostats and
// the protections go by them
void physics::Vehicle::heatBalanceCooling(double const dt)
{
	auto const running{lineBreaker.IsClosed() && dieselGovernor.IsEngaged()};
	auto const shaft{running ? 1000.0 * dieselGovernor.ShaftPower() : 0.0};
	auto const fuel{running ? diesel.fuelConsumptionActual * DieselEngine::fuelDensity / 3600.0 : 0.0};
	auto *const cooling{coolingInUse()};
	EngineCooling::Inputs const inputs{
	    .fuel = fuel,
	    .shaftPower = shaft,
	    .engineRpm = 60.0 * enrot,
	    .ambient = Global.AirTemperature,
	    .speed = std::abs(travelSpeed),
	    .automatic = coolingSwitches.automatic,
	    .waterShutters = coolingSwitches.waterShutters,
	    .oilShutters = coolingSwitches.oilShutters,
	    .fan = coolingSwitches.fan,
	    // the cylinders of the shutters and of the coupling work on the air of the main reservoir through a reducing valve
	    // to 0.575 MPa (A); under 3 bar they don't (Z)
	    .air = air.MainReservoirPressure() >= 3.0,
	    .heater = WaterHeater.is_active && (WaterPump.is_active || cooling->HeaterOwnPump()),
	    .dt = dt,
	    .ratedShaftPower = cooling != &dieselCooling ? dieselGovernor.FullLoadPower(EngineMaxRPM()) : 0.0,
	};
	cooling->Update(inputs);
	auto &heat{diesel.heat};
	heat.Te = Global.AirTemperature;
	heat.Ts = static_cast<float>(cooling->EngineWater());
	heat.Twy = static_cast<float>(cooling->EngineWater());
	heat.Tsr = static_cast<float>(cooling->EngineWater());
	heat.To = static_cast<float>(cooling->Oil());
	heat.Twy2 = static_cast<float>(cooling->OilWater());
	heat.Tsr2 = static_cast<float>(cooling->OilWater());
	heat.temperatura1 = heat.Twy;
	heat.temperatura2 = heat.Twy2;
	heat.rpmw = static_cast<float>(cooling->FanRpm());
	heat.rpmw2 = heat.rpmw;
	heat.zaluzje1 = cooling->EngineShutters();
	heat.zaluzje2 = cooling->OilShutters();
}
