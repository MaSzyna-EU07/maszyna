/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// a diesel-electric whose generator is excited by an amplistat and its selective node, with a branch and a current for each
// of its motors (DEExcitation, DEMotors), the protections of its engine, its starter and its cooling by the heat balance:
// the ST44 (M62) by its book, E. Domański, Z. Ożóg, "Lokomotywy spalinowe serii ST44", WKiŁ 1984

#include "stdafx.h"
#include "physics/vehicle.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <numbers>
#include <numeric>
#include <span>
#include <string>
#include <vector>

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

void physics::Vehicle::completeSelectiveDefinition()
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
	if (tractionCircuit.config.slipRelayReturn <= 0.0 || tractionCircuit.config.slipRelayReturn > 1.0)
	{
		WriteLog(std::format("DEMotors: SlipRelayReturn={} is not over 0 and up to 1, 0.85 taken", tractionCircuit.config.slipRelayReturn));
		tractionCircuit.config.slipRelayReturn = 0.85;
	}
	if (auto &excitation{selectiveExcitation.config}; excitation.outputMin > excitation.outputMax)
	{
		// the amplistat's output is held between them, which needs the least not over the most
		SelectiveExcitation::Config const defaults;
		WriteLog(std::format("DEExcitation: AmplistatMin={} is over AmplistatMax={}, the defaults {} and {} taken", excitation.outputMin, excitation.outputMax, defaults.outputMin,
		                     defaults.outputMax));
		excitation.outputMin = defaults.outputMin;
		excitation.outputMax = defaults.outputMax;
	}
	if (false == selectiveExcitation.config.enabled && false == tractionCircuit.config.enabled)
	{
		return;
	}
	// the amplistat and the circuit of each motor work only together, and the load regulator by the governor's rack
	std::string missing;
	auto const need{[&missing](bool const Has, std::string_view const What) {
		if (false == Has)
		{
			missing += missing.empty() ? std::string{What} : std::format(", {}", What);
		}
	}};
	need(selectiveExcitation.config.enabled, "DEExcitation: with SelectiveExcitation=Yes");
	need(tractionCircuit.config.enabled, "DEMotors:");
	need(dieselGovernor.config.enabled, "DieselTorqueModel=Yes");
	need(MainCtrlPosNo > 0 && MainCtrlPosNo < static_cast<int>(selectiveSetPower.size()) && selectiveSetPower[MainCtrlPosNo] > 0.0, "DEExcitationSettings: up to the last position");
	if (false == missing.empty())
	{
		WriteLog(std::format("DEExcitation: the excitation by the amplistat needs {}, the vehicle runs without it", missing));
		selectiveExcitation.config.enabled = false;
		tractionCircuit.config.enabled = false;
	}
}

double physics::Vehicle::SelectiveSetPower(int const Position) const
{
	if (Position <= 0 || Position >= static_cast<int>(selectiveSetPower.size()))
	{
		return 0.0;
	}
	if (motorDisconnector.IsOn() && selectiveSetPowerEmergency[Position] > 0.0)
	{
		return selectiveSetPowerEmergency[Position];
	}
	return selectiveSetPower[Position];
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
	power += selectiveExcitation.ExciterPower();
	if (dieselCooling.config.enabled)
	{
		power += dieselCooling.FanPower();
	}
	return power;
}

void physics::Vehicle::selectiveEngineGuard()
{
	auto const &guard{engineGuard};
	// the thermostatic relays of the water and the oil take the load off: the engine idles until they cool down
	auto const water{dieselCooling.config.enabled ? dieselCooling.EngineWater() : diesel.heat.Twy};
	auto const oil{dieselCooling.config.enabled ? dieselCooling.Oil() : diesel.heat.To};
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
	if (false == selectiveExcitation.config.enabled || State == emergencyExcitation)
	{
		return false;
	}
	emergencyExcitation = State;
	return true;
}

bool physics::Vehicle::CoolingSwitch(CoolingSwitchKind const Which, bool const State)
{
	if (false == dieselCooling.config.enabled)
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

// the main circuit of DEMotors on the generator of DEExcitation: the field of the generator after the amplistat and its
// exciter, the current of each motor on its own wheelset, the force at the rims of each
void physics::Vehicle::dieselElectricSelective(double const dt)
{
	auto const engineRpm{60.0 * enrot};
	auto const position{mainCtrlPos};
	auto const circuitClosed{lineContactors.IsClosed() && false == FuseFlag};
	// what takes the excitation away: the overspeed relay or the security system, the slip relays, the pressure switch of
	// the brake pipe (RDW), the oil pressure (RDM2), the load taken off by the temperatures
	auto const oilOk{engineGuard.oilExcitationPressure <= 0.0 || OilPump.pressure >= engineGuard.oilExcitationPressure};
	auto const excited{circuitClosed && false == excitationProtection.IsCut() && false == tractionCircuit.IsSlipping() && false == protection.PressureSwitchTripped() && oilOk && false == loadShed};
	auto const positionRpm{DElist[position].RPM};
	auto setRack{-1.0};
	if (dieselGovernor.IsEngaged() && position > 0 && positionRpm > 0.0)
	{
		// the rack the plunger of the load regulator is set to: that holding the set shaft power at the revolutions of the
		// position, the engine's own needs in it, with GeneratorEff=1 and AuxiliaryPower=0 as the ST44 takes them
		setRack = dieselGovernor.SteadyRack(positionRpm / 60.0, SelectiveSetPower(position) * dieselGovernor.config.generatorEfficiency);
	}
	SelectiveExcitation::Inputs const excitation{
	    .position = excited ? position : 0,
	    .engineRpm = engineRpm,
	    .positionRpm = positionRpm,
	    .voltage = tractionCircuit.Voltage(),
	    .current = tractionCircuit.Current(),
	    .excited = excited,
	    .emergency = emergencyExcitation,
	    .fieldTemperature = tractionCircuit.GeneratorTemperature(),
	    .rack = dieselGovernor.Rack(),
	    .setRack = setRack,
	    .dt = dt,
	};
	auto const emf{selectiveExcitation.Update(excitation)};
	// the speed of each motor in the direction it drives: each on the wheelset it drives, which may slip
	auto const count{std::min(static_cast<std::size_t>(std::max(nAxles, 0)), TractionCircuit::maxMotors)};
	std::vector omega(count, 0.0);
	auto const slips{wheelsetAdhesion.config.enabled ? wheelsetAdhesion.SlipVelocities() : std::span<double const>{}};
	auto const direction{DirAbsolute != 0 ? static_cast<double>(DirAbsolute) : 1.0};
	for (std::size_t k = 0; k < count; ++k)
	{
		auto revolutions{nrotValue};
		if (slips.size() == count)
		{
			auto const mean{std::accumulate(slips.begin(), slips.end(), 0.0) / static_cast<double>(count)};
			revolutions += (slips[k] - mean) / (std::numbers::pi * wheelDiameter);
		}
		omega[k] = revolutions * direction * radiansARevolution * Transmision.Ratio;
	}
	// the line contactors of the motors, those running on part of the motors left out
	std::array<bool, TractionCircuit::maxMotors> closed{};
	for (std::size_t k = 0; k < count; ++k)
	{
		closed[k] = circuitClosed && static_cast<int>(k) < nPoweredAxles;
	}
	TractionCircuit::Inputs const circuit{
	    .emf = emf,
	    .closed = std::span<bool const>(closed.data(), count),
	    .omega = omega,
	    .stage = scndCtrlPos,
	    .ambient = Global.AirTemperature + 5.0,
	    .dt = dt,
	};
	auto const moments{tractionCircuit.Update(circuit)};
	Im = tractionCircuit.Current();
	EngineVoltage = tractionCircuit.Voltage();
	EnginePower = EngineVoltage * Im / 1000.0;
	// the force at the rims of each wheelset: the gears lose on the way to the rails, and on the way back from them
	motorForces.assign(count, 0.0);
	auto total{0.0};
	for (std::size_t k = 0; k < moments.size(); ++k)
	{
		auto const moment{moments[k]};
		auto const geared{moment * omega[k] >= 0.0 ? moment * Transmision.Efficiency : moment / std::max(Transmision.Efficiency, 0.01)};
		motorForces[k] = geared * Transmision.Ratio * 2.0 / wheelDiameter;
		total += motorForces[k];
	}
	ft = total * DirAbsolute;
	Fw = nPoweredAxles > 0 ? ft / nPoweredAxles : 0.0;
	Mw = Fw * wheelDiameter / 2.0;
	motorMoment = Transmision.Ratio > 0.0 ? Mw / Transmision.Ratio : 0.0;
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

// the cooling by the heat balance: the temperatures of the heat model taken from it, so the gauges, the thermostats and
// the protections go by them
void physics::Vehicle::heatBalanceCooling(double const dt)
{
	auto const running{lineBreaker.IsClosed() && dieselGovernor.IsEngaged()};
	auto const shaft{running ? 1000.0 * dieselGovernor.ShaftPower() : 0.0};
	auto const fuel{running ? diesel.fuelConsumptionActual * DieselEngine::fuelDensity / 3600.0 : 0.0};
	DieselCooling::Inputs const inputs{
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
	    .heater = WaterHeater.is_active && WaterPump.is_active,
	    .dt = dt,
	};
	dieselCooling.Update(inputs);
	auto &heat{diesel.heat};
	heat.Te = Global.AirTemperature;
	heat.Ts = static_cast<float>(dieselCooling.EngineWater());
	heat.Twy = static_cast<float>(dieselCooling.EngineWater());
	heat.Tsr = static_cast<float>(dieselCooling.EngineWater());
	heat.To = static_cast<float>(dieselCooling.Oil());
	heat.Twy2 = static_cast<float>(dieselCooling.OilWater());
	heat.Tsr2 = static_cast<float>(dieselCooling.OilWater());
	heat.temperatura1 = heat.Twy;
	heat.temperatura2 = heat.Twy2;
	heat.rpmw = static_cast<float>(dieselCooling.FanRpm());
	heat.rpmw2 = heat.rpmw;
	heat.zaluzje1 = dieselCooling.EngineShutters();
	heat.zaluzje2 = dieselCooling.OilShutters();
}
