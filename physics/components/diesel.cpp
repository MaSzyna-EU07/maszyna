/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the diesel engine: its revolutions, the gearbox, the clutch, the hydraulic transmission, its heat and pumps

#include "stdafx.h"
#include "physics/vehicle.h"
#include "physics/oerlikonest.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/parser.h"
#include "simulation/simulation.h"
#include "vehicle/fieldshunting.h"
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <format>
#include <functional>
#include <limits>
#include <numbers>
#include <numeric>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>
#include "physics/components/internal.h"
#include "physics/components/drive.h"


double physics::Vehicle::EngineRPMRatio() const
{
	return Drive().EngineRpmRatio(*this);
}

double physics::Vehicle::EngineIdleRPM() const
{
	return Drive().EngineIdleRpm(*this);
}

double physics::Vehicle::EngineMaxRPM() const
{
	return Drive().EngineMaxRpm(*this);
}

// water pump status check
void physics::Vehicle::WaterPumpCheck(double const /*Timestep*/)
{
	// NOTE: breaker override with start type is sm42 specific hack, replace with ability to define the presence of the breaker
	WaterPump.is_active = true == (lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable()) && true == WaterPump.breaker && false == WaterPump.is_disabled &&
	                      (true == WaterPump.is_active || true == WaterPump.is_enabled || WaterPump.start_type == start_t::battery);
}

// water heater status check
void physics::Vehicle::WaterHeaterCheck(double const /*Timestep*/)
{

	WaterHeater.is_active = false == WaterHeater.is_damaged && true == (lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable()) && true == WaterHeater.is_enabled && true == WaterHeater.breaker &&
	                        (WaterHeater.is_active || WaterHeater.config.temp_min < 0 || diesel.heat.temperatura1 < WaterHeater.config.temp_min);

	WaterHeater.is_damaged = true == WaterHeater.is_damaged || (true == WaterHeater.is_active && false == WaterPump.is_active && false == heaterOwnPump());

	if (WaterHeater.config.temp_max > 0 && diesel.heat.temperatura1 > WaterHeater.config.temp_max)
	{
		WaterHeater.is_active = false;
	}
}

namespace
{

// whether a pump of the start type is asked to run: the manual one by its switch, the automatic one by the engine, the one
// with the automatic fallback by either
bool pumpDemanded(start_t const startType, bool const manualDemand, bool const automaticDemand)
{
	using enum start_t;
	switch (startType)
	{
	case manual:
		return manualDemand;
	case automatic:
		return automaticDemand;
	case manualwithautofallback:
		return manualDemand || automaticDemand;
	default:
		return false; // shouldn't ever get this far but, eh
	}
}

} // namespace

// fuel pump status update
void physics::Vehicle::FuelPumpCheck(double const /*Timestep*/)
{
	FuelPump.is_active = true == (lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable()) && false == FuelPump.is_disabled &&
	                     (FuelPump.is_active || pumpDemanded(FuelPump.start_type, FuelPump.is_enabled, diesel.startupRequested || lineBreaker.IsClosed()));
}

// oil pump status update
void physics::Vehicle::OilPumpCheck(double const Timestep)
{

	OilPump.is_active = true == (lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable()) && false == lineBreaker.IsClosed() && false == OilPump.is_disabled &&
	                    (OilPump.is_active || pumpDemanded(OilPump.start_type, OilPump.is_enabled, diesel.startupRequested));

	auto const minpressure{OilPump.pressure_minimum > 0.f ? OilPump.pressure_minimum : 0.15f}; // arbitrary fallback value

	if (enrot > 0.1)
	{
		OilPump.pressure_target = std::lerp( minpressure, OilPump.pressure_maximum, static_cast<float>( EngineRPMRatio() ) ) * OilPump.resource_amount;
	}
	else
	{
		OilPump.pressure_target = true == OilPump.is_active ? std::min( minpressure + 0.1f, OilPump.pressure_maximum ) : // slight pressure margin to give time to switch off the pump and start the engine
		                              0.f;
	}

	if (OilPump.pressure < OilPump.pressure_target)
	{
		// TODO: scale change rate from 0.01-0.05 with oil/engine temperature/idle time
		OilPump.pressure = std::min<float>(OilPump.pressure_target, static_cast<float>(OilPump.pressure + (enrot > 5.0 ? 0.05 : 0.035) * Timestep));
	}
	if (OilPump.pressure > OilPump.pressure_target)
	{
		OilPump.pressure = std::max<float>(OilPump.pressure_target, static_cast<float>(OilPump.pressure - (enrot > 5.0 ? 0.05 : 0.035) * 0.5 * Timestep));
	}
	OilPump.pressure = std::clamp(OilPump.pressure, 0.f, 1.5f);
}

// water pump breaker state toggle
bool physics::Vehicle::WaterPumpBreakerSwitch(bool State, range_t const Notify)
{
	using enum Coupling;
	bool const initialstate{WaterPump.breaker};

	WaterPump.breaker = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::waterPumpBreakerSwitch, WaterPump.breaker ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return WaterPump.breaker != initialstate;
}

// water pump state toggle
bool physics::Vehicle::WaterPumpSwitch(bool State, range_t const Notify)
{
	using enum Coupling;

	if (WaterPump.start_type == start_t::battery)
	{
		// automatic fuel pump ignores 'manual' state commands
		return false;
	}

	bool const initialstate{WaterPump.is_enabled};

	WaterPump.is_enabled = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::waterPumpSwitch, WaterPump.is_enabled ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return WaterPump.is_enabled != initialstate;
}

// water pump state toggle
bool physics::Vehicle::WaterPumpSwitchOff(bool State, range_t const Notify)
{
	using enum Coupling;

	if (WaterPump.start_type == start_t::battery)
	{
		// automatic fuel pump ignores 'manual' state commands
		return false;
	}

	bool const initialstate{WaterPump.is_disabled};

	WaterPump.is_disabled = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::waterPumpSwitchOff, WaterPump.is_disabled ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return WaterPump.is_disabled != initialstate;
}

// water heater breaker state toggle
bool physics::Vehicle::WaterHeaterBreakerSwitch(bool State, range_t const Notify)
{
	using enum Coupling;
	bool const initialstate{WaterHeater.breaker};

	WaterHeater.breaker = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::waterHeaterBreakerSwitch, WaterHeater.breaker ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return WaterHeater.breaker != initialstate;
}

// water heater state toggle
bool physics::Vehicle::WaterHeaterSwitch(bool State, range_t const Notify)
{
	using enum Coupling;
	bool const initialstate{WaterHeater.is_enabled};

	WaterHeater.is_enabled = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::waterHeaterSwitch, WaterHeater.is_enabled ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return WaterHeater.is_enabled != initialstate;
}

// water circuits link state toggle
bool physics::Vehicle::WaterCircuitsLinkSwitch(bool State, range_t const Notify)
{
	using enum Coupling;

	if (false == diesel.heat.auxiliary_water_circuit)
	{
		// can't link the circuits if the vehicle only has one
		return false;
	}

	bool const initialstate{waterCircuitsLink};

	waterCircuitsLink = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::waterCircuitsLinkSwitch, waterCircuitsLink ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return waterCircuitsLink != initialstate;
}

// fuel pump state toggle
bool physics::Vehicle::FuelPumpSwitch(bool State, range_t const Notify)
{
	using enum Coupling;

	if (FuelPump.start_type == start_t::automatic)
	{
		// automatic fuel pump ignores 'manual' state commands
		return false;
	}

	bool const initialstate{FuelPump.is_enabled};

	FuelPump.is_enabled = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::fuelPumpSwitch, FuelPump.is_enabled ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return FuelPump.is_enabled != initialstate;
}

bool physics::Vehicle::FuelPumpSwitchOff(bool State, range_t const Notify)
{
	using enum Coupling;

	if (FuelPump.start_type == start_t::automatic)
	{
		// automatic fuel pump ignores 'manual' state commands
		return false;
	}

	bool const initialstate{FuelPump.is_disabled};

	FuelPump.is_disabled = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::fuelPumpSwitchOff, FuelPump.is_disabled ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return FuelPump.is_disabled != initialstate;
}

// oil pump state toggle
bool physics::Vehicle::OilPumpSwitch(bool State, range_t const Notify)
{
	using enum Coupling;

	if (OilPump.start_type == start_t::automatic)
	{
		// automatic pump ignores 'manual' state commands
		return false;
	}

	bool const initialstate{OilPump.is_enabled};

	OilPump.is_enabled = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::oilPumpSwitch, OilPump.is_enabled ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return OilPump.is_enabled != initialstate;
}

bool physics::Vehicle::OilPumpSwitchOff(bool State, range_t const Notify)
{
	using enum Coupling;

	if (OilPump.start_type == start_t::automatic)
	{
		// automatic pump ignores 'manual' state commands
		return false;
	}

	bool const initialstate{OilPump.is_disabled};

	OilPump.is_disabled = State;

	if (Notify != range_t::local)
	{
		SendCtrlToNext(VehicleCommand::oilPumpSwitchOff, OilPump.is_disabled ? 1 : 0, CabActive, Notify == range_t::unit ? control | permanent : control);
	}

	return OilPump.is_disabled != initialstate;
}

// the revolutions of the engine; returns those a diesel-electric engine aims at [1/s], 0 for the others.
// for a diesel engine, the ratio of the transmission and the engine's moment
double physics::Vehicle::UpdateEngineRevolutions(double dt, double &dtrans, double &dmoment)
{
	return Drive().UpdateEngineRevolutions(*this, dt, dtrans, dmoment);
}

// the revolutions a diesel-electric's engine aims at [1/s], by the controller and the heating; the fill shown by the smoke
double physics::Vehicle::DieselElectricTargetRevolutions()
{
	double tmp;

	auto const byCircuit{dieselCircuitTakesEffort()};
	if (byCircuit)
	{
		// the main circuit sets the revolutions itself, by the power it is asked for
		tmp = dieselMainCircuit->TargetRevolutions() / 60.0;
	}
	else if (EIMCtrlType > 0) // sterowanie cyfrowe
		tmp = (DElist[0].RPM + (DElist[MainCtrlPosNo].RPM - DElist[0].RPM) * std::max(0.0, eimicReal)) / 60.0;
	else
		tmp = DElist[dieselEngineHeldIdle() ? MainCtrlNoPowerPos() : mainCtrlPos].RPM / 60.0;
	if (EIMCtrlType == 0 && dieselGovernor.HasFillSteps())
	{
		// a governor with steps of the fill: the revolutions its spring is set to with no load on the position
		tmp = dieselGovernor.StepOf(dieselGovernorPosition()).noLoadRpm / 60.0;
	}

	if (true == trainHeating.IsAllowed() && trainHeating.config.power > 0 && trainHeating.config.engineRpm > 0)
	{
		// bump engine revolutions up if needed, when heating is on
		tmp = std::max(tmp, std::min(EngineMaxRPM(), trainHeating.config.engineRpm) / 60.0);
	}
	// NOTE: fake diesel.fill calculation for the sake of smoke emitter which uses this parameter to determine smoke opacity
	if (byCircuit)
	{
		// no table of the positions to take the greatest current from
		diesel.fill = std::clamp(0.2 + 0.35 * (tmp - enrot), 0.05, 1.0);
		return tmp;
	}
	diesel.fill = std::clamp(0.2 + 0.35 * (tmp - enrot) + 0.5 * (std::abs(Im) / DElist[MainCtrlPosNo].Imax), 0.05, 1.0);
	return tmp;
}

// the revolutions of a diesel-electric's engine [1/s] a step of dt nearer the target, at the speed AIM gives; they drop
// RPMDecRate times faster than they rise
double physics::Vehicle::RampEngineRevolutions(double const Current, double const Target, double const dt) const
{
	if (Current == Target)
	{
		return Current;
	}
	auto const ramped{safe_clamp(Current + dt / diesel.shaftInertia * (Current < Target ? 1.0 : -1.0 * diesel.revolutionsDecreaseRate), 0.0, std::max(Target, Current))};
	return std::abs(Target - ramped) < 0.001 ? Target : ramped;
}

// DieselTorqueModel=Yes: the revolutions of a diesel-electric's engine from the balance of its moments and its governor,
// the revolutions set ramped as without it. stopping the engine the revolutions follow the ramp, as without it; starting
// it, with CrankingRpm the starter turns it until it fires (SmokeDelay), the governor taking it up from there, without
// CrankingRpm the revolutions follow the ramp up to the idling ones
void physics::Vehicle::DieselElectricGovernedRevolutions(double const Target, double const dt)
{
	dieselEnsureGovernorRating();
	auto const cranking{dieselGovernor.config.crankingRpm > 0.0};
	starterCurrent = 0.0;
	// the revolutions set ramp from where they were: with a starter from 0 as it begins to turn the engine, else from the
	// engine's own
	auto const rampFrom{dieselGovernor.IsEngaged() || cranking ? dieselGovernor.SetRevolutions() : enrot};
	auto setRevolutions{RampEngineRevolutions(rampFrom, Target, dt)};
	if (dieselCircuitTakesEffort() && rampFrom > Target && Target > 0.0)
	{
		// a circuit which takes the effort moves its target a little with each step: coming down, the ramp stops at it as
		// it does going up, rather than a whole step of it under, which the next step would take back
		setRevolutions = std::max(setRevolutions, Target);
	}
	if (Target <= 0.0)
	{
		crankingTime = 0.0;
		dieselGovernor.Disengage();
		enrot = RampEngineRevolutions(enrot, Target, dt);
		return;
	}
	if (cranking && false == dieselGovernor.IsEngaged() && (diesel.firingCountdown > 0.0 || 60.0 * enrot < 0.5 * dieselGovernor.config.crankingRpm))
	{
		dieselTurnStarter(setRevolutions, dt);
		return;
	}
	crankingTime = 0.0;
	if (auto const idleRevolutions{DElist[MainCtrlNoPowerPos()].RPM / 60.0}; false == cranking && false == dieselGovernor.IsEngaged() && setRevolutions < idleRevolutions)
	{
		enrot = setRevolutions;
		return;
	}
	auto load{dieselGeneratorLoad()};
	if (false == dieselGovernor.IsEngaged())
	{
		// it takes over at the revolutions the engine has, the revolutions set going on from where they are
		dieselGovernor.Engage(enrot, load, cranking ? setRevolutions : -1.0);
	}
	// what the compressor takes from the shaft, where the engine drives it itself (CompressorShaftPower); the governor divides
	// the load by the efficiency of the generator, which the compressor isn't behind
	load += dieselCompressorLoad() * dieselGovernor.config.generatorEfficiency;
	auto rackLimit{1.0};
	if (dieselGovernor.HasFillSteps())
		rackLimit = std::min(dieselGovernor.StepOf(dieselGovernorPosition()).rackStop, DieselCircuitInCharge() ? dieselMainCircuit->RackLimit() : 1.0);
	enrot = dieselGovernor.Update(DieselGovernor::Inputs{.setRevolutions = setRevolutions, .revolutions = enrot, .load = load, .dt = dt, .rackLimit = rackLimit});
	// the smoke goes by the rack
	diesel.fill = std::clamp(dieselGovernor.Rack(), 0.05, 1.0);
}

// the rating of the governor by WWList, whatever the positions take now, set once
void physics::Vehicle::dieselEnsureGovernorRating()
{
	if (false == dieselGovernor.HasRating() && dieselCircuitTakesEffort())
	{
		// no WWList: the rated revolutions of the engine by the main circuit, the moments by DieselFullLoad
		dieselGovernor.SetRating(dieselMainCircuit->RatedRevolutions(), 0.0);
		return;
	}
	if (false == dieselGovernor.HasRating())
	{
		// by WWList, whatever the positions take now
		auto const &rated{motorDisconnector.HasRows() ? motorDisconnector.NormalRow(MainCtrlPosNo) : MotorDisconnector::Row{DElist[MainCtrlPosNo].RPM, DElist[MainCtrlPosNo].GenPower}};
		dieselGovernor.SetRating(rated.rpm, rated.genPower);
	}
}

// the starter turns the engine; it fires once the countdown of SmokeDelay is over, the speed set going up meanwhile
void physics::Vehicle::dieselTurnStarter(double const setRevolutions, double const dt)
{
	dieselGovernor.Prime(setRevolutions, enrot, dt);
	if (engineGuard.starterFluxA > 0.0 && engineGuard.crankingMoment > 0.0)
	{
		crankingTime += dt;
		if (crankingTime > engineGuard.starterTimeLimit)
		{
			// not fired in time: the start has failed, the starter lets go of the engine
			MainSwitch(false, range_t::local);
			return;
		}
		// the generator turns the engine as a series motor on the battery against the compression and the friction of
		// the engine, the more of it the colder the oil
		auto const *cooling{CoolingInUse()};
		auto const oil{cooling != nullptr ? cooling->Oil() : diesel.heat.To};
		auto const resisting{engineGuard.crankingMoment * (1.0 + engineGuard.crankingOilFactor * std::max(0.0, 75.0 - oil))};
		auto const driving{selectiveStarterMoment(enrot)};
		auto const balance{enrot > 0.0 || driving > resisting ? driving - resisting : 0.0};
		enrot = std::max(enrot + balance / (dieselGovernor.config.inertia * 2.0 * std::numbers::pi) * dt, 0.0);
	}
	else
	{
		enrot = dieselGovernor.Crank(enrot, dt);
	}
}

// the electric power taken from the generator, that of the step before: without DEGenUI less the engine's own needs it
// carries (AfterTractionForce), which the governor counts itself; and the train heating
double physics::Vehicle::dieselGeneratorLoad()
{
	auto load{EnginePower};
	if (DieselCircuitInCharge() && dieselMainCircuit->InVehicleDrive())
	{
		// the generator at the revolutions the engine has now and the engine's own needs of OwnNeeds..., the exciter among
		// them (selective.cpp); the governor divides by the efficiency again
		load = (dieselMainCircuit->ShaftPowerAt(enrot) + selectiveAuxiliaryPower(60.0 * enrot)) / 1000.0 * dieselGovernor.config.generatorEfficiency;
	}
	else if (DieselCircuitInCharge())
	{
		// the main circuit knows what its generator takes from the shaft; the governor divides by the efficiency again
		load = 0.001 * dieselMainCircuit->ShaftPower() * dieselGovernor.config.generatorEfficiency;
	}
	else if (false == dieselGenerator.HasTables())
	{
		load -= EngineRPMRatio() * DieselGovernor::auxiliaryShare * DElist[MainCtrlPosNo].GenPower;
	}
	load = std::max(load, 0.0);
	if (true == trainHeating.IsOn())
	{
		// the heaters are resistors: under the revolutions its generator holds its voltage from, they take less
		auto const &generator{HeatingPowerSource.EngineGenerator};
		auto const voltage{HeatingPowerSource.SourceType == TPowerSource::Generator && generator.voltage_max > 0.0 ? std::clamp(std::abs(generator.voltage) / generator.voltage_max, 0.0, 1.0) : 1.0};
		load += trainHeating.config.power * voltage * voltage;
	}
	return load;
}

// the engine held at the revolutions of no power whatever the controller: by the pressure switch of the brake pipe (unless
// it takes only the excitation), by its temperatures, by the security system braking (SecurityEngineIdle), or by the main
// circuit. this differs from excitationHeld of the circuit's inputs on purpose: that one takes the excitation, this one idles
// the engine. made one, the ST44 (whose PressureSwitchExcitation=Yes and OilExcitationPressure take only the excitation)
// would pull at full excitation with the brake pipe empty or the oil pressure low
bool physics::Vehicle::dieselEngineHeldIdle() const
{
	return (protection.PressureSwitchTripped() && false == protection.config.excitationOnly) || loadShed || excitationProtection.IsEngineIdled() ||
	       (dieselMainCircuit && dieselMainCircuit->IsEngineHeldIdling());
}

// the position of the controller a governor with steps of the fill goes by: 0 with the engine held idling, and no higher
// than the main circuit lets it (the field shunting of the SM41 holding the valve of the further steps cut)
int physics::Vehicle::dieselGovernorPosition() const
{
	if (dieselEngineHeldIdle())
	{
		return MainCtrlNoPowerPos();
	}
	return DieselCircuitInCharge() ? dieselMainCircuit->EnginePosition(mainCtrlPos) : mainCtrlPos;
}

// the power the compressor takes from the shaft of the engine which drives it [kW]: CompressorShaftPower at the greatest
// revolutions against the full pressure, less against a lower one, CompressorIdleShare of it once its governor has cut it out
double physics::Vehicle::dieselCompressorLoad() const
{
	auto const &config{dieselGovernor.config};
	if (config.compressorPower <= 0.0)
	{
		return 0.0;
	}
	auto const full{config.compressorPower * EngineRPMRatio()};
	if (false == air.compressor.IsRunning())
	{
		return config.compressorIdleShare * full;
	}
	auto const pressure{air.compressor.config.maxPressure > 0.0 ? std::clamp(air.MainReservoirPressure() / air.compressor.config.maxPressure, 0.0, 1.0) : 1.0};
	return full * std::lerp(DieselGovernor::compressorLeastLoad, 1.0, pressure);
}

void physics::Vehicle::DieselEngineTractionForce(double dt, double const dmoment, double const dtrans)
{
	Mw = dmoment * dtrans * Transmision.Efficiency; // dmoment i dtrans policzone przy okazji enginerotation
	if (retarder.present && retarder.placement == 0)
		Mw -= dizel_MomentumRetarder(nrotValue * Transmision.Ratio, dt) * Transmision.Ratio * Transmision.Efficiency;
	Fw = Mw * 2.0 / wheelDiameter / nPoweredAxles;
	ft = Fw * nPoweredAxles; // sila trakcyjna
	ft = ft * DirAbsolute;
}

// tmp: the revolutions the engine aims at [1/s], see UpdateEngineRevolutions()
void physics::Vehicle::DieselElectricTractionForce(double tmp, double const dt)
{
	double PosRatio;
	auto const tmpV{nrotValue * Pirazy2 * 0.5 * wheelDiameter * DirAbsolute};
	// the overspeed relay goes by the speedometer, driven from a wheelset; picked up, it opens the line contactors too, and they
	// close again only from the first position once the master controller has been back at 0
	excitationProtection.Update(std::abs(tmpV) * 3.6, SecuritySystem.is_braking(), false == (MainCtrlPowerPos() > 0));
	if (excitationProtection.IsOverspeedTripped())
		lineContactors.Open();
	// the current, the voltage and the force by the main circuit of the vehicle's own parts, MainGenerator: and the rest
	auto const circuit{DieselCircuitInCharge()};
	if (false == circuit && dieselCircuitTakesEffort())
	{
		// a circuit which takes the effort set, left undefined or shunting: there is no table of the positions to drive
		// by in its place
		dieselCircuitWithoutDrive();
		return;
	}
	if (circuit && false == dieselMainCircuit->InVehicleDrive())
	{
		DieselElectricCircuitStep(dt);
		return;
	}
	// a circuit in the vehicle's own drive (the ST44's, DEExcitation and DEMotors) gives the current and the force below,
	// and the vehicle's overcurrent relay and relays of field shunting act after it
	// the current by the characteristic of the generator, DEGenUI:
	auto const balanced{false == circuit && EIMCtrlType == 0 && false == ShuntMode && dieselGenerator.HasTables()};
	auto tempUmax = 0.0;
	auto tempImax = 0.0;
	// jazda manewrowa
	if (EIMCtrlType > 0) // sterowanie cyfrowe
	{
		tmp = DieselElectricDigitalForce(tmpV, tempUmax, tempImax);
		PosRatio = tmp / DElist[MainCtrlPosNo].GenPower;
	}
	else if (true == ShuntMode)
	{
		DieselElectricShuntForce(tmpV, tmp);
		PosRatio = 1;
	}
	else // jazda ciapongowa
	{
		auto power = Power;
		tempImax = DElist[mainCtrlPos].Imax;
		tempUmax = DElist[mainCtrlPos].Umax;
		if (true == trainHeating.IsOn())
		{
			power -= trainHeating.config.power;
		}
		power = std::max(power, 0.0);
		// NOTE: very crude way to approximate power generated at current rpm instead of instant top output
		// NOTE, TODO: doesn't take into account potentially increased revolutions if heating is on, fix it
		auto const currentgenpower{(DElist[mainCtrlPos].RPM > 0 ? DElist[mainCtrlPos].GenPower * (60.0 * enrot / DElist[mainCtrlPos].RPM) : 0.0)};

		tmp = std::min(power, currentgenpower);

		PosRatio = currentgenpower / DElist[MainCtrlPosNo].GenPower;
		// stosunek mocy teraz do mocy max
		// NOTE: Mains in this context is working diesel engine
		if (true == lineContactors.IsClosed() && false == balanced && false == circuit)
			ft = DieselElectricForce(tmpV, power, PosRatio, tmp);
		else
			ft = 0; // jak nastawnik na zero, to sila tez zero

		PosRatio = tmp / DElist[MainCtrlPosNo].GenPower;
	}

	if (circuit)
	{
		DieselElectricCircuitStep(dt);
	}
	else if (balanced)
	{
		DieselElectricBalance(dt);
	}
	else
	{
		dieselDriveGenerator(tmp, tempUmax, tempImax);
	}

	dieselCheckOvercurrent();
	dieselControlFieldShunting(tmpV, PosRatio, tmp, dt);
}

// the force, the moment and the current from the generator itself, with no main circuit and no characteristic of it
void physics::Vehicle::dieselDriveGenerator(double const tmp, double const tempUmax, double const tempImax)
{
	// a stage of the relays of RelayType=3 waiting to go up: the excitation of the generator at its minimum, taken as none;
	// the overspeed relay or the security system braking: no excitation
	if (FuseFlag || shuntRelay.IsExcitationMin() || excitationProtection.IsCut())
		ft = 0;
	else
		ft = ft * DirAbsolute; // DirActive * CabActive; //zwrot sily i jej wartosc
	Fw = ft / nPoweredAxles; // sila na obwodzie kola
	Mw = Fw * wheelDiameter / 2.0; // moment na osi kola
	motorMoment = Mw / Transmision.Ratio; // moment silnika trakcyjnego

	Im = dieselelectric_motor_current(motorMoment);

	if (ShuntMode)
	{
		DieselElectricShuntPower(tmp);
	}
	else
	{
		DieselElectricGenerator(tmp, tempUmax, tempImax);
	}
}

void physics::Vehicle::dieselCheckOvercurrent()
{
	// running on part of the motors, the overcurrent relays of those left: their share of the current
	if (auto const limit{motorDisconnector.IsOn() && motorDisconnector.NormalAxles() > 0 ? static_cast<double>(Imax) * nPoweredAxles / motorDisconnector.NormalAxles() : Imax};
	    Imax > 1 && Im > limit)
		FuseOff();
	if (FuseFlag)
		EngineVoltage = 0;
}

void physics::Vehicle::dieselControlFieldShunting(double const tmpV, double const PosRatio, double const tmp, double const dt)
{
	// przekazniki bocznikowania, kazdy inny dla kazdej pozycji
	if (auto const fieldshuntingcontrol{fieldshunting::diesel_electric(autoRelayType, fieldShuntSwitch, autoRelayFlag)};
	    false == lineContactors.IsClosed() || ShuntMode || motorDisconnector.IsOn() || fieldshuntingcontrol == fieldshunting::control::off)
	{
		scndCtrlPos = 0;
		shuntRelay.Reset();
		shuntResistanceRelay.Reset();
	}
	else if (autoRelayFlag)
	{
		// the shunting relays set the field shunting (fieldshunting::control::automatic)
		ShuntFieldRelaysCheck(tmpV, PosRatio, tmp, dt);
	}
	else if (fieldShuntButton.Enabled() && shuntRelay.config.currentBlock > 0.0)
	{
		// the driver's button: the current relay of the shunting, picked up, opens the contactors the button closed, and
		// the field is full again
		shuntRelay.UpdateCurrent(std::abs(Im) / std::max(1, nPoweredAxles));
		if (shuntRelay.IsBlocked())
		{
			scndCtrlPos = 0;
		}
		shuntResistanceRelay.Reset();
	}
	else
	{
		// the driver sets it: nothing left waiting from the relays
		shuntRelay.Reset();
		shuntResistanceRelay.Reset();
	}
}

// the current, the voltage and the force of a diesel-electric by the characteristic of its generator (DEGenUI:): the
// current from the balance of the circuit, the force from the current
void physics::Vehicle::DieselElectricBalance(double const dt)
{
	auto const &motor{motor_param(scndCtrlPos)};
	auto const positionRpm{DElist[mainCtrlPos].RPM};
	auto const engineRpm{60.0 * enrot};
	auto const circuitClosed{lineContactors.IsClosed() && false == FuseFlag};
	// the speed of the motors in the direction they drive in: rolling back against the reverser, as starting a heavy train on a
	// grade, their electromotive force adds to the voltage of the generator rather than taking from it (the review of #711)
	auto const motorRevolutions{DirAbsolute != 0 ? nrotValue * DirAbsolute : std::abs(nrotValue)};
	DieselGenerator::Inputs const inputs{
	    .position = GeneratorPosition(),
	    .circuitClosed = circuitClosed,
	    .engineSpeedRatio = positionRpm > 0.0 ? engineRpm / positionRpm : 0.0,
	    // the overspeed relay or the security system braking takes the excitation away; a stage of the relays of RelayType=3
	    // waiting to go up takes it towards its minimum through the load regulator, or without one away
	    .excited = circuitClosed && false == excitationProtection.IsCut() &&
	               (false == shuntRelay.IsExcitationMin() || dieselGenerator.config.loadRegulatorTime > 0.0),
	    .towardsMinimum = shuntRelay.IsExcitationMin(),
	    .emergency = motorDisconnector.IsOn(),
	    .shunted = scndCtrlPos > 0,
	    .fieldShare = dieselGenerator.FieldShare(scndCtrlPos),
	    .atSetSpeed = engineRpm >= positionRpm - DieselGenerator::raiseSpeedBand,
	    .speedShortfall = dieselGovernor.IsEngaged() ? 60.0 * dieselGovernor.SetRevolutions() - engineRpm : 0.0,
	    .setPower = DElist[mainCtrlPos].GenPower,
	    .motor = {motor.mfi, motor.mIsat, motor.fi, motor.Isat},
	    .motors = nPoweredAxles,
	    // WindingRes is that of the circuits of all the motors in parallel: each one keeps its own on part of them
	    .motorResistance = dieselGenerator.MotorResistance(motorDisconnector.IsOn() ? motorDisconnector.NormalAxles() : nPoweredAxles),
	    .efficiency = Transmision.Efficiency,
	    .motorOmega = motorRevolutions * Pirazy2 * Transmision.Ratio,
	    .dt = dt,
	};
	auto const result{dieselGenerator.Update(inputs)};
	Im = result.current;
	EngineVoltage = result.voltage;
	// the moments of MotorParamTable include the efficiency of the transmission
	ft = nPoweredAxles * result.motorMoment * Transmision.Ratio * 2.0 / wheelDiameter * DirAbsolute;
	Fw = ft / nPoweredAxles;
	Mw = Fw * wheelDiameter / 2.0;
	motorMoment = Mw / Transmision.Ratio;
	EnginePower = EngineVoltage * Im / 1000.0;
}

// the angular speed of each traction motor [rad/s] in the direction it drives in: with AdhesionModel=Polach that of its own
// wheelset, else that of the wheels together
void physics::Vehicle::dieselCircuitMotorSpeeds(std::array<double, DieselElectricMainCircuit::maxMotors> &omega) const
{
	// rolling against the reverser the motors turn backwards; with the reverser in neutral they take no current anyway
	auto const direction{DirAbsolute != 0 ? static_cast<double>(DirAbsolute) : 1.0};
	auto const slips{wheelsetAdhesion.config.enabled ? wheelsetAdhesion.SlipVelocities() : std::span<double const>{}};
	// the motors the disconnector takes out turn with their wheelsets as well
	auto const motors{std::min(dieselMainCircuit->Motors(), DieselElectricMainCircuit::maxMotors)};
	if (dieselMainCircuit->InVehicleDrive())
	{
		// the speed of the wheels, each wheelset's own by the slip of it against the mean of them
		constexpr double radiansARevolution{2.0 * std::numbers::pi};
		for (std::size_t k = 0; k < motors; ++k)
		{
			auto revolutions{nrotValue};
			if (slips.size() == motors)
			{
				auto const mean{std::accumulate(slips.begin(), slips.end(), 0.0) / static_cast<double>(motors)};
				revolutions += (slips[k] - mean) / (std::numbers::pi * wheelDiameter);
			}
			omega[k] = revolutions * direction * radiansARevolution * Transmision.Ratio;
		}
		return;
	}
	for (std::size_t k = 0; k < motors; ++k)
	{
		auto const rim{k < slips.size() ? travelSpeed + slips[k] : nrotValue * std::numbers::pi * wheelDiameter};
		omega[k] = rim * 2.0 / wheelDiameter * Transmision.Ratio * direction;
	}
}

void physics::Vehicle::completeDieselCircuitDefinition()
{
	if (dieselMainCircuit)
	{
		dieselMainCircuit->Complete({
		    .dieselElectric = EngineType == TEngineType::DieselElectric,
		    .governor = dieselGovernor.config.enabled,
		    .poweredAxles = nPoweredAxles,
		    .positions = MainCtrlPosNo,
		    .fillSteps = dieselGovernor.HasFillSteps() ? dieselGovernor.config.fillSteps.size() : 0,
		    .wheelsets = nAxles,
		    .wheelDiameter = wheelDiameter,
		    .transmissionRatio = Transmision.Ratio,
		    .transmissionEfficiency = Transmision.Efficiency,
		    .brakePipeHigh = brakes.config.pipeHighPressure,
		    .brakePipeLow = brakes.config.pipeLowPressure,
		    .engineWater = diesel.heat.Twy,
		    .oil = diesel.heat.To,
		    .oilWater = diesel.heat.Twy2,
		});
		if (dieselMainCircuit->HasOwnDynamicBrake() && DEDynamicBrake.source == diesel_electric_dynamic_brake::control::none)
		{
			// nothing sets the effort of the brake of the circuit, so it would never come on
			WriteLog("RheostaticBrake: needs EDBrake of Engine: to set its effort, the vehicle has no dynamic brake without it");
		}
	}
}

bool physics::Vehicle::DieselCircuitBrakes() const
{
	return DieselCircuitInCharge() && dieselMainCircuit->HasOwnDynamicBrake();
}

bool physics::Vehicle::DieselCircuitInCharge() const
{
	return (EIMCtrlType == 0 || dieselCircuitTakesEffort()) && false == ShuntMode && dieselMainCircuit && dieselMainCircuit->IsDefined();
}

std::vector<physics::DieselElectricMainCircuit::Indication> physics::Vehicle::DieselCircuitIndications() const
{
	if (false == DieselCircuitInCharge())
	{
		return {};
	}
	auto indications{dieselMainCircuit->Indications()};
	if (indications.empty())
	{
		return indications;
	}
	if (auto const *cooling{CoolingInUse()})
	{
		indications.emplace_back("t_nt", cooling->OilWater());
		indications.emplace_back("t_charge_air", cooling->ChargeAir());
	}
	indications.emplace_back("fuel_rate_lh", diesel.fuelConsumptionActual);
	return indications;
}

std::optional<physics::DieselElectricMainCircuit::DriveIndication> physics::Vehicle::DieselCircuitDrive() const
{
	if (false == DieselCircuitInCharge())
	{
		return std::nullopt;
	}
	return dieselMainCircuit->DriveIndications(travelSpeed * (DirAbsolute != 0 ? static_cast<double>(DirAbsolute) : 1.0));
}

bool physics::Vehicle::dieselCircuitTakesEffort() const
{
	return dieselMainCircuit && dieselMainCircuit->TakesEffort();
}

std::span<double const> physics::Vehicle::circuitForceShares() const
{
	if (false == wheelsetForceShared || false == DieselCircuitInCharge())
	{
		return {};
	}
	return std::span<double const>{wheelsetForceShares}.first(static_cast<std::size_t>(std::clamp(nAxles, 0, static_cast<int>(wheelsetForceShares.size()))));
}

// the current, the voltage and the force of a diesel-electric by its main circuit put together of its own parts
// (physics/components/dieselelectricmaincircuit.h): the circuit takes the vehicle's engine, controller and protections
// and the speeds of its motors, and gives the currents and the moment of each motor; the force is that of the moments of
// the motors through the transmission
void physics::Vehicle::DieselElectricCircuitStep(double const dt)
{
	auto &circuit{*dieselMainCircuit.Get()};
	std::array<double, std::tuple_size_v<TDESchemeTable>> positionRevolutions{};
	auto const positions{static_cast<std::size_t>(std::clamp(MainCtrlPosNo, 0, static_cast<int>(positionRevolutions.size()) - 1)) + 1};
	std::ranges::transform(std::span{DElist}.first(positions), positionRevolutions.begin(), &TDEScheme::RPM);
	DieselElectricMainCircuit::Inputs inputs{
	    .position = std::max(MainCtrlPowerPos(), 0),
	    .contactors = lineContactors.IsClosed() && lineBreaker.IsClosed() && DirAbsolute != 0,
	    .engineRevolutions = enrot,
	    .governor = &dieselGovernor,
	    .positionRevolutions = std::span<double const>{positionRevolutions}.first(positions),
	    .heatingRevolutions = trainHeating.IsAllowed() && trainHeating.config.power > 0 && trainHeating.config.engineRpm > 0 ? std::min(EngineMaxRPM(), trainHeating.config.engineRpm) : 0.0,
	    .poweredAxles = nPoweredAxles,
	    .waterHot = diesel.heat.water.is_hot,
	    .oilHot = diesel.heat.oil.is_hot,
	    .brakePipePressure = brakePipe.Pressure(),
	    .securityBraking = SecuritySystem.is_braking(),
	    .excitationCut = excitationProtection.IsCut(),
	    // without blowers of its own in the definition the motors count as cooled
	    .blowers = MotorBlowers[VehicleEnd::front].speed == 0.f || MotorBlowers[VehicleEnd::front].is_active || MotorBlowers[VehicleEnd::rear].is_active,
	    // all the stages of SCPN: the driver's switch of the third stage has no cab control yet
	    .stages = scndCtrlPosNo,
	    .ambient = Global.AirTemperature,
	    .dt = dt,
	    .brakeDemand = DEDynamicBrake.level,
	    .lineContactors = lineContactors.IsClosed() && false == FuseFlag,
	    // the pressure switch of the brake pipe (RDW) whatever PressureSwitchExcitation, the oil pressure (RDM2), the load
	    // taken off by the temperatures. not dieselEngineHeldIdle() on purpose: that one idles the engine, and leaves out the
	    // switch which takes only the excitation; with it the ST44 would keep its excitation with the brake pipe empty or the
	    // oil pressure low
	    .excitationHeld = protection.PressureSwitchTripped() ||
	                      (engineGuard.oilExcitationPressure > 0.0 && OilPump.pressure < engineGuard.oilExcitationPressure) || loadShed,
	    .emergencyExcitation = emergencyExcitation,
	    .partMotors = motorDisconnector.IsOn(),
	    .stage = scndCtrlPos,
	};
	dieselCircuitEffortInputs(inputs);
	dieselCircuitMotorSpeeds(inputs.motorOmega);
	auto const wasTripped{circuit.IsOvercurrentTripped()};
	circuit.Update(inputs);

	// the current of a traction motor: that of the one which carries the most, or what the circuit gives the vehicle for it
	Im = circuit.VehicleCurrent();
	EngineVoltage = circuit.Voltage();
	if (circuit.TakesEffort())
	{
		dieselCircuitBrakeAndSand(circuit);
	}
	// as the ST44's drive took it, by the current it gives the vehicle
	EnginePower = circuit.InVehicleDrive() ? EngineVoltage * Im / 1000.0 : 0.001 * circuit.Voltage() * circuit.Current();
	// the second controller shows the stage the relays set, as with AutoRelay=Yes, whatever it was set to
	scndCtrlPos = circuit.Stage();
	// an overcurrent relay of the circuit shows as the fuse; it drops out with the controller back at 0, and takes the fuse
	// with it only when it was the one that blew it
	if (circuit.IsOvercurrentTripped())
	{
		circuitBlewFuse = circuitBlewFuse || false == FuseFlag;
		FuseOff();
	}
	else if (wasTripped && circuitBlewFuse)
	{
		FuseFlag = false;
		circuitBlewFuse = false;
	}

	// the force at the rims of each wheelset, the losses of the transmission against the way the moment goes
	auto const motors{std::min<std::size_t>(circuit.Motors(), wheelsetForceShares.size())};
	auto force{0.0};
	wheelsetForceShares.fill(0.0);
	for (std::size_t k = 0; k < motors; ++k)
	{
		auto const moment{circuit.MotorMoment(k)};
		auto const driving{moment * inputs.motorOmega[k] >= 0.0};
		if (circuit.InVehicleDrive())
		{
			// as the ST44's drive took it, of the transmission at least 1 %
			auto const geared{driving ? moment * Transmision.Efficiency : moment / std::max(Transmision.Efficiency, 0.01)};
			wheelsetForceShares[k] = geared * Transmision.Ratio * 2.0 / wheelDiameter;
		}
		else
		{
			wheelsetForceShares[k] = moment * Transmision.Ratio * (driving ? Transmision.Efficiency : 1.0 / Transmision.Efficiency) * 2.0 / wheelDiameter;
		}
		force += wheelsetForceShares[k];
	}
	ft = force * DirAbsolute;
	auto const divisor{circuit.ShareForce(wheelsetForceShares, nPoweredAxles)};
	wheelsetForceShared = divisor != 0.0;
	wheelsetForceDivisor = wheelsetForceShared ? divisor : 1.0;
	Fw = ft / nPoweredAxles;
	Mw = Fw * wheelDiameter / 2.0;
	motorMoment = Mw / Transmision.Ratio;
	if (circuit.HasOwnDynamicBrake())
	{
		dieselCircuitOwnDynamicBrake(circuit, force);
	}
}

// the motors of the circuit brake by themselves: the force of the dynamic brake is theirs. braking they work against the
// turning whichever way the reverser is set, so the force along the reverser has either sign
void physics::Vehicle::dieselCircuitOwnDynamicBrake(DieselElectricMainCircuit const &circuit, double const force)
{
	DEDynamicBrake.force = circuit.IsOwnDynamicBrakeOn() ? std::abs(force) : 0.0;
	brakes.electrodynamic.on = DEDynamicBrake.force > 0.0;
	if (DEDynamicBrake.blending)
	{
		brakes.distributor->SetED(DEDynamicBrake.max_force > 0.0 ? DEDynamicBrake.force / DEDynamicBrake.max_force : 0.0);
	}
}

// the vehicle whose desk the locomotives coupled for control are driven from
physics::Vehicle const &physics::Vehicle::vehicleOfControlDesk() const
{
	if (CabMaster())
	{
		return *this;
	}
	for (auto const end : VehicleEnds)
	{
		auto const *vehicle{this};
		auto const *coupler{&Couplers[end]};
		while (coupler->Connected != nullptr && coupler->Connected != this && coupler->CouplingFlag.HasAny(Coupling::control))
		{
			vehicle = coupler->Connected;
			if (vehicle->CabMaster())
			{
				return *vehicle;
			}
			// on through the other end of the one reached
			coupler = &vehicle->Couplers[Opposite(coupler->ConnectedEnd())];
		}
	}
	return *this;
}

// what a main circuit which takes the effort set is given besides: the effort and the speed along the reverser, the
// cooling, the air, the brake handle and the button of the priority of the dynamic brake
void physics::Vehicle::dieselCircuitEffortInputs(DieselElectricMainCircuit::Inputs &inputs) const
{
	auto const driveReady{lineBreaker.IsClosed() && DirAbsolute != 0};
	auto const *const cooling{CoolingInUse()};
	inputs.effort = driveReady ? eimicReal : 0.0;
	inputs.speed = travelSpeed * (DirAbsolute != 0 ? static_cast<double>(DirAbsolute) : 1.0);
	inputs.driveReady = driveReady;
	inputs.rapidBrakeSetting = brakes.delaySetting == bdelay_R;
	inputs.compressorShaftPower = 1000.0 * dieselCompressorLoad();
	inputs.mainAirPressure = air.MainReservoirPressure();
	// the handle of the train brake the driver has a hand on: a unit driven from another one, its own handle left where it
	// was (at the lap with no driver), goes by that of the unit with the master desk
	auto const &desk{vehicleOfControlDesk()};
	inputs.brakeHandleRunning = desk.brakes.HandlePosition() < desk.brakes.driverValve->GetPos(bh_RP) + 0.5;
	// no height in the sceneries yet: the gfx.atmosphere.altitude of eu07.ini is for the sky and would derate every
	// engine of a scenery which sets it
	inputs.heightAboveSea = 0.0;
	inputs.compressorWorking = air.compressor.IsRunning();
	inputs.engineLoadOff = loadShed;
	inputs.edPriorityButton = std::ranges::any_of(std::array<int, 3>{0, 1, 2}, [this](int const button) {
		return brakes.universalButtonPressed[button] && (brakes.config.universalButtonActions[button] & TUniversalBrake::ub_EDPriority) != 0 && (lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable());
	});
	// the button is on the head of that handle: a unit driven from another one takes what it has set there
	if (auto const *const deskCircuit{desk.DieselCircuit()}; &desk != this && deskCircuit != nullptr && deskCircuit->TakesEffort())
	{
		inputs.deskPrecedenceOff = deskCircuit->IsDynamicBrakePrecedenceOff();
	}
	inputs.engineWaterTemperature = diesel.heat.Twy;
	if (cooling != nullptr)
	{
		inputs.radiatorFanPower = cooling->FanPower();
		inputs.engineWaterTemperature = cooling->EngineWater();
		inputs.chargeAirTemperature = cooling->ChargeAir();
	}
}

// a main circuit which takes the effort set brakes with its motors itself, by the train brake too: the distributor
// valve then gives the cylinders no more than the pressure of the force left to the friction brake; and its control of
// the slip sands as the automatic sanding of the vehicle, where that is allowed
void physics::Vehicle::dieselCircuitBrakeAndSand(DieselElectricMainCircuit const &circuit)
{
	brakes.electrodynamic.on = circuit.IsDynamicBraking();
	auto const left{circuit.BlendedBrakeForce()};
	brakes.distributor->SetOwnPressureLimit(left < 0.0 ? -1.0 : brakePressureForForce(left));
	if (auto const sand{circuit.SandRequested() && SandDoseAutoAllow && Sand > 0}; sand != SandDoseAuto)
	{
		SandboxAuto(sand, range_t::unit);
	}
}

// a main circuit which takes the effort set gives none: no current, no voltage, no force
void physics::Vehicle::dieselCircuitWithoutDrive()
{
	Im = 0.0;
	EngineVoltage = 0.0;
	ft = 0.0;
	Fw = 0.0;
	Mw = 0.0;
	motorMoment = 0.0;
	brakes.electrodynamic.on = false;
	brakes.distributor->SetOwnPressureLimit(-1.0);
	if (SandDoseAuto)
	{
		SandboxAuto(false, range_t::unit);
	}
}

// the tractive force of a diesel-electric shunting, by the generator's table SST and the shunting controller anPos;
// tmp, the power the generator gives
void physics::Vehicle::DieselElectricShuntForce(double const tmpV, double &tmp)
{
	if (true == lineContactors.IsClosed())
	{
		EngineVoltage = SST[mainCtrlPos].Umax * anPos + SST[mainCtrlPos].Umin * (1.0 - anPos);
		// NOTE: very crude way to approximate power generated at current rpm instead of instant top output
		// NOTE, TODO: doesn't take into account potentially increased revolutions if heating is on, fix it
		tmp = EngineRPMRatio() * (SST[mainCtrlPos].Pmax * anPos) + SST[mainCtrlPos].Pmin * (1.0 - anPos);
		ft = tmp * 1000.0 / (abs(tmpV) + 1.6);
	}
	else
	{
		EngineVoltage = 0;
		ft = 0;
	}
}

// the tractive force of a diesel-electric set by the integrated controller, at the speed tmpV; the generator's
// voltage and current limits too. returns the power the generator gives
double physics::Vehicle::DieselElectricDigitalForce(double const tmpV, double &tempUmax, double &tempImax)
{
	auto eimic_positive = std::max(0.0, eimicReal);
	auto const rpmratio{EngineRPMRatio()};
	tempImax = DElist[MainCtrlPosNo].Imax * eimic_positive;
	tempUmax = DElist[MainCtrlPosNo].Umax * std::min(eimic_positive, rpmratio);
	auto const tempPmax = DElist[MainCtrlPosNo].GenPower * std::min(eimic_positive, rpmratio);
	if (true == lineContactors.IsClosed())
		ft = DieselElectricForce(tmpV, tempPmax, eimic_positive, tempPmax);
	else
		ft = 0; // jak nastawnik na zero, to sila tez zero
	return tempPmax;
}

// the tractive force of a diesel-electric at the speed tmpV: on the straight part of its characteristic under the speed
// Vhyp gives at the power LinePower, at the share Ratio of it, on the hyperbola of the power HyperbolaPower over it
double physics::Vehicle::DieselElectricForce(double const tmpV, double const LinePower, double const Ratio, double const HyperbolaPower) const
{
	if (tmpV < Vhyp * LinePower / DElist[MainCtrlPosNo].GenPower)
	{
		// czy na czesci prostej, czy na hiperboli
		return (Ftmax - (Ftmax - 1000.0 * DElist[MainCtrlPosNo].GenPower / (Vhyp + Vadd)) * (tmpV / Vhyp) / PowerCorRatio) * Ratio; // posratio - bo sila jakos tam sie rozklada
	}
	// na hiperboli
	// 1.107 - wspolczynnik sredniej nadwyzki Ft w symku nad charakterystyka
	return 1000.0 * HyperbolaPower / (tmpV + Vadd) / PowerCorRatio; // tu jest zawarty stosunek mocy
}

// in the shunting mode, the generator's power limited to tmp, the power the engine gives
void physics::Vehicle::DieselElectricShuntPower(double const tmp)
{
	EnginePower = EngineVoltage * Im / 1000.0;
	if (EnginePower > tmp)
	{
		EnginePower = tmp;
		EngineVoltage = EnginePower * 1000.0 / Im;
	}
	if (EnginePower < tmp)
	{
		ft *= EnginePower / tmp;
	}
}

// the generator's current limited to tempImax and its voltage by its characteristic, under tempUmax and the power tmp
void physics::Vehicle::DieselElectricGenerator(double const tmp, double const tempUmax, double const tempImax)
{
	if (abs(Im) > tempImax)
	{ // nie ma nadmiarowego, tylko Imax i zwarcie na pradnicy
		ft = ft / Im * tempImax;
		Im = tempImax;
	}

	if (Im > 0)
	{
		// jak pod obciazeniem
		if (true == Flat)
		{
			// ograniczenie napiecia w pradnicy - plaszczak u gory
			EngineVoltage = 1000.0 * tmp / std::abs(Im);
		}
		else
		{
			auto tempMCP = EIMCtrlType > 0 ? 1 + 99 * std::max(1.0, eimicReal) : mainCtrlPos;
			auto tempMCPN = EIMCtrlType > 0 ? 100 : MainCtrlPosNo;
			// charakterystyka pradnicy obcowzbudnej (elipsa) - twierdzenie Pitagorasa
			EngineVoltage = std::sqrt(std::abs(square(tempUmax) - square(tempUmax * Im / tempImax))) * (tempMCP - 1) + (1.0 - Im / tempImax) * tempUmax * (tempMCPN - tempMCP);
			EngineVoltage /= tempMCPN - 1;
			EngineVoltage = safe_clamp(EngineVoltage, Im * 0.05, 1000.0 * tmp / std::abs(Im));
		}
	}

	if (EngineVoltage > tempUmax || Im == 0)
	{
		// gdy wychodzi za duze napiecie albo przy biegu jalowym (jest cos takiego?)
		EngineVoltage = tempUmax * (converter.IsRunning() ? 1 : 0);
	}

	EnginePower = EngineVoltage * Im / 1000.0;
	// not done for now due to side effects: a power curve drop, ft = lerp(ft, EnginePower / tmp, clamp(tmpV - 1, 0, 1))
	// while tmpV > 1 and EnginePower < tmp
}

// the current of a diesel-electric vehicle's traction motors giving the moment [N m] of one motor
double physics::Vehicle::dieselelectric_motor_current(double const Moment) const
{
	// with MotorParam[scndCtrlPos] do
	if (abs(Moment) > motor_param(scndCtrlPos).fi)
		return nPoweredAxles * abs(abs(Moment) / motor_param(scndCtrlPos).mfi + motor_param(scndCtrlPos).mIsat);
	else
		return nPoweredAxles * sqrt(abs(Moment * motor_param(scndCtrlPos).Isat));
}

// the effort of a diesel-electric vehicle's dynamic brake the driver asks for, 0..1
double physics::Vehicle::dieselelectric_dynamic_brake_demand() const
{
	switch (DEDynamicBrake.source)
	{
	case diesel_electric_dynamic_brake::control::controller:
		return std::clamp(-eimicReal, 0.0, 1.0);
	case diesel_electric_dynamic_brake::control::lever:
		return DynamicBrakeRatio();
	default:
		return 0.0;
	}
}

// the force [N] of a diesel-electric vehicle's dynamic brake at full effort at the speed: the most the motors take
// (the current), above the speed where the resistors' power takes over, the power; under EDBrakeV1 it fades, down to
// nothing at EDBrakeV0. a brake of direct current motors, whose force grows with the speed (the voltage they generate
// into the resistors), fades from 0 to the speed of its whole force; an inverter's only at the stop
double physics::Vehicle::dieselelectric_dynamic_brake_limit() const
{
	auto const &brake{DEDynamicBrake};
	auto limit{brake.max_force};
	if (brake.max_power > 0.0 && std::abs(travelSpeed) > 0.0)
	{
		limit = std::min(limit, brake.max_power / std::abs(travelSpeed));
	}
	if (brake.fade_high > brake.fade_low)
	{
		limit *= std::clamp((Vel - brake.fade_low) / (brake.fade_high - brake.fade_low), 0.0, 1.0);
	}
	else if (Vel < brake.fade_low)
	{
		limit = 0.0;
	}
	return limit;
}

// the dynamic brake of a diesel-electric vehicle, before the drive's force: the effort follows the demand, the force
// is the share of the most at the speed. the motors brake while the engine runs (it excites them, or keeps the
// control of the inverters going), with the direction set, the overload relay closed, no power asked for and the
// wheels rolling; otherwise there's no brake at once
void physics::Vehicle::update_dieselelectric_dynamic_brake(double const dt)
{
	auto &brake{DEDynamicBrake};
	if (auto const nopower{brake.source == diesel_electric_dynamic_brake::control::controller ? eimicReal <= 0.0 : IsMainCtrlNoPowerPos()}; lineBreaker.IsClosed() && DirActive != 0 && false == FuseFlag && false == slippingWheels && nopower)
	{
		brake.level += std::clamp(dieselelectric_dynamic_brake_demand() - brake.level, -brake.rate * dt, brake.rate * dt);
	}
	else
	{
		brake.level = 0.0;
	}
	if (DieselCircuitBrakes())
	{
		// the force comes from the motors of the main circuit, with its step
		return;
	}
	brake.force = brake.level * dieselelectric_dynamic_brake_limit();
	brakes.electrodynamic.on = brake.force > 0.0;
	if (brake.blending)
	{
		// the train brake of the locomotive lets off by the share of the dynamic brake's force (LSt, EStED)
		brakes.distributor->SetED(brake.max_force > 0.0 ? brake.force / brake.max_force : 0.0);
	}
}

// the force of a diesel-electric vehicle's dynamic brake, against the motion, in place of the drive's one: the motors
// work as generators into the resistors, the ammeter shows their current, the main generator gives nothing. near the
// stop no more than what stops the vehicle within the step dt: with no fade (EDBrakeV0 = EDBrakeV1 = 0) the whole force
// would turn round each time the speed crosses zero, and in FTrain it never lets the stop of ComputeMovement() catch it
void physics::Vehicle::apply_dieselelectric_dynamic_brake(double const dt)
{
	auto const force{dt > 0.0 ? std::min(DEDynamicBrake.force, totalMass * std::abs(travelSpeed) / dt) : DEDynamicBrake.force};
	if (travelSpeed > 0.0)
	{
		ft = -force;
	}
	else
	{
		ft = travelSpeed < 0.0 ? force : 0.0;
	}
	Fw = ft / nPoweredAxles;
	Mw = Fw * wheelDiameter / 2.0;
	motorMoment = Mw / Transmision.Ratio;
	Im = dieselelectric_motor_current(motorMoment);
	EngineVoltage = 0.0;
	EnginePower = 0.0;
}

// *************************************************************************************************
// Q: 20160715
// Zmienia parametr do którego dąży sprzęgło
// *************************************************************************************************
bool physics::Vehicle::dizel_EngageSwitch(double state)
{
	if (EngineType == TEngineType::DieselEngine && state <= 1 && state >= 0 && state != diesel.clutchState)
	{
		diesel.clutchState = state;
		return true;
	}
	else
		return false;
}

// *************************************************************************************************
// Q: 20160715
// Zmienia parametr do którego dąży sprzęgło
// *************************************************************************************************
bool physics::Vehicle::dizel_EngageChange(double dt)
{
	double engagespeed = 0;
	bool DEC;

	DEC = false;
	if (diesel.clutchPressure - diesel.clutchState > 0)
		engagespeed = engagedownspeed;
	else
		engagespeed = engageupspeed;
	if (dt > 0.2)
		dt = 0.1;
	if (abs(diesel.clutchPressure - diesel.clutchState) < 0.11)
	{
		if (diesel.clutchPressure != diesel.clutchState)
		{
			DEC = true;
			diesel.clutchPressure = diesel.clutchState;
		}
	}
	else
	{
		diesel.clutchPressure = diesel.clutchPressure + engagespeed * dt * (diesel.clutchState - diesel.clutchPressure);
	}
	return DEC;
}

// *************************************************************************************************
// Q: 20160715
// Automatyczna zmiana biegów gdy prędkość przekroczy widełki
// *************************************************************************************************
bool physics::Vehicle::dizel_AutoGearCheck(void)
{
	auto OK{false};

	auto const VelUp{(motor_param(ScndCtrlActualPos).mfi0 != 0.0 ?
	                      motor_param(ScndCtrlActualPos).mfi0 + (motor_param(ScndCtrlActualPos).mfi - motor_param(ScndCtrlActualPos).mfi0) * std::max(0.0, eimicReal) :
	                      motor_param(ScndCtrlActualPos).mfi)};

	auto const VelDown{(motor_param(ScndCtrlActualPos).fi0 != 0.0 && eimicReal <= 0.0 ? motor_param(ScndCtrlActualPos).fi0 : motor_param(ScndCtrlActualPos).fi)};

	if (motor_param(ScndCtrlActualPos).AutoSwitch && lineBreaker.IsClosed())
	{
		OK = dizel_GearShiftCheck(VelUp, VelDown);
	}

	if (lineBreaker.IsClosed())
	{
		dizel_ClutchCheck();
	}
	return OK;
}

// the automatic gearbox: a gear up over VelUp, down under VelDown, changed once the clutch is out; returns whether it acted
bool physics::Vehicle::dizel_GearShiftCheck(double const VelUp, double const VelDown)
{
	auto OK{false};
	if (RList[mainCtrlPos].Mn == 0 && !torqueConverter.present)
	{
		if (diesel.clutchState > 0)
			dizel_EngageSwitch(0);
		if (IsMainCtrlNoPowerPos() && ScndCtrlActualPos > 0)
			diesel.automaticGearShift = -1;
	}
	else
	{
		OK = dizel_GearShiftRequest(VelUp, VelDown);
	}
	if (diesel.clutchPressure < 0.1 && diesel.automaticGearShift != 0)
	{
		if (diesel.automaticGearShift == 1)
			ScndCtrlActualPos++;
		else
			ScndCtrlActualPos--;
		diesel.automaticGearShift = 0;
		dizel_EngageSwitch(1.0);
		OK = true;
	}
	return OK;
}

// a gear up asked over VelUp, down under VelDown, where the gearbox shifts by itself; returns whether one is
bool physics::Vehicle::dizel_GearShiftRequest(double const VelUp, double const VelDown)
{
	auto OK{false};
	if (motor_param(ScndCtrlActualPos).AutoSwitch && diesel.automaticGearShift == 0) // sprawdz czy zmienic biegi
	{
		if (Vel > VelUp)
		{
			// shift up
			if (ScndCtrlActualPos < scndCtrlPosNo)
			{
				diesel.automaticGearShift = 1;
				OK = true;
			}
		}
		else if (Vel < VelDown && ScndCtrlActualPos > 0)
		{
			// shift down
			diesel.automaticGearShift = -1;
			OK = true;
		}
	}
	return OK;
}

// the pressure in the clutch's cylinder, by the controller's position or the integrated controller
void physics::Vehicle::dizel_ClutchCheck()
{
	if (EIMCtrlType > 0) // sterowanie komputerowe
	{
		dizel_ClutchByIntegratedController();
	}
	else if (diesel.automaticGearShift == 0) // ustaw cisnienie w silowniku sprzegla}
		dizel_ClutchByController();
	else
		dizel_EngageSwitch(0.0);
	if (!(motor_param(ScndCtrlActualPos).mIsat > 0))
		dizel_EngageSwitch(0.0); // wylacz sprzeglo na pozycjach neutralnych
	if (!autoRelayFlag)
		ScndCtrlActualPos = scndCtrlPos;
}

// the clutch by the controller's position: half or fully in, fully over the speed of the full engagement
void physics::Vehicle::dizel_ClutchByController()
{
	switch (RList[mainCtrlPos].Mn)
	{
	case 1:
		dizel_EngageSwitch(0.5);
		break;
	case 2:
		dizel_EngageSwitch(1.0);
		break;
	case 3:
		if (Vel > diesel.fullEngageMinVelocity)
			dizel_EngageSwitch(1.0);
		else
			dizel_EngageSwitch(0.5);
		break;
	case 4:
		if (Vel > diesel.fullEngageMinVelocity)
			dizel_EngageSwitch(1.0);
		else
			dizel_EngageSwitch(0.66);
		break;
	case 5:
		if (Vel > diesel.fullEngageMinVelocity)
			dizel_EngageSwitch(1.0);
		else
			dizel_EngageSwitch(0.35 * (1 + RList[mainCtrlPos].R) * RList[mainCtrlPos].R);
		break;
	default:
		if (torqueConverter.present && torqueConverter.fill > 0.01)
			dizel_EngageSwitch(1.0);
		else
			dizel_EngageSwitch(0.0);
	}
}

// the clutch of the integrated controller: in with the converter filled or the power asked, half in for the retarder
void physics::Vehicle::dizel_ClutchByIntegratedController()
{
	if (diesel.automaticGearShift == 0)
	{
		if ((torqueConverter.present && torqueConverter.fill > 0.01) || eimicReal > 0.005)
			dizel_EngageSwitch(1.0);
		else if (Vel > retarder.engageVelocity && retarder.present && retarder.fill > 0.01)
			dizel_EngageSwitch(0.5);
		else
			dizel_EngageSwitch(0.0);
	}
	else
		dizel_EngageSwitch(0.0);
}

// performs diesel engine startup procedure; potentially clears startup switch; returns: true if the engine can be started, false otherwise
bool physics::Vehicle::dizel_StartupCheck()
{

	auto engineisready{true}; // make initial optimistic presumption, then watch the reality crush it

	// test the fuel pump
	// TODO: add fuel pressure check
	if (false == FuelPump.is_active || (EngineType == TEngineType::DieselEngine && RList[mainCtrlPos].R == 0.0))
	{
		engineisready = false;
		// the startup procedure is done once per starter switch press, whatever the fuel pump control (the manual-only check was dropped)
		diesel.startupRequested = false;
	}
	// test the oil pump
	if (false == OilPump.is_active || OilPump.pressure < OilPump.pressure_minimum)
	{
		engineisready = false;
		if (OilPump.start_type == start_t::manual)
		{
			// with manual pump control startup procedure is done only once per starter switch press
			diesel.startupRequested = false;
		}
	}
	// the safety governor of an engine of DEExcitation tripped: not until the engine has stopped
	if (true == engineOverspeed)
	{
		engineisready = false;
		diesel.startupRequested = false;
	}
	// test the water circuits and water temperature: with its water only too cold the main circuit may start it all the
	// same (DieselElectricMainCircuit::StartsCold())
	auto const &heat{diesel.heat};
	auto const onlyWaterCold{heat.water.is_cold && false == (heat.water.is_hot || heat.water_aux.is_cold || heat.water_aux.is_hot || heat.oil.is_cold || heat.oil.is_hot || heat.engine_is_hot)};
	auto const coldStart{onlyWaterCold && dieselMainCircuit && dieselMainCircuit->StartsCold(heat.temperatura1)};
	if (true == diesel.heat.PA && false == coldStart)
	{
		engineisready = false;
		// TBD, TODO: reset startup procedure depending on pump and heater control mode
		diesel.startupRequested = false;
	}

	return engineisready;
}

// *************************************************************************************************
// Q: 20160715
// Aktualizacja stanu silnika
// *************************************************************************************************
bool physics::Vehicle::dizel_Update(double dt)
{

	WaterPumpCheck(dt);
	WaterHeaterCheck(dt);
	OilPumpCheck(dt);
	FuelPumpCheck(dt);
	if (dieselMainCircuit)
	{
		dieselMainCircuit->UpdateStart(diesel.startupRequested, dt);
	}
	// the engine being started fires once the starter has turned it a while; one stopped meanwhile starts over
	diesel.firingCountdown = (lineBreaker.IsClosed() ? std::max(0.0, diesel.firingCountdown - dt) : 0.0);

	if (true == diesel.startupRequested && true == dizel_StartupCheck())
	{
		diesel.ignitionRequested = true;
	}

	if (true == diesel.ignitionRequested && LastSwitchingTime >= initialCtrlDelay)
	{

		diesel.startupRequested = false;
		diesel.ignitionRequested = false;
		// TODO: split engine and main circuit state indicator in two separate flags
		LastSwitchingTime = 0;
		Timer::subsystem.switching.note(Timer::switching_counter::diesel, this, &TypeName, &Name);
		lineBreaker.Close();
		diesel.spinningUp = true;
		diesel.firingCountdown = diesel.smokeDelay;
		if (false == (dieselGovernor.config.enabled && dieselGovernor.config.crankingRpm > 0.0))
		{
			// without a starter of its own the engine starts at a third of its idling revolutions (those of the first
			// row of DElist; the BR 285, whose circuit sets the revolutions itself, has a starter: CrankingRpm)
			enrot = std::max(enrot,
			                 0.35 * ( // TODO: dac zaleznie od temperatury i baterii
			                            EngineType == TEngineType::DieselEngine ? diesel.minRevolutions : DElist[0].RPM / 60.0));
		}
	}

	// up to the idling revolutions of the drive: those of the main circuit where it sets them, the first row of DElist being
	// empty then
	diesel.spinningUp = diesel.spinningUp && lineBreaker.IsClosed() && enrot < 0.95 * Drive().AiIdleRevolutions(*this);

	if (true == lineBreaker.IsClosed() && false == FuelPump.is_active)
	{
		// knock out the engine if the fuel pump isn't feeding it
		// TBD, TODO: grace period before the engine is starved for fuel and knocked out
		// an engine started on its own stops on its own
		MainSwitch(false, MainSwitchRange());
	}

	bool DU{false};

	if (EngineType == TEngineType::DieselEngine)
	{
		dizel_EngageChange(dt);
		DU = dizel_AutoGearCheck();
		double const fillspeed{2};
		diesel.fill = diesel.fill + fillspeed * dt * (dizel_fillcheck(mainCtrlPos, dt) - diesel.fill);
	}

	dizel_Heat(dt);
	// the protections of the engine of the ST44, with its circuit, and of a circuit which asks for them
	if (HasEngineGuard())
	{
		selectiveEngineGuard();
	}

	return DU;
}

// *************************************************************************************************
// Q: 20160715
// oblicza napelnienie, uzwglednia regulator obrotow
// *************************************************************************************************
double physics::Vehicle::dizel_fillcheck(int mcp, double dt)
{
	auto realfill{0.0};

	if (true == lineBreaker.IsClosed() && MainCtrlPosNo > 0 && true == FuelPump.is_active)
	{

		if (true == diesel.ignitionRequested && LastSwitchingTime >= 0.9 * initialCtrlDelay)
		{
			// wzbogacenie przy rozruchu
			// NOTE: ignition flag is reset before this code is executed
			// TODO: sort this out
			realfill = 1;
		}
		else
		{
			// napelnienie zalezne od mainCtrlPos
			if (EIMCtrlType > 0)
			{
				realfill = dizel_DigitalFill(dt);
			}
			else
			{
				diesel.governorMaxRevolutions = diesel.maxRevolutions;
				realfill = RList[mcp].R;
			}
		}
		if (diesel.cutoffRevolutions > 0)
		{
			realfill = dizel_GovernorFill(mcp, realfill);
		}
	}

	return std::clamp(realfill, 0.0, 1.0);
}

// the fill set by the integrated controller, and the idle and top revolutions the governor keeps to
double physics::Vehicle::dizel_DigitalFill(double dt)
{
	double realfill;
		realfill = std::max(0.0, std::min(eimicReal, 1 - motor_param(ScndCtrlActualPos).Isat));
		if (eimicReal > 0.005 && !torqueConverter.lockedUp)
		{
			diesel.governorMinRevolutions = std::min(diesel.governorMinRevolutions + 2.5 * dt, diesel.hydraulicMinRevolutions + eimicReal * diesel.hydraulicMinRevolutionsFactor);
		}
		else
		{
			if (Vel < retarder.engageVelocity && retarder.present && retarder.fill > 0.01)
				diesel.governorMinRevolutions = std::min(diesel.governorMinRevolutions + 5.0 * dt, diesel.retarderRevolutions);
			else
				diesel.governorMinRevolutions = diesel.minRevolutions;
		}
		if (!diesel.speedMaxRevolutionsTable.empty() && !torqueConverter.lockedUp)
		{
			diesel.governorMaxRevolutions = std::min(std::min(diesel.governorMaxRevolutions, enrot) + diesel.governorAcceleration * dt, TableInterpolation(diesel.speedMaxRevolutionsTable, Vel));
		}
		else
		{
			diesel.governorMaxRevolutions = diesel.maxRevolutions;
		}
	return realfill;
}

// the fill cut off over the revolutions the governor allows at the controller's position, or full under the idle ones
double physics::Vehicle::dizel_GovernorFill(int const mcp, double realfill) const
{
	auto nreg{0.0};
	if (EIMCtrlType > 0)
		nreg = eimicReal > 0.005 ? diesel.governorMaxRevolutions : diesel.minRevolutions;
	else
		nreg = dizel_GovernorRevolutions(mcp, realfill);
	if (enrot > nreg) // nad predkoscia regulatora zeruj dawke
		realfill = 0;
	if (enrot < diesel.governorMinRevolutions && RList[mcp].R > 0.001) // jesli ponizej biegu jalowego i niezerowa dawka, to dawaj pelna
		realfill = 1;
	return realfill;
}

// the revolutions the governor allows at the controller's position, the gearbox and the speed; the fill cut off at
// a position the governor doesn't know
double physics::Vehicle::dizel_GovernorRevolutions(int const mcp, double &realfill) const
{
	auto nreg{0.0};
	switch (RList[mainCtrlPos].Mn)
	{
	case 0:
	case 1:
		nreg = diesel.minRevolutions;
		break;
	case 2:
		if (diesel.automaticGearShift == 0 && true /*(!torqueConverter.present) || (diesel.clutchPressure>diesel.fill)*/)
			nreg = diesel.governorMaxRevolutions;
		else
			nreg = diesel.minRevolutions;
		break;
	case 3:
		if (diesel.automaticGearShift == 0 && Vel > diesel.fullEngageMinVelocity)
			nreg = diesel.governorMaxRevolutions;
		else
			nreg = diesel.minRevolutions;
		break;
	case 4:
		if (diesel.automaticGearShift == 0 && Vel > diesel.fullEngageMinVelocity)
			nreg = diesel.maxRevolutions;
		else
			nreg = diesel.minRevolutions * 0.75 + diesel.governorMaxRevolutions * 0.25;
		break;
	case 5:
		if (Vel > diesel.fullEngageMinVelocity)
			nreg = diesel.governorMaxRevolutions;
		else
			nreg = diesel.minRevolutions + 0.8 * (diesel.governorMaxRevolutions - diesel.minRevolutions) * RList[mcp].R;
		break;
	default:
		realfill = 0; // sluczaj
		break;
	}
	return nreg;
}

namespace
{

// the moment of the engine and those its clutches hold, as dizel_Momentum() works them out
struct ClutchMoments
{
	double engine{0.0}; // of the engine, less what it takes to turn it
	double clutch{0.0}; // the main clutch (the gearbox)
	double lockup{0.0}; // the lockup clutch of the torque converter
	double hydro{0.0}; // the torque converter gives
};

// the moment of the engine at its revolutions and fill, by its table or the approximation without one
double engineMoment(DieselEngine &diesel, double const enrot, double const fill)
{
	if (diesel.momentTable.size() > 1)
	{
		return TableInterpolation(diesel.momentTable, enrot) * fill - diesel.standingMoment;
	}
	return (diesel.maxMoment - (diesel.maxMoment - diesel.maxRevolutionsMoment) * square((enrot - diesel.maxMomentRevolutions) / (diesel.maxMomentRevolutions - diesel.maxRevolutions))) * fill - diesel.standingMoment;
}

// the clutches slip: the moment they pass on to the gearbox, and the revolutions of the engine after the step
double slippingMoment(DieselEngine &diesel, TorqueConverter &torqueConverter, double &enrot, ClutchMoments const &moments, double const n, double const dt)
{
	double enMoment = 0;
	double gearMoment = 0;
	diesel.clutchSlip = enrot - diesel.previousRevolutions;

	if (moments.clutch > moments.lockup)
	{
		if (moments.clutch > moments.lockup + abs(moments.hydro))
		{
			torqueConverter.revolutionsOut = n;
			gearMoment = moments.lockup + abs(moments.hydro) * sign(diesel.clutchSlip);
			enMoment = moments.engine - (moments.lockup + abs(torqueConverter.torqueIn)) * sign(diesel.clutchSlip);
		}
		else
		{
			torqueConverter.revolutionsOut = enrot - (n - enrot) * (moments.clutch - moments.lockup) / moments.hydro; // slizganie proporcjonalne, zeby przetwornik nadrabial
			gearMoment = moments.clutch * sign(diesel.clutchSlip);
			enMoment = moments.engine - gearMoment;
		}
	}
	else
	{
		torqueConverter.revolutionsOut = enrot;
		gearMoment = moments.clutch*sign(diesel.clutchSlip);
		enMoment = moments.engine - gearMoment;
	}
	double const eps = enMoment / diesel.shaftInertia;
	double newn = enrot + eps * dt;
	if ((newn - n) * (enrot - diesel.previousRevolutions) < 0 && moments.clutch > 0.1) // przejscie przez zero - slizgalo sie i przestało
		newn = n;
	if (newn * enrot <= 0 && eps * enrot < 0) // przejscie przez zero obrotow
		newn = 0;
	enrot = newn;
	return gearMoment;
}

// the clutches hold: the whole moment goes on to the gearbox, the engine follows it as far as the clutches make it
double heldMoment(DieselEngine &diesel, TorqueConverter const &torqueConverter, double &enrot, ClutchMoments const &moments, double const n, double const dt)
{
	diesel.clutchSlip = 0;
	double const enrot_min = enrot - (std::min(moments.clutch, moments.lockup + abs(torqueConverter.torqueIn)) - moments.engine) / diesel.shaftInertia * dt;
	double const enrot_max = enrot + (std::min(moments.clutch, moments.lockup + abs(torqueConverter.torqueIn)) + moments.engine) / diesel.shaftInertia * dt;
	enrot = safe_clamp(n, enrot_min, enrot_max);
	return moments.engine;
}

// the moment the clutches pass on to the gearbox, and the revolutions of the engine after the step
double clutchedMoment(DieselEngine &diesel, TorqueConverter &torqueConverter, double &enrot, ClutchMoments const &moments, double const n, double const dt)
{
	// sprawdzanie dociskow poszczegolnych sprzegiel
	if (abs(moments.engine) > std::min(moments.clutch, moments.lockup + abs(torqueConverter.torqueIn)) || abs(diesel.previousRevolutions - enrot) > 0.1) // slizga sie z powodu roznic predkosci albo przekroczenia momentu
	{
		return slippingMoment(diesel, torqueConverter, enrot, moments, n, dt);
	}
	// nie slizga sie (jeszcze)
	return heldMoment(diesel, torqueConverter, enrot, moments, n, dt);
}

// the specific heat of the cooling water in dizel_Heat()
constexpr double Cw{4.189};
constexpr int kurek07{1}; // unknown/unimplemented device TBD, TODO: identify and implement?

// what the water circuits of the cooling take of the vehicle in a step of dizel_Heat()
struct CoolingStep
{
	double dt{0.0};
	double rpm{0.0}; // of the engine
	double velocity{0.0}; // of the vehicle [km/h]
	bool fansPowered{false}; // the line breaker closed and the battery up: the fans may run
};

// the fluids too cold or too hot for the engine, each with the hysteresis of its thermostat, and the malfunction flag
void updateTemperatureFlags(EngineHeat &heat, bool const lineBreakerClosed)
{
	heat.water.is_cold = heat.water.config.temp_min > 0 && heat.temperatura1 < heat.water.config.temp_min - (lineBreakerClosed ? 5 : 0);
	heat.water.is_hot = heat.water.config.temp_max > 0 && heat.temperatura1 > heat.water.config.temp_max - (heat.water.is_hot ? 8 : 0);
	heat.water_aux.is_cold = heat.water_aux.config.temp_min > 0 && heat.temperatura2 < heat.water_aux.config.temp_min - (lineBreakerClosed ? 5 : 0);
	heat.water_aux.is_hot = heat.water_aux.config.temp_max > 0 && heat.temperatura2 > heat.water_aux.config.temp_max - (heat.water_aux.is_hot ? 8 : 0);
	heat.oil.is_cold = heat.oil.config.temp_min > 0 && heat.To < heat.oil.config.temp_min - (lineBreakerClosed ? 5 : 0);
	heat.oil.is_hot = heat.oil.config.temp_max > 0 && heat.To > heat.oil.config.temp_max - (heat.oil.is_hot ? 8 : 0);
	// engine overheat check
	heat.engine_is_hot = heat.engine_max_temp > 0 && heat.Ts > heat.engine_max_temp - (heat.engine_is_hot ? 8 : 0);

	auto const PT = false == heat.water.is_cold && false == heat.water.is_hot && false == heat.water_aux.is_cold && false == heat.water_aux.is_hot &&
	                false == heat.oil.is_cold && false == heat.oil.is_hot && false == heat.engine_is_hot /* && ( false == awaria_termostatow ) */
	    /* || PTp */;
	auto const PPT = false == PT /* && ( false == PPTp ) */;
	heat.PA = /* ( ( !zamkniecie or niedomkniecie ) and !WBD ) || */ PPT /* || nurnik || ( woda < 7 ) */;
}

// the auxiliary water circuit: its fan and shutters, the heat it takes from the oil and gives off
void auxiliaryWaterCircuit(EngineHeat &heat, CoolingStep const &step, double const gw2, bool const circuitsLinked)
{
	// auxiliary water circuit setup
	heat.water_aux.is_warm = true == heat.cooling ||
	                         (step.fansPowered && heat.water_aux.config.temp_cooling > 0 && heat.temperatura2 > heat.water_aux.config.temp_cooling - (heat.water_aux.is_warm ? heat.water_aux.cooling_hysteresis() : 0.f));
	auto const PTC2{(heat.water_aux.is_warm /*or PTC2p*/ ? 1 : 0)};
	heat.rpmwz2 = static_cast<float>(PTC2 * (heat.fan_speed >= 0 ? step.rpm * heat.fan_speed : heat.fan_speed * -1));
	heat.zaluzje2 = heat.water_aux.config.shutters ? PTC2 == 1 : true; // no shutters is an equivalent to having them open
	auto const zaluzje2{(heat.zaluzje2 ? 1 : 0)};
	// auxiliary water circuit heat transfer values
	auto const kf2{kurek07 * (heat.kw * (0.3 + 0.7 * zaluzje2) * heat.rpmw2 + heat.kv * (0.3 + 0.7 * zaluzje2) * step.velocity / 3.6) + 2};
	auto const dTs2{heat.kfo2 * (heat.To - heat.Tsr2) / (gw2 * Cw)};
	// przy otwartym kurku B ma³y obieg jest dogrzewany przez du¿y - stosujemy przy korzystaniu z podgrzewacza oraz w zimie
	auto const Qch2{-kf2 * (heat.Tsr2 - heat.Te) + 80 * (true == circuitsLinked ? 1 : 0) * (heat.Twy - heat.Tsr2)};
	auto const dTch2{Qch2 / (gw2 * Cw)};
	// auxiliary water circuit heat transfers finalization
	// NOTE: since primary circuit doesn't read data from the auxiliary one, we can pretty safely finalize auxiliary updates before touching the primary circuit
	auto const Twe2{heat.Twy2 + dTch2 * step.dt};
	heat.Twy2 = static_cast<float>(Twe2 + dTs2 * step.dt);
	heat.Tsr2 = static_cast<float>(0.5 * (heat.Twy2 + Twe2));
	heat.temperatura2 = heat.Twy2;
}

// the primary water circuit: its flow, its fan and shutters, the heat it takes from the engine and gives off
void primaryWaterCircuit(EngineHeat &heat, CoolingStep const &step, double const gw, int const Qp)
{
	// primary water circuit setup
	heat.water.is_flowing = heat.water.config.temp_flow < 0 || heat.temperatura1 > heat.water.config.temp_flow - (heat.water.is_flowing ? 5 : 0);
	auto const obieg{(heat.water.is_flowing ? 1 : 0)};
	heat.water.is_warm =
	    true == heat.cooling || (step.fansPowered && heat.water.config.temp_cooling > 0 && heat.temperatura1 > heat.water.config.temp_cooling - (heat.water.is_warm ? heat.water.cooling_hysteresis() : 0.f));
	auto const PTC1{(heat.water.is_warm /*or PTC1p*/ ? 1 : 0)};
	heat.rpmwz = static_cast<float>(PTC1 * (heat.fan_speed >= 0 ? step.rpm * heat.fan_speed : heat.fan_speed * -1));
	heat.zaluzje1 = heat.water.config.shutters ? PTC1 == 1 : true; // no shutters is an equivalent to having them open
	auto const zaluzje1{(heat.zaluzje1 ? 1 : 0)};
	// primary water circuit heat transfer values
	auto const kf{obieg * kurek07 * (heat.kw * (0.3 + 0.7 * zaluzje1) * heat.rpmw + heat.kv * (0.3 + 0.7 * zaluzje1) * step.velocity / 3.6 + 3) + 2};
	auto const dTs{(heat.auxiliary_water_circuit ? heat.kfs * (heat.Ts - heat.Tsr) / (gw * Cw) :
	                                               (heat.kfs * (heat.Ts - heat.Tsr) + heat.kfo2 * (heat.To - heat.Tsr)) / (gw * Cw))};
	auto const Qch{-kf * (heat.Tsr - heat.Te) + Qp};
	auto const dTch{Qch / (gw * Cw)};
	// primary water circuit heat transfers finalization
	auto const Twe{heat.Twy + dTch * step.dt};
	heat.Twy = static_cast<float>(Twe + dTs * step.dt);
	heat.Tsr = static_cast<float>(0.5 * (heat.Twy + Twe));
	heat.temperatura1 = heat.Twy;
}

// CoolingFanStages=4: one fan blowing through the radiators of both circuits, its blades set by the two thermostats to
// four angles: none warm, no flow; the primary circuit warm (TCH1), angle I, 44 700 m3/h; the auxiliary one (TCH2),
// angle II, 55 000 m3/h; both, angle III, 99 700 m3/h (S. Węclewski, "Lokomotywy spalinowe serii SM31", p. 38)
constexpr double fanSharePrimary{44700.0 / 99700.0};
constexpr double fanShareAuxiliary{55000.0 / 99700.0};

void singleCoolingFan(EngineHeat &heat, CoolingStep const &step)
{
	auto const primary{heat.water.is_warm};
	auto const auxiliary{heat.auxiliary_water_circuit && heat.water_aux.is_warm};
	auto share{0.0};
	if (primary && auxiliary)
	{
		share = 1.0;
	}
	else if (primary)
	{
		share = heat.auxiliary_water_circuit ? fanSharePrimary : 1.0;
	}
	else if (auxiliary)
	{
		share = fanShareAuxiliary;
	}
	auto const full{heat.fan_speed >= 0 ? step.rpm * heat.fan_speed : heat.fan_speed * -1};
	heat.rpmwz = static_cast<float>(share * full);
	heat.rpmwz2 = heat.rpmwz;
}

} // namespace

// *************************************************************************************************
// Q: 20160715
// Oblicza moment siły wytwarzany przez silnik spalinowy
// *************************************************************************************************
double physics::Vehicle::dizel_Momentum(double Fill, double n, double dt)
{ // liczy moment sily wytwarzany przez silnik spalinowy}
	double Moment = 0;
	double gearMoment = 0;
	double friction = 0;
	double TorqueH = 0;
	double TorqueL = 0;
	double TorqueC = 0;
	n = n * CabActive;
	if (motor_param(ScndCtrlActualPos).mIsat < 0.001 || DirActive == 0)
		n = enrot;
	friction = diesel.clutchFriction;
	torqueConverter.revolutionsIn = enrot; // wal wejsciowy przetwornika momentu
	torqueConverter.revolutionsOut = diesel.previousRevolutions; // wal wyjsciowy przetwornika momentu

	if (enrot > 0)
	{
		Moment = engineMoment(diesel, enrot, Fill);
		motorMoment = Moment;
		diesel.fuelConsumptionActual = diesel.fuelConsumption * enrot * Fill;
		diesel.fuelConsumedTotal += diesel.fuelConsumptionActual * dt / 3600.0;
		if (retarder.present && retarder.placement == 2)
			Moment -= dizel_MomentumRetarder(enrot, dt);
	}
	else
	{
		Moment = -diesel.standingMoment;
	}
	if (enrot < diesel.minRevolutions / 10.0 && eAngleValue < 0.5 * std::numbers::pi)
	{
		// wstrzymywanie przy malych obrotach
		Moment -= diesel.standingMoment;
	}
	if (true == diesel.spinningUp)
		Moment += diesel.standingMoment / (0.3 + std::max(0.0, enrot / diesel.minRevolutions)); // rozrusznik

	diesel.torque = Moment;

	hydro_TCFillCheck(dt);

	// obliczanie momentow poszczegolnych sprzegiel
	// sprzeglo glowne (skrzynia biegow)
	TorqueC = diesel.clutchMaxForce * diesel.clutchPressure * diesel.clutchDiameter * friction;

	if (torqueConverter.present) // jesli hydro
	{
		hydro_TCTorque();
		TorqueH = torqueConverter.torqueOut;
		TorqueL = torqueConverter.lockupTorque * torqueConverter.lockupRate;
	}
	else
	{
		TorqueH = 0; // brak przetwornika oznacza brak momentu
		TorqueL = 1 + TorqueC * 2; // zabezpieczenie, polaczenie trwale
	}

	ClutchMoments const moments{Moment, TorqueC, TorqueL, TorqueH};
	gearMoment = clutchedMoment(diesel, torqueConverter, enrot, moments, n, dt);
	if (retarder.present && retarder.placement == 1)
		gearMoment -= dizel_MomentumRetarder(torqueConverter.revolutionsOut, dt);

	if (enrot <= 0 && false == diesel.spinningUp)
	{
		// an engine stalling stops those started together with it, once. one already stopped, from its own switch or
		// another vehicle's, or not started at all, has nothing to stop: it stays quiet, rather than stop every frame
		// the engines started on their own or from the separate switches (eu07/maszyna#80)
		if (true == lineBreaker.IsClosed())
		{
			MainSwitch(false, MainSwitchRange());
		}
		enrot = 0;
	}

	diesel.previousRevolutions = n; // obecna predkosc katowa na potrzeby kolejnej klatki

	return gearMoment;
}

// the torque converter filled and emptied, and its lockup clutch engaged and released, by the power and the speed
void physics::Vehicle::hydro_TCFillCheck(double dt)
{
	if (torqueConverter.present) // jesli przetwornik momentu
	{
		// napelnianie przetwornika
		bool IsPower = EIMCtrlType > 0 ? eimicReal > 0.005 : MainCtrlPowerPos() > 0;
		if (IsPower && lineBreaker.IsClosed() && enrot > diesel.minRevolutions * 0.9)
			torqueConverter.fill += torqueConverter.fillRateIncrease * dt;
		// oproznianie przetwornika
		if ((!IsPower && Vel < diesel.converterReleaseVelocity) || !lineBreaker.IsClosed() || enrot < diesel.minRevolutions * 0.8)
			torqueConverter.fill -= torqueConverter.fillRateDecrease * dt;
		// obcinanie zakresu
		torqueConverter.fill = std::clamp(torqueConverter.fill, 0.0, 1.0);

		// blokowanie sprzegla blokującego
		if (Vel > torqueConverter.lockupSpeed && lineBreaker.IsClosed() && enrot > 0.9 * diesel.minRevolutions && IsPower)
		{
			torqueConverter.lockedUp = true;
			torqueConverter.lockupRate += torqueConverter.fillRateIncrease * dt;
		}
		// luzowanie sprzegla blokujacego
		if (Vel < (IsPower ? torqueConverter.lockupSpeed : torqueConverter.unlockSpeed) || !lineBreaker.IsClosed() || enrot < 0.8 * diesel.minRevolutions)
		{
			torqueConverter.lockedUp = false;
			torqueConverter.lockupRate -= torqueConverter.fillRateDecrease * dt;
		}
		// obcinanie zakresu
		torqueConverter.lockupRate = std::clamp(torqueConverter.lockupRate, 0.0, 1.0);
	}
	else
	{
		torqueConverter.fill = 0.0;
		torqueConverter.lockupRate = 0.0;
	}
}

// the torque converter's moments on its input and output shafts, by their revolutions and its fill
void physics::Vehicle::hydro_TCTorque()
{
	double HydroTorque = 0;
	HydroTorque += torqueConverter.revolutionsIn * torqueConverter.revolutionsIn * torqueConverter.torqueInIn;
	HydroTorque += (torqueConverter.revolutionsIn - torqueConverter.revolutionsOut) * torqueConverter.torqueInOut;
	HydroTorque += torqueConverter.revolutionsOut * torqueConverter.revolutionsOut * torqueConverter.torqueOutOut;
	double nOut2In = torqueConverter.revolutionsOut / std::max(0.01, torqueConverter.revolutionsIn);
	if (torqueConverter.table.size() > 1)
	{
		torqueConverter.torqueRatio = TableInterpolation(torqueConverter.table, nOut2In);
		torqueConverter.torqueOut = HydroTorque * torqueConverter.fill * torqueConverter.torqueRatio;
		torqueConverter.torqueIn = HydroTorque * torqueConverter.fill * std::min(1.0, torqueConverter.torqueRatio);
	}
	else
	{
		if (nOut2In < torqueConverter.couplingPoint)
		{
			torqueConverter.torqueRatio = 1 + (torqueConverter.maxTorqueRatio - 1) * square(1 - nOut2In / torqueConverter.couplingPoint);
			torqueConverter.torqueIn = HydroTorque * torqueConverter.fill;
			torqueConverter.torqueOut = HydroTorque * torqueConverter.fill * torqueConverter.torqueRatio;
		}
		else
		{
			torqueConverter.torqueRatio = (1 - nOut2In) / (1 - torqueConverter.couplingPoint);
			torqueConverter.torqueIn = HydroTorque * torqueConverter.fill * torqueConverter.torqueRatio;
			torqueConverter.torqueOut = HydroTorque * torqueConverter.fill * torqueConverter.torqueRatio;
		}
	}
}

double physics::Vehicle::dizel_MomentumRetarder(double n, double dt)
{
	double RetarderRequest = lineBreaker.IsClosed() ? std::max(0.0, -eimicReal) : 0;
	if (retarder.withIndividual)
		RetarderRequest = LocalBrakeRatio();
	if (Vel < retarder.minVelocity)
		RetarderRequest = 0;
	if (retarder.placement == 2 && enrot < diesel.minRevolutions)
	{
		RetarderRequest = 0;
	}

	retarder.clutchActive = !retarder.hasClutch || RetarderRequest > 0;
	if (!retarder.hasClutch || (retarder.clutchActive && retarder.clutchSpeed == 0))
	{
		retarder.revolutions = n * 60;
	}
	else if (retarder.clutchActive)
	{
		retarder.revolutions = sign(n) * std::min(std::abs(retarder.revolutions + retarder.clutchSpeed * dt), std::abs(n * 60));
	}
	else
	{
		retarder.revolutions = 0;
	}
	n = retarder.revolutions / 60.f;

	if (retarder.fill < RetarderRequest) // gdy zadane hamowanie
	{
		retarder.fill = std::min(retarder.fill + retarder.fillRateIncrease * dt, RetarderRequest);
	}
	else
	{
		retarder.fill = std::max(retarder.fill - retarder.fillRateDecrease * dt, RetarderRequest);
	}

	double Moment = retarder.maxTorque;
	if (double pwr = Moment * std::abs(n) * std::numbers::pi * 2 * 0.001; pwr > retarder.maxPower)
		Moment = Moment * retarder.maxPower / pwr;
	double moment_in = n * n * retarder.torqueInIn;
	Moment = std::min(moment_in, Moment * retarder.fill);

	retarder.torque = Moment;

	return Moment;
}

// sets component temperatures to specified value
void physics::Vehicle::dizel_HeatSet(float const Value)
{

	// TODO: don't include ambient temperature, pull it from environment data instead
	diesel.heat.Te = Value;
	diesel.heat.Ts = Value;
	diesel.heat.To = Value;
	diesel.heat.Tsr = Value;
	diesel.heat.Twy = Value;
	diesel.heat.Tsr2 = Value;
	diesel.heat.Twy2 = Value;
	diesel.heat.temperatura1 = Value;
	diesel.heat.temperatura2 = Value;
	dieselCooling.Set(Value);
	if (auto *const own{dieselMainCircuit ? dieselMainCircuit->OwnCooling() : nullptr})
	{
		own->Set(Value);
	}
}

// calculates diesel engine temperature and heat transfers
// adapted from scripts written by adamst
// NOTE: originally executed twice per second
// the fuel the running engine burns [kg/s]: FuelSFC of the power it gives, times Powerfactor, and FuelIdle besides. the
// heat model scales the power by the size of its cooling (powerfactor, NominalCoolingPower), the fuel itself doesn't
double physics::Vehicle::DieselFuelRate(double const Powerfactor) const
{
	auto const engineon{(lineBreaker.IsClosed() ? 1 : 0)};
	return engineon * (diesel.specificFuelConsumption / 1000.0 * Powerfactor * EnginePower + diesel.idleFuelConsumption) / 3600;
}

// the fuel of a diesel-electric, by the power its generator gives (DieselFuelRate()), into the counters of the diesel
// engine [l/h], [l]
void physics::Vehicle::DieselElectricFuel(double const dt)
{
	// with DieselTorqueModel the engine's own power is known: FuelSFC of it, FuelIdle the least it burns running
	auto rate{(dieselGovernor.IsEngaged() && lineBreaker.IsClosed() ?
	               std::max(diesel.specificFuelConsumption / 1000.0 * dieselGovernor.ShaftPower(), diesel.idleFuelConsumption) / 3600.0 :
	               DieselFuelRate(1.0)) /
	          DieselEngine::fuelDensity};
	if (dieselGovernor.HasFuelMap() && dieselGovernor.IsEngaged() && lineBreaker.IsClosed())
	{
		// by the map of the engine (DieselPartLoad:), at its rack and revolutions
		rate = dieselGovernor.FuelRate(dieselGovernor.Rack(), 60.0 * enrot) / 3600.0 / DieselEngine::fuelDensity;
	}
	diesel.fuelConsumptionActual = rate * 3600.0;
	diesel.fuelConsumedTotal += rate * dt;
}

void physics::Vehicle::dizel_Heat(double const dt)
{
	if (auto *const cooling{coolingInUse()}; cooling != nullptr)
	{
		// CoolingModel=HeatBalance, or the cooling of the circuit's own type: the temperatures by the heat balance of the
		// engine and its two circuits
		heatBalanceCooling(*cooling, dt);
		updateTemperatureFlags(diesel.heat, lineBreaker.IsClosed());
		return;
	}

	auto const qs{44700.0};
	auto const Cs{11000.0};
	auto const Co{1.885};
	auto const gwmin{400.0};
	auto const gwmax{4000.0};
	auto const gwmin2{400.0};
	auto const gwmax2{4000.0};

	diesel.heat.Te = Global.AirTemperature;

	auto const engineon{(lineBreaker.IsClosed() ? 1 : 0)};
	auto const engineoff{(lineBreaker.IsClosed() ? 0 : 1)};
	auto const rpm{enrot * 60};
	// TODO: calculate this once and cache for further use, instead of doing it repeatedly all over the place
	auto const revolutionsfactor{EngineRPMRatio()};
	auto const waterpump{WaterPump.is_active ? 1 : 0};

	auto const gw = engineon * std::lerp(gwmin, gwmax, revolutionsfactor) + waterpump * 1000 + engineoff * 200;
	auto const gw2 = engineon * std::lerp(gwmin2, gwmax2, revolutionsfactor) + waterpump * 1000 + engineoff * 200;
	auto const gwO = std::lerp(gwmin, gwmax, revolutionsfactor);

	updateTemperatureFlags(diesel.heat, lineBreaker.IsClosed());

	// engine heat transfers
	auto const Ge{DieselFuelRate(diesel.heat.powerfactor)};
	// TODO: replace fixed heating power cost with more accurate calculation
	auto const obciazenie{engineon * (diesel.heat.powerfactor * EnginePower / 950 + (trainHeating.IsOn() ? trainHeating.config.power : 0) + 70)};
	auto const Qd{qs * Ge - obciazenie};
	// silnik oddaje czesc ciepla do wody chlodzacej, a takze pewna niewielka czesc do otoczenia, modyfikowane przez okienko
	auto const Qs{(Qd - diesel.heat.kfs * (diesel.heat.Ts - diesel.heat.Tsr) - diesel.heat.kfe * /* ( 0.3 + 0.7 * ( diesel.heat.okienko ? 1 : 0 ) ) * */ (diesel.heat.Ts - diesel.heat.Te))};
	auto const dTss{Qs / Cs};
	diesel.heat.Ts += static_cast<float>(dTss * dt);

	// oil heat transfers
	// olej oddaje cieplo do wody gdy krazy przez wymiennik ciepla == wlaczona pompka lub silnik
	auto const dTo{(diesel.heat.auxiliary_water_circuit ? (diesel.heat.kfo * (diesel.heat.Ts - diesel.heat.To) - diesel.heat.kfo2 * (diesel.heat.To - diesel.heat.Tsr2)) / (gwO * Co) :
	                                                     (diesel.heat.kfo * (diesel.heat.Ts - diesel.heat.To) - diesel.heat.kfo2 * (diesel.heat.To - diesel.heat.Tsr)) / (gwO * Co))};
	diesel.heat.To += static_cast<float>(dTo * dt);

	// heater
	/*
	    if( typ == "SP45" )
	        Qp = (float)( podgrzewacz and ( true == WaterPump.is_active ) and ( Twy < 55 ) and ( Twy2 < 55 ) ) * 1000;
	    else
	*/
	auto const Qp = (true == WaterHeater.is_active && true == WaterPump.is_active && diesel.heat.Twy < 60 && diesel.heat.Twy2 < 60 ? 1 : 0) * 1000;

	CoolingStep const step{dt, rpm, Vel, true == lineBreaker.IsClosed() && lowVoltage.BatteryVoltage() > 0.75 * lowVoltage.config.nominalBatteryVoltage /* && !bezpompy && !awaria_chlodzenia && !WS10 */};
	if (true == diesel.heat.auxiliary_water_circuit)
	{
		auxiliaryWaterCircuit(diesel.heat, step, gw2, waterCircuitsLink);
	}
	primaryWaterCircuit(diesel.heat, step, gw, Qp);
	if (diesel.heat.fan_stages == 4)
	{
		singleCoolingFan(diesel.heat, step);
	}
	/*
	    fuelConsumed = fuelConsumed + ( Ge * 0.5 );

	    while( fuelConsumed >= 0.83 ) {
	        fuelConsumed = fuelConsumed - 0.83;
	        fuelQueue.DestroyProductMatching( null, 1 );
	    }

	    if( engineon )
	        temp_turbo = temp_turbo + 0.3 * ( t_pozycja );
	    if( t_pozycja == 0 and cisnienie > 0.04 )
	        temp_turbo = temp_turbo - 1;

	    if( temp_turbo > 400 )
	        temp_turbo = 400;
	    if( temp_turbo < 0 )
	        temp_turbo = 0;

	    if( temp_turbo > 50 and cisnienie < 0.05 )
	        timer_turbo = timer_turbo + 1;

	    if( temp_turbo == 0 )
	        timer_turbo = 0;

	    if( timer_turbo > 360 ) {
	        awaria_turbo = true;
	        timer_turbo = 400;
	    }

	    if( Ts < 50 )
	        p_odpal = 3;
	    if( Ts > 49 and Ts < 76 )
	        p_odpal = 4;
	    if( Ts > 75 )
	        p_odpal = 7;

	    stukanie = stukanie or awaria_oleju;

	    if( awaria_oleju == true and ilosc_oleju > 0 ) {
	        ilosc_oleju = ilosc_oleju - ( 0.002 * rpm / 1500 );
	    }
	    if( awaria_oleju == true and cisnienie < 0.06 )
	        damage = 1;
	*/
}
