/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/sp32/maincircuit.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <iterator>

#include "physics/components/dieselgovernor.h"
#include "physics/components/fizvalues.h"
#include "physics/vehicletypes.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"

namespace
{

using physics::fiz::ReadNotNegative;
using physics::fiz::ReadPositive;
using physics::fiz::ReadShare;
using physics::sp32::DieselElectricCircuit;
using physics::sp32::MotorGroups;
using physics::sp32::RectifiedAlternator;

// Alternator: the main generator as an alternator with a rectifier (rectifiedalternator.h)
void readAlternator(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.alternator.config};
	config.enabled = true;
	ReadPositive(config.ratedSpeed, "RatedSpeed", line);
	ReadPositive(config.gearRatio, "GearRatio", line);
	ReadNotNegative(config.maxVoltage, "MaxVoltage", line);
	// 0 would take the whole power of the engine for no current
	ReadShare(config.efficiency, "Efficiency", line, false);
	if (config.efficiency <= 0.0)
	{
		WriteLog("Alternator: Efficiency has to be over 0, 1 taken");
		config.efficiency = 1.0;
	}
}

// TractionMotor: a traction motor by its own curve (physics/components/seriesmotor.h)
void readTractionMotor(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.motor.config};
	ReadPositive(config.fluxSaturation, "FluxSat", line);
	ReadPositive(config.fluxKnee, "FluxKnee", line);
	ReadNotNegative(config.fluxSlope, "FluxSlope", line);
	// 1 or more would take the whole field away, and the flux the losses go by with it
	ReadShare(config.armatureReaction, "ArmatureReaction", line, true);
	ReadPositive(config.resistance, "Resistance", line);
	extract_value(config.resistanceTemperature, "ResistanceTemp", line, "");
	ReadShare(config.fieldShare, "FieldResShare", line, false);
	ReadNotNegative(config.brushDrop, "BrushDrop", line);
	ReadNotNegative(config.idleLoss, "IdleLoss", line);
	ReadShare(config.ironLossShare, "IronLossShare", line, false);
	ReadNotNegative(config.loadLoss, "LoadLoss", line);
	ReadPositive(config.ratedSpeed, "RatedSpeed", line);
	ReadPositive(config.ratedCurrent, "RatedCurrent", line);
	ReadPositive(config.inductance, "Inductance", line);
	ReadPositive(config.temperatureRise, "TempRise", line);
	ReadPositive(config.thermalTime, "ThermalTime", line);
}

// MotorGroups: the traction motors in groups on the rectifier (motorgroups.h)
void readMotorGroups(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.groups.config};
	extract_value(config.groups, "Groups", line, "");
	extract_value(config.inSeries, "InSeries", line, "");
	ReadNotNegative(config.overcurrent, "Overcurrent", line);
	ReadNotNegative(config.slipVoltage, "SlipVoltage", line);
	// the share of the current the field keeps at each stage of shunting, the full field first
	config.fieldShares.assign(1, 1.0);
	for (int stage = 1; stage <= static_cast<int>(MotorGroups::maxStages); ++stage)
	{
		auto share{0.0};
		extract_value(share, std::format("FieldShare{}", stage), line, "");
		if (share <= 0.0 || share > 1.0)
		{
			break;
		}
		config.fieldShares.emplace_back(share);
	}
	if (false == circuit.groups.IsDefined())
	{
		WriteLog(std::format("MotorGroups: {} groups of {} motors can't be made, the motors stay ungrouped", config.groups, config.inSeries));
		config.groups = 0;
	}
}

// FieldRegulator: the field regulator of the alternator (fieldregulator.h)
void readFieldRegulator(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.regulator.config};
	extract_value(config.plates, "Plates", line, "");
	ReadPositive(config.travelTime, "TravelTime", line);
	ReadPositive(config.rackBand, "RackBand", line);
	ReadNotNegative(config.rackDeadBand, "RackDeadBand", line);
	ReadPositive(config.slipSpeed, "SlipSpeed", line);
	extract_value(config.firstPosition, "FirstPosition", line, "");
	ReadNotNegative(config.currentLimit, "CurrentLimit", line);
	ReadNotNegative(config.speedBand, "SpeedBand", line);
	extract_value(config.boostProtection, "BoostProtection", line, "");
}

// FieldWeakening: the relays of the motors' field shunting on the voltage of the alternator (fieldvoltagerelays.h)
void readFieldWeakening(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.voltageRelays.config};
	ReadNotNegative(config.onVoltage, "OnVoltage", line);
	ReadNotNegative(config.offVoltage, "OffVoltage", line);
	ReadNotNegative(config.stageDelay, "StageDelay", line);
	ReadNotNegative(config.offDelay, "OffDelay", line);
	if (config.offVoltage > config.onVoltage)
	{
		WriteLog(std::format("FieldWeakening: OffVoltage={} over OnVoltage={} would take a stage out as it comes in, OffVoltage left out: a stage goes out with the excitation only", config.offVoltage, config.onVoltage));
		config.offVoltage = 0.0;
	}
}

// EmergencyContactor: what takes the excitation off and the engine to idling until the controller is back at 0
// (dieselcircuit.h)
void readEmergencyContactor(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.config};
	extract_value(config.idleWithoutBlowers, "Blowers", line, "");
	extract_value(config.idleOnTemperature, "Temperatures", line, "");
	extract_value(config.idleOnSecurity, "Security", line, "");
	ReadNotNegative(config.idlePipePressure, "PipePressure", line);
}

// the sections of values of the circuit and their readers
struct ValueSection
{
	std::string_view title;
	std::string_view name;
	void (*read)(DieselElectricCircuit &, std::string const &);
};
constexpr std::string_view alternatorTitle{"Alternator:"};
constexpr std::array valueSections{
    ValueSection{alternatorTitle, "Alternator", &readAlternator},
    ValueSection{"TractionMotor:", "TractionMotor", &readTractionMotor},
    ValueSection{"MotorGroups:", "MotorGroups", &readMotorGroups},
    ValueSection{"FieldRegulator:", "FieldRegulator", &readFieldRegulator},
    ValueSection{"FieldWeakening:", "FieldWeakening", &readFieldWeakening},
    ValueSection{"EmergencyContactor:", "EmergencyContactor", &readEmergencyContactor},
};
// the sections of lists, and their ends
constexpr std::string_view alternatorLimitTitle{"AlternatorLimit:"};
constexpr std::string_view alternatorLimitEnd{"END-ALT"};
constexpr std::string_view loadScheduleTitle{"LoadSchedule:"};
constexpr std::string_view loadScheduleEnd{"END-LSCH"};

ValueSection const *findValueSection(std::string const &line)
{
	auto const found{std::ranges::find_if(valueSections, [&line](ValueSection const &entry) { return line.starts_with(entry.title); })};
	return found == valueSections.end() ? nullptr : &*found;
}

// the protections which made the emergency contactor act, as the bits of a number
double protectionsNumber(DieselElectricCircuit::Protections const &causes)
{
	auto bits{0u};
	bits |= causes.overcurrent ? 1u : 0u;
	bits |= causes.waterTemperature ? 2u : 0u;
	bits |= causes.oilTemperature ? 4u : 0u;
	bits |= causes.pipePressure ? 8u : 0u;
	bits |= causes.security ? 16u : 0u;
	return static_cast<double>(bits);
}

DieselElectricCircuit::Protections protectionsOf(double const number)
{
	auto const bits{static_cast<unsigned>(number)};
	return {
	    .overcurrent = (bits & 1u) != 0,
	    .waterTemperature = (bits & 2u) != 0,
	    .oilTemperature = (bits & 4u) != 0,
	    .pipePressure = (bits & 8u) != 0,
	    .security = (bits & 16u) != 0,
	};
}

} // namespace

bool physics::sp32::MainCircuit::Decides(std::string const &line)
{
	return line.starts_with(alternatorTitle);
}

physics::DieselElectricMainCircuit::Section physics::sp32::MainCircuit::SectionOf(std::string const &line)
{
	if (auto const *section{findValueSection(line)}; section != nullptr)
	{
		return {.kind = SectionKind::values, .name = section->name};
	}
	if (line.starts_with(alternatorLimitTitle) || line.starts_with(loadScheduleTitle))
	{
		return {.kind = SectionKind::list};
	}
	return {};
}

void physics::sp32::MainCircuit::ReadSection(std::string const &line)
{
	if (auto const *section{findValueSection(line)}; section != nullptr)
	{
		section->read(circuit, line);
		return;
	}
	// a list given again replaces the one before
	listLine = 0;
	if (line.starts_with(alternatorLimitTitle))
	{
		list = List::alternatorLimit;
		circuit.alternator.config.limit.clear();
	}
	else if (line.starts_with(loadScheduleTitle))
	{
		list = List::loadSchedule;
		circuit.config.schedule.clear();
	}
}

bool physics::sp32::MainCircuit::EndsList(std::string const &line)
{
	return line.starts_with(alternatorLimitEnd) || line.starts_with(loadScheduleEnd);
}

void physics::sp32::MainCircuit::ReadListRow(std::string const &line)
{
	cParser parser(line);
	if (list == List::alternatorLimit)
	{
		// a row of AlternatorLimit: the rectified current [A] and the voltage the alternator gives at it at its full
		// excitation and RatedSpeed [V], from the current of no load on. a row whose current isn't over that of the row
		// before is left out
		if (false == parser.getTokens(2, false))
		{
			WriteLog(std::format("Read AlternatorLimit: current and voltage missing in line {}", listLine + 1));
			return;
		}
		++listLine;
		RectifiedAlternator::LimitPoint point;
		parser >> point.current >> point.voltage;
		auto &limit{circuit.alternator.config.limit};
		if (point.current < 0.0 || point.voltage < 0.0 || (false == limit.empty() && point.current <= limit.back().current))
		{
			WriteLog(std::format("Read AlternatorLimit: the currents have to rise from 0 on and the voltages can't be under 0, line {} left out", listLine));
			return;
		}
		limit.emplace_back(point);
	}
	else if (list == List::loadSchedule)
	{
		// a row of LoadSchedule: the power the engine gives its shaft on the next position of the controller [kW], from
		// position 0 on
		if (false == parser.getTokens(1, false))
		{
			WriteLog(std::format("Read LoadSchedule: power missing in line {}", listLine + 1));
			return;
		}
		++listLine;
		auto power{0.0};
		parser >> power;
		circuit.config.schedule.emplace_back(std::max(power, 0.0));
	}
}

std::string physics::sp32::MainCircuit::missing(Definition const &vehicle) const
{
	if (false == vehicle.dieselElectric)
	{
		return "EngineType=DieselElectric";
	}
	if (false == circuit.alternator.IsDefined())
	{
		return "AlternatorLimit: of two rows or more";
	}
	if (false == circuit.IsDefined())
	{
		return "TractionMotor:, MotorGroups:, Plates of FieldRegulator:";
	}
	// the field regulator holds the rack of the governor at the fill of the position
	if (false == vehicle.governor)
	{
		return "DieselTorqueModel=Yes";
	}
	if (circuit.config.schedule.empty())
	{
		return "LoadSchedule:";
	}
	if (static_cast<int>(circuit.groups.Motors()) != vehicle.poweredAxles)
	{
		return std::format("as many motors in MotorGroups: as powered axles, {}", vehicle.poweredAxles);
	}
	return {};
}

void physics::sp32::MainCircuit::Complete(Definition const &vehicle)
{
	auto &alternator{circuit.alternator.config};
	if (false == alternator.enabled)
	{
		return;
	}
	if (false == circuit.voltageRelays.IsDefined() && circuit.groups.Stages() > 0)
	{
		WriteLog("Alternator: the stages of field shunting need OnVoltage of FieldWeakening:, the vehicle runs without them");
	}
	if (auto const what{missing(vehicle)}; false == what.empty())
	{
		WriteLog(std::format("Alternator: the main circuit needs {}, the vehicle runs without it", what));
		alternator.enabled = false;
	}
}

// the fill of the fuel rack the engine is meant to run at on the position: that giving the power of LoadSchedule at the
// revolutions it has, which the field regulator holds
double physics::sp32::MainCircuit::rackSchedule(Inputs const &in) const
{
	auto const &governor{*in.governor};
	auto const rpm{60.0 * in.engineRevolutions};
	auto const omega{Pirazy2 * in.engineRevolutions};
	auto const friction{governor.FrictionMoment(rpm)};
	auto const full{governor.FuelMoment(rpm) + friction};
	if (full <= 0.0 || omega <= 0.0)
	{
		return 0.0;
	}
	// under the first position the regulator holds the load at, it is that of this position; with the train heating
	// raising the revolutions (HeatingRPM), that of the first position which has them
	auto scheduled{std::max(in.position, circuit.regulator.config.firstPosition)};
	if (in.heatingRevolutions > 0.0)
	{
		auto const lastPosition{static_cast<int>(in.positionRevolutions.size()) - 1};
		while (scheduled < lastPosition && in.positionRevolutions[static_cast<std::size_t>(scheduled)] < in.heatingRevolutions)
		{
			++scheduled;
		}
	}
	auto const power{circuit.Schedule(scheduled)};
	return std::clamp((1000.0 * power / omega + friction) / full, 0.0, 1.0);
}

// the boost protection of the engine holding the fuel back: the rack asks for more than the air burns
bool physics::sp32::MainCircuit::boostLimited(Inputs const &in) const
{
	auto const &governor{*in.governor};
	if (false == governor.IsEngaged())
	{
		return false;
	}
	auto const rpm{60.0 * in.engineRevolutions};
	auto const friction{governor.FrictionMoment(rpm)};
	auto const full{governor.FuelMoment(rpm) + friction};
	return governor.Rack() * full > governor.AirMoment(rpm, governor.Boost()) + friction + DieselElectricCircuit::boostMargin * full;
}

// the revolutions of the engine under those its governor is set to, of its greatest ones
double physics::sp32::MainCircuit::revolutionsShortfall(Inputs const &in) const
{
	auto const greatest{in.positionRevolutions.empty() ? 0.0 : in.positionRevolutions.back() / 60.0};
	return in.governor->IsEngaged() && greatest > 0.0 ? (in.governor->SetRevolutions() - in.engineRevolutions) / greatest : 0.0;
}

// the protections which make the emergency contactor act now
physics::sp32::DieselElectricCircuit::Protections physics::sp32::MainCircuit::idleCauses(Inputs const &in) const
{
	auto const &config{circuit.config};
	return {
	    .waterTemperature = config.idleOnTemperature && in.waterHot,
	    .oilTemperature = config.idleOnTemperature && in.oilHot,
	    .pipePressure = config.idlePipePressure > 0.0 && in.brakePipePressure < config.idlePipePressure,
	    .security = config.idleOnSecurity && in.securityBraking,
	};
}

// the groups of motors the disconnector takes out (PoweredAxlesEmergency): the last ones, as many as hold the motors it
// takes out of those of the circuit
std::array<bool, physics::sp32::MotorGroups::maxGroups> physics::sp32::MainCircuit::groupsOut(int const poweredAxles) const
{
	std::array<bool, MotorGroups::maxGroups> out{};
	auto const &config{circuit.groups.config};
	auto const motors{static_cast<int>(circuit.groups.Motors())};
	auto const outMotors{motors - std::clamp(poweredAxles, 0, motors)};
	auto const outGroups{(outMotors + config.inSeries - 1) / config.inSeries};
	for (auto group = config.groups - outGroups; group < config.groups; ++group)
	{
		out[static_cast<std::size_t>(group)] = true;
	}
	return out;
}

// the field regulator holds the load of the engine at the position through the excitation of the alternator, the groups
// of motors take their currents from its rectifier each at the speeds of its own wheelsets
void physics::sp32::MainCircuit::Update(Inputs const &in)
{
	circuit.Update(DieselElectricCircuit::Inputs{
	    .position = in.position,
	    .contactors = in.contactors,
	    .engineRevolutions = in.engineRevolutions,
	    .rack = in.governor->Rack(),
	    .rackSchedule = rackSchedule(in),
	    .boostLimited = boostLimited(in),
	    .revolutionsShortfall = revolutionsShortfall(in),
	    .motorOmega = in.motorOmega,
	    .groupsOut = groupsOut(in.poweredAxles),
	    .idleCauses = idleCauses(in),
	    .excitationCut = in.excitationCut,
	    .blowers = in.blowers,
	    .stages = in.stages,
	    .ambient = in.ambient,
	    .dt = in.dt,
	});
}

double physics::sp32::MainCircuit::AmmeterCurrent(int const ammeter) const
{
	// the ammeter of each group of motors; the others, the current of the alternator
	auto const group{ammeter > 0 && ammeter <= circuit.groups.config.groups};
	return std::fabs(group ? circuit.groups.Current(static_cast<std::size_t>(ammeter) - 1) : circuit.Current());
}

std::vector<double> physics::sp32::MainCircuit::SaveNumbers() const
{
	auto const state{circuit.Save()};
	std::vector numbers{state.regulator, static_cast<double>(state.voltageRelays.stage), state.voltageRelays.sinceChange, state.voltageRelays.lowTime,
	                    protectionsNumber(state.idleCauses), state.groups.voltage};
	numbers.insert(numbers.end(), state.groups.currents.begin(), state.groups.currents.end());
	std::ranges::transform(state.groups.tripped, std::back_inserter(numbers), [](bool const tripped) { return tripped ? 1.0 : 0.0; });
	numbers.insert(numbers.end(), state.groups.temperatures.begin(), state.groups.temperatures.end());
	numbers.insert(numbers.end(), {state.last.current, state.last.voltage, state.shaftPower});
	numbers.insert(numbers.end(), state.last.moments.begin(), state.last.moments.end());
	return numbers;
}

physics::DieselElectricMainCircuit::Numbers physics::sp32::MainCircuit::NumbersOf(std::span<double const> const numbers) const
{
	if (numbers.size() < stateSize + outcomeSize)
	{
		return {};
	}
	// the stage has to be one of the field shunting
	if (auto const stage{numbers[1]}; stage != std::floor(stage) || stage < 0.0 || stage > static_cast<double>(circuit.groups.Stages()))
	{
		return {};
	}
	return {.count = stateSize + outcomeSize, .whole = true};
}

void physics::sp32::MainCircuit::RestoreNumbers(std::span<double const> const numbers)
{
	DieselElectricCircuit::State state;
	state.regulator = numbers[0];
	state.voltageRelays = {static_cast<int>(numbers[1]), numbers[2], numbers[3]};
	state.idleCauses = protectionsOf(numbers[4]);
	state.groups.voltage = numbers[5];
	auto rest{numbers.subspan(stateScalars)};
	std::ranges::copy(rest.first(MotorGroups::maxGroups), state.groups.currents.begin());
	rest = rest.subspan(MotorGroups::maxGroups);
	std::ranges::transform(rest.first(MotorGroups::maxGroups), state.groups.tripped.begin(), [](double const tripped) { return tripped != 0.0; });
	rest = rest.subspan(MotorGroups::maxGroups);
	std::ranges::copy(rest.first(MotorGroups::maxMotors), state.groups.temperatures.begin());
	rest = rest.subspan(MotorGroups::maxMotors);
	state.last.current = rest[0];
	state.last.voltage = rest[1];
	state.shaftPower = rest[2];
	std::ranges::copy(rest.subspan(3, MotorGroups::maxMotors), state.last.moments.begin());
	circuit.Restore(state);
}
