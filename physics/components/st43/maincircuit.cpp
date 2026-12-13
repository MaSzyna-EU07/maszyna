/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/st43/maincircuit.h"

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

using physics::fiz::read_not_negative;
using physics::fiz::read_positive;
using physics::fiz::read_share;
using physics::st43::DieselElectricCircuit;
using physics::st43::FieldWeakeningRelays;
using physics::st43::MotorGroups;

// MainGenerator: the main generator by its windings (compoundgenerator.h)
void read_main_generator(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.generator.config};
	config.enabled = true;
	read_positive(config.ratedSpeed, "RatedSpeed", line);
	read_positive(config.gearRatio, "GearRatio", line);
	read_positive(config.gearEfficiency, "GearEff", line);
	extract_value(config.emfResidual, "EmfResidual", line, "");
	read_positive(config.emfSaturation, "EmfSat", line);
	read_positive(config.emfKnee, "EmfKnee", line);
	read_not_negative(config.emfSlope, "EmfSlope", line);
	read_not_negative(config.shuntTurns, "ShuntTurns", line);
	read_not_negative(config.seriesTurns, "SeriesTurns", line);
	read_not_negative(config.armatureResistance, "ArmatureRes", line);
	extract_value(config.armatureTemperature, "ArmatureTemp", line, "");
	read_not_negative(config.brushDrop, "BrushDrop", line);
	read_positive(config.fieldResistance, "FieldRes", line);
	extract_value(config.fieldTemperature, "FieldTemp", line, "");
	read_not_negative(config.fieldTime, "FieldTime", line);
	read_not_negative(config.dampingResistance, "DampingRes", line);
	read_not_negative(config.fixedResistance, "FixedRes", line);
	read_not_negative(config.startResistance1, "StartRes1", line);
	read_not_negative(config.startResistance2, "StartRes2", line);
	read_not_negative(config.groupOutResistance, "GroupOutRes", line);
	read_positive(config.fieldVoltage, "FieldVoltage", line);
	read_not_negative(config.fieldVoltageSpeed, "FieldVoltageSpeed", line);
	read_not_negative(config.shuntResistance, "ShuntRes", line);
	read_not_negative(config.shuntTime, "ShuntTime", line);
	read_not_negative(config.constantLoss, "ConstLoss", line);
	read_positive(config.temperatureRise, "TempRise", line);
	read_positive(config.ratedCurrent, "RatedCurrent", line);
	read_positive(config.thermalTime, "ThermalTime", line);
}

// TractionMotor: a traction motor by its own curve (physics/components/seriesmotor.h)
void read_traction_motor(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.motor.config};
	read_positive(config.fluxSaturation, "FluxSat", line);
	read_positive(config.fluxKnee, "FluxKnee", line);
	read_not_negative(config.fluxSlope, "FluxSlope", line);
	// 1 or more would take the whole field away, and the flux the losses go by with it
	read_share(config.armatureReaction, "ArmatureReaction", line, true);
	read_positive(config.resistance, "Resistance", line);
	extract_value(config.resistanceTemperature, "ResistanceTemp", line, "");
	read_share(config.fieldShare, "FieldResShare", line, false);
	read_not_negative(config.brushDrop, "BrushDrop", line);
	read_not_negative(config.idleLoss, "IdleLoss", line);
	read_share(config.ironLossShare, "IronLossShare", line, false);
	read_not_negative(config.loadLoss, "LoadLoss", line);
	read_positive(config.ratedSpeed, "RatedSpeed", line);
	read_positive(config.ratedCurrent, "RatedCurrent", line);
	read_positive(config.inductance, "Inductance", line);
	read_positive(config.temperatureRise, "TempRise", line);
	read_positive(config.thermalTime, "ThermalTime", line);
}

// MotorGroups: the traction motors in groups on the generator (motorgroups.h)
void read_motor_groups(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.groups.config};
	extract_value(config.groups, "Groups", line, "");
	extract_value(config.inSeries, "InSeries", line, "");
	read_not_negative(config.overcurrent, "Overcurrent", line);
	read_not_negative(config.slipVoltage, "SlipVoltage", line);
	// the share of the current the field keeps at each stage of shunting, the full field first
	config.fieldShares.assign(1, 1.0);
	for (int stage = 1; stage <= static_cast<int>(FieldWeakeningRelays::maxStages); ++stage)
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

// FieldRegulator: the field regulator of the generator (fieldregulator.h)
void read_field_regulator(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.regulator.config};
	read_positive(config.travelTime, "TravelTime", line);
	read_positive(config.rackBand, "RackBand", line);
	read_not_negative(config.rackDeadBand, "RackDeadBand", line);
	read_positive(config.slipSpeed, "SlipSpeed", line);
	extract_value(config.firstPosition, "FirstPosition", line, "");
}

// FieldWeakening: the relays of the motors' field shunting (fieldweakeningrelays.h)
void read_field_weakening(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.weakening.config};
	for (std::size_t stage = 0; stage < FieldWeakeningRelays::maxStages; ++stage)
	{
		extract_value(config.stagePlates[stage], std::format("StagePlate{}", stage + 1), line, "");
	}
	extract_value(config.blockPlate, "BlockPlate", line, "");
	read_not_negative(config.dropCurrent, "DropCurrent", line);
	read_not_negative(config.dropDelay, "DropDelay", line);
	read_not_negative(config.returnCurrent, "ReturnCurrent", line);
}

// EmergencyContactor: what takes the excitation off and the engine to idling until the controller is back at 0
// (dieselcircuit.h)
void read_emergency_contactor(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.config};
	extract_value(config.idleWithoutBlowers, "Blowers", line, "");
	extract_value(config.idleOnTemperature, "Temperatures", line, "");
	extract_value(config.idleOnSecurity, "Security", line, "");
	read_not_negative(config.idlePipePressure, "PipePressure", line);
}

// the sections of values of the circuit and their readers
struct ValueSection
{
	std::string_view title;
	std::string_view name;
	void (*read)(DieselElectricCircuit &, std::string const &);
};
constexpr std::array valueSections{
    ValueSection{"MainGenerator:", "MainGenerator", &read_main_generator},
    ValueSection{"TractionMotor:", "TractionMotor", &read_traction_motor},
    ValueSection{"MotorGroups:", "MotorGroups", &read_motor_groups},
    ValueSection{"FieldRegulator:", "FieldRegulator", &read_field_regulator},
    ValueSection{"FieldWeakening:", "FieldWeakening", &read_field_weakening},
    ValueSection{"EmergencyContactor:", "EmergencyContactor", &read_emergency_contactor},
};
// the sections of lists, and their ends
constexpr std::string_view fieldRheostatTitle{"FieldRheostat:"};
constexpr std::string_view fieldRheostatEnd{"END-FRH"};
constexpr std::string_view loadScheduleTitle{"LoadSchedule:"};
constexpr std::string_view loadScheduleEnd{"END-LSCH"};

ValueSection const *value_section(std::string const &line)
{
	auto const found{std::ranges::find_if(valueSections, [&line](ValueSection const &Section) { return line.starts_with(Section.title); })};
	return found == valueSections.end() ? nullptr : &*found;
}

// the protections which made the emergency contactor act, as the bits of a number
double protections_number(DieselElectricCircuit::Protections const &Protections)
{
	auto bits{0u};
	bits |= Protections.overcurrent ? 1u : 0u;
	bits |= Protections.waterTemperature ? 2u : 0u;
	bits |= Protections.oilTemperature ? 4u : 0u;
	bits |= Protections.pipePressure ? 8u : 0u;
	bits |= Protections.security ? 16u : 0u;
	return static_cast<double>(bits);
}

DieselElectricCircuit::Protections protections_of(double const Number)
{
	auto const bits{static_cast<unsigned>(Number)};
	return {
	    .overcurrent = (bits & 1u) != 0,
	    .waterTemperature = (bits & 2u) != 0,
	    .oilTemperature = (bits & 4u) != 0,
	    .pipePressure = (bits & 8u) != 0,
	    .security = (bits & 16u) != 0,
	};
}

// the two latches of the relays of the field shunting as one number: 1 no stage gone out yet, 2 a stage held out by the
// current. a snapshot of an earlier build of the ST43 has only the first
double weakening_flags(FieldWeakeningRelays::State const &State)
{
	return (State.firstDrop ? 1.0 : 0.0) + (State.held ? 2.0 : 0.0);
}

FieldWeakeningRelays::State weakening_of(double const Stage, double const Timer, double const Flags)
{
	auto const flags{static_cast<int>(Flags)};
	return {.stage = static_cast<int>(Stage), .timer = Timer, .firstDrop = (flags % 2) != 0, .held = flags >= 2};
}

} // namespace

bool physics::st43::MainCircuit::IsSection(std::string const &line)
{
	return value_section(line) != nullptr || line.starts_with(fieldRheostatTitle) || line.starts_with(loadScheduleTitle);
}

physics::DieselElectricMainCircuit::Section physics::st43::MainCircuit::FindSection(std::string const &line) const
{
	if (auto const *section{value_section(line)}; section != nullptr)
	{
		return {.kind = SectionKind::values, .name = section->name};
	}
	if (line.starts_with(fieldRheostatTitle) || line.starts_with(loadScheduleTitle))
	{
		return {.kind = SectionKind::list};
	}
	return {};
}

void physics::st43::MainCircuit::ReadSection(std::string const &line)
{
	if (auto const *section{value_section(line)}; section != nullptr)
	{
		section->read(circuit, line);
		return;
	}
	// a list given again replaces the one before
	listLine = 0;
	if (line.starts_with(fieldRheostatTitle))
	{
		list = List::fieldRheostat;
		circuit.regulator.config.steps.clear();
	}
	else if (line.starts_with(loadScheduleTitle))
	{
		list = List::loadSchedule;
		circuit.config.schedule.clear();
	}
}

bool physics::st43::MainCircuit::IsListEnd(std::string const &line) const
{
	return line.starts_with(fieldRheostatEnd) || line.starts_with(loadScheduleEnd);
}

void physics::st43::MainCircuit::ReadListRow(std::string const &line)
{
	cParser parser(line);
	if (list == List::fieldRheostat)
	{
		// a row of FieldRheostat: the resistance of the rheostat of the field regulator at the next contact [ohm], from
		// that of the most excitation on
		if (false == parser.getTokens(1, false))
		{
			WriteLog(std::format("Read FieldRheostat: resistance missing in line {}", listLine + 1));
			return;
		}
		++listLine;
		auto resistance{0.0};
		parser >> resistance;
		if (resistance < 0.0)
		{
			WriteLog(std::format("Read FieldRheostat: the resistance can't be under 0, line {} left out", listLine));
			return;
		}
		circuit.regulator.config.steps.emplace_back(resistance);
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

std::string physics::st43::MainCircuit::missing(Definition const &vehicle) const
{
	if (false == vehicle.dieselElectric)
	{
		return "EngineType=DieselElectric";
	}
	if (false == circuit.IsDefined())
	{
		return "TractionMotor:, MotorGroups:, FieldRheostat:";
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

void physics::st43::MainCircuit::Complete(Definition const &vehicle)
{
	if (false == circuit.generator.config.enabled)
	{
		return;
	}
	if (auto const what{missing(vehicle)}; false == what.empty())
	{
		WriteLog(std::format("MainGenerator: the main circuit needs {}, the vehicle runs without it", what));
		circuit.generator.config.enabled = false;
	}
}

// the fill of the fuel rack the engine is meant to run at on the position: that giving the power of LoadSchedule at the
// revolutions it has, which the field regulator holds
double physics::st43::MainCircuit::rackSchedule(Inputs const &in) const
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
	// under the first position the regulator holds the load at, it is that of this position
	auto const power{circuit.Schedule(std::max(in.position, circuit.regulator.config.firstPosition))};
	return std::clamp((1000.0 * power / omega + friction) / full, 0.0, 1.0);
}

// the boost protection of the engine holding the fuel back: the rack asks for more than the air burns
bool physics::st43::MainCircuit::boostLimited(Inputs const &in) const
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

// the protections which make the emergency contactor act now
physics::st43::DieselElectricCircuit::Protections physics::st43::MainCircuit::idleCauses(Inputs const &in) const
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
std::array<bool, physics::st43::MotorGroups::maxGroups> physics::st43::MainCircuit::groupsOut(int const poweredAxles) const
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

// the field regulator holds the load of the engine at the position through the excitation of the generator, the groups
// of motors take their currents from the generator each at the speeds of its own wheelsets
void physics::st43::MainCircuit::Update(Inputs const &in)
{
	circuit.Update(DieselElectricCircuit::Inputs{
	    .position = in.position,
	    .contactors = in.contactors,
	    .engineRevolutions = in.engineRevolutions,
	    .rack = in.governor->Rack(),
	    .rackSchedule = rackSchedule(in),
	    .boostLimited = boostLimited(in),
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

double physics::st43::MainCircuit::AmmeterCurrent(int const ammeter) const
{
	// the ammeter of each group of motors; the others, the current of the generator
	auto const group{ammeter > 0 && ammeter <= circuit.groups.config.groups};
	return std::fabs(group ? circuit.groups.Current(static_cast<std::size_t>(ammeter) - 1) : circuit.Current());
}

std::vector<double> physics::st43::MainCircuit::SaveNumbers() const
{
	auto const state{circuit.Save()};
	std::vector numbers{state.generator.fieldCurrent, state.generator.shuntCurrent, state.generator.temperature, state.regulator,
	                    static_cast<double>(state.weakening.stage), state.weakening.timer, weakening_flags(state.weakening),
	                    protections_number(state.idleCauses), state.groups.voltage};
	numbers.insert(numbers.end(), state.groups.currents.begin(), state.groups.currents.end());
	std::ranges::transform(state.groups.tripped, std::back_inserter(numbers), [](bool const Tripped) { return Tripped ? 1.0 : 0.0; });
	numbers.insert(numbers.end(), state.groups.temperatures.begin(), state.groups.temperatures.end());
	numbers.insert(numbers.end(), {state.last.current, state.last.voltage, state.shaftPower});
	numbers.insert(numbers.end(), state.last.moments.begin(), state.last.moments.end());
	return numbers;
}

physics::DieselElectricMainCircuit::Numbers physics::st43::MainCircuit::NumbersOf(std::span<double const> const numbers) const
{
	if (numbers.size() == stateSize)
	{
		return {.count = stateSize, .whole = false};
	}
	if (numbers.size() >= stateSize + outcomeSize)
	{
		return {.count = stateSize + outcomeSize, .whole = true};
	}
	return {};
}

void physics::st43::MainCircuit::RestoreNumbers(std::span<double const> const numbers)
{
	DieselElectricCircuit::State state;
	state.generator = {numbers[0], numbers[1], numbers[2]};
	state.regulator = numbers[3];
	state.weakening = weakening_of(numbers[4], numbers[5], numbers[6]);
	state.idleCauses = protections_of(numbers[7]);
	state.groups.voltage = numbers[8];
	auto rest{numbers.subspan(stateScalars)};
	std::ranges::copy(rest.first(MotorGroups::maxGroups), state.groups.currents.begin());
	rest = rest.subspan(MotorGroups::maxGroups);
	std::ranges::transform(rest.first(MotorGroups::maxGroups), state.groups.tripped.begin(), [](double const Tripped) { return Tripped != 0.0; });
	rest = rest.subspan(MotorGroups::maxGroups);
	std::ranges::copy(rest.first(MotorGroups::maxMotors), state.groups.temperatures.begin());
	rest = rest.subspan(MotorGroups::maxMotors);
	if (rest.size() >= outcomeSize)
	{
		state.last.current = rest[0];
		state.last.voltage = rest[1];
		state.shaftPower = rest[2];
		std::ranges::copy(rest.subspan(3, MotorGroups::maxMotors), state.last.moments.begin());
	}
	circuit.Restore(state);
}
