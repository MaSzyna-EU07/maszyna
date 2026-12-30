/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/groupedmotors/groupedmaincircuit.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <memory>
#include <iterator>

#include "physics/components/dieselgovernor.h"
#include "physics/components/fizvalues.h"
#include "physics/vehicletypes.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"

// the keys of a series motor: of TractionMotor:, and of DEMotor: (physics/components/dieselgenerator.h)
void physics::fiz::ReadSeriesMotor(SeriesMotor::Config &config, std::string const &line)
{
	ReadNotNegative(config.froelichSlope, "FroelichSlope", line);
	ReadNotNegative(config.froelichBend, "FroelichBend", line);
	ReadNotNegative(config.fluxResidual, "FluxResidual", line);
	ReadNotNegative(config.fieldTemperatureRise, "FieldTempRise", line);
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

namespace
{

using physics::GroupedCircuit;
using physics::SeriesMotorGroups;
using physics::fiz::ReadNotNegative;
using physics::fiz::ReadPositive;
using physics::fiz::ReadShare;

// TractionMotor: a traction motor by its own curve (physics/components/seriesmotor.h)
void readTractionMotor(GroupedCircuit &circuit, std::string const &line)
{
	physics::fiz::ReadSeriesMotor(circuit.motor.config, line);
}

// MotorGroups: the traction motors in groups on the generator (seriesmotorgroups.h)
void readMotorGroups(GroupedCircuit &circuit, std::string const &line)
{
	auto &config{circuit.groups.config};
	extract_value(config.groups, "Groups", line, "");
	extract_value(config.inSeries, "InSeries", line, "");
	ReadNotNegative(config.overcurrent, "Overcurrent", line);
	ReadNotNegative(config.slipVoltage, "SlipVoltage", line);
	// the share of the current the field keeps at each stage of shunting, the full field first
	config.fieldShares.assign(1, 1.0);
	for (int stage = 1; stage <= static_cast<int>(SeriesMotorGroups::maxStages); ++stage)
	{
		auto share{0.0};
		extract_value(share, std::format("FieldShare{}", stage), line, "");
		if (share <= 0.0 || share > 1.0)
		{
			break;
		}
		config.fieldShares.emplace_back(share);
	}
	// the fields of each group ahead of its armatures, the SM41's
	extract_value(config.byBogie, "ByBogie", line, "");
	ReadNotNegative(config.fieldShuntResistance, "FieldShuntRes", line);
	ReadNotNegative(config.leadResistance, "LeadRes", line);
	ReadNotNegative(config.bridgeResistance, "BridgeRes", line);
	ReadNotNegative(config.bridgeCurrent, "BridgeCurrent", line);
	ReadNotNegative(config.bridgeDelay, "BridgeDelay", line);
	ReadNotNegative(config.blowersSpeed, "BlowersSpeed", line);
	if (false == circuit.groups.IsDefined())
	{
		WriteLog(std::format("MotorGroups: {} groups of {} motors can't be made, the motors stay ungrouped", config.groups, config.inSeries));
		config.groups = 0;
	}
}

// EmergencyContactor: what takes the excitation off and the engine to idling until the controller is back at 0
// (groupedcircuit.h)
void readEmergencyContactor(GroupedCircuit &circuit, std::string const &line)
{
	auto &config{circuit.config};
	extract_value(config.idleWithoutBlowers, "Blowers", line, "");
	extract_value(config.idleOnTemperature, "Temperatures", line, "");
	extract_value(config.idleOnSecurity, "Security", line, "");
	ReadNotNegative(config.idlePipePressure, "PipePressure", line);
}

// the sections of values the models read alike and their readers
struct ValueSection
{
	std::string_view title;
	std::string_view name;
	void (*read)(GroupedCircuit &, std::string const &);
};
constexpr std::array valueSections{
    ValueSection{"TractionMotor:", "TractionMotor", &readTractionMotor},
    ValueSection{"MotorGroups:", "MotorGroups", &readMotorGroups},
    ValueSection{"EmergencyContactor:", "EmergencyContactor", &readEmergencyContactor},
};
constexpr std::string_view loadScheduleTitle{"LoadSchedule:"};
constexpr std::string_view loadScheduleEnd{"END-LSCH"};

ValueSection const *findValueSection(std::string const &line)
{
	auto const found{std::ranges::find_if(valueSections, [&line](ValueSection const &entry) { return line.starts_with(entry.title); })};
	return found == valueSections.end() ? nullptr : std::to_address(found);
}

// the protections which made the emergency contactor act, as the bits of a number
double protectionsNumber(GroupedCircuit::Protections const &causes)
{
	auto bits{0u};
	bits |= causes.overcurrent ? 1u : 0u;
	bits |= causes.waterTemperature ? 2u : 0u;
	bits |= causes.oilTemperature ? 4u : 0u;
	bits |= causes.pipePressure ? 8u : 0u;
	bits |= causes.security ? 16u : 0u;
	return static_cast<double>(bits);
}

GroupedCircuit::Protections protectionsOf(double const number)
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

std::string_view physics::GroupedMainCircuit::SharedSectionName(std::string const &line)
{
	auto const *section{findValueSection(line)};
	return section == nullptr ? std::string_view{} : section->name;
}

bool physics::GroupedMainCircuit::IsLoadSchedule(std::string_view const line)
{
	return line.starts_with(loadScheduleTitle);
}

bool physics::GroupedMainCircuit::EndsLoadSchedule(std::string_view const line)
{
	return line.starts_with(loadScheduleEnd);
}

bool physics::GroupedMainCircuit::readSharedSection(std::string const &line)
{
	auto const *section{findValueSection(line)};
	if (section == nullptr)
	{
		return false;
	}
	section->read(grouped(), line);
	return true;
}

void physics::GroupedMainCircuit::readLoadScheduleRow(cParser &parser)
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
	grouped().config.schedule.emplace_back(std::max(power, 0.0));
}

std::string physics::GroupedMainCircuit::missingOfVehicle(Definition const &vehicle) const
{
	// the field regulator holds the rack of the governor at the fill of the position
	if (false == vehicle.governor)
	{
		return "DieselTorqueModel=Yes";
	}
	if (auto what{fieldsAheadMissing()}; false == what.empty())
	{
		return what;
	}
	if (grouped().config.schedule.empty())
	{
		return "LoadSchedule:";
	}
	if (static_cast<int>(grouped().groups.Motors()) != vehicle.poweredAxles)
	{
		return std::format("as many motors in MotorGroups: as powered axles, {}", vehicle.poweredAxles);
	}
	return {};
}

std::string physics::GroupedMainCircuit::fieldsAheadMissing() const
{
	// the fields ahead of the armatures are worked out for two groups, a group to a bogie
	if (auto const &groups{grouped().groups}; groups.HasFieldsAhead() && (groups.config.groups != 2 || false == groups.config.byBogie))
	{
		return "two groups with ByBogie=Yes in MotorGroups: for FieldShuntRes or BridgeRes";
	}
	return {};
}

// the fill of the fuel rack the engine is meant to run at on the position: that giving the power of LoadSchedule at the
// revolutions it has, which the field regulator holds
double physics::GroupedMainCircuit::rackSchedule(Inputs const &in) const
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
	auto const power{grouped().Schedule(scheduledPosition(in))};
	return std::clamp((1000.0 * power / omega + friction) / full, 0.0, 1.0);
}

// the boost protection of the engine holding the fuel back: the rack asks for more than the air burns
bool physics::GroupedMainCircuit::boostLimited(Inputs const &in) const
{
	auto const &governor{*in.governor};
	if (false == governor.IsEngaged())
	{
		return false;
	}
	auto const rpm{60.0 * in.engineRevolutions};
	auto const friction{governor.FrictionMoment(rpm)};
	auto const full{governor.FuelMoment(rpm) + friction};
	return governor.Rack() * full > governor.AirMoment(rpm, governor.Boost()) + friction + GroupedCircuit::boostMargin * full;
}

// the protections which make the emergency contactor act now
physics::GroupedCircuit::Protections physics::GroupedMainCircuit::idleCauses(Inputs const &in) const
{
	auto const &config{grouped().config};
	return {
	    .waterTemperature = config.idleOnTemperature && in.waterHot,
	    .oilTemperature = config.idleOnTemperature && in.oilHot,
	    .pipePressure = config.idlePipePressure > 0.0 && in.brakePipePressure < config.idlePipePressure,
	    .security = config.idleOnSecurity && in.securityBraking,
	};
}

// the groups of motors the disconnector takes out (PoweredAxlesEmergency): the last ones, as many as hold the motors it
// takes out of those of the circuit
std::array<bool, physics::SeriesMotorGroups::maxGroups> physics::GroupedMainCircuit::groupsOut(int const poweredAxles) const
{
	std::array<bool, MotorGroups::maxGroups> out{};
	auto const &groups{grouped().groups};
	auto const motors{static_cast<int>(groups.Motors())};
	auto const outMotors{motors - std::clamp(poweredAxles, 0, motors)};
	auto const outGroups{(outMotors + groups.config.inSeries - 1) / groups.config.inSeries};
	for (auto group = groups.config.groups - outGroups; group < groups.config.groups; ++group)
	{
		out[static_cast<std::size_t>(group)] = true;
	}
	return out;
}

physics::GroupedCircuit::Inputs physics::GroupedMainCircuit::circuitInputs(Inputs const &in) const
{
	auto inputs{sharedInputs(in)};
	inputs.rack = in.governor->Rack();
	inputs.rackSchedule = rackSchedule(in);
	inputs.boostLimited = boostLimited(in);
	return inputs;
}

physics::GroupedCircuit::Inputs physics::GroupedMainCircuit::sharedInputs(Inputs const &in) const
{
	return {
	    .position = in.position,
	    .contactors = in.contactors,
	    .engineRevolutions = in.engineRevolutions,
	    .motorOmega = in.motorOmega,
	    .groupsOut = groupsOut(in.poweredAxles),
	    .idleCauses = idleCauses(in),
	    .excitationCut = in.excitationCut,
	    .blowers = in.blowers,
	    .stages = in.stages,
	    .ambient = in.ambient,
	    .dt = in.dt,
	};
}

double physics::GroupedMainCircuit::AmmeterCurrent(int const ammeter) const
{
	// the ammeter of each group of motors; the others, the current of the generator
	auto const &circuit{grouped()};
	auto const group{ammeter > 0 && ammeter <= circuit.groups.config.groups};
	return std::fabs(group ? circuit.groups.Current(static_cast<std::size_t>(ammeter) - 1) : circuit.Current());
}

void physics::GroupedMainCircuit::addSharedNumbers(std::vector<double> &numbers) const
{
	auto const state{grouped().SaveShared()};
	numbers.insert(numbers.end(), {protectionsNumber(state.idleCauses), state.groups.voltage});
	numbers.insert(numbers.end(), state.groups.currents.begin(), state.groups.currents.end());
	std::ranges::transform(state.groups.tripped, std::back_inserter(numbers), [](bool const tripped) { return tripped ? 1.0 : 0.0; });
	numbers.insert(numbers.end(), state.groups.temperatures.begin(), state.groups.temperatures.end());
	numbers.insert(numbers.end(), {state.last.current, state.last.voltage, state.shaftPower});
	numbers.insert(numbers.end(), state.last.moments.begin(), state.last.moments.end());
}

void physics::GroupedMainCircuit::ReadSharedNumbers(std::span<double const> const numbers, GroupedCircuit::SharedState &state)
{
	state.idleCauses = protectionsOf(numbers[0]);
	state.groups.voltage = numbers[1];
	auto rest{numbers.subspan(sharedScalars)};
	std::ranges::copy(rest.first(MotorGroups::maxGroups), state.groups.currents.begin());
	rest = rest.subspan(MotorGroups::maxGroups);
	std::ranges::transform(rest.first(MotorGroups::maxGroups), state.groups.tripped.begin(), [](double const tripped) { return tripped != 0.0; });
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
}
