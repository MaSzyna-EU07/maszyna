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
#include <memory>

#include "physics/components/dieselgovernor.h"
#include "physics/components/fizvalues.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"

namespace
{

using physics::fiz::ReadNotNegative;
using physics::fiz::ReadPositive;
using physics::fiz::ReadShare;
using physics::sp32::DieselElectricCircuit;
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

// RheostaticBrake: the motors braking into their resistors (rheostaticbrake.h)
void readRheostaticBrake(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.brake.config};
	ReadNotNegative(config.resistance, "Resistance", line);
	ReadNotNegative(config.fieldCurrent, "FieldCurrent", line);
	ReadNotNegative(config.currentLimit, "CurrentLimit", line);
	ReadNotNegative(config.switchDelay, "SwitchDelay", line);
	ReadNotNegative(config.fanVoltage, "FanVoltage", line);
	if (false == circuit.brake.IsDefined())
	{
		WriteLog("RheostaticBrake: needs Resistance and FieldCurrent over 0, the vehicle brakes without it");
	}
}

// the sections of values of the circuit of its own and their readers; those the models read alike are in
// groupedmaincircuit.cpp
struct ValueSection
{
	std::string_view title;
	std::string_view name;
	void (*read)(DieselElectricCircuit &, std::string const &);
};
constexpr std::string_view alternatorTitle{"Alternator:"};
constexpr std::array valueSections{
    ValueSection{alternatorTitle, "Alternator", &readAlternator},
    ValueSection{"FieldRegulator:", "FieldRegulator", &readFieldRegulator},
    ValueSection{"FieldWeakening:", "FieldWeakening", &readFieldWeakening},
    ValueSection{"RheostaticBrake:", "RheostaticBrake", &readRheostaticBrake},
};
// the section of a list of its own, and its end
constexpr std::string_view alternatorLimitTitle{"AlternatorLimit:"};
constexpr std::string_view alternatorLimitEnd{"END-ALT"};

ValueSection const *findValueSection(std::string const &line)
{
	auto const found{std::ranges::find_if(valueSections, [&line](ValueSection const &entry) { return line.starts_with(entry.title); })};
	return found == valueSections.end() ? nullptr : std::to_address(found);
}

} // namespace

bool physics::sp32::MainCircuit::Decides(std::string_view const line)
{
	return line.starts_with(alternatorTitle);
}

physics::DieselElectricMainCircuit::Section physics::sp32::MainCircuit::SectionOf(std::string const &line)
{
	if (auto const *section{findValueSection(line)}; section != nullptr)
	{
		return {.kind = SectionKind::values, .name = section->name};
	}
	if (auto const shared{SharedSectionName(line)}; false == shared.empty())
	{
		return {.kind = SectionKind::values, .name = shared};
	}
	if (line.starts_with(alternatorLimitTitle) || IsLoadSchedule(line))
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
	if (readSharedSection(line))
	{
		return;
	}
	// a list given again replaces the one before
	listLine = 0;
	if (line.starts_with(alternatorLimitTitle))
	{
		list = List::alternatorLimit;
		circuit.alternator.config.limit.clear();
	}
	else if (IsLoadSchedule(line))
	{
		list = List::loadSchedule;
		circuit.config.schedule.clear();
	}
}

bool physics::sp32::MainCircuit::EndsList(std::string_view const line)
{
	return line.starts_with(alternatorLimitEnd) || EndsLoadSchedule(line);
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
		readLoadScheduleRow(parser);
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
	return missingOfVehicle(vehicle);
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

// the position whose power the regulator holds: under the first position it holds the load at, that of this position;
// with the train heating raising the revolutions (HeatingRPM), that of the first position which has them
int physics::sp32::MainCircuit::scheduledPosition(Inputs const &in) const
{
	auto scheduled{std::max(in.position, circuit.regulator.config.firstPosition)};
	if (in.heatingRevolutions > 0.0)
	{
		auto const lastPosition{static_cast<int>(in.positionRevolutions.size()) - 1};
		while (scheduled < lastPosition && in.positionRevolutions[static_cast<std::size_t>(scheduled)] < in.heatingRevolutions)
		{
			++scheduled;
		}
	}
	return scheduled;
}

// the revolutions of the engine under those its governor is set to, of its greatest ones
double physics::sp32::MainCircuit::revolutionsShortfall(Inputs const &in) const
{
	auto const greatest{in.positionRevolutions.empty() ? 0.0 : in.positionRevolutions.back() / 60.0};
	return in.governor->IsEngaged() && greatest > 0.0 ? (in.governor->SetRevolutions() - in.engineRevolutions) / greatest : 0.0;
}

// the field regulator holds the load of the engine at the position through the excitation of the alternator, the groups
// of motors take their currents from its rectifier each at the speeds of its own wheelsets
void physics::sp32::MainCircuit::Update(Inputs const &in)
{
	auto inputs{circuitInputs(in)};
	inputs.revolutionsShortfall = revolutionsShortfall(in);
	circuit.Update(inputs, in.brakeDemand);
}

double physics::sp32::MainCircuit::GreatestMotorCurrent() const
{
	return circuit.brake.IsBraking() ? std::abs(circuit.brake.GreatestCurrent()) : GroupedMainCircuit::GreatestMotorCurrent();
}

double physics::sp32::MainCircuit::AmmeterCurrent(int const ammeter) const
{
	if (circuit.brake.IsBraking() && ammeter > 0 && ammeter <= circuit.groups.config.groups)
	{
		return std::abs(circuit.brake.Current(static_cast<std::size_t>(ammeter) - 1));
	}
	return GroupedMainCircuit::AmmeterCurrent(ammeter);
}

std::vector<double> physics::sp32::MainCircuit::SaveNumbers() const
{
	auto const state{circuit.Save()};
	std::vector numbers{state.regulator, static_cast<double>(state.voltageRelays.stage), state.voltageRelays.sinceChange, state.voltageRelays.lowTime};
	addSharedNumbers(numbers);
	numbers.insert(numbers.end(), {state.brake.waited, state.brake.releaseLeft});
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
	// a snapshot of a build without the rheostatic brake has the vehicle's numbers right after these: none, the shares of
	// the force, or the shares and the fuse. with the time relays of the brake there are more than that, or they alone
	constexpr std::size_t mostOfVehicle{maxMotors + 2};
	auto const after{numbers.size() - (stateSize + outcomeSize)};
	auto const withBrake{after == brakeSize || after > mostOfVehicle};
	return {.count = stateSize + outcomeSize + (withBrake ? brakeSize : 0), .whole = true};
}

void physics::sp32::MainCircuit::RestoreNumbers(std::span<double const> const numbers)
{
	DieselElectricCircuit::State state;
	state.regulator = numbers[0];
	state.voltageRelays = {static_cast<int>(numbers[1]), numbers[2], numbers[3]};
	ReadSharedNumbers(numbers.subspan(ownScalars), state.shared);
	if (numbers.size() >= stateSize + outcomeSize + brakeSize)
	{
		state.brake = {numbers[stateSize + outcomeSize], numbers[stateSize + outcomeSize + 1]};
	}
	circuit.Restore(state);
}
