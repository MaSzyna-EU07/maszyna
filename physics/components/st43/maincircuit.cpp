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
#include <format>
#include <memory>

#include "physics/components/fizvalues.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"

namespace
{

using physics::fiz::ReadNotNegative;
using physics::fiz::ReadPositive;
using physics::st43::DieselElectricCircuit;
using physics::st43::FieldWeakeningRelays;

// MainGenerator: the main generator by its windings (compoundgenerator.h)
void readMainGenerator(DieselElectricCircuit &circuit, std::string const &line)
{
	physics::st43::ReadMainGenerator(circuit.generator, line);
}

// FieldRegulator: the field regulator of the generator (fieldregulator.h)
void readFieldRegulator(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.regulator.config};
	ReadPositive(config.travelTime, "TravelTime", line);
	ReadPositive(config.rackBand, "RackBand", line);
	ReadNotNegative(config.rackDeadBand, "RackDeadBand", line);
	ReadPositive(config.slipSpeed, "SlipSpeed", line);
	extract_value(config.firstPosition, "FirstPosition", line, "");
}

// FieldWeakening: the relays of the motors' field shunting (fieldweakeningrelays.h)
void readFieldWeakening(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.weakening.config};
	for (std::size_t stage = 0; stage < FieldWeakeningRelays::maxStages; ++stage)
	{
		extract_value(config.stagePlates[stage], std::format("StagePlate{}", stage + 1), line, "");
	}
	extract_value(config.blockPlate, "BlockPlate", line, "");
	ReadNotNegative(config.dropCurrent, "DropCurrent", line);
	ReadNotNegative(config.dropDelay, "DropDelay", line);
	ReadNotNegative(config.returnCurrent, "ReturnCurrent", line);
}

// the sections of values of the circuit of its own and their readers; those the models read alike are in
// groupedmaincircuit.cpp
struct ValueSection
{
	std::string_view title;
	std::string_view name;
	void (*read)(DieselElectricCircuit &, std::string const &);
};
constexpr std::string_view mainGeneratorTitle{"MainGenerator:"};
constexpr std::array valueSections{
    ValueSection{mainGeneratorTitle, "MainGenerator", &readMainGenerator},
    ValueSection{"FieldRegulator:", "FieldRegulator", &readFieldRegulator},
    ValueSection{"FieldWeakening:", "FieldWeakening", &readFieldWeakening},
};
// the section of a list of its own, and its end
constexpr std::string_view fieldRheostatTitle{"FieldRheostat:"};
constexpr std::string_view fieldRheostatEnd{"END-FRH"};

ValueSection const *findValueSection(std::string const &line)
{
	auto const found{std::ranges::find_if(valueSections, [&line](ValueSection const &entry) { return line.starts_with(entry.title); })};
	return found == valueSections.end() ? nullptr : std::to_address(found);
}

// the two latches of the relays of the field shunting as one number: 1 no stage gone out yet, 2 a stage held out by the
// current. a snapshot of an earlier build of the ST43 has only the first
double weakeningFlags(FieldWeakeningRelays::State const &state)
{
	return (state.firstDrop ? 1.0 : 0.0) + (state.held ? 2.0 : 0.0);
}

FieldWeakeningRelays::State weakeningOf(double const stage, double const timer, double const flags)
{
	auto const latches{static_cast<int>(flags)};
	return {.stage = static_cast<int>(stage), .timer = timer, .firstDrop = (latches % 2) != 0, .held = latches >= 2};
}

} // namespace

void physics::st43::ReadMainGenerator(CompoundGenerator &generator, std::string const &line)
{
	auto &config{generator.config};
	config.enabled = true;
	ReadPositive(config.ratedSpeed, "RatedSpeed", line);
	ReadPositive(config.gearRatio, "GearRatio", line);
	ReadPositive(config.gearEfficiency, "GearEff", line);
	extract_value(config.emfResidual, "EmfResidual", line, "");
	ReadPositive(config.emfSaturation, "EmfSat", line);
	ReadPositive(config.emfKnee, "EmfKnee", line);
	ReadNotNegative(config.emfSlope, "EmfSlope", line);
	ReadNotNegative(config.shuntTurns, "ShuntTurns", line);
	ReadNotNegative(config.seriesTurns, "SeriesTurns", line);
	ReadNotNegative(config.armatureResistance, "ArmatureRes", line);
	extract_value(config.armatureTemperature, "ArmatureTemp", line, "");
	ReadNotNegative(config.brushDrop, "BrushDrop", line);
	ReadPositive(config.fieldResistance, "FieldRes", line);
	extract_value(config.fieldTemperature, "FieldTemp", line, "");
	ReadNotNegative(config.fieldTime, "FieldTime", line);
	ReadNotNegative(config.dampingResistance, "DampingRes", line);
	ReadNotNegative(config.fixedResistance, "FixedRes", line);
	ReadNotNegative(config.startResistance1, "StartRes1", line);
	ReadNotNegative(config.startResistance2, "StartRes2", line);
	ReadNotNegative(config.groupOutResistance, "GroupOutRes", line);
	ReadPositive(config.fieldVoltage, "FieldVoltage", line);
	ReadNotNegative(config.fieldVoltageSpeed, "FieldVoltageSpeed", line);
	ReadNotNegative(config.shuntResistance, "ShuntRes", line);
	ReadNotNegative(config.shuntTime, "ShuntTime", line);
	ReadNotNegative(config.constantLoss, "ConstLoss", line);
	ReadPositive(config.temperatureRise, "TempRise", line);
	ReadPositive(config.ratedCurrent, "RatedCurrent", line);
	ReadPositive(config.thermalTime, "ThermalTime", line);
	// the generator excited by an exciter, the SM41's (sm41/dieselcircuit.h)
	ReadNotNegative(config.armatureReactionSquare, "ArmatureReactionSq", line);
	extract_value(config.windingsFollowArmature, "WindingsFollowArmature", line, "");
	ReadNotNegative(config.shuntWindingResistance, "ShuntWindingRes", line);
	ReadNotNegative(config.shuntOpenResistance, "ShuntOpenRes", line);
	ReadNotNegative(config.seriesWindingResistance, "SeriesWindingRes", line);
	ReadNotNegative(config.heatResistance, "HeatRes", line);
}

bool physics::st43::MainCircuit::Decides(std::string_view const line)
{
	return line.starts_with(mainGeneratorTitle);
}

physics::DieselElectricMainCircuit::Section physics::st43::MainCircuit::SectionOf(std::string const &line)
{
	if (auto const *section{findValueSection(line)}; section != nullptr)
	{
		return {.kind = SectionKind::values, .name = section->name};
	}
	if (auto const shared{SharedSectionName(line)}; false == shared.empty())
	{
		return {.kind = SectionKind::values, .name = shared};
	}
	if (line.starts_with(fieldRheostatTitle) || IsLoadSchedule(line))
	{
		return {.kind = SectionKind::list};
	}
	return {};
}

void physics::st43::MainCircuit::ReadSection(std::string const &line)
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
	if (line.starts_with(fieldRheostatTitle))
	{
		list = List::fieldRheostat;
		circuit.regulator.config.steps.clear();
	}
	else if (IsLoadSchedule(line))
	{
		list = List::loadSchedule;
		circuit.config.schedule.clear();
	}
}

bool physics::st43::MainCircuit::EndsList(std::string_view const line)
{
	return line.starts_with(fieldRheostatEnd) || EndsLoadSchedule(line);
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
		readLoadScheduleRow(parser);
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
	return missingOfVehicle(vehicle);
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

// the field regulator holds the load of the engine at the position through the excitation of the generator, the groups
// of motors take their currents from the generator each at the speeds of its own wheelsets
void physics::st43::MainCircuit::Update(Inputs const &in)
{
	circuit.Update(circuitInputs(in));
}

std::vector<double> physics::st43::MainCircuit::SaveNumbers() const
{
	auto const state{circuit.Save()};
	std::vector numbers{state.generator.fieldCurrent, state.generator.shuntCurrent, state.generator.temperature, state.regulator,
	                    static_cast<double>(state.weakening.stage), state.weakening.timer, weakeningFlags(state.weakening)};
	addSharedNumbers(numbers);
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
	state.weakening = weakeningOf(numbers[4], numbers[5], numbers[6]);
	ReadSharedNumbers(numbers.subspan(ownScalars), state.shared);
	circuit.Restore(state);
}
