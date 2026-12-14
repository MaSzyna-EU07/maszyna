/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/sm41/maincircuit.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <optional>
#include <utility>

#include "physics/components/fizvalues.h"
#include "physics/components/st43/maincircuit.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"

namespace
{

using physics::fiz::ReadNotNegative;
using physics::fiz::ReadPositive;
using physics::fiz::ReadShare;
using physics::CurvePoint;
using physics::sm41::DieselElectricCircuit;
using physics::sm41::MotorGroups;

// MainGenerator: the main generator by its windings, excited by the exciter (st43/compoundgenerator.h): the ST43's reader
void readMainGenerator(DieselElectricCircuit &circuit, std::string const &line)
{
	physics::st43::ReadMainGenerator(circuit.generator, line);
}

// Exciter: the exciter of the main generator with its three windings and their circuits (exciterregulation.h)
void readExciter(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.excitation.config};
	ReadPositive(config.gearRatio, "GearRatio", line);
	ReadPositive(config.ratedSpeed, "RatedSpeed", line);
	ReadNotNegative(config.armatureResistance, "ArmatureRes", line);
	ReadPositive(config.separateResistance, "SeparateRes", line);
	ReadPositive(config.shuntResistance, "ShuntRes", line);
	ReadNotNegative(config.shuntTurns, "ShuntTurns", line);
	ReadNotNegative(config.seriesConductance, "SeriesConductance", line);
	ReadNotNegative(config.fieldTime, "FieldTime", line);
	ReadNotNegative(config.rectifierDrop, "RectifierDrop", line);
	ReadPositive(config.potentiometer, "Potentiometer", line);
	ReadNotNegative(config.separateSeriesResistor, "SeparateSeriesRes", line);
	ReadNotNegative(config.slipResistor, "SlipRes", line);
	ReadNotNegative(config.shuntSeriesResistor, "ShuntSeriesRes", line);
	ReadPositive(config.feedbackResistor, "FeedbackRes", line);
	ReadNotNegative(config.shuntOpenResistor, "ShuntOpenRes", line);
	ReadPositive(config.efficiency, "Efficiency", line);
	ReadPositive(config.batteryVoltage, "BatteryVoltage", line);
	extract_value(circuit.ownConfig.slipResetPosition, "SlipResetPosition", line, "");
}

// PileRegulator: the carbon-pile regulator of the exciter and the tachogenerator feeding its coil (exciterregulation.h)
void readPileRegulator(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.excitation.config};
	ReadPositive(config.balanceCurrent, "BalanceCurrent", line);
	ReadPositive(config.travelTime, "TravelTime", line);
	ReadNotNegative(config.compliance, "Compliance", line);
	ReadPositive(config.pileMinResistance, "PileMinRes", line);
	ReadPositive(config.pileMaxResistance, "PileMaxRes", line);
	ReadPositive(config.tachoResistance, "TachoRes", line);
}

// FieldShunting: the field shunting let in by the current of the generator's separate winding and taken out by a thermal
// relay (fieldshuntsequence.h)
void readFieldShunting(DieselElectricCircuit &circuit, std::string const &line)
{
	auto &config{circuit.shunting.config};
	ReadNotNegative(config.pickupCurrent, "PickupCurrent", line);
	ReadShare(config.returnShare, "ReturnShare", line, true);
	ReadNotNegative(config.delay, "Delay", line);
	ReadNotNegative(config.nextDelay, "NextDelay", line);
	ReadNotNegative(config.tripCurrent, "TripCurrent", line);
	ReadPositive(config.tripTime, "TripTime", line);
	ReadPositive(config.thermalTime, "ThermalTime", line);
	ReadNotNegative(config.tripCurrentOneGroup, "TripCurrentOneGroup", line);
	ReadShare(config.resetHeat, "ResetHeat", line, true);
	extract_value(config.enginePosition, "EnginePosition", line, "");
}

// the sections of values of the circuit of its own and their readers; those the models read alike are in
// groupedmaincircuit.cpp
struct ValueSection
{
	std::string_view title;
	std::string_view name;
	void (*read)(DieselElectricCircuit &, std::string const &);
};
constexpr std::string_view exciterTitle{"Exciter:"};
constexpr std::array valueSections{
    ValueSection{"MainGenerator:", "MainGenerator", &readMainGenerator},
    ValueSection{exciterTitle, "Exciter", &readExciter},
    ValueSection{"PileRegulator:", "PileRegulator", &readPileRegulator},
    ValueSection{"FieldShunting:", "FieldShunting", &readFieldShunting},
};

ValueSection const *findValueSection(std::string const &line)
{
	auto const found{std::ranges::find_if(valueSections, [&line](ValueSection const &entry) { return line.starts_with(entry.title); })};
	return found == valueSections.end() ? nullptr : &*found;
}

// the numbers of a row of a list, as many as it has
std::vector<double> rowNumbers(std::string const &line)
{
	std::vector<double> numbers;
	cParser parser(line);
	while (parser.getTokens(1, false))
	{
		auto number{0.0};
		parser >> number;
		numbers.emplace_back(number);
	}
	return numbers;
}

// a point of a measured curve from a row of two numbers, kept in the order of its first one; whether it was one
bool readCurvePoint(std::vector<CurvePoint> &curve, std::vector<double> const &numbers)
{
	if (numbers.size() < 2)
	{
		return false;
	}
	if (std::ranges::any_of(curve, [&numbers](CurvePoint const &each) { return each.x == numbers[0]; }))
	{
		// two points at the same place would make a step no curve has
		return false;
	}
	curve.insert(std::ranges::upper_bound(curve, numbers[0], {}, &CurvePoint::x), CurvePoint{numbers[0], numbers[1]});
	return true;
}

double flag(bool const value)
{
	return value ? 1.0 : 0.0;
}

// the sections of lists, and their ends
struct ListTitles
{
	std::string_view title;
	std::string_view end;
};
constexpr std::array listSections{
    ListTitles{"GeneratorMagnetisation:", "END-GM"}, ListTitles{"GeneratorIronLoss:", "END-GIL"}, ListTitles{"ExciterMagnetisation:", "END-EXM"},
    ListTitles{"TachoGenerator:", "END-TG"},         ListTitles{"ExcitationSteps:", "END-EXS"},
};

// the list the line begins: its place in listSections, or none
std::optional<std::size_t> listOf(std::string const &line)
{
	auto const found{std::ranges::find_if(listSections, [&line](ListTitles const &entry) { return line.starts_with(entry.title); })};
	return found == listSections.end() ? std::nullopt : std::optional{static_cast<std::size_t>(found - listSections.begin())};
}

} // namespace

bool physics::sm41::MainCircuit::Decides(std::string const &line)
{
	return line.starts_with(exciterTitle);
}

physics::DieselElectricMainCircuit::Section physics::sm41::MainCircuit::SectionOf(std::string const &line)
{
	if (auto const *section{findValueSection(line)}; section != nullptr)
	{
		return {.kind = SectionKind::values, .name = section->name};
	}
	if (auto const shared{SharedSectionName(line)}; false == shared.empty())
	{
		return {.kind = SectionKind::values, .name = shared};
	}
	if (listOf(line))
	{
		return {.kind = SectionKind::list};
	}
	return {};
}

bool physics::sm41::MainCircuit::EndsList(std::string const &line)
{
	return std::ranges::any_of(listSections, [&line](ListTitles const &entry) { return line.starts_with(entry.end); });
}

void physics::sm41::MainCircuit::ReadSection(std::string const &line)
{
	if (auto const *section{findValueSection(line)}; section != nullptr)
	{
		section->read(circuit, line);
		return;
	}
	if (readSharedSection(line))
	{
		if (line.starts_with("MotorGroups:"))
		{
			ReadShare(circuit.ownConfig.oneGroupRack, "OneGroupRack", line, false);
		}
		return;
	}
	// a list given again replaces the one before
	listLine = 0;
	auto const found{listOf(line)};
	list = found ? static_cast<List>(*found + 1) : List::none;
	switch (list)
	{
	case List::generatorMagnetisation:
		circuit.generator.config.magnetisation.clear();
		break;
	case List::generatorIronLoss:
		circuit.generator.config.ironLoss.clear();
		break;
	case List::exciterMagnetisation:
		circuit.excitation.config.magnetisation.clear();
		break;
	case List::tachoGenerator:
		circuit.excitation.config.tachoFlux.clear();
		break;
	case List::excitationSteps:
		circuit.excitation.config.steps.clear();
		break;
	default:
		break;
	}
}

void physics::sm41::MainCircuit::ReadListRow(std::string const &line)
{
	if (list == List::none)
	{
		return;
	}
	auto const numbers{rowNumbers(line)};
	++listLine;
	auto read{false};
	switch (list)
	{
	case List::generatorMagnetisation:
		read = readCurvePoint(circuit.generator.config.magnetisation, numbers);
		break;
	case List::generatorIronLoss:
		read = readCurvePoint(circuit.generator.config.ironLoss, numbers);
		break;
	case List::exciterMagnetisation:
		read = readCurvePoint(circuit.excitation.config.magnetisation, numbers);
		break;
	case List::tachoGenerator:
		read = readCurvePoint(circuit.excitation.config.tachoFlux, numbers);
		break;
	case List::excitationSteps:
		// the line contactors closed, the excitation on, the resistance of the potentiometer under its tap [ohm], the bias
		// current of the regulator [A]
		if (numbers.size() >= 4 && numbers[2] >= 0.0)
		{
			circuit.excitation.config.steps.emplace_back(numbers[0] != 0.0, numbers[1] != 0.0, numbers[2], numbers[3]);
			read = true;
		}
		break;
	default:
		break;
	}
	if (false == read)
	{
		WriteLog(std::format("Read {}: line {} left out, its numbers are missing or out of range", listSections[static_cast<std::size_t>(list) - 1].title, listLine));
	}
}

std::string physics::sm41::MainCircuit::exciterMissing(Definition const &vehicle) const
{
	auto const &exciter{circuit.excitation.config};
	auto const &generator{circuit.generator.config};
	// the values its circuits divide by, and what the rest of the circuit needs of them
	std::array const required{
	    std::pair{exciter.tachoResistance <= 0.0, "TachoRes in PileRegulator:"},
	    std::pair{exciter.pileMinResistance <= 0.0 || exciter.pileMaxResistance < exciter.pileMinResistance, "PileMinRes over 0 and PileMaxRes not under it in PileRegulator:"},
	    std::pair{exciter.separateSeriesResistor <= 0.0, "SeparateSeriesRes in Exciter:"},
	    std::pair{exciter.shuntSeriesResistor + exciter.feedbackResistor <= 0.0, "ShuntSeriesRes or FeedbackRes in Exciter:"},
	    std::pair{generator.fieldResistance <= 0.0, "FieldRes in MainGenerator:"},
	    std::pair{generator.magnetisation.size() < 2 && generator.emfSaturation <= 0.0, "GeneratorMagnetisation: or EmfSat in MainGenerator:"},
	    std::pair{circuit.shunting.IsDefined() && circuit.shunting.config.enginePosition <= 0, "EnginePosition in FieldShunting:"}};
	if (auto const missed{std::ranges::find_if(required, [](auto const &each) { return each.first; })}; missed != required.end())
	{
		return missed->second;
	}
	if (auto const rows{static_cast<std::size_t>(vehicle.positions) + 1}; exciter.steps.size() != rows || vehicle.fillSteps != rows)
	{
		return std::format("a row of ExcitationSteps: and of DieselFillSteps: for each position from 0 to {}", vehicle.positions);
	}
	if (exciter.steps.front().contactors)
	{
		return "the line contactors of ExcitationSteps: open on position 0";
	}
	return {};
}

std::string physics::sm41::MainCircuit::missing(Definition const &vehicle) const
{
	if (false == vehicle.dieselElectric)
	{
		return "EngineType=DieselElectric";
	}
	if (false == circuit.IsDefined())
	{
		return "TractionMotor:, MotorGroups: and Exciter: with its tables";
	}
	if (false == vehicle.governor)
	{
		return "DieselTorqueModel=Yes";
	}
	// the fields ahead of the armatures are worked out for two groups, a group to a bogie
	if (auto const &groups{circuit.groups}; groups.HasFieldsAhead() && (groups.config.groups != 2 || false == groups.config.byBogie))
	{
		return "two groups with ByBogie=Yes in MotorGroups: for FieldShuntRes or BridgeRes";
	}
	// the regulator of the exciter holds the revolutions of the position against the stop of the governor's rack
	if (vehicle.fillSteps == 0)
	{
		return "GovernorDroop and DieselFillSteps:";
	}
	if (auto what{exciterMissing(vehicle)}; false == what.empty())
	{
		return what;
	}
	if (static_cast<int>(circuit.groups.Motors()) != vehicle.poweredAxles)
	{
		return std::format("as many motors in MotorGroups: as powered axles, {}", vehicle.poweredAxles);
	}
	return {};
}

void physics::sm41::MainCircuit::Complete(Definition const &vehicle)
{
	if (false == circuit.generator.config.enabled)
	{
		return;
	}
	if (auto const what{missing(vehicle)}; false == what.empty())
	{
		// the governor's keys are the engine's: they act whether the circuit does or not
		WriteLog(std::format("MainGenerator: the main circuit needs {}, the vehicle runs without it (the keys of its engine's governor, such as GovernorDroop, DieselFillSteps:, DieselPartLoad: and CompressorShaftPower, still act)", what));
		circuit.generator.config.enabled = false;
	}
}

// the positions close the line contactors and the relays of the excitation, the regulator of the exciter holds the
// revolutions of the engine at those of the position, the groups of motors take their currents from the generator each at
// the speeds of its own wheelsets
void physics::sm41::MainCircuit::Update(Inputs const &in)
{
	DieselElectricCircuit::Inputs inputs{sharedInputs(in)};
	inputs.batteryVoltage = circuit.excitation.config.batteryVoltage;
	circuit.Update(inputs);
}

std::vector<double> physics::sm41::MainCircuit::SaveNumbers() const
{
	auto const state{circuit.Save()};
	auto const &exciter{state.excitation};
	auto const &shunting{state.shunting};
	auto const &groups{state.shared.groups};
	std::vector numbers{state.generator.fieldCurrent,
	                    state.generator.shuntCurrent,
	                    state.generator.temperature,
	                    exciter.stroke,
	                    exciter.excitation,
	                    exciter.shuntCurrent,
	                    exciter.feedbackVoltage,
	                    exciter.voltage,
	                    exciter.shuntBranchCurrent,
	                    flag(shunting.pickedUp),
	                    flag(shunting.running),
	                    flag(shunting.closed[0]),
	                    flag(shunting.closed[1]),
	                    shunting.timer,
	                    shunting.nextTimer,
	                    shunting.heat,
	                    flag(shunting.tripped),
	                    flag(state.slipLatched),
	                    groups.bridgeCurrent,
	                    groups.bridgeTimer};
	numbers.insert(numbers.end(), groups.fieldTemperatures.begin(), groups.fieldTemperatures.end());
	addSharedNumbers(numbers);
	return numbers;
}

physics::DieselElectricMainCircuit::Numbers physics::sm41::MainCircuit::NumbersOf(std::span<double const> const numbers) const
{
	if (numbers.size() >= stateSize + outcomeSize)
	{
		return {.count = stateSize + outcomeSize, .whole = true};
	}
	return {};
}

void physics::sm41::MainCircuit::RestoreNumbers(std::span<double const> const numbers)
{
	DieselElectricCircuit::State state;
	state.generator = {numbers[0], numbers[1], numbers[2]};
	state.excitation = {numbers[3], numbers[4], numbers[5], numbers[6], numbers[7], numbers[8]};
	state.shunting = {.pickedUp = numbers[9] != 0.0,
	                  .running = numbers[10] != 0.0,
	                  .closed = {numbers[11] != 0.0, numbers[12] != 0.0},
	                  .timer = numbers[13],
	                  .nextTimer = numbers[14],
	                  .heat = numbers[15],
	                  .tripped = numbers[16] != 0.0};
	state.slipLatched = numbers[17] != 0.0;
	auto &groups{state.shared.groups};
	groups.bridgeCurrent = numbers[18];
	groups.bridgeTimer = numbers[19];
	std::ranges::copy(numbers.subspan(ownScalars, MotorGroups::maxMotors), groups.fieldTemperatures.begin());
	ReadSharedNumbers(numbers.subspan(ownSize), state.shared);
	circuit.Restore(state);
}
