/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/st44/maincircuit.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <format>
#include <numbers>
#include <numeric>

#include "physics/components/dieselgovernor.h"
#include "physics/components/fizvalues.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"

namespace
{

using physics::fiz::ReadNotNegative;
using physics::fiz::ReadPositive;
using physics::st44::SelectiveExcitation;
using physics::st44::TractionCircuit;

constexpr std::string_view excitationTitle{"DEExcitation:"};
constexpr std::string_view motorsTitle{"DEMotors:"};
constexpr std::string_view settingsTitle{"DEExcitationSettings:"};
constexpr std::string_view settingsEnd{"END-DXS"};

// DEExcitation: the excitation of the generator by an amplistat and its selective node, the load regulator by the core
// of the inductive transmitter, the exciter, the field and the electromotive force of the generator, the emergency
// excitation (selectiveexcitation.h). SelectiveExcitation=Yes switches it on
void readExcitation(SelectiveExcitation &excitation, std::string const &line)
{
	auto &config{excitation.config};
	extract_value(config.enabled, "SelectiveExcitation", line, "");
	ReadPositive(config.currentRatio, "CurrentRatio", line);
	ReadPositive(config.slope, "Slope", line);
	extract_value(config.settingA, "SettingA", line, "");
	ReadNotNegative(config.settingB, "SettingB", line);
	extract_value(config.settingFromPosition, "SettingFromPosition", line, "");
	ReadNotNegative(config.regulator.share, "RegulatingShare", line);
	extract_value(config.regulator.fromPosition, "RegulatorFromPosition", line, "");
	ReadNotNegative(config.regulator.time, "RegulatorTime", line);
	ReadNotNegative(config.regulator.deadBand, "RegulatorDeadBand", line);
	ReadNotNegative(config.amplistat.outputMin, "AmplistatMin", line);
	ReadPositive(config.amplistat.outputMax, "AmplistatMax", line);
	ReadNotNegative(config.amplistat.bias, "AmplistatBias", line);
	ReadPositive(config.amplistat.gain, "AmplistatGain", line);
	ReadPositive(config.amplistat.time, "AmplistatTime", line);
	ReadNotNegative(config.stabiliser.gain, "StabilisingGain", line);
	ReadPositive(config.stabiliser.time, "StabilisingTime", line);
	ReadPositive(config.exciter.magnetisingTurns, "MagnetisingTurns", line);
	ReadNotNegative(config.exciter.demagnetisingTurns, "DemagnetisingTurns", line);
	ReadNotNegative(config.exciter.demagnetisingCurrent, "DemagnetisingCurrent", line);
	ReadPositive(config.exciter.emf, "ExciterEmf", line);
	ReadPositive(config.exciter.ampereTurns, "ExciterAT", line);
	ReadPositive(config.exciter.rpm, "ExciterRpm", line);
	ReadPositive(config.exciter.ratio, "ExciterRatio", line);
	ReadNotNegative(config.exciter.resistance, "ExciterRes", line);
	ReadPositive(config.fieldResistance, "GenFieldRes", line);
	ReadPositive(config.fieldTime, "GenFieldTimeConst", line);
	ReadNotNegative(config.emfA, "EmfA", line);
	ReadPositive(config.emfB, "EmfB", line);
	ReadNotNegative(config.emfC, "EmfC", line);
	ReadPositive(config.generatorRpm, "GenRpm", line);
	ReadNotNegative(config.emergency.low, "EmergencyLow", line);
	ReadNotNegative(config.emergency.high, "EmergencyHigh", line);
	extract_value(config.emergency.lowPositions, "EmergencyLowPositions", line, "");
}

// DEMotors: the main circuit with a branch for each motor (tractioncircuit.h); FieldShare holds the field at the stages
// of shunting from the first, separated by |, or ShuntRes the resistances of their shunts
void readMotors(TractionCircuit &motors, std::string const &line)
{
	auto &config{motors.config};
	config.enabled = true;
	ReadPositive(config.flux.a, "FluxA", line);
	ReadPositive(config.flux.b, "FluxB", line);
	ReadNotNegative(config.flux.c, "FluxC", line);
	if (auto const shares{extract_value("FieldShare", line)}; false == shares.empty())
	{
		auto const fields{Split(shares, '|')};
		for (std::size_t i = 0; i < fields.size() && i + 1 < config.fieldShare.size(); ++i)
		{
			config.fieldShare[i + 1] = std::clamp(std::atof(fields[i].c_str()), 0.01, 1.0);
		}
	}
	// ShuntRes: the resistances of the shunts of the stages [ohm], the share then from them and the heat of the field
	if (auto const shunts{extract_value("ShuntRes", line)}; false == shunts.empty())
	{
		auto const fields{Split(shunts, '|')};
		for (std::size_t i = 0; i < fields.size() && i + 1 < config.shuntResistance.size(); ++i)
		{
			config.shuntResistance[i + 1] = std::max(std::atof(fields[i].c_str()), 0.0);
		}
	}
	ReadPositive(config.armatureResistance, "ArmatureRes", line);
	ReadNotNegative(config.fieldResistance, "FieldRes", line);
	ReadPositive(config.inductance, "Inductance", line);
	ReadNotNegative(config.brushDrop, "BrushDrop", line);
	ReadNotNegative(config.constantLoss, "ConstantLoss", line);
	ReadPositive(config.minLossRpm, "MinLossRpm", line);
	ReadNotNegative(config.generatorResistance, "GenArmatureRes", line);
	ReadNotNegative(config.generatorBrushDrop, "GenBrushDrop", line);
	ReadNotNegative(config.generatorConstantLoss, "GenConstantLoss", line);
	ReadPositive(config.generatorRpm, "GenRatedRpm", line);
	ReadNotNegative(config.motorCapacity, "MotorHeatCapacity", line);
	ReadPositive(config.motorTime, "MotorHeatTime", line);
	ReadNotNegative(config.generatorCapacity, "GenHeatCapacity", line);
	ReadNotNegative(config.generatorConductance, "GenHeatConductance", line);
	ReadNotNegative(config.slipRelay.voltage, "SlipRelayVoltage", line);
	ReadNotNegative(config.slipRelay.dropout, "SlipRelayReturn", line);
}

} // namespace

bool physics::st44::MainCircuit::Decides(std::string_view const line)
{
	return line.starts_with(excitationTitle) || line.starts_with(motorsTitle) || line.starts_with(settingsTitle);
}

physics::DieselElectricMainCircuit::Section physics::st44::MainCircuit::FindSection(std::string const &line) const
{
	using enum SectionKind;
	if (line.starts_with(excitationTitle))
	{
		return {.kind = values, .name = "DEExcitation"};
	}
	if (line.starts_with(motorsTitle))
	{
		return {.kind = values, .name = "DEMotors"};
	}
	if (line.starts_with(settingsTitle))
	{
		return {.kind = list};
	}
	return {};
}

bool physics::st44::MainCircuit::IsListEnd(std::string const &line) const
{
	return line.starts_with(settingsEnd);
}

void physics::st44::MainCircuit::ReadSection(std::string const &line)
{
	if (line.starts_with(excitationTitle))
	{
		readExcitation(excitation, line);
	}
	else if (line.starts_with(motorsTitle))
	{
		readMotors(motors, line);
	}
	else if (line.starts_with(settingsTitle))
	{
		settingsList = true;
		listLine = 0;
	}
}

// a row of DEExcitationSettings: the position, the setting of the amplistat [V] where the position has no tachometric
// setting (0 elsewhere), the shaft power the load regulator holds [kW], and optionally that running on part of the motors
void physics::st44::MainCircuit::ReadListRow(std::string const &line)
{
	if (false == settingsList)
	{
		return;
	}
	cParser parser(line);
	if (false == parser.getTokens(3, false))
	{
		WriteLog(std::format("Read DEExcitationSettings: arguments missing in line {}", listLine + 1));
		return;
	}
	++listLine;
	int position{0};
	double setting{0.0};
	double power{0.0};
	parser >> position >> setting >> power;
	if (position < 0 || position >= static_cast<int>(setPower.size()))
	{
		WriteLog(std::format("Read DEExcitationSettings: position {} out of range in line {}", position, listLine));
		return;
	}
	excitation.config.lowSettings[position] = std::max(setting, 0.0);
	setPower[position] = std::max(power, 0.0);
	if (true == parser.getTokens(1, false))
	{
		double emergency{0.0};
		parser >> emergency;
		setPowerEmergency[position] = std::max(emergency, 0.0);
	}
}

void physics::st44::MainCircuit::Complete(Definition const &vehicle)
{
	motorCount = std::min(static_cast<std::size_t>(std::max(vehicle.wheelsets, 0)), DieselElectricMainCircuit::maxMotors);
	if (motors.config.slipRelay.dropout <= 0.0 || motors.config.slipRelay.dropout > 1.0)
	{
		WriteLog(std::format("DEMotors: SlipRelayReturn={} is not over 0 and up to 1, 0.85 taken", motors.config.slipRelay.dropout));
		motors.config.slipRelay.dropout = 0.85;
	}
	if (auto &config{excitation.config}; config.amplistat.outputMin > config.amplistat.outputMax)
	{
		// the amplistat's output is held between them, which needs the least not over the most
		SelectiveExcitation::Config const defaults;
		WriteLog(std::format("DEExcitation: AmplistatMin={} is over AmplistatMax={}, the defaults {} and {} taken", config.amplistat.outputMin, config.amplistat.outputMax, defaults.amplistat.outputMin,
		                     defaults.amplistat.outputMax));
		config.amplistat.outputMin = defaults.amplistat.outputMin;
		config.amplistat.outputMax = defaults.amplistat.outputMax;
	}
	if (false == excitation.config.enabled && false == motors.config.enabled)
	{
		return;
	}
	// the amplistat and the circuit of each motor work only together, and the load regulator by the governor's rack
	std::string missing;
	auto const need{[&missing](bool const has, std::string_view const what) {
		if (false == has)
		{
			missing += missing.empty() ? std::string{what} : std::format(", {}", what);
		}
	}};
	need(excitation.config.enabled, "DEExcitation: with SelectiveExcitation=Yes");
	need(motors.config.enabled, "DEMotors:");
	need(vehicle.governor, "DieselTorqueModel=Yes");
	need(vehicle.positions > 0 && vehicle.positions < static_cast<int>(setPower.size()) && setPower[vehicle.positions] > 0.0, "DEExcitationSettings: up to the last position");
	if (false == missing.empty())
	{
		WriteLog(std::format("DEExcitation: the excitation by the amplistat needs {}, the vehicle runs without it", missing));
		excitation.config.enabled = false;
		motors.config.enabled = false;
	}
}

double physics::st44::MainCircuit::SetPower(int const position, bool const partMotors) const
{
	if (position <= 0 || position >= static_cast<int>(setPower.size()))
	{
		return 0.0;
	}
	if (partMotors && setPowerEmergency[position] > 0.0)
	{
		return setPowerEmergency[position];
	}
	return setPower[position];
}

// the field of the generator after the amplistat and its exciter, the current of each motor on its own wheelset
void physics::st44::MainCircuit::Update(Inputs const &in)
{
	revolutions = in.engineRevolutions;
	auto const engineRpm{60.0 * in.engineRevolutions};
	auto const position{in.position};
	auto const circuitClosed{in.lineContactors};
	// the revolutions set for the position by WWList [rpm]
	auto const positionRpm{position >= 0 && static_cast<std::size_t>(position) < in.positionRevolutions.size() ? in.positionRevolutions[static_cast<std::size_t>(position)] : 0.0};
	// what takes the excitation away: the overspeed relay or the security system, the slip relays, and what the vehicle
	// holds it off by: the pressure switch of the brake pipe (RDW), the oil pressure (RDM2), the load taken off by the
	// temperatures
	auto const excited{circuitClosed && false == in.excitationCut && false == motors.IsSlipping() && false == in.excitationHeld};
	auto const *governor{in.governor};
	auto setRack{-1.0};
	if (governor != nullptr && governor->IsEngaged() && position > 0 && positionRpm > 0.0)
	{
		// the rack the plunger of the load regulator is set to: that holding the set shaft power at the revolutions of the
		// position, the engine's own needs in it, with GeneratorEff=1 and AuxiliaryPower=0 as the ST44 takes them
		setRack = governor->SteadyRack(positionRpm / 60.0, SetPower(position, in.partMotors) * governor->config.generatorEfficiency);
	}
	SelectiveExcitation::Inputs const inputs{
	    .position = excited ? position : 0,
	    .engineRpm = engineRpm,
	    .positionRpm = positionRpm,
	    .voltage = motors.Voltage(),
	    .current = motors.Current(),
	    .excited = excited,
	    .emergency = in.emergencyExcitation,
	    .fieldTemperature = motors.GeneratorTemperature(),
	    .rack = governor != nullptr ? governor->Rack() : 0.0,
	    .setRack = setRack,
	    .dt = in.dt,
	};
	auto const emf{excitation.Update(inputs)};
	// the line contactors of the motors, those running on part of the motors left out
	std::array<bool, DieselElectricMainCircuit::maxMotors> closed{};
	for (std::size_t k = 0; k < motorCount; ++k)
	{
		closed[k] = circuitClosed && static_cast<int>(k) < in.poweredAxles;
	}
	TractionCircuit::Inputs const circuit{
	    .emf = emf,
	    .closed = std::span<bool const>(closed.data(), motorCount),
	    .omega = std::span<double const>(in.motorOmega).first(motorCount),
	    .stage = in.stage,
	    .ambient = in.ambient + 5.0,
	    .dt = in.dt,
	};
	motors.Update(circuit);
	stage = in.stage;
}

double physics::st44::MainCircuit::GreatestMotorCurrent() const
{
	auto const currents{motors.Currents()};
	return currents.empty() ? 0.0 : std::ranges::max(currents);
}

double physics::st44::MainCircuit::AmmeterCurrent(int /*ammeter*/) const
{
	return std::fabs(motors.Current());
}

double physics::st44::MainCircuit::MotorMoment(std::size_t const index) const
{
	auto const moments{motors.Moments()};
	return index < moments.size() ? moments[index] : 0.0;
}

double physics::st44::MainCircuit::ShaftPowerAt(double const engineRevolutions) const
{
	auto const omega{2.0 * std::numbers::pi * engineRevolutions};
	return motors.GeneratorMoment(omega) * omega;
}

double physics::st44::MainCircuit::ExciterPower() const
{
	return excitation.ExciterPower();
}

double physics::st44::MainCircuit::ShaftPower() const
{
	return ShaftPowerAt(revolutions) + (revolutions > 0.0 ? ExciterPower() : 0.0);
}

double physics::st44::MainCircuit::ShareForce(std::span<double> const forces, int const poweredAxles) const
{
	auto const powered{static_cast<std::size_t>(std::max(poweredAxles, 0))};
	if (powered == 0 || powered > std::min(motorCount, forces.size()))
	{
		return 0.0;
	}
	auto const shared{std::accumulate(forces.begin(), forces.begin() + static_cast<std::ptrdiff_t>(powered), 0.0)};
	if (std::abs(shared) <= 1e-9)
	{
		return 0.0;
	}
	std::fill(forces.begin() + static_cast<std::ptrdiff_t>(powered), forces.end(), 0.0);
	return shared;
}

void physics::st44::MainCircuit::SetTemperatureForTest(double const value)
{
	auto state{motors.Save()};
	std::ranges::fill(state.temperatures, value);
	state.generatorTemperature = value;
	motors.Restore(state);
}

std::vector<double> physics::st44::MainCircuit::SaveNumbers() const
{
	auto const amplistat{excitation.Save()};
	auto const circuit{motors.Save()};
	std::vector numbers{amplistat.output, amplistat.fieldCurrent, amplistat.exciterVoltage, amplistat.stabilising, amplistat.core,
	                    circuit.generatorTemperature, circuit.slipping ? 1.0 : 0.0, static_cast<double>(circuit.currents.size())};
	numbers.insert(numbers.end(), circuit.currents.begin(), circuit.currents.end());
	numbers.insert(numbers.end(), circuit.temperatures.begin(), circuit.temperatures.end());
	numbers.insert(numbers.end(), {circuit.voltage, circuit.current, circuit.emf});
	return numbers;
}

physics::DieselElectricMainCircuit::Numbers physics::st44::MainCircuit::NumbersOf(std::span<double const> const numbers) const
{
	if (numbers.size() < excitationNumbers + circuitScalars)
	{
		return {};
	}
	// the count of the motors, a whole number of them
	auto const count{numbers[excitationNumbers + 2]};
	if (false == (count >= 0.0 && count <= static_cast<double>(TractionCircuit::maxMotors) && count == std::floor(count)))
	{
		return {};
	}
	auto const size{excitationNumbers + circuitScalars + 2 * static_cast<std::size_t>(count) + generatorNumbers};
	if (numbers.size() < size)
	{
		return {};
	}
	return {.count = size, .whole = true};
}

void physics::st44::MainCircuit::RestoreNumbers(std::span<double const> const numbers)
{
	excitation.Restore({numbers[0], numbers[1], numbers[2], numbers[3], numbers[4]});
	auto const rest{numbers.subspan(excitationNumbers)};
	auto const count{static_cast<std::size_t>(rest[2])};
	auto const currents{rest.subspan(circuitScalars, count)};
	auto const temperatures{rest.subspan(circuitScalars + count, count)};
	auto const generator{rest.subspan(circuitScalars + 2 * count, generatorNumbers)};
	TractionCircuit::State state;
	state.generatorTemperature = rest[0];
	state.slipping = rest[1] != 0.0;
	state.currents.assign(currents.begin(), currents.end());
	state.temperatures.assign(temperatures.begin(), temperatures.end());
	state.voltage = generator[0];
	state.current = generator[1];
	state.emf = generator[2];
	motors.Restore(state);
}
