/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/br285/maincircuit.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <numbers>
#include <span>
#include <string>
#include <string_view>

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

constexpr std::string_view driveTitle{"TraxxDrive:"};
constexpr std::string_view loadLineTitle{"TraxxLoadLine:"};
constexpr std::string_view loadLineEnd{"END-TLL"};

constexpr double wattsAKilowatt{1000.0};
constexpr double metresASecondAKilometreAnHour{1.0 / 3.6};

// a key in kW or kN read into W or N: over 0 (strict), or not under 0
void readThousands(double &value, std::string_view const key, std::string const &line, bool const strict)
{
	auto thousands{value / wattsAKilowatt};
	physics::fiz::ReadLimited(thousands, key, line, strict);
	value = thousands * wattsAKilowatt;
}

// a key and the value read for it, which the circuit can't do without
struct NeededKey
{
	std::string_view key;
	double value;
};

// the keys of those the circuit needs which the file hasn't given a value over 0, by their names; empty with all given
std::string missingKeys(std::span<NeededKey const> const keys)
{
	std::string missing;
	for (auto const &[key, value] : keys)
	{
		if (value > 0.0)
		{
			continue;
		}
		missing += missing.empty() ? std::string{key} : std::format(", {}", key);
	}
	return missing;
}

// what the engine can give its shaft at the revolutions it has [W]: its moment at full fuel, no more than its air burns
// at the boost it has; none while it doesn't run by its governor
double enginePower(physics::DieselGovernor const *const governor, double const revolutions)
{
	if (governor == nullptr || false == governor->IsEngaged() || revolutions <= 0.0)
	{
		return 0.0;
	}
	auto const rpm{60.0 * revolutions};
	return std::max(0.0, std::min(governor->FuelMoment(rpm), governor->AirMoment(rpm, governor->Boost())) * 2.0 * std::numbers::pi * revolutions);
}

} // namespace

bool physics::br285::MainCircuit::Decides(std::string_view const line)
{
	return line.starts_with(driveTitle) || line.starts_with(loadLineTitle);
}

physics::DieselElectricMainCircuit::Section physics::br285::MainCircuit::SectionOf(std::string const &line)
{
	using enum SectionKind;
	if (line.starts_with(driveTitle))
	{
		return {.kind = values, .name = "TraxxDrive"};
	}
	if (line.starts_with(loadLineTitle))
	{
		return {.kind = list};
	}
	return {};
}

bool physics::br285::MainCircuit::EndsList(std::string_view const line)
{
	return line.starts_with(loadLineEnd);
}

// TraxxDrive: the envelope of the tractive force F0 [kN] + Fslope [kN per km/h] * v and Pwheel [kW] at the rims, the pace
// of the force ForceRate [kN/s], the efficiencies EtaConv and EtaMotor, the DC link Udc and UdcMin [V], the margin over
// the load line LineMargin and the power the revolutions are set ahead by Anticipation [kW], and the auxiliaries on the
// DC link AuxPower, ConverterPower, MotorFanHigh, MotorFanLow [kW] with MotorFanForce [kN]
void physics::br285::MainCircuit::ReadSection(std::string const &line)
{
	if (line.starts_with(loadLineTitle))
	{
		loadLineList = true;
		listLine = 0;
		return;
	}
	if (false == line.starts_with(driveTitle))
	{
		return;
	}
	auto &drive{controller.config};
	drive.enabled = true;
	readThousands(drive.startingForce, "F0", line, true);
	if (auto slope{0.0}; extract_value(slope, "Fslope", line, ""))
	{
		if (slope <= 0.0)
		{
			drive.forceSlope = slope * wattsAKilowatt / metresASecondAKilometreAnHour;
		}
		else
		{
			// the force of the envelope doesn't rise with the speed
			WriteLog(std::format("Fslope={} ignored: it has to be at most 0, {} kept", slope, drive.forceSlope * metresASecondAKilometreAnHour / wattsAKilowatt));
		}
	}
	readThousands(drive.wheelPower, "Pwheel", line, true);
	readThousands(drive.forceRate, "ForceRate", line, true);
	readThousands(drive.lineMargin, "LineMargin", line, false);
	readThousands(drive.anticipation, "Anticipation", line, false);
	ReadShare(config.converterEfficiency, "EtaConv", line, false);
	ReadShare(config.motorEfficiency, "EtaMotor", line, false);
	ReadPositive(link.config.ratedVoltage, "Udc", line);
	ReadNotNegative(link.config.leastVoltage, "UdcMin", line);
	readThousands(config.auxiliaryPower, "AuxPower", line, false);
	readThousands(config.converterPower, "ConverterPower", line, false);
	readThousands(config.motorFanHigh, "MotorFanHigh", line, false);
	readThousands(config.motorFanLow, "MotorFanLow", line, false);
	readThousands(config.motorFanForce, "MotorFanForce", line, false);
}

// a row of TraxxLoadLine: the share of the rated power of the engine and the revolutions it is given at [rpm]
void physics::br285::MainCircuit::ReadListRow(std::string const &line)
{
	if (false == loadLineList)
	{
		return;
	}
	++listLine;
	cParser parser(line);
	if (false == parser.getTokens(2, false))
	{
		WriteLog(std::format("Read TraxxLoadLine: arguments missing in line {}", listLine));
		return;
	}
	LoadLine::Point point;
	parser >> point.share >> point.rpm;
	controller.config.loadLine.points.push_back(point);
}

void physics::br285::MainCircuit::Complete(Definition const &vehicle)
{
	loadLineList = false;
	motorCount = std::min(static_cast<std::size_t>(std::max(vehicle.poweredAxles, 0)), DieselElectricMainCircuit::maxMotors);
	gearEfficiency = vehicle.transmissionEfficiency;
	momentArm = vehicle.transmissionRatio > 0.0 ? 0.5 * vehicle.wheelDiameter / vehicle.transmissionRatio : 0.0;
	std::string missing;
	auto const need{[&missing](bool const has, std::string_view const what) {
		if (false == has)
		{
			missing += missing.empty() ? std::string{what} : std::format(", {}", what);
		}
	}};
	need(controller.config.enabled, "TraxxDrive:");
	if (auto const &drive{controller.config}; drive.enabled)
	{
		// with the section there, each key the drive has no number for without the file
		std::array const needed{
		    NeededKey{"F0", drive.startingForce},
		    NeededKey{"Pwheel", drive.wheelPower},
		    NeededKey{"ForceRate", drive.forceRate},
		    NeededKey{"EtaConv", config.converterEfficiency},
		    NeededKey{"EtaMotor", config.motorEfficiency},
		    NeededKey{"Udc", link.config.ratedVoltage},
		};
		auto const keys{missingKeys(needed)};
		need(keys.empty(), std::format("{} of TraxxDrive:", keys));
	}
	need(controller.config.loadLine.IsValid(), "TraxxLoadLine: of two rows or more with the shares of the power and the revolutions rising");
	need(vehicle.dieselElectric, "EngineType=DieselElectric");
	need(vehicle.governor, "DieselTorqueModel=Yes");
	need(motorCount > 0 && momentArm > 0.0 && gearEfficiency > 0.0, "powered wheelsets with Wheels: D and Engine: Trans, TransEff");
	defined = missing.empty();
	if (false == defined)
	{
		WriteLog(std::format("TraxxDrive: the main circuit of the BR 285 needs {}, the vehicle has no drive without it", missing));
	}
}

double physics::br285::MainCircuit::AuxiliaryPower(double const force) const
{
	return config.auxiliaryPower + config.converterPower + (std::abs(force) > config.motorFanForce ? config.motorFanHigh : config.motorFanLow);
}

void physics::br285::MainCircuit::Update(Inputs const &in)
{
	if (false == defined)
	{
		return;
	}
	motorOmega = in.motorOmega;
	auto const rated{RatedRevolutions()};
	auto const available{enginePower(in.governor, in.engineRevolutions)};
	auto const running{available > 0.0};
	// the fans of the motors by the force of the step before
	PowerChain const chain{
	    .generatorEfficiency = in.governor != nullptr ? in.governor->config.generatorEfficiency : 1.0,
	    .tractionEfficiency = config.converterEfficiency * config.motorEfficiency * gearEfficiency,
	    .auxiliaryPower = AuxiliaryPower(controller.Force()),
	    .fanPower = std::max(in.radiatorFanPower, 0.0),
	};
	controller.Update({
	    .effort = in.effort,
	    .speed = in.speed,
	    .engineRpm = 60.0 * in.engineRevolutions,
	    .enginePower = available,
	    .ratedPower = in.governor != nullptr ? in.governor->FullLoadPower(rated) : 0.0,
	    .chain = chain,
	    .dt = in.dt,
	});
	link.Update({
	    .revolutionsShare = running ? 60.0 * in.engineRevolutions / rated : 0.0,
	    .tractionPower = controller.WheelPower() / chain.tractionEfficiency,
	    .auxiliaryPower = chain.auxiliaryPower,
	});
	// the generator with the auxiliaries of the DC link, and the fan of the cooling
	shaftPower = running ? chain.ShaftFromWheel(controller.WheelPower()) : 0.0;
}

double physics::br285::MainCircuit::TargetRevolutions() const
{
	// before the first step of the control, and left undefined: idling, by the first row of the load line
	return std::max(controller.TargetRevolutions(), IdleRevolutions());
}

double physics::br285::MainCircuit::GreatestMotorCurrent() const
{
	return motorCount > 0 ? link.TractionCurrent() / static_cast<double>(motorCount) : 0.0;
}

double physics::br285::MainCircuit::AmmeterCurrent(int /*ammeter*/) const
{
	// the two converters carry the force alike
	return 0.5 * link.TractionCurrent();
}

double physics::br285::MainCircuit::MotorMoment(std::size_t const index) const
{
	if (index >= motorCount)
	{
		return 0.0;
	}
	// the vehicle puts the moment through the gear with its losses, taken off it where the motor drives its wheelset
	// and added to it where the wheelset turns against the moment (rolling against the reverser): either way the force
	// at the rims is that of the control
	auto const moment{controller.Force() / static_cast<double>(motorCount) * momentArm};
	return moment * motorOmega[index] >= 0.0 ? moment / gearEfficiency : moment * gearEfficiency;
}

std::vector<double> physics::br285::MainCircuit::SaveNumbers() const
{
	auto const control{controller.Save()};
	auto const dc{link.Save()};
	return {control.force, control.targetRevolutions, shaftPower, dc.voltage, dc.current, dc.tractionCurrent};
}

physics::DieselElectricMainCircuit::Numbers physics::br285::MainCircuit::NumbersOf(std::span<double const> const numbers) const
{
	if (numbers.size() < snapshotNumbers || false == std::ranges::all_of(numbers.first(snapshotNumbers), [](double const number) { return std::isfinite(number); }))
	{
		return {};
	}
	// revolutions, a power and a voltage are never under 0
	if (numbers[1] < 0.0 || numbers[2] < 0.0 || numbers[3] < 0.0)
	{
		return {};
	}
	return {.count = snapshotNumbers, .whole = true};
}

void physics::br285::MainCircuit::RestoreNumbers(std::span<double const> const numbers)
{
	if (numbers.size() < snapshotNumbers)
	{
		return;
	}
	controller.Restore({.force = numbers[0], .targetRevolutions = numbers[1]});
	shaftPower = numbers[2];
	link.Restore({.voltage = numbers[3], .current = numbers[4], .tractionCurrent = numbers[5]});
}
