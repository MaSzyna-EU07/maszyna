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
#include <ranges>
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
constexpr std::string_view resistorTitle{"TraxxBrakeResistor:"};
constexpr std::string_view slipTitle{"TraxxSlipControl:"};
constexpr std::string_view slipEnd{"END-TSC"};
constexpr std::string_view motorsTitle{"TraxxMotors:"};
constexpr std::string_view invertersTitle{"TraxxInverters:"};
constexpr std::string_view discsTitle{"TraxxBrakeDiscs:"};
constexpr std::string_view coolingTitle{"TraxxCooling:"};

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

// the state of the fan of the braking resistor a number of a snapshot stands for; none, it stands for none
physics::br285::BrakingResistor::Fan const *resistorFan(double const number)
{
	using enum physics::br285::BrakingResistor::Fan;
	static constexpr std::array states{standing, slow, fast};
	auto const found{std::ranges::find_if(states, [number](physics::br285::BrakingResistor::Fan const state) { return static_cast<double>(state) == number; })};
	return found != states.end() ? &*found : nullptr;
}

// a number of a snapshot which stands for a yes or a no
bool isMark(double const number)
{
	return number == 0.0 || number == 1.0;
}

// a temperature of a snapshot [deg C]: not under the absolute zero, and not over what no part of the circuit survives
bool isTemperature(double const number)
{
	return number >= -273.15 && number <= 1000.0;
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
	return line.starts_with(driveTitle) || line.starts_with(loadLineTitle) || line.starts_with(resistorTitle) || line.starts_with(slipTitle) || line.starts_with(motorsTitle) ||
	       line.starts_with(invertersTitle) || line.starts_with(discsTitle) || line.starts_with(coolingTitle);
}

physics::DieselElectricMainCircuit::Section physics::br285::MainCircuit::SectionOf(std::string const &line)
{
	using enum SectionKind;
	if (line.starts_with(driveTitle))
	{
		return {.kind = values, .name = "TraxxDrive"};
	}
	if (line.starts_with(loadLineTitle) || line.starts_with(slipTitle))
	{
		return {.kind = list};
	}
	if (line.starts_with(resistorTitle))
	{
		return {.kind = values, .name = "TraxxBrakeResistor"};
	}
	if (line.starts_with(motorsTitle))
	{
		return {.kind = values, .name = "TraxxMotors"};
	}
	if (line.starts_with(invertersTitle))
	{
		return {.kind = values, .name = "TraxxInverters"};
	}
	if (line.starts_with(discsTitle))
	{
		return {.kind = values, .name = "TraxxBrakeDiscs"};
	}
	if (line.starts_with(coolingTitle))
	{
		return {.kind = values, .name = "TraxxCooling"};
	}
	return {};
}

bool physics::br285::MainCircuit::EndsList(std::string_view const line)
{
	return line.starts_with(loadLineEnd) || line.starts_with(slipEnd);
}

// TraxxDrive: the envelope of the tractive force F0 [kN] + Fslope [kN per km/h] * v and Pwheel [kW] at the rims, the pace
// of the force ForceRate [kN/s], the efficiencies EtaConv and EtaMotor, the DC link Udc and UdcMin [V], the margin over
// the load line LineMargin and the power the revolutions are set ahead by Anticipation [kW], and the auxiliaries on the
// DC link AuxPower, ConverterPower, MotorFanHigh, MotorFanLow [kW] with MotorFanForce [kN], and the envelope of the
// dynamic brake DynBrakeForce [kN], DynBrakePower [kW], DynBrakeFullSpeed [km/h]; the braking force of the locomotive by
// the train brake at its full service application TrainBrakeForceR, TrainBrakeForcePG [kN] from a drop of the pressure
// of the brake pipe over TrainBrakeMinDrop [bar], and what the motors give in an emergency application
// EmergencyBrakeForce [kN], the pipe under EmergencyPipePressure [bar]; the interlocks of the traction, by the main
// reservoir under MainReservoirOff until it is back at MainReservoirOn [bar] and by the train brake over
// BrakedTractionSpeed [km/h]; the engine with its water under ColdEngineTemp [deg C] held to ColdEngineRpm [rpm], and
// started with its water too cold by the start held EmergencyStartTime [s] down to EmergencyStartTemp [deg C]; and the
// brake pipe vented over OverspeedBrakeSpeed [km/h]
void physics::br285::MainCircuit::ReadSection(std::string const &line)
{
	if (line.starts_with(loadLineTitle))
	{
		loadLineList = true;
		slipList = false;
		listLine = 0;
		return;
	}
	if (line.starts_with(slipTitle))
	{
		readSlipControl(line);
		return;
	}
	if (line.starts_with(resistorTitle))
	{
		readResistor(line);
		return;
	}
	if (line.starts_with(motorsTitle))
	{
		readMotors(line);
		return;
	}
	if (line.starts_with(invertersTitle))
	{
		readInverters(line);
		return;
	}
	if (line.starts_with(discsTitle))
	{
		readDiscs(line);
		return;
	}
	if (line.starts_with(coolingTitle))
	{
		cooling.Read(line);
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
	readThousands(config.compressorDraw, "CompressorDraw", line, false);
	readThousands(drive.brakeForce, "DynBrakeForce", line, false);
	readThousands(drive.brakePower, "DynBrakePower", line, false);
	auto fullSpeed{drive.brakeFullSpeed / metresASecondAKilometreAnHour};
	ReadNotNegative(fullSpeed, "DynBrakeFullSpeed", line);
	drive.brakeFullSpeed = fullSpeed * metresASecondAKilometreAnHour;
	readThousands(drive.trainBrakeForceRapid, "TrainBrakeForceR", line, false);
	readThousands(drive.trainBrakeForce, "TrainBrakeForcePG", line, false);
	ReadNotNegative(drive.trainBrakeLeastDrop, "TrainBrakeMinDrop", line);
	readThousands(drive.emergencyBrakeForce, "EmergencyBrakeForce", line, false);
	ReadNotNegative(drive.emergencyPipePressure, "EmergencyPipePressure", line);
	ReadNotNegative(drive.mainAirOff, "MainReservoirOff", line);
	ReadNotNegative(drive.mainAirOn, "MainReservoirOn", line);
	// under 0 without the key, kept so by a value under 0
	auto brakedSpeed{drive.brakedTractionSpeed < 0.0 ? -1.0 : drive.brakedTractionSpeed / metresASecondAKilometreAnHour};
	ReadNotNegative(brakedSpeed, "BrakedTractionSpeed", line);
	drive.brakedTractionSpeed = brakedSpeed < 0.0 ? -1.0 : brakedSpeed * metresASecondAKilometreAnHour;
	extract_value(drive.coldWaterTemperature, "ColdEngineTemp", line, "");
	ReadNotNegative(drive.coldRevolutions, "ColdEngineRpm", line);
	ReadNotNegative(emergencyStartTime, "EmergencyStartTime", line);
	extract_value(emergencyStartTemperature, "EmergencyStartTemp", line, "");
	auto &derating{drive.derating.config};
	ReadNotNegative(derating.fullHeight, "DerateAlt", line);
	derating.hasFullTemperature = extract_value(derating.fullTemperature, "DerateTemp", line, "") || derating.hasFullTemperature;
	ReadNotNegative(derating.heightForTemperature, "DerateSlope", line);
	ReadShare(derating.lossPer100m, "DeratePer100m", line, false);
	ReadShare(derating.leastShare, "DerateLeast", line, false);
	extract_value(drive.chargeAirLimit, "ChargeAirLimit", line, "");
	extract_value(drive.chargeAirReset, "ChargeAirReset", line, "");
	ReadShare(drive.chargeAirShare, "ChargeAirDerate", line, false);
	auto overspeed{config.overspeedBrakeSpeed / metresASecondAKilometreAnHour};
	ReadNotNegative(overspeed, "OverspeedBrakeSpeed", line);
	config.overspeedBrakeSpeed = overspeed * metresASecondAKilometreAnHour;
}

// TraxxBrakeResistor: Branches alike, each of R20 [ohm] at 20 deg C rising by Alpha [1/K], of Power [kW], which it may
// take up to Tderate and less and less to nothing at Tmax [deg C], of Capacity [kJ/K], giving the air UA, UALow, UAStill
// [kW/K] with its fan fast, slow and standing; the fan fast over FanHighPower [kW] or FanHighTemp [deg C], slow over
// FanLowPower or FanLowTemp, stopping under FanStopTemp; the one fan of all the branches takes FanHighDraw, FanLowDraw
// [kW] from the DC link
void physics::br285::MainCircuit::readResistor(std::string const &line)
{
	resistorRead = true;
	auto &branch{resistor.config};
	if (auto branches{0}; extract_value(branches, "Branches", line, "") && branches > 0)
	{
		branch.branches = branches;
	}
	ReadPositive(branch.coldResistance, "R20", line);
	ReadNotNegative(branch.temperatureCoefficient, "Alpha", line);
	readThousands(branch.ratedPower, "Power", line, true);
	extract_value(branch.greatestTemperature, "Tmax", line, "");
	branch.deratingTemperature = branch.greatestTemperature;
	extract_value(branch.deratingTemperature, "Tderate", line, "");
	readThousands(branch.heatCapacity, "Capacity", line, true);
	readThousands(branch.conductance, "UA", line, true);
	readThousands(branch.conductanceLow, "UALow", line, true);
	readThousands(branch.conductanceStill, "UAStill", line, true);
	readThousands(branch.fanHighPower, "FanHighPower", line, false);
	extract_value(branch.fanHighTemperature, "FanHighTemp", line, "");
	readThousands(branch.fanLowPower, "FanLowPower", line, false);
	extract_value(branch.fanLowTemperature, "FanLowTemp", line, "");
	extract_value(branch.fanStopTemperature, "FanStopTemp", line, "");
	readThousands(branch.fanHighDraw, "FanHighDraw", line, false);
	readThousands(branch.fanLowDraw, "FanLowDraw", line, false);
}

// TraxxMotors: the force at the rims the motors give for ever, ContinuousForce [kN], at ContinuousSpeed [km/h] with
// their fans fast, ContinuousRise [K] over the air then, of whose losses CopperShare is that of the copper, going with
// the square of the force, and the rest that of the iron, going with the speed up to LossSpeedMax [km/h]; how long they
// take to come to their temperature, HeatTime [s], and the share of the heat their fans take away slow, LowFanCooling;
// the force asked for taken back between DerateFrom and DerateTo [deg C], to the continuous one at rest
void physics::br285::MainCircuit::readMotors(std::string const &line)
{
	motorsRead = true;
	auto &motors{motorHeat.config};
	readThousands(motors.continuousForce, "ContinuousForce", line, true);
	ReadPositive(motors.continuousRise, "ContinuousRise", line);
	auto continuousSpeed{motors.continuousSpeed / metresASecondAKilometreAnHour};
	ReadPositive(continuousSpeed, "ContinuousSpeed", line);
	motors.continuousSpeed = continuousSpeed * metresASecondAKilometreAnHour;
	ReadShare(motors.copperShare, "CopperShare", line, false);
	auto lossSpeed{motors.lossSpeedMax / metresASecondAKilometreAnHour};
	ReadPositive(lossSpeed, "LossSpeedMax", line);
	motors.lossSpeedMax = lossSpeed * metresASecondAKilometreAnHour;
	ReadPositive(motors.heatTime, "HeatTime", line);
	ReadShare(motors.lowFanCooling, "LowFanCooling", line, false);
	extract_value(motors.derateFrom, "DerateFrom", line, "");
	extract_value(motors.derateTo, "DerateTo", line, "");
	ReadPositive(config.ratedMoment, "RatedMoment", line);
	ReadPositive(config.phaseCurrent, "PhaseCurrent", line);
}

// TraxxInverters: the power of a bogie, BogiePower [kW], at which its converter is BogieRise [K] over the air in time,
// cooled, and how long it takes to come to it, HeatTime [s]; of the heat its cooling takes away, what is left without
// it, UncooledShare; the converter switches its bogie off at TripTemp and on again under ResetTemp [deg C]
void physics::br285::MainCircuit::readInverters(std::string const &line)
{
	invertersRead = true;
	auto &inverters{inverterHeat.config};
	readThousands(inverters.ratedPower, "BogiePower", line, true);
	ReadPositive(inverters.ratedRise, "BogieRise", line);
	ReadPositive(inverters.heatTime, "HeatTime", line);
	ReadShare(inverters.uncooledShare, "UncooledShare", line, false);
	extract_value(inverters.tripTemperature, "TripTemp", line, "");
	extract_value(inverters.resetTemperature, "ResetTemp", line, "");
}

// TraxxBrakeDiscs: Rings alike, each OuterDiameter by InnerDiameter by Thickness [m], of a metal of Density [kg/m3],
// SpecificHeat [J/(kg K)] and Conductivity [W/(m K)], whose layer SurfaceLayer [m] deep under the faces takes HeatShare
// of the heat of the braking; the faces give the air Convection + ConvectionSpeed * v ^ ConvectionExponent [W/(m2 K)],
// v in km/h, and glow with Emissivity; the pads lose up to FadeLoss of their friction between FadeFrom and FadeTo
// [deg C] of the faces
void physics::br285::MainCircuit::readDiscs(std::string const &line)
{
	discsRead = true;
	auto &discs{discHeat.config};
	if (auto rings{0}; extract_value(rings, "Rings", line, "") && rings > 0)
	{
		discs.rings = rings;
	}
	ReadPositive(discs.outerDiameter, "OuterDiameter", line);
	ReadNotNegative(discs.innerDiameter, "InnerDiameter", line);
	ReadPositive(discs.thickness, "Thickness", line);
	ReadPositive(discs.density, "Density", line);
	ReadPositive(discs.specificHeat, "SpecificHeat", line);
	ReadPositive(discs.conductivity, "Conductivity", line);
	ReadPositive(discs.surfaceLayer, "SurfaceLayer", line);
	ReadShare(discs.heatShare, "HeatShare", line, false);
	ReadNotNegative(discs.convection, "Convection", line);
	ReadNotNegative(discs.convectionSpeed, "ConvectionSpeed", line);
	ReadNotNegative(discs.convectionExponent, "ConvectionExponent", line);
	ReadShare(discs.emissivity, "Emissivity", line, false);
	extract_value(discs.fadeFrom, "FadeFrom", line, "");
	extract_value(discs.fadeTo, "FadeTo", line, "");
	ReadShare(discs.fadeLoss, "FadeLoss", line, false);
}

// TraxxSlipControl: the slip held at SlipTarget of the one at which the rail gives the most, the share of the force of a
// bogie falling by SlipGain [1/s for each km/h of the slip over that] and rising again at SlipRecovery [1/s] at the
// most, never under SlipLeast; the sand asked for with the slip over SandSlip [km/h] or the share of a bogie under
// SandRelease, and for SandHold [s] after, under SandMaxSpeed [km/h]. its rows: the speed [km/h] and the slip at which
// the rail gives the most at it [km/h], up to END-TSC
void physics::br285::MainCircuit::readSlipControl(std::string const &line)
{
	loadLineList = false;
	slipList = true;
	listLine = 0;
	auto &slip{slipControl.config};
	slip.enabled = true;
	ReadPositive(slip.target, "SlipTarget", line);
	auto gain{slip.gain * metresASecondAKilometreAnHour};
	ReadPositive(gain, "SlipGain", line);
	slip.gain = gain / metresASecondAKilometreAnHour;
	ReadPositive(slip.recovery, "SlipRecovery", line);
	ReadShare(slip.leastShare, "SlipLeast", line, false);
	auto sandSlip{slip.sandSlip / metresASecondAKilometreAnHour};
	ReadNotNegative(sandSlip, "SandSlip", line);
	slip.sandSlip = sandSlip * metresASecondAKilometreAnHour;
	ReadShare(slip.sandRelease, "SandRelease", line, false);
	ReadNotNegative(slip.sandHold, "SandHold", line);
	auto sandSpeed{slip.sandSpeed / metresASecondAKilometreAnHour};
	ReadNotNegative(sandSpeed, "SandMaxSpeed", line);
	slip.sandSpeed = sandSpeed * metresASecondAKilometreAnHour;
	ReadNotNegative(slip.sandPipe, "SandPipe", line);
	// the sand: SandMu0Gain, mu0 with it at least so many times what it is without, on a dry rail too; with
	// SandMu0GainTrailing, the sand before the outer wheelsets, the leading one taking SandMu0Gain and the ones behind
	// it running on what it leaves at SandMu0GainTrailing times their mu0
	ReadPositive(sand.gain, "SandMu0Gain", line);
	ReadNotNegative(sand.trailing, "SandMu0GainTrailing", line);
}

// a row of TraxxLoadLine: the share of the rated power of the engine and the revolutions it is given at [rpm]; of
// TraxxSlipControl: the speed and the slip at which the rail gives the most at it [km/h]
void physics::br285::MainCircuit::ReadListRow(std::string const &line)
{
	if (false == loadLineList && false == slipList)
	{
		return;
	}
	++listLine;
	cParser parser(line);
	if (false == parser.getTokens(2, false))
	{
		WriteLog(std::format("Read {} arguments missing in line {}", loadLineList ? loadLineTitle : slipTitle, listLine));
		return;
	}
	if (slipList)
	{
		SlipController::Point point;
		parser >> point.speed >> point.optimum;
		point.speed *= metresASecondAKilometreAnHour;
		point.optimum *= metresASecondAKilometreAnHour;
		slipControl.config.optimum.push_back(point);
		return;
	}
	LoadLine::Point point;
	parser >> point.share >> point.rpm;
	controller.config.loadLine.points.push_back(point);
}

void physics::br285::MainCircuit::Complete(Definition const &vehicle)
{
	loadLineList = false;
	slipList = false;
	motorCount = std::min(static_cast<std::size_t>(std::max(vehicle.poweredAxles, 0)), DieselElectricMainCircuit::maxMotors);
	gearEfficiency = vehicle.transmissionEfficiency;
	controller.config.brakePipeHigh = vehicle.brakePipeHigh;
	if (cooling.config.enabled)
	{
		// warm and ready to start, as the heat model of the vehicle has it; the metal of the engine as warm as its water
		cooling.Restore({.engineWater = vehicle.engineWater,
		                 .oil = vehicle.oil,
		                 .oilWater = vehicle.oilWater,
		                 .fanRpm = 0.0,
		                 .engineShutters = false,
		                 .oilShutters = false,
		                 .chargeAir = vehicle.oilWater,
		                 .block = vehicle.engineWater});
	}
	controller.config.brakePipeLow = vehicle.brakePipeLow;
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
		// the keys which go with another one: without them the alarm wouldn't go off again, the power would be taken
		// from a height and an air nobody gave
		need(drive.chargeAirLimit <= 0.0 || drive.chargeAirReset > 0.0, "ChargeAirReset of TraxxDrive: with ChargeAirLimit");
		std::array const derating{
		    NeededKey{"DerateAlt", drive.derating.config.fullHeight},
		    NeededKey{"DerateTemp", drive.derating.config.hasFullTemperature ? 1.0 : 0.0},
		};
		auto const derateKeys{missingKeys(derating)};
		need(drive.derating.config.lossPer100m <= 0.0 || derateKeys.empty(), std::format("{} of TraxxDrive: with DeratePer100m", derateKeys));
	}
	need(controller.config.loadLine.IsValid(), "TraxxLoadLine: of two rows or more with the shares of the power and the revolutions rising");
	need(false == slipControl.config.enabled || slipControl.config.IsValid(),
	     "TraxxSlipControl: of a row or more with the speeds rising and the slips over 0, with SlipTarget, SlipGain, SlipRecovery and SlipLeast");
	if (resistorRead)
	{
		auto const &branch{resistor.config};
		std::array const needed{
		    NeededKey{"Branches", static_cast<double>(branch.branches)},
		    NeededKey{"R20", branch.coldResistance},
		    NeededKey{"Power", branch.ratedPower},
		    NeededKey{"Tmax", branch.greatestTemperature - BrakingResistor::coldTemperature},
		    NeededKey{"Capacity", branch.heatCapacity},
		    NeededKey{"UA", branch.conductance},
		};
		auto const keys{missingKeys(needed)};
		need(keys.empty(), std::format("{} of TraxxBrakeResistor:", keys));
	}
	// the heat of the motors and of the converters: their own keys, and the force of the envelope at rest and the
	// efficiency of a converter of the drive's
	motorHeat.config.startingForce = controller.config.startingForce;
	inverterHeat.config.efficiency = config.converterEfficiency;
	need(false == motorsRead || motorHeat.config.IsValid(),
	     "TraxxMotors: with ContinuousForce, ContinuousRise, ContinuousSpeed, CopperShare, LossSpeedMax, HeatTime, LowFanCooling over 0 and DerateFrom, DerateTo with DerateTo over DerateFrom");
	// the current of a phase goes by both of its keys or by neither
	need((config.ratedMoment > 0.0) == (config.phaseCurrent > 0.0), "RatedMoment and PhaseCurrent of TraxxMotors: together");
	need(false == invertersRead || inverterHeat.config.IsValid(),
	     "TraxxInverters: with BogiePower, BogieRise, HeatTime, UncooledShare and TripTemp, ResetTemp with TripTemp over ResetTemp, and EtaConv of TraxxDrive:");
	need(false == discsRead || discHeat.config.IsValid(),
	     "TraxxBrakeDiscs: with Rings, OuterDiameter over InnerDiameter, Thickness over SurfaceLayer, Density, SpecificHeat, Conductivity, HeatShare over 0, FadeFrom and FadeTo over FadeFrom");
	// the motors can't brake into nothing
	need(resistorRead || controller.config.brakeForce <= 0.0, "TraxxBrakeResistor: for the dynamic brake of DynBrakeForce");
	// nor with their whole force down to rest, where the force would turn round with each step
	need(controller.config.brakeFullSpeed > 0.0 || controller.config.brakeForce <= 0.0, "DynBrakeFullSpeed of TraxxDrive: for the dynamic brake of DynBrakeForce");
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
	auto const compressor{std::max(in.compressorShaftPower, 0.0)};
	// the fans of the motors by the force of the step before, those of the braking resistor as that step left them
	PowerChain const chain{
	    .generatorEfficiency = in.governor != nullptr ? in.governor->config.generatorEfficiency : 1.0,
	    .tractionEfficiency = config.converterEfficiency * config.motorEfficiency * gearEfficiency,
	    .auxiliaryPower = AuxiliaryPower(controller.Force()) + resistor.FanDraw() + (in.compressorWorking ? config.compressorDraw : 0.0),
	    // the compressor with the fan of the cooling: the engine has that much less for the generator
	    .fanPower = std::max(in.radiatorFanPower, 0.0) + compressor,
	};
	// the fans of the motors by the force of the step before, as what they take
	auto const motorFansFast{std::abs(controller.Force()) > config.motorFanForce};
	// braking, the chopper holds the DC link at its rated voltage
	auto const brakingVoltage{link.config.ratedVoltage};
	auto const resistors{resistor.config.IsValid()};
	controller.Update({
	    .effort = in.effort,
	    .speed = in.speed,
	    .engineRpm = 60.0 * in.engineRevolutions,
	    .enginePower = available,
	    .ratedPower = in.governor != nullptr ? in.governor->FullLoadPower(rated) : 0.0,
	    .chain = chain,
	    .dt = in.dt,
	    .resistorShare = resistor.Share(brakingVoltage),
	    // what the resistors take and the auxiliaries besides; without resistors the power given back isn't counted
	    .generatedLimit = resistors ? (resistor.Capacity(brakingVoltage) + chain.auxiliaryPower) / chain.tractionEfficiency : -1.0,
	    .brakePipePressure = in.brakePipePressure,
	    .rapidBrakeSetting = in.rapidBrakeSetting,
	    .driveReady = in.driveReady,
	    .tractionHeld = in.excitationHeld,
	    .mainAirPressure = in.mainAirPressure,
	    .brakeHandleRunning = in.brakeHandleRunning,
	    .engineWaterTemperature = in.engineWaterTemperature,
	    .ambient = in.ambient,
	    .heightAboveSea = in.heightAboveSea,
	    .chargeAirTemperature = in.chargeAirTemperature,
	    .engineLoadOff = in.engineLoadOff,
	    .edPriorityButton = in.edPriorityButton,
	    .deskPrecedenceOff = in.deskPrecedenceOff,
	    .forceLimit = motorHeat.ForceLimit(),
	    .bogieShare = inverterHeat.Share(),
	});
	overspeedBraking = config.overspeedBrakeSpeed > 0.0 && std::abs(in.speed) >= config.overspeedBrakeSpeed;
	// the slip of each wheelset by the speed of its motor, in the direction driven: the control of the slip takes the
	// force of a bogie back by it
	std::array<double, maxMotors> slips{};
	for (std::size_t k = 0; k < motorCount; ++k)
	{
		slips[k] = motorOmega[k] * momentArm - in.speed;
	}
	slipControl.Update({.slip = std::span<double const>{slips}.first(motorCount), .speed = in.speed, .force = controller.Force(), .effort = in.effort, .brakePipePressure = in.brakePipePressure, .dt = in.dt});
	// the motors warm by the force they give, the converters by the power of their bogies. with a converter off the
	// motors left give the whole force: each warms as it would with all of them giving that much more
	auto const drivingShare{inverterHeat.Share()};
	motorHeat.Update({.force = drivingShare > 0.0 ? controller.Force() * ForceShare() / drivingShare : 0.0, .speed = in.speed, .fansFast = motorFansFast, .ambient = in.ambient, .dt = in.dt});
	auto const drivingBogies{static_cast<double>(InverterHeat::bogies) * drivingShare};
	InverterHeat::Inputs converters{.cooled = invertersCooled, .ambient = in.ambient, .dt = in.dt};
	for (std::size_t bogie = 0; bogie < InverterHeat::bogies; ++bogie)
	{
		converters.power[bogie] = inverterHeat.IsOff(bogie) || drivingBogies <= 0.0 ? 0.0 : std::abs(controller.WheelPower()) * slipControl.Share(bogie) / drivingBogies;
	}
	auto const shareBefore{inverterHeat.Share()};
	inverterHeat.Update(converters);
	followBogies(shareBefore);
	// the power of the force at the rims there is; without resistors the power given back isn't counted
	auto const wheelPower{controller.WheelPower() * ForceShare()};
	auto const countedPower{resistors ? wheelPower : std::max(0.0, wheelPower)};
	link.Update({
	    .revolutionsShare = running ? 60.0 * in.engineRevolutions / rated : 0.0,
	    .tractionPower = chain.LinkFromWheel(countedPower),
	    .auxiliaryPower = chain.auxiliaryPower,
	});
	// its fan takes its power from the DC link, which has none without the engine running by its governor
	resistor.Update({.power = link.ResistorPower(), .ambient = in.ambient, .dt = in.dt, .supplied = running});
	// the generator with the auxiliaries of the DC link, and the fan of the cooling
	// the governor adds what the compressor takes itself
	shaftPower = running ? chain.ShaftFromWheel(countedPower) - compressor : 0.0;
}

void physics::br285::MainCircuit::UpdateBrakeHeat(BrakeHeatInputs const &in)
{
	discHeat.Update({.power = in.power, .speed = in.speed, .ambient = in.ambient, .dt = in.dt});
}

double physics::br285::MainCircuit::TargetRevolutions() const
{
	// before the first step of the control, and left undefined: idling, by the first row of the load line
	return std::max(controller.TargetRevolutions(), IdleRevolutions());
}

std::size_t physics::br285::MainCircuit::bogieOf(std::size_t const motor) const
{
	auto const perBogie{motorCount / SlipController::bogies};
	return perBogie > 0 ? std::min(motor / perBogie, SlipController::bogies - 1) : 0;
}

std::size_t physics::br285::MainCircuit::drivingMotors() const
{
	return static_cast<std::size_t>(std::ranges::count_if(std::views::iota(std::size_t{0}, motorCount), [this](std::size_t const k) { return false == inverterHeat.IsOff(bogieOf(k)); }));
}

void physics::br285::MainCircuit::followBogies(double const shareBefore)
{
	if (auto const share{inverterHeat.Share()}; share < shareBefore)
	{
		controller.SwitchBogiesOff(share / shareBefore);
	}
}

void physics::br285::MainCircuit::SetInverterTemperatureForTest(std::size_t const bogie, double const value)
{
	auto const shareBefore{inverterHeat.Share()};
	inverterHeat.SetTemperatureForTest(bogie, value);
	followBogies(shareBefore);
}

double physics::br285::MainCircuit::ForceShare() const
{
	if (motorCount == 0)
	{
		return 1.0;
	}
	auto const driving{drivingMotors()};
	if (driving == 0)
	{
		return 0.0;
	}
	auto sum{0.0};
	for (std::size_t k = 0; k < motorCount; ++k)
	{
		if (false == inverterHeat.IsOff(bogieOf(k)))
		{
			sum += slipControl.Share(bogieOf(k));
		}
	}
	return sum / static_cast<double>(driving);
}

double physics::br285::MainCircuit::GreatestMotorCurrent() const
{
	if (motorCount == 0)
	{
		return 0.0;
	}
	if (config.ratedMoment <= 0.0 || config.phaseCurrent <= 0.0)
	{
		return link.TractionCurrent() / static_cast<double>(motorCount);
	}
	auto greatest{0.0};
	for (std::size_t k = 0; k < motorCount; ++k)
	{
		greatest = std::max(greatest, std::abs(MotorMoment(k)));
	}
	auto const current{greatest / config.ratedMoment * config.phaseCurrent};
	return controller.WheelPower() < 0.0 ? -current : current;
}

double physics::br285::MainCircuit::AmmeterCurrent(int const ammeter) const
{
	if (ammeter <= 0)
	{
		return link.TractionCurrent();
	}
	auto const bogie{static_cast<std::size_t>(ammeter) - 1};
	if (bogie >= InverterHeat::bogies || inverterHeat.IsOff(bogie))
	{
		return 0.0;
	}
	// the converters which drive carry the force by the shares the control of the slip leaves their bogies; alike
	// where it leaves none
	auto driving{0.0};
	auto shares{0.0};
	for (std::size_t other = 0; other < InverterHeat::bogies; ++other)
	{
		if (false == inverterHeat.IsOff(other))
		{
			driving += 1.0;
			shares += slipControl.Share(other);
		}
	}
	return link.TractionCurrent() * (shares > 0.0 ? slipControl.Share(bogie) / shares : 1.0 / driving);
}

// what the motors give at the rims after the control of the slip, not what the control of the drive set, is what the
// friction brake makes up to the force the train brake asks for
double physics::br285::MainCircuit::BlendedBrakeForce() const
{
	auto const left{controller.BlendedBrakeForce()};
	if (left < 0.0 || controller.TrainBrakeDemand() <= 0.0)
	{
		return left;
	}
	return std::max(left, controller.TrainBrakeDemand() - std::abs(controller.Force()) * ForceShare());
}

double physics::br285::MainCircuit::MotorMoment(std::size_t const index) const
{
	if (index >= motorCount || inverterHeat.IsOff(bogieOf(index)))
	{
		return 0.0;
	}
	// the vehicle puts the moment through the gear with its losses, taken off it where the motor drives its wheelset
	// and added to it where the wheelset turns against the moment (rolling against the reverser): either way the force
	// at the rims is that of the control
	auto const moment{controller.Force() * slipControl.Share(bogieOf(index)) / static_cast<double>(drivingMotors()) * momentArm};
	return moment * motorOmega[index] >= 0.0 ? moment / gearEfficiency : moment * gearEfficiency;
}

std::vector<physics::DieselElectricMainCircuit::Indication> physics::br285::MainCircuit::Indications() const
{
	constexpr double kilometresAnHourAMetreASecond{3.6};
	return {
	    {"engine_power_limit", controller.PowerShare()},
	    {"t_motor", motorHeat.Temperature()},
	    {"t_inverter1", inverterHeat.Temperature(0)},
	    {"t_inverter2", inverterHeat.Temperature(1)},
	    {"t_brake_resistor", resistor.Temperature()},
	    {"brake_resistor_fan", static_cast<double>(BrakingResistorFanStage())},
	    {"slip_bogie1", slipControl.Slip(0) * kilometresAnHourAMetreASecond},
	    {"slip_bogie2", slipControl.Slip(1) * kilometresAnHourAMetreASecond},
	};
}

std::optional<physics::DieselElectricMainCircuit::DriveIndication> physics::br285::MainCircuit::DriveIndications(double const speed) const
{
	return DriveIndication{
	    .asked = controller.Demand() - controller.BrakeDemand(),
	    .given = controller.Force() * ForceShare(),
	    .full = controller.IsBraking() ? controller.BrakeEnvelope(speed) : controller.Envelope(speed, controller.config.wheelPower),
	    .current = link.Current(),
	};
}

std::vector<double> physics::br285::MainCircuit::SaveNumbers() const
{
	auto const control{controller.Save()};
	auto const dc{link.Save()};
	auto const braking{resistor.Save()};
	auto const slip{slipControl.Save()};
	auto const motors{motorHeat.Save()};
	auto const converters{inverterHeat.Save()};
	auto const discs{discHeat.Save()};
	auto const engine{cooling.Save()};
	auto const mark{[](bool const value) { return value ? 1.0 : 0.0; }};
	return {control.force,
	        control.targetRevolutions,
	        shaftPower,
	        dc.voltage,
	        dc.current,
	        dc.tractionCurrent,
	        braking.temperature,
	        braking.power,
	        static_cast<double>(braking.fan),
	        braking.warmed ? 1.0 : 0.0,
	        control.blendedBrakeForce,
	        control.mainAirLocked ? 1.0 : 0.0,
	        control.chargeAirAlarm ? 1.0 : 0.0,
	        slip.share[0],
	        slip.share[1],
	        slip.sanding ? 1.0 : 0.0,
	        slip.sandLeft,
	        slip.sandEffort,
	        motors.temperature,
	        mark(motors.warmed),
	        converters.temperature[0],
	        converters.temperature[1],
	        mark(converters.off[0]),
	        mark(converters.off[1]),
	        mark(converters.warmed),
	        mark(control.engineCold),
	        control.powerShare,
	        mark(overspeedBraking),
	        slip.slip[0],
	        slip.slip[1],
	        discs.surface,
	        discs.core,
	        mark(discs.warmed),
	        mark(control.handleLocked),
	        mark(control.edPriorityOff),
	        mark(control.edPriorityButton),
	        engine.engineWater,
	        engine.oil,
	        engine.oilWater,
	        engine.fanRpm,
	        mark(engine.engineShutters),
	        mark(engine.oilShutters),
	        engine.chargeAir,
	        engine.block};
}

void physics::br285::MainCircuit::UpdateStart(bool const requested, double const dt)
{
	startGap = requested ? 0.0 : startGap + dt;
	startHeld = startGap > startHeldGap ? 0.0 : startHeld + dt;
}

// the operating manual of the BR 285, 9.15: with its water only too cold, the start held long enough
bool physics::br285::MainCircuit::StartsCold(double const water) const
{
	return emergencyStartTime > 0.0 && water >= emergencyStartTemperature && startHeld >= emergencyStartTime;
}

void physics::br285::MainCircuit::SetCoolingForTest(double const water, double const oil, double const oilWater)
{
	auto state{cooling.Save()};
	state.engineWater = water;
	state.block = water;
	state.oil = oil;
	// the charge air moved with the water of its cooler
	state.chargeAir += oilWater - state.oilWater;
	state.oilWater = oilWater;
	cooling.Restore(state);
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
	// of the braking resistor: a power not under 0, a fan standing, slow or fast, a mark of 0 or 1
	if (numbers[7] < 0.0 || resistorFan(numbers[8]) == nullptr || (numbers[9] != 0.0 && numbers[9] != 1.0))
	{
		return {};
	}
	// the interlock of the main reservoir and the alarm of the charge air: marks of 0 or 1
	if ((numbers[11] != 0.0 && numbers[11] != 1.0) || (numbers[12] != 0.0 && numbers[12] != 1.0))
	{
		return {};
	}
	// of the control of the slip: the shares of the bogies 0 to 1, the sand a mark of 0 or 1, the time it is held for not
	// under 0, the effort it was asked for at 0 to 1
	if (numbers[13] < 0.0 || numbers[13] > 1.0 || numbers[14] < 0.0 || numbers[14] > 1.0 || (numbers[15] != 0.0 && numbers[15] != 1.0) || numbers[16] < 0.0 || numbers[17] < 0.0 || numbers[17] > 1.0)
	{
		return {};
	}
	// the marks of the heat of the motors and of the converters, of the engine cold, of the train protection and of the
	// interlock of the handle of the train brake and of the precedence of the dynamic brake with its button: 0 or
	// 1; the share of the power the engine may give 0 to 1
	if (false == std::ranges::all_of(std::array<std::size_t, 12>{19, 22, 23, 24, 25, 27, 32, 33, 34, 35, 40, 41}, [numbers](std::size_t const index) { return isMark(numbers[index]); }) || numbers[26] < 0.0 || numbers[26] > 1.0)
	{
		return {};
	}
	// the temperatures of the braking resistor, of the motors, of the two converters, of the faces and the core of the
	// brake discs, and of the cooling of the engine; the speed of its fan not under 0
	if (false == std::ranges::all_of(std::array<std::size_t, 11>{6, 18, 20, 21, 30, 31, 36, 37, 38, 42, 43}, [numbers](std::size_t const index) { return isTemperature(numbers[index]); }) || numbers[39] < 0.0)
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
	controller.Restore({.force = numbers[0],
	                    .targetRevolutions = numbers[1],
	                    .blendedBrakeForce = numbers[10],
	                    .mainAirLocked = numbers[11] != 0.0,
	                    .handleLocked = numbers[33] != 0.0,
	                    .edPriorityOff = numbers[34] != 0.0,
	                    .edPriorityButton = numbers[35] != 0.0,
	                    .chargeAirAlarm = numbers[12] != 0.0,
	                    .engineCold = numbers[25] != 0.0,
	                    .powerShare = numbers[26]});
	shaftPower = numbers[2];
	link.Restore({.voltage = numbers[3], .current = numbers[4], .tractionCurrent = numbers[5]});
	if (auto const *const fan{resistorFan(numbers[8])}; fan != nullptr)
	{
		resistor.Restore({.temperature = numbers[6], .power = numbers[7], .fan = *fan, .warmed = numbers[9] != 0.0});
	}
	slipControl.Restore({.share = {numbers[13], numbers[14]}, .sanding = numbers[15] != 0.0, .sandLeft = numbers[16], .sandEffort = numbers[17], .slip = {numbers[28], numbers[29]}});
	motorHeat.Restore({.temperature = numbers[18], .warmed = numbers[19] != 0.0});
	inverterHeat.Restore({.temperature = {numbers[20], numbers[21]}, .off = {numbers[22] != 0.0, numbers[23] != 0.0}, .warmed = numbers[24] != 0.0});
	overspeedBraking = numbers[27] != 0.0;
	discHeat.Restore({.surface = numbers[30], .core = numbers[31], .warmed = numbers[32] != 0.0});
	cooling.Restore({.engineWater = numbers[36],
	                 .oil = numbers[37],
	                 .oilWater = numbers[38],
	                 .fanRpm = numbers[39],
	                 .engineShutters = numbers[40] != 0.0,
	                 .oilShutters = numbers[41] != 0.0,
	                 .chargeAir = numbers[42],
	                 .block = numbers[43]});
}
