/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// reading the vehicle definition (.fiz): the sections and their keywords

#include "stdafx.h"
#include "physics/vehicle.h"
#include "physics/components/fizvalues.h"
#include "physics/oerlikonest.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/parser.h"
#include "utilities/datanumber.h"
#include "simulation/simulation.h"
#include "vehicle/fieldshunting.h"
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <format>
#include <functional>
#include <limits>
#include <ranges>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
#include "physics/components/internal.h"

namespace
{
// a size or a position the file of the vehicle gives, kept within the table it indexes: told in the log when it's cut
int size_within(int const Value, int const Least, int const Most, std::string_view const What, std::string_view const Vehicle)
{
	auto const taken{std::clamp(Value, Least, Most)};
	if (taken != Value)
	{
		ErrorLog(std::format("Bad data: {} {} of {} is outside of its table, {} used instead", What, Value, Vehicle, taken));
	}
	return taken;
}
} // namespace

int s2NPW(std::string const &s)
{ // wylicza ilosc osi napednych z opisu ukladu osi
	const char A = 64;
	int NPW = 0;
	for (char const chentry : s)
	{
		if (chentry >= (char)65 && chentry <= (char)90)
			NPW += chentry - A;
	}
	return NPW;
}

int s2NNW(std::string const &s)
{ // wylicza ilosc osi nienapedzanych z opisu ukladu osi
	const char Zero = 48;
	int NNW = 0;
	for (char const ch : s)
	{
		if (ch >= (char)49 && ch <= (char)57)
			NNW += ch - Zero;
	}
	return NNW;
}

void physics::Vehicle::LoadFIZ_Param(std::string const &line)
{

	extract_value(emptyMass, "M", line, "0");
	extract_value(mred, "Mred", line, "0");
	extract_value(mredWeighs, "MredWeight", line, "");
	extract_value(vmax, "Vmax", line, "0");
	extract_value(Power, "PWR", line, "0");
	extract_value(SandCapacity, "SandCap", line, "0");
	extract_value(sandsBySlip, "AutoSand", line, "");
	extract_value(trainHeating.config.power, "HeatingP", line, "0");
	extract_value(LightPower, "LightP", line, "0");

	{
		std::map<std::string, int, std::less<>> categories{{"train", 1}, {"road", 2}, {"unimog", 3}, {"ship", 4}, {"airplane,", 8}};
		std::string category;
		extract_value(category, "Category", line, "none");
		auto lookup = categories.find(category);
		CategoryFlag = lookup != categories.end() ? lookup->second : 0;
		if (CategoryFlag == 0)
		{
			ErrorLog("Unknown vehicle category: \"" + category + "\".");
		}
	}

	publicTransport.reset();
	if (auto stops{false}; extract_value(stops, "PublicTransport", line, ""))
	{
		publicTransport = stops;
	}

	{
		std::map<std::string, train_type, std::less<>> types{
		    {"pseudodiesel", train_type::pseudodiesel},
		    {"ezt", train_type::emu},
		    {"dmu", train_type::dmu},
		    {"sn61", train_type::sn61},
		    {"et22", train_type::et22},
		    {"et40", train_type::et40},
		    {"et41", train_type::et41},
		    {"et42", train_type::et42},
		    {"ep05", train_type::ep05},
		    {"181", train_type::skoda181},
		    {"182", train_type::skoda181} // na razie tak
		};
		std::string type;
		extract_value(type, "Type", line, "none");
		auto lookup = types.find(ToLower(type));
		trainType = lookup != types.end() ? lookup->second : train_type::generic;
	}

	if (trainType == train_type::emu)
	{

		IminLo = 1;
		IminHi = 2;
		imin = 1;
	}
}

namespace
{
// where a number of a .fiz was read, for the error log
std::string fiz_of(std::string const &Type)
{
	return std::format("the .fiz of {}", Type);
}

// a switch of Groups of WiperList (counted from 1) as the index of the switch, -1 for anything else
int wiperGroup(std::string_view const item)
{
	int group{0};
	if (auto const [last, error]{std::from_chars(item.data(), item.data() + item.size(), group)}; (error != std::errc{}) || (last != item.data() + item.size()))
	{
		return -1;
	}
	if ((group < 1) || (group > physics::Wipers::controlCount))
	{
		return -1;
	}
	return group - 1;
}
} // namespace

void physics::Vehicle::LoadFIZ_Load(std::string const &line)
{

	auto const acceptedloads{Split(extract_value("LoadAccepted", line), ',')};

	if (acceptedloads.empty())
	{
		return;
	}

	auto const minoffsets{Split(extract_value("LoadMinOffset", line), ',')};
	auto minoffset{0.f};
	auto minoffsetsiterator{std::begin(minoffsets)};
	// NOTE: last (if any) offset parameter retrieved from the list applies to the remainder of the list
	// TBD, TODO: include other load parameters in this system
	for (auto &load : acceptedloads)
	{
		if (minoffsetsiterator != std::end(minoffsets))
		{
			minoffset = data_number::read_or<float>(*minoffsetsiterator, minoffset, "LoadMinOffset", fiz_of(TypeName), logtype::file);
			++minoffsetsiterator;
		}
		LoadAttributes.emplace_back(ToLower(load), minoffset);
	}

	extract_value(maxLoad, "MaxLoad", line, "");
	extract_value(LoadQuantity, "LoadQ", line, "");
	extract_value(OverLoadFactor, "OverLoadFactor", line, "");
	extract_value(LoadSpeed, "LoadSpeed", line, "");
	extract_value(UnLoadSpeed, "UnLoadSpeed", line, "");
}

void physics::Vehicle::LoadFIZ_Headlights(std::string const &line)
{
	extract_value(refR, "LampRed", line, "");
	extract_value(refG, "LampGreen", line, "");
	extract_value(refB, "LampBlue", line, "");

	extract_value(dimMultiplier, "DimmedMultiplier", line, "");
	extract_value(normMultiplier, "NormalMultiplier", line, "");
	extract_value(highDimMultiplier, "HighbeamDimmedMultiplier", line, "");
	extract_value(highMultiplier, "HighBeamMultiplier", line, "");
}

void physics::Vehicle::LoadFIZ_Dimensions(std::string const &line)
{

	extract_value(Dim.L, "L", line, "");
	extract_value(Dim.H, "H", line, "");
	extract_value(Dim.W, "W", line, "");
	// height of the centre of gravity of the empty vehicle [m], for the criteria of derailment
	extract_value(CentreOfGravity, "CoGH", line, "");

	extract_value(Cx, "Cx", line, "0.3");
	// the running resistance from the file, see runningResistanceConstant: Ra [N per kN of the weight], Rb [N per kN of the
	// weight for each (km/h)^2], as the formulas of the railways w = a + b v^2 have them; kept per (m/s)^2
	physics::fiz::ReadNotNegative(runningResistanceConstant, "Ra", line);
	auto square{-1.0};
	physics::fiz::ReadNotNegative(square, "Rb", line);
	if (square >= 0.0)
	{
		runningResistanceSquare = square * 3.6 * 3.6;
	}
	if (Dim.H <= 2.0)
	{
		// gdyby nie było parametru, lepsze to niż zero
		Floor = static_cast<float>(Dim.H);
	}
	else
	{
		// zgodność wsteczna
		Floor = 0.0;
	}
	extract_value(Floor, "Floor", line, "");
}

void physics::Vehicle::LoadFIZ_Wheels(std::string const &line)
{

	extract_value(wheelDiameter, "D", line, "");
	WheelDiameterL = wheelDiameter; // gdyby nie było parametru, lepsze to niż zero
	extract_value(WheelDiameterL, "Dl", line, "");
	WheelDiameterT = wheelDiameter; // gdyby nie było parametru, lepsze to niż zero
	extract_value(WheelDiameterT, "Dt", line, "");

	extract_value(TrackW, "Tw", line, "");
	extract_value(AxleInertialMoment, "AIM", line, "");

	extract_value(AxleArangement, "Axle", line, "");
	nPoweredAxles = s2NPW(AxleArangement);
	nAxles = nPoweredAxles + s2NNW(AxleArangement);

	BearingType = extract_value("BearingType", line) == "Roll" ? 1 : 0;

	// the adhesion of each wheelset by the law of Polach (physics/components/wheelsetadhesion.h); without it, of the whole
	wheelsetAdhesion.config.enabled = extract_value("AdhesionModel", line) == "Polach";
	extract_value(aDist, "Ad", line, "");
	extract_value(bDist, "Bd", line, "");
	extract_value(rMin, "Rmin", line, "");

	if (AxleInertialMoment <= 0.0)
	{
		// approximation formula by youby
		auto const k = 472.0; // arbitrary constant
		AxleInertialMoment = k / 4.0 * std::pow(wheelDiameter, 4.0) * nAxles;
		mred = k * std::pow(wheelDiameter, 2.0) * nAxles;
		// no axles (AxleArangement) or no wheels: the moment the acceleration of the wheels is divided by isn't 0
		if (AxleInertialMoment <= 0.0)
			AxleInertialMoment = 1.0;
	}
}

namespace
{

// the Brake section of a vehicle with brake cylinders: their pressures and sizes, the rigging and the kind of the brake
void readBrakeCylinders(physics::Braking &brakes, std::string const &line)
{
	extract_value(brakes.config.maxCylinderPressure[0], "MaxLBP", line, "");
	if (brakes.config.maxCylinderPressure[0] < 0.01)
	{
		brakes.config.maxCylinderPressure[0] = brakes.config.maxCylinderPressure[3];
	}
	extract_value(brakes.config.maxCylinderPressure[1], "TareMaxBP", line, "");
	extract_value(brakes.config.maxCylinderPressure[2], "MedMaxBP", line, "");
	extract_value(brakes.config.maxCylinderPressure[4], "MaxASBP", line, "");
	if (brakes.config.maxCylinderPressure[4] < 0.01)
	{
		brakes.config.maxCylinderPressure[4] = 0.0;
	}

	extract_value(brakes.config.cylinders.radius, "BCR", line, "");
	extract_value(brakes.config.cylinders.stroke, "BCD", line, "");
	extract_value(brakes.config.cylinders.springForce, "BCS", line, "");
	extract_value(brakes.config.cylinders.slackAdjusterForce, "BSA", line, "");
	extract_value(brakes.config.cylinders.riggingEfficiency, "BRE", line, "1");

	extract_value(brakes.config.cylinders.leverRatio[0], "BCM", line, "");
	extract_value(brakes.config.cylinders.leverRatio[1], "BCMlo", line, "");
	extract_value(brakes.config.cylinders.leverRatio[2], "BCMHi", line, "");

	brakes.config.pressureToForce = 100 * std::numbers::pi * std::pow(brakes.config.cylinders.radius, 2); // w kN/bar

	if (brakes.config.cylinders.leverRatio[1] > 0.0 || brakes.config.maxCylinderPressure[1] > 0.0)
	{
		brakes.loadSetting = 1;
	}
	else
	{
		brakes.loadSetting = 0;
	}

	brakes.config.cylinderVolume = std::numbers::pi * std::pow(brakes.config.cylinders.radius, 2) * brakes.config.cylinders.stroke * brakes.config.cylinders.count;
	extract_value(brakes.config.valveVolume, "BVV", line, "");

	{
		std::map<std::string, int, std::less<>> brakemethods{{"P10-Bg", bp_P10Bg},  {"P10-Bgu", bp_P10Bgu},  {"FR513", bp_FR513}, {"FR510", bp_FR510},          {"Cosid", bp_Cosid},
		                                        {"P10yBg", bp_P10yBg}, {"P10yBgu", bp_P10yBgu}, {"Disk1", bp_D1},    {"Disk1+Mg", bp_D1 + bp_MHS}, {"Disk2", bp_D2}};
		auto lookup = brakemethods.find(extract_value("BM", line));
		brakes.config.method = lookup != brakemethods.end() ? lookup->second : 0;
	}

	extract_value(brakes.config.rapidRatio, "RM", line, "1");
	extract_value(brakes.config.rapidSpeed, "RV", line, "55");
	// the two speeds of the rapid step of an LSt valve (TLSt::SetRapidSpeeds()); the EStED, which derives from it, switches
	// at RV and doesn't read them
	extract_value(brakes.config.rapidOnSpeed, "RapidOnSpeed", line, "");
	extract_value(brakes.config.rapidOffSpeed, "RapidOffSpeed", line, "");
	// the friction of the pair falling with the speed, as that of the pads of a disc brake does [1/(km/h)]
	physics::fiz::ReadNotNegative(brakes.config.frictionSpeedFade, "DiskMuV", line);
	// the nozzles of the impulse chamber of a KE valve, which set the times its cylinders fill and empty in: that of G and
	// the one which opens beside it in P and R, in the unit of the valve's flows
	physics::fiz::ReadPositive(brakes.config.chamberNozzles.fillG, "KEFillG", line);
	physics::fiz::ReadNotNegative(brakes.config.chamberNozzles.fillPR, "KEFillPR", line);
	physics::fiz::ReadPositive(brakes.config.chamberNozzles.releaseG, "KEReleaseG", line);
	physics::fiz::ReadNotNegative(brakes.config.chamberNozzles.releasePR, "KEReleasePR", line);
}

} // namespace

void physics::Vehicle::LoadFIZ_Brake(std::string const &line)
{

	extract_value(brakes.config.distributorParameters, "BrakeValve", line, "");
	BrakeValveDecode(brakes.config.distributorParameters);
	BrakeSubsystemDecode();

	extract_value(brakes.config.blocksPerAxle, "NBpA", line, "");
	extract_value(brakes.config.maxForce, "MBF", line, "");
	extract_value(brakes.config.distributorSize, "Size", line, "");
	extract_value(brakes.config.trackBrakeForce, "TBF", line, "");
	brakes.config.trackBrakeForce *= 1000.0;

	extract_value(brakes.config.maxCylinderPressure[3], "MaxBP", line, "");
	if (brakes.config.maxCylinderPressure[3] > 0.0)
	{

		extract_value(brakes.config.cylinders.count, "BCN", line, "");
		if (brakes.config.cylinders.count > 0)
		{
			readBrakeCylinders(brakes, line);
		}
	}
	else
	{
		// maxbrakepress[3] == 0 or less
		brakes.config.pressureToForce = 0;
	}

	// Ra 2014-07: trochę niedokładności
	// the draws are sequenced: the order of the operands of '-' is unspecified, and GCC and MSVC draw them the other way round
	auto const firstdraw{Random(10)};
	brakes.controlReservoirPressure = 5 + 0.001 * (Random(10) - firstdraw);
	extract_value(brakes.controlReservoirPressure, "HiPP", line, "");
	brakes.config.pipeHighPressure = brakes.controlReservoirPressure;
	brakes.config.pipeLowPressure = std::min(brakes.config.pipeHighPressure, 3.5);
	extract_value(brakes.config.pipeLowPressure, "LoPP", line, "");
	brakes.config.pipePressureRange = brakes.config.pipeHighPressure - brakes.config.pipeLowPressure;

	extract_value(air.config.mainReservoirVolume, "Vv", line, "");
	/*
	    if( VeselVolume == 0.0 ) { VeselVolume = 0.01; }
	*/
	extract_value(air.compressor.config.minPressure, "MinCP", line, "");
	extract_value(air.compressor.config.maxPressure, "MaxCP", line, "");
	physics::fiz::ReadNotNegative(air.compressor.config.secondPressure, "MinCP2", line);
	extract_value(air.compressor.config.minPressureCabB, "MinCP_B", line, "");
	extract_value(air.compressor.config.maxPressureCabB, "MaxCP_B", line, "");
	extract_value(air.compressor.config.tankValve, "CompressorTankValve", line, "");
	extract_value(air.compressor.config.speed, "CompressorSpeed", line, "");
	extract_value(brakes.emergencyValve.offPressure, "MinEVP", line, "");
	extract_value(brakes.emergencyValve.onPressure, "MaxEVP", line, "");
	extract_value(brakes.emergencyValve.area, "EVArea", line, "");
	extract_value(brakes.config.universalButtonActions[0], "UBB1", line, "");
	extract_value(brakes.config.universalButtonActions[1], "UBB2", line, "");
	extract_value(brakes.config.universalButtonActions[2], "UBB3", line, "");
	extract_value(brakes.pipeLock.onPressure, "LPOn", line, "-1");
	extract_value(brakes.pipeLock.offPressure, "LPOff", line, "-1");
	extract_value(brakes.pipeLock.unlockHandlePosition, "HandlePipeUnlockPos", line, "-3");
	extract_value(brakes.config.emergencyCutsOffDriverValve, "EmergencyCutsOffHandle", line, "");
	{
		std::map<std::string, CompressorSupply, std::less<>> compressorpowers{
		    {"Main", CompressorSupply::mainCircuit},
		    // the default: powered by the converter, switched by hand
		    {"Converter", CompressorSupply::converter},
		    {"Engine", CompressorSupply::engine}, // equivalent of Main
		    {"Coupler1", CompressorSupply::frontUnitConverter}, // włączana w silnikowym EZT z przodu
		    {"Coupler2", CompressorSupply::rearUnitConverter} // włączana w silnikowym EZT z tyłu
		};
		auto lookup = compressorpowers.find(extract_value("CompressorPower", line));
		air.compressor.config.supply = lookup != compressorpowers.end() ? lookup->second : CompressorSupply::converterManual;
	}
	extract_value(air.compressor.config.startDelay, "CompressorStartDelay", line, "");

	if (true == extract_value(air.config.leakRate, "AirLeakRate", line, ""))
	{
		// the parameter is provided in form of a multiplier, where 1.0 means the default rate of 0.01
		air.config.leakRate *= 0.01;
	}

	// the main pipe fed from the brake pipe while the vehicle is hauled dead, and the reservoir of the air springs
	physics::fiz::ReadNotNegative(brakes.config.haulSupplyArea, "HaulSupply", line);
	physics::fiz::ReadNotNegative(air.suspension.config.volume, "SuspVolume", line);
	physics::fiz::ReadNotNegative(air.suspension.config.minPressure, "SuspMinPress", line);
	physics::fiz::ReadPositive(air.suspension.config.valveArea, "SuspArea", line);

	extract_value(ReleaserEnabledOnlyAtNoPowerPos, "ReleaserPowerPosLock", line, EngineType == TEngineType::DieselEngine || EngineType == TEngineType::DieselElectric ? "yes" : "no");

	if (air.compressor.config.minPressureCabB > 0.0)
	{
		air.compressor.config.minPressureCabA = air.compressor.config.minPressure;
		air.compressor.config.cabDependent = true;
	}
	else
	{
		air.compressor.config.minPressureCabB = air.compressor.config.minPressure;
	}
	if (air.compressor.config.maxPressureCabB > 0.0)
	{
		air.compressor.config.maxPressureCabA = air.compressor.config.maxPressure;
		air.compressor.config.cabDependent = true;
	}
	else
	{
		air.compressor.config.maxPressureCabB = air.compressor.config.maxPressure;
	}
}

void physics::Vehicle::LoadFIZ_Doors(std::string const &line)
{

	std::map<std::string, control_t, std::less<>> doorcontrols{
	    {"Passenger", control_t::passenger}, {"AutomaticCtrl", control_t::autonomous}, {"DriverCtrl", control_t::driver}, {"Conductor", control_t::conductor}, {"Mixed", control_t::mixed}};
	// opening method
	{
		auto lookup = doorcontrols.find(extract_value("OpenCtrl", line));
		Doors.open_control = lookup != doorcontrols.end() ? lookup->second : control_t::passenger;
	}
	// closing method
	{
		auto lookup = doorcontrols.find(extract_value("CloseCtrl", line));
		Doors.close_control = lookup != doorcontrols.end() ? lookup->second : control_t::passenger;
	}
	// automatic closing conditions
	extract_value(Doors.auto_duration, "DoorStayOpen", line, "");
	extract_value(Doors.auto_velocity, "DoorAutoCloseVel", line, "");
	extract_value(Doors.auto_include_remote, "DoorAutoCloseRemote", line, "");
	// operation permit
	extract_value(Doors.permit_needed, "DoorNeedPermit", line, "");
	// the door closure lamp (SOD) of the cab signals the doors of the whole consist
	extract_value(Doors.closure_signal, "DoorClosureSignal", line, "");
	{
		auto permitpresets = Split(extract_value("DoorPermitList", line), '|');
		for (auto const &permit : permitpresets)
		{
			Doors.permit_presets.emplace_back(data_number::read_or<int>(permit, 0, "DoorPermitList", fiz_of(TypeName), logtype::file));
		}
		if (false == Doors.permit_presets.empty())
		{
			// HACK: legacy position indices start from 1, so we deduct 1 to arrive at proper index into the array
			extract_value(Doors.permit_preset, "DoorPermitListDefault", line, "1");
			Doors.permit_preset = std::min<int>(static_cast<int>(Doors.permit_presets.size()), Doors.permit_preset) - 1;
		}
	}

	extract_value(Doors.open_rate, "OpenSpeed", line, "");
	extract_value(Doors.open_delay, "DoorOpenDelay", line, "");
	extract_value(Doors.close_rate, "CloseSpeed", line, "");
	extract_value(Doors.close_delay, "DoorCloseDelay", line, "");
	extract_value(Doors.range, "DoorMaxShiftL", line, "");
	extract_value(Doors.range, "DoorMaxShiftR", line, "");
	extract_value(Doors.range_out, "DoorMaxShiftPlug", line, "");
	// folding doors: the hold at half way on closing [s], none without it
	extract_value(Doors.foldHold, "DoorFoldHold", line, "");

	std::map<std::string, int, std::less<>> doortypes{
	    {"Shift", 1},
	    {"Rotate", 2},
	    {"Fold", 3},
	    {"Plug", 4},
	};
	// opening method
	{
		auto lookup = doortypes.find(extract_value("DoorOpenMethod", line));
		Doors.type = lookup != doortypes.end() ? lookup->second : 2; // default type is plain, rotating door
	}

	extract_value(Doors.has_warning, "DoorClosureWarning", line, "");
	extract_value(Doors.has_autowarning, "DoorClosureWarningAuto", line, "");
	extract_value(Doors.has_lock, "DoorBlocked", line, "");
	extract_value(Doors.doorLockSpeed, "DoorLockSpeed", line, "");
	{
		using enum control_t;
		auto const remotedoorcontrol{Doors.open_control == driver || Doors.open_control == conductor || Doors.open_control == mixed};

		extract_value(Doors.voltage, "DoorVoltage", line, remotedoorcontrol ? "24" : "0");
	}

	extract_value(Doors.step_rate, "PlatformSpeed", line, "");
	extract_value(Doors.step_range, "PlatformMaxShift", line, "");

	std::string platformopenmethod;
	extract_value(platformopenmethod, "PlatformOpenMethod", line, "");
	if (platformopenmethod == "Shift")
	{
		Doors.step_type = 1;
	} // przesuw

	extract_value(MirrorMaxShift, "MirrorMaxShift", line, "");
	extract_value(MirrorVelClose, "MirrorVelClose", line, "");

	extract_value(DoorsOpenWithPermitAfter, "DoorOpenWithPermit", line, "");
	extract_value(doorsPermitLightBlinking, "DoorsPermitLightBlinking", line, "");
}
namespace
{


using physics::fiz::ReadLimited;
using physics::fiz::ReadNotNegative;
using physics::fiz::ReadPositive;

// the value of an optional key of the line, or the default without it
double optional_value(std::string const &Line, std::string const &Key, double const Default)
{
	auto value{Default};
	extract_value(value, Key, Line, "");
	return value;
}

// the value of an optional key of the line given in kilo-units, in units; or the default (in units) without it
double optional_kilo_value(std::string const &Line, std::string const &Key, double const Default)
{
	auto value{0.0};
	return extract_value(value, Key, Line, "") && value > 0.0 ? value * 1000.0 : Default;
}

// the play of a coupling as made, for each kind: a screw coupling is tightened so that the buffers touch, the knuckles of
// an automatic coupler have about a centimetre between them, a chain hangs loose
double default_slack(TCouplerType const Type)
{
	switch (Type)
	{
	case TCouplerType::Automatic:
		return 0.005;
	case TCouplerType::Chain:
		return 0.05;
	default:
		return 0.0;
	}
}

// the parameters of the physical model of the coupling (couplerphysics in eu07.ini, see couplerphysics.h), taken from
// those of the legacy model, and the optional keys of the .fiz for what the legacy model doesn't have:
//   Slack [m] the play of the coupling of this end, negative for a screw coupling tightened to press the buffers in
//   ProgB, ProgC [-] progression of the buffers and of the draw gear, 0 linear, up to 0.9
//   UnloadB, UnloadC [-] force of the unloading curve of the buffers and of the draw gear to that of the loading one
//   FyieldC [kN] the force past which the link stretches for good; DbreakC [m] the elongation at which it breaks
//   kL [kN/m] stiffness of the steel parts past the travel of the springs; FcrushB [kN] the buffers give under it
//   RestitutionSolid [-] coefficient of restitution of a hit on the springs gone solid
coupler_physics::end_parameters coupler_physics_parameters(TCoupling const &Coupler, std::string const &Line)
{
	coupler_physics::end_parameters parameters;
	parameters.buffers = {Coupler.SpringKB, Coupler.DmaxB, std::clamp(optional_value(Line, "ProgB", 0.5), 0.0, 0.9)};
	parameters.draw_gear = {Coupler.SpringKC, Coupler.DmaxC, std::clamp(optional_value(Line, "ProgC", 0.3), 0.0, 0.9)};
	// only a screw coupling can be tightened to press the buffers in, and not past their travel
	auto const tightest{Coupler.CouplerType == TCouplerType::Screw ? -Coupler.DmaxB : 0.0};
	parameters.slack = std::max(optional_value(Line, "Slack", default_slack(Coupler.CouplerType)), tightest);
	// the legacy model sprang back at beta of the force it was loaded with
	auto const unloading{Coupler.beta > 0.0 && Coupler.beta < 1.0 ? Coupler.beta : 0.5};
	parameters.buffers_unloading = std::clamp(optional_value(Line, "UnloadB", unloading), 0.05, 1.0);
	parameters.draw_gear_unloading = std::clamp(optional_value(Line, "UnloadC", unloading), 0.05, 1.0);
	// as much as the legacy model had
	parameters.damping = CouplerTune * (Coupler.FmaxC + Coupler.FmaxB) * std::max(Coupler.beta, 0.0);

	// FmaxC is the rated breaking force of the coupling
	auto const ultimate{std::max(Coupler.FmaxC, 1.0)};
	auto const yield{std::min(optional_kilo_value(Line, "FyieldC", 0.8 * ultimate), ultimate)};
	auto const elongation{std::max(optional_value(Line, "DbreakC", 0.02), 0.001)};
	parameters.link = {yield, ultimate, std::max((ultimate - yield) / elongation, 1.0), Coupler.CouplerType != TCouplerType::Articulated};
	// the steel parts give a few millimetres under the rated force
	parameters.link_stiffness = optional_kilo_value(Line, "kL", ultimate / 0.003);
	parameters.crush_force = optional_kilo_value(Line, "FcrushB", 2.5 * std::max(Coupler.FmaxB, Coupler.FmaxC));
	parameters.solid_restitution = std::clamp(optional_value(Line, "RestitutionSolid", parameters.solid_restitution), 0.05, 0.95);
	return parameters;
}

void scale_strength(coupler_physics::link_strength &Link, double const Factor)
{
	Link.yield *= Factor;
	Link.ultimate *= Factor;
}

// the optional keys of the collisions past the buffers (physics.collisions new, see collision.h), what's not given
// comes from the kind of the vehicle:
//   FcrushPeak, FcrushPlateau [kN] the force the end starts to crush at, and keeps crushing at
//   CrushOnset, CrushDensify, CrushLimit [m] the crush the peak drops at, it packs down past, it can't go past
//   CrushHardening [1/m] the growth of the force past CrushDensify, to the plateau for each metre
//   FcrushMax [kN] the most force it gives at, never below the peak nor the plateau: it packs down to it, crushing on
//     at it to CrushLimit
//   CrashZone [yes/no] built to EN 15227: energy absorbers and anticlimbers; AntiClimber [yes/no] on its own
//   BufferHeight [m] of the empty vehicle above the rail
//   BufferCategory [A/B/C/L/P] the buffers of EN 15551 (P those of the coaches) in place of kB and DmaxB
collision::end_definition collision_definition(std::string const &Line)
{
	collision::end_definition definition;
	auto const number = [&Line](std::string const &Key, double const Scale) -> std::optional<double> {
		if (auto value{0.0}; extract_value(value, Key, Line, "") && value >= 0.0)
		{
			return value * Scale;
		}
		return std::nullopt;
	};
	auto const flag = [&Line](std::string const &Key) -> std::optional<bool> {
		if (auto value{false}; extract_value(value, Key, Line, ""))
		{
			return value;
		}
		return std::nullopt;
	};
	definition.peak = number("FcrushPeak", 1000.0);
	definition.plateau = number("FcrushPlateau", 1000.0);
	definition.onset = number("CrushOnset", 1.0);
	definition.densify = number("CrushDensify", 1.0);
	definition.hardening = number("CrushHardening", 1.0);
	definition.ceiling = number("FcrushMax", 1000.0);
	definition.limit = number("CrushLimit", 1.0);
	definition.crash_zone = flag("CrashZone");
	definition.anticlimber = flag("AntiClimber");
	definition.buffer_height = number("BufferHeight", 1.0);
	return definition;
}

// how a device starts, by the word of the .fiz for it
std::map<std::string, start_t, std::less<>> startTypes()
{
	using enum start_t;
	return {{"Disabled", disabled}, {"Manual", manual},       {"Automatic", automatic}, {"Mixed", manualwithautofallback},
	        {"Battery", battery},   {"Converter", converter}, {"Direction", direction}};
}

} // namespace

void physics::Vehicle::LoadFIZ_BuffCoupl(std::string const &line, int const Index)
{

	TCoupling *thiscoupler;
	if (Index == 2)
	{
		thiscoupler = &Couplers[1];
	}
	else
	{
		thiscoupler = &Couplers[0];
	}

	std::map<std::string, TCouplerType, std::less<>> couplertypes{
	    {"Automatic", TCouplerType::Automatic}, {"Screw", TCouplerType::Screw}, {"Chain", TCouplerType::Chain}, {"Bare", TCouplerType::Bare}, {"Articulated", TCouplerType::Articulated},
	};
	auto lookup = couplertypes.find(extract_value("CType", line));
	thiscoupler->CouplerType = lookup != couplertypes.end() ? lookup->second : TCouplerType::NoCoupler;

	extract_value(thiscoupler->SpringKC, "kC", line, "");
	extract_value(thiscoupler->DmaxC, "DmaxC", line, "");
	extract_value(thiscoupler->FmaxC, "FmaxC", line, "");
	extract_value(thiscoupler->SpringKB, "kB", line, "");
	extract_value(thiscoupler->DmaxB, "DmaxB", line, "");
	extract_value(thiscoupler->FmaxB, "FmaxB", line, "");
	extract_value(thiscoupler->beta, "beta", line, "");
	// the sets are numbers in the definition, the sums of the numbers of the kinds of coupling
	auto automaticflag{thiscoupler->AutomaticCouplingFlag.Bits()};
	extract_value(automaticflag, "AutomaticFlag", line, "");
	thiscoupler->AutomaticCouplingFlag = CouplingSet::FromBits(automaticflag);
	auto allowedflag{thiscoupler->AllowedFlag.Bits()};
	extract_value(allowedflag, "AllowedFlag", line, "");
	// negative: the coupling is permanent besides
	thiscoupler->AllowedFlag = allowedflag < 0 ? CouplingSet::FromBits(-allowedflag) | Coupling::permanent : CouplingSet::FromBits(allowedflag);
	auto powercoupling{thiscoupler->PowerCoupling.Bits()};
	extract_value(powercoupling, "PowerCoupling", line, "");
	thiscoupler->PowerCoupling = CouplingSet::FromBits(powercoupling);
	auto powerflag{thiscoupler->PowerFlag.Bits()};
	extract_value(powerflag, "PowerFlag", line, "");
	thiscoupler->PowerFlag = CouplingSet::FromBits(powerflag);
	extract_value(thiscoupler->control_type, "ControlType", line, "");

	if (thiscoupler->CouplerType != TCouplerType::NoCoupler && thiscoupler->CouplerType != TCouplerType::Bare && thiscoupler->CouplerType != TCouplerType::Articulated)
	{

		thiscoupler->SpringKC *= 1000;
		thiscoupler->FmaxC *= 1000;
		thiscoupler->SpringKB *= 1000;
		thiscoupler->FmaxB *= 1000;
	}
	else if (thiscoupler->CouplerType == TCouplerType::Bare)
	{

		thiscoupler->SpringKC = 50.0 * emptyMass + Ftmax / 0.05;
		thiscoupler->DmaxC = 0.05;
		thiscoupler->FmaxC = 100.0 * emptyMass + 2 * Ftmax;
		thiscoupler->SpringKB = 60.0 * emptyMass + Ftmax / 0.05;
		thiscoupler->DmaxB = 0.05;
		thiscoupler->FmaxB = 50.0 * emptyMass + 2.0 * Ftmax;
		thiscoupler->beta = 0.3;
	}
	else if (thiscoupler->CouplerType == TCouplerType::Articulated)
	{
		thiscoupler->SpringKC = 4500 * 1000;
		thiscoupler->FmaxC = 850 * 1000;
		thiscoupler->SpringKB = 9200 * 1000;
		thiscoupler->FmaxB = 320 * 1000;
		thiscoupler->beta = 0.55;
		// the spring force is taken up to Dmax only, past it the vehicles collide (CollisionDetect()); so the joint
		// carries the full FmaxC either way before it gives. with 0.05 m it carried 225 kN, short of what a loaded
		// articulated wagon in a freight train takes, which then collided at every step (eu07/maszyna#553)
		thiscoupler->DmaxC = std::max(0.05, thiscoupler->FmaxC / thiscoupler->SpringKC);
		thiscoupler->DmaxB = std::max(0.05, thiscoupler->FmaxC / thiscoupler->SpringKB);
	}

	// the buffers of a category of EN 15551 in place of the springs given
	auto const categoryname{extract_value("BufferCategory", line)};
	auto const category{categoryname.empty() ? std::nullopt : collision::buffer_category_of(categoryname.front())};
	auto const buffered{thiscoupler->CouplerType != TCouplerType::NoCoupler && thiscoupler->CouplerType != TCouplerType::Bare && thiscoupler->CouplerType != TCouplerType::Articulated};
	if (category && buffered)
	{
		auto const linear{collision::buffer_curve(*category, 0.0)};
		thiscoupler->SpringKB = linear.stiffness;
		thiscoupler->DmaxB = linear.travel;
	}
	thiscoupler->physics = coupler_physics_parameters(*thiscoupler, line);
	if (category && buffered)
	{
		thiscoupler->physics.buffers = collision::buffer_curve(*category, thiscoupler->physics.buffers.progression);
	}
	thiscoupler->collision = collision_definition(line);
	thiscoupler->collision.buffers = category;

	if (Index == 0)
	{
		// 0 indicates single entry for both couplers
		Couplers[1] = Couplers[0];
	}
	// each coupling as made is a little stronger than its rated force, a different one at each end
	for (auto const end : VehicleEnds)
	{
		if (Index == 0 || end == (Index == 2 ? VehicleEnd::rear : VehicleEnd::front))
		{
			scale_strength(Couplers[end].physics.link, coupler_physics::strength_scatter(Name, NumberOf(end)));
		}
	}
}

void physics::Vehicle::LoadFIZ_TurboPos(std::string const &Input)
{

	extract_value(TurboTest, "TurboPos", Input, "");
}

void physics::Vehicle::LoadFIZ_Cntrl(std::string const &line)
{

	LoadFIZ_CntrlBrakes(line);
	LoadFIZ_CntrlControllers(line);
	LoadFIZ_CntrlStarts(line);
}

// Cntrl.: the brake system, the handles, the brake delays and the local and manual brakes
void physics::Vehicle::LoadFIZ_CntrlBrakes(std::string const &line)
{
	{
		using enum TBrakeSystem;
		std::map<std::string, TBrakeSystem, std::less<>> brakesystems{{"Pneumatic", Pneumatic}, {"ElectroPneumatic", ElectroPneumatic}};
		auto lookup = brakesystems.find(extract_value("BrakeSystem", line));
		brakes.config.kind = lookup != brakesystems.end() ? lookup->second : Individual;
	}
	if (brakes.config.kind != TBrakeSystem::Individual)
	{
		LoadFIZ_CntrlTrainBrake(line);
	} // brakesystem != individual

	// localbrake
	{
		using enum TLocalBrake;
		std::map<std::string, TLocalBrake, std::less<>> localbrakes{{"ManualBrake", ManualBrake}, {"PneumaticBrake", PneumaticBrake}, {"HydraulicBrake", HydraulicBrake}};
		auto lookup = localbrakes.find(extract_value("LocalBrake", line));
		brakes.config.localKind = lookup != localbrakes.end() ? lookup->second : NoBrake;
	}
	// mbrake
	extract_value(brakes.config.hasHandBrake, "ManualBrake", line, "");
}

// Cntrl.: of a vehicle with a train brake, its positions, delays, modes, handles, load weighing and anti-slip brake
void physics::Vehicle::LoadFIZ_CntrlTrainBrake(std::string const &line)
{
	using enum TBrakeHandle;

	extract_value(brakes.config.handlePositions, "BCPN", line, "");
	for (int idx = 0; idx < 4; ++idx)
	{

		extract_value(brakes.config.delays[idx], std::format("BDelay{}", idx + 1), line, "");
	}
	// brakedelays, brakedelayflag
	{
		std::map<std::string, int, std::less<>> brakedelays{{"GPR", bdelay_G + bdelay_P + bdelay_R},
		                                       {"PR", bdelay_P + bdelay_R},
		                                       {"GP", bdelay_G + bdelay_P},
		                                       {"R", bdelay_R},
		                                       {"P", bdelay_P},
		                                       {"G", bdelay_G},
		                                       {"GPR+Mg", bdelay_G + bdelay_P + bdelay_R + bdelay_M},
		                                       {"PR+Mg", bdelay_P + bdelay_R + bdelay_M}};
		std::map<std::string, int, std::less<>> brakedelayflags{{"R", bdelay_R}, {"P", bdelay_P}, {"G", bdelay_G}};
		std::string brakedelay;
		extract_value(brakedelay, "BrakeDelays", line, "");
		auto lookup = brakedelays.find(brakedelay);
		brakes.config.availableDelays = lookup != brakedelays.end() ? lookup->second : 0;
		lookup = brakedelayflags.find(brakedelay);
		brakes.delaySetting = lookup != brakedelayflags.end() ? lookup->second : 0;
	}
	// brakeopmode
	{
		std::map<std::string, int, std::less<>> brakeopmodes{{"PN", bom_PS + bom_PN}, {"PNEP", bom_PS + bom_PN + bom_EP}, {"PNEPMED", bom_PS + bom_PN + bom_EP + bom_MED}};
		auto lookup = brakeopmodes.find(extract_value("BrakeOpModes", line));
		brakes.config.availableOperatingModes = lookup != brakeopmodes.end() ? lookup->second : 0;
	}
	// brakehandle
	{
		std::map<std::string, TBrakeHandle, std::less<>> brakehandles{
		    {"FV4a", FV4a},       {"test", testH},    {"D2", D2},      {"MHZ_EN57", MHZ_EN57}, {"MHZ_K5P", MHZ_K5P},
		    {"MHZ_K8P", MHZ_K8P}, {"MHZ_6P", MHZ_6P}, {"M394", M394},  {"Knorr", Knorr},       {"Westinghouse", West},
		    {"FVel6", FVel6},     {"FVE408", FVE408}, {"St113", St113}};
		auto lookup = brakehandles.find(extract_value("BrakeHandle", line));
		brakes.config.driverValveType = lookup != brakehandles.end() ? lookup->second : NoHandle;
	}
	extract_value(brakes.config.driverValveSettings.automaticOverload, "HAO", line, "");
	extract_value(brakes.config.driverValveSettings.manualOverload, "HMO", line, "");
	extract_value(brakes.config.driverValveSettings.genericParameter1, "HGDP1", line, "");
	extract_value(brakes.config.driverValveSettings.genericParameter2, "HGDP2", line, "");
	extract_value(brakes.config.driverValveSettings.overloadMaxPressure, "OMP", line, "");
	extract_value(brakes.config.driverValveSettings.overloadPressureDecrease, "OPD", line, "");
	physics::fiz::ReadNotNegative(brakes.config.driverValveSettings.automaticOverloadPressure, "OMPAuto", line);
	physics::fiz::ReadNotNegative(brakes.config.driverValveSettings.fillRate, "BPFillRate", line);
	// brakelochandle
	{
		std::map<std::string, TBrakeHandle, std::less<>> locbrakehandles{{"FD1", FD1}, {"Knorr", Knorr}, {"Westinghouse", West}};
		auto lookup = locbrakehandles.find(extract_value("LocBrakeHandle", line));
		brakes.config.independentValveType = lookup != locbrakehandles.end() ? lookup->second : NoHandle;
	}
	physics::fiz::ReadNotNegative(brakes.config.independentFillSpeed, "LocBrakeFillSpeed", line);
	physics::fiz::ReadNotNegative(brakes.config.independentReleaseSpeed, "LocBrakeReleaseSpeed", line);

	// mbpm
	if (true == extract_value(brakes.config.maxPressureMass, "MaxBPMass", line, ""))
	{
		// NOTE: only convert the value from tons to kilograms if the entry is present in the config file
		brakes.config.maxPressureMass *= 1000.0;
	}

	// asbtype
	LoadFIZ_CntrlAntiSlipBrake(ToLower(extract_value("ASB", line)));
}

// Cntrl.: the kind of the anti-slip brake, by hand or automatic only for a vehicle with a brake handle
void physics::Vehicle::LoadFIZ_CntrlAntiSlipBrake(std::string_view const asb)
{
	if (asb == "yes")
	{
		brakes.config.antiSlipType = 128;
	}
	else if (brakes.config.handlePositions > 0 && asb == "manual")
	{
		brakes.config.antiSlipType = 1;
	}
	else if (brakes.config.handlePositions > 0 && asb == "automatic")
	{
		brakes.config.antiSlipType = 2;
	}
}

// Cntrl.: the controllers, their delays, the cab and the switches of the driver's desk
void physics::Vehicle::LoadFIZ_CntrlControllers(std::string const &line)
{
	// maksymalna predkosc dostepna na tarczce predkosciomierza
	extract_value(maxTachoSpeed, "MaxTachoSpeed", line, "");

	// horns
	{
		std::map<std::string, horn_supply, std::less<>> const hornsupplies{{"Pneumatic", horn_supply::air}, {"Electric", horn_supply::electric}};
		auto lookup = hornsupplies.find(extract_value("HornType", line));
		hornSupply = lookup != hornsupplies.end() ? lookup->second : horn_supply::air;
		lookup = hornsupplies.find(extract_value("Horn3Type", line));
		Horn3Supply = lookup != hornsupplies.end() ? lookup->second : hornSupply;
	}

	// dynamicbrake
	{
		std::map<std::string, int, std::less<>> dynamicbrakes{{"Passive", dbrake_passive}, {"Switch", dbrake_switch}, {"Reversal", dbrake_reversal}, {"Automatic", dbrake_automatic}};
		auto lookup = dynamicbrakes.find(extract_value("DynamicBrake", line));
		brakes.electrodynamic.type = lookup != dynamicbrakes.end() ? lookup->second : dbrake_none;
		extract_value(brakes.electrodynamic.ammeters, "DBAM", line, "");
	}

	// split ED/pneumatic brake control: when true the local brake operates only on the
	// pneumatic locomotive cylinder while electrodynamic braking is commanded by a
	// separate "dynamicbrakectrl" lever (or the negative range of jointctrl).
	extract_value(brakes.electrodynamic.splitFromPneumatic, "SplitEDPneumaticBrake", line, "");
	// number of stepped positions for the dedicated ED brake controller (default 10)
	brakes.electrodynamic.controllerPositions = 10;
	extract_value(brakes.electrodynamic.controllerPositions, "DBPN", line, "");
	if (brakes.electrodynamic.controllerPositions < 1)
	{
		brakes.electrodynamic.controllerPositions = 10;
	}

	extract_value(MainCtrlPosNo, "MCPN", line, "");
	// the positions of the controller index RList, and the one after the current is read as well
	MainCtrlPosNo = size_within(MainCtrlPosNo, 0, ResArraySize - 1, "MCPN", TypeName);
	extract_value(scndCtrlPosNo, "SCPN", line, "");
	extract_value(ScndInMain, "SCIM", line, "");
	extract_value(mainCtrlMaxDirChangePos, "DirChangeMaxPos", line, "");

	if (auto const autorelay{ToLower(extract_value("AutoRelay", line))}; autorelay == "optional")
	{
		autoRelayType = 2;
	}
	else if (autorelay == "yes")
	{
		autoRelayType = 1;
	}
	else
	{
		autoRelayType = 0;
	}
	// a key of its own rather than a new AutoRelay value: an exe that doesn't know it reads the line as before, and the value
	// stays Optional, which every check of the switch looks for
	extract_value(fieldShuntSwitch, "FieldShuntSwitch", line, "");

	extract_value(CoupledCtrl, "CoupledCtrl", line, "");
	extract_value(HasCamshaft, "Camshaft", line, "");
	extract_value(EIMCtrlType, "EIMCtrlType", line, "");
	EIMCtrlType = std::clamp(EIMCtrlType, 0, 3);
	extract_value(brakes.config.independentTraxx, "LocalBrakeTraxx", line, "");
	// the pace of the independent brake of the Traxx kind, the share of its whole in a second
	physics::fiz::ReadPositive(brakes.config.independentTraxxRate, "LocalBrakeTraxxRate", line);
	// the handles which spring back in the cab; no by default, as before
	extract_value(brakes.config.driverValveSprings, "BrakeHandleSprings", line, "");
	extract_value(brakes.config.independentSprings, "LocBrakeHandleSprings", line, "");
	extract_value(brakes.config.driverValveFirstStage, "BrakeHandleFirstStage", line, "");
	extract_value(brakes.config.independentTraxxAck, "LocalBrakeTraxxAck", line, "");
	extract_value(brakes.independentWatch.config.speed, "LocalBrakeTraxxSpeed", line, "");
	extract_value(brakes.independentWatch.config.time, "LocalBrakeTraxxTime", line, "");
	extract_value(brakes.independentWatch.config.distance, "LocalBrakeTraxxDistance", line, "");
	extract_value(brakes.independentWatch.config.warning, "LocalBrakeTraxxWarning", line, "");
	extract_value(EIMCtrlAdditionalZeros, "EIMCtrlAddZeros", line, "");
	extract_value(eimCtrlEmergency, "EIMCtrlEmergency", line, "");
	// Elf (EIMCtrlType 2): an emergency brake position below the controller's position 0, which shifts the other positions up by one
	extract_value(eimCtrlMainEmergency, "EIMCtrlMainEmergency", line, "");
	if (auto const elfpositions{4 + EIMCtrlEmergencyPositions()}; EIMCtrlEmergencyPositions() > 0 && MainCtrlPosNo < elfpositions)
	{
		// the old positions in the file: without the fix-up the controller would have no power position, and the
		// reverser would stop working at neutral (DirChangeMaxPos read before, in the old positions)
		mainCtrlMaxDirChangePos += EIMCtrlEmergencyPositions();
		ErrorLog(std::format("Bad fiz: EIMCtrlMainEmergency needs MCPN={} in {}, DirChangeMaxPos taken as {}", elfpositions, TypeName, mainCtrlMaxDirChangePos));
		MainCtrlPosNo = elfpositions;
	}
	// the universal controller (EIMCtrlType 3): the first row of its UCList, which MCPN counts already, is an emergency brake position
	std::string emergency;
	extract_value(emergency, "UniCtrlEmergency", line, "");
	if (emergency == "BrakePipe")
	{
		uniCtrlEmergency = UniversalEmergency::brakePipe;
	}
	else if (emergency == "Blending")
	{
		uniCtrlEmergency = UniversalEmergency::blending;
	}
	else if (false == emergency.empty())
	{
		ErrorLog(std::format("Bad fiz: UniCtrlEmergency={} in {} is neither BrakePipe nor Blending, ignored", emergency, TypeName));
	}

	extract_value(ScndS, "ScndS", line, ""); // brak pozycji rownoleglej przy niskiej nastawie PSR
	extract_value(ScndCtrlResistiveLock, "ScndCtrlResistiveLock", line, ""); // bocznikowanie tylko na pozycjach bezoporowych

	extract_value(initialCtrlDelay, "IniCDelay", line, "");
	extract_value(CtrlDelay, "SCDelay", line, "");
	CtrlDownDelay = CtrlDelay; // hunter-101012: jesli nie ma SCDDelay;
	extract_value(CtrlDownDelay, "SCDDelay", line, "");

	// hunter-111012: dla siodemek 303E
	FastSerialCircuit = ToLower(extract_value("FSCircuit", line)) == "yes" ? 1 : 0;
	extract_value(BackwardsBranchesAllowed, "BackwardsBranchesAllowed", line, "");

	extract_value(AutomaticCabActivation, "AutomaticCabActivation", line, "");
	extract_value(InactiveCabFlag, "InactiveCabFlag", line, "");

	extract_value(brakes.holding.deceleration, "SBD", line, "");
	extract_value(brakes.holding.releaseDelay, "SBDReleaseDelay", line, ""); // the holding brake waits for the power demand this long, s
	physics::fiz::ReadPositive(brakes.holding.speed, "HoldingSpeed", line);
	physics::fiz::ReadNotNegative(brakes.holding.releaseForce, "HoldingRelease", line);
	extract_value(brakes.spring.releasesParking, "ReleaseParkingBySpringBrake", line, "");
	extract_value(brakes.spring.releasesParkingWithDoorOpen, "ReleaseParkingBySpringBrakeWhenDoorIsOpen", line, "");
	extract_value(brakes.spring.cutsOffDrive, "SpringBrakeCutsOffDrive", line, "");
	extract_value(brakes.spring.driveEmergencySpeed, "SpringBrakeDriveEmergencyVel", line, "");

	extract_value(HideDirStatusWhenMoving, "HideDirStatusWhenMoving", line, "");
	extract_value(HideDirStatusSpeed, "HideDirStatusSpeed", line, "");
	extract_value(isDoubleClickForMeasureNeeded, "DCMB", line, "");
	extract_value(DistanceCounterDoublePressPeriod, "DCDPP", line, "");

	extract_value(lowVoltage.config.batteryButtonImpulse, "IBTB", line, "");
	extract_value(lowVoltage.config.batteryButtonHeld, "SBBBH", line, "");
	extract_value(lowVoltage.config.batteryButtonHoldTime, "BBHT", line, "");
}

// Cntrl.: how the devices start (MainStart, BatteryStart, ...) and their relays
void physics::Vehicle::LoadFIZ_CntrlStarts(std::string const &line)
{
	// not all of start_t: its converter has the name of a member
	using start_t::automatic;
	using start_t::manual;
	auto const starts{startTypes()};

	// main circuit
	extract_value(lineBreaker.config.initTime, "MainInitTime", line, "");
	{
		auto lookup = starts.find(extract_value("MainStart", line));
		lineBreaker.config.start = lookup != starts.end() ? lookup->second : manual;
	}
	extract_value(lineBreaker.config.pantographsRequireIt, "PantRequiresMain", line, "");
	// the brake pipe pressure of an emergency brake application, which opens the line breaker under power
	extract_value(lineBreaker.config.emergencyOffPressure, "EmergencyBrakeMainOff", line, "");
	lineBreaker.config.emergencyOffPressure = std::max(0.0, lineBreaker.config.emergencyOffPressure);
	// battery
	{
		auto lookup = starts.find(extract_value("BatteryStart", line));
		lowVoltage.config.batteryStart = lookup != starts.end() ? lookup->second : manual;
	}
	// converter
	{
		auto lookup = starts.find(extract_value("ConverterStart", line));
		this->converter.config.start = lookup != starts.end() ? lookup->second : manual;
	}
	extract_value(this->converter.config.startDelay, "ConverterStartDelay", line, "");
	extract_value(this->converter.config.overloadRelayOffWithLineBreaker, "ConverterOverloadWhenMainIsOff", line, trainType == train_type::emu ? "yes" : "no");
	// compressor
	{
		auto lookup = starts.find(extract_value("CompressorStart", line));
		air.compressor.config.start = lookup != starts.end() ? lookup->second : manual;
	}
	// pantograph compressor
	{
		auto lookup = starts.find(extract_value("PantCompressorStart", line));
		pantographAir.config.compressorStart = lookup != starts.end() ? lookup->second : manual;
	}
	// pantograph compressor valve
	pantographAir.config.autoValve = trainType == train_type::emu; // legacy code behaviour, automatic valve was initially installed in all EMUs
	extract_value(pantographAir.config.autoValve, "PantAutoValve", line, "");
	// pantographs valve
	{
		auto lookup = starts.find(extract_value("PantEPValveStart", line));
		pantographAir.valve.start_type = lookup != starts.end() ? lookup->second : automatic; // legacy code behaviour, there was no pantographs valve
		extract_value(pantographAir.valve.spring, "PantEPValveSpring", line, "");
	}
	// pantograph valve configuration
	{
		auto lookup = starts.find(extract_value("PantValveStart", line));
		auto valvestarttype = lookup != starts.end() ? lookup->second : manual;
		auto valvespring{true};
		extract_value(valvespring, "PantValveSpring", line, "");
		auto valvesolenoid{true};
		extract_value(valvesolenoid, "PantValveSolenoid", line, "");
		for (auto &pantograph : pantographs)
		{
			pantograph.valve.spring = valvespring;
			pantograph.valve.solenoid = valvesolenoid;
			pantograph.valve.start_type = valvestarttype;
		}
	}
	// fuel pump
	{
		auto lookup = starts.find(extract_value("FuelStart", line));
		FuelPump.start_type = lookup != starts.end() ? lookup->second : manual;
	}
	// oil pump
	{
		auto lookup = starts.find(extract_value("OilStart", line));
		OilPump.start_type = lookup != starts.end() ? lookup->second : manual;
	}
	// genset of a dual-mode vehicle: Manual (the default) needs GensetSwitch, Automatic runs whenever the selector is on it
	{
		auto lookup = starts.find(extract_value("GensetStart", line));
		Genset.start_type = lookup != starts.end() ? lookup->second : manual;
	}
	// water pump
	{
		auto lookup = starts.find(extract_value("WaterStart", line));
		WaterPump.start_type = lookup != starts.end() ? lookup->second : manual;
	}
	// traction motor fans
	{
		using enum VehicleEnd;
		auto lookup = starts.find(extract_value("MotorBlowersStart", line));
		MotorBlowers[rear].start_type = lookup != starts.end() ? lookup->second : manual;
		MotorBlowers[front].start_type = MotorBlowers[rear].start_type;
	}
	// what else the line contactors need to close
	{
		std::map<std::string, line_contactors_interlock, std::less<>> const interlocks{{"Converter", line_contactors_interlock::converter},
		                                                                             {"MotorBlowers", line_contactors_interlock::motor_blowers}};
		auto lookup = interlocks.find(extract_value("LineContactorsInterlock", line));
		lineContactors.config.interlock = lookup != interlocks.end() ? lookup->second : line_contactors_interlock::none;
	}
	extract_value(LouvresOpenPressure, "LouvresOpenPressure", line, "");
	// compartment lights
	{
		auto lookup = starts.find(extract_value("CompartmentLightsStart", line));
		CompartmentLights.start_type = lookup != starts.end() ? lookup->second : automatic; // legacy behaviour
	}
	// ground relay
	{
		auto lookup = starts.find(extract_value("GroundRelayStart", line));
		auto const defaultstart{trainType == train_type::emu ? automatic : manual};
		protection.config.groundStart = lookup != starts.end() ? lookup->second : defaultstart;
	}
	// converter overload relay
	{
		auto lookup = starts.find(extract_value("ConverterOverloadRelayStart", line));
		// the relay of a multiple unit activates when the converter is switched off
		auto const defaultstart{trainType == train_type::emu ? start_t::converter : manual};
		this->converter.config.overloadRelayStart = lookup != starts.end() ? lookup->second : defaultstart;
	}
}

void physics::Vehicle::LoadFIZ_Blending(std::string const &line)
{

	extract_value(brakes.blending.maxSpeed, "MED_Vmax", line, std::to_string(vmax));
	extract_value(brakes.blending.minSpeed, "MED_Vmin", line, "0");
	extract_value(brakes.blending.referenceSpeed, "MED_Vref", line, std::to_string(vmax));
	extract_value(brakes.blending.maxDeceleration, "MED_amax", line, "9.81");
	extract_value(brakes.blending.epCorrection, "MED_EPVC", line, "");
	extract_value(brakes.blending.epCorrectionTime, "MED_EPVC_Time", line, "");
	extract_value(brakes.blending.loadCorrection, "MED_Ncor", line, "");
	extract_value(brakes.blending.minEdDemand, "MED_MinBrakeReqED", line, "");
	extract_value(brakes.blending.edForceFactor, "MED_FrEDFactor", line, "");
	extract_value(brakes.blending.edFirstDelay, "MED_FirstDelayED", line, "");
	extract_value(brakes.blending.edNextDelay, "MED_ScndDelayED", line, "");
	extract_value(brakes.blending.edDelayEachBraking, "MED_DelayEachBraking", line, "");
	physics::fiz::ReadNotNegative(brakes.blending.edFadeRate, "EdFadeRate", line);
	physics::fiz::ReadNotNegative(brakes.blending.edFadeDelay, "EdFadeDelay", line);
}

void physics::Vehicle::LoadFIZ_DCEMUED(std::string const &line)
{

	extract_value(brakes.emuDynamic.checkedCoupler, "CouplerCheck", line, "0");
	extract_value(brakes.emuDynamic.epMaxSpeed, "EP_max_Vel", line, "0");
	extract_value(brakes.emuDynamic.epMinCurrent, "EP_min_Im", line, "0");
	extract_value(brakes.emuDynamic.epDelay, "EP_delay", line, "0");
}

void physics::Vehicle::LoadFIZ_SpringBrake(std::string const &line)
{

	double vol{1.0};
	extract_value(vol, "Volume", line, "1");
	if (!brakes.spring.cylinder)
		brakes.spring.cylinder = std::make_shared<TReservoir>();
	brakes.spring.cylinder->CreateCap(vol);
	extract_value(brakes.spring.maxForce, "MBF", line, "");
	extract_value(brakes.spring.maxSetPressure, "MaxSP", line, "");
	extract_value(brakes.spring.resetPressure, "ResetP", line, "");
	extract_value(brakes.spring.minForcePressure, "MinFP", line, "");
	extract_value(brakes.spring.pressureOff, "PressOff", line, "");
	extract_value(brakes.spring.pressureOn, "PressOn", line, "");
	extract_value(brakes.spring.valveOffArea, "ValveOnArea", line, "");
	extract_value(brakes.spring.valveOnArea, "ValveOffArea", line, "");
	extract_value(brakes.spring.valvePneumaticArea, "ValvePNBArea", line, "");
	brakes.spring.pneumaticConnection = brakes.spring.valvePneumaticArea > 0;
	extract_value(brakes.spring.controlCouplings, "MTC", line, "");
	brakes.spring.shutOff = false;
	brakes.spring.activate = false;
	brakes.spring.isReady = true;
}

void physics::Vehicle::LoadFIZ_Light(std::string const &line)
{

	LightPowerSource.SourceType = LoadFIZ_SourceDecode(extract_value("Light", line));
	LoadFIZ_PowerParamsDecode(LightPowerSource, "L", line);

	AlterLightPowerSource.SourceType = LoadFIZ_SourceDecode(extract_value("AlterLight", line));
	LoadFIZ_PowerParamsDecode(AlterLightPowerSource, "AlterL", line);

	extract_value(NominalVoltage, "Volt", line, "");
	auto batteryvoltage{lowVoltage.BatteryVoltage()};
	extract_value(batteryvoltage, "LMaxVoltage", line, "");
	lowVoltage.SetBattery(batteryvoltage);
}

void physics::Vehicle::LoadFIZ_Clima(std::string const &line)
{

	HeatingPowerSource.SourceType = LoadFIZ_SourceDecode(extract_value("Heating", line));
	LoadFIZ_PowerParamsDecode(HeatingPowerSource, "H", line);
	AlterHeatPowerSource.SourceType = LoadFIZ_SourceDecode(extract_value("AlterHeating", line));
	LoadFIZ_PowerParamsDecode(AlterHeatPowerSource, "AlterH", line);
}

void physics::Vehicle::LoadFIZ_Power(std::string const &Line)
{

	EnginePowerSource.SourceType = LoadFIZ_SourceDecode(extract_value("EnginePower", Line));
	LoadFIZ_PowerParamsDecode(EnginePowerSource, "", Line);
	ReadPositive(EnginePowerSource.TripVoltage, "TripVoltage", Line);
	if (auto &trip{EnginePowerSource.TripVoltage}; trip > 0.0 && trip < EnginePowerSource.CollectorParameters.MaxV)
	{
		WriteLog(std::format("Power: TripVoltage={} ignored: it's under MaxVoltage={}", trip, EnginePowerSource.CollectorParameters.MaxV));
		trip = 0.0;
	}
	if (Power == 0.0)
	{
		// jeśli nie ma mocy, np. rozrządcze EZT
		EnginePowerSource.SourceType = TPowerSource::NotDefined;
	}
	else
	{
		LoadFIZ_Genset(Line);
	}

	SystemPowerSource.SourceType = LoadFIZ_SourceDecode(extract_value("SystemPower", Line));
	LoadFIZ_PowerParamsDecode(SystemPowerSource, "", Line);
}

// the genset of a dual-mode vehicle (eu07/maszyna#536), on the Power: line; all optional, no genset without GensetPower
void physics::Vehicle::LoadFIZ_Genset(std::string const &Line)
{
	extract_value(Genset.power, "GensetPower", Line, "");
	if (false == Genset.fitted())
	{
		return;
	}
	extract_value(Genset.voltage_nominal, "GensetVoltage", Line, "");
	if (Genset.voltage_nominal <= 0.0)
	{
		Genset.voltage_nominal = EnginePowerSource.MaxVoltage > 0.0 ? 0.65 * EnginePowerSource.MaxVoltage : 3000.0;
	}
	extract_value(Genset.revolutions_idle, "GensetIdleRPM", Line, "600");
	extract_value(Genset.revolutions_max, "GensetMaxRPM", Line, "1800");
	Genset.revolutions_max = std::max(Genset.revolutions_max, 1.0) / 60.0;
	Genset.revolutions_idle = std::clamp(Genset.revolutions_idle / 60.0, 1.0 / 60.0, Genset.revolutions_max);
	extract_value(Genset.start_time, "GensetStartTime", Line, "8");
	extract_value(Genset.spinup_time, "GensetSpinUpTime", Line, "3");
	extract_value(Genset.traction_share, "GensetPmaxRatio", Line, "1");
	Genset.start_time = std::max(Genset.start_time, 0.0);
	Genset.spinup_time = std::max(Genset.spinup_time, 0.01);
	Genset.traction_share = std::clamp(Genset.traction_share, 0.0, 1.0);
	extract_value(tractionCut.config.gensetSpeed, "GensetVmax", Line, "");
	extract_value(Genset.feeds_heating, "GensetHeating", Line, "");
	extract_value(Genset.fuel_rate, "GensetNomFuelConsRate", Line, "250");
	extract_value(Genset.fuel_capacity, "GensetFuelCapacity", Line, "0");
	Genset.fuel_rate = std::max(Genset.fuel_rate, 0.0);
	Genset.fuel_capacity = std::max(Genset.fuel_capacity, 0.0);
	Genset.fuel_level = Genset.fuel_capacity; // the tank starts full
}

void physics::Vehicle::LoadFIZ_SpeedControl(std::string const &Line)
{
	// speed control
	extract_value(speedCtrl, "SpeedCtrl", Line, "");
	if (!speedCtrl && EngineType == TEngineType::ElectricInductionMotor && scndCtrlPosNo > 0) // backward compatibility
		speedCtrl = true;
	extract_value(SpeedCtrlDelay, "SpeedCtrlDelay", Line, "");
	speedCtrlTypeTime = extract_value("SpeedCtrlType", Line) == "Time" ? true : false;
	extract_value(SpeedCtrlAutoTurnOffFlag, "SpeedCtrlATOF", Line, "");

	auto speedpresets = Split(extract_value("SpeedButtons", Line), '|');
	int speed_no = 0;
	for (auto const &speed : speedpresets)
	{
		SpeedCtrlButtons[speed_no] = data_number::read_or<double>(speed, SpeedCtrlButtons[speed_no], "SpeedButtons", fiz_of(TypeName), logtype::file);
		++speed_no;
		if (speed_no > 9)
			break;
	}
	extract_value(SpeedCtrlUnit.ManualStateOverride, "OverrideManual", Line, "");
	extract_value(SpeedCtrlUnit.BrakeIntervention, "BrakeIntervention", Line, "");
	extract_value(SpeedCtrlUnit.InitialPower, "InitPwr", Line, "");
	extract_value(SpeedCtrlUnit.FullPowerVelocity, "MaxPwrVel", Line, "");
	extract_value(SpeedCtrlUnit.StartVelocity, "StartVel", Line, "");
	extract_value(SpeedCtrlUnit.VelocityStep, "VelStep", Line, "");
	extract_value(SpeedCtrlUnit.PowerStep, "PwrStep", Line, "");
	extract_value(SpeedCtrlUnit.MinPower, "MinPwr", Line, "");
	extract_value(SpeedCtrlUnit.MaxPower, "MaxPwr", Line, "");
	extract_value(SpeedCtrlUnit.MinVelocity, "MinVel", Line, "");
	extract_value(SpeedCtrlUnit.MaxVelocity, "MaxVel", Line, "");
	extract_value(SpeedCtrlUnit.Offset, "Offset", Line, "");
	extract_value(SpeedCtrlUnit.FactorPpos, "kPpos", Line, "");
	extract_value(SpeedCtrlUnit.FactorPneg, "kPneg", Line, "");
	extract_value(SpeedCtrlUnit.FactorIpos, "kIpos", Line, "");
	extract_value(SpeedCtrlUnit.FactorIneg, "kIneg", Line, "");
	extract_value(SpeedCtrlUnit.BrakeInterventionVel, "BrakeIntMaxVel", Line, "");
	extract_value(SpeedCtrlUnit.PowerUpSpeed, "PowerUpSpeed", Line, "");
	extract_value(SpeedCtrlUnit.PowerDownSpeed, "PowerDownSpeed", Line, "");
}

void physics::Vehicle::LoadFIZ_Engine(std::string const &Input)
{

	EngineType = LoadFIZ_EngineDecode(extract_value("EngineType", Input));
	extract_value(lineBreaker.config.jointStart, "JointEngineStart", Input, "");

	if (std::string transmission = extract_value("Trans", Input); false == transmission.empty())
	{
		// transmission type. moved here because more than one engine type has this entry
		auto ratios = Split(transmission, ':'); // e.g. 18:79

		if (ratios.size() != 2)
		{
			ErrorLog("Wrong transmition definition: " + transmission);
		}
		// without both numbers of teeth the transmission stays 1:1
		if (ratios.size() > 1)
		{
			Transmision.NToothM = std::atoi(ratios[0].c_str()); // ToothM to pierwszy czyli 18
			Transmision.NToothW = std::atoi(ratios[1].c_str()); // ToothW to drugi parametr czyli 79
		}

		if (Transmision.NToothM > 0)
			Transmision.Ratio = static_cast<double>(Transmision.NToothW) / Transmision.NToothM;
		else
			Transmision.Ratio = 1.0;
		extract_value(Transmision.Efficiency, "TransEff", Input, "");
	}

	switch (EngineType)
	{

	case TEngineType::ElectricSeriesMotor:
	{

		extract_value(NominalVoltage, "Volt", Input, "");
		extract_value(windingRes, "WindingRes", Input, "");
		if (windingRes == 0.0)
		{

			windingRes = 0.01;
		}
		extract_value(nmax, "nmax", Input, "");
		nmax /= 60.0;
		break;
	}
	case TEngineType::WheelsDriven:
	case TEngineType::Dumb:
	{

		extract_value(Ftmax, "Ftmax", Input, "");
		break;
	}
	case TEngineType::DieselEngine:
	{
		LoadFIZ_EngineDiesel(Input);
		break;
	}
	case TEngineType::DieselElectric:
	{ // youBy
		LoadFIZ_EngineDieselElectric(Input);
		break;
	}
	case TEngineType::ElectricInductionMotor:
	{
		LoadFIZ_EngineInductionMotor(Input);
		break;
	}
	default:
	{
		// nothing here
	}
	} // engine type

	// NOTE: elements shared by both diesel engine variants; crude but, eh
	if (EngineType == TEngineType::DieselEngine || EngineType == TEngineType::DieselElectric)
	{
		LoadFIZ_EngineDieselShared(Input);
	}

	// traction motors
	extract_value(MotorBlowers[VehicleEnd::front].speed, "MotorBlowersSpeed", Input, "");
	extract_value(MotorBlowers[VehicleEnd::front].sustain_time, "MotorBlowersSustainTime", Input, "");
	extract_value(MotorBlowers[VehicleEnd::front].min_start_velocity, "MotorBlowersStartVelocity", Input, "");
	MotorBlowers[VehicleEnd::rear] = MotorBlowers[VehicleEnd::front];
	// pressure switch
	extract_value(protection.config.hasPressureSwitch, "PressureSwitch", Input, trainType != train_type::emu ? "yes" : "no");
	// its brake cylinder half; the brake pipe one stays
	extract_value(protection.config.pressureSwitchWatchesCylinders, "PressureSwitchBrakeCylinder", Input, "");
	// its hysteresis on the brake pipe and whether it takes only the excitation away
	extract_value(protection.config.pipeOff, "PressureSwitchOff", Input, "");
	protection.config.pipeOn = protection.config.pipeOff;
	extract_value(protection.config.pipeOn, "PressureSwitchOn", Input, "");
	extract_value(protection.config.excitationOnly, "PressureSwitchExcitation", Input, "");
}

// Engine: of a diesel engine, its revolutions, gears, hydraulic transmission and retarder
void physics::Vehicle::LoadFIZ_EngineDiesel(std::string const &Input)
{

	extract_value(diesel.minRevolutions, "nmin", Input, "");
	diesel.minRevolutions /= 60.0;
	diesel.governorMinRevolutions = diesel.minRevolutions * 0.98;
	extract_value(diesel.hydraulicMinRevolutions, "nmin_hdrive", Input, "");
	diesel.hydraulicMinRevolutions /= 60.0;
	if (diesel.hydraulicMinRevolutions == 0.0)
	{
		diesel.hydraulicMinRevolutions = diesel.minRevolutions;
	}
	extract_value(diesel.hydraulicMinRevolutionsFactor, "nmin_hdrive_factor", Input, "");
	diesel.hydraulicMinRevolutionsFactor /= 60.0;
	extract_value(diesel.retarderRevolutions, "nmin_retarder", Input, "");
	diesel.retarderRevolutions /= 60.0;
	if (diesel.retarderRevolutions == 0.0)
	{
		diesel.retarderRevolutions = diesel.minRevolutions;
	}
	// TODO: unify naming scheme and sort out which diesel engine params are used where and how
	extract_value(nmax, "nmax", Input, "");
	nmax /= 60.0;
	extract_value(diesel.cutoffRevolutions, "nmax_cutoff", Input, "0.0");
	diesel.cutoffRevolutions /= 60.0;
	extract_value(diesel.governorAcceleration, "nreg_acc", Input, "");
	diesel.governorAcceleration /= 60.0;
	extract_value(diesel.shaftInertia, "AIM", Input, "1.0");
	extract_value(diesel.revolutionsDecreaseRate, "RPMDecRate", Input, "");

	extract_value(engageupspeed, "EUS", Input, "0.5");
	extract_value(engagedownspeed, "EDS", Input, "0.9");

	if (true == extract_value(anPos, "ShuntMode", Input, ""))
	{
		// dodatkowa przekładnia dla SM03 (2Ls150)
		ShuntModeAllow = true;
		ShuntMode = false;
		if (anPos < 1.0)
		{
			//"rozruch wysoki" ma dawać większą siłę
			anPos = 1.0 / anPos; // im większa liczba, tym wolniej jedzie
		}
	}
	extract_value(torqueConverter.present, "IsTC", Input, "");
	if (true == torqueConverter.present)
	{
		extract_value(torqueConverter.maxTorqueRatio, "TC_TMMax", Input, "");
		extract_value(torqueConverter.couplingPoint, "TC_CP", Input, "");
		extract_value(torqueConverter.lockupTorque, "TC_LT", Input, "");
		extract_value(torqueConverter.lockupRate, "TC_LR", Input, "");
		extract_value(torqueConverter.unlockRate, "TC_ULR", Input, "");
		extract_value(torqueConverter.fillRateIncrease, "TC_FRI", Input, "");
		extract_value(torqueConverter.fillRateDecrease, "TC_FRD", Input, "");
		extract_value(torqueConverter.torqueInIn, "TC_TII", Input, "");
		extract_value(torqueConverter.torqueInOut, "TC_TIO", Input, "");
		extract_value(torqueConverter.torqueOutOut, "TC_TOO", Input, "");
		extract_value(torqueConverter.lockupSpeed, "TC_LS", Input, "");
		extract_value(torqueConverter.unlockSpeed, "TC_ULS", Input, "");
		extract_value(diesel.converterReleaseVelocity, "MaxVelANS", Input, "");

		extract_value(retarder.present, "IsRetarder", Input, "");
		if (true == retarder.present)
		{
			extract_value(retarder.placement, "R_Place", Input, "");
			extract_value(retarder.torqueInIn, "R_TII", Input, "");
			extract_value(retarder.maxTorque, "R_MT", Input, "");
			extract_value(retarder.maxPower, "R_MP", Input, "");
			extract_value(retarder.fillRateIncrease, "R_FRI", Input, "");
			extract_value(retarder.fillRateDecrease, "R_FRD", Input, "");
			extract_value(retarder.minVelocity, "R_MinVel", Input, "");
			extract_value(retarder.engageVelocity, "R_EngageVel", Input, "");
			extract_value(retarder.hasClutch, "R_IsClutch", Input, "");
			extract_value(retarder.clutchSpeed, "R_ClutchSpeed", Input, "");
			extract_value(retarder.withIndividual, "R_WithIndividual", Input, "");
		}
	}
}

// DEMotor: the traction motor of the generator's balance of DEGenUI: by its magnetisation curve (dieselgenerator.h), with
// the keys of TractionMotor:, and the shares of the current its field keeps at the stages of shunting, FieldShare1 on
void physics::Vehicle::LoadFIZ_DEMotor(std::string const &line)
{
	auto &config{dieselGenerator.config};
	fiz::ReadSeriesMotor(config.motor.config, line);
	config.fieldShares.assign(1, 1.0);
	for (int stage = 1; stage <= 4; ++stage)
	{
		auto share{0.0};
		auto const key{std::format("FieldShare{}", stage)};
		auto const given{extract_value(share, key, line, "")};
		if (share <= 0.0 || share > 1.0)
		{
			if (given)
			{
				WriteLog(std::format("DEMotor: {}={} isn't a share of the current over 0 and up to 1, the field has no stage from it on", key, share));
			}
			break;
		}
		config.fieldShares.emplace_back(share);
	}
}

// Polach: the parameters of the law of Polach for AdhesionModel=Polach, and the geometry the load transfer goes by
void physics::Vehicle::LoadFIZ_Polach(std::string const &line)
{
	auto &config{wheelsetAdhesion.config};
	extract_value(config.dry.mu0, "DryMu0", line, "");
	extract_value(config.dry.kA, "DryKA", line, "");
	extract_value(config.dry.kS, "DryKS", line, "");
	extract_value(config.dry.A, "DryA", line, "");
	extract_value(config.dry.B, "DryB", line, "");
	extract_value(config.wet.mu0, "WetMu0", line, "");
	extract_value(config.wet.kA, "WetKA", line, "");
	extract_value(config.wet.kS, "WetKS", line, "");
	extract_value(config.wet.A, "WetA", line, "");
	extract_value(config.wet.B, "WetB", line, "");
	extract_value(config.sandMu0Add, "SandMu0Add", line, "");
	extract_value(config.couplerHeight, "CouplerHeight", line, "");
	extract_value(config.pivotHeight, "PivotHeight", line, "");
	extract_value(config.pivotBase, "PivotBase", line, "");
	extract_value(config.bogieBase, "BogieBase", line, "");
	ReadNotNegative(config.speedA, "SpeedMuA", line);
	ReadNotNegative(config.speedB, "SpeedMuB", line);
	ReadPositive(config.speedC, "SpeedMuC", line);
}

// Cooling: the cooling by the heat balance (physics/components/dieselcooling.h), switched on by CoolingModel=HeatBalance
// of the Engine section
void physics::Vehicle::LoadFIZ_Cooling(std::string const &line)
{
	auto &config{dieselCooling.config};
	ReadNotNegative(config.waterShare, "WaterShare", line);
	ReadNotNegative(config.oilShare, "OilShare", line);
	ReadPositive(config.fuelHeat, "FuelHeat", line);
	ReadPositive(config.engineCapacity, "EngineCapacity", line);
	ReadPositive(config.oilCapacity, "OilCapacity", line);
	ReadPositive(config.oilWaterCapacity, "OilWaterCapacity", line);
	ReadNotNegative(config.engineRadiator, "EngineRadiator", line);
	ReadNotNegative(config.oilRadiator, "OilRadiator", line);
	ReadNotNegative(config.exchanger, "Exchanger", line);
	ReadPositive(config.waterFlow, "WaterFlow", line);
	ReadPositive(config.oilFlow, "OilFlow", line);
	ReadNotNegative(config.fanFlow, "FanFlow", line);
	ReadNotNegative(config.naturalFlow, "NaturalFlow", line);
	ReadNotNegative(config.ramFlow, "RamFlow", line);
	ReadNotNegative(config.fanRpm, "FanRpm", line);
	ReadNotNegative(config.fanPower, "FanPower", line);
	ReadPositive(config.fanTime, "FanTime", line);
	ReadPositive(config.ratedRpm, "RatedRpm", line);
	ReadNotNegative(config.waterShutterTemperature, "WaterShutterTemperature", line);
	ReadNotNegative(config.waterFanFullTemperature, "WaterFanFullTemperature", line);
	ReadNotNegative(config.oilShutterTemperature, "OilShutterTemperature", line);
	ReadNotNegative(config.oilFanFullTemperature, "OilFanFullTemperature", line);
	ReadNotNegative(config.shutterHysteresis, "ShutterHysteresis", line);
	ReadNotNegative(config.engineLoss, "EngineLoss", line);
	ReadNotNegative(config.oilLoss, "OilLoss", line);
	ReadNotNegative(config.heaterPower, "HeaterPower", line);
}

// Engine: of a diesel-electric
void physics::Vehicle::LoadFIZ_EngineDieselElectric(std::string const &Input)
{

	extract_value(Ftmax, "Ftmax", Input, "");
	Flat = extract_value("Flat", Input) == "1";
	extract_value(Vhyp, "Vhyp", Input, "");
	Vhyp /= 3.6;
	extract_value(Vadd, "Vadd", Input, "");
	Vadd /= 3.6;
	extract_value(PowerCorRatio, "Cr", Input, "");
	extract_value(RelayType, "RelayType", Input, "");
	// the relays of RelayType=3 (physics/components/shuntcurrentrelay.h); without them, no current relay and no delay
	extract_value(shuntRelay.config.currentBlock, "ShuntCurrentBlock", Input, "");
	extract_value(shuntRelay.config.currentRelease, "ShuntCurrentRelease", Input, "");
	extract_value(shuntRelay.config.delay, "ShuntDelay", Input, "");
	extract_value(shuntRelay.config.speedHysteresis, "ShuntSpeedHysteresis", Input, "");
	// the driver's button of the shunting (physics/components/fieldshuntbutton.h); without them, the driver's shunting as before
	extract_value(fieldShuntButton.config.firstPosition, "ShuntButtonFirst", Input, "");
	extract_value(fieldShuntButton.config.lastPosition, "ShuntButtonLast", Input, "");
	// the generator of DEGenUI: (physics/components/dieselgenerator.h); without them, the motors' winding resistance,
	// the excitation at once and no load regulator
	extract_value(dieselGenerator.config.motorCircuitRes, "MotorCircuitRes", Input, "");
	extract_value(dieselGenerator.config.windingRes, "WindingRes", Input, "");
	ReadNotNegative(dieselGenerator.config.excitationTime, "GenExcitationTime", Input);
	ReadNotNegative(dieselGenerator.config.fieldTime, "GenFieldTime", Input);
	ReadNotNegative(dieselGenerator.config.loadRegulatorTime, "LoadRegulatorTime", Input);
	// what takes the excitation away (physics/components/excitationprotection.h); without them, nothing
	extract_value(excitationProtection.config.overspeed, "OverspeedExcitationOff", Input, "");
	extract_value(excitationProtection.config.securityBraking, "SecurityExcitationOff", Input, "");
	extract_value(excitationProtection.config.securityIdle, "SecurityEngineIdle", Input, "");
	// running on part of the motors (physics/components/motordisconnector.h); without it, none
	extract_value(motorDisconnector.config.poweredAxles, "PoweredAxlesEmergency", Input, "");
	// the revolutions from the balance of the moments (physics/components/dieselgovernor.h); without it, by the ramp of AIM.
	// a value the governor divides by, and its gain, are taken only over 0, a time or a power at least 0: others leave the
	// default, told in the log
	extract_value(dieselGovernor.config.enabled, "DieselTorqueModel", Input, "");
	ReadPositive(dieselGovernor.config.inertia, "EngineInertia", Input);
	ReadPositive(dieselGovernor.config.gain, "GovernorGain", Input);
	ReadPositive(dieselGovernor.config.integralTime, "GovernorTi", Input);
	ReadNotNegative(dieselGovernor.config.rackTime, "RackTime", Input);
	ReadPositive(dieselGovernor.config.generatorEfficiency, "GeneratorEff", Input);
	ReadNotNegative(dieselGovernor.config.auxiliaryPower, "AuxiliaryPower", Input);
	ReadNotNegative(dieselGovernor.config.turboTime, "TurboTime", Input);
	ReadNotNegative(dieselGovernor.config.boostRatio, "BoostRatio", Input);
	ReadNotNegative(dieselGovernor.config.crankingRpm, "CrankingRpm", Input);
	ReadPositive(dieselGovernor.config.crankingTime, "CrankingTime", Input);
	// a centrifugal governor with a droop and steps of the fill (DieselFillSteps:), and what its engine drives
	ReadNotNegative(dieselGovernor.config.droop, "GovernorDroop", Input);
	ReadNotNegative(dieselGovernor.config.deadBand, "GovernorDeadBand", Input);
	ReadNotNegative(dieselGovernor.config.auxiliaryCubicPower, "AuxiliaryCubicPower", Input);
	ReadNotNegative(dieselGovernor.config.auxiliaryQuadraticPower, "AuxiliaryQuadraticPower", Input);
	ReadNotNegative(dieselGovernor.config.compressorPower, "CompressorShaftPower", Input);
	ReadNotNegative(dieselGovernor.config.compressorIdleShare, "CompressorIdleShare", Input);
	if (extract_value("ShuntMode", Input) == "1")
	{

		ShuntModeAllow = true;
		ShuntMode = false;
		anPos = 0.0;
		imaxHi = 2;
		imaxLo = 1;
	}
	// the relays of type 4 by U/I of the generator (physics/components/shuntresistancerelay.h)
	if (auto const pickUp{extract_value("ShuntResistanceOn", Input)}; false == pickUp.empty())
	{
		auto const on{Split(pickUp, '|')};
		auto const off{Split(extract_value("ShuntResistanceOff", Input), '|')};
		for (std::size_t i = 0; i < ShuntResistanceRelay::stages; ++i)
		{
			shuntResistanceRelay.config.pickUp[i] = i < on.size() ? std::atof(on[i].c_str()) : 0.0;
			shuntResistanceRelay.config.dropOut[i] = i < off.size() ? std::atof(off[i].c_str()) : 0.0;
		}
		ReadNotNegative(shuntResistanceRelay.config.delay, "ShuntResistanceDelay", Input);
	}
	// the protections, the own needs and the starter of an engine of DEExcitation
	ReadNotNegative(engineGuard.oilExcitationPressure, "OilExcitationPressure", Input);
	ReadNotNegative(engineGuard.waterLoadOff, "LoadSheddingWaterTemperature", Input);
	ReadNotNegative(engineGuard.oilLoadOff, "LoadSheddingOilTemperature", Input);
	ReadNotNegative(engineGuard.loadOffHysteresis, "LoadSheddingHysteresis", Input);
	ReadNotNegative(engineGuard.overspeedRpm, "EngineOverspeedRpm", Input);
	ReadNotNegative(engineGuard.auxiliaryCubic, "OwnNeedsCubicPower", Input);
	ReadNotNegative(engineGuard.auxiliaryLinear, "OwnNeedsLinearPower", Input);
	ReadNotNegative(engineGuard.compressorPower, "OwnNeedsCompressorPower", Input);
	ReadNotNegative(engineGuard.compressorLightShare, "OwnNeedsCompressorLightShare", Input);
	ReadNotNegative(engineGuard.starterFluxA, "StarterFluxA", Input);
	ReadPositive(engineGuard.starterFluxB, "StarterFluxB", Input);
	ReadPositive(engineGuard.starterResistance, "StarterRes", Input);
	ReadNotNegative(engineGuard.starterBatteryEmf, "StarterBatteryEmf", Input);
	ReadNotNegative(engineGuard.crankingMoment, "CrankingMoment", Input);
	ReadNotNegative(engineGuard.crankingOilFactor, "CrankingOilFactor", Input);
	ReadPositive(engineGuard.starterTimeLimit, "StarterTimeLimit", Input);
	dieselCooling.config.enabled = ToLower(extract_value("CoolingModel", Input)) == "heatbalance";
	if (dieselCooling.config.enabled)
	{
		// warm and ready to start, as the heat model has it
		dieselCooling.Restore({diesel.heat.Twy, diesel.heat.To, diesel.heat.Twy2, 0.0, false, false});
	}
	extract_value(trainHeating.config.engineRpm, "HeatingRPM", Input, "");
	extract_value(diesel.shaftInertia, "AIM", Input, "1.25");
	extract_value(diesel.revolutionsDecreaseRate, "RPMDecRate", Input, "");
	LoadFIZ_DieselElectricDynamicBrake(Input);
}

// Engine: how the electrodynamic brake of an induction motor drive gives way: with inverters out, to the driver's limit, in an emergency
void physics::Vehicle::LoadFIZ_EngineInductionBraking(std::string const &Input)
{
	auto &braking{inductionMotor.braking};
	if (auto const loss{ToLower(extract_value("EDInverterLoss", Input))}; loss == "proportional")
	{
		braking.inverterLoss = InverterLossBraking::proportional;
	}
	else if (false == loss.empty() && loss != "off")
	{
		WriteLog(std::format("EDInverterLoss={} ignored: it has to be Off or Proportional, Off kept", loss));
	}
	physics::fiz::ReadNotNegative(braking.driverLimit, "EDLimitPN", Input);
	physics::fiz::ReadNotNegative(braking.emergencyPressure, "EDEmergencyOff", Input);
}

// Engine: of an induction motor drive
void physics::Vehicle::LoadFIZ_EngineInductionMotor(std::string const &Input)
{

	RVentnmax = 1.0;
	extract_value(NominalVoltage, "Volt", Input, "");

	extract_value(inductionMotor.motor.currentPerSlip, "dfic", Input, "");
	extract_value(inductionMotor.motor.maxSlipFrequency, "dfmax", Input, "");
	extract_value(inductionMotor.motor.polePairs, "p", Input, "");
	extract_value(inductionMotor.motor.voltsPerHertz, "cfu", Input, "");
	extract_value(inductionMotor.motor.torquePerCurrent, "cim", Input, "");
	extract_value(inductionMotor.motor.fieldCurrentRatio, "icif", Input, "");
	extract_value(inductionMotor.converter.maxLinkVoltage, "Uzmax", Input, "");
	extract_value(inductionMotor.converter.brakingLinkVoltage, "Uzh", Input, "");
	extract_value(inductionMotor.converter.voltageDrop, "DU", Input, "");
	extract_value(inductionMotor.converter.noLoadCurrent, "I0", Input, "");
	extract_value(inductionMotor.converter.voltsPerHertz, "fcfu", Input, "");
	if (false == extract_value(inductionMotor.converter.brakingVoltsPerHertz, "fcfuH", Input, ""))
	{
		// without its own figure the dynamic brake takes the one of the traction
		inductionMotor.converter.brakingVoltsPerHertz = inductionMotor.converter.voltsPerHertz;
	}
	extract_value(inductionMotor.traction.startingForce, "F0", Input, "");
	extract_value(inductionMotor.traction.forceDropPerSpeed, "a1", Input, "");
	extract_value(inductionMotor.traction.maxPower, "Pmax", Input, "");
	extract_value(inductionMotor.traction.trainMaxPower, "TrainPmax", Input, "");
	extract_value(inductionMotor.braking.maxForce, "Fh", Input, "");
	extract_value(inductionMotor.braking.maxPower, "Ph", Input, "");
	ReadNotNegative(inductionMotor.braking.resistorMaxPower, "PhRes", Input);
	extract_value(inductionMotor.braking.recuperationOff, "RecupOff", Input, "");
	ReadNotNegative(inductionMotor.braking.recuperationMaxVoltage, "RecupVMax", Input);
	extract_value(inductionMotor.braking.offSpeed, "Vh0", Input, "");
	extract_value(inductionMotor.braking.fullSpeed, "Vh1", Input, "");
	extract_value(inductionMotor.traction.maxCurrent, "Imax", Input, "");
	extract_value(inductionMotor.braking.cylinderPressureGain, "abed", Input, "");
	extract_value(inductionMotor.braking.maxEpDeceleration, "edep", Input, "");
	LoadFIZ_EngineInductionBraking(Input);
	extract_value(inductionMotor.braking.losses, "EDLosses", Input, "");
	extract_value(inductionMotor.logForce, "eimclf", Input, "");
	extract_value(inductionMotor.inverterCount, "InvNo", Input, "");
	extract_value(inductionMotor.inverterControlCouplings, "InvCtrCplFlag", Input, "");
	LoadFIZ_LineCurrentLimit(Input);
	extract_value(brakes.electrodynamic.resistorPassiveMaxCurrent, "Imaxrpc", Input, "");
	extract_value(brakes.electrodynamic.resistorFansSustain, "BRVto", Input, "");
	extract_value(brakes.electrodynamic.resistorFansByCurrent, "ResistorFansByCurrent", Input, "");
	extract_value(Flat, "Flat", Input, "");
	ReadNotNegative(inductionMotor.traction.riseTime, "ForceRiseTime", Input);
	ReadNotNegative(inductionMotor.traction.fallTime, "ForceFallTime", Input);
	// the speeds the traction is cut off over
	extract_value(tractionCut.config.speed, "TractionCutSpeed", Input, "");
	extract_value(tractionCut.config.resetSpeed, "TractionCutReset", Input, "");
	extract_value(tractionCut.config.resetAtZero, "TractionCutZero", Input, "");
	extract_value(tractionCut.config.shuntSpeed, "ShuntVmax", Input, "");
	extract_value(tractionCut.config.shuntForceRatio, "ShuntForceRatio", Input, "");
	tractionCut.Limit();

	if (inductionMotor.traction.maxPower > 0 && Power > 0 && inductionMotor.inverterCount == 0)
	{
		inductionMotor.inverterCount = 1;
	}
	inductionMotor.inverters.resize(inductionMotor.inverterCount);
}

// Engine: the limit of the current from the line the driver sets (LineCurrentLimiter)
void physics::Vehicle::LoadFIZ_LineCurrentLimit(std::string const &Input)
{
	auto &limiter{inductionMotor.lineCurrentLimiter};
	ReadNotNegative(limiter.highest, "LineCurrentLimit", Input);
	if (false == limiter.Fitted())
	{
		limiter.Set(0.0); // a definition read again may take the limit away
		return;
	}
	ReadPositive(limiter.lowest, "LineCurrentLimitMin", Input);
	limiter.lowest = std::min(limiter.lowest, limiter.highest);
	ReadNotNegative(limiter.reserve, "LineCurrentReserve", Input);
	limiter.Set(limiter.Setting()); // within what a definition read again gives
}

// EimEDLevel: the most force of the electrodynamic brake of induction motors (ElectrodynamicBrakeLevels)
void physics::Vehicle::LoadFIZ_EimEDLevel(std::string const &line)
{
	auto &levels{inductionMotor.braking.levels};
	ReadPositive(levels.goods, "G", line);
	ReadPositive(levels.passenger, "P", line);
	ReadPositive(levels.rapid, "R", line);
}

// the value of an optional key of a supply system, at least 0, or over it where the drive can't run with none; nothing
// without the key or with a wrong value, which is told in the log
enum class AllowZero : bool
{
	no,
	yes
};
static void ReadOptional(std::optional<double> &value, int const number, std::string const &key, std::string const &line, AllowZero const zero = AllowZero::yes)
{
	auto read{0.0};
	if (false == extract_value(read, key, line, ""))
	{
		return;
	}
	if (read > 0.0 || (read == 0.0 && zero == AllowZero::yes))
	{
		value = read;
		return;
	}
	WriteLog(std::format("SupplySystem{}: {}={} ignored: it has to be {} 0, the value of Engine: is kept", number, key, read, zero == AllowZero::yes ? "at least" : "over"));
}

// SupplySystem1: .. SupplySystem4: a supply system of a multi-system vehicle (physics/components/supplysystem.h)
void physics::Vehicle::LoadFIZ_SupplySystem(int const number, std::string const &line)
{
	SupplySystem system{.number = number};
	ReadPositive(system.nominalVoltage, "Volt", line);
	ReadPositive(system.minVoltage, "MinV", line);
	ReadPositive(system.maxVoltage, "MaxVoltage", line);
	ReadPositive(system.tripVoltage, "TripVoltage", line);
	ReadOptional(system.maxPower, number, "Pmax", line);
	ReadOptional(system.maxCurrent, number, "Imax", line, AllowZero::no);
	ReadOptional(system.noLoadCurrent, number, "I0", line);
	ReadOptional(system.maxLinkVoltage, number, "Uzmax", line, AllowZero::no);
	ReadOptional(system.brakingLinkVoltage, number, "Uzh", line, AllowZero::no);
	ReadOptional(system.brakingPower, number, "Ph", line);
	ReadOptional(system.resistorPower, number, "PhRes", line);
	ReadOptional(system.currentReserve, number, "LineCurrentReserve", line);
	if (auto recuperationOff{false}; extract_value(recuperationOff, "RecupOff", line, ""))
	{
		system.recuperationOff = recuperationOff;
	}
	ReadPositive(system.recuperationMaxVoltage, "RecupVMax", line);
	extract_value(system.delta, "Delta", line, "");
	if (false == system.Valid())
	{
		WriteLog(std::format("SupplySystem{} ignored: it needs MinV={}, Volt={} and MaxVoltage={}, in this order from the lowest, and TripVoltage={} not under MaxVoltage", number, system.minVoltage, system.nominalVoltage, system.maxVoltage, system.tripVoltage));
		return;
	}
	supplySystems.Set(system);
}

// Engine: what both kinds of diesels have, their heat among it
void physics::Vehicle::LoadFIZ_EngineDieselShared(std::string const &Input)
{
	// oil pump
	extract_value(OilPump.pressure_minimum, "OilMinPressure", Input, "");
	extract_value(OilPump.pressure_maximum, "OilMaxPressure", Input, "");
	// the time the starter turns the engine before it fires and smokes (eu07/maszyna#523)
	extract_value(diesel.smokeDelay, "SmokeDelay", Input, "0");
	// the fuel of the heat model and of a diesel-electric; without them, 210 g/kWh and 12 kg/h
	extract_value(diesel.specificFuelConsumption, "FuelSFC", Input, "");
	extract_value(diesel.idleFuelConsumption, "FuelIdle", Input, "");
	diesel.smokeDelay = std::max(0.0, diesel.smokeDelay);
	// engine cooling factore
	extract_value(diesel.heat.kw, "HeatKW", Input, "");
	extract_value(diesel.heat.kv, "HeatKV", Input, "");
	extract_value(diesel.heat.kfe, "HeatKFE", Input, "");
	extract_value(diesel.heat.kfs, "HeatKFS", Input, "");
	extract_value(diesel.heat.kfo, "HeatKFO", Input, "");
	extract_value(diesel.heat.kfo2, "HeatKFO2", Input, "");
	// engine cooling systems
	extract_value(diesel.heat.water.config.temp_min, "WaterMinTemperature", Input, "");
	extract_value(diesel.heat.water.config.temp_max, "WaterMaxTemperature", Input, "");
	extract_value(diesel.heat.water.config.temp_flow, "WaterFlowTemperature", Input, "");
	extract_value(diesel.heat.water.config.temp_cooling, "WaterCoolingTemperature", Input, "");
	extract_value(diesel.heat.water.config.temp_cooling_off, "WaterCoolingOffTemperature", Input, "");
	extract_value(diesel.heat.water.config.shutters, "WaterShutters", Input, "");
	extract_value(diesel.heat.auxiliary_water_circuit, "WaterAuxCircuit", Input, "");
	extract_value(diesel.heat.water_aux.config.temp_min, "WaterAuxMinTemperature", Input, "");
	extract_value(diesel.heat.water_aux.config.temp_max, "WaterAuxMaxTemperature", Input, "");
	extract_value(diesel.heat.water_aux.config.temp_cooling, "WaterAuxCoolingTemperature", Input, "");
	extract_value(diesel.heat.water_aux.config.temp_cooling_off, "WaterAuxCoolingOffTemperature", Input, "");
	extract_value(diesel.heat.water_aux.config.shutters, "WaterAuxShutters", Input, "");
	extract_value(diesel.heat.oil.config.temp_min, "OilMinTemperature", Input, "");
	extract_value(diesel.heat.oil.config.temp_max, "OilMaxTemperature", Input, "");
	extract_value(diesel.heat.engine_max_temp, "EngineMaxTemperature", Input, "");
	extract_value(diesel.heat.fan_speed, "WaterCoolingFanSpeed", Input, "");
	extract_value(diesel.heat.fan_stages, "CoolingFanStages", Input, "");
	// water heater
	extract_value(WaterHeater.config.temp_min, "HeaterMinTemperature", Input, "");
	extract_value(WaterHeater.config.temp_max, "HeaterMaxTemperature", Input, "");
	float pf{1235.f};
	extract_value(pf, "NominalCoolingPower", Input, "1235");
	diesel.heat.powerfactor = 1235 / pf;
}

void physics::Vehicle::LoadFIZ_Switches(std::string const &Input)
{

	extract_value(pantographCircuit.config.switchType, "Pantograph", Input, "");
	extract_value(converter.config.switchType, "Converter", Input, "");
	extract_value(lineContactors.config.switchType, "MotorConnectors", Input, "");
	trainHeating.config.switchImpulse = ToLower(extract_value("TrainHeating", Input)) == "impulse";
	// because people can't make up their minds whether it's "impulse" or "Impulse"...
	pantographCircuit.config.switchType = ToLower(pantographCircuit.config.switchType);
	converter.config.switchType = ToLower(converter.config.switchType);
	lineContactors.config.switchType = ToLower(lineContactors.config.switchType);
	// universal reset buttons assignments
	extract_value(UniversalResetButtonFlag[0], "RelayResetButton1", Input, "");
	extract_value(UniversalResetButtonFlag[1], "RelayResetButton2", Input, "");
	extract_value(UniversalResetButtonFlag[2], "RelayResetButton3", Input, "");
	extract_value(enableModernDimmerValue, "ModernDimmer", Input, "");
	// pantograph presets
	{
		auto &presets{pantographCircuit.presets.first};
		extract_value(presets, "PantographPresets", Input, "0|1|3|2");
		std::erase(presets, '|');
	}
}

void physics::Vehicle::LoadFIZ_MotorParamTable(std::string const &Input)
{

	if (EngineType == TEngineType::DieselEngine)
	{

		extract_value(diesel.fullEngageMinVelocity, "minVelfullengage", Input, "");
		extract_value(diesel.clutchDiameter, "engageDia", Input, "");
		extract_value(diesel.clutchMaxForce, "engageMaxForce", Input, "");
		extract_value(diesel.clutchFriction, "engagefriction", Input, "");
	}
}

void physics::Vehicle::LoadFIZ_Circuit(std::string const &Input)
{

	extract_value(CircuitRes, "CircuitRes", Input, "");
	extract_value(IminLo, "IminLo", Input, "");
	extract_value(IminHi, "IminHi", Input, "");
	extract_value(imaxLo, "ImaxLo", Input, "");
	extract_value(imaxHi, "ImaxHi", Input, "");
	imin = IminLo;
	Imax = imaxLo;
	extract_value(TUHEX_Sum, "TUHEX_Sum", Input, "");
	extract_value(TUHEX_Diff, "TUHEX_Diff", Input, "");
	extract_value(TUHEX_MaxIw, "TUHEX_MaxIw", Input, "");
	extract_value(TUHEX_MinIw, "TUHEX_MinIw", Input, "");
	extract_value(TUHEX_Sum1, "TUHEX_Sum1", Input, "");
	extract_value(TUHEX_Sum2, "TUHEX_Sum2", Input, "");
	extract_value(TUHEX_Sum3, "TUHEX_Sum3", Input, "");
	extract_value(TUHEX_Stages, "TUHEX_Stages", Input, "0");
}

void physics::Vehicle::LoadFIZ_AI(std::string const &Input)
{

	extract_value(aiHintPantstate, "Pantstate", Input, "");
	extract_value(aiHintShuntPantstate, "ShuntPantstate", Input, "");
	extract_value(aiHintGensetTakeover, "GensetTakeover", Input, "");
	extract_value(AIHintPantUpIfIdle, "IdlePantUp", Input, "");
	extract_value(aiHintLocalBrakeAccFactor, "LocalBrakeAccFactor", Input, "");
}

void physics::Vehicle::LoadFIZ_RList(std::string const &Input)
{

	extract_value(RlistSize, "Size", Input, "");
	RlistSize = size_within(RlistSize, 0, ResArraySize, "RList Size", TypeName);

	if (auto const venttype{ToLower(extract_value("RVent", Input))}; venttype == "automatic")
	{

		RVentType = 2;
	}
	else
	{

		RVentType = venttype == "yes" ? 1 : 0;
	}

	if (RVentType > 0)
	{

		extract_value(RVentnmax, "RVentnmax", Input, "");
		RVentnmax /= 60.0;
		extract_value(RVentCutOff, "RVentCutOff", Input, "");
	}
	extract_value(RVentMinI, "RVentMinI", Input, "");
	extract_value(RVentSpeed, "RVentSpeed", Input, "");
	extract_value(brakes.electrodynamic.resistance, "DynBrakeRes", Input, "");
	extract_value(brakes.electrodynamic.resistance1, "DynBrakeRes1", Input, "");
	extract_value(brakes.electrodynamic.resistance2, "DynBrakeRes2", Input, "");
}

// the dynamic brake of a diesel-electric vehicle, from its Engine section: none without EDBrake
void physics::Vehicle::LoadFIZ_DieselElectricDynamicBrake(std::string const &Input)
{
	using enum diesel_electric_dynamic_brake::control;
	std::map<std::string, diesel_electric_dynamic_brake::control, std::less<>> const sources{{"Controller", controller}, {"Lever", lever}};
	auto const lookup{sources.find(extract_value("EDBrake", Input))};
	if (lookup == sources.end())
	{
		return;
	}
	auto &brake{DEDynamicBrake};
	brake.source = lookup->second;
	auto force{0.0}; // [kN]
	auto power{0.0}; // [kW]
	extract_value(force, "EDBrakeFmax", Input, "");
	extract_value(power, "EDBrakePmax", Input, "");
	brake.max_force = force * 1000.0;
	brake.max_power = power * 1000.0;
	extract_value(brake.fade_low, "EDBrakeV0", Input, "");
	extract_value(brake.fade_high, "EDBrakeV1", Input, "");
	extract_value(brake.rate, "EDBrakeRate", Input, "");
	extract_value(brake.blending, "EDBrakeBlending", Input, "");
	if (brake.source == lever)
	{
		// the lever of its own, which the commands of the dynamic brake controller move
		brakes.electrodynamic.splitFromPneumatic = true;
	}
}

void physics::Vehicle::LoadFIZ_UCList(std::string const &Input)
{

	extract_value(UniCtrlListSize, "Size", Input, "");
	extract_value(UniCtrlIntegratedBrakeCtrl, "IntegratedBrake", Input, "");
	extract_value(uniCtrlIntegratedLocalBrakeCtrl, "IntegratedLocBrake", Input, "");
	extract_value(UniCtrlIntegratedBrakePNCtrl, "IntegratedBrakePN", Input, "");
	extract_value(uniCtrlLocalBrakeED, "LocalBrakeED", Input, "");
	extract_value(uniCtrlReturnPositions, "ReturnPositions", Input, "");
	extract_value(uniCtrlValStep, "CtrlValStep", Input, "");
	uniCtrlValStep = std::max(uniCtrlValStep, 0.0);
}

void physics::Vehicle::LoadFIZ_DList(std::string const &Input)
{

	extract_value(diesel.maxMoment, "Mmax", Input, "");
	extract_value(diesel.maxMomentRevolutions, "nMmax", Input, "");
	extract_value(diesel.maxRevolutionsMoment, "Mnmax", Input, "");
	extract_value(diesel.maxRevolutions, "nmax", Input, "");
	extract_value(diesel.nominalFill, "nominalfill", Input, "");
	extract_value(diesel.standingMoment, "Mstand", Input, "");
	extract_value(diesel.nominalFuelConsumptionRate, "NomFuelConsRate", Input, "");

	if (diesel.maxMomentRevolutions == diesel.maxRevolutions)
	{
		// HACK: guard against cases where nMmax == nmax, leading to division by 0 in momentum calculation
		diesel.maxMomentRevolutions = diesel.maxRevolutions - 1.0 / 60.0;
	}

	// Calculation of fuel consumption coefficient for futher calculation
	double dizel_max_power = diesel.maxRevolutions * (diesel.maxRevolutionsMoment - diesel.standingMoment) * std::numbers::pi * 2 * 0.001; // power in kW
	double dizel_max_energy = dizel_max_power; // energy per one hour in kWh is equal to power in kW times 1 h
	double fuel_density = 850; // g/l
	diesel.fuelConsumption = diesel.nominalFuelConsumptionRate * dizel_max_energy / fuel_density / diesel.maxRevolutions;
}

void physics::Vehicle::LoadFIZ_FFList(std::string const &Input)
{
	extract_value(FFListSize, "Size", Input, "");
	FFListSize = size_within(FFListSize, 0, static_cast<int>(std::size(FFlist)), "ffList Size", TypeName);
}

void physics::Vehicle::LoadFIZ_FFEDList(std::string const &Input)
{
	extract_value(FFEDListSize, "Size", Input, "");
	FFEDListSize = size_within(FFEDListSize, 0, static_cast<int>(std::size(FFEDlist)), "ffBrakeList Size", TypeName);
}

void physics::Vehicle::LoadFIZ_WiperList(std::string const &Input)
{
	auto &config{wipers.config};
	extract_value(config.positions, "Size", Input, "");
	extract_value(config.angle, "Angle", Input, "");
	extract_value(config.defaultPosition, "Default", Input, "");
	// what came with the pneumatic wipers (GE#545); without these keys the wipers are electric, on one switch
	for (auto wiper{0}; wiper < Wipers::controlCount; ++wiper)
	{
		if (double angle{0.0}; extract_value(angle, std::format("Angle{}", wiper + 1), Input, ""))
		{
			config.angles[wiper] = angle;
		}
	}
	if (std::string drive; extract_value(drive, "Drive", Input, ""))
	{
		config.drive = drive == "Pneumatic" ? WiperDrive::pneumatic : WiperDrive::electric;
	}
	if (std::string control; extract_value(control, "Control", Input, ""))
	{
		config.control = WiperControl::common;
		if (control == "Single")
		{
			config.control = WiperControl::single;
		}
		else if (control == "Groups")
		{
			config.control = WiperControl::groups;
		}
	}
	if (std::string groups; extract_value(groups, "Groups", Input, ""))
	{
		// Groups=1,1,2,2: the switch of each wiper in their order, counted from 1
		std::size_t wiper{0};
		for (auto const item : std::views::split(groups, ','))
		{
			if (wiper >= config.groups.size())
			{
				break;
			}
			std::string_view const entry{item.begin(), item.end()};
			config.groups[wiper] = wiperGroup(entry);
			if (config.groups[wiper] < 0)
			{
				// a group the cab has no switch for: the wiper goes by the common switch, which a cab with groups usually lacks
				ErrorLog(std::format("Bad fiz: WiperList Groups entry \"{}\" of wiper {} in {} isn't a switch 1 .. {}, the wiper goes by the common switch", entry, wiper + 1, TypeName, Wipers::controlCount));
			}
			++wiper;
		}
	}
	extract_value(config.minPressure, "MinPress", Input, "");
	extract_value(config.cabWipers, "CabWipers", Input, "");
	extract_value(config.reducerMaxPressure, "ReducerMax", Input, "");
	// a stroke by hand takes some time: without it the arm would jump, or go the wrong way and never come back
	if (double manualTime{0.0}; extract_value(manualTime, "ManualTime", Input, "") && manualTime > 0.0)
	{
		config.manualStrokeTime = manualTime;
	}
}

void physics::Vehicle::LoadFIZ_DimmerList(std::string const &Input)
{
	extract_value(modernDimmerCanCycle, "Cycle", Input, "");
	extract_value(modernDimmerDefaultPosition, "DefaultPos", Input, "");
}
void physics::Vehicle::LoadFIZ_LightsList(std::string const &Input)
{

	extract_value(LightsPosNo, "Size", Input, "");
	extract_value(LightsWrap, "Wrap", Input, "");
	extract_value(LightsDefPos, "Default", Input, "");
	// the positions index the table of the lights, from 1: no file reaches past it
	auto const capacity{static_cast<int>(std::size(Lights[VehicleEnd::front]))};
	LightsPosNo = size_within(LightsPosNo, 0, capacity, "LightsList Size", TypeName);
	LightsDefPos = size_within(LightsDefPos, 1, capacity, "LightsList Default", TypeName);
}

void physics::Vehicle::LoadFIZ_CompressorList(std::string const &Input)
{

	extract_value(air.compressor.config.listPositions, "Size", Input, "");
	extract_value(air.compressor.config.listWraps, "Wrap", Input, "");
	extract_value(air.compressor.config.listDefaultPosition, "Default", Input, "");
	// the positions index the table of the factors, whose column 0 is of the compressors without the programmer
	auto &config{air.compressor.config};
	auto const last{static_cast<int>(std::size(config.list[0])) - 1};
	config.listPositions = size_within(config.listPositions, 0, last, "CompressorList Size", TypeName);
	config.listDefaultPosition = size_within(config.listDefaultPosition, 0, last, "CompressorList Default", TypeName);
}

void physics::Vehicle::LoadFIZ_PowerParamsDecode(TPowerParameters &Powerparameters, std::string const &Prefix, std::string const &Line)
{

	switch (Powerparameters.SourceType)
	{

	case TPowerSource::NotDefined:
	case TPowerSource::InternalSource:
	{

		Powerparameters.PowerType = LoadFIZ_PowerDecode(extract_value(Prefix + "PowerType", Line));
		break;
	}
	case TPowerSource::Transducer:
	{

		extract_value(Powerparameters.Transducer.InputVoltage, Prefix + "TransducerInputV", Line, "");
		break;
	}
	case TPowerSource::Generator:
	{
		// prime mover for the generator
		auto &generatorparameters{Powerparameters.EngineGenerator};

		if (auto const enginetype{LoadFIZ_EngineDecode(extract_value(Prefix + "GeneratorEngine", Line))}; enginetype == TEngineType::Main)
		{
			generatorparameters.engine_revolutions = &enrot;
		}
		else
		{
			// TODO: for engine types other than Main create requested engine object and link to its revolutions
			generatorparameters.engine_revolutions = nullptr;
			generatorparameters.revolutions = 0;
			generatorparameters.voltage = 0;
		}
		// config
		extract_value(generatorparameters.voltage_min, Prefix + "GeneratorMinVoltage", Line, "0");
		extract_value(generatorparameters.voltage_max, Prefix + "GeneratorMaxVoltage", Line, "0");
		// NOTE: for consistency the fiz file specifies  revolutions per minute
		extract_value(generatorparameters.revolutions_min, Prefix + "GeneratorMinRPM", Line, "0");
		extract_value(generatorparameters.revolutions_max, Prefix + "GeneratorMaxRPM", Line, "0");
		generatorparameters.revolutions_min /= 60;
		generatorparameters.revolutions_max /= 60;
		break;
	}
	case TPowerSource::Accumulator:
	{

		extract_value(Powerparameters.RAccumulator.MaxCapacity, Prefix + "Cap", Line, "");
		Powerparameters.RAccumulator.RechargeSource = LoadFIZ_SourceDecode(extract_value(Prefix + "RS", Line));
		break;
	}
	case TPowerSource::CurrentCollector:
	{

		auto &collectorparameters = Powerparameters.CollectorParameters;

		collectorparameters = TCurrentCollector{0, 0, 0, 0, 0, 0, false, 0, 0, 0, false, 0};

		std::string PantType = "";
		extract_value(PantType, "PantType", Line, "");
		if (PantType == "AKP_4E")
			collectorparameters.PantographType = TPantType::AKP_4E;
		if (PantType.size() >= 3 && PantType.compare(0, 3, "DSA") == 0)
			collectorparameters.PantographType = TPantType::DSAx;
		if (PantType == "EC160" || PantType == "EC200")
			collectorparameters.PantographType = TPantType::EC160_200;
		if (PantType == "WBL85")
			collectorparameters.PantographType = TPantType::WBL85;

		extract_value(collectorparameters.CollectorsNo, "CollectorsNo", Line, "");
		extract_value(collectorparameters.MinH, "MinH", Line, "");
		extract_value(collectorparameters.MaxH, "MaxH", Line, "");
		extract_value(collectorparameters.CSW, "CSW", Line, ""); // szerokość części roboczej
		extract_value(collectorparameters.MaxV, "MaxVoltage", Line, "");
		extract_value(collectorparameters.OVP, "OverVoltProt", Line, ""); // przekaźnik nadnapięciowy
		// napięcie rozłączające WS
		collectorparameters.MinV = 0.5 * collectorparameters.MaxV; // gdyby parametr nie podany
		extract_value(collectorparameters.MinV, "MinV", Line, "");
		// napięcie wymagane do załączenia WS
		collectorparameters.InsetV = 0.6 * collectorparameters.MaxV; // gdyby parametr nie podany
		extract_value(collectorparameters.InsetV, "InsetV", Line, "");
		// ciśnienie rozłączające WS
		extract_value(collectorparameters.MinPress, "MinPress", Line, "3.5"); // domyślnie 2 bary do załączenia WS
		// maksymalne ciśnienie za reduktorem
		extract_value(collectorparameters.MaxPress, "MaxPress", Line, "5.0");
		extract_value(collectorparameters.FakePower, "FakePower", Line, "");
		if (extract_value(collectorparameters.PhysicalLayout, "PhysicalLayout", Line, "3"))
			collectorparameters.CollectorsNo = std::min(collectorparameters.PhysicalLayout, 2);
		break;
	}
	case TPowerSource::PowerCable:
	{

		Powerparameters.RPowerCable.PowerTrans = LoadFIZ_PowerDecode(extract_value(Prefix + "PowerTrans", Line));
		if (Powerparameters.RPowerCable.PowerTrans == TPowerType::SteamPower)
		{

			extract_value(Powerparameters.RPowerCable.SteamPressure, Prefix + "SteamPress", Line, "");
		}
		break;
	}
	case TPowerSource::Heater:
	{
		// jeszcze nie skonczone!
		break;
	}
	default:; // nothing here
	}

	if (Powerparameters.SourceType != TPowerSource::Heater && Powerparameters.SourceType != TPowerSource::InternalSource)
	{

		extract_value(Powerparameters.MaxVoltage, Prefix + "MaxVoltage", Line, "");
		extract_value(Powerparameters.MaxCurrent, Prefix + "MaxCurrent", Line, "");
		extract_value(Powerparameters.IntR, Prefix + "IntR", Line, "");
	}
}

TPowerType physics::Vehicle::LoadFIZ_PowerDecode(std::string const &Powertype) const
{
	using enum TPowerType;

	std::map<std::string, TPowerType, std::less<>> powertypes{
	    {"BioPower", BioPower}, {"MechPower", MechPower}, {"ElectricPower", ElectricPower}, {"SteamPower", SteamPower}};
	auto lookup = powertypes.find(Powertype);
	return lookup != powertypes.end() ? lookup->second : NoPower;
}

TPowerSource physics::Vehicle::LoadFIZ_SourceDecode(std::string const &Source) const
{
	using enum TPowerSource;

	std::map<std::string, TPowerSource, std::less<>> powersources{{"Transducer", Transducer},   {"Generator", Generator},
	                                                 {"Accu", Accumulator}, // legacy compatibility leftover. TODO: check if we can get rid of it
	                                                 {"Accumulator", Accumulator}, {"CurrentCollector", CurrentCollector},
	                                                 {"PowerCable", PowerCable},   {"Heater", Heater},
	                                                 {"Internal", InternalSource}, {"Main", Main}};
	auto lookup = powersources.find(Source);
	return lookup != powersources.end() ? lookup->second : NotDefined;
}

namespace
{
// the kinds of drive by the words of the .fiz. DumbDE is an older word for DieselElectric, whose own word comes first
constexpr std::array<std::pair<std::string_view, TEngineType>, 9> engineTypes{{{"ElectricSeriesMotor", TEngineType::ElectricSeriesMotor},
                                                                               {"DieselEngine", TEngineType::DieselEngine},
                                                                               {"SteamEngine", TEngineType::SteamEngine},
                                                                               {"WheelsDriven", TEngineType::WheelsDriven},
                                                                               {"Dumb", TEngineType::Dumb},
                                                                               {"DieselElectric", TEngineType::DieselElectric},
                                                                               {"DumbDE", TEngineType::DieselElectric},
                                                                               {"ElectricInductionMotor", TEngineType::ElectricInductionMotor},
                                                                               {"Main", TEngineType::Main}}};
} // namespace

TEngineType physics::Vehicle::LoadFIZ_EngineDecode(std::string const &Engine) const
{
	auto const lookup{std::ranges::find(engineTypes, std::string_view{Engine}, &std::pair<std::string_view, TEngineType>::first)};
	return lookup != engineTypes.end() ? lookup->second : TEngineType::None;
}

std::string_view EngineTypeName(TEngineType const type)
{
	auto const lookup{std::ranges::find(engineTypes, type, &std::pair<std::string_view, TEngineType>::second)};
	return lookup != engineTypes.end() ? lookup->first : "None";
}
