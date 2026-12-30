/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// reading the vehicle definition (.fiz): the parser and its tables

#include "stdafx.h"
#include "physics/vehicle.h"
#include "physics/oerlikonest.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/parser.h"
#include "simulation/simulation.h"
#include "vehicle/fieldshunting.h"
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <format>
#include <functional>
#include <limits>
#include <string_view>
#include <utility>
#include <vector>
#include "physics/components/internal.h"


int ConversionError = 0;

// *************************************************************************************************
// FUNKCJE PARSERA WCZYTYWANIA PLIKU FIZYKI POJAZDU
// *************************************************************************************************
namespace
{

// the table of a governor with steps of the fill being read (dieselgovernor.h)
enum class GovernorTable
{
	closed,
	partLoad, // DieselPartLoad:
	fillSteps, // DieselFillSteps:
};

// the curve of an induction motor drive being read (DriveCurve in drivecurve.h)
enum class DriveCurveTable
{
	closed,
	brakingForce, // EDFList:
	powerByVoltage, // PvsU:
};

// the tables of a diesel engine being read
struct DieselTables
{
	bool startDLIST{false};
	bool startDIZELMOMENTUMLIST{false};
	bool startDIZELV2NMAXLIST{false};
	bool startHYDROTCLIST{false};
	bool startPMAXLIST{false};
	bool startDIESELFULLLOAD{false};
	GovernorTable governorTable{GovernorTable::closed};
};

// the tables of the generator of a diesel-electric being read
struct GeneratorTables
{
	bool startWWLIST{false};
	bool startWWLISTEMERGENCY{false};
	bool startDEGENUI{false};
	bool startDEGENUIEMERGENCY{false};
	bool startDEGENUISHUNT{false};
};

// the main circuit of a diesel-electric being read (dieselelectricmaincircuit.h)
struct CircuitTables
{
	bool startCIRCUITLIST{false}; // a list of the circuit
	bool skipCIRCUITLIST{false}; // the list is one of a main circuit of another model than the vehicle's, left out
	// the lines of the sections of a main circuit, with the rows and the ends of their lists: once the whole definition is
	// read they say the model of the circuit, which reads them then
	std::vector<std::string> circuitLines;
};

// where the parser is in the definition: the tables being read and the row of the last one. begun anew with each definition
struct FizTables
{
	bool startBPT{false};
	bool startMPT{false};
	bool startMPT0{false};
	bool startRLIST{false};
	bool startUCLIST{false};
	bool startFFLIST{false};
	bool startFFEDLIST{false};
	bool startWiperList{false};
	bool startDimmerList{false};
	bool startLIGHTSLIST{false};
	bool startCOMPRESSORLIST{false};
	int LISTLINE{0};
	DriveCurveTable driveCurve{DriveCurveTable::closed};
	DieselTables diesel;
	GeneratorTables generator;
	CircuitTables circuit;
};

FizTables &fizTables()
{
	static FizTables tables;
	return tables;
}

} // namespace

bool issection(std::string_view Name, std::string_view Input)
{

	return Input.compare(0, Name.size(), Name) == 0;
}

// *************************************************************************************************
// Q: 20160717
// *************************************************************************************************
// parsowanie Motor Param Table
// checks a motor parameter table position read from the .fiz file against the table size
static bool is_valid_mpt_index(int const Index)
{
	if (Index >= 0 && Index <= MotorParametersArraySize)
	{
		return true;
	}
	WriteLog(std::format("Read MPT: position {} out of range 0-{} in line {}", Index, MotorParametersArraySize, fizTables().LISTLINE));
	return false;
}

bool physics::Vehicle::readMPT0(std::string const &line)
{

	// TBD, TODO: split into separate functions similar to readMPT if more varied schemes appear?
	cParser parser(line);
	if (false == parser.getTokens(7, false))
	{
		WriteLog(std::format("Read MPT0: arguments missing in line {}", fizTables().LISTLINE));
		return false;
	}
	int idx = 0; // numer pozycji
	parser >> idx;
	if (false == is_valid_mpt_index(idx))
	{
		return false;
	}
	if (EngineType == TEngineType::DieselEngine)
	{
		parser >> MotorParam[idx].mIsat >> MotorParam[idx].fi0 >> MotorParam[idx].fi >> MotorParam[idx].mfi0 >> MotorParam[idx].mfi >> MotorParam[idx].Isat;
	}
	else
	{
		parser >> MotorParam[idx].mfi >> MotorParam[idx].mIsat >> MotorParam[idx].mfi0 >> MotorParam[idx].fi >> MotorParam[idx].Isat >> MotorParam[idx].fi0;
	}
	if (true == parser.getTokens(1, false))
	{
		int autoswitch{0};
		parser >> autoswitch;
		MotorParam[idx].AutoSwitch = autoswitch == 1;
	}
	else
	{
		MotorParam[idx].AutoSwitch = false;
	}
	return true;
}

bool physics::Vehicle::readMPT(std::string const &line)
{

	++fizTables().LISTLINE;

	switch (EngineType)
	{

	case TEngineType::ElectricSeriesMotor:
	{
		return readMPTElectricSeries(line);
	}
	case TEngineType::DieselElectric:
	{
		return readMPTDieselElectric(line);
	}
	case TEngineType::DieselEngine:
	{
		return readMPTDieselEngine(line);
	}
	default:
	{
		return false;
	}
	}
}

bool physics::Vehicle::readMPTElectricSeries(std::string const &line)
{

	cParser parser(line);
	if (false == parser.getTokens(5, false))
	{
		WriteLog(std::format("Read MPT: arguments missing in line {}", fizTables().LISTLINE));
		return false;
	}
	int idx = 0; // numer pozycji
	parser >> idx;
	if (false == is_valid_mpt_index(idx))
	{
		return false;
	}
	parser >> MotorParam[idx].mfi >> MotorParam[idx].mIsat >> MotorParam[idx].fi >> MotorParam[idx].Isat;
	if (true == parser.getTokens(1, false))
	{
		int autoswitch{0};
		parser >> autoswitch;
		MotorParam[idx].AutoSwitch = autoswitch == 1;
	}
	else
	{
		MotorParam[idx].AutoSwitch = false;
	}
	return true;
}

bool physics::Vehicle::readMPTDieselElectric(std::string const &line)
{

	cParser parser(line);
	if (false == parser.getTokens(7, false))
	{
		WriteLog(std::format("Read MPT: arguments missing in line {}", fizTables().LISTLINE));
		return false;
	}
	int idx = 0; // numer pozycji
	parser >> idx;
	if (false == is_valid_mpt_index(idx))
	{
		return false;
	}
	parser >> MotorParam[idx].mfi >> MotorParam[idx].mIsat >> MotorParam[idx].fi >> MotorParam[idx].Isat >> MPTRelay[idx].Iup >> MPTRelay[idx].Idown;

	return true;
}

bool physics::Vehicle::readMPTDieselEngine(std::string const &line)
{

	cParser parser(line);
	if (false == parser.getTokens(4, false))
	{
		WriteLog(std::format("Read MPT: arguments missing in line {}", fizTables().LISTLINE));
		return false;
	}
	int idx = 0; // numer pozycji
	parser >> idx;
	if (false == is_valid_mpt_index(idx))
	{
		return false;
	}
	parser >> MotorParam[idx].mIsat >> MotorParam[idx].fi >> MotorParam[idx].mfi;
	if (true == parser.getTokens(1, false))
	{
		int autoswitch{0};
		parser >> autoswitch;
		MotorParam[idx].AutoSwitch = autoswitch == 1;
	}
	else
	{
		MotorParam[idx].AutoSwitch = false;
	}
	return true;
}

bool physics::Vehicle::readBPT(std::string const &line)
{

	cParser parser(line);
	if (false == parser.getTokens(5, false))
	{

		WriteLog(std::format("Read BPT: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	++fizTables().LISTLINE;
	std::string braketype;
	int idx = 0;
	parser >> idx;
	parser >> brakes.config.pressureTable[idx].PipePressureVal >> brakes.config.pressureTable[idx].BrakePressureVal >> brakes.config.pressureTable[idx].FlowSpeedVal >> braketype;
	if (braketype == "Pneumatic")
	{
		brakes.config.pressureTable[idx].BrakeType = TBrakeSystem::Pneumatic;
	}
	else if (braketype == "ElectroPneumatic")
	{
		brakes.config.pressureTable[idx].BrakeType = TBrakeSystem::ElectroPneumatic;
	}
	else
	{
		brakes.config.pressureTable[idx].BrakeType = TBrakeSystem::Individual;
	}

	return true;
}

bool physics::Vehicle::readRList(std::string const &Input)
{

	cParser parser(Input);
	if (false == parser.getTokens(5, false))
	{

		WriteLog(std::format("Read RList: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	auto idx = fizTables().LISTLINE++;
	if (idx >= std::size(RList))
	{
		WriteLog("Read RList: number of entries exceeded capacity of the data table");
		return false;
	}
	parser >> RList[idx].Relay >> RList[idx].R >> RList[idx].Bn >> RList[idx].Mn >> RList[idx].AutoSwitch;

	if (true == parser.getTokens(1, false))
	{
		parser >> RList[idx].ScndAct;
	}
	else
	{
		RList[idx].ScndAct = 0;
	}

	return true;
}

bool physics::Vehicle::readUCList(std::string const &line)
{

	cParser parser(line);
	parser.getTokens(10, false);
	auto idx = fizTables().LISTLINE++;
	if (idx >= std::size(UniCtrlList))
	{
		WriteLog("Read UCList: number of entries exceeded capacity of the data table");
		return false;
	}
	int i = 0;
	parser >> i >> UniCtrlList[idx].mode >> UniCtrlList[idx].MinCtrlVal >> UniCtrlList[idx].MaxCtrlVal >> UniCtrlList[idx].SetCtrlVal >> UniCtrlList[idx].SpeedUp >> UniCtrlList[idx].SpeedDown >>
	    UniCtrlList[idx].ReturnPosition >> UniCtrlList[idx].NextPosFastInc >> UniCtrlList[idx].PrevPosFastDec;

	return true;
}

bool physics::Vehicle::readDList(std::string const &line)
{

	cParser parser(line);
	parser.getTokens(3, false);
	auto idx = fizTables().LISTLINE++;
	if (idx >= std::size(RList))
	{
		WriteLog("Read DList: number of entries exceeded capacity of the data table");
		return false;
	}
	parser >> RList[idx].Relay >> RList[idx].R >> RList[idx].Mn;

	return true;
}

bool physics::Vehicle::readDMList(std::string const &line)
{

	cParser parser(line);
	if (false == parser.getTokens(2, false))
	{

		WriteLog(std::format("Read DMList: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	++fizTables().LISTLINE;
	double x = 0.0;
	double y = 0.0;
	parser >> x >> y;

	diesel.momentTable.emplace(x / 60.0, y);

	return true;
}

bool physics::Vehicle::readV2NMAXList(std::string const &line)
{

	cParser parser(line);
	if (false == parser.getTokens(2, false))
	{

		WriteLog(std::format("Read V2nmaxList: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	++fizTables().LISTLINE;
	double x = 0.0;
	double y = 0.0;
	parser >> x >> y;

	diesel.speedMaxRevolutionsTable.emplace(x, y / 60.0);

	return true;
}

bool physics::Vehicle::readHTCList(std::string const &line)
{

	cParser parser(line);
	if (false == parser.getTokens(2, false))
	{

		WriteLog(std::format("Read HTCList: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	++fizTables().LISTLINE;
	double x = 0.0;
	double y = 0.0;
	parser >> x >> y;

	torqueConverter.table.emplace(x, y);

	return true;
}

bool physics::Vehicle::readPmaxList(std::string const &line)
{

	cParser parser(line);
	if (false == parser.getTokens(2, false))
	{

		WriteLog(std::format("Read PmaxList: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	++fizTables().LISTLINE;
	double x = 0.0;
	double y = 0.0;
	parser >> x >> y;

	inductionMotor.maxPowerTable.emplace(x, y);

	return true;
}

bool physics::Vehicle::readFFList(std::string const &line)
{

	cParser parser(line);
	if (false == parser.getTokens(2, false))
	{
		WriteLog(std::format("Read FList: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	int idx = fizTables().LISTLINE++;
	if (idx >= std::size(FFlist))
	{
		WriteLog("Read FList: number of entries exceeded capacity of the data table");
		return false;
	}
	parser >> FFlist[idx].v >> FFlist[idx].freq;

	return true;
}

bool physics::Vehicle::readFFEDList(std::string const &line)
{

	cParser parser(line);
	if (false == parser.getTokens(2, false))
	{
		WriteLog(std::format("Read FList: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	int idx = fizTables().LISTLINE++;
	if (idx >= std::size(FFEDlist))
	{
		WriteLog("Read FList: number of entries exceeded capacity of the data table");
		return false;
	}
	parser >> FFEDlist[idx].v >> FFEDlist[idx].freq;

	return true;
}

// parsowanie wiperList
bool physics::Vehicle::readWiperList(std::string const &line)
{
	cParser parser(line);
	if (false == parser.getTokens(4, false))
	{
		WriteLog(std::format("Read WiperList: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	int idx = fizTables().LISTLINE++;
	if (idx >= std::ssize(wipers.config.schemes))
	{
		WriteLog("Read WiperList: number of entries exceeded capacity of the data table");
		return false;
	}
	// the mask of the wipers is a number: read into an int and clamped, as the parser would take only its first character for a uint8_t
	int bytesum{0};
	auto &scheme{wipers.config.schemes[idx]};
	parser >> bytesum >> scheme.strokeTime >> scheme.interval >> scheme.outBackDelay;
	scheme.mask = static_cast<uint8_t>(std::clamp(bytesum, 0, 255));
	return true;
}

bool physics::Vehicle::readDimmerList(std::string const &line)
{
	cParser parser(line);
	if (false == parser.getTokens(3, false))
	{
		WriteLog(std::format("Read DimmerList: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	++fizTables().LISTLINE;

	dimPosition dps;
	parser >> dps.isHighBeam >> dps.isDimmed >> dps.isOff;
	dimPositions.push_back(dps);
	return true;
}

// a row of a characteristic of the generator (DEGenUI, DEGenUIEmergency, DEGenUIShunt), read for the Section and added by
// Add: the position of the controller, the current of the generator [A] and its voltage [V]
bool physics::Vehicle::readGeneratorPoint(std::string const &line, std::string_view const Section, void (DieselGenerator::*Add)(int, dieselelectric::GeneratorPoint))
{
	auto &reading{fizTables()};
	cParser parser(line);
	if (false == parser.getTokens(3, false))
	{
		WriteLog(std::format("Read {}: arguments missing in line {}", Section, reading.LISTLINE + 1));
		return false;
	}
	++reading.LISTLINE;
	int position{0};
	dieselelectric::GeneratorPoint point;
	parser >> position >> point.current >> point.voltage;
	if (position < 0 || position >= static_cast<int>(DieselGenerator::positions))
	{
		WriteLog(std::format("Read {}: position {} out of range in line {}", Section, position, reading.LISTLINE));
		return false;
	}
	(dieselGenerator.*Add)(position, point);
	return true;
}

// a row of DEGenUI
bool physics::Vehicle::readDEGenUI(std::string const &line)
{
	return readGeneratorPoint(line, "DEGenUI", &DieselGenerator::AddPoint);
}

// parsowanie WWList
bool physics::Vehicle::readWWList(std::string const &line)
{

	cParser parser(line);
	if (false == parser.getTokens(4, false))
	{
		WriteLog(std::format("Read WWList: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	int idx = fizTables().LISTLINE++;
	if (idx >= std::size(DElist))
	{
		WriteLog("Read WWList: number of entries exceeded capacity of the data table");
		return false;
	}
	parser >> DElist[idx].RPM >> DElist[idx].GenPower >> DElist[idx].Umax >> DElist[idx].Imax;

	if (true == parser.getTokens(3, false))
	{
		// optional parameters for shunt mode
		parser >> SST[idx].Umin >> SST[idx].Umax >> SST[idx].Pmax;

		SST[idx].Pmin = std::sqrt(std::pow(SST[idx].Umin, 2) / 47.6);
		SST[idx].Pmax = std::min(SST[idx].Pmax, std::pow(SST[idx].Umax, 2) / 47.6);
	}
	return true;
}

// a row of WWListEmergency, as one of WWList without the columns of the shunt mode
bool physics::Vehicle::readWWListEmergency(std::string const &line)
{
	cParser parser(line);
	if (false == parser.getTokens(4, false))
	{
		WriteLog(std::format("Read WWListEmergency: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	auto const idx{fizTables().LISTLINE++};
	if (idx >= static_cast<int>(MotorDisconnector::positions))
	{
		WriteLog("Read WWListEmergency: number of entries exceeded capacity of the data table");
		return false;
	}
	auto &row{motorDisconnector.config.rows[static_cast<std::size_t>(idx)]};
	parser >> row.rpm >> row.genPower >> row.umax >> row.imax;
	motorDisconnector.config.rowCount = std::max(motorDisconnector.config.rowCount, idx + 1);
	return true;
}

// a row of DEGenUIEmergency: as one of DEGenUI, for running on part of the motors
bool physics::Vehicle::readDEGenUIEmergency(std::string const &line)
{
	return readGeneratorPoint(line, "DEGenUIEmergency", &DieselGenerator::AddEmergencyPoint);
}

// a row of DEGenUIShunt: as one of DEGenUI, with the field of the motors shunted
bool physics::Vehicle::readDEGenUIShunt(std::string const &line)
{
	return readGeneratorPoint(line, "DEGenUIShunt", &DieselGenerator::AddShuntPoint);
}

// a row of DieselFullLoad: the revolutions [rpm], the net moment of the engine at full fuel with the boost settled, that
// the air burns without boost and, optionally, the moment of its friction [N m]
bool physics::Vehicle::readDieselFullLoad(std::string const &line)
{
	auto &reading{fizTables()};
	cParser parser(line);
	if (false == parser.getTokens(3, false))
	{
		WriteLog(std::format("Read DieselFullLoad: arguments missing in line {}", reading.LISTLINE + 1));
		return false;
	}
	++reading.LISTLINE;
	DieselGovernor::FullLoadPoint point;
	parser >> point.rpm >> point.fuelMoment >> point.airMoment;
	if (true == parser.getTokens(1, false))
	{
		// the friction, optional
		parser >> point.friction;
	}
	if (point.rpm <= 0.0 || point.fuelMoment <= 0.0 || point.airMoment <= 0.0)
	{
		WriteLog(std::format("Read DieselFullLoad: revolutions and moments have to be over 0, line {} left out", reading.LISTLINE));
		return false;
	}
	auto &table{dieselGovernor.config.fullLoad};
	table.insert(std::ranges::upper_bound(table, point.rpm, {}, &DieselGovernor::FullLoadPoint::rpm), point);
	return true;
}

namespace
{

// the numbers of a row of a table, as many as it has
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

// a row of DieselPartLoad: the revolutions [rpm], the net moment at each fill [N m] and, optionally, the fuel for the work
// at each fill and at the full one [g/kWh]
bool readPartLoad(physics::DieselGovernor::Config &config, std::vector<double> const &numbers)
{
	auto const fills{config.partFills.size()};
	if (fills == 0 || numbers.size() < 1 + fills || numbers[0] <= 0.0)
	{
		return false;
	}
	physics::DieselGovernor::PartLoadPoint point;
	point.rpm = numbers[0];
	std::copy_n(numbers.begin() + 1, fills, point.moments.begin());
	if (numbers.size() >= 2 + 2 * fills)
	{
		std::copy_n(numbers.begin() + 1 + static_cast<std::ptrdiff_t>(fills), fills + 1, point.consumption.begin());
	}
	config.partLoad.insert(std::ranges::upper_bound(config.partLoad, point.rpm, {}, &physics::DieselGovernor::PartLoadPoint::rpm), point);
	return true;
}

} // namespace

// the table of the governor just opened: one given again replaces the one before. DieselPartLoad gives its fills on its
// own line (Fill1, Fill2, ...), rising and under 1
void physics::Vehicle::openGovernorTable(std::string const &partLoadLine)
{
	auto &config{dieselGovernor.config};
	if (fizTables().diesel.governorTable == GovernorTable::fillSteps)
	{
		config.fillSteps.clear();
		return;
	}
	config.partLoad.clear();
	config.partFills.clear();
	auto last{0.0};
	for (std::size_t fill = 1; fill <= DieselGovernor::maxPartFills; ++fill)
	{
		auto value{0.0};
		extract_value(value, std::format("Fill{}", fill), partLoadLine, "");
		if (value <= last || value >= 1.0)
		{
			break;
		}
		config.partFills.emplace_back(value);
		last = value;
	}
	if (config.partFills.empty())
	{
		WriteLog("Read DieselPartLoad: no Fill1 over 0 and under 1, the table is left out");
	}
}

// a row of the table of the governor being read (GovernorTable)
bool physics::Vehicle::readGovernorTableRow(std::string const &line)
{
	auto &reading{fizTables()};
	auto const numbers{rowNumbers(line)};
	++reading.LISTLINE;
	auto read{false};
	if (reading.diesel.governorTable == GovernorTable::partLoad)
	{
		read = readPartLoad(dieselGovernor.config, numbers);
	}
	else if (numbers.size() >= 2 && numbers[0] > 0.0 && numbers[1] > 0.0 && numbers[1] <= 1.0)
	{
		// a row of DieselFillSteps: the revolutions with no load [rpm], the stop of the rack
		dieselGovernor.config.fillSteps.emplace_back(numbers[0], numbers[1]);
		read = true;
	}
	if (false == read)
	{
		WriteLog(std::format("Read {}: line {} left out, its numbers are missing or out of range", reading.diesel.governorTable == GovernorTable::partLoad ? "DieselPartLoad:" : "DieselFillSteps:", reading.LISTLINE));
	}
	return read;
}

// a curve of an induction motor drive opened by the line: one given again replaces the one before; returns whether the line
// opens one
bool physics::Vehicle::openDriveCurve(std::string const &line)
{
	auto &reading{fizTables()};
	auto const power{issection("PvsU:", line)};
	if (false == power && false == issection("EDFList:", line))
	{
		return false;
	}
	reading.startBPT = false;
	reading.LISTLINE = 0;
	reading.driveCurve = power ? DriveCurveTable::powerByVoltage : DriveCurveTable::brakingForce;
	(power ? inductionMotor.traction.powerByVoltage : inductionMotor.braking.forceBySpeed).Clear();
	return true;
}

// a row of the curve being read (DriveCurveTable)
bool physics::Vehicle::readDriveCurveRow(std::string const &line)
{
	auto &reading{fizTables()};
	++reading.LISTLINE;
	// a row of EDFList: the speed [km/h], the most force of the electrodynamic brake [kN]; of PvsU: the voltage of the line
	// [V], the share of the power, from 0 to 1
	auto const power{reading.driveCurve == DriveCurveTable::powerByVoltage};
	auto const most{power ? 1.0 : std::numeric_limits<double>::max()};
	if (auto const numbers{rowNumbers(line)}; numbers.size() >= 2 && numbers[0] >= 0.0 && numbers[1] >= 0.0 && numbers[1] <= most)
	{
		(power ? inductionMotor.traction.powerByVoltage : inductionMotor.braking.forceBySpeed).Add(numbers[0], numbers[1]);
		return true;
	}
	WriteLog(std::format("Read {}: line {} left out, its numbers are missing or out of range", power ? "PvsU" : "EDFList", reading.LISTLINE));
	return false;
}

bool physics::Vehicle::readLightsList(std::string const &Input)
{

	cParser parser(Input);
	if (false == parser.getTokens(2, false))
	{
		WriteLog(std::format("Read LightsList: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	int idx = fizTables().LISTLINE++;
	if (idx > 16)
	{
		WriteLog("Read LightsList: number of entries exceeded capacity of the data table");
		return false;
	}
	parser >> Lights[0][idx] >> Lights[1][idx];
	// optional third column: the cab interior light the preset sets (eu07/maszyna#529). anything but a whole number
	// (some rows carry stray notes after the two columns) leaves the cab light to its own switch
	LightsCabLight[idx] = -1;
	if (true == parser.getTokens(1, false))
	{
		std::string cablight;
		parser >> cablight;
		int flags{-1};
		auto const [end, error]{std::from_chars(cablight.data(), cablight.data() + cablight.size(), flags)};
		if (error == std::errc{} && end == cablight.data() + cablight.size() && flags >= 0)
		{
			LightsCabLight[idx] = flags;
		}
	}

	return true;
}

bool physics::Vehicle::readCompressorList(std::string const &Input)
{

	cParser parser(Input);
	if (false == parser.getTokens(4, false))
	{
		WriteLog(std::format("Read CompressorList: arguments missing in line {}", fizTables().LISTLINE + 1));
		return false;
	}
	int idx = fizTables().LISTLINE++;
	if (idx > 8 - 1)
	{
		WriteLog("Read CompressorList: number of entries exceeded capacity of the data table");
		return false;
	}
	// NOTE: content of slot [x][0] is hardcoded elsewhere
	parser >> air.compressor.config.list[0][idx + 1] >> air.compressor.config.list[1][idx + 1] >> air.compressor.config.list[2][idx + 1] >> air.compressor.config.list[3][idx + 1];

	return true;
}

// *************************************************************************************************
// Q: 20160719
// *************************************************************************************************
void physics::Vehicle::BrakeValveDecode(std::string const &Valve)
{
	using enum TBrakeValve;

	std::map<std::string, TBrakeValve, std::less<>> valvetypes{{"W", W},
	                                              {"W_Lu_L", W_Lu_L},
	                                              {"W_Lu_XR", W_Lu_XR},
	                                              {"W_Lu_VI", W_Lu_VI},
	                                              {"K", K},
	                                              {"Kg", Kg},
	                                              {"Kp", Kp},
	                                              {"Kss", Kss},
	                                              {"Kkg", Kkg},
	                                              {"Kkp", Kkp},
	                                              {"Kks", Kks},
	                                              {"Hikp1", Hikp1},
	                                              {"Hikss", Hikss},
	                                              {"Hikg1", Hikg1},
	                                              {"KE", KE},
	                                              {"SW", SW},
	                                              {"EStED", EStED},
	                                              {"NESt3", NESt3},
	                                              {"ESt3", ESt3},
	                                              {"LSt", LSt},
	                                              {"ESt4", ESt4},
	                                              {"ESt3AL2", ESt3AL2},
	                                              {"EP1", EP1},
	                                              {"EP2", EP2},
	                                              {"M483", M483},
	                                              {"CV1_L_TR", CV1_L_TR},
	                                              {"CV1", CV1},
	                                              {"CV1_R", CV1_R}};
	auto lookup = valvetypes.find(Valve);
	brakes.config.distributorType = lookup != valvetypes.end() ? lookup->second : Other;

	if (brakes.config.distributorType == Other && contains(Valve, "ESt"))
	{

		brakes.config.distributorType = ESt3;
	}
}

// *************************************************************************************************
// Q: 20160719
// *************************************************************************************************
void physics::Vehicle::BrakeSubsystemDecode()
{
	using enum TBrakeSubSystem;
	brakes.config.subsystem = ss_None;
	switch (brakes.config.distributorType)
	{
	using enum TBrakeValve;
	case W:
	case W_Lu_L:
	case W_Lu_VI:
	case W_Lu_XR:
		brakes.config.subsystem = ss_W;
		break;
	case ESt3:
	case ESt3AL2:
	case ESt4:
	case EP2:
	case EP1:
		brakes.config.subsystem = ss_ESt;
		break;
	case KE:
		brakes.config.subsystem = ss_KE;
		break;
	case CV1:
	case CV1_L_TR:
		brakes.config.subsystem = ss_Dako;
		break;
	case LSt:
	case EStED:
		brakes.config.subsystem = ss_LSt;
		break;
	default:
		break;
	}
}

// *************************************************************************************************
// Q: 20160717
// Funkcja pelniaca role pierwotnej LoadChkFile wywolywana w dynobj.cpp w double
// TDynamicObject::Init()
// Po niej wykonywana jest CreateBrakeSys(), ktora jest odpowiednikiem CheckLocomotiveParameters()
// *************************************************************************************************
bool physics::Vehicle::LoadFIZ(std::string const &chkpath)
{
	chkPath = chkpath; // assign class path for reloading

	ConversionError = 666;
	std::string file = TypeName + ".fiz";

	WriteLog("LOAD FIZ FROM " + file);
	cParser fizparser(file, cParser::buffer_FILE, chkpath);
	if (false == fizparser.ok())
	{
		WriteLog("E8 - FIZ FILE NOT EXIST.");
		return false;
	}

	return LoadFIZ_Parse(fizparser);
}

// reads the vehicle definition from text in the .fiz format, e.g. one made up by a unit test
bool physics::Vehicle::LoadFIZ_Text(std::string const &Text)
{
	ConversionError = 666;
	cParser fizparser(Text, cParser::buffer_TEXT);
	return LoadFIZ_Parse(fizparser);
}

bool physics::Vehicle::LoadFIZ_Parse(cParser &fizparser)
{
	fizTables() = {};
	// read again, a key left out keeps its value: the one of Power: and Engine:, not the one of the system it runs on
	if (supplySystems.Base())
	{
		setSupplyValues(*supplySystems.Base());
	}
	supplySystems = {};

	ConversionError = 0;

	// Zbieranie danych zawartych w pliku FIZ
	// ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
	std::map<std::string, std::string, std::less<>> fizlines;
	std::string inputline;
	while (fizparser.ok())
	{

		inputline = fizparser.getToken<std::string>(false, "\n\r");

		if (inputline.starts_with("//") || contains(inputline, '#'))
		{
			// skip commented lines
			continue;
		}

		if (!inputline.empty() && inputline.front() == ' ')
		{
			// guard against malformed config files with leading spaces
			inputline.erase(0, inputline.find_first_not_of(' '));
		}

		// trim CR at end (mainly for linux)
		if (!inputline.empty() && inputline.back() == '\r')
			inputline.pop_back();

		if (inputline.length() == 0)
		{
			fizTables().startBPT = false;
			continue;
		}

		if (LoadFIZ_TableEnd(inputline) || LoadFIZ_Section(inputline, fizlines) || LoadFIZ_TableSection(inputline, fizlines))
		{
			continue;
		}
		LoadFIZ_TableRow(inputline);
	} // while line
	if (supplySystems.Fitted() && EngineType != TEngineType::ElectricInductionMotor)
	{
		WriteLog("SupplySystem1: .. SupplySystem4: ignored: only a vehicle with EngineType=ElectricInductionMotor has them");
		supplySystems = {};
	}
	loadFizCircuit(fizlines);
	// Operacje na zebranych parametrach - przypisywanie do wlasciwych zmiennych i ustawianie
	// zaleznosci

	bool result;
	if (ConversionError == 0)
		result = true;
	else
		result = false;

	// ustawiamy domyslna pozycje dimmera
	// the DefaultPos of a short or an empty DimmerList would put the dimmer outside of it
	modernDimmerDefaultPosition = clampDimmerPosition(modernDimmerDefaultPosition);
	modernDimmerPosition = clampDimmerPosition(modernDimmerPosition);
	if (!enableModernDimmerValue)
	{
		modernDimmerPosition = modernDimmerDefaultPosition;
	}

	WriteLog(std::format("CERROR: {}, SUCCES: {:d}", ConversionError, result));
	return result;
}

// the end of the table being read; returns whether the line is one
bool physics::Vehicle::LoadFIZ_TableEnd(std::string const &inputline) const
{
	auto &reading{fizTables()};
	// checking if table parsing should be switched off goes first...
	if (issection("END-MPT", inputline))
	{
		reading.startBPT = false;
		reading.startMPT = false;
		reading.startMPT0 = false;
		return true;
	}
	if (issection("END-RL", inputline))
	{
		reading.startBPT = false;
		reading.startRLIST = false;
		return true;
	}
	if (issection("END-UCL", inputline))
	{
		reading.startBPT = false;
		reading.startUCLIST = false;
		return true;
	}
	if (issection("END-DL", inputline))
	{
		reading.startBPT = false;
		reading.diesel.startDLIST = false;
		return true;
	}
	if (issection("END-DML", inputline))
	{
		reading.startBPT = false;
		reading.diesel.startDIZELMOMENTUMLIST = false;
		return true;
	}
	if (issection("END-V2NL", inputline))
	{
		reading.startBPT = false;
		reading.diesel.startDIZELV2NMAXLIST = false;
		return true;
	}
	if (issection("END-HTCL", inputline))
	{
		reading.startBPT = false;
		reading.diesel.startHYDROTCLIST = false;
		return true;
	}
	if (issection("END-PML", inputline))
	{
		reading.startBPT = false;
		reading.diesel.startPMAXLIST = false;
		return true;
	}
	if (issection("END-EDF", inputline) || issection("END-PVU", inputline))
	{
		reading.startBPT = false;
		reading.driveCurve = DriveCurveTable::closed;
		return true;
	}
	if (issection("endff", inputline))
	{
		reading.startBPT = false;
		reading.startFFLIST = false;
		reading.startFFEDLIST = false;
		return true;
	}
	if (issection("endwl", inputline))
	{
		// skonczylismy czytac liste konfiguracji wycieraczek
		reading.startBPT = false;
		reading.startWiperList = false;
		return true;
	}
	if (issection("endDimmerList", inputline))
	{
		// skonczylismy czytac liste konfiguracji pstryka od przyciemnienia
		reading.startBPT = false;
		reading.startDimmerList = false;
		return true;
	}
	// before END-WWL, which it begins with
	if (issection("END-WWLE", inputline))
	{
		reading.startBPT = false;
		reading.generator.startWWLISTEMERGENCY = false;
		return true;
	}
	if (issection("END-WWL", inputline))
	{
		reading.startBPT = false;
		reading.generator.startWWLIST = false;
		return true;
	}
	// before END-DGU, which they begin with
	if (issection("END-DGUE", inputline))
	{
		reading.startBPT = false;
		reading.generator.startDEGENUIEMERGENCY = false;
		return true;
	}
	if (issection("END-DGUS", inputline))
	{
		reading.startBPT = false;
		reading.generator.startDEGENUISHUNT = false;
		return true;
	}
	if (issection("END-DGU", inputline))
	{
		reading.startBPT = false;
		reading.generator.startDEGENUI = false;
		return true;
	}
	if (issection("END-DFL", inputline))
	{
		reading.startBPT = false;
		reading.diesel.startDIESELFULLLOAD = false;
		return true;
	}
	if (issection("END-DPL", inputline) || issection("END-DFS", inputline))
	{
		reading.startBPT = false;
		reading.diesel.governorTable = GovernorTable::closed;
		return true;
	}
	if (reading.circuit.startCIRCUITLIST && IsDieselElectricCircuitListEnd(inputline))
	{
		reading.circuit.circuitLines.push_back(inputline);
		reading.startBPT = false;
		reading.circuit.startCIRCUITLIST = false;
		return true;
	}
	if (issection("endL", inputline))
	{
		reading.startBPT = false;
		reading.startLIGHTSLIST = false;
		return true;
	}
	if (issection("endCL", inputline))
	{
		reading.startBPT = false;
		reading.startCOMPRESSORLIST = false;
		return true;
	}
	return false;
}

// a section of the main circuit of a diesel-electric by its own parts (physics/components/dieselelectricmaincircuit.h), of
// any model: kept with the rows of its list until the definition is read. returns whether the line is one
bool physics::Vehicle::loadFizCircuitSection(std::string const &inputline) const
{
	auto &reading{fizTables()};
	auto const kind{DieselElectricCircuitSection(inputline).kind};
	if (kind == DieselElectricMainCircuit::SectionKind::none)
	{
		return false;
	}
	reading.startBPT = false;
	reading.circuit.circuitLines.push_back(inputline);
	reading.circuit.startCIRCUITLIST = reading.circuit.startCIRCUITLIST || kind == DieselElectricMainCircuit::SectionKind::list;
	return true;
}

// the main circuit of the model its sections say, reading them; none without the section of a generator. one of values
// is kept in fizlines by its name
void physics::Vehicle::loadFizCircuit(std::map<std::string, std::string, std::less<>> &fizlines)
{
	auto &reading{fizTables()};
	dieselMainCircuit.Set(MakeDieselElectricCircuit(reading.circuit.circuitLines));
	reading.circuit.startCIRCUITLIST = false;
	reading.circuit.skipCIRCUITLIST = false;
	for (auto const &line : std::exchange(reading.circuit.circuitLines, {}))
	{
		if (false == static_cast<bool>(dieselMainCircuit))
		{
			break;
		}
		if (reading.circuit.startCIRCUITLIST && IsDieselElectricCircuitListEnd(line))
		{
			reading.circuit.startCIRCUITLIST = false;
			reading.circuit.skipCIRCUITLIST = false;
		}
		else if (DieselElectricCircuitSection(line).kind != DieselElectricMainCircuit::SectionKind::none)
		{
			readFizCircuitSection(line, fizlines);
		}
		else if (reading.circuit.startCIRCUITLIST && false == reading.circuit.skipCIRCUITLIST)
		{
			dieselMainCircuit->ReadListRow(line);
		}
	}
	reading.circuit.startCIRCUITLIST = false;
	reading.circuit.skipCIRCUITLIST = false;
}

// a section of the vehicle's main circuit; one of values is kept in fizlines by its name
void physics::Vehicle::readFizCircuitSection(std::string const &inputline, std::map<std::string, std::string, std::less<>> &fizlines)
{
	auto &reading{fizTables()};
	auto const section{dieselMainCircuit->FindSection(inputline)};
	if (section.kind == DieselElectricMainCircuit::SectionKind::none)
	{
		WriteLog(std::format("{}: a section of the main circuit of another model than the vehicle's, left out", inputline.substr(0, inputline.find(':'))));
		if (DieselElectricCircuitSection(inputline).kind == DieselElectricMainCircuit::SectionKind::list)
		{
			reading.circuit.startCIRCUITLIST = true;
			reading.circuit.skipCIRCUITLIST = true;
		}
		return;
	}
	if (section.kind == DieselElectricMainCircuit::SectionKind::values)
	{
		fizlines.try_emplace(std::string{section.name}, inputline);
	}
	else
	{
		reading.circuit.startCIRCUITLIST = true;
		reading.circuit.skipCIRCUITLIST = false;
		reading.LISTLINE = 0;
	}
	dieselMainCircuit->ReadSection(inputline);
}

// a section of the definition giving values, kept in fizlines by its name; returns whether the line is one
bool physics::Vehicle::LoadFIZ_Section(std::string const &inputline, std::map<std::string, std::string, std::less<>> &fizlines)
{
	auto &reading{fizTables()};
	// ...then all recognized sections...
	if (issection("Param.", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("Param", inputline);
		LoadFIZ_Param(inputline);
		return true;
	}

	if (issection("Load:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("Load", inputline);
		LoadFIZ_Load(inputline);
		return true;
	}

	if (issection("Dimensions:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("Dimensions", inputline);
		LoadFIZ_Dimensions(inputline);
		return true;
	}

	if (issection("Wheels:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("Wheels", inputline);
		LoadFIZ_Wheels(inputline);
		return true;
	}

	if (issection("Polach:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("Polach", inputline);
		LoadFIZ_Polach(inputline);
		return true;
	}

	if (issection("DEMotor:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("DEMotor", inputline);
		LoadFIZ_DEMotor(inputline);
		return true;
	}

	if (loadFizCircuitSection(inputline))
	{
		return true;
	}

	if (issection("Cooling:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("Cooling", inputline);
		LoadFIZ_Cooling(inputline);
		return true;
	}

	if (issection("Brake:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("Brake", inputline);
		LoadFIZ_Brake(inputline);
		return true;
	}

	if (issection("Doors:", inputline))
	{

		reading.startBPT = false;
		fizlines.try_emplace("Doors", inputline);
		LoadFIZ_Doors(inputline);
		return true;
	}

	if (issection("BuffCoupl.", inputline))
	{

		reading.startBPT = false;
		fizlines.try_emplace("BuffCoupl", inputline);
		LoadFIZ_BuffCoupl(inputline, 0);
		return true;
	}

	else if (issection("BuffCoupl1.", inputline))
	{

		reading.startBPT = false;
		fizlines.try_emplace("BuffCoupl1", inputline);
		LoadFIZ_BuffCoupl(inputline, 1);
		return true;
	}

	else if (issection("BuffCoupl2.", inputline))
	{

		reading.startBPT = false;
		fizlines.try_emplace("BuffCoupl2", inputline);
		LoadFIZ_BuffCoupl(inputline, 2);
		return true;
	}

	return LoadFIZ_ControlSection(inputline, fizlines);
}

// the sections of LoadFIZ_Section() of the controls, the electric devices and the engines
bool physics::Vehicle::LoadFIZ_ControlSection(std::string const &inputline, std::map<std::string, std::string, std::less<>> &fizlines)
{
	auto &reading{fizTables()};
	if (issection("TurboPos:", inputline))
	{

		reading.startBPT = false;
		fizlines.try_emplace("TurboPos", inputline);
		LoadFIZ_TurboPos(inputline);
		return true;
	}

	if (issection("Cntrl.", inputline))
	{

		reading.startBPT = true;
		reading.LISTLINE = 0;
		fizlines.try_emplace("Cntrl", inputline);
		LoadFIZ_Cntrl(inputline);
		return true;
	}

	if (issection("Headlights:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("Headlights", inputline);
		LoadFIZ_Headlights(inputline);
		return true;
	}

	if (issection("Blending:", inputline))
	{

		reading.startBPT = false;
		reading.LISTLINE = 0;
		fizlines.try_emplace("Blending", inputline);
		LoadFIZ_Blending(inputline);
		return true;
	}

	if (issection("EimEDLevel:", inputline))
	{

		reading.startBPT = false;
		reading.LISTLINE = 0;
		fizlines.try_emplace("EimEDLevel", inputline);
		LoadFIZ_EimEDLevel(inputline);
		return true;
	}

	for (auto number = 1; number <= 4; ++number)
	{
		if (auto const section{std::format("SupplySystem{}", number)}; issection(section + ":", inputline))
		{

			reading.startBPT = false;
			reading.LISTLINE = 0;
			fizlines.try_emplace(section, inputline);
			LoadFIZ_SupplySystem(number, inputline);
			return true;
		}
	}

	if (issection("DCEMUED:", inputline))
	{

		reading.startBPT = false;
		reading.LISTLINE = 0;
		fizlines.try_emplace("DCEMUED", inputline);
		LoadFIZ_DCEMUED(inputline);
		return true;
	}

	if (issection("SpringBrake:", inputline))
	{

		reading.startBPT = false;
		reading.LISTLINE = 0;
		fizlines.try_emplace("SpringBrake", inputline);
		LoadFIZ_SpringBrake(inputline);
		return true;
	}

	if (issection("Light:", inputline))
	{

		reading.startBPT = false;
		fizlines.try_emplace("Light", inputline);
		LoadFIZ_Light(inputline);
		return true;
	}

	if (issection("Security:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("Security", inputline);
		SecuritySystem.load(inputline, vmax);
		extract_value(EmergencyBrakeWarningSignal, "EmergencyBrakeWarningSignal", inputline, "");
		// the systems of the train protection beside the cab signal of SHP: the levels of the ETCS
		auto const systems{ToLower(extract_value("AtpSystems", inputline))};
		atp.config.etcsLevel1 = systems.find("etcsl1") != std::string::npos;
		atp.config.etcsLevel2 = systems.find("etcsl2") != std::string::npos;
		extract_value(atp.config.tractionCutOff, "EtcsTractionCutOff", inputline, "");
		atp.config.etcsTrainInterface = ToLower(extract_value("EtcsTrainInterface", inputline)) == "yes";
		return true;
	}

	if (issection("Clima:", inputline))
	{

		reading.startBPT = false;
		fizlines.try_emplace("Clima", inputline);
		LoadFIZ_Clima(inputline);
		return true;
	}

	if (issection("Power:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("Power", inputline);
		LoadFIZ_Power(inputline);
		return true;
	}

	if (issection("SpeedControl:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("SpeedControl", inputline);
		LoadFIZ_SpeedControl(inputline);
		return true;
	}

	if (issection("Engine:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("Engine", inputline);
		LoadFIZ_Engine(inputline);
		return true;
	}

	if (issection("Switches:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("Switches", inputline);
		LoadFIZ_Switches(inputline);
		return true;
	}

	if (issection("Circuit:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("Circuit", inputline);
		LoadFIZ_Circuit(inputline);
		return true;
	}

	if (issection("AI:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("AI", inputline);
		LoadFIZ_AI(inputline);
		return true;
	}

	return false;
}

namespace
{

// a table of the generator opened by the line; returns whether the line opens one
bool openGeneratorTable(std::string const &line)
{
	auto &reading{fizTables()};
	if (issection("WWList:", line))
	{
		reading.startBPT = false;
		reading.generator.startWWLIST = true;
		reading.LISTLINE = 0;
		return true;
	}

	if (issection("WWListEmergency:", line))
	{
		reading.startBPT = false;
		reading.generator.startWWLISTEMERGENCY = true;
		reading.LISTLINE = 0;
		return true;
	}

	if (issection("DEGenUI:", line))
	{
		reading.startBPT = false;
		reading.generator.startDEGENUI = true;
		reading.LISTLINE = 0;
		return true;
	}

	if (issection("DEGenUIEmergency:", line))
	{
		reading.startBPT = false;
		reading.generator.startDEGENUIEMERGENCY = true;
		reading.LISTLINE = 0;
		return true;
	}

	if (issection("DEGenUIShunt:", line))
	{
		reading.startBPT = false;
		reading.generator.startDEGENUISHUNT = true;
		reading.LISTLINE = 0;
		return true;
	}
	return false;
}

} // namespace

// a section of the definition opening a table, kept in fizlines by its name; returns whether the line is one
bool physics::Vehicle::LoadFIZ_TableSection(std::string const &inputline, std::map<std::string, std::string, std::less<>> &fizlines)
{
	auto &reading{fizTables()};
	if (issection("MotorParamTable:", inputline))
	{
		reading.startBPT = false;
		reading.startMPT = true;
		reading.LISTLINE = 0;
		fizlines.try_emplace("MotorParamTable", inputline);
		LoadFIZ_MotorParamTable(inputline);
		return true;
	}

	if (issection("MotorParamTable0:", inputline))
	{
		reading.startBPT = false;
		reading.startMPT0 = true;
		reading.LISTLINE = 0;
		return true;
	}

	if (issection("RList:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("RList", inputline);
		reading.startRLIST = true;
		reading.LISTLINE = 0;
		LoadFIZ_RList(inputline);
		return true;
	}

	if (issection("UCList:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("UCList", inputline);
		reading.startUCLIST = true;
		reading.LISTLINE = 0;
		LoadFIZ_UCList(inputline);
		return true;
	}

	if (issection("DList:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("DList", inputline);
		reading.diesel.startDLIST = true;
		reading.LISTLINE = 0;
		LoadFIZ_DList(inputline);
		return true;
	}

	if (issection("DMList:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("DMList", inputline);
		reading.diesel.startDIZELMOMENTUMLIST = true;
		reading.LISTLINE = 0;
		return true;
	}

	if (issection("HTCList:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("HTCList", inputline);
		reading.diesel.startHYDROTCLIST = true;
		reading.LISTLINE = 0;
		return true;
	}

	if (issection("PmaxList:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("PmaxList", inputline);
		reading.diesel.startPMAXLIST = true;
		reading.LISTLINE = 0;
		return true;
	}

	if (openDriveCurve(inputline))
	{
		return true;
	}

	if (issection("V2NList:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("V2NList", inputline);
		reading.diesel.startDIZELV2NMAXLIST = true;
		reading.LISTLINE = 0;
		return true;
	}

	if (issection("ffList:", inputline))
	{
		reading.startBPT = false;
		reading.startFFLIST = true;
		reading.LISTLINE = 0;
		LoadFIZ_FFList(inputline);
		return true;
	}

	if (issection("ffBrakeList:", inputline))
	{
		reading.startBPT = false;
		reading.startFFEDLIST = true;
		reading.LISTLINE = 0;
		LoadFIZ_FFEDList(inputline);
		return true;
	}

	if (openGeneratorTable(inputline))
	{
		return true;
	}

	if (issection("DieselFullLoad:", inputline))
	{
		reading.startBPT = false;
		reading.diesel.startDIESELFULLLOAD = true;
		reading.LISTLINE = 0;
		return true;
	}

	if (issection("DieselPartLoad:", inputline) || issection("DieselFillSteps:", inputline))
	{
		reading.startBPT = false;
		reading.diesel.governorTable = issection("DieselPartLoad:", inputline) ? GovernorTable::partLoad : GovernorTable::fillSteps;
		reading.LISTLINE = 0;
		openGovernorTable(inputline);
		return true;
	}

	if (issection("WiperList:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("WiperList", inputline);
		reading.startWiperList = true;
		reading.LISTLINE = 0;
		LoadFIZ_WiperList(inputline);

		return true;
	}

	if (issection("DimmerList:", inputline))
	{
		dimPositions.clear(); // uzywamy customowej listy
		reading.startBPT = false;
		reading.startDimmerList = true;
		fizlines.try_emplace("DimmerList", inputline);
		LoadFIZ_DimmerList(inputline);
		return true;
	}

	if (issection("LightsList:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("LightsList", inputline);
		reading.startLIGHTSLIST = true;
		reading.LISTLINE = 0;
		LoadFIZ_LightsList(inputline);
		return true;
	}

	if (issection("CompressorList:", inputline))
	{
		reading.startBPT = false;
		fizlines.try_emplace("CompressorList", inputline);
		reading.startCOMPRESSORLIST = true;
		reading.LISTLINE = 0;
		LoadFIZ_CompressorList(inputline);
		return true;
	}
	return false;
}

// a row of the table being read
void physics::Vehicle::LoadFIZ_TableRow(std::string const &inputline)
{
	auto &reading{fizTables()};
	// ...and finally, table parsers.
	// NOTE: once table parsing is enabled it lasts until switched off, when another section is recognized
	if (true == reading.startBPT)
	{
		readBPT(inputline);
		return;
	}
	if (true == reading.startMPT)
	{
		readMPT(inputline);
		return;
	}
	if (true == reading.startMPT0)
	{
		readMPT0(inputline);
		return;
	}
	if (true == reading.startRLIST)
	{
		readRList(inputline);
		return;
	}
	if (true == reading.startUCLIST)
	{
		readUCList(inputline);
		return;
	}
	if (true == reading.diesel.startDLIST)
	{
		readDList(inputline);
		return;
	}
	if (true == reading.diesel.startDIZELMOMENTUMLIST)
	{
		readDMList(inputline);
		return;
	}
	if (true == reading.diesel.startDIZELV2NMAXLIST)
	{
		readV2NMAXList(inputline);
		return;
	}
	if (true == reading.diesel.startHYDROTCLIST)
	{
		readHTCList(inputline);
		return;
	}
	if (true == reading.diesel.startPMAXLIST)
	{
		readPmaxList(inputline);
		return;
	}
	if (reading.driveCurve != DriveCurveTable::closed)
	{
		readDriveCurveRow(inputline);
		return;
	}
	if (true == reading.startFFLIST)
	{
		readFFList(inputline);
		return;
	}
	if (true == reading.startFFEDLIST)
	{
		readFFEDList(inputline);
		return;
	}
	if (true == reading.generator.startWWLIST)
	{
		readWWList(inputline);
		return;
	}
	if (true == reading.generator.startWWLISTEMERGENCY)
	{
		readWWListEmergency(inputline);
		return;
	}
	if (true == reading.generator.startDEGENUI)
	{
		readDEGenUI(inputline);
		return;
	}
	if (true == reading.generator.startDEGENUIEMERGENCY)
	{
		readDEGenUIEmergency(inputline);
		return;
	}
	if (true == reading.generator.startDEGENUISHUNT)
	{
		readDEGenUIShunt(inputline);
		return;
	}
	if (true == reading.diesel.startDIESELFULLLOAD)
	{
		readDieselFullLoad(inputline);
		return;
	}
	if (reading.diesel.governorTable != GovernorTable::closed)
	{
		readGovernorTableRow(inputline);
		return;
	}
	if (true == reading.circuit.startCIRCUITLIST)
	{
		reading.circuit.circuitLines.push_back(inputline);
		return;
	}
	if (true == reading.startWiperList)
	{
		readWiperList(inputline);
		return;
	}
	if (true == reading.startDimmerList)
	{
		readDimmerList(inputline);
	}
	if (true == reading.startLIGHTSLIST)
	{
		readLightsList(inputline);
		return;
	}
	if (true == reading.startCOMPRESSORLIST)
	{
		readCompressorList(inputline);
		return;
	}
}

bool physics::Vehicle::reload_FIZ()
{
	WriteLog("[DEV] Reloading FIZ for " + Name);
	// pause simulation
	Global.iPause |= 0b1000;
	if (bool result = LoadFIZ(chkPath); result == true)
	{
		// jesli sie udalo przeladowac FIZ
		Global.iPause &= 0b0111;
		WriteLog("[DEV] FIZ reloaded for " + Name);
	}
	else
	{
		// failed to reload - exit simulator
		ErrorLog("[DEV] Failed to reload fiz for vehicle " + Name);
	}
	return true;
}
