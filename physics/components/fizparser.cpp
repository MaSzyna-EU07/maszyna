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
#include "utilities/Globals.h"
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
bool startBPT;
bool startMPT;
bool startMPT0;
bool startRLIST;
bool startUCLIST;
bool startDIZELMOMENTUMLIST;
bool startDIZELV2NMAXLIST;
bool startHYDROTCLIST;
bool startPMAXLIST;
bool startDLIST;
bool startFFLIST;
bool startWWLIST;
bool startWWLISTEMERGENCY;
bool startDEGENUI;
bool startDEGENUIEMERGENCY;
bool startDIESELFULLLOAD;
bool startFIELDRHEOSTAT;
bool startLOADSCHEDULE;
// the tables of the excitation by an exciter (physics/components/exciterregulation.h), of the measured curves of the main
// generator (compoundgenerator.h) and of a governor with steps of the fill (dieselgovernor.h): the one being read
enum class CircuitTable
{
	none,
	exciterMagnetisation,
	tachoGenerator,
	excitationSteps,
	generatorMagnetisation,
	generatorIronLoss,
	dieselPartLoad,
	dieselFillSteps,
};
CircuitTable openCircuitTable{CircuitTable::none};
struct CircuitTableName
{
	std::string_view title;
	std::string_view closing;
	CircuitTable table;
};
constexpr std::array circuitTables{
    CircuitTableName{"ExciterMagnetisation:", "END-EXM", CircuitTable::exciterMagnetisation},
    CircuitTableName{"TachoGenerator:", "END-TG", CircuitTable::tachoGenerator},
    CircuitTableName{"ExcitationSteps:", "END-EXS", CircuitTable::excitationSteps},
    CircuitTableName{"GeneratorMagnetisation:", "END-GM", CircuitTable::generatorMagnetisation},
    CircuitTableName{"GeneratorIronLoss:", "END-GIL", CircuitTable::generatorIronLoss},
    CircuitTableName{"DieselPartLoad:", "END-DPL", CircuitTable::dieselPartLoad},
    CircuitTableName{"DieselFillSteps:", "END-DFS", CircuitTable::dieselFillSteps},
};
bool startWiperList;
bool startDimmerList;
bool startFFEDLIST;
bool startLIGHTSLIST;
bool startCOMPRESSORLIST;
int LISTLINE;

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
	WriteLog("Read MPT: position " + std::to_string(Index) + " out of range 0-" + std::to_string(MotorParametersArraySize) + " in line " + std::to_string(LISTLINE));
	return false;
}

bool physics::Vehicle::readMPT0(std::string const &line)
{

	// TBD, TODO: split into separate functions similar to readMPT if more varied schemes appear?
	cParser parser(line);
	if (false == parser.getTokens(7, false))
	{
		WriteLog("Read MPT0: arguments missing in line " + std::to_string(LISTLINE));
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

	++LISTLINE;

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
		WriteLog("Read MPT: arguments missing in line " + std::to_string(LISTLINE));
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
		WriteLog("Read MPT: arguments missing in line " + std::to_string(LISTLINE));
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
		WriteLog("Read MPT: arguments missing in line " + std::to_string(LISTLINE));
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

		WriteLog("Read BPT: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	++LISTLINE;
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

		WriteLog("Read RList: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	auto idx = LISTLINE++;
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
	auto idx = LISTLINE++;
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
	auto idx = LISTLINE++;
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

		WriteLog("Read DMList: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	++LISTLINE;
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

		WriteLog("Read V2nmaxList: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	++LISTLINE;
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

		WriteLog("Read HTCList: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	++LISTLINE;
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

		WriteLog("Read PmaxList: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	++LISTLINE;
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
		WriteLog("Read FList: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	int idx = LISTLINE++;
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
		WriteLog("Read FList: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	int idx = LISTLINE++;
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
		WriteLog("Read WiperList: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	int idx = LISTLINE++;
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
		WriteLog("Read DimmerList: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	++LISTLINE;

	dimPosition dps;
	parser >> dps.isHighBeam >> dps.isDimmed >> dps.isOff;
	dimPositions.push_back(dps);
	return true;
}

// a row of DEGenUI: the position of the controller, the current of the generator [A] and its voltage [V]
bool physics::Vehicle::readDEGenUI(std::string const &line)
{
	cParser parser(line);
	if (false == parser.getTokens(3, false))
	{
		WriteLog("Read DEGenUI: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	++LISTLINE;
	int position{0};
	dieselelectric::GeneratorPoint point;
	parser >> position >> point.current >> point.voltage;
	if (position < 0 || position >= static_cast<int>(DieselGenerator::positions))
	{
		WriteLog("Read DEGenUI: position " + std::to_string(position) + " out of range in line " + std::to_string(LISTLINE));
		return false;
	}
	dieselGenerator.AddPoint(position, point);
	return true;
}

// parsowanie WWList
bool physics::Vehicle::readWWList(std::string const &line)
{

	cParser parser(line);
	if (false == parser.getTokens(4, false))
	{
		WriteLog("Read WWList: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	int idx = LISTLINE++;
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
		WriteLog("Read WWListEmergency: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	auto const idx{LISTLINE++};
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
	cParser parser(line);
	if (false == parser.getTokens(3, false))
	{
		WriteLog("Read DEGenUIEmergency: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	++LISTLINE;
	int position{0};
	dieselelectric::GeneratorPoint point;
	parser >> position >> point.current >> point.voltage;
	if (position < 0 || position >= static_cast<int>(DieselGenerator::positions))
	{
		WriteLog("Read DEGenUIEmergency: position " + std::to_string(position) + " out of range in line " + std::to_string(LISTLINE));
		return false;
	}
	dieselGenerator.AddEmergencyPoint(position, point);
	return true;
}

// a row of FieldRheostat: the resistance of the rheostat of the field regulator at the next contact [ohm], from that of the
// most excitation on
bool physics::Vehicle::readFieldRheostat(std::string const &line)
{
	cParser parser(line);
	if (false == parser.getTokens(1, false))
	{
		WriteLog(std::format("Read FieldRheostat: resistance missing in line {}", LISTLINE + 1));
		return false;
	}
	++LISTLINE;
	auto resistance{0.0};
	parser >> resistance;
	if (resistance < 0.0)
	{
		WriteLog(std::format("Read FieldRheostat: the resistance can't be under 0, line {} left out", LISTLINE));
		return false;
	}
	dieselCircuit.regulator.config.steps.emplace_back(resistance);
	return true;
}

namespace
{

// the numbers of a row of a table, as many as it has
std::vector<double> row_numbers(std::string const &line)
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
template <typename Point_> bool read_curve_point(std::vector<Point_> &curve, std::vector<double> const &numbers)
{
	if (numbers.size() < 2)
	{
		return false;
	}
	if (std::ranges::any_of(curve, [&numbers](Point_ const &Each) { return Each.x == numbers[0]; }))
	{
		// two points at the same place would make a step no curve has
		return false;
	}
	curve.insert(std::ranges::upper_bound(curve, numbers[0], {}, &Point_::x), Point_{numbers[0], numbers[1]});
	return true;
}

// a row of DieselPartLoad: the revolutions [rpm], the net moment at each fill [N m] and, optionally, the fuel for the work
// at each fill and at the full one [g/kWh]
bool read_part_load(physics::DieselGovernor::Config &config, std::vector<double> const &numbers)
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

// the table of the main circuit or of the governor just opened: one given again replaces the one before. DieselPartLoad
// gives its fills on its own line (Fill1, Fill2, ...), rising and under 1
void physics::Vehicle::openCircuitTableSection(std::string const &partLoadLine)
{
	using enum CircuitTable;
	switch (openCircuitTable)
	{
	case exciterMagnetisation:
		dieselCircuit.excitation.config.magnetisation.clear();
		break;
	case tachoGenerator:
		dieselCircuit.excitation.config.tachoFlux.clear();
		break;
	case excitationSteps:
		dieselCircuit.excitation.config.steps.clear();
		break;
	case generatorMagnetisation:
		dieselCircuit.generator.config.magnetisation.clear();
		break;
	case generatorIronLoss:
		dieselCircuit.generator.config.ironLoss.clear();
		break;
	case dieselFillSteps:
		dieselGovernor.config.fillSteps.clear();
		break;
	case dieselPartLoad:
	{
		auto &config{dieselGovernor.config};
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
		break;
	}
	default:
		break;
	}
}

// a row of the table of the main circuit or of the governor being read (CircuitTable)
bool physics::Vehicle::readCircuitTableRow(std::string const &line)
{
	using enum CircuitTable;
	auto const numbers{row_numbers(line)};
	++LISTLINE;
	auto read{false};
	switch (openCircuitTable)
	{
	case exciterMagnetisation:
		read = read_curve_point(dieselCircuit.excitation.config.magnetisation, numbers);
		break;
	case tachoGenerator:
		read = read_curve_point(dieselCircuit.excitation.config.tachoFlux, numbers);
		break;
	case generatorMagnetisation:
		read = read_curve_point(dieselCircuit.generator.config.magnetisation, numbers);
		break;
	case generatorIronLoss:
		read = read_curve_point(dieselCircuit.generator.config.ironLoss, numbers);
		break;
	case excitationSteps:
		// the line contactors closed, the excitation on, the resistance of the potentiometer under its tap [ohm], the bias
		// current of the regulator [A]
		if (numbers.size() >= 4 && numbers[2] >= 0.0)
		{
			dieselCircuit.excitation.config.steps.emplace_back(numbers[0] != 0.0, numbers[1] != 0.0, numbers[2], numbers[3]);
			read = true;
		}
		break;
	case dieselPartLoad:
		read = read_part_load(dieselGovernor.config, numbers);
		break;
	case dieselFillSteps:
		// the revolutions with no load [rpm], the stop of the rack
		if (numbers.size() >= 2 && numbers[0] > 0.0 && numbers[1] > 0.0 && numbers[1] <= 1.0)
		{
			dieselGovernor.config.fillSteps.emplace_back(numbers[0], numbers[1]);
			read = true;
		}
		break;
	default:
		break;
	}
	if (false == read)
	{
		WriteLog(std::format("Read {}: line {} left out, its numbers are missing or out of range", std::ranges::find(circuitTables, openCircuitTable, &CircuitTableName::table)->title, LISTLINE));
	}
	return read;
}

// a row of LoadSchedule: the power the engine gives its shaft on the next position of the controller [kW], from position 0 on
bool physics::Vehicle::readLoadSchedule(std::string const &line)
{
	cParser parser(line);
	if (false == parser.getTokens(1, false))
	{
		WriteLog(std::format("Read LoadSchedule: power missing in line {}", LISTLINE + 1));
		return false;
	}
	++LISTLINE;
	auto power{0.0};
	parser >> power;
	dieselCircuit.config.schedule.emplace_back(std::max(power, 0.0));
	return true;
}

// a row of DieselFullLoad: the revolutions [rpm], the net moment of the engine at full fuel with the boost settled, that
// the air burns without boost and, optionally, the moment of its friction [N m]
bool physics::Vehicle::readDieselFullLoad(std::string const &line)
{
	cParser parser(line);
	if (false == parser.getTokens(3, false))
	{
		WriteLog("Read DieselFullLoad: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	++LISTLINE;
	DieselGovernor::FullLoadPoint point;
	parser >> point.rpm >> point.fuelMoment >> point.airMoment;
	if (true == parser.getTokens(1, false))
	{
		// the friction, optional
		parser >> point.friction;
	}
	if (point.rpm <= 0.0 || point.fuelMoment <= 0.0 || point.airMoment <= 0.0)
	{
		WriteLog("Read DieselFullLoad: revolutions and moments have to be over 0, line " + std::to_string(LISTLINE) + " left out");
		return false;
	}
	auto &table{dieselGovernor.config.fullLoad};
	table.insert(std::ranges::upper_bound(table, point.rpm, {}, &DieselGovernor::FullLoadPoint::rpm), point);
	return true;
}

bool physics::Vehicle::readLightsList(std::string const &Input)
{

	cParser parser(Input);
	if (false == parser.getTokens(2, false))
	{
		WriteLog("Read LightsList: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	int idx = LISTLINE++;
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
		WriteLog("Read CompressorList: arguments missing in line " + std::to_string(LISTLINE + 1));
		return false;
	}
	int idx = LISTLINE++;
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
	LISTLINE = 0;
	startBPT = false;
	startMPT = false;
	startMPT0 = false;
	startRLIST = false;
	startUCLIST = false;
	startDLIST = false;
	startDIZELMOMENTUMLIST = false;
	startDIZELV2NMAXLIST = false;
	startHYDROTCLIST = false;
	startPMAXLIST = false;
	startFFLIST = false;
	startFFEDLIST = false;
	startWWLIST = false;
	startWWLISTEMERGENCY = false;
	startDEGENUI = false;
	startDEGENUIEMERGENCY = false;
	startDIESELFULLLOAD = false;
	startFIELDRHEOSTAT = false;
	startLOADSCHEDULE = false;
	openCircuitTable = CircuitTable::none;
	startWiperList = false;
	startDimmerList = false;
	startLIGHTSLIST = false;
	startCOMPRESSORLIST = false;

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
			startBPT = false;
			continue;
		}

		if (LoadFIZ_TableEnd(inputline) || LoadFIZ_Section(inputline, fizlines) || LoadFIZ_TableSection(inputline, fizlines))
		{
			continue;
		}
		LoadFIZ_TableRow(inputline);
	} // while line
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

	WriteLog("CERROR: " + std::to_string(ConversionError) + ", SUCCES: " + std::to_string(result));
	return result;
}

// the end of the table being read; returns whether the line is one
bool physics::Vehicle::LoadFIZ_TableEnd(std::string const &inputline) const
{
	// checking if table parsing should be switched off goes first...
	if (issection("END-MPT", inputline))
	{
		startBPT = false;
		startMPT = false;
		startMPT0 = false;
		return true;
	}
	if (issection("END-RL", inputline))
	{
		startBPT = false;
		startRLIST = false;
		return true;
	}
	if (issection("END-UCL", inputline))
	{
		startBPT = false;
		startUCLIST = false;
		return true;
	}
	if (issection("END-DL", inputline))
	{
		startBPT = false;
		startDLIST = false;
		return true;
	}
	if (issection("END-DML", inputline))
	{
		startBPT = false;
		startDIZELMOMENTUMLIST = false;
		return true;
	}
	if (issection("END-V2NL", inputline))
	{
		startBPT = false;
		startDIZELV2NMAXLIST = false;
		return true;
	}
	if (issection("END-HTCL", inputline))
	{
		startBPT = false;
		startHYDROTCLIST = false;
		return true;
	}
	if (issection("END-PML", inputline))
	{
		startBPT = false;
		startPMAXLIST = false;
		return true;
	}
	if (issection("endff", inputline))
	{
		startBPT = false;
		startFFLIST = false;
		startFFEDLIST = false;
		return true;
	}
	if (issection("endwl", inputline))
	{
		// skonczylismy czytac liste konfiguracji wycieraczek
		startBPT = false;
		startWiperList = false;
		return true;
	}
	if (issection("endDimmerList", inputline))
	{
		// skonczylismy czytac liste konfiguracji pstryka od przyciemnienia
		startBPT = false;
		startDimmerList = false;
		return true;
	}
	// before END-WWL, which it begins with
	if (issection("END-WWLE", inputline))
	{
		startBPT = false;
		startWWLISTEMERGENCY = false;
		return true;
	}
	if (issection("END-WWL", inputline))
	{
		startBPT = false;
		startWWLIST = false;
		return true;
	}
	// before END-DGU, which it begins with
	if (issection("END-DGUE", inputline))
	{
		startBPT = false;
		startDEGENUIEMERGENCY = false;
		return true;
	}
	if (issection("END-DGU", inputline))
	{
		startBPT = false;
		startDEGENUI = false;
		return true;
	}
	if (issection("END-DFL", inputline))
	{
		startBPT = false;
		startDIESELFULLLOAD = false;
		return true;
	}
	if (issection("END-FRH", inputline))
	{
		startBPT = false;
		startFIELDRHEOSTAT = false;
		return true;
	}
	if (issection("END-LSCH", inputline))
	{
		startBPT = false;
		startLOADSCHEDULE = false;
		return true;
	}
	if (std::ranges::any_of(circuitTables, [&inputline](CircuitTableName const &Table) { return issection(Table.closing, inputline); }))
	{
		startBPT = false;
		openCircuitTable = CircuitTable::none;
		return true;
	}
	if (issection("endL", inputline))
	{
		startBPT = false;
		startLIGHTSLIST = false;
		return true;
	}
	if (issection("endCL", inputline))
	{
		startBPT = false;
		startCOMPRESSORLIST = false;
		return true;
	}
	return false;
}

// a section of the main circuit of a diesel-electric by its own parts (physics/components/dieselcircuit.h), kept in fizlines
// by its name; returns whether the line is one
bool physics::Vehicle::loadFizCircuitSection(std::string const &inputline, std::map<std::string, std::string, std::less<>> &fizlines)
{
	struct section
	{
		std::string_view title;
		std::string_view name;
		void (Vehicle::*load)(std::string const &);
	};
	static constexpr std::array sections{
	    section{"MainGenerator:", "MainGenerator", &Vehicle::LoadFIZ_MainGenerator},
	    section{"TractionMotor:", "TractionMotor", &Vehicle::LoadFIZ_TractionMotor},
	    section{"MotorGroups:", "MotorGroups", &Vehicle::LoadFIZ_MotorGroups},
	    section{"FieldRegulator:", "FieldRegulator", &Vehicle::LoadFIZ_FieldRegulator},
	    section{"FieldWeakening:", "FieldWeakening", &Vehicle::LoadFIZ_FieldWeakening},
	    section{"EmergencyContactor:", "EmergencyContactor", &Vehicle::LoadFIZ_EmergencyContactor},
	    section{"Exciter:", "Exciter", &Vehicle::LoadFIZ_Exciter},
	    section{"PileRegulator:", "PileRegulator", &Vehicle::LoadFIZ_PileRegulator},
	    section{"FieldShunting:", "FieldShunting", &Vehicle::LoadFIZ_FieldShunting},
	};
	auto const found{std::ranges::find_if(sections, [&inputline](section const &Section) { return issection(Section.title, inputline); })};
	if (found == sections.end())
	{
		return false;
	}
	startBPT = false;
	fizlines.try_emplace(std::string{found->name}, inputline);
	(this->*found->load)(inputline);
	return true;
}

// a section of the definition giving values, kept in fizlines by its name; returns whether the line is one
bool physics::Vehicle::LoadFIZ_Section(std::string const &inputline, std::map<std::string, std::string, std::less<>> &fizlines)
{
	// ...then all recognized sections...
	if (issection("Param.", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("Param", inputline);
		LoadFIZ_Param(inputline);
		return true;
	}

	if (issection("Load:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("Load", inputline);
		LoadFIZ_Load(inputline);
		return true;
	}

	if (issection("Dimensions:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("Dimensions", inputline);
		LoadFIZ_Dimensions(inputline);
		return true;
	}

	if (issection("Wheels:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("Wheels", inputline);
		LoadFIZ_Wheels(inputline);
		return true;
	}

	if (issection("Polach:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("Polach", inputline);
		LoadFIZ_Polach(inputline);
		return true;
	}

	if (loadFizCircuitSection(inputline, fizlines))
	{
		return true;
	}

	if (issection("Brake:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("Brake", inputline);
		LoadFIZ_Brake(inputline);
		return true;
	}

	if (issection("Doors:", inputline))
	{

		startBPT = false;
		fizlines.try_emplace("Doors", inputline);
		LoadFIZ_Doors(inputline);
		return true;
	}

	if (issection("BuffCoupl.", inputline))
	{

		startBPT = false;
		fizlines.try_emplace("BuffCoupl", inputline);
		LoadFIZ_BuffCoupl(inputline, 0);
		return true;
	}

	else if (issection("BuffCoupl1.", inputline))
	{

		startBPT = false;
		fizlines.try_emplace("BuffCoupl1", inputline);
		LoadFIZ_BuffCoupl(inputline, 1);
		return true;
	}

	else if (issection("BuffCoupl2.", inputline))
	{

		startBPT = false;
		fizlines.try_emplace("BuffCoupl2", inputline);
		LoadFIZ_BuffCoupl(inputline, 2);
		return true;
	}

	if (issection("TurboPos:", inputline))
	{

		startBPT = false;
		fizlines.try_emplace("TurboPos", inputline);
		LoadFIZ_TurboPos(inputline);
		return true;
	}

	if (issection("Cntrl.", inputline))
	{

		startBPT = true;
		LISTLINE = 0;
		fizlines.try_emplace("Cntrl", inputline);
		LoadFIZ_Cntrl(inputline);
		return true;
	}

	if (issection("Headlights:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("Headlights", inputline);
		LoadFIZ_Headlights(inputline);
		return true;
	}

	if (issection("Blending:", inputline))
	{

		startBPT = false;
		LISTLINE = 0;
		fizlines.try_emplace("Blending", inputline);
		LoadFIZ_Blending(inputline);
		return true;
	}

	if (issection("DCEMUED:", inputline))
	{

		startBPT = false;
		LISTLINE = 0;
		fizlines.try_emplace("DCEMUED", inputline);
		LoadFIZ_DCEMUED(inputline);
		return true;
	}

	if (issection("SpringBrake:", inputline))
	{

		startBPT = false;
		LISTLINE = 0;
		fizlines.try_emplace("SpringBrake", inputline);
		LoadFIZ_SpringBrake(inputline);
		return true;
	}

	if (issection("Light:", inputline))
	{

		startBPT = false;
		fizlines.try_emplace("Light", inputline);
		LoadFIZ_Light(inputline);
		return true;
	}

	if (issection("Security:", inputline))
	{
		startBPT = false;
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

		startBPT = false;
		fizlines.try_emplace("Clima", inputline);
		LoadFIZ_Clima(inputline);
		return true;
	}

	if (issection("Power:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("Power", inputline);
		LoadFIZ_Power(inputline);
		return true;
	}

	if (issection("SpeedControl:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("SpeedControl", inputline);
		LoadFIZ_SpeedControl(inputline);
		return true;
	}

	if (issection("Engine:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("Engine", inputline);
		LoadFIZ_Engine(inputline);
		return true;
	}

	if (issection("Switches:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("Switches", inputline);
		LoadFIZ_Switches(inputline);
		return true;
	}

	if (issection("Circuit:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("Circuit", inputline);
		LoadFIZ_Circuit(inputline);
		return true;
	}

	if (issection("AI:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("AI", inputline);
		LoadFIZ_AI(inputline);
		return true;
	}

	return false;
}

// a section of the definition opening a table, kept in fizlines by its name; returns whether the line is one
bool physics::Vehicle::LoadFIZ_TableSection(std::string const &inputline, std::map<std::string, std::string, std::less<>> &fizlines)
{
	if (issection("MotorParamTable:", inputline))
	{
		startBPT = false;
		startMPT = true;
		LISTLINE = 0;
		fizlines.try_emplace("MotorParamTable", inputline);
		LoadFIZ_MotorParamTable(inputline);
		return true;
	}

	if (issection("MotorParamTable0:", inputline))
	{
		startBPT = false;
		startMPT0 = true;
		LISTLINE = 0;
		return true;
	}

	if (issection("RList:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("RList", inputline);
		startRLIST = true;
		LISTLINE = 0;
		LoadFIZ_RList(inputline);
		return true;
	}

	if (issection("UCList:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("UCList", inputline);
		startUCLIST = true;
		LISTLINE = 0;
		LoadFIZ_UCList(inputline);
		return true;
	}

	if (issection("DList:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("DList", inputline);
		startDLIST = true;
		LISTLINE = 0;
		LoadFIZ_DList(inputline);
		return true;
	}

	if (issection("DMList:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("DMList", inputline);
		startDIZELMOMENTUMLIST = true;
		LISTLINE = 0;
		return true;
	}

	if (issection("HTCList:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("HTCList", inputline);
		startHYDROTCLIST = true;
		LISTLINE = 0;
		return true;
	}

	if (issection("PmaxList:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("PmaxList", inputline);
		startPMAXLIST = true;
		LISTLINE = 0;
		return true;
	}

	if (issection("V2NList:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("V2NList", inputline);
		startDIZELV2NMAXLIST = true;
		LISTLINE = 0;
		return true;
	}

	if (issection("ffList:", inputline))
	{
		startBPT = false;
		startFFLIST = true;
		LISTLINE = 0;
		LoadFIZ_FFList(inputline);
		return true;
	}

	if (issection("ffBrakeList:", inputline))
	{
		startBPT = false;
		startFFEDLIST = true;
		LISTLINE = 0;
		LoadFIZ_FFEDList(inputline);
		return true;
	}

	if (issection("WWList:", inputline))
	{
		startBPT = false;
		startWWLIST = true;
		LISTLINE = 0;

		return true;
	}

	if (issection("WWListEmergency:", inputline))
	{
		startBPT = false;
		startWWLISTEMERGENCY = true;
		LISTLINE = 0;

		return true;
	}

	if (issection("DEGenUI:", inputline))
	{
		startBPT = false;
		startDEGENUI = true;
		LISTLINE = 0;
		return true;
	}

	if (issection("DEGenUIEmergency:", inputline))
	{
		startBPT = false;
		startDEGENUIEMERGENCY = true;
		LISTLINE = 0;
		return true;
	}

	if (issection("DieselFullLoad:", inputline))
	{
		startBPT = false;
		startDIESELFULLLOAD = true;
		LISTLINE = 0;
		return true;
	}

	if (issection("FieldRheostat:", inputline))
	{
		startBPT = false;
		startFIELDRHEOSTAT = true;
		LISTLINE = 0;
		// a section given again replaces the one before
		dieselCircuit.regulator.config.steps.clear();
		return true;
	}

	if (issection("LoadSchedule:", inputline))
	{
		startBPT = false;
		startLOADSCHEDULE = true;
		LISTLINE = 0;
		dieselCircuit.config.schedule.clear();
		return true;
	}

	if (auto const table{std::ranges::find_if(circuitTables, [&inputline](CircuitTableName const &Table) { return issection(Table.title, inputline); })}; table != circuitTables.end())
	{
		startBPT = false;
		openCircuitTable = table->table;
		LISTLINE = 0;
		openCircuitTableSection(table->table == CircuitTable::dieselPartLoad ? inputline : std::string{});
		return true;
	}

	if (issection("WiperList:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("WiperList", inputline);
		startWiperList = true;
		LISTLINE = 0;
		LoadFIZ_WiperList(inputline);

		return true;
	}

	if (issection("DimmerList:", inputline))
	{
		dimPositions.clear(); // uzywamy customowej listy
		startBPT = false;
		startDimmerList = true;
		fizlines.try_emplace("DimmerList", inputline);
		LoadFIZ_DimmerList(inputline);
		return true;
	}

	if (issection("LightsList:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("LightsList", inputline);
		startLIGHTSLIST = true;
		LISTLINE = 0;
		LoadFIZ_LightsList(inputline);
		return true;
	}

	if (issection("CompressorList:", inputline))
	{
		startBPT = false;
		fizlines.try_emplace("CompressorList", inputline);
		startCOMPRESSORLIST = true;
		LISTLINE = 0;
		LoadFIZ_CompressorList(inputline);
		return true;
	}
	return false;
}

// a row of the table being read
void physics::Vehicle::LoadFIZ_TableRow(std::string const &inputline)
{
	// ...and finally, table parsers.
	// NOTE: once table parsing is enabled it lasts until switched off, when another section is recognized
	if (true == startBPT)
	{
		readBPT(inputline);
		return;
	}
	if (true == startMPT)
	{
		readMPT(inputline);
		return;
	}
	if (true == startMPT0)
	{
		readMPT0(inputline);
		return;
	}
	if (true == startRLIST)
	{
		readRList(inputline);
		return;
	}
	if (true == startUCLIST)
	{
		readUCList(inputline);
		return;
	}
	if (true == startDLIST)
	{
		readDList(inputline);
		return;
	}
	if (true == startDIZELMOMENTUMLIST)
	{
		readDMList(inputline);
		return;
	}
	if (true == startDIZELV2NMAXLIST)
	{
		readV2NMAXList(inputline);
		return;
	}
	if (true == startHYDROTCLIST)
	{
		readHTCList(inputline);
		return;
	}
	if (true == startPMAXLIST)
	{
		readPmaxList(inputline);
		return;
	}
	if (true == startFFLIST)
	{
		readFFList(inputline);
		return;
	}
	if (true == startFFEDLIST)
	{
		readFFEDList(inputline);
		return;
	}
	if (true == startWWLIST)
	{
		readWWList(inputline);
		return;
	}
	if (true == startWWLISTEMERGENCY)
	{
		readWWListEmergency(inputline);
		return;
	}
	if (true == startDEGENUI)
	{
		readDEGenUI(inputline);
		return;
	}
	if (true == startDEGENUIEMERGENCY)
	{
		readDEGenUIEmergency(inputline);
		return;
	}
	if (true == startDIESELFULLLOAD)
	{
		readDieselFullLoad(inputline);
		return;
	}
	if (true == startFIELDRHEOSTAT)
	{
		readFieldRheostat(inputline);
		return;
	}
	if (true == startLOADSCHEDULE)
	{
		readLoadSchedule(inputline);
		return;
	}
	if (openCircuitTable != CircuitTable::none)
	{
		readCircuitTableRow(inputline);
		return;
	}
	if (true == startWiperList)
	{
		readWiperList(inputline);
		return;
	}
	if (true == startDimmerList)
	{
		readDimmerList(inputline);
	}
	if (true == startLIGHTSLIST)
	{
		readLightsList(inputline);
		return;
	}
	if (true == startCOMPRESSORLIST)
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
