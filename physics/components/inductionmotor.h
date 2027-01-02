/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the drive of asynchronous motors fed by inverters (ElectricInductionMotor): its definition from the .fiz and its state

#pragma once

#include <algorithm>
#include <array>
#include <limits>
#include <map>
#include <string_view>
#include <utility>
#include <vector>

#include "physics/components/drivecurve.h"

// an inverter of the drive
struct Inverter
{
	double Freal = 0.0;
	double Request = 0.0;
	bool IsActive = true;
	bool Activate = true;
	bool Error = false;
	bool Failure_Drive = false;
	bool Failure_Const = false;
};

// the motor itself (the s_ entries of eimc before)
struct InductionMotorWinding
{
	double currentPerSlip = 0.0; // dfic: the torque current per hertz of slip, at full flux
	double maxSlipFrequency = 0.0; // dfmax: the most slip the drive allows [Hz]
	double polePairs = 0.0; // p: the pairs of poles
	double voltsPerHertz = 0.0; // cfu: the voltage per hertz of full flux
	double torquePerCurrent = 0.0; // cim: the torque per unit of flux and torque current
	double fieldCurrentRatio = 0.0; // icif: the field current per unit of torque current
};

// the inverter feeding the motors (the f_ entries of eimc before)
struct InductionMotorConverter
{
	double maxLinkVoltage = 0.0; // Uzmax: the most voltage the inverter gives the motors in traction [V]
	double brakingLinkVoltage = 0.0; // Uzh: the same in electrodynamic braking [V]
	double voltageDrop = 0.0; // DU: the voltage lost in the inverter [V]
	double noLoadCurrent = 0.0; // I0: the current the drive draws with no load [A]
	double voltsPerHertz = 0.0; // fcfu: the voltage per hertz the inverter gives in traction
	double brakingVoltsPerHertz = 0.0; // fcfuH: the same in electrodynamic braking, fcfu without it
};

// what the electrodynamic brake does with some of the inverters out (EDInverterLoss of the .fiz)
enum class InverterLossBraking
{
	cutOff, // Off, the default: one inverter out takes the electrodynamic brake off the whole vehicle
	proportional, // Proportional: the inverters still working brake, each with its share of the force and of the power
};

// what the drive gives in traction (the p_ entries of eimc before)
struct InductionMotorTraction
{
	double startingForce = 0.0; // F0: the force at a standstill [kN]
	double riseTime = 0.0; // ForceRiseTime: from none to all of the force demanded [s]; 0: the built-in rate, about 1 s
	double fallTime = 0.0; // ForceFallTime: from all of the force to none [s]; 0: the built-in rate, about 1 s
	double forceDropPerSpeed = 0.0; // a1: how much of the starting force each km/h takes away [kN/(km/h)]
	double maxPower = 0.0; // Pmax: the most power [kW]; follows the table of the most power by the speed, where there is one
	// how long all of the force takes to change from its present share to the one demanded [s]; 0: at the built-in rate, as the
	// force of the electrodynamic brake (a share under 0) always is let go
	double ChangeTime(double const Share, double const Demand) const
	{
		if (Share < 0.0)
		{
			return 0.0;
		}
		return Demand < Share ? fallTime : riseTime;
	}
	double trainMaxPower = 0.0; // TrainPmax: the most power the whole train of units coupled in multiple takes from the line [kW]; 0: no limit
	DriveCurve powerByVoltage; // PvsU: the share of maxPower, from 0 to 1, by the voltage of the line [V]; none, all of it at any voltage
	double maxCurrent = 0.0; // Imax: the most current of the motors [A]
	double systemMaxPower = std::numeric_limits<double>::max(); // the most power on the supply system, which the table of the most power doesn't go over [kW]
};

// the limit of the current from the line the driver sets, LineCurrentLimit of the .fiz; the setting is the state
class LineCurrentLimiter
{
  public:
	double highest = 0.0; // LineCurrentLimit: the highest setting [A]; 0: the vehicle has none to set
	double lowest = 0.0; // LineCurrentLimitMin: the lowest setting [A]
	double reserve = 0.0; // LineCurrentReserve: what of the setting the auxiliaries take, over the current of the drive with no load (I0) [A]

	double Setting() const { return setting; } // [A]; 0: no limit
	bool Fitted() const { return highest > 0.0; }
	// 0 takes the limit off, anything else goes to the nearest setting there is
	void Set(double const current) { setting = current > 0.0 ? std::clamp(current, lowest, highest) : 0.0; }
	// what of the current the drive may take, of the most it can
	double DriveCurrent(double const most) const { return setting > 0.0 ? std::clamp(setting - reserve, 0.0, most) : most; }

  private:
	double setting = 0.0;
};

// the most force of the electrodynamic brake by the setting of the brake delays, the section EimEDLevel: [kN]; 0: the most
// the brake has (Fh)
struct ElectrodynamicBrakeLevels
{
	double goods = 0.0; // G
	double passenger = 0.0; // P
	double rapid = 0.0; // R

	bool Defined() const { return goods > 0.0 || passenger > 0.0 || rapid > 0.0; }
};

// the electrodynamic brake of the drive (the p_ entries of eimc before)
struct InductionMotorBraking
{
	double maxForce = 0.0; // Fh: the most braking force [kN]
	double maxPower = 0.0; // Ph: the most braking power [kW]
	InverterLossBraking inverterLoss = InverterLossBraking::cutOff; // EDInverterLoss
	DriveCurve forceBySpeed; // EDFList: the most braking force [kN] by the speed [km/h], within maxForce and maxPower; none, just the two
	double driverLimit = 0.0; // EDLimitPN: the most braking force of the vehicle with the limit the driver switches on [kN]; 0: no such switch
	double emergencyPressure = 0.0; // EDEmergencyOff: under this pressure of the brake pipe the braking is an emergency one, by the air alone [bar]; 0: the electrodynamic brake works in it too
	double offSpeed = 0.0; // Vh0: below this speed the electrodynamic brake gives nothing [km/h]
	double fullSpeed = 0.0; // Vh1: above this speed the electrodynamic brake gives all it can; between the two it fades [km/h]
	double cylinderPressureGain = 0.0; // abed: the share of the brake cylinder pressure the electrodynamic brake takes; 0: the air brake cuts it off
	double resistorMaxPower = -1.0; // PhRes: the most braking power at the wheels with all of it going to the braking resistors [kW]; 0: there are none; negative (without the key): not limited apart from Ph
	bool recuperationOff = false; // RecupOff: nothing goes back to the line
	double recuperationMaxVoltage = 0.0; // RecupVMax: from this voltage up the line takes no more energy back [V]; 0 (without the key): from MaxVoltage of the pantographs
	bool losses = false; // EDLosses: Fh and Ph are on the wheels, and the losses of the gear (TransEff), the motors and the converter come off what goes back to the line
	double maxEpDeceleration = 1.5; // edep: the most the electro-pneumatic brake of a vehicle decelerates its mass before the force goes elsewhere [m/s2]

	ElectrodynamicBrakeLevels levels;

	// whether the definition says where the braking energy goes
	bool DefinesEnergyShare() const { return resistorMaxPower >= 0.0 || recuperationOff || recuperationMaxVoltage > 0.0; }
};

// the values of the model of the drive in the step (eimv before)
struct InductionMotorState
{
	// the forces [kN]
	double absoluteMaxForce = 0.0; // FMAXMAX: the most force the motors can give at the present speed and voltage
	double maxForce = 0.0; // Fmax: the force at the present setting
	double fullForce = 0.0; // Fful: the force at a full setting
	double force = 0.0; // Fr: the force the motors give
	double forceDemand = 0.0; // Fzad: the share of the force asked of the drive, negative in braking
	// the frequencies
	double slipShare = 0.0; // ks: the force against the most there is, the share of the most slip
	double slipFrequency = 0.0; // df [Hz]
	double supplyFrequency = 0.0; // fp: the frequency the inverter gives the motors [Hz]
	double criticalFrequency = 0.0; // fkr: above this frequency the flux weakens [Hz]
	// the motors
	double linkVoltage = 0.0; // Uzsmax: the most voltage the inverter can give now [V]
	double voltage = 0.0; // U: the voltage of the motors [V]
	double flux = 0.0; // pole: the flux against the full one
	double torqueCurrent = 0.0; // Ic
	double fieldCurrent = 0.0; // If
	double torque = 0.0; // M: of a motor
	double lineCurrent = 0.0; // Ipoj: the current of the vehicle from the line [A]
	double currentLimit = 0.0; // Imax: never set; shown in the debug panel
	// the powers [kW]
	double powerLimit = 0.0; // Pmax: the most power now, of traction or of braking
	double mechanicalPower = 0.0; // Pm
	double electricalPower = 0.0; // Pe
	double efficiency = 0.0; // eta
};

struct InductionMotor
{
	using Listing = std::array<std::pair<std::string_view, double>, 21>;

	// the definition
	InductionMotorWinding motor;
	InductionMotorConverter converter;
	InductionMotorTraction traction;
	InductionMotorBraking braking;
	std::map<double, double> maxPowerTable; /*maximum power by the speed*/
	int inverterCount = 0; // number of inverters
	double inverterRatio = 0.0;
	int inverterControlCouplings = 4; // the couplings needed to control the inverters, the number of InvCtrCplFlag of the .fiz
	bool logForce = false; // EIMCLogForce
	LineCurrentLimiter lineCurrentLimiter;

	// the state
	InductionMotorState state;
	bool brakingLimited{false}; // the driver has switched the limit of the electrodynamic brake on (EDLimitPN)
	double supplyVoltage{0.0}; // the voltage of the line PvsU: goes by, smoothed [V]; kept only with the table
	double forceShare = 0; /*share of the available traction/braking force in use*/
	double inverterFrequency{0.0}; // current frequency of power inverters
	std::vector<Inverter> inverters; // all inverters

	// the share of the electrodynamic brake the working inverters give: all of it with every one of them, and with some out
	// theirs, or none, by the vehicle (EDInverterLoss)
	double BrakingShare() const
	{
		return inverterRatio == 1.0 || braking.inverterLoss == InverterLossBraking::proportional ? inverterRatio : 0.0;
	}

	// the voltage PvsU: goes by follows that of the line, of either sign [V]: the force draws the voltage down, so a drive
	// answering each step to the one before would swing on a weak supply
	void FollowSupply(double const LineVoltage, double const dt)
	{
		auto constexpr timeconstant{0.5}; // [s], of the numerical model, not of a vehicle
		if (traction.powerByVoltage.IsDefined())
		{
			supplyVoltage += (std::abs(LineVoltage) - supplyVoltage) * std::min(1.0, dt / timeconstant);
		}
	}
	// the most power of the traction with the voltage of the line, of either sign [V], before the limit of the current [kW]
	double TractionPower(double const LineVoltage) const
	{
		return traction.powerByVoltage.IsDefined() ? traction.maxPower * traction.powerByVoltage.At(std::abs(LineVoltage)) : traction.maxPower;
	}

	// whether the electrodynamic brake is taken off by an emergency braking, with the pressure of the brake pipe [bar]
	bool BrakingOffInEmergency(double const PipePressure) const { return braking.emergencyPressure > 0.0 && PipePressure < braking.emergencyPressure; }

	// whether the driver's limit of the electrodynamic brake holds now (EDLimitPN)
	bool DriverLimitOn() const { return brakingLimited && braking.driverLimit > 0.0; }
	// the share of the air the force of the electrodynamic brake [kN] takes the place of with the driver's limit on: all of
	// it at the limit, which is all the braking the driver wants then
	double DriverLimitShare(double const Force) const { return std::clamp(Force / braking.driverLimit, 0.0, 1.0); }

	// what the options of the vehicle take off the forces of its braking (state.fullForce, maxForce and force) at the speed
	// [km/h]: the curve (EDFList), the driver's limit (EDLimitPN) and the inverters out (EDInverterLoss). a vehicle with none
	// of them keeps the forces it has
	void ApplyBrakingOptions(double const Speed)
	{
		if (braking.forceBySpeed.IsDefined())
		{
			capBraking(braking.forceBySpeed.At(Speed));
		}
		// the limit is of the whole vehicle, so fewer inverters may give more each
		if (DriverLimitOn() && inverterRatio > 0.0)
		{
			capBraking(braking.driverLimit / inverterRatio);
		}
		// state.force stays the one of all the motors, the drive takes the working ones of it
		if (braking.inverterLoss == InverterLossBraking::proportional && inverterRatio < 1.0)
		{
			state.fullForce *= inverterRatio;
			state.maxForce *= inverterRatio;
		}
	}
	// the driver switches the limit over, on a vehicle which has it
	void ToggleBrakingLimit() { brakingLimited = braking.driverLimit > 0.0 && false == brakingLimited; }

	// the definition and the state with their labels, for the debug panel
	Listing ConfigListing() const
	{
		return {{{"dfic: ", motor.currentPerSlip},
		         {"dfmax:", motor.maxSlipFrequency},
		         {"p:    ", motor.polePairs},
		         {"scfu: ", motor.voltsPerHertz},
		         {"cim:  ", motor.torquePerCurrent},
		         {"icif: ", motor.fieldCurrentRatio},
		         {"Uzmax:", converter.maxLinkVoltage},
		         {"Uzh:  ", converter.brakingLinkVoltage},
		         {"DU:   ", converter.voltageDrop},
		         {"I0:   ", converter.noLoadCurrent},
		         {"fcfu: ", converter.voltsPerHertz},
		         {"F0:   ", traction.startingForce},
		         {"a1:   ", traction.forceDropPerSpeed},
		         {"Pmax: ", traction.maxPower},
		         {"Fh:   ", braking.maxForce},
		         {"Ph:   ", braking.maxPower},
		         {"Vh0:  ", braking.offSpeed},
		         {"Vh1:  ", braking.fullSpeed},
		         {"Imax: ", traction.maxCurrent},
		         {"abed: ", braking.cylinderPressureGain},
		         {"eped: ", braking.maxEpDeceleration}}};
	}
	Listing StateListing() const
	{
		return {{{"Fkrt:", state.absoluteMaxForce},
		         {"Fmax:", state.maxForce},
		         {"ks:  ", state.slipShare},
		         {"df:  ", state.slipFrequency},
		         {"fp:  ", state.supplyFrequency},
		         {"Us:  ", state.voltage},
		         {"pole:", state.flux},
		         {"Ic:  ", state.torqueCurrent},
		         {"If:  ", state.fieldCurrent},
		         {"M:   ", state.torque},
		         {"Fr:  ", state.force},
		         {"Ipoj:", state.lineCurrent},
		         {"Pm:  ", state.mechanicalPower},
		         {"Pe:  ", state.electricalPower},
		         {"eta: ", state.efficiency},
		         {"fkr: ", state.criticalFrequency},
		         {"Uzsm:", state.linkVoltage},
		         {"Pmax:", state.powerLimit},
		         {"Fzad:", state.forceDemand},
		         {"Imax:", state.currentLimit},
		         {"Fful:", state.fullForce}}};
	}

  private:
	// the forces of the braking within the most [kN]
	void capBraking(double const Most)
	{
		state.fullForce = std::min(state.fullForce, Most);
		state.maxForce = std::clamp(state.maxForce, -Most, Most);
		state.force = std::clamp(state.force, -Most, Most);
	}
};
