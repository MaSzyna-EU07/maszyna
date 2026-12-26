/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main generator of a diesel-electric by its characteristic U(I) for each position of the controller (DEGenUI:), the
// generator in the steady state, the load regulator settled and the engine at the revolutions of the position. the current
// comes from the balance of the circuit: the voltage of the generator against the electromotive force of the series motors
// and the drop on their circuits; the force follows from the current. the excitation of the generator lags behind its
// exciter (GenExcitationTime), the load regulator moves its rheostat at a limited speed (LoadRegulatorTime), as the
// Woodward PGEV of the SM31 (S. Węclewski, "Lokomotywy spalinowe serii SM31", ch. 3.4, 3.10.12).
// held by physics::Vehicle as dieselGenerator. as the parts of the main circuit (maincircuit.h): the definition in
// `config`, the state behind queries and operations

#pragma once

#include <array>
#include <cstddef>
#include <span>
#include <vector>

#include "physics/components/seriesmotor.h"

namespace physics
{

namespace dieselelectric
{

// a point of the characteristic of the generator
struct GeneratorPoint
{
	double current{0.0}; // [A], all the motors together
	double voltage{0.0}; // [V], at the terminals
};

// the moment of a traction motor by its current, a row of MotorParamTable
struct MotorCurve
{
	double mfi{0.0};
	double mIsat{0.0};
	double fi{0.0};
	double Isat{0.0};
};

// what the balance of the circuit goes by
struct BalanceInput
{
	std::span<GeneratorPoint const> table; // of the position, sorted by the current, the first one at 0 A
	double voltageScale{1.0}; // of the voltage of the table: the speed of the engine, the excitation, the load regulator
	MotorCurve motor{};
	int motors{1};
	double motorResistance{0.0}; // of the circuit of one motor [ohm]
	double brushDrop{2.0}; // [V]
	double efficiency{1.0}; // of the transmission, which the moments of MotorParamTable include
	double motorOmega{0.0}; // the angular speed of the motors [rad/s], negative when they turn against the direction they drive in
	// the motor by its magnetisation curve, losses and resistance (DEMotor:), in place of the curve of MotorParamTable and of
	// motorResistance and brushDrop; none, those
	SeriesMotor const *seriesMotor{nullptr};
	double fieldShare{1.0}; // of the current in the field of seriesMotor, by the stage of shunting
};

struct BalanceResult
{
	double current{0.0}; // [A], all the motors together
	double voltage{0.0}; // of the generator [V]
	double motorMoment{0.0}; // of one motor [N m]
};

// the moment of one motor [N m] by its current [A]: the inverse of physics::Vehicle::dieselelectric_motor_current()
double MotorMoment(MotorCurve const &Motor, double Current);
// the voltage of the characteristic at the current, linear between its points and held past its ends
double TableVoltage(std::span<GeneratorPoint const> Table, double Current);
// the current at which the voltage of the generator meets the electromotive force of the motors and the drop on their
// circuits, at most the current of the last point of the table; none when the motors give more than the generator
BalanceResult BalanceCurrent(BalanceInput const &Input);

} // namespace dieselelectric

class DieselGenerator
{
  public:
	using Table = std::vector<dieselelectric::GeneratorPoint>;
	static constexpr std::size_t positions{33}; // as DElist

	struct Config
	{
		std::array<Table, positions> tables; // DEGenUI: by the position of the controller
		// DEGenUIEmergency: by the position of the controller running on part of the motors (EmergencyMotors); empty, the
		// generator takes the tables of DEGenUI then
		std::array<Table, positions> emergencyTables;
		// DEGenUIShunt: by the position of the controller with the field of the motors shunted (ScndCtrlPos over 0), for a
		// generator whose excitation the shunting contactors raise, as the auxiliary contact SB4 of the SM42 shorting a part of
		// the resistor of its shunt winding (S. Bolewski, E. Kowalczyk, "Lokomotywy spalinowe serii SM42", p. 39-40); empty,
		// the generator takes the tables of DEGenUI then. running on part of the motors has no shunting, so no table of it
		std::array<Table, positions> shuntTables;
		double motorCircuitRes{0.0}; // MotorCircuitRes, one motor's circuit [ohm]; 0, WindingRes times the motors
		double windingRes{0.0}; // WindingRes, which a diesel-electric reads for nothing else
		double excitationTime{0.0}; // GenExcitationTime, of the exciter [s]; 0, the excitation follows at once
		// GenFieldTime, of the field of the generator itself, after the exciter [s]; 0, it follows the exciter at once
		double fieldTime{0.0};
		double loadRegulatorTime{0.0}; // LoadRegulatorTime, of the whole range of the rheostat [s]; 0, no regulator
		// DEMotor: the traction motor of the balance by its magnetisation curve (seriesmotor.h), with the keys of
		// TractionMotor:, in place of MotorParamTable; its resistance at ResistanceTemp, its windings not heating. the
		// shares of the current its field keeps at the stages of shunting, FieldShare1 to FieldShare4 of DEMotor:, the full
		// field first
		SeriesMotor motor;
		std::vector<double> fieldShares{1.0};
	};
	Config config;

	// how fast the pilot of the load regulator follows the load of the engine [s]
	static constexpr double loadFilterTime{1.5};
	// the error of the load the regulator doesn't move for, and the errors it moves at its full speed for, of the set load:
	// taking the excitation down from an overload at once, raising it back the slower the nearer the load is to the set
	static constexpr double loadDeadBand{0.02};
	static constexpr double loadFullError{0.25};
	static constexpr double loadFullShortfall{1.0};
	// how far under its set speed the engine may be for the regulator to raise the excitation [rpm]
	static constexpr double raiseSpeedBand{20.0};
	// the overload of the engine: the engine this far under its set speed, its rack at the stop, makes the pilot take the
	// excitation down [rpm], at the full speed of the regulator once it is overloadFullShortfall more under it
	static constexpr double overloadSpeedBand{15.0};
	static constexpr double overloadFullShortfall{40.0};
	// the most the speed of the engine to that of the position counts for: the whole range of the revolutions of the
	// SM31, 1000 to 496 rpm, as the engine slows down after the controller is notched down. the voltage goes with its
	// square: the exciter is driven by the engine too
	static constexpr double maxSpeedRatio{2.0};

	// a point of the definition, kept in the order of the current: of DEGenUI, or of DEGenUIEmergency
	void AddPoint(int Position, dieselelectric::GeneratorPoint Point);
	void AddEmergencyPoint(int Position, dieselelectric::GeneratorPoint Point);
	void AddShuntPoint(int Position, dieselelectric::GeneratorPoint Point);
	// whether the definition has the characteristic: then it sets the current at every position, none where it has no points
	bool HasTables() const;
	// whether it has the characteristic for running on part of the motors
	bool HasEmergencyTables() const;
	// whether it has the characteristic for the field of the motors shunted
	bool HasShuntTables() const;
	// whether DEMotor: defines the traction motor of the balance
	bool HasMotor() const { return config.motor.IsDefined(); }
	// the share of the current in the field of DEMotor: at the stage of shunting; past its last share, that one
	double FieldShare(int Stage) const;
	// the resistance of the circuit of one motor [ohm]
	double MotorResistance(int const Motors) const { return config.motorCircuitRes > 0.0 ? config.motorCircuitRes : config.windingRes * Motors; }

	// what a step of the generator goes by
	struct Inputs
	{
		int position{0}; // of the controller
		bool circuitClosed{false}; // the line contactors closed: the motors on the generator
		double engineSpeedRatio{0.0}; // the revolutions of the engine to those of the position
		bool excited{false}; // the excitation switched on: the line contactors closed, nothing taking it away
		// a stage of shunting waiting to go up (RelayType=3): the coil RW drives the rheostat of the load regulator towards
		// the least excitation at its full speed meanwhile
		bool towardsMinimum{false};
		bool emergency{false}; // running on part of the motors: the tables of DEGenUIEmergency, where it has them
		bool shunted{false}; // the field of the motors shunted: the tables of DEGenUIShunt, where it has them
		double fieldShare{1.0}; // of the current in the field of the motor of DEMotor:, by the stage of shunting
		bool atSetSpeed{false}; // the engine near the revolutions of the position
		// how far the engine is under its set revolutions [rpm], by the governor of DieselTorqueModel; 0 without it
		double speedShortfall{0.0};
		double setPower{0.0}; // the load of the engine the regulator holds at the position [kW], at least the most of its table
		dieselelectric::MotorCurve motor{};
		int motors{1};
		double motorResistance{0.0}; // of the circuit of one motor [ohm]
		double efficiency{1.0};
		double motorOmega{0.0}; // [rad/s], negative when the motors turn against the direction they drive in
		double dt{0.0}; // [s]
	};
	// a step: the current, the voltage and the moment of a motor
	dieselelectric::BalanceResult Update(Inputs const &In);

	// the excitation of the exciter, 0..1 of that of the table
	double Excitation() const { return excitation; }
	// the field of the generator, of that of the table at the revolutions of the position
	double Field() const { return field; }
	// the rheostat of the load regulator, 0..1 of the excitation of the table
	double LoadRegulator() const { return loadRegulator; }

	// the state of the generator, for a snapshot
	struct State
	{
		double excitation{0.0};
		double field{0.0};
		double loadRegulator{1.0};
		double filteredPower{0.0};
		int position{-1};
		double current{0.0};
		bool emergency{false};
		bool shunted{false};
	};
	State Save() const { return {excitation, field, loadRegulator, filteredPower, lastPosition, lastCurrent, lastEmergency, lastShunted}; }
	void Restore(State const &Saved);

  private:
	void updateExcitation(bool Excited, double Dt);
	// the field of the generator after the exciter, with its own time constant; the table of a new position taken at the
	// voltage the field gave with that of the old one, so that the voltage doesn't jump with the position
	void updateField(Inputs const &In, Table const &Points, double SpeedRatio);
	// the table of the position: of DEGenUIEmergency running on part of the motors, of DEGenUIShunt with the field shunted,
	// where it has them
	Table const &tableOf(int Position, bool Emergency, bool Shunted) const;
	void updateLoadRegulator(Inputs const &In, Table const &Points, double Power);

	double excitation{0.0};
	double field{0.0};
	double loadRegulator{1.0};
	double filteredPower{0.0}; // the load the pilot of the regulator sees [kW]
	int lastPosition{-1}; // the position of the table of the last step
	double lastCurrent{0.0}; // [A]
	bool lastEmergency{false}; // the table of the last step one of DEGenUIEmergency
	bool lastShunted{false}; // the table of the last step one of DEGenUIShunt
};

} // namespace physics
