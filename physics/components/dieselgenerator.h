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
	double motorOmega{0.0}; // the angular speed of the motors [rad/s], not negative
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
		double motorCircuitRes{0.0}; // MotorCircuitRes, one motor's circuit [ohm]; 0, WindingRes times the motors
		double windingRes{0.0}; // WindingRes, which a diesel-electric reads for nothing else
		double excitationTime{0.0}; // GenExcitationTime [s]; 0, the excitation follows at once
		double loadRegulatorTime{0.0}; // LoadRegulatorTime, of the whole range of the rheostat [s]; 0, no regulator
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
	// the most the speed of the engine raises the voltage over that of the table: the whole range of the revolutions of
	// the SM31, 1000 to 496 rpm, as the engine slows down after the controller is notched down
	static constexpr double maxSpeedRatio{2.0};

	// a point of the definition, kept in the order of the current
	void AddPoint(int Position, dieselelectric::GeneratorPoint Point);
	// whether the definition has the characteristic: then it sets the current at every position, none where it has no points
	bool HasTables() const;
	// the resistance of the circuit of one motor [ohm]
	double MotorResistance(int const Motors) const { return config.motorCircuitRes > 0.0 ? config.motorCircuitRes : config.windingRes * Motors; }

	// what a step of the generator goes by
	struct Inputs
	{
		int position{0}; // of the controller
		bool circuitClosed{false}; // the line contactors closed: the motors on the generator
		double engineSpeedRatio{0.0}; // the revolutions of the engine to those of the position
		bool excited{false}; // the excitation switched on: the line contactors closed, no stage of shunting coming
		bool atSetSpeed{false}; // the engine near the revolutions of the position
		// how far the engine is under its set revolutions [rpm], by the governor of DieselTorqueModel; 0 without it
		double speedShortfall{0.0};
		double setPower{0.0}; // the load of the engine the regulator holds at the position [kW], at least the most of its table
		dieselelectric::MotorCurve motor{};
		int motors{1};
		double motorResistance{0.0}; // of the circuit of one motor [ohm]
		double efficiency{1.0};
		double motorOmega{0.0}; // [rad/s], not negative
		double dt{0.0}; // [s]
	};
	// a step: the current, the voltage and the moment of a motor
	dieselelectric::BalanceResult Update(Inputs const &In);

	// the excitation, 0..1 of that of the table
	double Excitation() const { return excitation; }
	// the rheostat of the load regulator, 0..1 of the excitation of the table
	double LoadRegulator() const { return loadRegulator; }

  private:
	void updateExcitation(bool Excited, double Dt);
	void updateLoadRegulator(Inputs const &In, Table const &Points, double Power);

	double excitation{0.0};
	double loadRegulator{1.0};
	double filteredPower{0.0}; // the load the pilot of the regulator sees [kW]
};

} // namespace physics
