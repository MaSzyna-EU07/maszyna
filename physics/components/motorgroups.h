/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the traction motors of a diesel-electric in groups of motors in series, the groups in parallel on the generator
// (MotorGroups:), as the three groups of two GDTM 533F of the ST43 (J. Gronowicz, H. Obremski, "Lokomotywy spalinowe
// serii ST43", ch. 9.2, fig. 9-1): motors 1+4, 2+5 and 3+6. the current of each group comes from its own balance: the
// voltage of the generator against the electromotive forces of its motors, each at the speed of its own wheelset, the drop
// on their circuits and the inductance of the group; the voltage from the generator carrying the groups together
// (compoundgenerator.h). each group has an overcurrent relay, which opens its contactor until the controller is back at 0,
// and a wheel-slip relay on the difference of the voltages of its motors.
// held by physics::DieselElectricCircuit as `groups`. as the parts of the main circuit (maincircuit.h): the definition in
// `config`, the state behind queries and operations

#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "physics/components/compoundgenerator.h"
#include "physics/components/seriesmotor.h"

namespace physics
{

class MotorGroups
{
  public:
	static constexpr std::size_t maxGroups{4};
	static constexpr std::size_t maxMotors{8};

	struct Config
	{
		int groups{0}; // Groups, in parallel on the generator; 0, the motors aren't grouped
		int inSeries{1}; // InSeries, the motors of a group
		// FieldShares: the share of the current the field of a motor keeps at each stage of shunting, from the full field on
		std::vector<double> fieldShares{1.0};
		double overcurrent{0.0}; // Overcurrent, of a group, its relay trips over [A]; 0, no relay
		double slipVoltage{0.0}; // SlipVoltage, half the difference of the voltages of a group's motors its relay picks up over [V]
	};
	Config config;

	// the least current of a group [A]: the generator takes next to none back
	static constexpr double leastCurrent{-50.0};
	// the most the current of a group is looked for up to [A]
	static constexpr double mostCurrent{8000.0};

	bool IsDefined() const { return config.groups > 0 && config.inSeries > 0 && Motors() <= maxMotors && static_cast<std::size_t>(config.groups) <= maxGroups; }
	std::size_t Motors() const { return static_cast<std::size_t>(config.groups) * static_cast<std::size_t>(config.inSeries); }
	// the wheelset of the motor at the place given of the group given: the groups take a motor of each bogie in turn
	std::size_t MotorOf(std::size_t const group, std::size_t const place) const { return group + place * static_cast<std::size_t>(config.groups); }
	// the share of the current the field keeps at the stage
	double FieldShare(int stage) const;
	int Stages() const { return static_cast<int>(config.fieldShares.size()) - 1; }

	// what a step goes by
	struct Inputs
	{
		// the angular speed of each motor [rad/s], in the direction it drives in, by its wheelset
		std::array<double, maxMotors> omega{};
		std::array<bool, maxGroups> closed{}; // the contactor of each group
		int stage{0}; // of the field shunting
		double generatorRpm{0.0};
		double ambient{20.0}; // the temperature of the cooling air [deg C]
		bool blowers{true}; // the blowers of the motors running
		double dt{0.0}; // [s]
	};
	// what feeds the groups: the voltage at its terminals by the current it gives them together. a main generator by its
	// windings (compoundgenerator.h) or an alternator with its rectifier (rectifiedalternator.h)
	class Source
	{
	  public:
		virtual ~Source() = default;
		// the voltage at the terminals [V] at the current [A]
		virtual double Voltage(double current) const = 0;
		// its slope by the current [V / A], not over 0
		virtual double Slope(double current) const = 0;
		// the voltage with nothing connected [V]
		virtual double OpenVoltage() const = 0;
	};
	struct Result
	{
		double current{0.0}; // of the generator [A]
		double voltage{0.0}; // of the generator [V]
		std::array<double, maxMotors> moments{}; // of each motor [N m], in the direction it drives in
	};
	// a step of the circuit, on the main generator at the revolutions of Inputs
	Result Update(Inputs const &in, CompoundGenerator const &mainGenerator, SeriesMotor const &tractionMotor);
	// a step of the circuit on the source given
	Result Update(Inputs const &in, Source const &source, SeriesMotor const &tractionMotor);

	// the current of a group [A]
	double Current(std::size_t const group) const { return currents[group]; }
	// the greatest current of a group [A]
	double GreatestCurrent() const;
	// the overcurrent relay of a group tripped, its contactor held open
	bool IsTripped(std::size_t const group) const { return tripped[group]; }
	bool IsAnyTripped() const;
	// the controller back at 0: the overcurrent relays drop out
	void ResetOvercurrent() { tripped.fill(false); }
	// a wheel-slip relay picked up
	bool IsSlipping() const { return slipping; }
	// half the difference of the voltages of the motors of a group [V]
	double SlipVoltage(std::size_t const group) const { return slipVoltages[group]; }

	// the state of the groups, for a snapshot
	struct State
	{
		std::array<double, maxGroups> currents{};
		std::array<double, maxMotors> temperatures{};
		std::array<bool, maxGroups> tripped{};
		double voltage{0.0};
	};
	State Save() const { return {currents, temperatures, tripped, lastVoltage}; }
	void Restore(State const &saved);

  private:
	std::array<double, maxGroups> currents{};
	std::array<double, maxMotors> temperatures{20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0};
	std::array<bool, maxGroups> tripped{};
	std::array<double, maxGroups> slipVoltages{};
	bool slipping{false};
	double lastVoltage{0.0}; // of the generator in the last step [V], where the next one looks for it first
};

} // namespace physics
