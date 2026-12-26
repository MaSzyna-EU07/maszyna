/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the traction motors of a diesel-electric in groups of motors in series, the groups in parallel on the main generator
// (MotorGroups:), as the three groups of two GDTM 533F of the ST43 (J. Gronowicz, H. Obremski, "Lokomotywy spalinowe serii
// ST43", ch. 9.2, fig. 9-1) or the two groups of two of the SP32. the current of each group comes from its own balance: the
// voltage of the generator against the electromotive forces of its motors, each at the speed of its own wheelset, the drop
// on their circuits and the inductance of the group; the voltage from the generator carrying the groups together, whatever
// the generator is (VoltageSource: a generator by its windings, an alternator with a rectifier). each group has an
// overcurrent relay, which opens its contactor until the controller is back at 0, and a wheel-slip relay on the difference
// of the voltages of its motors. the two groups of the SM41 have their fields ahead of their armatures instead, with a
// bridge between them where its wheel-slip relay is (FieldShuntRes, BridgeRes).
// held by the circuit of each model (groupedcircuit.h) as `groups`. as the parts of the main circuit (maincircuit.h): the
// definition in `config`, the state behind queries and operations

#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "physics/components/seriesmotor.h"

namespace physics
{

// what the groups of motors are on at a step: the voltage it gives at the current they take together
class VoltageSource
{
  public:
	virtual ~VoltageSource() = default;
	// the voltage at the current [V], the current in [A]
	virtual double Voltage(double current) const = 0;
	// its slope by the current [ohm]
	virtual double Slope(double current) const = 0;
	// the voltage with nothing on it [V]
	virtual double OpenVoltage() const = 0;
};

class SeriesMotorGroups
{
  public:
	static constexpr std::size_t maxGroups{4};
	static constexpr std::size_t maxMotors{8};
	// the stages of field shunting FieldShare may give
	static constexpr std::size_t maxStages{4};

	struct Config
	{
		int groups{0}; // Groups, in parallel on the generator; 0, the motors aren't grouped
		int inSeries{1}; // InSeries, the motors of a group
		// FieldShares: the share of the current the field of a motor keeps at each stage of shunting, from the full field on
		std::vector<double> fieldShares{1.0};
		double overcurrent{0.0}; // Overcurrent, of a group, its relay trips over [A]; 0, no relay
		double slipVoltage{0.0}; // SlipVoltage, half the difference of the voltages of a group's motors its relay picks up over [V]

		// the groups of a locomotive whose every group has its fields ahead of its armatures, as the two of the SM41
		// (S. Bolewski, "Lokomotywy spalinowe serii SM40 i SM41", WKiL 1968; fig. of the main circuit): a group is a bogie,
		// the fields of its motors in series are shunted together by one resistor, and a bridge joins the points between
		// the fields and the armatures of the two groups. a bogie slipping raises the voltage of its armatures and drives a
		// current through the bridge, where the coil of the wheel-slip relay is
		bool byBogie{false}; // ByBogie: a group takes the motors next to each other, not one of each bogie in turn
		double fieldShuntResistance{0.0}; // FieldShuntRes, across the fields of a group at its stage of shunting [ohm]; 0, FieldShares
		double leadResistance{0.0}; // LeadRes, of the cables, contactors and reverser of a group [ohm]
		double bridgeResistance{0.0}; // BridgeRes, of the bridge with the coil of the wheel-slip relay [ohm]; 0, no bridge
		double bridgeCurrent{0.0}; // BridgeCurrent, of the bridge, its relay picks up over [A]; 0, no relay
		double bridgeDelay{0.3}; // BridgeDelay, of that relay [s]
		// BlowersSpeed: the blowers of the motors are driven by the engine, at these revolutions of it they cool as at the
		// continuous rating [rpm]; 0, they have their own drive
		double blowersSpeed{0.0};
	};
	Config config;

	// the least current of a group [A]: the generator takes next to none back
	static constexpr double leastCurrent{-50.0};
	// the most the current of a group is looked for up to [A]
	static constexpr double mostCurrent{8000.0};

	bool IsDefined() const { return config.groups > 0 && config.inSeries > 0 && Motors() <= maxMotors && static_cast<std::size_t>(config.groups) <= maxGroups; }
	std::size_t Motors() const { return static_cast<std::size_t>(config.groups) * static_cast<std::size_t>(config.inSeries); }
	// the wheelset of the motor at the place given of the group given: the groups take a motor of each bogie in turn
	std::size_t MotorOf(std::size_t const group, std::size_t const place) const
	{
		return config.byBogie ? group * static_cast<std::size_t>(config.inSeries) + place : group + place * static_cast<std::size_t>(config.groups);
	}
	// the fields of a group ahead of its armatures, with a resistor shunting them or a bridge between the groups
	bool HasFieldsAhead() const { return config.fieldShuntResistance > 0.0 || config.bridgeResistance > 0.0; }
	// the share of the current the field keeps at the stage
	double FieldShare(int stage) const;
	int Stages() const { return HasFieldsAhead() ? 1 : static_cast<int>(config.fieldShares.size()) - 1; }

	// what a step goes by
	struct Inputs
	{
		// the angular speed of each motor [rad/s], in the direction it drives in, by its wheelset
		std::array<double, maxMotors> omega{};
		std::array<bool, maxGroups> closed{}; // the contactor of each group
		int stage{0}; // of the field shunting
		double ambient{20.0}; // the temperature of the cooling air [deg C]
		bool blowers{true}; // the blowers of the motors running
		double dt{0.0}; // [s]
		// with the fields ahead of the armatures: the shunting contactor of each group closed, the bridge in (no group
		// taken out by the disconnector), how well the motors are cooled of their continuous rating
		std::array<bool, maxGroups> shunted{};
		bool bridgeIn{true};
		double cooling{1.0};
	};
	struct Result
	{
		double current{0.0}; // of the generator [A]
		double voltage{0.0}; // of the generator [V]
		std::array<double, maxMotors> moments{}; // of each motor [N m], in the direction it drives in
	};
	// a step of the circuit
	Result Update(Inputs const &in, VoltageSource const &source, SeriesMotor const &tractionMotor);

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
	// the current of the bridge between the groups [A], from the first group to the second
	double BridgeCurrent() const { return bridgeCurrent; }
	// the current of the armatures of a group [A], that of its fields less what the bridge takes
	double ArmatureCurrent(std::size_t const group) const { return armatureCurrents[group]; }
	// the share of the current the fields of a group keep now
	double GroupFieldShare(std::size_t const group) const { return groupFieldShares[group]; }
	// the temperature of the armature and of the field of a motor [deg C]
	double ArmatureTemperature(std::size_t const motor) const { return temperatures[motor]; }
	double FieldTemperature(std::size_t const motor) const { return HasFieldsAhead() ? fieldTemperatures[motor] : temperatures[motor]; }

	// the state of the groups, for a snapshot
	struct State
	{
		std::array<double, maxGroups> currents{};
		std::array<double, maxMotors> temperatures{};
		std::array<bool, maxGroups> tripped{};
		double voltage{0.0};
		std::array<double, maxMotors> fieldTemperatures{};
		double bridgeCurrent{0.0};
		double bridgeTimer{0.0};
	};
	State Save() const { return {currents, temperatures, tripped, lastVoltage, fieldTemperatures, bridgeCurrent, bridgeTimer}; }
	void Restore(State const &saved);

  private:
	// a step with the fields of each group ahead of its armatures
	Result updateFieldsAhead(Inputs const &in, VoltageSource const &source, SeriesMotor const &tractionMotor);
	// the sums over the motors of a group of what its balance needs: their resistances and speeds
	void sumGroupMotors(std::size_t group, Inputs const &in, SeriesMotor const &tractionMotor, double fieldShare, double &resistance, double &omega) const;
	// what a step does to a group and its motors once the currents are found: the moments and temperatures, the relays
	void settleGroup(std::size_t group, double current, double fieldShare, Inputs const &in, SeriesMotor const &tractionMotor, Result &result);

	std::array<double, maxMotors> fieldTemperatures{20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0};
	std::array<double, maxGroups> armatureCurrents{};
	std::array<double, maxGroups> groupFieldShares{1.0, 1.0, 1.0, 1.0};
	double bridgeCurrent{0.0};
	double bridgeTimer{0.0}; // since the current of the bridge went over BridgeCurrent [s]
	std::array<double, maxGroups> currents{};
	std::array<double, maxMotors> temperatures{20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0};
	std::array<bool, maxGroups> tripped{};
	std::array<double, maxGroups> slipVoltages{};
	bool slipping{false};
	double lastVoltage{0.0}; // of the generator in the last step [V], where the next one looks for it first
};

} // namespace physics
