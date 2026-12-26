/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the rheostatic brake of the SP32 (RheostaticBrake:) ("Obsluga i utrzymanie lokomotywy spalinowej serii SP32", vol. 1A,
// p. 101 and 139): the contactors c9, c10 put the armatures of each group of traction motors on a resistor of its own,
// the fields of all the motors are joined in series and fed by the alternator through the contactor c8, so the motors
// work as separately excited generators turned by the wheels. the position of the brake sets the current of the fields;
// a feedback from the resistors takes the fields down so that no resistor carries more than CurrentLimit. the fans of the
// resistors run on the voltage of a part of them, so they go with the current. the time relays d18, d19 hold the change
// between driving and braking for SwitchDelay either way.
// held by sp32::DieselElectricCircuit (dieselcircuit.h) as `brake`. the definition in `config`, the state behind queries
// and operations

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "physics/components/groupedmotors/seriesmotorgroups.h"
#include "physics/components/seriesmotor.h"

namespace physics::sp32
{

class RheostaticBrake
{
  public:
	using MotorGroups = SeriesMotorGroups;

	struct Config
	{
		double resistance{0.0}; // Resistance, of the resistor of a group of motors [ohm]; 0, no such brake
		double fieldCurrent{0.0}; // FieldCurrent, of the fields at the last position of the brake [A]
		double currentLimit{0.0}; // CurrentLimit, of a resistor, the feedback holds the current under [A]; 0, none
		double switchDelay{0.0}; // SwitchDelay, between driving and braking, either way [s]
		double fanVoltage{0.0}; // FanVoltage, of a resistor, at which its fans run at their rated speed [V]; 0, no fans
	};
	Config config;

	bool IsDefined() const { return config.resistance > 0.0 && config.fieldCurrent > 0.0; }

	// what a step goes by
	struct Inputs
	{
		double demand{0.0}; // the effort asked for, 0 to 1
		bool allowed{false}; // the engine running, the excitation not cut, all the groups in
		std::array<double, MotorGroups::maxMotors> omega{}; // of each motor [rad/s], in the direction it drives in
		double dt{0.0}; // [s]
	};
	void Update(Inputs const &in, MotorGroups const &groups, SeriesMotor const &motor)
	{
		currents.fill(0.0);
		moments.fill(0.0);
		fieldCurrent = 0.0;
		if (false == IsDefined() || in.demand <= 0.0 || false == in.allowed)
		{
			// the contactors of the brake open: the line contactors wait for the time relay
			releaseLeft = closed ? config.switchDelay : std::max(releaseLeft - in.dt, 0.0);
			closed = false;
			waited = 0.0;
			return;
		}
		waited = std::min(waited + in.dt, config.switchDelay);
		closed = waited >= config.switchDelay;
		if (false == closed)
		{
			return;
		}
		fieldCurrent = limitedField(std::min(in.demand, 1.0) * config.fieldCurrent, in, groups, motor);
		auto const flux{motor.FieldFlux(fieldCurrent)};
		for (std::size_t group = 0; group < groupCount(groups); ++group)
		{
			currents[group] = groupCurrent(group, fieldCurrent, in, groups, motor);
			for (std::size_t place = 0; place < static_cast<std::size_t>(groups.config.inSeries); ++place)
			{
				auto const index{groups.MotorOf(group, place)};
				// against the turning: the moment of the armature's current in the field, and the losses of the motor
				moments[index] = -flux * currents[group] - motor.LossMoment(in.omega[index], std::abs(currents[group]), 1.0);
			}
		}
	}

	// the contactors of the brake closed: the motors brake
	bool IsBraking() const { return closed; }
	// the line contactors held open: the brake asked for or on, or the time relay still running after it
	bool HoldsTraction() const { return closed || waited > 0.0 || releaseLeft > 0.0; }
	// the current of the fields [A]
	double FieldCurrent() const { return fieldCurrent; }
	// the voltage the alternator gives the fields in series [V]
	double FieldVoltage(MotorGroups const &groups, SeriesMotor const &motor) const
	{
		auto resistance{0.0};
		for (std::size_t index = 0; index < groups.Motors(); ++index)
		{
			resistance += motor.FieldResistance(groups.FieldTemperature(index));
		}
		return fieldCurrent * resistance;
	}
	// the current of the armatures of a group and of its resistor [A], with the sign of the turning
	double Current(std::size_t const group) const { return currents[group]; }
	double GreatestCurrent() const
	{
		return std::ranges::max(currents, {}, [](double const current) { return std::abs(current); });
	}
	// the moment of a motor [N m], in the direction it drives in
	double Moment(std::size_t const index) const { return moments[index]; }
	// the power the resistors turn into heat [W]
	double ResistorPower() const
	{
		auto power{0.0};
		for (auto const current : currents)
		{
			power += current * current * config.resistance;
		}
		return power;
	}
	// the speed of the fans of the resistors, of their rated one: by the voltage of the resistor which carries the most
	double FanSpeed() const { return config.fanVoltage > 0.0 ? std::abs(GreatestCurrent()) * config.resistance / config.fanVoltage : 0.0; }

	// the state of the brake, for a snapshot: the time relays
	struct State
	{
		double waited{0.0};
		double releaseLeft{0.0};
	};
	State Save() const { return {waited, releaseLeft}; }
	void Restore(State const &saved)
	{
		waited = std::clamp(saved.waited, 0.0, config.switchDelay);
		releaseLeft = std::clamp(saved.releaseLeft, 0.0, config.switchDelay);
		closed = IsDefined() && waited >= config.switchDelay && waited > 0.0;
	}

  private:
	// the steps of the search for the current of the fields which leaves the resistors their limit
	static constexpr int limitSteps{40};

	static std::size_t groupCount(MotorGroups const &groups) { return static_cast<std::size_t>(groups.config.groups); }

	// the current of a group on its resistor [A] with the fields carrying the current given: the electromotive forces of
	// its motors on the resistor and their armatures, less the drop of the brushes, which can't turn the current round
	double groupCurrent(std::size_t const group, double const field, Inputs const &in, MotorGroups const &groups, SeriesMotor const &motor) const
	{
		auto const flux{motor.FieldFlux(field)};
		auto force{0.0};
		auto resistance{config.resistance};
		for (std::size_t place = 0; place < static_cast<std::size_t>(groups.config.inSeries); ++place)
		{
			auto const index{groups.MotorOf(group, place)};
			force += flux * in.omega[index];
			resistance += motor.ArmatureResistance(groups.ArmatureTemperature(index));
		}
		auto const brushes{groups.config.inSeries * std::abs(motor.BrushDrop(force / resistance))};
		return std::copysign(std::max(std::abs(force) - brushes, 0.0), force) / resistance;
	}
	double greatestCurrent(double const field, Inputs const &in, MotorGroups const &groups, SeriesMotor const &motor) const
	{
		auto greatest{0.0};
		for (std::size_t group = 0; group < groupCount(groups); ++group)
		{
			greatest = std::max(greatest, std::abs(groupCurrent(group, field, in, groups, motor)));
		}
		return greatest;
	}
	// the current of the fields the feedback leaves of the one asked for [A]: the greatest with which no resistor carries
	// more than CurrentLimit, the currents of the resistors rising with that of the fields
	double limitedField(double const asked, Inputs const &in, MotorGroups const &groups, SeriesMotor const &motor) const
	{
		if (config.currentLimit <= 0.0 || greatestCurrent(asked, in, groups, motor) <= config.currentLimit)
		{
			return asked;
		}
		auto low{0.0};
		auto high{asked};
		for (auto step = 0; step < limitSteps; ++step)
		{
			auto const middle{0.5 * (low + high)};
			if (greatestCurrent(middle, in, groups, motor) > config.currentLimit)
			{
				high = middle;
			}
			else
			{
				low = middle;
			}
		}
		return low;
	}

	std::array<double, MotorGroups::maxGroups> currents{};
	std::array<double, MotorGroups::maxMotors> moments{};
	double fieldCurrent{0.0};
	double waited{0.0}; // since the brake was asked for, up to SwitchDelay [s]
	double releaseLeft{0.0}; // of the time relay after the brake went off [s]
	bool closed{false}; // the contactors of the brake
};

} // namespace physics::sp32
