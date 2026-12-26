/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuit of the SP32 as physics::Vehicle takes it (dieselelectricmaincircuit.h): its sections of the .fiz
// (Alternator:, AlternatorLimit:, TractionMotor:, MotorGroups:, FieldRegulator:, LoadSchedule:, FieldWeakening:,
// EmergencyContactor:, RheostaticBrake:), its step by what the vehicle gives it, and its record of a snapshot. the circuit itself is
// dieselcircuit.h

#pragma once

#include <array>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "physics/components/groupedmotors/groupedmaincircuit.h"
#include "physics/components/sp32/dieselcircuit.h"

namespace physics::sp32
{

class MainCircuit final : public ModelMainCircuit<MainCircuit, DieselElectricCircuit>
{
  public:
	// the line of the .fiz begins the section of its alternator, which makes a vehicle's circuit this one
	static bool Decides(std::string_view line);
	// the section of this circuit the line begins
	static Section SectionOf(std::string const &line);
	// the end of a list of this circuit
	static bool EndsList(std::string_view line);

	void ReadSection(std::string const &line) override;
	void ReadListRow(std::string const &line) override;
	void Complete(Definition const &vehicle) override;

	void Update(Inputs const &in) override;

	// braking, the ammeters of the groups show the currents of their resistors, the others that of the fields
	double GreatestMotorCurrent() const override;
	double AmmeterCurrent(int ammeter) const override;
	bool HasOwnDynamicBrake() const override { return circuit.brake.IsDefined(); }
	bool IsOwnDynamicBrakeOn() const override { return circuit.brake.IsBraking(); }

	std::vector<double> SaveNumbers() const override;
	Numbers NumbersOf(std::span<double const> numbers) const override;
	void RestoreNumbers(std::span<double const> numbers) override;

	// the numbers of its state in a snapshot: the regulator, the relays of the field shunting (the stage, the time since
	// it changed, the time the voltage has been low), then those the models write alike (groupedmaincircuit.h), and
	// what its last step gave; after them the time relays of the rheostatic brake, which a snapshot of a build without
	// that brake doesn't have
	static constexpr std::size_t ownScalars{4};
	static constexpr std::size_t stateSize{ownScalars + sharedSize};
	static constexpr std::size_t brakeSize{2};

  protected:
	int scheduledPosition(Inputs const &in) const override;

  private:
	// the list of the .fiz being read
	enum class List
	{
		none,
		alternatorLimit,
		loadSchedule
	};

	double revolutionsShortfall(Inputs const &in) const;
	// what the circuit misses of the rest of the definition; empty, nothing
	std::string missing(Definition const &vehicle) const;

	List list{List::none};
};

} // namespace physics::sp32
