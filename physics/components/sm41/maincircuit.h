/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuit of the SM41 as physics::Vehicle takes it (dieselelectricmaincircuit.h): its sections of the .fiz
// (MainGenerator:, GeneratorMagnetisation:, GeneratorIronLoss:, Exciter:, ExciterMagnetisation:, PileRegulator:,
// TachoGenerator:, ExcitationSteps:, TractionMotor:, MotorGroups:, FieldShunting:, EmergencyContactor:), its step by
// what the vehicle gives it, and its record of a snapshot. the circuit itself is dieselcircuit.h

#pragma once

#include <array>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "physics/components/dieselelectricmaincircuit.h"
#include "physics/components/sm41/dieselcircuit.h"

namespace physics::sm41
{

class MainCircuit final : public DieselElectricMainCircuit
{
  public:
	static_assert(MotorGroups::maxMotors == DieselElectricMainCircuit::maxMotors);

	// the line of the .fiz begins the section of its exciter, which makes a vehicle's circuit this one
	static bool Decides(std::string const &line);
	// the section of this circuit the line begins
	static Section SectionOf(std::string const &line);
	// the end of a list of this circuit
	static bool EndsList(std::string const &line);

	std::unique_ptr<DieselElectricMainCircuit> Clone() const override { return std::make_unique<MainCircuit>(*this); }

	Section FindSection(std::string const &line) const override { return SectionOf(line); }
	void ReadSection(std::string const &line) override;
	bool IsListEnd(std::string const &line) const override { return EndsList(line); }
	void ReadListRow(std::string const &line) override;
	void Complete(Definition const &vehicle) override;
	bool IsDefined() const override { return circuit.IsDefined(); }

	void Update(Inputs const &in) override;
	double Current() const override { return circuit.Current(); }
	double Voltage() const override { return circuit.Voltage(); }
	double GreatestMotorCurrent() const override { return circuit.groups.GreatestCurrent(); }
	double AmmeterCurrent(int ammeter) const override;
	std::size_t Motors() const override { return circuit.groups.Motors(); }
	double MotorMoment(std::size_t const index) const override { return circuit.MotorMoment(index); }
	double ShaftPower() const override { return circuit.ShaftPower(); }
	int Stage() const override { return circuit.Stage(); }
	bool IsIdleForced() const override { return circuit.IsIdleForced(); }
	bool IsEngineHeldIdling() const override { return circuit.IsEngineHeldIdling(); }
	bool IsOvercurrentTripped() const override { return circuit.groups.IsAnyTripped(); }
	int ContactorsPosition() const override { return circuit.ContactorsPosition(); }
	int EnginePosition(int const position) const override { return circuit.EnginePosition(position); }
	double RackLimit() const override { return circuit.RackLimit(); }

	std::string_view RecordName() const override { return "dieselcircuit"; }
	std::vector<double> SaveNumbers() const override;
	Numbers NumbersOf(std::span<double const> numbers) const override;
	void RestoreNumbers(std::span<double const> numbers) override;

	// the circuit itself
	DieselElectricCircuit const &Circuit() const { return circuit; }

	// the numbers of its state in a snapshot: the generator, the emergency contactor, the voltage of the groups, the
	// exciter and its regulator, the field shunting, the wheel-slip relay and the bridge, then the currents and the relays
	// of the groups and the temperatures of the armatures and of the fields of the motors
	static constexpr std::size_t stateScalars{22};
	static constexpr std::size_t stateSize{stateScalars + 2 * MotorGroups::maxGroups + 2 * MotorGroups::maxMotors};
	// then what its last step gave: the current and the voltage of the generator, the power it took from the shaft and the
	// moments of the motors
	static constexpr std::size_t outcomeSize{3 + MotorGroups::maxMotors};

  private:
	// the list of the .fiz being read
	enum class List
	{
		none,
		generatorMagnetisation,
		generatorIronLoss,
		exciterMagnetisation,
		tachoGenerator,
		excitationSteps
	};

	// the parts of a step
	DieselElectricCircuit::Protections idleCauses(Inputs const &in) const;
	std::array<bool, MotorGroups::maxGroups> groupsOut(int poweredAxles) const;
	// what the circuit misses of the rest of the definition; empty, nothing
	std::string missing(Definition const &vehicle) const;
	// what the exciter and the generator miss besides their own tables; empty, nothing
	std::string exciterMissing(Definition const &vehicle) const;

	DieselElectricCircuit circuit;
	List list{List::none};
	int listLine{0};
};

} // namespace physics::sm41
