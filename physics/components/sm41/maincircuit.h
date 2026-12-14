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

#include "physics/components/groupedmotors/groupedmaincircuit.h"
#include "physics/components/sm41/dieselcircuit.h"

namespace physics::sm41
{

class MainCircuit final : public ModelMainCircuit<MainCircuit, DieselElectricCircuit>
{
  public:
	// the line of the .fiz begins the section of its exciter, which makes a vehicle's circuit this one
	static bool Decides(std::string const &line);
	// the section of this circuit the line begins
	static Section SectionOf(std::string const &line);
	// the end of a list of this circuit
	static bool EndsList(std::string const &line);

	void ReadSection(std::string const &line) override;
	void ReadListRow(std::string const &line) override;
	void Complete(Definition const &vehicle) override;

	void Update(Inputs const &in) override;
	int ContactorsPosition() const override { return circuit.ContactorsPosition(); }
	int EnginePosition(int const position) const override { return circuit.EnginePosition(position); }
	double RackLimit() const override { return circuit.RackLimit(); }

	std::vector<double> SaveNumbers() const override;
	Numbers NumbersOf(std::span<double const> numbers) const override;
	void RestoreNumbers(std::span<double const> numbers) override;

	// the numbers of its state in a snapshot: the generator, the exciter and its regulator, the field shunting, the
	// wheel-slip relay and the bridge, then the temperatures of the fields of the motors; then those the models write
	// alike (groupedmaincircuit.h), and what its last step gave
	static constexpr std::size_t ownScalars{20};
	static constexpr std::size_t ownSize{ownScalars + MotorGroups::maxMotors};
	static constexpr std::size_t stateSize{ownSize + sharedSize};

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

	// what the circuit misses of the rest of the definition; empty, nothing
	std::string missing(Definition const &vehicle) const;
	// what the exciter and the generator miss besides their own tables; empty, nothing
	std::string exciterMissing(Definition const &vehicle) const;

	List list{List::none};
};

} // namespace physics::sm41
