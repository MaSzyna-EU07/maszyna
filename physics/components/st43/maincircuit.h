/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuit of the ST43 (Electroputere 060-DA) as physics::Vehicle takes it (dieselelectricmaincircuit.h): its
// sections of the .fiz (MainGenerator:, TractionMotor:, MotorGroups:, FieldRegulator:, FieldRheostat:, LoadSchedule:,
// FieldWeakening:, EmergencyContactor:), its step by what the vehicle gives it, and its record of a snapshot. the
// circuit itself is dieselcircuit.h

#pragma once

#include <algorithm>
#include <array>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "physics/components/groupedmotors/groupedmaincircuit.h"
#include "physics/components/st43/dieselcircuit.h"

namespace physics::st43
{

// reads the line of MainGenerator: into the generator: the ST43's, and the SM41's (sm41/maincircuit.cpp)
void ReadMainGenerator(CompoundGenerator &generator, std::string const &line);

class MainCircuit final : public ModelMainCircuit<MainCircuit, DieselElectricCircuit>
{
  public:
	// the line of the .fiz begins the section of its generator, which makes a vehicle's circuit this one, if no model before
	// it in dieselelectriccircuits.cpp has a section of its own in the file
	static bool Decides(std::string const &line);
	// the section of this circuit the line begins
	static Section SectionOf(std::string const &line);
	// the end of a list of this circuit
	static bool EndsList(std::string const &line);

	void ReadSection(std::string const &line) override;
	void ReadListRow(std::string const &line) override;
	void Complete(Definition const &vehicle) override;

	void Update(Inputs const &in) override;

	std::vector<double> SaveNumbers() const override;
	Numbers NumbersOf(std::span<double const> numbers) const override;
	void RestoreNumbers(std::span<double const> numbers) override;

	// the numbers of its state in a snapshot: the generator, the regulator, the relays of the field shunting, then those
	// the models write alike (groupedmaincircuit.h)
	static constexpr std::size_t ownScalars{7};
	static constexpr std::size_t stateSize{ownScalars + sharedSize};
	// then what its last step gave. a snapshot of an earlier build of the ST43 has the state only

  protected:
	// under the first position the regulator holds the load at, it is that of this position
	int scheduledPosition(Inputs const &in) const override { return std::max(in.position, circuit.regulator.config.firstPosition); }

  private:
	// the list of the .fiz being read
	enum class List
	{
		none,
		fieldRheostat,
		loadSchedule
	};

	// what the circuit misses of the rest of the definition; empty, nothing
	std::string missing(Definition const &vehicle) const;

	List list{List::none};
};

} // namespace physics::st43
