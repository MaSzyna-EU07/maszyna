/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what the main circuits of the models whose traction motors are in groups on the main generator have alike as
// physics::Vehicle takes them (dieselelectricmaincircuit.h): the sections of the .fiz they read alike (TractionMotor:,
// MotorGroups:, EmergencyContactor:, LoadSchedule:), the inputs of a step they make alike from those of the vehicle, the
// queries the vehicle reads the circuit by, and the part of the record of a snapshot they write alike. each model (st43/,
// sp32/) holds its own circuit (groupedcircuit.h) and reads its own sections besides these

#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "physics/components/dieselelectricmaincircuit.h"
#include "physics/components/groupedmotors/groupedcircuit.h"

class cParser;

namespace physics
{

class GroupedMainCircuit : public DieselElectricMainCircuit
{
  public:
	using MotorGroups = SeriesMotorGroups;
	static_assert(MotorGroups::maxMotors == DieselElectricMainCircuit::maxMotors);

	// the section of values of the circuit the line begins, of those the models read alike; empty, none of them
	static std::string_view SharedSectionName(std::string const &line);
	// the line begins LoadSchedule:, or ends it
	static bool IsLoadSchedule(std::string_view line);
	static bool EndsLoadSchedule(std::string_view line);

	double Current() const override { return grouped().Current(); }
	double Voltage() const override { return grouped().Voltage(); }
	double GreatestMotorCurrent() const override { return grouped().groups.GreatestCurrent(); }
	double AmmeterCurrent(int ammeter) const override;
	std::size_t Motors() const override { return grouped().groups.Motors(); }
	double MotorMoment(std::size_t const index) const override { return grouped().MotorMoment(index); }
	double ShaftPower() const override { return grouped().ShaftPower(); }
	bool IsIdleForced() const override { return grouped().IsIdleForced(); }
	bool IsEngineHeldIdling() const override { return grouped().IsEngineHeldIdling(); }
	bool IsOvercurrentTripped() const override { return grouped().groups.IsAnyTripped(); }
	double OvercurrentThreshold() const override { return grouped().groups.config.overcurrent; }
	std::string_view RecordName() const override { return "dieselcircuit"; }

	// the numbers of a snapshot the models write alike, after those of their own: the emergency contactor and the voltage
	// of the groups, then the currents and the relays of the groups and the temperatures of the motors
	static constexpr std::size_t sharedScalars{2};
	static constexpr std::size_t sharedSize{sharedScalars + 2 * MotorGroups::maxGroups + MotorGroups::maxMotors};
	// then what the last step gave: the current and the voltage of the generator, the power it took from the shaft and
	// the moments of the motors
	static constexpr std::size_t outcomeSize{3 + MotorGroups::maxMotors};

  protected:
	// the circuit of the model
	virtual GroupedCircuit &grouped() = 0;
	virtual GroupedCircuit const &grouped() const = 0;
	// the position of the controller whose power of LoadSchedule the regulator holds
	virtual int scheduledPosition(Inputs const &in) const { return in.position; }

	// reads the line if it begins a section the models read alike; false, it doesn't
	bool readSharedSection(std::string const &line);
	// reads a row of LoadSchedule:
	void readLoadScheduleRow(cParser &parser);
	// what the circuit misses of the rest of the definition, besides its own parts; empty, nothing
	std::string missingOfVehicle(Definition const &vehicle) const;
	// what the fields ahead of the armatures (FieldShuntRes, BridgeRes) need of MotorGroups:; empty, nothing
	std::string fieldsAheadMissing() const;

	// the inputs of a step of the circuit by those of the vehicle
	GroupedCircuit::Inputs circuitInputs(Inputs const &in) const;
	// the same without those of the field regulator holding the load of LoadSchedule:
	GroupedCircuit::Inputs sharedInputs(Inputs const &in) const;

	// the numbers the models write alike, added after those of their own
	void addSharedNumbers(std::vector<double> &numbers) const;
	// read back from the first of them; what the last step gave only when the numbers have it
	static void ReadSharedNumbers(std::span<double const> numbers, GroupedCircuit::SharedState &state);

	int listLine{0}; // the rows of the list being read so far

  private:
	double rackSchedule(Inputs const &in) const;
	bool boostLimited(Inputs const &in) const;
	GroupedCircuit::Protections idleCauses(Inputs const &in) const;
	std::array<bool, MotorGroups::maxGroups> groupsOut(int poweredAxles) const;
};

// what the main circuit of each model declares alike: Model gives SectionOf() and EndsList() of its sections, and holds
// its circuit of the type CircuitType
template <class Model, class CircuitType>
class ModelMainCircuit : public GroupedMainCircuit
{
  public:
	std::unique_ptr<DieselElectricMainCircuit> Clone() const override { return std::make_unique<Model>(static_cast<Model const &>(*this)); }
	Section FindSection(std::string const &line) const override { return Model::SectionOf(line); }
	bool IsListEnd(std::string const &line) const override { return Model::EndsList(line); }
	bool IsDefined() const override { return circuit.IsDefined(); }
	int Stage() const override { return circuit.Stage(); }

	// the circuit itself
	CircuitType const &Circuit() const { return circuit; }

  protected:
	GroupedCircuit &grouped() override { return circuit; }
	GroupedCircuit const &grouped() const override { return circuit; }

	CircuitType circuit;
};

} // namespace physics
