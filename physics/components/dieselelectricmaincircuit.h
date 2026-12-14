/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuit of a diesel-electric put together of its own parts rather than of the tables of the positions, as
// physics::Vehicle sees it: what it gives the circuit each step, what it takes from it, and the sections of the .fiz and
// the record of a snapshot the circuit reads and writes itself. each model of such a circuit is a class of its own in a
// directory of its own (physics/components/st43/ and so on), so that a change to one leaves the others as they were;
// they share only the laws of the physics (seriesmotor.h, the shares of the tractive force of wheelsetadhesion.h).
// the models may name their sections alike (TractionMotor:, MotorGroups:, LoadSchedule: and so on), so the sections of a
// main circuit are kept until the whole .fiz is read; a section of its own then says which model the circuit is
// (MakeDieselElectricCircuit()), and that one reads them all. a vehicle holds the circuit as dieselMainCircuit; with the
// circuit defined it takes its current, voltage and force from it (DieselCircuitInCharge())

#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace physics
{

class DieselGovernor;

class DieselElectricMainCircuit
{
  public:
	// the traction motors a circuit may have, one on each powered wheelset
	static constexpr std::size_t maxMotors{8};
	// the tractive force under which the wheelsets carry it alike [N]
	static constexpr double leastSharedForce{100.0};

	virtual ~DieselElectricMainCircuit() = default;
	// a copy, for a copy of the vehicle
	virtual std::unique_ptr<DieselElectricMainCircuit> Clone() const = 0;

	// the definition

	// a section of the .fiz of the circuit: one of values, kept in the definition's lines by its name, or one whose rows
	// follow it until the end of its list
	enum class SectionKind
	{
		none,
		values,
		list
	};
	struct Section
	{
		SectionKind kind{SectionKind::none};
		std::string_view name; // of a section of values, as the definition's lines keep it
	};
	// the section the line begins, if it is one of the circuit
	virtual Section FindSection(std::string const &line) const = 0;
	// reads the line of a section FindSection() found; a list begun is read by ReadListRow() until IsListEnd()
	virtual void ReadSection(std::string const &line) = 0;
	// the end of the list being read
	virtual bool IsListEnd(std::string const &line) const = 0;
	virtual void ReadListRow(std::string const &line) = 0;
	// what the rest of the vehicle's definition gives the circuit to check itself by
	struct Definition
	{
		bool dieselElectric{false}; // EngineType=DieselElectric
		bool governor{false}; // DieselTorqueModel=Yes
		int poweredAxles{0};
		int positions{0}; // of the master controller, MainCtrlPosNo
		// the steps of the fill of a governor with a droop (GovernorDroop, DieselFillSteps:); 0, it has none
		std::size_t fillSteps{0};
	};
	// the whole definition read: what the circuit misses of it is logged, and the circuit left undefined
	virtual void Complete(Definition const &vehicle) = 0;
	// all the parts of the circuit are there
	virtual bool IsDefined() const = 0;

	// a step

	struct Inputs
	{
		int position{0}; // of the controller, 0 with no power asked for
		bool contactors{false}; // the line contactors and the line breaker closed, the reverser set
		double engineRevolutions{0.0}; // [1/s]
		DieselGovernor const *governor{nullptr}; // the engine's governor and its curves
		// the revolutions of the engine on each position of the controller, from 0 to the last [rpm] (WWList)
		std::span<double const> positionRevolutions;
		// the revolutions the train heating raises the engine to while it is allowed, its HeatingRPM [rpm]; 0, it doesn't
		double heatingRevolutions{0.0};
		std::array<double, maxMotors> motorOmega{}; // of each motor [rad/s], in the direction the motors drive in
		int poweredAxles{0}; // those the disconnector leaves the motors of
		// what the protections of the vehicle see
		bool waterHot{false};
		bool oilHot{false};
		double brakePipePressure{0.0}; // [bar]
		bool securityBraking{false}; // the vigilance device or the cab signalling braking
		// the excitation taken away by the vehicle's own protection (the overspeed relay, the security system braking
		// with SecurityExcitationOff=Yes), which holds it until the controller is back at 0 itself
		bool excitationCut{false};
		bool blowers{true}; // the blowers of the motors running
		int stages{0}; // the stages of field shunting the driver lets in
		double ambient{20.0}; // [deg C]
		double dt{0.0}; // [s]
	};
	virtual void Update(Inputs const &in) = 0;

	// the generator's current [A] and voltage [V] after the last step
	virtual double Current() const = 0;
	virtual double Voltage() const = 0;
	// the current of a traction motor: that of the one which carries the most [A]
	virtual double GreatestMotorCurrent() const = 0;
	// what an ammeter of the cab shows, by its number [A]
	virtual double AmmeterCurrent(int ammeter) const = 0;
	// the motors of the circuit, and the moment of each [N m] in the direction it drives in
	virtual std::size_t Motors() const = 0;
	virtual double MotorMoment(std::size_t index) const = 0;
	// the power the generator takes from the crankshaft [W]
	virtual double ShaftPower() const = 0;
	// the stage of field shunting, which the second controller shows
	virtual int Stage() const = 0;
	// a protection of the circuit holds the excitation off and the engine idling until the controller is back at 0
	virtual bool IsIdleForced() const = 0;
	// the engine held at idling, by a protection or otherwise
	virtual bool IsEngineHeldIdling() const = 0;
	// an overcurrent relay of the circuit tripped, which shows as the fuse
	virtual bool IsOvercurrentTripped() const = 0;
	// the first position of the controller which closes the line contactors
	virtual int ContactorsPosition() const { return 1; }
	// the position of the controller a governor with steps of the fill goes by on the position given: lower while the
	// circuit holds the engine back
	virtual int EnginePosition(int const position) const { return position; }
	// the stop of the engine's rack the circuit sets, of the full fill
	virtual double RackLimit() const { return 1.0; }

	// a snapshot

	// the name of the record of the vehicle's snapshot the circuit keeps its state in
	virtual std::string_view RecordName() const = 0;
	virtual std::vector<double> SaveNumbers() const = 0;
	// how many of the numbers read from a record are a state of the circuit: none, they aren't; whole, with what its
	// last step gave
	struct Numbers
	{
		std::size_t count{0};
		bool whole{false};
	};
	virtual Numbers NumbersOf(std::span<double const> numbers) const = 0;
	// back from as many of the numbers as NumbersOf() gave
	virtual void RestoreNumbers(std::span<double const> numbers) = 0;
};

// the circuit a vehicle holds, if any: copied with the vehicle
class DieselElectricCircuitSlot
{
  public:
	DieselElectricCircuitSlot() = default;
	DieselElectricCircuitSlot(DieselElectricCircuitSlot const &other) : circuit{other.circuit ? other.circuit->Clone() : nullptr} {}
	DieselElectricCircuitSlot &operator=(DieselElectricCircuitSlot const &other)
	{
		if (this != &other)
		{
			circuit = other.circuit ? other.circuit->Clone() : nullptr;
		}
		return *this;
	}
	DieselElectricCircuitSlot(DieselElectricCircuitSlot &&) noexcept = default;
	DieselElectricCircuitSlot &operator=(DieselElectricCircuitSlot &&) noexcept = default;
	~DieselElectricCircuitSlot() = default;

	void Set(std::unique_ptr<DieselElectricMainCircuit> made) { circuit = std::move(made); }
	DieselElectricMainCircuit *Get() { return circuit.get(); }
	DieselElectricMainCircuit const *Get() const { return circuit.get(); }
	DieselElectricMainCircuit *operator->() { return circuit.get(); }
	DieselElectricMainCircuit const *operator->() const { return circuit.get(); }
	explicit operator bool() const { return circuit != nullptr; }

  private:
	std::unique_ptr<DieselElectricMainCircuit> circuit;
};

// the models there are: physics/components/dieselelectriccircuits.cpp
// the circuit of the model a section of its own among the lines of the .fiz says, if one does
std::unique_ptr<DieselElectricMainCircuit> MakeDieselElectricCircuit(std::span<std::string const> lines);
// the section of a main circuit of any model the line begins, if it begins one
DieselElectricMainCircuit::Section DieselElectricCircuitSection(std::string const &line);
// the end of a list of a main circuit of any model
bool IsDieselElectricCircuitListEnd(std::string const &line);

} // namespace physics
