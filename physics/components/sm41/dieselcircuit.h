/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuit of the SM41 (Ganz-MAVAG, S. Bolewski, "Lokomotywy spalinowe serii SM40 i SM41", WKiL 1968): the main
// generator by its windings (MainGenerator:, GeneratorMagnetisation:, GeneratorIronLoss:, st43/compoundgenerator.h) excited
// by an exciter with a carbon-pile regulator (Exciter:, ExciterMagnetisation:, PileRegulator:, TachoGenerator:,
// ExcitationSteps:, exciterregulation.h), the traction motors by their own curve (TractionMotor:, seriesmotor.h) in two
// groups, one to a bogie, with their fields ahead of their armatures and a bridge between them (MotorGroups:,
// groupedmotors/seriesmotorgroups.h), and the field shunting let in by the current of the generator's separate winding
// (FieldShunting:, fieldshuntsequence.h). the positions of the controller close the line contactors and the relays of the excitation as
// ExcitationSteps: says; the wheel-slip relay in the bridge puts a resistor into the circuit of the exciter until the
// controller is back under SlipResetPosition, and with a group of motors out the same resistor stays in. the emergency
// contactor takes the excitation off and the engine to idling when a protection acts, until the controller is back at 0.
// the motors, the groups and the emergency contactor are those the circuits of the models have alike (GroupedCircuit,
// groupedmotors/groupedcircuit.h). held by physics::sm41::MainCircuit, which physics::Vehicle takes it through
// (maincircuit.h): the definition in `config`, the state behind queries and operations

#pragma once

#include <algorithm>

#include "physics/components/groupedmotors/groupedcircuit.h"
#include "physics/components/sm41/exciterregulation.h"
#include "physics/components/sm41/fieldshuntsequence.h"
#include "physics/components/st43/compoundgenerator.h"

namespace physics::sm41
{

using MotorGroups = SeriesMotorGroups;
// the ST43's generator, with the keys of its excitation by an exciter
using CompoundGenerator = st43::CompoundGenerator;

class DieselElectricCircuit : public GroupedCircuit
{
  public:
	CompoundGenerator generator;
	ExciterRegulation excitation;
	FieldShuntSequence shunting;

	// what the SM41 sets besides what the circuits of the models have alike (GroupedCircuit::Config)
	struct OwnConfig
	{
		// Exciter: SlipResetPosition, of the controller, under which the wheel-slip relay lets its resistor out of the exciter's
		// circuit again
		int slipResetPosition{1};
		// OneGroupRack: the stop of the engine's rack with a group of motors out; 1, none
		double oneGroupRack{1.0};
	};
	OwnConfig ownConfig;

	// the circuit is defined: all its parts are there
	bool IsDefined() const { return generator.config.enabled && groups.IsDefined() && motor.IsDefined() && excitation.IsDefined(); }
	// the first position of the controller which closes the line contactors
	int ContactorsPosition() const { return excitation.ContactorsPosition(); }

	// what a step goes by besides what the circuits of the models have alike
	struct Inputs : GroupedCircuit::Inputs
	{
		double batteryVoltage{26.0}; // [V]
		bool manualShunting{false}; // the driver's button of the field shunting pressed
		bool regulatorOut{false}; // the regulator of the exciter disconnected (the manual control)
	};
	// a step of the whole circuit
	void Update(Inputs const &in);

	// the stage of field shunting
	int Stage() const { return static_cast<int>(shunting.IsAnyClosed()); }
	// the position of the controller the engine's governor goes by: under that of the controller while the field shunting
	// holds the valve of its further steps cut
	int EnginePosition(int const position) const { return shunting.IsValveCut() ? std::min(position, shunting.config.enginePosition) : position; }
	// the stop of the engine's rack the circuit sets: with a group of motors out
	double RackLimit() const { return oneGroup ? ownConfig.oneGroupRack : 1.0; }
	// the wheel-slip relay has put its resistor into the circuit of the exciter
	bool IsSlipLatched() const { return slipLatched; }

	// the state of the circuit, for a snapshot
	struct State
	{
		CompoundGenerator::State generator{};
		ExciterRegulation::State excitation{};
		FieldShuntSequence::State shunting{};
		bool slipLatched{false};
		SharedState shared{};
	};
	State Save() const { return {generator.Save(), excitation.Save(), shunting.Save(), slipLatched, SaveShared()}; }
	void Restore(State const &saved);

  private:
	bool slipLatched{false}; // the resistor of the wheel-slip relay in the circuit of the exciter
	bool oneGroup{false}; // a group of motors out in the last step
};

} // namespace physics::sm41
