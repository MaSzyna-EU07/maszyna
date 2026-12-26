/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuit of a diesel-electric put together of its own parts rather than of the tables of the positions: the
// generator by its windings (MainGenerator:, compoundgenerator.h), the field regulator the engine's governor turns
// (FieldRegulator:, FieldRheostat:, LoadSchedule:, fieldregulator.h), the traction motors by their own curve
// (TractionMotor:, seriesmotor.h) in groups on the generator (MotorGroups:,
// groupedmotors/seriesmotorgroups.h) and the relays of their field
// shunting (FieldWeakening:, fieldweakeningrelays.h), as on the ST43 (J. Gronowicz, H. Obremski, "Lokomotywy spalinowe
// serii ST43", ch. 9). with these sections a diesel-electric takes its current, voltage and force from this circuit:
// WWList only gives the revolutions of the positions then, Ftmax, Vhyp, Vadd, Cr and MotorParamTable aren't read for it.
// the emergency contactor of the circuit takes the excitation off and the engine to idling when a protection acts, until
// the controller is back at 0.
// held by st43::MainCircuit (maincircuit.h), the circuit as physics::Vehicle takes it. as the parts of the main circuit (maincircuit.h): the definition in `config`,
// the state behind queries and operations

#pragma once

#include "physics/components/groupedmotors/groupedcircuit.h"
#include "physics/components/st43/compoundgenerator.h"
#include "physics/components/st43/fieldregulator.h"
#include "physics/components/st43/fieldweakeningrelays.h"

namespace physics::st43
{

using MotorGroups = SeriesMotorGroups;

class DieselElectricCircuit : public GroupedCircuit
{
  public:
	CompoundGenerator generator;
	FieldRegulator regulator;
	FieldWeakeningRelays weakening;

	// the circuit is defined: all its parts are there
	bool IsDefined() const { return generator.config.enabled && groups.IsDefined() && motor.IsDefined() && regulator.IsDefined(); }

	// a step of the whole circuit
	void Update(Inputs const &in);

	// the stage of field shunting
	int Stage() const { return weakening.Stage(); }

	// the state of the circuit, for a snapshot
	struct State
	{
		CompoundGenerator::State generator{};
		double regulator{0.0};
		FieldWeakeningRelays::State weakening{};
		SharedState shared{};
	};
	State Save() const { return {generator.Save(), regulator.Save(), weakening.Save(), SaveShared()}; }
	void Restore(State const &saved);
};

} // namespace physics::st43
