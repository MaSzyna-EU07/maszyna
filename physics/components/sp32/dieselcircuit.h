/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuit of the SP32 put together of its own parts rather than of the tables of the positions: the alternator
// with its rectifier (Alternator:, AlternatorLimit:, rectifiedalternator.h), the field regulator the engine's governor
// turns, which leaves the alternator a share of its full excitation (FieldRegulator:, LoadSchedule:, fieldregulator.h),
// the traction motors by their own curve (TractionMotor:, physics/components/seriesmotor.h) in groups on the rectifier
// (MotorGroups:, groupedmotors/seriesmotorgroups.h) and the relays of their field shunting on the voltage of the alternator (FieldWeakening:,
// fieldvoltagerelays.h) ("Obsluga i utrzymanie lokomotywy spalinowej serii SP32", vol. 1A). with these sections a
// diesel-electric takes its current, voltage and force from this circuit: WWList only gives the revolutions of the
// positions then. the emergency contactor of the circuit takes the excitation off and the engine to idling when a
// protection acts, until the controller is back at 0.
// held by sp32::MainCircuit (maincircuit.h), the circuit as physics::Vehicle takes it. the definition in `config`, the
// state behind queries and operations

#pragma once

#include "physics/components/groupedmotors/groupedcircuit.h"
#include "physics/components/sp32/fieldregulator.h"
#include "physics/components/sp32/fieldvoltagerelays.h"
#include "physics/components/sp32/rectifiedalternator.h"

namespace physics::sp32
{

using MotorGroups = SeriesMotorGroups;

class DieselElectricCircuit : public GroupedCircuit
{
  public:
	RectifiedAlternator alternator;
	FieldRegulator regulator;
	FieldVoltageRelays voltageRelays;

	// the circuit is defined: all its parts are there
	bool IsDefined() const { return alternator.IsDefined() && groups.IsDefined() && motor.IsDefined() && regulator.IsDefined(); }

	// a step of the whole circuit
	void Update(Inputs const &in);

	// the stage of field shunting
	int Stage() const { return voltageRelays.Stage(); }

	// the state of the circuit, for a snapshot
	struct State
	{
		double regulator{0.0};
		FieldVoltageRelays::State voltageRelays{};
		SharedState shared{};
	};
	State Save() const { return {regulator.Save(), voltageRelays.Save(), SaveShared()}; }
	void Restore(State const &saved);
};

} // namespace physics::sp32
