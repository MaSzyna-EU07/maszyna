/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the field regulator of a diesel-electric whose engine governor sets the load itself (FieldRegulator:, FieldRheostat:),
// as on the ST43 (J. Gronowicz, H. Obremski, "Lokomotywy spalinowe serii ST43", ch. 2.5.10, 2.5.11, table 13-8): a
// rheostat of 40 contacts in the circuit of the generator's separate winding, turned by a servomotor of the governor. its
// pilot valve hangs between the piston that sets the revolutions and the servo of the fuel rack: the rack over the fill
// the revolutions set are meant to run at, the rheostat goes towards the least excitation; under it, towards the most.
// so each position of the controller holds its power, whatever the speed of the train. the first positions keep it at
// the least excitation, and so do the boost protection of the engine and the wheel-slip relay while they act. cams on its
// shaft close the microswitches which let the stages of the motors' field shunting in (fieldweakeningrelays.h).
// held by physics::DieselElectricCircuit as `regulator`. as the parts of the main circuit (maincircuit.h): the definition
// in `config`, the state behind queries and operations

#pragma once

#include <vector>

namespace physics
{

class FieldRegulator
{
  public:
	struct Config
	{
		// FieldRheostat:, the resistance at each contact [ohm], from that of the most excitation on
		std::vector<double> steps;
		double travelTime{6.0}; // TravelTime, of the whole range of the rheostat [s]
		// RackBand: the fill of the rack off its schedule at which the servomotor runs at its full speed
		double rackBand{0.2};
		double rackDeadBand{0.008}; // RackDeadBand: the fill off the schedule the pilot valve doesn't move for
		double slipSpeed{1.6}; // SlipSpeed: how much faster the wheel-slip relay drives it than the servomotor alone
		int firstPosition{1}; // FirstPosition, of the controller, from which the regulator holds the load
		// Plates, the contacts of a regulator whose FieldRheostat: isn't given: one which sets a share of the excitation
		// (rectifiedalternator.h) and no resistance
		int plates{0};
		// SpeedBand: the revolutions of the engine under those set, of its greatest ones, at which the servomotor runs at
		// its full speed towards the least excitation, and over them towards the most; 0, it doesn't see the revolutions
		double speedBand{0.0};
		// CurrentLimit, of the generator, which the regulator doesn't let it go over [A]; 0, it doesn't watch the current
		double currentLimit{0.0};
		// BoostProtection: the boost protection of the engine holding its fuel back runs the servomotor towards the least
		// excitation; No, it only holds the fuel back, and the regulator sees the revolutions fall (SpeedBand)
		bool boostProtection{true};
	};
	Config config;

	// the share of CurrentLimit from which the regulator holds the excitation back
	static constexpr double currentLimitOnset{0.95};
	// how fast the excitation may still rise near CurrentLimit: the share of its whole range a second for the whole limit
	// left; over the limit it falls as fast
	static constexpr double currentLimitGain{3.0};

	bool IsDefined() const { return config.steps.size() > 1; }

	// what a step goes by
	struct Inputs
	{
		double rack{0.0}; // the fill of the fuel rack, 0 to 1
		double schedule{0.0}; // the fill the engine is meant to run at on the position
		bool regulating{false}; // the controller on a position the regulator holds the load at, the excitation on
		bool towardsMinimum{false}; // the boost protection of the engine acting
		bool slipping{false}; // the wheel-slip relay picked up
		double current{0.0}; // of the generator, for CurrentLimit [A]
		// the revolutions of the engine under those set, of its greatest ones, for SpeedBand
		double revolutionsShortfall{0.0};
		double dt{0.0}; // [s]
	};
	// a step: the contact the brush is on after it, 1 the most excitation
	double Update(Inputs const &in);

	// the contact the brush is on, from 1 (the most excitation) to the number of contacts (the least), between two on its way
	double Contact() const { return contact > 0.0 ? contact : static_cast<double>(config.steps.size()); }
	// the resistance of the rheostat there [ohm]
	double Resistance() const;
	// the share of the full excitation there, by the way of the brush: 1 at the first contact, 0 at the last
	double Excitation() const;
	// a microswitch closed: the brush at the contact given or nearer the most excitation
	bool ContactClosed(int const plate) const { return Contact() <= plate + 0.5; }

	// the state of the regulator, for a snapshot
	double Save() const { return contact; }
	void Restore(double const saved) { contact = saved; }

  private:
	double contact{0.0}; // 0: not yet moved, at the least excitation
};

} // namespace physics
