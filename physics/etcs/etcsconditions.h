/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the track conditions the ETCS on board was told of (SUBSET-026 3.12.1, 5.18): what of them lies ahead, what is announced,
// in force or ending, and what the train is to do. the track sends where a condition starts and how long it is; the place it is
// announced at is worked out on board from the speed and the time the action takes. a condition is in force from its start under
// the head of the train until the rear leaves its end; an end to act on (raise the pantograph, the end of a neutral section) is
// shown for 5 s after

#pragma once

#include <vector>

#include "physics/etcs/etcstypes.h"

namespace physics
{

// how a track condition stands to the train
enum class EtcsConditionPhase
{
	ahead, // further than its announcement: in the planning area only
	announced, // the train is to act before its start
	inForce,
	ending // the rear left it: the end to act on
};

struct EtcsConditionState
{
	EtcsTrackCondition condition; // its start [m] from the head of the train, 0 once the head is in
	EtcsConditionPhase phase{EtcsConditionPhase::ahead};
};

// what the conditions ask of the train at the moment, for its interface
struct EtcsConditionOrders
{
	bool mainSwitchOff{false}; // a neutral section: the main circuit breaker open
	bool lowerPantographs{false};
	bool soundHorn{false};
	bool airTight{false};
	bool regenerativeBrakeOff{false};
	bool eddyCurrentBrakeOff{false};
	bool magneticShoeBrakeOff{false};
};

// the place of the train the conditions are worked out for
struct EtcsTrainPlace
{
	double front{0.0}; // [m] on the odometer
	double length{0.0}; // [m]
	double speed{0.0}; // [km/h]
	double clock{0.0}; // [s]
};

class EtcsTrackConditions
{
  public:
	// the conditions of a message, their starts from the head of the train at Base on the odometer. the conditions of the track
	// (packet 68) replace those stored from the start of the first given on; a change of the traction system or of the current
	// replaces those of its kind
	void Take(std::vector<EtcsTrackCondition> const &Given, double const Base);
	void Clear();
	// the train moved on: the phases of the conditions, those left behind forgotten
	void Update(EtcsTrainPlace const &Place);
	EtcsConditionOrders Orders() const;
	// the train is in a radio hole: no message of the radio block centre reaches it (3.12.1.3)
	bool InRadioHole() const;
	// the conditions the DMI shows, as the last update left them, from the nearest on; within Reach [m] ahead of the head
	std::vector<EtcsConditionState> States(double const Reach) const;
	// the traction system in force from the last change the head passed: -1 for none told
	int TractionSystem() const { return tractionInForce; }

  private:
	struct Stored
	{
		EtcsTrackCondition condition; // the start on the odometer
		EtcsConditionPhase phase{EtcsConditionPhase::ahead};
		double endedAt{-1.0}; // [s] of the clock, the rear left it
	};
	void updateOne(Stored &Condition, EtcsTrainPlace const &Place);

	std::vector<Stored> conditions;
	double front{0.0};
	int tractionInForce{-1};
};

// the conditions the DMI shows: not the platforms, the current and the big metal masses, which concern only the train
bool EtcsTrackConditionShown(EtcsTrackConditionKind const Kind);

} // namespace physics
