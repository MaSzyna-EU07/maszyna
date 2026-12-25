/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// controls of a cab which spring back when the driver lets them go (the TRAXX: the operating manual of the E186 D-A-PL,
// tables 3-10 and 3-11, the column Z/S): where each goes to, and the time after it is let go. the cab (TTrain) asks
// these when no command holds the control, and never while the AI drives

#pragma once

class TDriverHandle;

namespace physics::springs
{

// the time after a control is let go before it springs back [s]: so short a press of a key twice passes over a
// position that springs back to the one beyond it
inline constexpr double returnDelay{0.5};

// the driver's brake valve (Cntrl. BrakeHandleSprings=Yes): the filling stroke back to running, the positions between
// running and the lap (B-) and between the lap and the emergency one (B+) back to the lap; the rest stay
double TrainBrakeHandle(TDriverHandle &valve, double position);

// the independent brake of the TRAXX kind (Cntrl. LocBrakeHandleSprings=Yes), positions 0 to 1: released (0), less
// (S), held (1/2), more (S), applied (1). the two which spring back go to held, the others are taken to their own
double IndependentBrake(double position);
// a step of its handle from the position by a key: the next of the five
double IndependentBrakeStep(double position, bool increase);

// the time a control has been let go
class Release
{
  public:
	// the control held at the step or not
	void Update(bool isHeld, double dt);
	// the control moved and let go at once, as by a notch of the mouse wheel: the time counts from now
	void LetGo();
	// let go long enough to spring back
	bool Due() const { return false == held && since >= returnDelay; }

  private:
	bool held{false};
	double since{0.0};
};

} // namespace physics::springs
