/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the watch the brake computer of a TRAXX keeps over its independent brake applied while running (the operating manual of
// the E186 D-A-PL, 4.1.1 and 9.2.6): it brakes by itself after the distance under the speed, after the time over it, and
// warns before the distance; the automatic braking holds until the vehicle stands. Cntrl.: LocalBrakeTraxxSpeed [km/h],
// LocalBrakeTraxxTime [s], LocalBrakeTraxxDistance [m], LocalBrakeTraxxWarning [m]; without LocalBrakeTraxxSpeed, none

#pragma once

namespace physics
{

class IndependentBrakeWatch
{
  public:
	struct Config
	{
		double speed{-1.0}; // LocalBrakeTraxxSpeed: over it the time counts [km/h]; under 0, no watch
		double time{0.0}; // LocalBrakeTraxxTime: so long applied over the speed [s]; 0, never
		double distance{0.0}; // LocalBrakeTraxxDistance: so far applied [m]; 0, never
		double warning{0.0}; // LocalBrakeTraxxWarning: the warning so far applied [m]; 0, none
		bool IsEnabled() const { return speed >= 0.0; }
	};
	Config config;

	// the speed under which the vehicle stands and its automatic braking ends [m/s]
	static constexpr double standing{0.1 / 3.6};

	// a step: the independent brake applied, the speed of the vehicle [m/s] either way
	void Update(bool Applied, double Speed, double Dt);
	// the automatic braking asked for
	bool IsBraking() const { return braking; }
	// the warning before the distance
	bool IsWarning() const { return false == braking && config.warning > 0.0 && distance >= config.warning; }
	// a step of the traction held by the brake applied, with or without the watch: the controller moved from 0 into
	// traction acknowledges the brake, and the traction is let have for AckTime [s] (LocalBrakeTraxxAck; 0, never).
	// true while the traction asked for is held off
	bool UpdateTractionAck(bool Applied, bool TractionAsked, double AckTime, double Dt);

	struct State
	{
		double time{0.0};
		double distance{0.0};
		bool braking{false};
		double ackLeft{0.0};
		bool tractionAsked{false};
	};
	State Save() const { return {time, distance, braking, ackLeft, tractionAsked}; }
	void Restore(State const &Saved);

  private:
	double time{0.0}; // applied over the speed [s]
	double distance{0.0}; // applied [m]
	bool braking{false};
	double ackLeft{0.0}; // how long the traction is still let have with the brake applied [s]
	bool tractionAsked{false}; // the controller asked for traction at the step before
};

} // namespace physics
