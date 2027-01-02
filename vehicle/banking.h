/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/vehicletypes.h"

#include <optional>

namespace physics {
class Vehicle;
}

// the driver of a bank engine: a locomotive coupled to a train another driver leads, which helps to push it (eu07/maszyna#49).
// this driver works the power controller alone. the train brake is the leader's: the brake valve of the bank engine stays
// cut out, and its brake works off the brake pipe like the one of a wagon
namespace banking {

// what the driver of the bank engine goes by
struct view {
	double velocity{0.0}; // of the train [km/h]
	double limit{0.0}; // the lowest speed limit over the train and the one of the bank engine [km/h]
	bool leader_pulls{false}; // the leading driver has the power on
	double cylinder{0.0}; // pressure in the brake cylinders of the bank engine [bar]
	double pipe_drop{0.0}; // how far the brake pipe is below its running pressure [bar]
	double push{0.0}; // force the bank engine presses on the train with [N], negative when the train drags it
	double push_allowed{0.0}; // the most of it, see allowed_push() [N]
};

enum class action {
	power_off, // the controller to zero at once
	ease, // a step of the controller back
	hold, // leave it where it is
	push // a step of the controller up
};

// whether the leading engine pulls, by the force on its wheels: Force [N] and Velocity [m/s] along the axis of the vehicle.
// a force against the motion is that of its electrodynamic brake, but for a train barely moving, which may roll back a little
// as it starts
bool leader_pulls(double Force, double Velocity);

// what to do with the power controller now
action decide(view const &View);

// the most a bank engine should press on the train with [N]: its share of the force the train needs, so that the leader
// keeps pulling its own part and the wagons aren't pushed off the leader. Mass is of the whole train [kg], Gradient the
// acceleration the slope takes from it [m/s2] (positive uphill), Power and Leaderpower the rated ones [any unit, the same],
// Strength the force the buffers bear [N]
double allowed_push(double Mass, double Gradient, double Power, double Leaderpower, double Strength);

// an end of a vehicle
struct vehicle_end {
	physics::Vehicle const *vehicle;
	VehicleEnd end;
};

// where the engine Section belongs to is coupled to its train: the section there, the one of the driver or another, and its end.
// the sections of one engine are those joined by the permanent coupling; engines worked together by the control coupling alone
// are vehicles of the train to one another. none for an engine alone, or with something coupled at both ends
std::optional<vehicle_end> train_end(physics::Vehicle const &Section);

// the rated power of the whole engine Section belongs to [the unit of physics::Vehicle::Power]
double engine_power(physics::Vehicle const &Section);

} // namespace banking
