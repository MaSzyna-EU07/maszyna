/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the deceleration the AI asks for on its way down to a lower speed or a stop ahead, outside of the final
// approach (TController::adjust_desired_speed_for_braking_curve)
namespace braking_curve {

// the deceleration table of the consist brake, by speed (TController::fBrake_a0, fBrake_a1). it is worked out
// for a train only (Obey_train, Bank); in shunting it stays at zero
struct brake_table {
	double const *a0; // deceleration at handle position 1, by speed; a0[1..size]
	double const *a1; // deceleration added by each quarter of a position, by speed
	int size; // entries, up to the vehicle's top speed
	double vmax; // the vehicle's top speed [km/h]

	// deceleration [m/s2] of a full service application at Kmh
	double full_braking(double Kmh) const;
	// whether the table is worked out
	bool known() const;
};

// resultant acceleration [m/s2] to ask for now so that a steady application of the pneumatic brake takes the train
// from Velocity down to Target [km/h] over Distance [m], with the brake force following the speed the way the
// table says it does (cast iron blocks grip harder as the train slows)
double shaped_demand(double Velocity, double Target, double Distance, double Gravity, brake_table const &Table);

// where the train is on its way down to Target
struct approach {
	double speed; // present speed in the direction of travel [km/h]
	double target; // speed to get down to [km/h]
	double distance; // to where the speed is to be down [m]
	double offset; // the braking point that far short of it [m]
	double gravity; // tangential acceleration of the gradient [m/s2], negative uphill
	double acceleration; // present acceleration of the train [m/s2]
	bool brake_applied; // the brake the train slows down with is applied (brake_acting)
	double speedup_horizon; // how long the present acceleration lasts while speeding up [s]
	double fill_horizon; // how long the brake takes to fill once applied [s]
};

// whether the train is braking already, for approach::brake_applied: the train brake handle is past running
// (Trainbrakeposition above 0), or the independent brake is applied (Localbrakeposition above 0). a vehicle that
// runs alone, a light locomotive or a railcar, brakes with the independent brake and leaves the train brake
// handle in running
bool brake_acting(double Trainbrakeposition, double Localbrakeposition);

// acceleration [m/s2] to ask for now, negative to brake. with the worked out table of a pneumatic brake
// (Pneumatictable) the demand follows the brake: planned from the state the train is in once the brake has
// responded, along the shape of its force over speed. without one (nullptr for another brake, or a table left at
// zero, as in shunting) it is the constant deceleration over the distance left
double demand(approach const &Approach, brake_table const *Pneumatictable);

// time [s] from the handle of an independent brake worked by time moved to the train slowing down. Maxpressure [bar] is the
// most the cylinder gets: the valve fills it the slower the lower that is
double fill_time(double Maxpressure);

// distance [m] a shunting train runs at Velocity [km/h] before an independent brake worked by time, whose cylinder fills
// Filltime [s] after the handle is moved, gets hold of it: the final approach to a stop begins that much sooner. Braking: the
// brake is on already; the distance is then no shorter than at 10 km/h, or the brake would be let off as it slows the train
double fill_run(double Velocity, bool Braking, double Filltime);

// whether a train at Velocity [km/h] braking down to Target [km/h] (negative with no limit ahead) within Distance [m] has
// the time to wait for an independent brake worked by time to act (Filltime [s]) before more of it is asked for: the
// deceleration needed from there on is still no hard one
bool waits_for_fill(double Velocity, double Target, double Distance, double Filltime);

// whether a train in the final approach to a stop, down a gradient, stops where it is rather than creeps on to the
// point it aims at: down to walking pace (Velocity [km/h]) within the last metres short of that point, or past it
// (Room [m], negative past it), on a descent (Gravity [m/s2], positive downhill). there the demand of the curve is
// next to nothing; the pneumatic brake let off for it lets the gradient take the train again, and it crept on and
// braked again, a release and an application at a time, for many seconds
bool stops_where_it_is(double Velocity, double Room, double Gravity);

} // namespace braking_curve
