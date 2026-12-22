/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// physics.roadsimple: a road vehicle the AI drives with nobody in it goes by a light model instead of the forces of the train
// model (the engine, the brake pneumatics, the couplers, the circuits): its speed changes along the road by what its driver asks
// for, within the limits of the vehicle. the driver decides once in a while (once a frame at the most, about 0.5 s of the
// simulation in the test mode), and the rule is applied in every step of the physics in between: the speed comes up to what the
// driver allows and no further, whatever the time to the next decision. the forces of the train model went on with the
// controllers as the driver left them, and a car whose .fiz gives it 82.4 kN for 580 kg (73a.fiz) went from standing to 26 km/h
// between two looks of its driver.
//
// the limits come from the mass and the top speed of the .fiz alone. Ftmax, which the road vehicles were given almost at random
// (82.4 kN for a Fiat 126p and a Clio, 0.8 kN in the SVN data), and the engines of the diesel ones aren't used
namespace road_motion {

// [m/s²] the most a light vehicle speeds up with, up to lightMass, and a heavy one (a bus, a lorry), from heavyMass on; in
// between the limit goes from one to the other with the mass. about what a small car does from standing (0-100 km/h in 10 s is
// 2.8 m/s²) and a loaded city bus (1.0-1.5 m/s²); the AI asks for 2 m/s² at most anyway (TController::control_braking_force())
inline constexpr double lightAcceleration{3.0};
inline constexpr double heavyAcceleration{1.2};
// [m/s²] the hardest braking of a light vehicle and of a heavy one: a full stop on dry asphalt is about 8 m/s² for a car and
// 5-6 m/s² for a bus or a lorry
inline constexpr double lightBraking{8.0};
inline constexpr double heavyBraking{5.5};
// [kg] the masses the limits go from the light ones to the heavy ones between
inline constexpr double lightMass{2000.0};
inline constexpr double heavyMass{10000.0};
// [m/s²] a vehicle the driver gives neither power nor the brakes to slows down by this: the rolling and the engine
inline constexpr double coasting{0.3};
// [m/s²] a vehicle the driver wants standing (no speed allowed) is braked to a stand with at least this, as the AI does by its
// stop-gap in TController::controlBrakingForceTrain()
inline constexpr double standBraking{2.0};

struct Limits {
	double acceleration{lightAcceleration}; // [m/s²] the most it speeds up with from standing
	double braking{lightBraking}; // [m/s²] the hardest it brakes with
	double speed{0.0}; // [m/s] its top speed
};

// the limits of a vehicle of Mass [kg] and the top speed Vmax [km/h]
Limits LimitsOf(double Mass, double Vmax);

// what the driver asks for, kept between its decisions
struct Demand {
	double speed{0.0}; // [m/s] the most it may speed up to, along its way; 0 when it is to stand
	double acceleration{0.0}; // [m/s²] what it asks for: speeding up when above 0, braking below
	bool power{false}; // whether the driver gives power: it asks to speed up and nothing stops it from doing it now
};

// [m/s²] the acceleration of the next step of Dt [s] of a vehicle going at Speed [m/s] along its way (0 or more): the speed it
// gets to stays within the speed allowed when it speeds up, and doesn't go below 0 when it brakes or rolls
double Acceleration(double Speed, Demand const &Demand, Limits const &Limits, double Dt);

} // namespace road_motion
