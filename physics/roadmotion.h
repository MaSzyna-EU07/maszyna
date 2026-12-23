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
// for, within the limits of the vehicle, and by the slope and the resistance of the rolling and the air. the driver decides once
// in a while (once a frame at the most, about 0.5 s of the simulation in the test mode), and the rule is applied in every step of
// the physics in between: the speed comes up to what the driver allows and no further, whatever the time to the next decision.
// the forces of the train model went on with the controllers as the driver left them, and a car whose .fiz gives it 82.4 kN for
// 580 kg (73a.fiz) went from standing to 26 km/h between two looks of its driver.
//
// the limits come from the mass and the top speed of the .fiz alone. the engines of the road vehicles are given one way in one
// .fiz and another in the next (a diesel with its gearbox in nl293.fiz and furgon.fiz, a tractive force alone, almost at random,
// in golf.fiz or 73a.fiz: 82.4 kN for a Fiat 126p) and aren't used
namespace road_motion {

// [m/s²] the most a light vehicle speeds up with, up to lightMass, and a heavy one (a bus, a lorry), from heavyMass on; in
// between the limit goes from one to the other with the mass. a little more than the AI asks for at the most, 2 m/s²
// (TController::control_braking_force()), for a car, and what a city bus gets away from a stop with
inline constexpr double lightAcceleration{2.5};
inline constexpr double heavyAcceleration{1.2};
// [m/s²] the most the engine pushes a light vehicle and a heavy one with at a low speed, in the lowest gear: more than it speeds
// up with on the flat, as it is what takes it up a hill. a car goes up 40 %, a bus or a lorry 20 %
inline constexpr double lightDrive{4.0};
inline constexpr double heavyDrive{2.0};
// [W/kg] the power of the engine for a kilogram of the vehicle, which holds the speeding up at higher speeds to Power / speed: a
// car of 1000-1200 kg has 45-55 kW, a city bus of 12 t 150-200 kW, a loaded lorry less still. with the resistance of the full
// model (physics::Vehicle::FrictionForce()) these give what the train model does for the AI where its engine is set up well, as
// for the bus of nl293.fiz: 0.6-0.7 m/s² between 20 and 70 km/h
inline constexpr double lightPower{45.0};
inline constexpr double heavyPower{12.0};
// [m/s²] the hardest braking of a light vehicle and of a heavy one: a full stop on dry asphalt is about 8 m/s² for a car and
// 5-6 m/s² for a bus or a lorry
inline constexpr double lightBraking{8.0};
inline constexpr double heavyBraking{5.5};
// [kg] the masses the limits go from the light ones to the heavy ones between
inline constexpr double lightMass{2000.0};
inline constexpr double heavyMass{10000.0};
// [m/s²] a vehicle the driver gives neither power nor the brakes to slows down by this more than by the slope and the resistance:
// the engine, braking it
inline constexpr double coasting{0.15};
// [m/s²] a vehicle the driver wants standing (no speed allowed) is braked to a stand with at least this, as the AI does by its
// stop-gap in TController::controlBrakingForceTrain()
inline constexpr double standBraking{2.0};
// [m/s] below this the power doesn't hold the speeding up any more, the grip of the tyres and the clutch do
inline constexpr double powerSpeed{1.0};

struct Limits {
	double acceleration{lightAcceleration}; // [m/s²] the most it speeds up with
	double drive{lightDrive}; // [m/s²] the most its engine pushes it with at a low speed
	double power{lightPower}; // [W/kg] the power of its engine for a kilogram of it
	double braking{lightBraking}; // [m/s²] the hardest it brakes with
	double speed{0.0}; // [m/s] its top speed
};

// the limits of a vehicle of Mass [kg] and the top speed Vmax [km/h]
Limits LimitsOf(double Mass, double Vmax);

// [m/s²] the most the engine pushes a vehicle going at Speed [m/s] with: by its power at speed, by the lowest gear below
double Traction(double Speed, Limits const &Limits);

// what the driver asks for, kept between its decisions
struct Demand {
	double speed{0.0}; // [m/s] the most it may speed up to, along its way; 0 when it is to stand
	double acceleration{0.0}; // [m/s²] what it asks for, the slope and the resistance in: speeding up when above 0, braking below
	bool power{false}; // whether the driver gives power: it asks to speed up and nothing stops it from doing it now
};

// what the driver of a road vehicle looks at when it decides whether to give power (TController::handRoadDemand())
struct Driver {
	bool engine{false}; // its engine runs
	bool asks{false}; // it asks to speed up (AccDesired above EU07_AI_NOACCELERATION)
	bool pressing{false}; // it presses the buffers
	bool waiting{false}; // it is told to wait with setting off: the warning of the closing doors and the time after (fActionTime below 0)
	bool doors{false}; // a door of the vehicle is open, or the permit to open one is on
};
// whether the driver gives power, as TController::increase_tractive_force() would: asked to speed up, with the doors closed and
// nothing to wait for. the speed doesn't count: Acceleration() takes it up to the speed allowed and holds it there, up a hill and
// down; a driver giving power only below it would let it coast between its decisions, and it would saw around that speed
bool GivesPower(Driver const &Driver);
// [m/s²] the acceleration of the next step of Dt [s] of a vehicle going at Speed [m/s] along its way (0 or more), Outside [m/s²]
// what the slope and the resistance of the rolling and the air give it along its way (below 0 uphill). the engine and the brakes
// make up for them as far as they can: the speed it gets to stays within the speed allowed when it speeds up, and doesn't go
// below 0 when it brakes or rolls; standing, it is held by its brakes, uphill or down
double Acceleration(double Speed, Demand const &Demand, Limits const &Limits, double Dt, double Outside = 0.0);

} // namespace road_motion
