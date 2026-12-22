/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the AI driver of a road vehicle behind another one going the same way: the speed it may go at and the braking it needs
// to keep its distance. the rules of the AI made for trains (TController::adjust_desired_speed_for_obstacles()) let a car
// go at 40 km/h within 100 m of a slower one and began to brake 50 m short of it whatever the speeds: a car at 70 km/h
// came into one at 27 km/h, which the road collisions (physics.collisions.road) make wrecks of.
//
// the numbers are those of the car following models (the Intelligent Driver Model, Treiber, Hennecke, Helbing, Phys. Rev. E
// 62, 1805, 2000: a jam distance of 2 m, a time gap of 1.5 s, a comfortable braking of about 2 m/s²); they were not checked
// against the paper. the Polish traffic code asks for the distance that avoids a collision when the one ahead brakes or
// stops (art. 19 ust. 2 pkt 3 PoRD) and gives no number outside the motorways
namespace car_following {

// [m] the room left to the one ahead when both stand, bumper to bumper
inline constexpr double standstillGap{2.0};
// [s] the time behind the one ahead the driver keeps at its speed
inline constexpr double timeGap{1.5};
// [m/s²] the braking of an ordinary slowing down, which the speed it may go at is reckoned with
inline constexpr double comfortableBraking{2.0};
// [m/s²] the hardest the driver brakes with to miss the one ahead, short of a full stop on dry asphalt (about 8 m/s²)
inline constexpr double hardestBraking{6.0};
// [m/s²] the driver doesn't brake for less than this, the car rolls
inline constexpr double leastBraking{0.3};
// [m/s²] the hardest the driver speeds up with: a small car from 0 to 50 km/h in about 5 s. the AI holds the traction of a
// road vehicle to it (physics::Vehicle::AccelerationCap()), as it decides once a frame, which is half a second in the test mode
inline constexpr double briskAcceleration{3.0};
// [m] within this of the one ahead a driver keeps an eye on it while either moves (TController looks around every 0.1 s
// instead of every 2 s)
inline constexpr double watchDistance{50.0};

struct Advice {
	double velocity{0.0}; // [km/h] the most the car may go at now
	double acceleration{0.0}; // [m/s²] the braking it needs, negative; 0 when it needs none
};

// a road vehicle going at Own [km/h], Gap [m] (between the ends facing each other) behind one going at Ahead [km/h] the same way
Advice Follow(double Own, double Ahead, double Gap);

} // namespace car_following
