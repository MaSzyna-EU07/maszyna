/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

// the simulation in frames of a fixed length with physics.fixedstep: the frames drawn come when they come, the frames of the simulation (the physics in its two steps of 10 ms, the cabs, the events, the clocks) every 20 ms of the
// simulation, so the simulation goes the same way at any frame rate. a vehicle is drawn between its poses before and after the last
// frame of the simulation, one such frame behind, so that its movement stays smooth
namespace simulation::fixed_step {

// the length of a frame of the simulation, seconds: two steps of the physics, as a drawn frame at 50 frames a second gives today
inline constexpr double frame { 0.02 };
// the most frames of the simulation in a drawn frame, at the time going at its own speed. a drawn frame longer than that (a hitch, a
// slow machine) leaves the rest in the accumulator, and the next ones catch up, so that one long frame doesn't make the next one
// longer still
inline constexpr int most_frames { 10 };
// the most time the accumulator keeps at the time going at its own speed, seconds: beyond it the simulation slows down rather than
// falling ever further behind
inline constexpr double most_lag { 1.0 };

// the frames of the simulation of a drawn frame
struct plan {
	int frames { 0 }; // frames of the simulation to run in this drawn frame
	double leftover { 0.0 }; // the time left in the accumulator for the drawn frames after it
};
// the frames of the simulation the time of the accumulator and of the drawn frame give. with the time sped up Timespeed times (the
// time acceleration of the simulation) the drawn frame brings that much more time, and both limits above are that much larger, so
// that the simulation keeps up with it; back at its own speed the accumulator keeps no more than most_lag again
plan plan_frames(double Accumulator, double Drawn, double Timespeed = 1.0);

// how far between its poses before and after the last frame of the simulation a vehicle is drawn, 0 to 1: one frame behind, with
// Leftover seconds waiting for the next frame
double drawn_fraction(double Leftover);

// the Leftover of drawn_fraction() for the moment a frame is drawn: what the accumulator keeps waiting for the next frame of the
// simulation, and the time gone by since the time of the drawn frame was taken, Since seconds of real time (the frames of the
// simulation run in it take that), going Timespeed times as fast (0 when paused). without it a drawn frame which runs a frame of
// the simulation is drawn at the moment its time was taken, which is that much before it's shown, and the vehicles step back and
// forth between the drawn frames with and without one
double drawn_leftover(double Leftover, double Since, double Timespeed);

// the pose of a vehicle: its place and its axes, the matrix turning its own coordinates into those of the world
struct pose {
	glm::dvec3 position { 0.0 };
	glm::dvec3 up { 0.0, 1.0, 0.0 };
	glm::dvec3 front { 0.0, 0.0, 1.0 };
	glm::dvec3 left { 1.0, 0.0, 0.0 };
	glm::dmat4 matrix { 1.0 };
};
// moves farther than this in a batch, metres, are no movement along the track (a vehicle put somewhere else), and aren't blended
inline constexpr double most_blended { 50.0 };
// the pose a Fraction of the way from Before to After: the place along the straight line, the turn along the shortest arc
pose blend(pose const &Before, pose const &After, double Fraction);
// a point of the world seen from a vehicle in the pose From, where it is when the vehicle is in the pose To: the camera in a cab
glm::dvec3 carry(glm::dvec3 const &Point, pose const &From, pose const &To);
// the way a vehicle went between the frame drawn before, where it was drawn at Last, and this one, where it is drawn at Drawn: what
// the velocities of the frame take (the motion blur, the temporal anti-aliasing). none for a vehicle put somewhere else
glm::dvec3 drawn_movement(glm::dvec3 const &Last, glm::dvec3 const &Drawn);

} // namespace simulation::fixed_step
