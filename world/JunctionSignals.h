/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <span>
#include <vector>

#include <glm/glm.hpp>

// the traffic lights of a junction of roads (junction_node, world/Road.h): which roads have the green light together, worked out of
// the way the roads leave, and what each of them shows at a given time. the lights go by a fixed program, whatever the traffic.
//
// the times are those usual on the polish roads (3 s of yellow, 1 s of red and yellow); they weren't checked against the
// regulation on the signs and signals
namespace junction_signals {

enum class Aspect
{
	red,
	redYellow,
	green,
	yellow,
	flashingYellow // at night: the signs say who goes first
};

// [s]
inline constexpr double redYellowTime{1.0};
inline constexpr double yellowTime{3.0};
// [s] all the roads have the red light for this long after the yellow one, for the junction to clear
inline constexpr double clearanceTime{2.0};
// [s] at the end of the night all the roads have the yellow light, then the red one, before the program starts
inline constexpr double openingTime{yellowTime + clearanceTime};
// the hours the yellow lights flash between
inline constexpr int nightStart{22};
inline constexpr int nightEnd{6};
// [s] the green light: what a new junction gets, and the limits of it
inline constexpr float usualGreen{20.f};
inline constexpr float shortestGreen{5.f};
inline constexpr float longestGreen{120.f};

// a road of the junction
struct Arm
{
	glm::dvec2 direction{0.0, 1.0}; // the way out of the junction, seen from above, of the length of 1
	int incoming{0}; // lanes leading into the junction
	int outgoing{0};
	int leftOnly{0}; // of the lanes leading in, the ones only the left turn can be made from
};

struct Program
{
	std::vector<int> phases; // for each road the phase it has the green light in, -1 for a road nobody comes in by
	std::vector<int> leftPhases; // the same for the lanes only the left turn can be made from
	std::vector<double> greens; // [s] of each phase
};

// how long after the start of the program of that day it is, by the time of the day [s]: the programs start at nightEnd, after openingTime,
// so a time before that is below 0. the lights go by the clock alone: a game saved and loaded finds them as they were
double ProgramTime(double SecondOfDay);
// the roads facing each other have the green light together, any other road on its own. where a lane of theirs only turns left, across
// the way of the road facing it, such lanes have the red light then, and a shorter phase of their own next
Program MakeProgram(std::span<Arm const> Arms, double Green);
// [s] how long it takes the lights to go through all the phases
double CycleOf(Program const &Program);
// whether the yellow lights flash at that hour of the day
bool AtNight(int Hour);
// what the road shows Time [s] after the start of the program, a time before it being the end of the night (openingTime). where all the
// traffic is in one phase the light stays green
Aspect AspectOf(Program const &Program, std::size_t Arm, double Time);
// the same with the night taken into account: the yellow light flashes then, whatever the program
Aspect AspectOf(Program const &Program, std::size_t Arm, double Time, bool Night);
// the same for the lanes only the left turn can be made from
Aspect LeftAspectOf(Program const &Program, std::size_t Arm, double Time, bool Night);
// whether a vehicle Distance [m] short of the line going at Speed [m/s] is too close to stop, asked once, at the first look after the green light: one
// which has begun to brake would seem too close later
bool TooCloseToStop(double Distance, double Speed);

// whether the traffic lights hold the first vehicle of a lane
class Watch
{
  public:
	// what it goes by from one look to the next, for a saved game
	struct State
	{
		bool closed{false};
		bool decided{false}; // whether to go on, at the first look after the green light
		bool passing{false}; // it goes on, though the green light is over
		double redTime{0.0}; // [s] how long the red light is on
		bool operator==(State const &) const = default;
	};
	// another vehicle is the first one now. it was told of the yellow light behind the one before it, so it isn't let go on
	void NewVehicle();
	// Elapsed [s] since the last look, the vehicle Distance [m] short of the line, going at Speed [m/s]. Waited: it stood on the line
	// through the green light, for the others to pass
	void Look(Aspect Shown, double Elapsed, double Distance, double Speed, bool Waited);
	bool Closed() const
	{
		return state.closed;
	}
	// it goes on, though the green light is over: the other roads wait for it, whatever their lights show
	bool Passing() const
	{
		return state.passing;
	}
	State const &Kept() const
	{
		return state;
	}
	void Restore(State const &Saved)
	{
		state = Saved;
	}

  private:
	State state;
};
// what a junction goes by from one look at the traffic of a lane leading in to the next, for a saved game: of the first vehicle of the lane,
// and the order the drivers on it have
struct LaneMemory
{
	double velocity{-1.0}; // [km/h] of the order. 0: stop at the line, -1: no limit
	int sign{0}; // of the order (road_order::sign_kind)
	bool alone{false}; // the first vehicle goes on, the order is for the ones behind it
	bool blocked{false}; // it's told to wait
	bool committed{false}; // it was let through, the others wait for it
	bool stopped{false}; // it made its stop at the stop sign
	double waited{0.0}; // [s] how long it's been standing there
	double idle{0.0}; // [s] how long it's been standing there since it was let through
	Watch::State light;
	bool operator==(LaneMemory const &) const = default;
};
// for each road whether it's a part of the main road through the junction: of the pairs of roads facing each other the one with the
// most lanes, the first of equal ones; with no such pair the road with the most lanes
std::vector<bool> MainArms(std::span<Arm const> Arms);

} // namespace junction_signals
