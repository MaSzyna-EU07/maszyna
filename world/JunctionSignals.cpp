/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/JunctionSignals.h"

#include <algorithm>
#include <cmath>
#include <optional>

namespace junction_signals
{

namespace
{

// roads are taken to face each other when they're at least this far from leaving the same way: the cosine of 135 degrees
constexpr double facingCosine{-0.7071};
// a driver of the game takes this long to brake [s], brakes this hard at the most for a yellow light [m/s²] and stops this far short of the
// line [m]. one who can't stop within that goes on
constexpr double reactionTime{1.0};
constexpr double usualBraking{3.0};
constexpr double usualGap{2.0};

// of the roads not taken yet the one which faces the given one the most
std::optional<std::size_t> facingArm(std::span<Arm const> const arms, std::size_t const arm, std::vector<int> const &taken)
{
	std::optional<std::size_t> result;
	auto best{facingCosine};
	for (std::size_t other = 0; other < arms.size(); ++other)
	{
		if (other == arm || taken[other] >= 0)
		{
			continue;
		}
		if (auto const cosine{glm::dot(arms[arm].direction, arms[other].direction)}; cosine <= best)
		{
			best = cosine;
			result = other;
		}
	}
	return result;
}

// the roads put in groups of one or of two facing each other, numbered from 0. skipClosed: the ones nobody comes in by are left out, at -1
std::vector<int> groupsOf(std::span<Arm const> const arms, bool const skipClosed, int &count)
{
	std::vector groups(arms.size(), -1);
	count = 0;
	for (std::size_t arm = 0; arm < arms.size(); ++arm)
	{
		if (groups[arm] >= 0 || (skipClosed && arms[arm].incoming < 1))
		{
			continue;
		}
		groups[arm] = count;
		if (auto const facing{facingArm(arms, arm, groups)}; facing.has_value() && false == (skipClosed && arms[*facing].incoming < 1))
		{
			groups[*facing] = count;
		}
		++count;
	}
	return groups;
}

// the green light of the lanes turning left, of that of the other lanes
constexpr double leftShare{0.5};

double phaseTime(double const green)
{
	return redYellowTime + green + yellowTime + clearanceTime;
}

// whether the lanes turning left from the roads of the group are to have a phase of their own: they'd cross the way of the road facing
// theirs, and there's something else to let go first
bool wantsLeftPhase(std::span<Arm const> const arms, std::vector<int> const &groups, int const group)
{
	auto roads{0};
	auto left{0};
	auto other{0};
	for (std::size_t arm = 0; arm < arms.size(); ++arm)
	{
		if (groups[arm] == group)
		{
			++roads;
			left += arms[arm].leftOnly;
			other += arms[arm].incoming - arms[arm].leftOnly;
		}
	}
	return roads > 1 && left > 0 && other > 0;
}

// what the phase shows Time [s] after the start of the program
Aspect aspectOfPhase(Program const &program, int const phase, double const Time)
{
	using enum Aspect;
	if (phase < 0)
	{
		return red;
	}
	if (Time < 0.0)
	{
		return Time < -clearanceTime ? yellow : red;
	}
	if (program.greens.size() < 2)
	{
		return green;
	}
	auto time{std::fmod(Time, CycleOf(program))};
	for (int before = 0; before < phase; ++before)
	{
		time -= phaseTime(program.greens[before]);
	}
	auto const lit{redYellowTime + program.greens[phase]};
	if (time < 0.0 || time >= lit + yellowTime)
	{
		return red;
	}
	if (time < redYellowTime)
	{
		return redYellow;
	}
	return time < lit ? green : yellow;
}

int phaseOf(std::vector<int> const &phases, std::size_t const arm)
{
	return arm < phases.size() ? phases[arm] : -1;
}

} // namespace

Program MakeProgram(std::span<Arm const> const Arms, double const Green)
{
	Program result;
	auto const usual{std::clamp(Green, static_cast<double>(shortestGreen), static_cast<double>(longestGreen))};
	auto count{0};
	auto const groups{groupsOf(Arms, true, count)};
	result.phases = groups;
	result.leftPhases = groups;
	for (int group = 0; group < count; ++group)
	{
		auto const phase{static_cast<int>(result.greens.size())};
		auto const left{wantsLeftPhase(Arms, groups, group)};
		for (std::size_t arm = 0; arm < groups.size(); ++arm)
		{
			if (groups[arm] == group)
			{
				result.phases[arm] = phase;
				result.leftPhases[arm] = (left ? phase + 1 : phase);
			}
		}
		result.greens.emplace_back(usual);
		if (left)
		{
			result.greens.emplace_back(std::max(static_cast<double>(shortestGreen), leftShare * usual));
		}
	}
	return result;
}

double CycleOf(Program const &Program)
{
	auto result{0.0};
	for (auto const green : Program.greens)
	{
		result += phaseTime(green);
	}
	return result;
}

double ProgramTime(double const SecondOfDay)
{
	return SecondOfDay - nightEnd * 3600.0 - openingTime;
}

bool AtNight(int const Hour)
{
	return Hour >= nightStart || Hour < nightEnd;
}

Aspect AspectOf(Program const &Program, std::size_t const Arm, double const Time)
{
	return aspectOfPhase(Program, phaseOf(Program.phases, Arm), Time);
}

Aspect AspectOf(Program const &Program, std::size_t const Arm, double const Time, bool const Night)
{
	return Night && phaseOf(Program.phases, Arm) >= 0 ? Aspect::flashingYellow : AspectOf(Program, Arm, Time);
}

Aspect LeftAspectOf(Program const &Program, std::size_t const Arm, double const Time, bool const Night)
{
	auto const phase{phaseOf(Program.leftPhases, Arm)};
	return Night && phase >= 0 ? Aspect::flashingYellow : aspectOfPhase(Program, phase, Time);
}

bool TooCloseToStop(double const Distance, double const Speed)
{
	return Speed > 0.0 && Distance < Speed * reactionTime + Speed * Speed / (2.0 * usualBraking) + usualGap;
}

void Watch::NewVehicle()
{
	state.passing = false;
}

void Watch::Look(Aspect const Shown, double const Elapsed, double const Distance, double const Speed, bool const Waited)
{
	using enum Aspect;
	if (Shown == green || Shown == flashingYellow)
	{
		*this = {};
		return;
	}
	// the first look may come under the red light already: a game just loaded, a junction made anew
	if (false == state.decided)
	{
		state.decided = true;
		state.passing = Waited || TooCloseToStop(Distance, Speed);
	}
	state.redTime = (Shown == Aspect::red ? state.redTime + Elapsed : 0.0);
	// one let go on which hasn't set off by the time the other roads are let in stays
	auto const late{(Shown == redYellow || state.redTime >= clearanceTime) && Speed < 0.5};
	state.passing = state.passing && false == late;
	state.closed = false == state.passing;
}

std::vector<bool> MainArms(std::span<Arm const> const Arms)
{
	auto count{0};
	auto const groups{groupsOf(Arms, false, count)};
	auto main{-1};
	auto mainpaired{false};
	auto mainlanes{0};
	for (int group = 0; group < count; ++group)
	{
		auto lanes{0};
		for (std::size_t arm = 0; arm < Arms.size(); ++arm)
		{
			lanes += (groups[arm] == group ? Arms[arm].incoming + Arms[arm].outgoing : 0);
		}
		auto const paired{std::ranges::count(groups, group) > 1};
		if (main < 0 || (paired && false == mainpaired) || (paired == mainpaired && lanes > mainlanes))
		{
			main = group;
			mainpaired = paired;
			mainlanes = lanes;
		}
	}
	std::vector<bool> result(Arms.size(), false);
	for (std::size_t arm = 0; arm < Arms.size(); ++arm)
	{
		result[arm] = (groups[arm] == main);
	}
	return result;
}

} // namespace junction_signals
