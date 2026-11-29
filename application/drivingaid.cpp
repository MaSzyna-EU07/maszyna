/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/drivingaid.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <utility>

#include "utilities/utilities.h"

namespace driving_aid
{
namespace
{

void take_proximity_limit(speed_limit_inputs const &Inputs, int const Limit, speed_limit_ahead &Ahead)
{
	Ahead.limit = Limit;
	Ahead.distance = Inputs.proximity;
}

// the speed change ahead weighed against the speed after the end of the current limit: the lower of these two takes priority,
// otherwise the limit lasts at least until the current one ends
void weigh_proximity_limit(speed_limit_inputs const &Inputs, speed_limit_ahead &Ahead)
{
	auto const noactivespeedlimit{Inputs.last_distance < 0};
	auto const atproximity{min_speed(Inputs.schedule, static_cast<int>(Inputs.next_speed))};
	if (atproximity == Ahead.limit)
	{
		if (noactivespeedlimit)
			take_proximity_limit(Inputs, atproximity, Ahead);
		return;
	}
	if (atproximity < Ahead.limit)
	{
		// a limit ahead stricter than the current one is important enough to tell of; otherwise only if it lies after the end
		// of the current (lower) limit
		if (atproximity < Inputs.desired || Inputs.proximity > Ahead.distance)
			take_proximity_limit(Inputs, atproximity, Ahead);
		return;
	}
	// the proximity distance lies after the end of the current limit, told of only if there's no such limit
	if (noactivespeedlimit)
		take_proximity_limit(Inputs, atproximity, Ahead);
}

// a point of the table the hud tells of: the change of the speed of the track sets Last, the speed from there on
bool told_of(ahead_point const &Point, int &Last)
{
	if (Point.kind != ahead_kind::speed)
		return true;
	if (Point.speed < 0.0)
		return false;
	auto const speed{static_cast<int>(Point.speed)};
	auto const changed{speed != Last};
	Last = speed;
	return changed;
}

} // namespace

std::vector<ahead_point> points_ahead(std::vector<ahead_point> Table, double const Range, std::size_t const Count)
{
	std::ranges::stable_sort(Table, {}, &ahead_point::distance);
	std::vector<ahead_point> points;
	// the speed of the track from the last point passed on; -1: none passed, the first one ahead is told of
	int last{-1};
	for (auto &point : Table)
	{
		if (point.distance > Range || points.size() >= Count)
			break;
		if (point.distance <= 0.0)
		{
			if (point.kind == ahead_kind::speed && point.speed >= 0.0)
				last = static_cast<int>(point.speed);
			continue;
		}
		auto const repeated{point.event != nullptr && std::ranges::any_of(points, [&point](ahead_point const &Told) { return Told.event == point.event; })};
		if (repeated || false == told_of(point, last))
			continue;
		points.push_back(std::move(point));
	}
	return points;
}

control_hint split_control_hint(std::string_view const Hint)
{
	control_hint hint;
	auto const keys{Hint.ends_with(']') ? Hint.find(" [") : std::string_view::npos};
	hint.name = Hint.substr(0, keys);
	if (keys == std::string_view::npos)
		return hint;
	// "[a] [b]": the keys between the brackets
	auto rest{Hint.substr(keys + 1)};
	while (rest.size() >= 2 && rest.front() == '[')
	{
		auto const close{rest.find(']')};
		if (close == std::string_view::npos)
			break;
		hint.keys.emplace_back(rest.substr(1, close - 1));
		rest.remove_prefix(std::min(rest.size(), close + 2));
	}
	return hint;
}

countdown countdown_to(double const Now, double const Arrival, double const Departure, bool const At_stop)
{
	using enum countdown_kind;
	countdown result;
	auto at{Departure};
	if (At_stop)
		result.kind = departure;
	else if (Arrival >= 0.0)
	{
		result.kind = arrival;
		at = Arrival;
	}
	else
		result.kind = passing;
	if (at < 0.0)
		return {};
	auto minutes{at - Now};
	if (minutes < -720.0)
		minutes += 1440.0;
	else if (minutes > 720.0)
		minutes -= 1440.0;
	if (minutes <= 0.0)
		return {};
	result.seconds = minutes * 60.0;
	return result;
}

std::string countdown_text(double const Seconds)
{
	auto const whole{static_cast<long long>(std::ceil(std::max(Seconds, 0.0)))};
	if (whole >= 3600)
		return std::format("{}:{:02}:{:02}", whole / 3600, whole / 60 % 60, whole % 60);
	return std::format("{}:{:02}", whole / 60, whole % 60);
}

speed_limit_ahead next_speed_limit(speed_limit_inputs const &Inputs)
{
	auto const speedlimit{static_cast<int>(Inputs.desired)};
	speed_limit_ahead ahead{speedlimit, std::numeric_limits<double>::max()};
	// when the driver may not move, any next limit is irrelevant
	if (speedlimit == 0)
		return ahead;
	// first the speed change after the end of the current limit
	if (Inputs.last_distance > 0)
	{
		ahead.limit = min_speed(Inputs.schedule, static_cast<int>(Inputs.last_speed));
		ahead.distance = Inputs.last_distance;
	}
	weigh_proximity_limit(Inputs, ahead);
	// a current limit reaching beyond the line scanned: how long it is isn't known, nothing is told rather than something misleading
	if (ahead.distance >= Inputs.scan_range)
		ahead.limit = speedlimit;
	// nor is a 'limit' told of which is the vehicle ahead: the driver sets the proximity distance to its very distance then
	else if (Inputs.proximity == Inputs.obstacle) // NOSONAR: the same value copied, not the result of a calculation
		ahead.limit = speedlimit;
	return ahead;
}

} // namespace driving_aid
