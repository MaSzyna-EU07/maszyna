/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorPhotoPlan.hpp"
#include "utilities/stepped.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>

namespace photo_plan
{

namespace
{

// the weight of a point led along something else, not seen itself
constexpr double kLedWeight{0.02};
// radians: two straights turning no more than that go on one into the other
constexpr double kBarely{0.0004};
// radians: a turn that small is laid with the largest radius which keeps within so many metres of the points
constexpr double kLittleTurn{0.02};
constexpr double kKeeps{0.06};
// the transitions tried, m, and the radii, m
constexpr double kLongestTransition{200.0};
constexpr double kTransitionStep{10.0};
constexpr double kLeastRadius{140.0};
constexpr double kMostRadius{60000.0};
// how many curves a stretch between two straights is cut into at most
constexpr int kCuts{4};
// m: the end of a track further off its straight than this bends off it
constexpr double kTailOff{0.2};
// a straight shorter than that between two curves turning the same way may be a piece of one curve: taken out where one curve keeps to the
// points nearly as well as the two did
constexpr double kDoubtful{250.0};
constexpr double kNearlyAsWell{1.35};
// points to either side whose middle one tells how far the photo lies off; m, at most; and m from a track others lie off alike
constexpr std::size_t kAbout{20};
constexpr double kLaidOff{0.6};
constexpr double kSamePhoto{80.0};
// a track moved aside, as where two tracks widen from 4 m apart to 4.5 m or 4.75 m at a station: looked for every so many metres within
// so many metres to either side; over how many metres it may move
constexpr double kShiftStep{20.0};
constexpr double kShiftWindow{300.0};
constexpr std::array kShiftLengths{60.0, 100.0, 150.0, 200.0, 250.0, 300.0};
// m aside at least and at most; m the points lie off it, and what share of what they lie off one straight or one wide curve, at most
constexpr double kShiftLeast{0.2};
constexpr double kShiftMost{4.0};
constexpr double kShiftFits{0.045};
constexpr double kShiftBetter{0.5};
// m of straight left on either side of it at least; radians the two may run apart
constexpr double kShiftBeside{80.0};
constexpr double kShiftTurn{0.01};
// a straight disturbed over no more metres than that goes on as the same one: radians it may turn by, m it may lie beside
constexpr double kDisturbed{300.0};
constexpr double kSameLine{0.002};
constexpr double kSameLineOff{0.1};
// m the points under a turnout may lie off a straight, one sigma and the worst, and may bow: its own rails and frog lead them astray more
// than a plain track does. Two turnouts no further apart than that lie on one straight, and that much is left for the curve beside them
constexpr double kHeldNoise{0.09};
constexpr double kHeldWorst{0.35};
constexpr double kHeldBow{0.08};
constexpr double kForcedMore{3.0};
constexpr double kHeldTogether{25.0};
constexpr double kHeldBeside{25.0};

using points = std::vector<photo_follow::point>;

glm::dvec2 left_of(glm::dvec2 const &Way)
{
	return {-Way.y, Way.x};
}

double cross(glm::dvec2 const &A, glm::dvec2 const &B)
{
	return A.x * B.y - A.y * B.x;
}

double weight_of(photo_follow::point const &Point)
{
	return Point.led ? kLedWeight : 1.0;
}

// the straight through the points First to Last, and how they bow off it
struct line_fit
{
	glm::dvec2 middle{0.0};
	glm::dvec2 way{0.0, 1.0};
	double rms{0.0};
	double worst{0.0};
	double bow{0.0};
};

line_fit fit_line(points const &Axis, std::size_t const First, std::size_t const Last)
{
	line_fit fit;
	double weight{0.0};
	for (auto i = First; i <= Last; ++i)
	{
		fit.middle += weight_of(Axis[i]) * Axis[i].position;
		weight += weight_of(Axis[i]);
	}
	fit.middle /= weight;
	double xx{0.0};
	double xy{0.0};
	double yy{0.0};
	for (auto i = First; i <= Last; ++i)
	{
		auto const from{Axis[i].position - fit.middle};
		auto const w{weight_of(Axis[i])};
		xx += w * from.x * from.x;
		xy += w * from.x * from.y;
		yy += w * from.y * from.y;
	}
	auto const angle{0.5 * std::atan2(2.0 * xy, xx - yy)};
	fit.way = {std::cos(angle), std::sin(angle)};
	if (glm::dot(fit.way, Axis[Last].position - Axis[First].position) < 0.0)
		fit.way = -fit.way;
	// what's left across, and of it the part a parabola takes
	auto const half{std::max(1.0, 0.5 * glm::distance(Axis[Last].position, Axis[First].position))};
	double squares{0.0};
	double qq{0.0};
	double qy{0.0};
	double q1{0.0};
	for (auto i = First; i <= Last; ++i)
	{
		auto const t{glm::dot(Axis[i].position - fit.middle, fit.way) / half};
		q1 += weight_of(Axis[i]) * t * t;
	}
	q1 /= weight;
	for (auto i = First; i <= Last; ++i)
	{
		auto const from{Axis[i].position - fit.middle};
		auto const w{weight_of(Axis[i])};
		auto const off{glm::dot(from, left_of(fit.way))};
		auto const t{glm::dot(from, fit.way) / half};
		auto const q{t * t - q1};
		squares += w * off * off;
		qq += w * q * q;
		qy += w * q * off;
		if (false == Axis[i].led)
			fit.worst = std::max(fit.worst, std::abs(off));
	}
	fit.rms = std::sqrt(squares / weight);
	fit.bow = qq > 1e-12 ? std::abs(qy / qq) : 0.0;
	return fit;
}

bool is_straight(points const &Axis, std::size_t const First, std::size_t const Last, settings const &Settings)
{
	auto const length{Axis[Last].along - Axis[First].along};
	auto const fit{fit_line(Axis, First, Last)};
	return fit.rms <= std::min(0.09, Settings.noise + Settings.drift * length) && fit.worst <= 4.0 * std::min(0.09, Settings.noise + Settings.drift * length) &&
	       fit.bow <= Settings.bow + 2.0 * Settings.drift * length;
}

struct range
{
	std::size_t first{0};
	std::size_t last{0};
};

// the longest straight among the points First to Last: from each point on as far as they go on straight, looked further only where it
// would be longer than the longest so far
std::optional<range> longest(points const &Axis, range const &Within, settings const &Settings)
{
	std::optional<range> best;
	auto length{Settings.least};
	for (auto first = Within.first; first + 3 <= Within.last; ++first)
	{
		if (Axis[Within.last].along - Axis[first].along < length)
			break;
		// the first point far enough on, then on from there with longer steps, back to the last one that held
		auto last{first + 3};
		while (last < Within.last && Axis[last].along - Axis[first].along < length)
			++last;
		if (Axis[last].along - Axis[first].along < length || false == is_straight(Axis, first, last, Settings))
			continue;
		std::size_t step{8};
		while (step > 0)
		{
			auto const next{std::min(Within.last, last + step)};
			if (next > last && is_straight(Axis, first, next, Settings))
			{
				last = next;
				step *= 2;
			}
			else
				step = next == last ? 0 : step / 2;
		}
		length = Axis[last].along - Axis[first].along + 1e-6;
		best = range{first, last};
	}
	return best;
}

void straights_in(points const &Axis, range const &Within, settings const &Settings, std::vector<range> &Out)
{
	auto const found{longest(Axis, Within, Settings)};
	if (false == found.has_value())
		return;
	if (found->first > Within.first)
		straights_in(Axis, {Within.first, found->first}, Settings, Out);
	Out.push_back(*found);
	if (found->last < Within.last)
		straights_in(Axis, {found->last, Within.last}, Settings, Out);
}

straight straight_of(points const &Axis, range const &Of)
{
	auto const fit{fit_line(Axis, Of.first, Of.last)};
	straight result;
	result.direction = fit.way;
	result.origin = fit.middle + fit.way * glm::dot(Axis[Of.first].position - fit.middle, fit.way);
	result.from = Axis[Of.first].along;
	result.to = Axis[Of.last].along;
	result.rms = fit.rms;
	return result;
}

// the shape of a curve between two straights: from the tangent into the arc and out again, as offsets from its vertex
struct curve_shape
{
	double tangent{0.0};    // m from the vertex to its ends
	double transition{0.0};
	double arc{0.0};
	double curvature{0.0};
	double length() const { return 2.0 * transition + arc; }
};

curve_shape shape_of(double const Deflection, double const Radius, double const Transition)
{
	curve_shape shape;
	auto const turn{std::abs(Deflection)};
	// no longer than what the two transitions turn by themselves
	shape.transition = std::min(Transition, 0.999 * turn * Radius);
	shape.arc = turn * Radius - shape.transition;
	shape.curvature = 1.0 / Radius;
	auto const l{shape.transition};
	auto const p{l * l / (24.0 * Radius)};
	auto const q{0.5 * l - l * l * l / (240.0 * Radius * Radius)};
	shape.tangent = (Radius + p) * std::tan(0.5 * turn) + q;
	return shape;
}

// along the curve from its start in steps, the way turning by its curvature
template <typename Taker_>
void walk(curve_shape const &Shape, glm::dvec2 At, glm::dvec2 const &Way, double const Side, double const Step, Taker_ const &Taker)
{
	auto angle{std::atan2(Way.y, Way.x)};
	auto const length{Shape.length()};
	auto const steps{std::max(2, static_cast<int>(std::ceil(length / Step)))};
	auto const ds{length / steps};
	auto const curvature_at = [&Shape, length](double const S) {
		if (Shape.transition <= 1e-9)
			return Shape.curvature;
		return Shape.curvature * std::clamp(std::min(S, length - S) / Shape.transition, 0.0, 1.0);
	};
	Taker(At, 0.0, Side * curvature_at(0.0));
	for (int i = 0; i < steps; ++i)
	{
		auto const s{i * ds};
		auto const middle{angle + 0.5 * ds * Side * curvature_at(s + 0.25 * ds)};
		At += ds * glm::dvec2{std::cos(middle), std::sin(middle)};
		angle += ds * Side * curvature_at(s + 0.5 * ds);
		Taker(At, s + ds, Side * curvature_at(s + ds));
	}
}

struct departure
{
	double rms{0.0};
	double worst{0.0};
};

// two straights and the points between them, from a place along the axis to another, which a curve is looked for to follow
struct bend_between
{
	points const &axis;
	straight const &before;
	straight const &after;
	double from{0.0};
	double to{0.0};
	glm::dvec2 vertex{0.0};
	double deflection{0.0};

	// how far the points lie off the two straights and the curve between them
	departure off(double Radius, double Transition) const;
	// the radius which follows them best with such transitions
	double radius_for(double Transition) const;
};

departure bend_between::off(double const Radius, double const Transition) const
{
	auto const shape{shape_of(deflection, Radius, Transition)};
	auto const start{vertex - before.direction * shape.tangent};
	std::vector<glm::dvec2> line;
	walk(shape, start, before.direction, deflection > 0.0 ? 1.0 : -1.0, 2.0, [&line](glm::dvec2 const &At, double, double) { line.push_back(At); });
	auto const end{vertex + after.direction * shape.tangent};
	departure result;
	double weight{0.0};
	std::size_t hint{0};
	auto const off_line = [&line, &hint](glm::dvec2 const &Point) {
		while (hint + 2 < line.size() && glm::distance(line[hint + 1], Point) < glm::distance(line[hint], Point))
			++hint;
		auto nearest{std::numeric_limits<double>::max()};
		for (auto k = hint > 0 ? hint - 1 : 0; k < std::min(line.size() - 1, hint + 2); ++k)
		{
			auto const run{line[k + 1] - line[k]};
			auto const t{std::clamp(glm::dot(Point - line[k], run) / std::max(glm::dot(run, run), 1e-12), 0.0, 1.0)};
			nearest = std::min(nearest, glm::distance(Point, line[k] + run * t));
		}
		return nearest;
	};
	for (auto const &point : axis)
	{
		if (point.along < from || point.along > to)
			continue;
		double aside{0.0};
		if (glm::dot(point.position - start, before.direction) <= 0.0)
			aside = cross(before.direction, point.position - start);
		else if (glm::dot(point.position - end, after.direction) >= 0.0)
			aside = cross(after.direction, point.position - end);
		else
			aside = off_line(point.position);
		auto const w{weight_of(point)};
		result.rms += w * aside * aside;
		weight += w;
		if (false == point.led)
			result.worst = std::max(result.worst, std::abs(aside));
	}
	result.rms = weight > 0.0 ? std::sqrt(result.rms / weight) : 0.0;
	return result;
}

double bend_between::radius_for(double const Transition) const
{
	// the best of some radii, then closer round it
	auto low{std::log(kLeastRadius)};
	auto high{std::log(kMostRadius)};
	for (int round = 0; round < 4; ++round)
	{
		auto const count{round == 0 ? 24 : 8};
		auto nearest{low};
		auto least{std::numeric_limits<double>::max()};
		for (int i = 0; i <= count; ++i)
		{
			auto const at{low + (high - low) * i / count};
			if (auto const rms{off(std::exp(at), Transition).rms}; rms < least)
			{
				least = rms;
				nearest = at;
			}
		}
		auto const step{(high - low) / count};
		low = nearest - step;
		high = nearest + step;
	}
	return std::exp(0.5 * (low + high));
}

// the curve between two straights following the points best: the transitions in steps, for each the radius
std::optional<curve> curve_between(points const &Axis, straight const &Before, straight const &After)
{
	auto const turn{std::atan2(cross(Before.direction, After.direction), glm::dot(Before.direction, After.direction))};
	if (std::abs(turn) < kBarely)
		return std::nullopt;
	auto const across{cross(Before.direction, After.direction)};
	auto const vertex{Before.origin + Before.direction * (cross(After.origin - Before.origin, After.direction) / across)};
	// from the last metres of the one straight to the first of the other
	bend_between const bend{Axis, Before, After, std::max(Before.from, Before.to - 40.0), std::min(After.to, After.from + 40.0), vertex, turn};
	curve best;
	best.vertex = vertex;
	best.deflection = turn;
	best.rms = std::numeric_limits<double>::max();
	// the vertex lies between them, or they don't meet by a curve
	if (glm::dot(vertex - Before.origin, Before.direction) < 0.0 || glm::dot(After.origin + After.direction * After.length() - vertex, After.direction) < 0.0)
		return std::nullopt;
	for (auto const transition : stepped(0.0, kLongestTransition, kTransitionStep))
	{
		auto const radius{bend.radius_for(transition)};
		auto const off{bend.off(radius, transition)};
		// a longer transition only where the points tell it
		if (off.rms < best.rms - 0.001)
		{
			best.radius = radius;
			best.transition = shape_of(turn, radius, transition).transition;
			best.rms = off.rms;
			best.worst = off.worst;
		}
	}
	// where the track hardly turns the points tell little of the radius: the largest one which keeps to them as well, on no more than half
	// of the shorter straight
	if (std::abs(turn) < kLittleTurn)
	{
		auto const room{0.5 * std::min(std::max(Before.length(), 10.0), std::max(After.length(), 10.0))};
		for (auto const radius : scaled(best.radius * 1.2, kMostRadius, 1.2))
		{
			auto const off{bend.off(radius, 0.0)};
			if (off.worst > std::max(best.worst, kKeeps) || shape_of(turn, radius, 0.0).tangent > room)
				break;
			best.radius = radius;
			best.transition = 0.0;
			best.rms = off.rms;
			best.worst = off.worst;
		}
	}
	return best;
}

// where a stretch between two straights is cut in two: a short straight put in, the tangent of the track there
straight tangent_at(points const &Axis, std::size_t const Index)
{
	auto const first{Index >= 2 ? Index - 2 : 0};
	auto const last{std::min(Axis.size() - 1, Index + 2)};
	auto result{straight_of(Axis, {first, last})};
	auto const at{result.origin + result.direction * glm::dot(Axis[Index].position - result.origin, result.direction)};
	result.origin = at;
	result.from = Axis[Index].along;
	result.to = Axis[Index].along;
	result.seen = false;
	return result;
}

std::size_t index_at(points const &Axis, double const Along)
{
	return std::min(static_cast<std::size_t>(std::ranges::lower_bound(Axis, Along, {}, &photo_follow::point::along) - Axis.begin()), Axis.size() - 1);
}

// whether the points under a turnout, or under several, are a straight as far as its own rails let them tell
bool holds(points const &Axis, range const &One, settings const &Settings)
{
	auto const fit{fit_line(Axis, One.first, One.last)};
	auto const is_forced{std::ranges::any_of(Settings.forced, [&Axis, &One](std::pair<double, double> const &Other) { return Other.first < Axis[One.last].along && Other.second > Axis[One.first].along; })};
	auto const more{is_forced ? kForcedMore : 1.0};
	return fit.rms <= kHeldNoise * more && fit.worst <= kHeldWorst * more && fit.bow <= kHeldBow * more;
}

// the straights the turnouts lie on, those close together on one
std::vector<range> held_by(points const &Axis, settings const &Settings)
{
	auto turnouts{Settings.turnouts};
	std::ranges::sort(turnouts);
	std::vector<range> held;
	for (auto const &[from, to] : turnouts)
	{
		range const one{index_at(Axis, from), index_at(Axis, to)};
		if (one.last < one.first + 3 || false == holds(Axis, one, Settings))
			continue;
		if (false == held.empty() && Axis[one.first].along - Axis[held.back().last].along < kHeldTogether)
			if (range const both{held.back().first, std::max(held.back().last, one.last)}; holds(Axis, both, Settings))
			{
				held.back() = both;
				continue;
			}
		if (held.empty() || one.first > held.back().last)
			held.push_back(one);
	}
	return held;
}

// what's left of a straight with another one held in its place there: all of it, or the parts long enough before and after
void keep_beside(points const &Axis, range const &Straight, range const &Held, settings const &Settings, std::vector<range> &Out)
{
	range const before{Straight.first, index_at(Axis, Axis[Held.first].along - kHeldBeside)};
	range const after{index_at(Axis, Axis[Held.last].along + kHeldBeside), Straight.last};
	if (Straight.last <= before.last || Straight.first >= after.first)
	{
		Out.push_back(Straight);
		return;
	}
	for (auto const &part : {before, after})
		if (part.last > part.first && Axis[part.last].along - Axis[part.first].along >= Settings.least)
			Out.push_back(part);
}

// the straights the turnouts lie on, among the ones found: put in where none of them reaches all along, those then ending before it
std::vector<range> held_among(points const &Axis, std::vector<range> &Found, settings const &Settings)
{
	std::vector<range> added;
	for (auto const &one : held_by(Axis, Settings))
	{
		if (std::ranges::any_of(Found, [&one](range const &Other) { return Other.first <= one.first + 1 && Other.last + 1 >= one.last; }))
			continue;
		std::vector<range> kept;
		for (auto const &other : Found)
			keep_beside(Axis, other, one, Settings, kept);
		kept.push_back(one);
		std::ranges::sort(kept, {}, &range::first);
		Found = kept;
		added.push_back(one);
	}
	return added;
}

// the curves beside a straight held end before the turnouts on it: no longer than there's room for from their vertex
void keep_off(plan &Plan)
{
	for (std::size_t i = 0; i < Plan.curves.size(); ++i)
	{
		auto &one{Plan.curves[i]};
		auto room{std::numeric_limits<double>::max()};
		if (auto const &in{Plan.straights[i]}; in.held)
			room = std::min(room, glm::dot(one.vertex - in.origin, in.direction) - (in.held_to - in.from));
		if (auto const &out{Plan.straights[i + 1]}; out.held)
			room = std::min(room, glm::dot(out.origin - one.vertex, out.direction) + (out.held_from - out.from));
		auto const reach{shape_of(one.deflection, one.radius, one.transition).tangent};
		if (room < 3.0 || reach <= room)
			continue;
		one.radius *= room / reach;
		one.transition *= room / reach;
	}
}

struct joined
{
	std::vector<straight> between; // put in
	std::vector<curve> curves;
	double worst{0.0};
	bool whole{false};
};

joined join(points const &Axis, straight const &Before, straight const &After, settings const &Settings, int const Cuts)
{
	joined result;
	if (auto const one{curve_between(Axis, Before, After)}; one.has_value())
	{
		result.curves.push_back(*one);
		result.worst = one->worst;
		result.whole = true;
		if (one->worst <= Settings.fits)
			return result;
	}
	else
		result.worst = std::numeric_limits<double>::max();
	if (Cuts <= 0)
		return result;
	// cut in two where the two curves follow the points best
	std::vector<std::size_t> places;
	for (std::size_t i = 2; i + 2 < Axis.size(); ++i)
		if (Axis[i].along > Before.to + 10.0 && Axis[i].along < After.from - 10.0 && false == Axis[i].led)
			places.push_back(i);
	auto const every{std::max<std::size_t>(1, places.size() / 12)};
	for (std::size_t k = every / 2; k < places.size(); k += every)
	{
		auto const middle{tangent_at(Axis, places[k])};
		auto const first{join(Axis, Before, middle, Settings, 0)};
		if (false == first.whole || first.worst >= result.worst)
			continue;
		if (auto const second{join(Axis, middle, After, Settings, 0)}; second.whole && std::max(first.worst, second.worst) < result.worst)
		{
			result.between = {middle};
			result.curves = {first.curves.front(), second.curves.front()};
			result.worst = std::max(first.worst, second.worst);
			result.whole = true;
		}
	}
	if (result.worst <= Settings.fits || result.between.empty())
		return result;
	// still off: each part on its own
	auto const middle{result.between.front()};
	auto const first{join(Axis, Before, middle, Settings, Cuts / 2)};
	auto const second{join(Axis, middle, After, Settings, Cuts / 2)};
	if (first.whole && second.whole && std::max(first.worst, second.worst) < result.worst)
	{
		result.between = first.between;
		result.between.push_back(middle);
		result.between.insert(result.between.end(), second.between.begin(), second.between.end());
		result.curves = first.curves;
		result.curves.insert(result.curves.end(), second.curves.begin(), second.curves.end());
		result.worst = std::max(first.worst, second.worst);
	}
	return result;
}

// how far the curve reaches from its vertex along its tangents
double tangent_of(curve const &Curve)
{
	return shape_of(Curve.deflection, Curve.radius, Curve.transition).tangent;
}

// fewer elements where they do as well: the straights between two curves taken out one after another, the shortest first, the two curves
// made one; always where the two curves would run into each other
void simplify(points const &Axis, plan &Plan, settings const &Settings)
{
	for (bool again = true; again;)
	{
		again = false;
		std::vector<std::size_t> inner;
		for (std::size_t i = 1; i + 1 < Plan.straights.size(); ++i)
			inner.push_back(i);
		std::ranges::sort(inner, {}, [&Plan](std::size_t const I) { return Plan.straights[I].length(); });
		for (auto const i : inner)
		{
			auto const &before{Plan.curves[i - 1]};
			auto const &after{Plan.curves[i]};
			auto const crowded{tangent_of(before) + tangent_of(after) > glm::distance(before.vertex, after.vertex) + 0.5};
			if (Plan.straights[i].held || (false == crowded && (Plan.straights[i].length() > kDoubtful || before.deflection * after.deflection < 0.0)))
				continue;
			auto const one{curve_between(Axis, Plan.straights[i - 1], Plan.straights[i + 1])};
			if (false == one.has_value())
				continue;
			// one put in, no straight seen there, goes sooner than one the points show
			// and never further off than that: each merging may go a little further than the one before
			if (auto const allowed{std::max(Settings.fits, kNearlyAsWell * std::max(before.worst, after.worst)) * (crowded || false == Plan.straights[i].seen ? 2.0 : 1.0)};
			    one->worst > std::min(allowed, std::max(Settings.fits, Settings.merged)))
				continue;
			Plan.straights.erase(Plan.straights.begin() + static_cast<std::ptrdiff_t>(i));
			Plan.curves[i - 1] = *one;
			Plan.curves.erase(Plan.curves.begin() + static_cast<std::ptrdiff_t>(i));
			again = true;
			break;
		}
	}
}

struct shift
{
	double middle{0.0}; // m along the axis
	double length{0.0};
	double off{0.0};
};

// how far aside at the place, m from its middle, of a whole shift of 1: two parabolas touching each other half way with one tangent, and
// each the straight on its side
double shifted_at(double const Place, double const Length)
{
	auto const part{std::clamp(Place / Length + 0.5, 0.0, 1.0)};
	return part < 0.5 ? 2.0 * part * part : 1.0 - 2.0 * (1.0 - part) * (1.0 - part);
}

// least squares of the values by a line and a third term: the rms left, and the factor of the third term
std::pair<double, double> fitted_by(std::vector<glm::dvec2> const &Points, std::vector<double> const &Third)
{
	glm::dmat3 squares{0.0};
	glm::dvec3 sums{0.0};
	for (std::size_t i = 0; i < Points.size(); ++i)
	{
		glm::dvec3 const row{1.0, Points[i].x / kShiftWindow, Third[i]};
		squares += glm::outerProduct(row, row);
		sums += row * Points[i].y;
	}
	if (std::abs(glm::determinant(squares)) < 1e-9)
		return {1e18, 0.0};
	auto const factors{glm::inverse(squares) * sums};
	auto left{0.0};
	for (std::size_t i = 0; i < Points.size(); ++i)
	{
		auto const off{Points[i].y - glm::dot(factors, glm::dvec3{1.0, Points[i].x / kShiftWindow, Third[i]})};
		left += off * off;
	}
	return {std::sqrt(left / static_cast<double>(Points.size())), factors.z};
}

// the best shift about the place, if there's one
std::optional<std::pair<double, shift>> shift_at(points const &Axis, double const Middle)
{
	auto const first{std::ranges::lower_bound(Axis, Middle - kShiftWindow, {}, &photo_follow::point::along)};
	auto const last{std::ranges::upper_bound(Axis, Middle + kShiftWindow, {}, &photo_follow::point::along)};
	if (last - first < 40)
		return std::nullopt;
	auto const origin{first->position};
	auto const way{glm::normalize(std::prev(last)->position - origin)};
	std::vector<glm::dvec2> seen;
	std::vector<double> bent;
	for (auto const &point : std::ranges::subrange(first, last))
		if (false == point.led)
		{
			seen.emplace_back(point.along - Middle, cross(way, point.position - origin));
			bent.push_back(seen.back().x * seen.back().x / (kShiftWindow * kShiftWindow));
		}
	if (seen.size() < 40)
		return std::nullopt;
	auto const as_curve{fitted_by(seen, bent).first};
	std::optional<std::pair<double, shift>> best;
	for (auto const length : kShiftLengths)
	{
		std::vector<double> moved;
		for (auto const &point : seen)
			moved.push_back(shifted_at(point.x, length));
		auto const [rms, off]{fitted_by(seen, moved)};
		if (std::abs(off) > kShiftLeast && std::abs(off) < kShiftMost && rms < kShiftFits && rms < kShiftBetter * as_curve && (false == best.has_value() || rms < best->first))
			best = std::pair{rms, shift{Middle, length, off}};
	}
	return best;
}

// where the track moves aside, the clearest first
std::vector<shift> shifts_of(points const &Axis)
{
	std::vector<std::pair<double, shift>> found;
	auto const places{static_cast<int>((Axis.back().along - 2.0 * kShiftWindow) / kShiftStep)};
	for (int i = 0; i <= places; ++i)
		if (auto const one{shift_at(Axis, kShiftWindow + i * kShiftStep)}; one.has_value())
			found.push_back(*one);
	std::ranges::sort(found, {}, [](auto const &One) { return One.first; });
	std::vector<shift> result;
	for (auto const &[rms, one] : found)
		if (std::ranges::none_of(result, [&one](shift const &Other) { return std::abs(Other.middle - one.middle) < kShiftWindow; }))
			result.push_back(one);
	return result;
}

// the curve between two straights as they are now, its radius kept
void turn_onto(plan &Plan, std::size_t const Index)
{
	auto const &in{Plan.straights[Index]};
	auto const &out{Plan.straights[Index + 1]};
	auto const turn{cross(in.direction, out.direction)};
	if (std::abs(turn) < 1e-7)
		return;
	Plan.curves[Index].vertex = in.origin + in.direction * (cross(out.origin - in.origin, out.direction) / turn);
	Plan.curves[Index].deflection = std::atan2(turn, glm::dot(in.direction, out.direction));
}

// a straight going on after a short disturbance where it would have been without: the rails of a turnout taken for its own there, or a
// seam of the photo. One straight then
bool goes_through(straight const &Before, straight const &After)
{
	if (After.from - Before.to > kDisturbed || std::abs(cross(Before.direction, After.direction)) > kSameLine)
		return false;
	auto const end{Before.origin + Before.direction * Before.length()};
	return std::abs(cross(After.direction, end - After.origin)) < kSameLineOff && std::abs(cross(Before.direction, After.origin - Before.origin)) < kSameLineOff;
}

// what's held of the one stays held in the other, laid in its place
void hold_as(straight &Straight, straight const &Before)
{
	if (false == Before.held)
		return;
	Straight.held_from = Straight.held ? std::min(Straight.held_from, Before.held_from) : Before.held_from;
	Straight.held_to = Straight.held ? std::max(Straight.held_to, Before.held_to) : Before.held_to;
	Straight.held = true;
}

void level(points const &Axis, plan &Plan)
{
	for (std::size_t i = 0; i + 2 < Plan.straights.size(); ++i)
		for (auto j = Plan.straights.size() - 1; j > i + 1; --j)
		{
			if (false == goes_through(Plan.straights[i], Plan.straights[j]))
				continue;
			auto const first{std::ranges::lower_bound(Axis, Plan.straights[i].from, {}, &photo_follow::point::along) - Axis.begin()};
			auto const last{std::ranges::lower_bound(Axis, Plan.straights[j].to, {}, &photo_follow::point::along) - Axis.begin()};
			auto whole{straight_of(Axis, {static_cast<std::size_t>(first), std::min(static_cast<std::size_t>(last), Axis.size() - 1)})};
			for (auto k{i}; k <= j; ++k)
				hold_as(whole, Plan.straights[k]);
			Plan.straights[i] = whole;
			Plan.straights.erase(Plan.straights.begin() + static_cast<std::ptrdiff_t>(i + 1), Plan.straights.begin() + static_cast<std::ptrdiff_t>(j + 1));
			Plan.curves.erase(Plan.curves.begin() + static_cast<std::ptrdiff_t>(i), Plan.curves.begin() + static_cast<std::ptrdiff_t>(j));
			if (i > 0)
				turn_onto(Plan, i - 1);
			if (i + 1 < Plan.straights.size())
				turn_onto(Plan, i);
			break;
		}
}

// two arcs, each touching the other half way and the straight on its side, in place of what the plan has there
void put(points const &Axis, plan &Plan, shift const &Shift)
{
	auto const from{Shift.middle - 0.5 * Shift.length};
	auto const to{Shift.middle + 0.5 * Shift.length};
	auto const count{Plan.straights.size()};
	std::size_t left{count};
	std::size_t right{count};
	for (std::size_t i = 0; i < count; ++i)
	{
		if (Plan.straights[i].from < from - kShiftBeside)
			left = i;
		if (right == count && Plan.straights[i].to > to + kShiftBeside)
			right = i;
	}
	if (left == count || right == count || left > right || false == Plan.straights[left].seen || false == Plan.straights[right].seen)
		return;
	if (std::abs(cross(Plan.straights[left].direction, Plan.straights[right].direction)) > kShiftTurn)
		return;
	if (std::ranges::any_of(Plan.straights, [from, to](straight const &One) { return One.held && One.from < to && One.to > from; }))
		return;
	auto const index = [&Axis](double const Along) { return static_cast<std::size_t>(std::ranges::lower_bound(Axis, Along, {}, &photo_follow::point::along) - Axis.begin()); };
	range const ahead{index(Plan.straights[left].from), index(from)};
	range const beyond{index(to), std::min(index(Plan.straights[right].to), Axis.size() - 1)};
	if (ahead.last < ahead.first + 4 || beyond.last < beyond.first + 4)
		return;
	auto before{straight_of(Axis, ahead)};
	auto after{straight_of(Axis, beyond)};
	hold_as(before, Plan.straights[left]);
	hold_as(after, Plan.straights[right]);
	auto const at = [&Axis, &index](straight const &On, double const Along) { return On.origin + On.direction * glm::dot(Axis[index(Along)].position - On.origin, On.direction); };
	auto const first{at(before, Shift.middle - 0.25 * Shift.length)};
	auto const second{at(after, Shift.middle + 0.25 * Shift.length)};
	auto const across{glm::normalize(second - first)};
	auto const bend = [half = 0.5 * glm::distance(first, second)](glm::dvec2 const &Vertex, glm::dvec2 const &In, glm::dvec2 const &Out) {
		curve one;
		one.vertex = Vertex;
		one.deflection = std::atan2(cross(In, Out), glm::dot(In, Out));
		one.radius = std::min(kMostRadius, half / std::tan(0.5 * std::max(1e-6, std::abs(one.deflection))));
		return one;
	};
	straight const between{first, across, Shift.middle - 0.25 * Shift.length, Shift.middle + 0.25 * Shift.length, 0.0, false};
	auto const curve_at = [&Plan](std::size_t const Index) { return Plan.curves.begin() + static_cast<std::ptrdiff_t>(Index); };
	auto const straight_at = [&Plan](std::size_t const Index) { return Plan.straights.begin() + static_cast<std::ptrdiff_t>(Index); };
	Plan.curves.erase(curve_at(left), curve_at(right));
	Plan.curves.insert(curve_at(left), {bend(first, before.direction, across), bend(second, across, after.direction)});
	Plan.straights.erase(straight_at(left), straight_at(right + 1));
	Plan.straights.insert(straight_at(left), {before, between, after});
	// the curves beside, on the straights as they are now
	if (left > 0)
		turn_onto(Plan, left - 1);
	if (left + 3 < Plan.straights.size())
		turn_onto(Plan, left + 2);
}

} // namespace

plan plan_of(points const &Axis, settings const &Settings)
{
	plan result;
	if (Axis.size() < 4)
		return result;
	std::vector<range> found;
	straights_in(Axis, {0, Axis.size() - 1}, Settings, found);
	// a track with no straight long enough: from its first metres to its last ones
	if (found.empty())
		found = {{0, std::min<std::size_t>(3, Axis.size() - 1)}, {Axis.size() >= 8 ? Axis.size() - 4 : Axis.size() - 1, Axis.size() - 1}};
	if (found.size() == 2 && found[1].first >= found[1].last)
		found.pop_back();
	auto const held{held_among(Axis, found, Settings)};
	std::vector<straight> straights;
	for (auto const &one : found)
	{
		straights.push_back(straight_of(Axis, one));
		straights.back().held = std::ranges::any_of(held, [&one](range const &Other) { return Other.first == one.first && Other.last == one.last; });
		straights.back().held_from = straights.back().from;
		straights.back().held_to = straights.back().to;
	}
	// the ends of a track which don't lie on a straight: a short one bending off is the way into a turnout, or where the photo was left; the
	// track ends with its straight there. A longer one is a curve the track goes on with
	auto start{Axis.front().position};
	auto end{Axis.back().position};
	if (auto const tail{straights.front().from - Axis.front().along}; tail > Settings.start_tail)
		straights.insert(straights.begin(), tangent_at(Axis, 1));
	else if (tail > 1.0 && std::abs(cross(straights.front().direction, start - straights.front().origin)) > kTailOff)
		start = straights.front().origin;
	if (auto const tail{Axis.back().along - straights.back().to}; tail > Settings.end_tail)
		straights.push_back(tangent_at(Axis, Axis.size() - 2));
	else if (tail > 1.0 && std::abs(cross(straights.back().direction, end - straights.back().origin)) > kTailOff)
		end = straights.back().origin + straights.back().direction * straights.back().length();
	result.straights.push_back(straights.front());
	for (std::size_t i = 1; i < straights.size(); ++i)
	{
		auto const part{join(Axis, result.straights.back(), straights[i], Settings, kCuts)};
		if (false == part.whole)
		{
			// going on one into the other, a hand's breadth beside: one straight through both
			auto &before{result.straights.back()};
			auto const &after{straights[i]};
			auto const from{before.origin};
			if (auto const to{after.origin + after.direction * after.length()}; glm::distance(from, to) > 1.0)
				before.direction = glm::normalize(to - from);
			before.to = after.to;
			hold_as(before, after);
			continue;
		}
		result.straights.insert(result.straights.end(), part.between.begin(), part.between.end());
		result.straights.push_back(straights[i]);
		result.curves.insert(result.curves.end(), part.curves.begin(), part.curves.end());
	}
	auto const on = [](straight const &Of, glm::dvec2 const &Point) { return Of.origin + Of.direction * glm::dot(Point - Of.origin, Of.direction); };
	simplify(Axis, result, Settings);
	for (auto const &one : shifts_of(Axis))
		put(Axis, result, one);
	level(Axis, result);
	keep_off(result);
	result.start = on(result.straights.front(), start);
	result.end = on(result.straights.back(), end);
	for (auto const &one : result.curves)
		result.worst = std::max(result.worst, one.worst);
	for (auto const &one : result.straights)
		result.rms = std::max(result.rms, one.rms);
	return result;
}

std::vector<photo_follow::point> set_by(std::vector<photo_follow::point> const &Axis, std::vector<photo_follow::point> const &Beside, plan const &Plan)
{
	if (Beside.size() < 3 || Plan.straights.empty())
		return Axis;
	// how far to the left of each point seen of the track beside its plan lies; both run the same way
	auto const line{samples_of(Plan, 2.0)};
	std::vector<std::optional<double>> seen(Beside.size());
	std::size_t next{0};
	for (std::size_t i = 0; i < Beside.size(); ++i)
	{
		auto const &point{Beside[i]};
		while (next + 1 < line.size() && glm::dot(line[next].position - point.position, point.direction) < 0.0)
			++next;
		if (auto const off{line[next].position - point.position}; false == point.led && glm::length(off) < 3.0)
			seen[i] = glm::dot(off, left_of(point.direction));
	}
	// the middle one of those about: what a single point is off, or a turnout beside it, is no matter of the photo
	std::vector<double> off(Beside.size());
	for (std::size_t i = 0; i < Beside.size(); ++i)
	{
		std::vector<double> about;
		for (auto j = i < kAbout ? 0 : i - kAbout; j < std::min(i + kAbout + 1, Beside.size()); ++j)
			if (seen[j].has_value())
				about.push_back(*seen[j]);
		if (about.size() < 5)
			continue;
		auto const middle{about.begin() + static_cast<std::ptrdiff_t>(about.size() / 2)};
		std::ranges::nth_element(about, middle);
		off[i] = std::clamp(*middle, -kLaidOff, kLaidOff);
	}
	auto result{Axis};
	for (auto &point : result)
	{
		auto const near_by{std::ranges::min_element(Beside, {}, [&point](photo_follow::point const &Other) { return glm::distance(Other.position, point.position); })};
		// less and less from half way on, for the points not to jump aside where it ends
		if (auto const apart{glm::distance(near_by->position, point.position)}; apart < kSamePhoto)
			point.position += left_of(near_by->direction) * (off[static_cast<std::size_t>(near_by - Beside.begin())] * std::min(1.0, 2.0 * (1.0 - apart / kSamePhoto)));
	}
	return result;
}

std::vector<sample> samples_of(plan const &Plan, double const Step)
{
	std::vector<sample> result;
	auto const add = [&result](glm::dvec2 const &Position, double const Along, double const Curvature) {
		auto &one{result.emplace_back()};
		one.position = Position;
		one.along = Along;
		one.curvature = Curvature;
	};
	auto at{Plan.start};
	double along{0.0};
	auto const straight_to = [&at, Step, &add, &along](glm::dvec2 const &To) {
		auto const length{glm::distance(at, To)};
		auto const steps{std::max(1, static_cast<int>(std::ceil(length / Step)))};
		for (int i = 0; i < steps; ++i)
			add(glm::mix(at, To, static_cast<double>(i) / steps), along + length * i / steps, 0.0);
		at = To;
		along += length;
	};
	for (std::size_t i = 0; i < Plan.curves.size(); ++i)
	{
		auto const &one{Plan.curves[i]};
		auto const shape{shape_of(one.deflection, one.radius, one.transition)};
		straight_to(one.vertex - Plan.straights[i].direction * shape.tangent);
		walk(shape, at, Plan.straights[i].direction, one.deflection > 0.0 ? 1.0 : -1.0, Step, [&add, along](glm::dvec2 const &At, double const S, double const Curvature) { add(At, along + S, Curvature); });
		at = one.vertex + Plan.straights[i + 1].direction * shape.tangent;
		along += shape.length();
	}
	straight_to(Plan.end);
	add(Plan.end, along, 0.0);
	return result;
}

} // namespace photo_plan
