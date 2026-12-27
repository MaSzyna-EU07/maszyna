/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorProfile.hpp"
#include "editor/editorFormat.hpp"
#include "utilities/translation.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <set>
#include <tuple>

namespace profile
{

namespace
{

// a switch, and the timbers it shares, may lie on a vertical curve: a concave one, or a convex one no sharper than this
double constexpr switch_crest{2000.0}; // m
// per mille: the change of the grade on a switch taken for a break of it, 3 mm over 30 m of it; below it the switch lies in one plane
double constexpr switch_break{0.1};

double polyline(line const &Line, double const Chainage)
{
	auto const &points{Line.points};
	if (points.empty())
		return 0.0;
	if (points.size() == 1 || Chainage <= points.front().chainage)
		return points.front().elevation + (points.size() > 1 ? grade_after(Line, 0) * (Chainage - points.front().chainage) : 0.0);
	if (Chainage >= points.back().chainage)
		return points.back().elevation + grade_after(Line, points.size() - 2) * (Chainage - points.back().chainage);
	auto const next{std::ranges::upper_bound(points, Chainage, std::less{}, &pvi::chainage)};
	auto const index{static_cast<std::size_t>(std::distance(points.begin(), next)) - 1};
	return points[index].elevation + grade_after(Line, index) * (Chainage - points[index].chainage);
}

bool overlaps(double const From, double const To, context::zone const &Zone)
{
	return From < Zone.to - 1e-6 && To > Zone.from + 1e-6;
}

} // namespace

double grade_after(line const &Line, std::size_t const Index)
{
	auto const &points{Line.points};
	if (Index + 1 >= points.size())
		return 0.0;
	auto const run{points[Index + 1].chainage - points[Index].chainage};
	return run > 1e-9 ? (points[Index + 1].elevation - points[Index].elevation) / run : 0.0;
}

double required_radius(line const &Line)
{
	return std::max({10.0, Line.norms.radius_min, Line.norms.radius_factor * Line.speed * Line.speed});
}

void assign_radii(line &Line)
{
	auto const required{std::ceil(required_radius(Line) / 10.0) * 10.0};
	for (std::size_t k = 1; k + 1 < Line.points.size(); ++k)
	{
		auto &point{Line.points[k]};
		if (false == point.automatic || point.joint)
			continue;
		auto const change{std::abs(grade_after(Line, k) - grade_after(Line, k - 1)) * 1000.0};
		point.radius = change > Line.norms.curve_threshold + 1e-6 ? required : 0.0;
	}
}

namespace
{

// how far from the end of the route the switches and the shared timbers it lies on reach, one after another
double leadOverSwitches(context const &Context, pvi const &End, double const Direction)
{
	auto lead{0.0};
	for (bool grown{true}; grown;)
	{
		grown = false;
		for (auto const &zone : Context.switches)
		{
			auto const to_start{Direction > 0.0 ? zone.from - End.chainage : End.chainage - zone.to};
			auto const to_end{Direction > 0.0 ? zone.to - End.chainage : End.chainage - zone.from};
			if (to_start <= lead + 0.5 && to_end > lead)
			{
				lead = to_end;
				grown = true;
			}
		}
	}
	return lead;
}

// the vertical curve of the joint starts at the end of the route, off the adjoining track, or past the switches and the shared
// timbers the end lies on: over them the grade of the adjoining track goes on unchanged
std::optional<pvi> jointOf(line const &Line, context const &Context, pvi const &End, pvi const &Neighbour, double const Grade, double const Direction)
{
	auto const lead{leadOverSwitches(Context, End, Direction)};
	auto const run{(Neighbour.chainage - End.chainage) * Direction - lead};
	if (run < 1.0)
		return std::nullopt;
	auto const offset{std::abs(Neighbour.elevation - (End.elevation + Grade * (lead + run) * Direction))};
	if (offset / run * 1000.0 <= Line.norms.curve_threshold + 1e-6)
	{
		// no curve needed, but the grade breaks only past the timbers the end lies on
		if (lead < 0.5)
			return std::nullopt;
		pvi result;
		result.chainage = End.chainage + lead * Direction;
		result.elevation = End.elevation + Grade * lead * Direction;
		result.automatic = false;
		result.joint = true;
		return result;
	}
	auto radius{std::ceil(required_radius(Line) / 10.0) * 10.0};
	double tangent;
	if (run * run >= 2.0 * radius * offset)
		tangent = (run - std::sqrt(run * run - 2.0 * radius * offset)) * 0.5;
	else
	{
		tangent = run * 0.5;
		radius = run * run / (2.0 * offset);
	}
	pvi result;
	result.chainage = End.chainage + (lead + tangent) * Direction;
	result.elevation = End.elevation + Grade * (lead + tangent) * Direction;
	result.radius = radius;
	result.automatic = false;
	result.joint = true;
	return result;
}

} // namespace

void complete(line &Line, context const &Context)
{
	auto &points{Line.points};
	std::erase_if(points, [](pvi const &Point) { return Point.joint; });
	if (points.size() < 2)
		return;
	bool const start{Line.join_start && Context.start_joined};
	bool const end{Line.join_end && Context.end_joined};
	if (start)
		points.front().elevation = Context.start_elevation;
	if (end)
		points.back().elevation = Context.end_elevation;

	if (start)
		if (auto const point{jointOf(Line, Context, points.front(), points[1], Context.start_grade, 1.0)})
			points.insert(points.begin() + 1, *point);
	if (end)
		if (auto const point{jointOf(Line, Context, points.back(), points[points.size() - 2], Context.end_grade, -1.0)})
			points.insert(points.end() - 1, *point);
	assign_radii(Line);
}

std::vector<curve> curves(line const &Line)
{
	std::vector<curve> result;
	auto const &points{Line.points};
	for (std::size_t k = 1; k + 1 < points.size(); ++k)
	{
		auto const radius{points[k].radius};
		if (radius <= 0.0)
			continue;
		curve c;
		c.point = k;
		c.change = grade_after(Line, k) - grade_after(Line, k - 1);
		c.tangent = radius * std::abs(c.change) * 0.5;
		if (c.tangent < 1e-6)
			continue;
		c.sagitta = c.tangent * c.tangent / (2.0 * radius);
		c.start = points[k].chainage - c.tangent;
		c.end = points[k].chainage + c.tangent;
		result.push_back(c);
	}
	return result;
}

double elevation(line const &Line, double const Chainage)
{
	auto height{polyline(Line, Chainage)};
	for (auto const &c : curves(Line))
	{
		auto const distance{std::abs(Chainage - Line.points[c.point].chainage)};
		if (distance >= c.tangent)
			continue;
		height += c.change * (c.tangent - distance) * (c.tangent - distance) / (4.0 * c.tangent);
	}
	return height;
}

double grade(line const &Line, double const Chainage)
{
	auto const &points{Line.points};
	if (points.size() < 2)
		return 0.0;
	std::size_t index{0};
	while (index + 2 < points.size() && Chainage >= points[index + 1].chainage)
		++index;
	auto slope{grade_after(Line, index)};
	for (auto const &c : curves(Line))
	{
		auto const offset{Chainage - points[c.point].chainage};
		if (std::abs(offset) >= c.tangent)
			continue;
		slope -= c.change * (c.tangent - std::abs(offset)) / (2.0 * c.tangent) * (offset < 0.0 ? -1.0 : 1.0);
	}
	return slope;
}

double radius_for_sagitta(line const &Line, std::size_t const Point, double const Sagitta)
{
	if (Point == 0 || Point + 1 >= Line.points.size())
		return 0.0;
	auto const change{std::abs(grade_after(Line, Point) - grade_after(Line, Point - 1))};
	if (change < 1e-9)
		return Line.points[Point].radius;
	return std::max(0.0, 8.0 * std::abs(Sagitta) / (change * change));
}

namespace
{

double tangentAt(std::vector<curve> const &List, std::size_t const Point)
{
	for (auto const &c : List)
		if (c.point == Point)
			return c.tangent;
	return 0.0;
}

// the faults of a grade line, told check after check
class Checker
{
  public:
	Checker(line const &Line, context const &Context) : design{Line}, facts{Context} {}
	std::vector<issue> run();

  private:
	void add(bool const Error, int const Point, double const Chainage, std::string Text) { result.emplace_back(Error, Point, Chainage, std::move(Text)); }
	void spacingAndGrades();
	void changesOfGrade();
	void breakOnSwitches(std::size_t const K);
	void curvesOnRoute(std::vector<curve> const &List);
	void curveOnSwitch(curve const &Curve);
	void constantGrades(std::vector<curve> const &List);
	void gradesOverSwitches();
	void fixedPoints();
	void joinedEnd(bool const Atend);

	line const &design;
	context const &facts;
	std::vector<issue> result;
};

void Checker::spacingAndGrades()
{
	auto const &points{design.points};
	auto const &norms{design.norms};
	for (std::size_t k = 0; k + 1 < points.size(); ++k)
	{
		if (points[k + 1].chainage - points[k].chainage < 0.5)
			add(true, static_cast<int>(k + 1), points[k + 1].chainage, format(STR_C("Points %zu and %zu are closer than 0.5 m"), k + 1, k + 2));
		auto const slope{grade_after(design, k) * 1000.0};
		if (std::abs(slope) > norms.grade_max + 1e-6)
			add(false, static_cast<int>(k), points[k].chainage, format(STR_C("Grade %.2f per mille between points %zu and %zu exceeds %.2f"), slope, k + 1, k + 2, norms.grade_max));
	}
}

void Checker::changesOfGrade()
{
	auto const &points{design.points};
	auto const &norms{design.norms};
	auto const required{required_radius(design)};
	for (std::size_t k = 1; k + 1 < points.size(); ++k)
	{
		auto const change{std::abs(grade_after(design, k) - grade_after(design, k - 1)) * 1000.0};
		auto const radius{points[k].radius};
		if (radius <= 0.0 && change > norms.curve_threshold + 1e-6)
			add(false, static_cast<int>(k), points[k].chainage, format(STR_C("Point %zu: change of grade %.2f per mille needs a vertical curve"), k + 1, change));
		else if (radius > 0.0 && radius < required - 1e-6)
			add(false, static_cast<int>(k), points[k].chainage, format(STR_C("Point %zu: R %.0f m is below the required %.0f m for %.0f km/h"), k + 1, radius, required, design.speed));
		// a change as small as the grade lines laid one after another meet with, a few millimetres over the length of a switch, is no
		// break of it: the tracks of a slip met so lie in one plane all the same (pila.scn: 0.05 per mille inside shared timbers)
		if (radius <= 0.0 && change > switch_break)
			breakOnSwitches(k);
	}
}

void Checker::breakOnSwitches(std::size_t const K)
{
	auto const &points{design.points};
	for (auto const &zone : facts.switches)
		// a break on the bound of a switch is let be, within what the chainages of routes laid over each other differ by
		if (points[K].chainage > zone.from + 0.05 && points[K].chainage < zone.to - 0.05)
			add(true, static_cast<int>(K), points[K].chainage, format(STR_C("Point %zu: the grade changes inside switch %s"), K + 1, zone.name.c_str()));
}

void Checker::curvesOnRoute(std::vector<curve> const &List)
{
	auto const &points{design.points};
	for (std::size_t i = 0; i < List.size(); ++i)
	{
		auto const &c{List[i]};
		auto const point{static_cast<int>(c.point)};
		if (c.start < points.front().chainage - 1e-6 || c.end > points.back().chainage + 1e-6)
			add(true, point, points[c.point].chainage, format(STR_C("Point %zu: the vertical curve reaches past the end of the route"), c.point + 1));
		if (i + 1 < List.size() && c.end > List[i + 1].start + 1e-6)
			add(true, point, c.end, format(STR_C("Vertical curves of points %zu and %zu overlap by %.2f m"), c.point + 1, List[i + 1].point + 1, c.end - List[i + 1].start));
		curveOnSwitch(c);
	}
}

// a switch may lie on a concave curve, and on a convex one no sharper than switch_crest, though better off them; within
// what the fit rounds the radius to its room by
void Checker::curveOnSwitch(curve const &Curve)
{
	auto const &points{design.points};
	auto const &c{Curve};
	auto const found{std::ranges::find_if(facts.switches, [&](context::zone const &Zone) { return overlaps(c.start, c.end, Zone); })};
	if (found == facts.switches.end())
		return;
	auto const &zone{*found};
	auto const point{static_cast<int>(c.point)};
	auto const on_hump{std::ranges::any_of(facts.humps, [&](context::zone const &Hump) { return points[c.point].chainage >= Hump.from && points[c.point].chainage <= Hump.to; })};
	if (c.change < 0.0 && points[c.point].radius < switch_crest * 0.99 && false == on_hump)
		add(true, point, points[c.point].chainage, format(STR_C("Point %zu: the convex vertical curve on switch %s is sharper than %.0f m"), c.point + 1, zone.name.c_str(), switch_crest));
	else
		add(false, point, points[c.point].chainage, format(STR_C("Point %zu: the vertical curve lies on switch %s"), c.point + 1, zone.name.c_str()));
}

void Checker::constantGrades(std::vector<curve> const &List)
{
	auto const &points{design.points};
	auto const &norms{design.norms};
	for (std::size_t k = 1; k + 2 < points.size(); ++k)
	{
		auto const free{(points[k + 1].chainage - tangentAt(List, k + 1)) - (points[k].chainage + tangentAt(List, k))};
		if (free < norms.element_min - 1e-6)
			add(false, static_cast<int>(k), points[k].chainage, format(STR_C("Constant grade between points %zu and %zu is %.1f m long, less than %.0f m"), k + 1, k + 2, std::max(0.0, free), norms.element_min));
	}
}

void Checker::gradesOverSwitches()
{
	auto const &norms{design.norms};
	for (auto const &zone : facts.switches)
	{
		auto const slope{std::abs(grade(design, (zone.from + zone.to) * 0.5)) * 1000.0};
		if (norms.grade_switch_max > 0.0 && slope > norms.grade_switch_max + 1e-6)
			add(false, -1, zone.from, format(STR_C("Grade %.2f per mille over switch %s exceeds %.2f"), slope, zone.name.c_str(), norms.grade_switch_max));
	}
}

void Checker::fixedPoints()
{
	for (auto const &[at, height] : facts.fixed)
	{
		auto const departure{elevation(design, at) - height};
		if (std::abs(departure) > design.norms.fixed_tolerance)
		{
			add(true, -1, at, format(STR_C("At %s the grade line departs %.3f m from a fixed point"), format_chainage(at).c_str(), departure));
			break;
		}
	}
}

void Checker::joinedEnd(bool const Atend)
{
	auto const &points{design.points};
	auto const &norms{design.norms};
	if (auto const joined{Atend ? facts.end_joined : facts.start_joined}; false == joined)
		return;
	auto const chainage{Atend ? points.back().chainage : points.front().chainage};
	if (auto const departure{elevation(design, chainage) - (Atend ? facts.end_elevation : facts.start_elevation)}; std::abs(departure) > norms.fixed_tolerance)
		add(false, Atend ? static_cast<int>(points.size()) - 1 : 0, chainage, format(Atend ? STR_C("The end of the grade line is %.3f m off the adjoining track") : STR_C("The start of the grade line is %.3f m off the adjoining track"), departure));
	auto const slope{grade(design, chainage)};
	auto const change{std::abs(slope - (Atend ? facts.end_grade : facts.start_grade)) * 1000.0};
	if (change > norms.curve_threshold + 1e-6)
		add(false, Atend ? static_cast<int>(points.size()) - 1 : 0, chainage, format(Atend ? STR_C("Change of grade %.2f per mille against the adjoining track at the end") : STR_C("Change of grade %.2f per mille against the adjoining track at the start"), change));
}

std::vector<issue> Checker::run()
{
	if (design.points.size() < 2)
	{
		add(true, -1, 0.0, STR_C("The grade line needs at least the two ends"));
		return std::move(result);
	}
	spacingAndGrades();

	auto const list{curves(design)};
	changesOfGrade();
	curvesOnRoute(list);
	if (design.norms.element_min > 0.0)
		constantGrades(list);
	gradesOverSwitches();
	fixedPoints();
	joinedEnd(false);
	joinedEnd(true);
	std::ranges::stable_sort(result, [](issue const &A, issue const &B) { return A.error && false == B.error; });
	return std::move(result);
}

} // namespace

std::vector<issue> check(line const &Line, context const &Context)
{
	return Checker{Line, Context}.run();
}

namespace
{

// the samples of a track its grade line is read off
struct TrackSamples
{
	std::vector<double> const &chainages;
	std::vector<double> const &elevations;
	std::size_t count;
};

// samples one after another of one grade, with the line through their heights
struct GradePart
{
	std::size_t first;
	std::size_t last;
	double slope{0.0};
	double offset{0.0};
};

void fitPart(TrackSamples const &Track, GradePart &Part)
{
	auto const &chainages{Track.chainages};
	auto const &elevations{Track.elevations};
	double sx{0.0};
	double sy{0.0};
	double sxx{0.0};
	double sxy{0.0};
	auto const origin{chainages[Part.first]};
	auto const n{static_cast<double>(Part.last - Part.first + 1)};
	for (auto i = Part.first; i <= Part.last; ++i)
	{
		auto const x{chainages[i] - origin};
		sx += x;
		sy += elevations[i];
		sxx += x * x;
		sxy += x * elevations[i];
	}
	auto const denominator{n * sxx - sx * sx};
	Part.slope = std::abs(denominator) > 1e-12 ? (n * sxy - sx * sy) / denominator : 0.0;
	Part.offset = (sy - Part.slope * sx) / n - Part.slope * origin;
}

// the stretches of the track whose grades keep within the tolerance, none shorter than the least length
std::vector<GradePart> gradeParts(TrackSamples const &Track, std::vector<double> const &Grades, recognition const &Options)
{
	auto const &chainages{Track.chainages};
	auto const count{Track.count};
	std::vector<GradePart> parts;
	for (std::size_t i = 0; i < count;)
	{
		auto j{i};
		auto low{Grades[i]};
		auto high{Grades[i]};
		while (j + 1 < count && std::max(high, Grades[j + 1]) - std::min(low, Grades[j + 1]) <= Options.grade_tolerance)
		{
			++j;
			low = std::min(low, Grades[j]);
			high = std::max(high, Grades[j]);
		}
		if (chainages[j] - chainages[i] >= Options.minimum_length)
		{
			GradePart p{i, j};
			fitPart(Track, p);
			parts.push_back(p);
			i = j + 1;
		}
		else
			++i;
	}
	return parts;
}

double apart(GradePart const &A, GradePart const &B, double const Chainage)
{
	return std::abs((A.slope - B.slope) * Chainage + A.offset - B.offset);
}

// two parts one after another of one grade, their lines meeting between them, are one part
void mergeParts(TrackSamples const &Track, std::vector<GradePart> &Parts, recognition const &Options)
{
	auto const &chainages{Track.chainages};
	for (std::size_t i = 0; i + 1 < Parts.size();)
	{
		if (std::abs(Parts[i].slope - Parts[i + 1].slope) < Options.grade_tolerance * 0.5 && apart(Parts[i], Parts[i + 1], (chainages[Parts[i].last] + chainages[Parts[i + 1].first]) * 0.5) <= Options.step)
		{
			Parts[i].last = Parts[i + 1].last;
			fitPart(Track, Parts[i]);
			Parts.erase(Parts.begin() + i + 1);
		}
		else
			++i;
	}
}

// the point where the grades of two parts one after another meet
void addPointBetween(line &Result, TrackSamples const &Track, GradePart const &A, GradePart const &B, recognition const &Options)
{
	auto const &chainages{Track.chainages};
	auto const from{chainages[A.last]};
	auto const to{chainages[B.first]};
	auto const change{B.slope - A.slope};
	auto chainage{std::abs(change) > 1e-9 ? (A.offset - B.offset) / change : (from + to) * 0.5};
	chainage = std::clamp(chainage, from, std::max(from, to));
	// the grades don't meet between the parts, as at a stretch lifted with the grade it had: a break where each ends
	if (apart(A, B, chainage) > Options.step)
	{
		for (auto const &[at, slope, offset] : {std::tuple{from, A.slope, A.offset}, std::tuple{to, B.slope, B.offset}})
			if (at - Result.points.back().chainage >= 0.5)
			{
				pvi point;
				point.automatic = false;
				point.chainage = at;
				point.elevation = slope * at + offset;
				Result.points.push_back(point);
			}
		return;
	}
	pvi point;
	point.automatic = false;
	point.chainage = chainage;
	point.elevation = A.slope * chainage + A.offset;
	if (auto const gap{to - from}; gap >= Options.sharp_gap && std::abs(change) > 1e-9)
		point.radius = std::round(gap / std::abs(change));
	if (point.chainage - Result.points.back().chainage >= 0.5)
		Result.points.push_back(point);
}

// the gap between constant grades is shorter than the curve, the sagitta gives the radius
void radiiBySagitta(line &Result, TrackSamples const &Track)
{
	auto const &chainages{Track.chainages};
	auto const &elevations{Track.elevations};
	auto const count{Track.count};
	for (std::size_t i = 1; i + 1 < Result.points.size(); ++i)
	{
		auto &point{Result.points[i]};
		if (point.radius <= 0.0)
			continue;
		auto const next{std::lower_bound(chainages.begin(), chainages.begin() + count, point.chainage)};
		if (next == chainages.begin() || next == chainages.begin() + count)
			continue;
		auto const index{static_cast<std::size_t>(std::distance(chainages.begin(), next))};
		auto const run{chainages[index] - chainages[index - 1]};
		auto const measured{run > 1e-9 ? elevations[index - 1] + (elevations[index] - elevations[index - 1]) * (point.chainage - chainages[index - 1]) / run : elevations[index]};
		auto radius{radius_for_sagitta(Result, i, measured - point.elevation)};
		// of a change of grade too small to tell its curve by, the sagitta is the millimetres of the track: the curve is no longer
		// than half the grades on either side of it, off the curves beside and the ends
		auto room{std::numeric_limits<double>::max()};
		if (auto const change{std::abs(grade_after(Result, i) - grade_after(Result, i - 1))}; change > 1e-9)
			room = std::min(point.chainage - Result.points[i - 1].chainage, Result.points[i + 1].chainage - point.chainage) / change;
		// a sagitta of 0, the track right through the point, is no curve, as one of a few nanometres is
		if (radius > room)
			point.radius = std::floor(room);
		else
			point.radius = std::round(radius);
	}
}

// the samples which the line read departs from by more than Detail
std::vector<char> departing(line const &Result, TrackSamples const &Track, double const Detail)
{
	std::vector<char> off(Track.count, 0);
	for (std::size_t i = 0; i < Track.count; ++i)
		off[i] = std::abs(elevation(Result, Track.chainages[i]) - Track.elevations[i]) > Detail ? 1 : 0;
	return off;
}

// of the samples from First to Last those which a line through the others kept would leave by more than half of Detail: the one
// farthest from the chord of the two ends, and so on on either side of it
std::vector<char> bendsKept(TrackSamples const &Track, std::size_t const First, std::size_t const Last, double const Detail)
{
	auto const &chainages{Track.chainages};
	auto const &elevations{Track.elevations};
	std::vector<char> keep(Track.count, 0);
	keep[First] = 1;
	keep[Last] = 1;
	std::vector<std::pair<std::size_t, std::size_t>> stack{{First, Last}};
	while (false == stack.empty())
	{
		auto const [a, b]{stack.back()};
		stack.pop_back();
		if (b <= a + 1)
			continue;
		auto const run{std::max(1e-9, chainages[b] - chainages[a])};
		double worst{0.0};
		std::size_t index{a};
		for (auto k = a + 1; k < b; ++k)
		{
			auto const departure{std::abs(elevations[k] - (elevations[a] + (elevations[b] - elevations[a]) * (chainages[k] - chainages[a]) / run))};
			if (departure > worst)
			{
				worst = departure;
				index = k;
			}
		}
		if (worst > Detail * 0.5)
		{
			keep[index] = 1;
			stack.emplace_back(a, index);
			stack.emplace_back(index, b);
		}
	}
	return keep;
}

// the points of the line read between the samples First and Last go, the samples kept of them are bends to come
void takeBends(line &Result, TrackSamples const &Track, std::size_t const First, std::size_t const Last, double const Detail, std::vector<pvi> &Bends)
{
	auto const &chainages{Track.chainages};
	auto const &elevations{Track.elevations};
	auto const count{Track.count};
	auto const keep{bendsKept(Track, First, Last, Detail)};
	auto const low{chainages[First]};
	auto const high{chainages[Last]};
	Result.points.erase(std::remove_if(Result.points.begin() + 1, Result.points.end() - 1, [&](pvi const &Point) { return Point.chainage >= low - 0.5 && Point.chainage <= high + 0.5; }), Result.points.end() - 1);
	for (auto k = First; k <= Last; ++k)
		if (keep[k] != 0 && k > 0 && k + 1 < count)
		{
			pvi point;
			point.automatic = false;
			point.chainage = chainages[k];
			point.elevation = elevations[k];
			Bends.push_back(point);
		}
}

// the bends put into the line read, none nearer than 0.5 m to the one before it
void insertBends(line &Result, std::vector<pvi> const &Bends)
{
	Result.points.insert(Result.points.end() - 1, Bends.begin(), Bends.end());
	std::ranges::stable_sort(Result.points, {}, &pvi::chainage);
	std::vector<pvi> points;
	for (auto const &point : Result.points)
		if (points.empty() || point.chainage - points.back().chainage >= 0.5 || &point == &Result.points.back())
		{
			if (false == points.empty() && point.chainage - points.back().chainage < 0.5)
				points.pop_back();
			points.push_back(point);
		}
	Result.points = std::move(points);
}

// where the line read departs from the track by more than Detail, the bends of the track itself
void addBends(line &Result, TrackSamples const &Track, double const Detail)
{
	auto const count{Track.count};
	auto const off{departing(Result, Track, Detail)};
	std::vector<pvi> bends;
	for (std::size_t i = 0; i < count;)
	{
		if (off[i] == 0)
		{
			++i;
			continue;
		}
		auto const first{i > 0 ? i - 1 : i};
		while (i < count && off[i] != 0)
			++i;
		auto const last{std::min(i, count - 1)};
		takeBends(Result, Track, first, last, Detail, bends);
	}
	if (bends.empty())
		return;
	insertBends(Result, bends);
}

} // namespace

line recognize(std::vector<double> const &Chainages, std::vector<double> const &Elevations, std::vector<double> const &Grades, recognition const &Options)
{
	line result;
	auto const count{std::min({Chainages.size(), Elevations.size(), Grades.size()})};
	if (count < 2)
		return result;

	TrackSamples const track{Chainages, Elevations, count};
	auto parts{gradeParts(track, Grades, Options)};
	mergeParts(track, parts, Options);

	result.points.emplace_back(Chainages.front(), Elevations.front(), 0.0);
	for (std::size_t i = 0; i + 1 < parts.size(); ++i)
		addPointBetween(result, track, parts[i], parts[i + 1], Options);
	if (Chainages[count - 1] - result.points.back().chainage < 0.5 && result.points.size() > 1)
		result.points.pop_back();
	result.points.emplace_back(Chainages[count - 1], Elevations[count - 1], 0.0);

	radiiBySagitta(result, track);
	if (Options.detail <= 0.0)
		return result;
	addBends(result, track, Options.detail);
	return result;
}

namespace
{

// the humps of the ground, looked for crest by crest
class HumpSearch
{
  public:
	// Count: of the samples, at least two
	HumpSearch(std::vector<double> const &Chainages, std::vector<double> const &Ground, std::size_t const Count, context const &Context, double const Tolerance, std::vector<double> const &Tolerances);
	std::vector<hump> all() const;

  private:
	// the ground every few metres, the mean of the model about each, past its noise
	static double constexpr spacing{5.0};
	// the crest is the highest of the ground about it, the feet where the ground has fallen nearly as far as it falls within
	// the reach: some metres lower than the crest, not as many as of a hill or a bridge
	static double constexpr around{60.0}; // m
	static double constexpr farthest{300.0}; // m
	static double constexpr lowest{1.0}; // m
	static double constexpr highest{6.0}; // m
	// the grades just past the rounding of the crest fall away from it both ways, one of them more steeply than lines and
	// stations are laid, the two together a change of grade over some 50 m which no curve of 1250 m or more makes
	static double constexpr inner{10.0}; // m
	static double constexpr outer{40.0}; // m
	static double constexpr falling{5.0}; // per mille
	static double constexpr steep{25.0}; // per mille
	static double constexpr sharp{40.0}; // per mille
	// nowhere about the crest as steep as the banks of a bridge, the walls of a cutting
	static double constexpr wall{80.0}; // per mille
	// no switch on the crest; past it the fan, switches of their own length, not the shared timbers of the ones beside
	static double constexpr clear{15.0}; // m
	static double constexpr fan{150.0}; // m
	static double constexpr body{15.0}; // m
	static std::size_t constexpr fanning{2};

	// the grades the ground falls away from a crest with, and whether the fan lies past it
	struct Sides
	{
		double grades{0.0};
		double steepest{0.0};
		bool fanned{false};
	};

	static std::ptrdiff_t cellsOf(double const Distance) { return static_cast<std::ptrdiff_t>(std::lround(Distance / spacing)); }
	double at(std::ptrdiff_t const K) const { return K >= 0 && K < cells ? level[K] : std::numeric_limits<double>::quiet_NaN(); }
	bool higherAround(std::ptrdiff_t const C, double const Top) const;
	bool switchBy(double const Crest) const;
	std::ptrdiff_t footOf(std::ptrdiff_t const C, int const Side, double const Top, double const Low) const;
	bool wallBy(std::ptrdiff_t const C, int const Side) const;
	std::size_t switchesPast(double const Crest, int const Side) const;
	bool fallsAway(std::ptrdiff_t const C, int const Side, double const Top, hump &Found, Sides &Both) const;
	std::optional<hump> crestOf(std::ptrdiff_t const C) const;

	context const &facts;
	double origin;
	double end;
	std::ptrdiff_t cells;
	std::vector<double> level;
};

HumpSearch::HumpSearch(std::vector<double> const &Chainages, std::vector<double> const &Ground, std::size_t const Count, context const &Context, double const Tolerance, std::vector<double> const &Tolerances)
	: facts{Context}, origin{Chainages.front()}, end{Chainages[Count - 1]}, cells{static_cast<std::ptrdiff_t>(std::lround((end - origin) / spacing)) + 1}, level(cells, 0.0)
{
	std::vector taken(cells, 0);
	for (std::size_t i = 0; i < Count; ++i)
	{
		if (false == std::isfinite(Ground[i]) || (i < Tolerances.size() && Tolerances[i] > 0.0 && Tolerances[i] < Tolerance))
			continue;
		auto const k{std::clamp<std::ptrdiff_t>(std::lround((Chainages[i] - origin) / spacing), 0, cells - 1)};
		level[k] += Ground[i];
		++taken[k];
	}
	for (std::ptrdiff_t k = 0; k < cells; ++k)
		level[k] = taken[k] > 0 ? level[k] / taken[k] : std::numeric_limits<double>::quiet_NaN();
}

bool HumpSearch::higherAround(std::ptrdiff_t const C, double const Top) const
{
	for (auto k = C - cellsOf(around); k <= C + cellsOf(around); ++k)
		if (auto const other{at(k)}; std::isfinite(other) && (other > Top || (other == Top && k < C)))
			return true;
	return false;
}

bool HumpSearch::switchBy(double const Crest) const
{
	return std::ranges::any_of(facts.switches, [&](context::zone const &Zone) { return Zone.from < Crest + clear && Zone.to > Crest - clear; });
}

// how many cells from the crest its foot lies on the side
std::ptrdiff_t HumpSearch::footOf(std::ptrdiff_t const C, int const Side, double const Top, double const Low) const
{
	auto const reach{cellsOf(farthest)};
	for (std::ptrdiff_t d = 1; d <= reach; ++d)
		if (auto const height{at(C + Side * d)}; std::isfinite(height) && Top - height >= 0.9 * (Top - Low))
			return d;
	return reach;
}

bool HumpSearch::wallBy(std::ptrdiff_t const C, int const Side) const
{
	for (std::ptrdiff_t d = 0; d + 2 <= cellsOf(around); ++d)
	{
		auto const a{at(C + Side * d)};
		auto const b{at(C + Side * (d + 2))};
		if (std::isfinite(a) && std::isfinite(b) && std::abs(a - b) / (2.0 * spacing) * 1000.0 > wall)
			return true;
	}
	return false;
}

std::size_t HumpSearch::switchesPast(double const Crest, int const Side) const
{
	std::size_t past{0};
	for (auto const &zone : facts.switches)
		if (auto const distance{Side > 0 ? zone.from - Crest : Crest - zone.to}; zone.to - zone.from >= body && distance >= clear && distance <= fan)
			++past;
	return past;
}

// the ground on the side of the crest falls away from it as of a hump; Found takes its foot there, Both the grade
bool HumpSearch::fallsAway(std::ptrdiff_t const C, int const Side, double const Top, hump &Found, Sides &Both) const
{
	auto low{Top};
	std::ptrdiff_t seen{0};
	auto const reach{cellsOf(farthest)};
	for (std::ptrdiff_t d = 1; d <= reach; ++d)
		if (auto const height{at(C + Side * d)}; std::isfinite(height))
		{
			low = std::min(low, height);
			++seen;
		}
	if (seen < cellsOf(around) || Top - low < lowest || Top - low > highest)
		return false;
	Found.height = std::max(Found.height, Top - low);
	auto const foot{footOf(C, Side, Top, low)};
	// and on past the foot as far as the curve into the grade beyond
	(Side < 0 ? Found.from : Found.to) = std::clamp(Found.crest + Side * spacing * static_cast<double>(foot + cellsOf(25.0)), origin, end);
	auto const off{at(C + Side * cellsOf(inner))};
	auto const on{at(C + Side * cellsOf(outer))};
	if (false == std::isfinite(off) || false == std::isfinite(on))
		return false;
	auto const slope{(off - on) / (outer - inner) * 1000.0};
	if (slope < falling)
		return false;
	Both.grades += slope;
	Both.steepest = std::max(Both.steepest, slope);
	if (wallBy(C, Side))
		return false;
	Both.fanned = Both.fanned || switchesPast(Found.crest, Side) >= fanning;
	return true;
}

std::optional<hump> HumpSearch::crestOf(std::ptrdiff_t const C) const
{
	auto const top{at(C)};
	if (false == std::isfinite(top))
		return std::nullopt;
	if (higherAround(C, top))
		return std::nullopt;
	hump found;
	found.crest = origin + spacing * static_cast<double>(C);
	if (switchBy(found.crest))
		return std::nullopt;
	Sides both;
	for (int const side : {-1, 1})
		if (false == fallsAway(C, side, top, found, both))
			return std::nullopt;
	if (both.steepest < steep || both.grades < sharp || false == both.fanned)
		return std::nullopt;
	return found;
}

std::vector<hump> HumpSearch::all() const
{
	std::vector<hump> result;
	for (std::ptrdiff_t c = 0; c < cells; ++c)
		if (auto const found{crestOf(c)}; found && (result.empty() || found->crest > result.back().to))
			result.push_back(*found);
	return result;
}

} // namespace

std::vector<hump> humps(std::vector<double> const &Chainages, std::vector<double> const &Ground, context const &Context, double const Tolerance, std::vector<double> const &Tolerances)
{
	auto const count{std::min(Chainages.size(), Ground.size())};
	if (count < 2)
		return {};
	return HumpSearch{Chainages, Ground, count, Context, Tolerance, Tolerances}.all();
}

namespace
{

// what fit_ground was given
struct FitGiven
{
	std::vector<double> const &chainages;
	std::vector<double> const &ground;
	context const &facts;
	line const &settings;
	ground_fit const &options;
	std::vector<double> const &tolerances;
	std::vector<double> const &reaches;
};

// the samples of the ground on the nodes the line is sought on, and how closely the line has to keep to each of them
struct FitGrid : FitGiven
{
	// Unset: the line with its settings and no points yet; Count: of the samples; Length: of their chainages, a metre at least
	FitGrid(FitGiven const &Given, line const &Unset, std::size_t const Count, double const Length);

	double node(std::size_t const K) const { return origin + step * static_cast<double>(K); }
	bool onHump(double const Chainage) const;
	double least(double const Chainage) const;
	bool onSwitch(double const From, double const To) const;
	double told(std::size_t const I) const;
	double own(std::size_t const I) const { return followed[I] > 0.0 ? closeTo : told(I); }
	double reach(std::size_t const I) const;
	void followHumps();

	std::size_t count;
	double origin;
	// the line is sought on nodes a few metres apart, straight between them: the grade can change only at a node
	std::size_t nodes;
	double step;
	std::vector<std::size_t> cell;
	std::vector<double> part;
	// a change of grade at a node is the curve of the required radius around it. On a hump the least radius is the one of the
	// hump, though a convex curve over a switch is no sharper than switch_crest
	double required;
	double sharpest;
	bool startFixed;
	bool endFixed;
	double tolerance;
	// the ground the line follows however far it parts, and as closely as asked, where it parted longer than a structure would
	std::vector<double> followed;
	double closeTo;
};

// a height the line keeps between, on the nodes
struct HeldHeight
{
	std::size_t cell;
	double part;
	double low;
	double high;
	bool yielding;
};

// the line sought on the nodes: the heights which cost the least, by how far the ground is off them, how much the grade changes
// and what has to hold
class LineSearch
{
  public:
	LineSearch(FitGrid &Grid, line const &Unset);
	void run();
	// the line found, its height at each node
	std::vector<double> const &heights() const { return x; }
	std::vector<HeldHeight> const &held() const { return bounds; }

  private:
	// what has to hold, the heights of the joined ends, holds before the grades of the ends, and these before the limits of the
	// norms. A yielding bound counts as much as a kilometre of the ground off as far, and gives
	// way to the norms
	static double constexpr stiff{1e11};
	static double constexpr firm{1e9};
	static double constexpr leaning{1e3};
	// the steepness of the ground over a few metres, past the noise of the model
	static double constexpr chord{5.0};

	using TermList = std::initializer_list<std::pair<std::size_t, double>>;
	// the band of the curvature of the cost factored as L D L^T, with two diagonals below the main one
	struct Factors
	{
		std::vector<double> d;
		std::vector<double> l1;
		std::vector<double> l2;
	};
	// samples one after another whose ground parted from the line the same way
	struct PartedRun
	{
		std::vector<std::size_t> samples;
		std::size_t back{0};
		int side{0};
		double farthest{0.0};
		double steepest{0.0};
	};
	// the ground parted from the line from a loose end of it on
	struct LooseStretch
	{
		std::vector<std::size_t> samples;
		std::size_t behind{0};
		int way{0};
		double most{0.0};
	};
	void limitBends();
	void holdHeights();
	void startOnGround();

	void add(TermList const Terms, double const Value, double const Slope, double const Curvature);
	void square(TermList const Terms, double const Off, double const Weight) { add(Terms, Weight * Off * Off, 2.0 * Weight * Off, 2.0 * Weight); }
	void costOfGround(std::vector<double> const &Line);
	void costOfBends(std::vector<double> const &Line);
	void costOfGrades(std::vector<double> const &Line);
	void costOfEnds(std::vector<double> const &Line);
	void costOfHeights(std::vector<double> const &Line);
	double cost(std::vector<double> const &Line, bool const Derivatives);
	Factors factored() const;
	std::vector<double> newton() const;
	void descend();
	void solve();

	int partedSide(std::size_t const I, double const Off) const;
	bool closeRun(PartedRun &Run);
	void startRun(PartedRun &Run, int const Side, std::size_t const Previous) const;
	void extendRun(PartedRun &Run, std::size_t const I) const;
	bool followPartedRuns();
	bool takeIntoStretch(LooseStretch &Stretch, std::size_t const I, bool const Atend) const;
	bool followLooseEnd(bool const Atend);
	void followPartedGround();

	FitGrid &grid;
	std::vector<double> sagMax;
	std::vector<double> crestMax;
	std::vector<HeldHeight> bounds;
	// a change of grade costs the price times its size, so the line breaks where the ground keeps away from it long enough to
	// be worth it. The ground costs the square of its distance over its tolerance; past its reach ever less, up to a bound:
	// what parts from the line, a bridge, a viaduct, a wall, a track on another level, is gone past rather than followed. The
	// bends are no sharper than the radius of the norms and the grades no steeper than the limit
	double price;
	double gradeMax;
	std::vector<double> x;
	// the cost of a line, with its slope and the band of its curvature when asked. The distance of the ground counts up to
	// its tolerance times the root of the spread, the size of a change of grade is rounded off within the flat
	double spread{256.0};
	double flat;
	std::vector<double> gradient;
	std::vector<double> diagonal;
	std::vector<double> firstBelow;
	std::vector<double> secondBelow;
	double total{0.0};
	bool derivatives{false};
};

// the design made of the line found: points of intersection with their curves, as few as keep to the line
class LineDesign
{
  public:
	// Heights: of the line found; Bounds: the heights it was held between; Unset: the line with its settings and no points yet
	LineDesign(FitGrid const &Grid, std::vector<double> const &Heights, std::vector<HeldHeight> const &Bounds, line const &Unset) : grid{Grid}, x{Heights}, bounds{Bounds}, result{Unset} {}
	line run();

  private:
	// of the points of a design the bends of the line they stand for
	struct Bends
	{
		std::vector<double> rooms{0.0};
		std::vector<double> lengths{0.0};
		// the first node of the bend of each point and the one past its last
		std::vector<std::pair<std::size_t, std::size_t>> runs{{0, 0}};
	};

	double change(std::size_t const K) const { return (x[K - 1] - 2.0 * x[K] + x[K + 1]) / grid.step; }
	// the least change of grade at a node which is a bend
	double significant() const { return grid.sharpest * 0.01; }
	bool bends(std::size_t const K) const { return std::abs(change(K)) >= significant(); }
	void breakGradesNotTaken();
	void limitDepartures();
	double departureOf(line const &Line, double const From, double const To) const;
	std::size_t layPoint(std::size_t const First, std::set<std::size_t> const &Splits, Bends &Laid);
	void layPoints(std::set<std::size_t> const &Splits, Bends &Laid);
	void roundPoint(std::size_t const I, Bends const &Laid);
	bool splitBends(Bends const &Laid, std::set<std::size_t> &Splits) const;
	void design();

	std::ptrdiff_t errors(line const &Line) const;
	void widenCrestsOnSwitches(std::ptrdiff_t &Faults);
	void breakJoints(std::ptrdiff_t &Faults);
	std::optional<line> withLooseGrades(std::ptrdiff_t const Faults) const;
	void addMerged(std::size_t const I, double const From, std::vector<std::pair<double, line>> &Candidates) const;
	std::vector<std::pair<double, line>> simpler() const;
	void simplify(std::ptrdiff_t Faults);

	FitGrid const &grid;
	std::vector<double> const &x;
	std::vector<HeldHeight> const &bounds;
	line result;
	// the design keeps within half the tolerance of the line found, the one of the ground agreeing with it
	std::vector<double> limit;
};

FitGrid::FitGrid(FitGiven const &Given, line const &Unset, std::size_t const Count, double const Length)
	: FitGiven{Given}, count{Count}, origin{Given.chainages.front()}, nodes{std::max<std::size_t>(3, static_cast<std::size_t>(std::ceil(Length / 5.0)) + 1)},
	  step{Length / static_cast<double>(nodes - 1)}, cell(Count), part(Count), required{std::ceil(required_radius(Unset) / 10.0) * 10.0}, sharpest{step / (required * 1.001)},
	  startFixed{Given.settings.join_start && Given.facts.start_joined}, endFixed{Given.settings.join_end && Given.facts.end_joined}, tolerance{std::max(0.01, Given.options.tolerance)}, followed(Count, 0.0),
	  closeTo{Given.options.follow_tolerance > 0.0 ? std::max(0.005, Given.options.follow_tolerance) : tolerance}
{
	for (std::size_t i = 0; i < count; ++i)
	{
		auto const at{std::clamp((chainages[i] - origin) / step, 0.0, static_cast<double>(nodes - 1))};
		cell[i] = std::min(nodes - 2, static_cast<std::size_t>(at));
		part[i] = at - static_cast<double>(cell[i]);
	}
	followHumps();
}

bool FitGrid::onHump(double const Chainage) const
{
	return std::ranges::any_of(options.humps, [&](hump const &Hump) { return Chainage >= Hump.from && Chainage <= Hump.to; });
}

double FitGrid::least(double const Chainage) const
{
	return options.hump_radius > 0.0 && onHump(Chainage) ? std::min(required, std::ceil(options.hump_radius / 10.0) * 10.0) : required;
}

bool FitGrid::onSwitch(double const From, double const To) const
{
	return std::ranges::any_of(facts.switches, [&](auto const &Zone) { return Zone.to > From && Zone.from < To; });
}

double FitGrid::told(std::size_t const I) const
{
	return I < tolerances.size() && tolerances[I] > 0.0 ? std::max(0.005, tolerances[I]) : tolerance;
}

double FitGrid::reach(std::size_t const I) const
{
	if (followed[I] > 0.0)
		return followed[I];
	if (I < reaches.size() && reaches[I] > 0.0)
		return std::max(0.005, reaches[I]);
	return told(I);
}

void FitGrid::followHumps()
{
	for (auto const &hump : options.humps)
		for (std::size_t i = 0; i < count; ++i)
			if (std::isfinite(ground[i]) && told(i) >= tolerance && chainages[i] >= hump.from && chainages[i] <= hump.to)
				followed[i] = hump.height + tolerance;
}

LineSearch::LineSearch(FitGrid &Grid, line const &Unset)
	: grid{Grid}, sagMax(Grid.nodes), crestMax(Grid.nodes), price{24000.0 * Grid.tolerance * Grid.tolerance},
	  gradeMax{(Grid.options.grade_max > 0.0 ? Grid.options.grade_max : Unset.norms.grade_max) / 1000.0}, x(Grid.nodes), flat{Grid.sharpest}, gradient(Grid.nodes), diagonal(Grid.nodes),
	  firstBelow(Grid.nodes), secondBelow(Grid.nodes)
{
	limitBends();
	holdHeights();
}

void LineSearch::limitBends()
{
	for (std::size_t k = 0; k < grid.nodes; ++k)
	{
		auto const radius{grid.least(grid.node(k))};
		crestMax[k] = grid.step / (radius * 1.001);
		sagMax[k] = crestMax[k];
		// a sharper one keeps its curve off the switches
		if (radius < switch_crest)
			for (auto const &zone : grid.facts.switches)
				crestMax[k] = std::min(crestMax[k], std::max(grid.step / (switch_crest * 1.001), 2.0 * std::max(zone.from - grid.node(k), grid.node(k) - zone.to) / (radius * 1.001)));
	}
}

void LineSearch::holdHeights()
{
	for (auto const &bound : grid.options.bounds)
	{
		auto const at{std::clamp((bound.chainage - grid.origin) / grid.step, 0.0, static_cast<double>(grid.nodes - 1))};
		auto const within{std::min(grid.nodes - 2, static_cast<std::size_t>(at))};
		bounds.emplace_back(within, at - static_cast<double>(within), std::min(bound.low, bound.high), std::max(bound.low, bound.high), bound.yielding);
	}
	// the bounds which contradict each other about one place, as of two crossovers into lines fitted apart in height, hold as far
	// as both can: the line keeps between them. Held both, it would tear itself apart over them
	std::ranges::stable_sort(bounds, {}, [](HeldHeight const &Bound) { return static_cast<double>(Bound.cell) + Bound.part; });
	for (std::size_t first = 0; first < bounds.size();)
	{
		auto last{first + 1};
		while (last < bounds.size() && static_cast<double>(bounds[last].cell) + bounds[last].part - static_cast<double>(bounds[first].cell) - bounds[first].part <= 1.0)
			++last;
		auto low{-std::numeric_limits<double>::max()};
		auto high{std::numeric_limits<double>::max()};
		for (auto i = first; i < last; ++i)
		{
			low = std::max(low, bounds[i].low);
			high = std::min(high, bounds[i].high);
		}
		if (low > high)
			for (auto i = first; i < last; ++i)
			{
				bounds[i].low = high;
				bounds[i].high = low;
			}
		first = last;
	}
}

void LineSearch::startOnGround()
{
	std::size_t i{0};
	for (std::size_t k = 0; k < grid.nodes; ++k)
	{
		while (i + 1 < grid.count && grid.chainages[i] < grid.node(k))
			++i;
		auto j{i};
		while (j > 0 && false == std::isfinite(grid.ground[j]))
			--j;
		while (j + 1 < grid.count && false == std::isfinite(grid.ground[j]))
			++j;
		x[k] = grid.ground[j];
	}
}

void LineSearch::add(TermList const Terms, double const Value, double const Slope, double const Curvature)
{
	total += Value;
	if (false == derivatives)
		return;
	for (auto const &[a, ca] : Terms)
	{
		gradient[a] += Slope * ca;
		for (auto const &[b, cb] : Terms)
		{
			if (b == a)
				diagonal[a] += Curvature * ca * cb;
			else if (b == a + 1)
				firstBelow[a] += Curvature * ca * cb;
			else if (b == a + 2)
				secondBelow[a] += Curvature * ca * cb;
		}
	}
}

void LineSearch::costOfGround(std::vector<double> const &Line)
{
	for (std::size_t i = 0; i < grid.count; ++i)
	{
		if (false == std::isfinite(grid.ground[i]))
			continue;
		auto const off{Line[grid.cell[i]] * (1.0 - grid.part[i]) + Line[grid.cell[i] + 1] * grid.part[i] - grid.ground[i]};
		auto const agreeing{spread * grid.reach(i) * grid.reach(i)};
		auto const share{agreeing / (agreeing + off * off)};
		auto const weight{grid.tolerance * grid.tolerance / (grid.own(i) * grid.own(i))};
		add({{grid.cell[i], 1.0 - grid.part[i]}, {grid.cell[i] + 1, grid.part[i]}}, weight * off * off * share, weight * 2.0 * off * share * share, weight * 2.0 * share * share);
	}
}

void LineSearch::costOfBends(std::vector<double> const &Line)
{
	for (std::size_t k = 1; k + 1 < grid.nodes; ++k)
	{
		auto const terms = {std::pair{k - 1, 1.0 / grid.step}, std::pair{k, -2.0 / grid.step}, std::pair{k + 1, 1.0 / grid.step}};
		auto const bend{(Line[k - 1] - 2.0 * Line[k] + Line[k + 1]) / grid.step};
		auto const root{std::sqrt(bend * bend + flat * flat)};
		add(terms, price * root, price * bend / root, price * flat * flat / (root * root * root));
		if (auto const most{bend > 0.0 ? sagMax[k] : crestMax[k]}; std::abs(bend) > most)
			square(terms, bend - std::copysign(most, bend), firm);
	}
}

void LineSearch::costOfGrades(std::vector<double> const &Line)
{
	for (std::size_t k = 0; k + 1 < grid.nodes; ++k)
	{
		auto const slope{(Line[k + 1] - Line[k]) / grid.step};
		if (std::abs(slope) > gradeMax)
			square({{k, -1.0 / grid.step}, {k + 1, 1.0 / grid.step}}, slope - std::copysign(gradeMax, slope), firm);
	}
}

void LineSearch::costOfEnds(std::vector<double> const &Line)
{
	if (grid.startFixed)
	{
		square({{0, 1.0}}, Line[0] - grid.facts.start_elevation, stiff);
		if (grid.options.hold_grades)
			square({{0, -1.0 / grid.step}, {1, 1.0 / grid.step}}, (Line[1] - Line[0]) / grid.step - grid.facts.start_grade, firm * 10.0);
	}
	if (grid.endFixed)
	{
		square({{grid.nodes - 1, 1.0}}, Line[grid.nodes - 1] - grid.facts.end_elevation, stiff);
		if (grid.options.hold_grades)
			square({{grid.nodes - 2, -1.0 / grid.step}, {grid.nodes - 1, 1.0 / grid.step}}, (Line[grid.nodes - 1] - Line[grid.nodes - 2]) / grid.step - grid.facts.end_grade, firm * 10.0);
	}
}

void LineSearch::costOfHeights(std::vector<double> const &Line)
{
	for (auto const &bound : bounds)
	{
		auto const height{Line[bound.cell] * (1.0 - bound.part) + Line[bound.cell + 1] * bound.part};
		if (height < bound.low || height > bound.high)
			square({{bound.cell, 1.0 - bound.part}, {bound.cell + 1, bound.part}}, height - std::clamp(height, bound.low, bound.high), bound.yielding ? leaning : firm * 10.0);
	}
}

double LineSearch::cost(std::vector<double> const &Line, bool const Derivatives)
{
	derivatives = Derivatives;
	if (Derivatives)
	{
		std::ranges::fill(gradient, 0.0);
		std::ranges::fill(diagonal, 1e-9);
		std::ranges::fill(firstBelow, 0.0);
		std::ranges::fill(secondBelow, 0.0);
	}
	total = 0.0;
	costOfGround(Line);
	costOfBends(Line);
	costOfGrades(Line);
	costOfEnds(Line);
	costOfHeights(Line);
	return total;
}

LineSearch::Factors LineSearch::factored() const
{
	Factors band{std::vector<double>(grid.nodes), std::vector<double>(grid.nodes, 0.0), std::vector<double>(grid.nodes, 0.0)};
	auto &d{band.d};
	auto &l1{band.l1};
	auto &l2{band.l2};
	for (std::size_t i = 0; i < grid.nodes; ++i)
	{
		d[i] = diagonal[i] - (i >= 1 ? l1[i - 1] * l1[i - 1] * d[i - 1] : 0.0) - (i >= 2 ? l2[i - 2] * l2[i - 2] * d[i - 2] : 0.0);
		if (i + 1 < grid.nodes)
			l1[i] = (firstBelow[i] - (i >= 1 ? l2[i - 1] * l1[i - 1] * d[i - 1] : 0.0)) / d[i];
		if (i + 2 < grid.nodes)
			l2[i] = secondBelow[i] / d[i];
	}
	return band;
}

// the step of Newton, the band factored as L D L^T with two diagonals below the main one
std::vector<double> LineSearch::newton() const
{
	auto const band{factored()};
	auto const &d{band.d};
	auto const &l1{band.l1};
	auto const &l2{band.l2};
	std::vector<double> z(grid.nodes);
	for (std::size_t i = 0; i < grid.nodes; ++i)
		z[i] = -gradient[i] - (i >= 1 ? l1[i - 1] * z[i - 1] : 0.0) - (i >= 2 ? l2[i - 2] * z[i - 2] : 0.0);
	for (std::size_t i = 0; i < grid.nodes; ++i)
		z[i] /= d[i];
	for (auto i = grid.nodes - 1; i-- > 0;)
		z[i] -= l1[i] * z[i + 1] + (i + 2 < grid.nodes ? l2[i] * z[i + 2] : 0.0);
	return z;
}

// the line taken down the cost as it stands, by steps of Newton, each shortened until the cost falls
void LineSearch::descend()
{
	auto current{cost(x, true)};
	for (int pass = 0; pass < 100; ++pass)
	{
		auto const direction{newton()};
		auto descent{0.0};
		for (std::size_t k = 0; k < grid.nodes; ++k)
			descent += gradient[k] * direction[k];
		std::vector<double> trial(grid.nodes);
		auto length{1.0};
		for (;; length *= 0.5)
		{
			for (std::size_t k = 0; k < grid.nodes; ++k)
				trial[k] = x[k] + length * direction[k];
			if (cost(trial, false) <= current + 1e-4 * length * descent || length < 1e-6)
				break;
		}
		auto moved{0.0};
		for (std::size_t k = 0; k < grid.nodes; ++k)
			moved = std::max(moved, std::abs(length * direction[k]));
		x = std::move(trial);
		current = cost(x, true);
		if (moved < 1e-5)
			break;
	}
}

// the spread and the flat narrow down level by level, each level going on from the line of the one before: from nearly
// all the ground agreeing and changes of grade costing their square, to the tolerance and their size
void LineSearch::solve()
{
	spread = 256.0;
	flat = grid.sharpest;
	for (;;)
	{
		descend();
		if (spread <= 1.0 && flat <= 1e-6)
			break;
		spread = std::max(1.0, spread * 0.5);
		flat = std::max(1e-6, flat * 0.5);
	}
}

// the way the ground of the sample has parted from the line by Off, farther than its reach: 1 below the line, -1 above it, 0 not
// parted, or followed already
int LineSearch::partedSide(std::size_t const I, double const Off) const
{
	if (grid.followed[I] > 0.0)
		return 0;
	if (Off > grid.reach(I))
		return 1;
	if (Off < -grid.reach(I))
		return -1;
	return 0;
}

// the run comes to its end: followed from now on where it is long enough, not too far from the line nor too steep
bool LineSearch::closeRun(PartedRun &Run)
{
	auto &run{Run.samples};
	auto more{false};
	if (Run.side != 0 && grid.chainages[run.back()] - grid.chainages[run.front()] > grid.options.follow_length && Run.farthest <= grid.options.follow_height && Run.steepest <= grid.options.follow_steepest / 1000.0)
	{
		for (auto const i : run)
			if (grid.followed[i] <= 0.0)
				grid.followed[i] = Run.farthest + grid.tolerance;
		more = true;
	}
	Run.side = 0;
	run.clear();
	return more;
}

void LineSearch::startRun(PartedRun &Run, int const Side, std::size_t const Previous) const
{
	Run.side = Side;
	Run.back = 0;
	Run.farthest = 0.0;
	Run.steepest = 0.0;
	if (Previous < grid.count)
		Run.samples.push_back(Previous);
}

void LineSearch::extendRun(PartedRun &Run, std::size_t const I) const
{
	auto &run{Run.samples};
	auto &back{Run.back};
	while (back + 1 < run.size() && grid.chainages[I] - grid.chainages[run[back + 1]] >= chord)
		++back;
	if (false == run.empty() && grid.chainages[I] - grid.chainages[run[back]] >= chord)
		Run.steepest = std::max(Run.steepest, std::abs(grid.ground[I] - grid.ground[run[back]]) / (grid.chainages[I] - grid.chainages[run[back]]));
	run.push_back(I);
}

// the ground parted from the line farther along than a structure is long, not as far as a viaduct or a hill over a tunnel
// keep it, and nowhere as steep as the banks and the walls under a bridge, is none: a hump, a rise, a hollow the line goes
// over. It agrees with the line however far it is, and the line is sought again. The ground which tells the height no more
// closely than the tolerance counts, the model, not the rail tops beside; its steepness over a few metres, past the noise
// of the model
bool LineSearch::followPartedRuns()
{
	auto more{false};
	PartedRun run;
	std::size_t previous{grid.count};
	for (std::size_t i = 0; i < grid.count; ++i)
	{
		if (false == std::isfinite(grid.ground[i]) || grid.told(i) < grid.tolerance)
			continue;
		auto const off{x[grid.cell[i]] * (1.0 - grid.part[i]) + x[grid.cell[i] + 1] * grid.part[i] - grid.ground[i]};
		auto const now{partedSide(i, off)};
		if (now != run.side)
		{
			more = closeRun(run) || more;
			if (now != 0)
				startRun(run, now, previous);
		}
		if (now != 0)
		{
			run.farthest = std::max(run.farthest, std::abs(off));
			extendRun(run, i);
		}
		previous = i;
	}
	more = closeRun(run) || more;
	return more;
}

// the stretch takes the sample, the next one from the loose end on; false: the stretch ends before it
bool LineSearch::takeIntoStretch(LooseStretch &Stretch, std::size_t const I, bool const Atend) const
{
	auto &stretch{Stretch.samples};
	auto &behind{Stretch.behind};
	// the ground coming to an end short of the end of the line: what's past it isn't ground, the line ends on a structure
	if (stretch.empty() && std::abs(grid.chainages[I] - grid.chainages[Atend ? grid.count - 1 : 0]) > chord)
		return false;
	auto const off{x[grid.cell[I]] * (1.0 - grid.part[I]) + x[grid.cell[I] + 1] * grid.part[I] - grid.ground[I]};
	auto const now{partedSide(I, off)};
	if (now == 0 || (Stretch.way != 0 && now != Stretch.way))
		return false;
	Stretch.way = now;
	while (behind + 1 < stretch.size() && std::abs(grid.chainages[I] - grid.chainages[stretch[behind + 1]]) >= chord)
		++behind;
	if (false == stretch.empty())
		if (auto const along{std::abs(grid.chainages[I] - grid.chainages[stretch[behind]])}; along >= chord && std::abs(grid.ground[I] - grid.ground[stretch[behind]]) / along > grid.options.follow_steepest / 1000.0)
			return false;
	Stretch.most = std::max(Stretch.most, std::abs(off));
	stretch.push_back(I);
	return true;
}

// a structure comes to an end. The ground parted from the line up to a loose end of it, however far, back to the first bank or
// wall, is only the line going on at the grade it left the ground with, as six metres under a level field past a viaduct it
// had to keep to
bool LineSearch::followLooseEnd(bool const Atend)
{
	LooseStretch found;
	for (std::size_t index = 0; index < grid.count; ++index)
	{
		auto const i{Atend ? grid.count - 1 - index : index};
		if (false == std::isfinite(grid.ground[i]) || grid.told(i) < grid.tolerance)
			continue;
		if (false == takeIntoStretch(found, i, Atend))
			break;
	}
	auto const &stretch{found.samples};
	if (stretch.empty() || std::abs(grid.chainages[stretch.back()] - grid.chainages[stretch.front()]) <= grid.options.follow_length)
		return false;
	for (auto const i : stretch)
		grid.followed[i] = found.most + grid.tolerance;
	return true;
}

void LineSearch::followPartedGround()
{
	for (int round = 0; round < 3 && grid.options.follow_length > 0.0; ++round)
	{
		auto more{followPartedRuns()};
		if (false == grid.startFixed)
			more = followLooseEnd(false) || more;
		if (false == grid.endFixed)
			more = followLooseEnd(true) || more;
		if (false == more)
			break;
		solve();
	}
}

void LineSearch::run()
{
	startOnGround();
	solve();
	followPartedGround();
}

// an end whose grade the line couldn't take over keeps only its height, the grade breaks at the joint
void LineDesign::breakGradesNotTaken()
{
	if (grid.startFixed && std::abs((x[1] - x[0]) / grid.step - grid.facts.start_grade) > significant())
		result.join_start = false;
	if (grid.endFixed && std::abs((x[grid.nodes - 1] - x[grid.nodes - 2]) / grid.step - grid.facts.end_grade) > significant())
		result.join_end = false;
}

void LineDesign::limitDepartures()
{
	limit.assign(grid.nodes, grid.tolerance);
	for (std::size_t i = 0; i < grid.count; ++i)
		if (std::isfinite(grid.ground[i]) && std::abs(grid.ground[i] - (x[grid.cell[i]] * (1.0 - grid.part[i]) + x[grid.cell[i] + 1] * grid.part[i])) <= grid.reach(i))
			for (auto const k : {grid.cell[i], grid.cell[i] + 1})
				limit[k] = std::min(limit[k], grid.own(i));
	for (auto const &bound : bounds)
		for (auto const k : {bound.cell, bound.cell + 1})
			limit[k] = std::min(limit[k], std::max(0.001, (bound.high - bound.low) * 0.5));
}

double LineDesign::departureOf(line const &Line, double const From, double const To) const
{
	auto worst{0.0};
	for (std::size_t k = 0; k < grid.nodes; ++k)
		if (grid.node(k) >= From && grid.node(k) <= To)
			worst = std::max(worst, std::abs(elevation(Line, grid.node(k)) - x[k]) / limit[k]);
	return worst;
}

// the point of the bend which starts at the node First; the node past the bend
std::size_t LineDesign::layPoint(std::size_t const First, std::set<std::size_t> const &Splits, Bends &Laid)
{
	auto k{First};
	auto const sign{change(k) > 0.0};
	double sum{0.0};
	double moment{0.0};
	for (; k + 1 < grid.nodes && bends(k) && (change(k) > 0.0) == sign && (k == First || false == Splits.contains(k)); ++k)
	{
		sum += change(k);
		moment += change(k) * grid.node(k);
	}
	auto const at{moment / sum};
	pvi const point{at, x[First] + (x[First] - x[First - 1]) / grid.step * (at - grid.node(First))};
	auto const room{std::min(at - grid.node(First) + grid.step * 0.5, grid.node(k - 1) + grid.step * 0.5 - at)};
	result.points.push_back(point);
	Laid.rooms.push_back(room);
	Laid.lengths.push_back(grid.node(k - 1) - grid.node(First) + grid.step);
	Laid.runs.emplace_back(First, k);
	return k;
}

// the design: the changes of grade along a bend, one after another the same way, are one point of intersection where
// the grades before and after them meet. No change at a node is sharper than the required radius, so the curve of that
// radius stays within the nodes of its bend; where the ends held the line sharper, the curve is as sharp as the line
void LineDesign::layPoints(std::set<std::size_t> const &Splits, Bends &Laid)
{
	result.points.emplace_back(grid.origin, x[0]);
	for (std::size_t k = 1; k + 1 < grid.nodes;)
	{
		if (false == bends(k))
		{
			++k;
			continue;
		}
		k = layPoint(k, Splits, Laid);
	}
	result.points.emplace_back(grid.node(grid.nodes - 1), x[grid.nodes - 1]);
	Laid.rooms.push_back(0.0);
	Laid.lengths.push_back(0.0);
	Laid.runs.emplace_back(grid.nodes, grid.nodes);
}

// the curve of the required radius where it has room, off the curves beside; where it hasn't, as sharp as the room lets it
// be. On a hump as long as the bend of the line, no sharper than the radius of the hump, nor than a switch lets a convex one
void LineDesign::roundPoint(std::size_t const I, Bends const &Laid)
{
	auto const &rooms{Laid.rooms};
	auto const &lengths{Laid.lengths};
	auto const turn{std::abs(grade_after(result, I) - grade_after(result, I - 1))};
	if (turn * 1000.0 <= result.norms.curve_threshold + 1e-6)
	{
		// a change no curve needs breaks bare, but not on a switch
		if (auto const at{result.points[I].chainage}; turn > 1e-9 && grid.onSwitch(at, at))
		{
			result.points[I].radius = std::min(grid.required, 2.0 * std::max(0.0, rooms[I] - 1e-4) / turn);
			result.points[I].automatic = false;
		}
		return;
	}
	auto const radius{grid.least(result.points[I].chainage)};
	auto bent{radius < grid.required ? std::clamp(std::ceil(lengths[I] / turn / 10.0) * 10.0, radius, grid.required) : grid.required};
	if (auto const at{result.points[I].chainage}; bent < switch_crest && grade_after(result, I) < grade_after(result, I - 1) && grid.onSwitch(at - bent * turn * 0.5, at + bent * turn * 0.5))
		bent = switch_crest;
	if (bent * turn * 0.5 > rooms[I] - 1e-4)
	{
		result.points[I].radius = 2.0 * std::max(0.0, rooms[I] - 1e-4) / turn;
		result.points[I].automatic = false;
	}
	else if (bent < grid.required)
	{
		result.points[I].radius = bent;
		result.points[I].automatic = false;
	}
}

// a bend which one point can't keep to, as a long gentle one the curve of the required radius cuts across, is two, split by
// its middle, each of them tried again: the nodes a run of bends is split before
bool LineDesign::splitBends(Bends const &Laid, std::set<std::size_t> &Splits) const
{
	auto split{false};
	for (std::size_t i = 1; i + 1 < result.points.size(); ++i)
	{
		auto const [first, past]{Laid.runs[i]};
		if (past - first < 2 || departureOf(result, grid.node(first - 1), grid.node(past)) <= 0.5)
			continue;
		auto middle{first + 1};
		while (middle + 1 < past && grid.node(middle) < result.points[i].chainage)
			++middle;
		split = Splits.insert(middle).second || split;
	}
	return split;
}

void LineDesign::design()
{
	auto const unset{result};
	std::set<std::size_t> splits;
	for (;;)
	{
		result = unset;
		Bends laid;
		layPoints(splits, laid);
		for (std::size_t i = 1; i + 1 < result.points.size(); ++i)
			roundPoint(i, laid);
		assign_radii(result);
		if (false == splitBends(laid, splits))
			break;
	}
}

std::ptrdiff_t LineDesign::errors(line const &Line) const
{
	auto completed{Line};
	complete(completed, grid.facts);
	auto const found{check(completed, grid.facts)};
	return std::ranges::count_if(found, [](issue const &Issue) { return Issue.error; });
}

// a convex curve over a switch which the room of its bend cut sharper than a switch may lie on takes the radius it may have,
// as far as the curves beside leave it room
void LineDesign::widenCrestsOnSwitches(std::ptrdiff_t &Faults)
{
	for (std::size_t i = 1; Faults > 0 && i + 1 < result.points.size(); ++i)
	{
		auto const turn{grade_after(result, i) - grade_after(result, i - 1)};
		auto const radius{result.points[i].radius};
		if (auto const at{result.points[i].chainage}; radius <= 0.0 || radius >= switch_crest || turn >= 0.0 || false == grid.onSwitch(at + radius * turn * 0.5, at - radius * turn * 0.5))
			continue;
		auto wider{result};
		wider.points[i].radius = switch_crest;
		wider.points[i].automatic = false;
		if (auto const fewer{errors(wider)}; fewer < Faults)
		{
			result = std::move(wider);
			Faults = fewer;
		}
	}
}

// an end whose grade the curve of the joint can't take over without a fault breaks at the joint
void LineDesign::breakJoints(std::ptrdiff_t &Faults)
{
	for (auto *join : {&result.join_start, &result.join_end})
		if (Faults > 0 && *join)
		{
			*join = false;
			if (auto const fewer{errors(result)}; fewer < Faults)
				Faults = fewer;
			else
				*join = true;
		}
}

// where the line can't bend from the grades of its ends into the ground within the norms, as a short piece between two
// lines, the grades break at the joints: the line keeps only the heights of the ends
std::optional<line> LineDesign::withLooseGrades(std::ptrdiff_t const Faults) const
{
	if (Faults > 0 && grid.options.hold_grades && (grid.startFixed || grid.endFixed))
	{
		auto loose{grid.options};
		loose.hold_grades = false;
		if (auto again{fit_ground(grid.chainages, grid.ground, grid.facts, grid.settings, loose, grid.tolerances, grid.reaches)}; errors(again) < Faults)
			return again;
	}
	return std::nullopt;
}

// the design with the points I and the one after it, bending the same way, made one
void LineDesign::addMerged(std::size_t const I, double const From, std::vector<std::pair<double, line>> &Candidates) const
{
	auto const &points{result.points};
	auto const last{points.size() - 1};
	auto const before{grade_after(result, I - 1)};
	auto const between{grade_after(result, I)};
	auto const after{grade_after(result, I + 1)};
	if ((between - before) * (after - between) <= 0.0)
		return;
	auto const at{(points[I + 1].elevation - points[I].elevation + before * points[I].chainage - after * points[I + 1].chainage) / (before - after)};
	auto merged{result};
	merged.points[I] = {at, points[I].elevation + before * (at - points[I].chainage)};
	merged.points.erase(merged.points.begin() + I + 1);
	assign_radii(merged);
	Candidates.emplace_back(departureOf(merged, From, points[std::min(last, I + 3)].chainage), std::move(merged));
}

// the designs a point simpler, each with how far it departs from the line found
std::vector<std::pair<double, line>> LineDesign::simpler() const
{
	auto const &points{result.points};
	auto const last{points.size() - 1};
	std::vector<std::pair<double, line>> candidates;
	for (std::size_t i = 1; i < last; ++i)
	{
		auto const from{points[i >= 2 ? i - 2 : 0].chainage};
		auto dropped{result};
		dropped.points.erase(dropped.points.begin() + i);
		assign_radii(dropped);
		candidates.emplace_back(departureOf(dropped, from, points[std::min(last, i + 2)].chainage), std::move(dropped));
		if (i + 1 < last)
			addMerged(i, from, candidates);
	}
	return candidates;
}

// then the simplest design which keeps within half the tolerance of the line found: a point is dropped, or two bending the
// same way become one, as long as that departs the least and adds no fault
void LineDesign::simplify(std::ptrdiff_t Faults)
{
	for (;;)
	{
		auto candidates{simpler()};
		// stable: of the candidates which depart alike the first one, with every standard library
		std::ranges::stable_sort(candidates, {}, &std::pair<double, line>::first);
		auto const chosen{std::ranges::find_if(candidates, [&](auto const &Candidate) { return Candidate.first <= 0.5 && errors(Candidate.second) <= Faults; })};
		if (chosen == candidates.end())
			break;
		result = std::move(chosen->second);
		Faults = errors(result);
	}
}

line LineDesign::run()
{
	breakGradesNotTaken();
	limitDepartures();
	design();
	auto faults{errors(result)};
	widenCrestsOnSwitches(faults);
	breakJoints(faults);
	if (auto again{withLooseGrades(faults)})
		return std::move(*again);
	simplify(faults);
	return std::move(result);
}

} // namespace

line fit_ground(std::vector<double> const &Chainages, std::vector<double> const &Ground, context const &Context, line const &Settings, ground_fit const &Options, std::vector<double> const &Tolerances,
                std::vector<double> const &Reaches)
{
	line result;
	result.speed = Settings.speed;
	result.norms = Settings.norms;
	result.join_start = Settings.join_start;
	result.join_end = Settings.join_end;
	auto const count{std::min(Chainages.size(), Ground.size())};
	if (count < 2 || std::none_of(Ground.begin(), Ground.begin() + count, [](double const Height) { return std::isfinite(Height); }))
		return result;
	auto const origin{Chainages.front()};
	auto const length{Chainages[count - 1] - origin};
	if (length < 1.0)
		return result;
	FitGrid grid{{Chainages, Ground, Context, Settings, Options, Tolerances, Reaches}, result, count, length};
	LineSearch search{grid, result};
	search.run();
	return LineDesign{grid, search.heights(), search.held(), result}.run();
}

std::vector<departure> departures(line const &Line, std::vector<double> const &Chainages, std::vector<double> const &Ground, double const Tolerance)
{
	std::vector<departure> result;
	auto const count{std::min(Chainages.size(), Ground.size())};
	auto const off = [&](std::size_t const I) { return std::isfinite(Ground[I]) ? Ground[I] - elevation(Line, Chainages[I]) : 0.0; };
	for (std::size_t i = 0; i < count;)
	{
		if (std::abs(off(i)) <= Tolerance)
		{
			++i;
			continue;
		}
		departure stretch;
		stretch.from = Chainages[i];
		auto const below{off(i) < 0.0};
		for (; i < count && std::abs(off(i)) > Tolerance && (off(i) < 0.0) == below; ++i)
		{
			if (std::abs(off(i)) > std::abs(stretch.depth))
				stretch.depth = off(i);
			stretch.to = Chainages[i];
		}
		result.push_back(stretch);
	}
	return result;
}

std::vector<departure> bridged(std::vector<double> const &Chainages, std::vector<double> const &Heights, std::vector<double> const &Ground, double const Depth, double const Steepest)
{
	std::vector<departure> result;
	auto const count{std::min({Chainages.size(), Heights.size(), Ground.size()})};
	auto const under = [&](std::size_t const I) { return std::isfinite(Ground[I]) && Heights[I] - Ground[I] > Depth; };
	// the steepness over a few metres, past the noise of the model, in and about the stretch
	double constexpr chord{5.0};
	double constexpr about{10.0};
	auto const steepest = [&](double const From, double const To) {
		double most{0.0};
		for (std::size_t i = 0, j = 0; i < count; ++i)
		{
			if (Chainages[i] < From - about || Chainages[i] > To + about || false == std::isfinite(Ground[i]))
				continue;
			j = std::max(j, i);
			while (j + 1 < count && Chainages[j] - Chainages[i] < chord)
				++j;
			if (auto const run{Chainages[j] - Chainages[i]}; run >= chord && run <= 2.0 * chord && std::isfinite(Ground[j]))
				most = std::max(most, std::abs(Ground[j] - Ground[i]) / run);
		}
		return most * 1000.0;
	};
	for (std::size_t i = 0; i < count;)
	{
		if (false == under(i))
		{
			++i;
			continue;
		}
		departure stretch;
		stretch.from = Chainages[i];
		for (; i < count && under(i); ++i)
		{
			stretch.depth = std::min(stretch.depth, Ground[i] - Heights[i]);
			stretch.to = Chainages[i];
		}
		if (steepest(stretch.from, stretch.to) > Steepest)
			result.push_back(stretch);
	}
	return result;
}

std::vector<double> breaks(line const &Line)
{
	std::vector<double> result;
	auto const &points{Line.points};
	for (std::size_t k = 1; k + 1 < points.size(); ++k)
	{
		if (points[k].radius > 0.0)
			continue;
		if (std::abs(grade_after(Line, k) - grade_after(Line, k - 1)) > 1e-7)
			result.push_back(points[k].chainage);
	}
	for (auto const &c : curves(Line))
	{
		result.push_back(c.start);
		result.push_back(c.end);
	}
	std::ranges::sort(result);
	return result;
}

std::vector<double> fewest_breaks(line const &Line, std::vector<double> Joints, double const Tolerance)
{
	return fewest_breaks(breaks(Line), std::move(Joints), Tolerance, [&Line](double const Chainage) { return elevation(Line, Chainage); }, [&Line](double const Chainage) { return grade(Line, Chainage); });
}

std::vector<double> fewest_breaks(std::vector<double> const &Breaks, std::vector<double> Joints, double const Tolerance, function_ref<double(double)> const Elevation, function_ref<double(double)> const Grade)
{
	std::ranges::sort(Joints);
	Joints.erase(std::ranges::unique(Joints, [](double const A, double const B) { return std::abs(A - B) < 1e-6; }).begin(), Joints.end());
	auto all{Breaks};
	std::ranges::sort(all);
	auto const inward = [&](double const Chainage, double const Other) { return Grade(Chainage + std::min(1e-3, std::abs(Other - Chainage) * 0.5) * (Other > Chainage ? 1.0 : -1.0)); };
	auto const follows = [&](double const From, double const To) {
		auto const length{To - From};
		auto const h0{Elevation(From)};
		auto const h1{Elevation(To)};
		auto const g0{inward(From, To) * length};
		auto const g1{inward(To, From) * length};
		auto const count{std::max(4, static_cast<int>(std::ceil(length)))};
		for (int i = 1; i < count; ++i)
		{
			auto const u{static_cast<double>(i) / count};
			auto const u2{u * u};
			auto const u3{u2 * u};
			auto const height{(2.0 * u3 - 3.0 * u2 + 1.0) * h0 + (u3 - 2.0 * u2 + u) * g0 + (-2.0 * u3 + 3.0 * u2) * h1 + (u3 - u2) * g1};
			if (std::abs(height - Elevation(From + u * length)) > Tolerance)
				return false;
		}
		return true;
	};
	std::vector<double> result;
	for (std::size_t k = 0; k + 1 < Joints.size(); ++k)
	{
		std::vector<double> stops;
		for (auto const chainage : all)
			if (chainage > Joints[k] + 1e-6 && chainage < Joints[k + 1] - 1e-6)
				stops.push_back(chainage);
		stops.push_back(Joints[k + 1]);
		auto from{Joints[k]};
		std::size_t next{0};
		while (next + 1 < stops.size())
		{
			auto reach{next};
			for (auto i{next + 1}; i < stops.size() && follows(from, stops[i]); ++i)
				reach = i;
			if (reach + 1 == stops.size())
				break;
			result.push_back(stops[reach]);
			from = stops[reach];
			next = reach + 1;
		}
	}
	return result;
}

std::string format_chainage(double const Chainage)
{
	auto const value{std::abs(Chainage)};
	auto const kilometres{static_cast<long>(value / 1000.0)};
	return format("%s%ld+%06.2f", Chainage < 0.0 ? "-" : "", kilometres, value - static_cast<double>(kilometres) * 1000.0);
}

}
