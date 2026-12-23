/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorSpeed.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorTrack.hpp"
#include "editor/editorSwitchStore.hpp"

#include "utilities/translation.h"
#include "world/Track.h"

#include <algorithm>
#include <cmath>

namespace speed_check
{

namespace
{

double constexpr kGravity{9.81};

struct sample
{
	double chainage;
	double curvature; // signed, 1/m
	double cant; // m, signed as the curvature: raise of the outer rail
};

double value_at(std::vector<sample> const &Samples, double const Chainage, double sample::*Field)
{
	auto const next{std::lower_bound(Samples.begin(), Samples.end(), Chainage, [](sample const &Sample, double const Value) { return Sample.chainage < Value; })};
	if (next == Samples.begin())
		return (*next).*Field;
	if (next == Samples.end())
		return Samples.back().*Field;
	auto const &before{*std::prev(next)};
	auto const run{next->chainage - before.chainage};
	return run > 1e-9 ? before.*Field + ((*next).*Field - before.*Field) * (Chainage - before.chainage) / run : before.*Field;
}

// highest speed up to Top at which the unbalanced acceleration, changing by Curvature and Cant per metre, changes no faster than Jerk
double jerk_limit(double const Curvature, double const Cant, double const Gauge, double const Jerk, double const Top)
{
	auto const rate = [&](double const Speed) { return std::abs(Speed * Speed / 12.96 * Curvature - kGravity * Cant / Gauge) * Speed / 3.6; };
	if (rate(Top) <= Jerk)
		return Top;
	double low{0.0};
	for (int i = 1; i * 10.0 <= Top; ++i)
	{
		auto const speed{i * 10.0};
		if (rate(speed) > Jerk)
		{
			double high{speed};
			for (int step = 0; step < 12; ++step)
			{
				auto const middle{(low + high) * 0.5};
				(rate(middle) > Jerk ? high : low) = middle;
			}
			return low;
		}
		low = speed;
	}
	return Top;
}

// track the simulation joined to the start or the end of the path
TTrack *linked(TTrack const &Track, int const Path, bool const Atend)
{
	if (Track.SwitchExtension && Path < 2)
		return Atend ? Track.SwitchExtension->pNexts[Path] : Track.SwitchExtension->pPrevs[Path];
	return Atend ? Track.trNext : Track.trPrev;
}

// paths which continue the path through the point, run from or to it. only the joints the trains take count:
// in a double slip the ends of the other diagonal lie a few centimetres away, but aren't joined to this path
std::vector<editor_track::route_span> continuations(TTrack &Track, int const Path, bool const Atend, glm::dvec3 const &Direction, bool const Arriving)
{
	std::vector<editor_track::route_span> result;
	auto *other{linked(Track, Path, Atend)};
	if (other == nullptr || other == &Track || other->m_editorremoved)
		return result;
	auto const &point{Track.m_paths[Path].points[Atend ? segment_data::point::end : segment_data::point::start]};
	for (int path = 0; path < static_cast<int>(other->m_paths.size()); ++path)
	{
		auto const &candidate{other->m_paths[path]};
		auto const atstart{glm::distance(candidate.points[segment_data::point::start], point) < geometry::same_point};
		if (false == atstart && glm::distance(candidate.points[segment_data::point::end], point) >= geometry::same_point)
			continue;
		if (linked(*other, path, false == atstart) != &Track)
			continue;
		geometry::bezier const curve{candidate};
		// direction of travel through the other path at the point
		auto const along{atstart ? curve.first(0.0) : -curve.first(1.0)};
		if (auto const travel{Arriving ? -along : along}; glm::dot(geometry::plan_of(travel), geometry::plan_of(Direction)) <= 0.0)
			continue;
		result.emplace_back(other, path, Arriving ? false == atstart : atstart);
	}
	return result;
}

// the path checked, with what holds along the whole of it
struct CheckedPath
{
	options const &asked;
	double gauge; // m
	bool branch; // the diverging track of a switch
	double kept; // m, the radius the record of the switch gives it, 0 none
	geometry::bezier const &curve;
};

// a route through the path, sampled
struct CheckedRoute
{
	editor_track::route const &route;
	editor_track::route_span const &own;
	std::vector<sample> const &samples;
};

// a point of the path, with the stretch of the reference length around it
struct CheckedPoint
{
	sample const &here;
	double curvature; // 1/m
	double cant; // m
	double start; // m, the chainages of the ends of the stretch
	double end;
	double cantchange; // m per m along the stretch
};

// the safe speed at a point and what it comes from; lowers the hard limit of the verdict too
struct PointLimit
{
	verdict &result;
	double safe;
	cause why{cause::none};

	void lower(double const Speed, cause const Cause);
};

void PointLimit::lower(double const Speed, cause const Cause)
{
	if (Speed < safe)
	{
		safe = Speed;
		why = Cause;
	}
	if (Cause != cause::branch && Speed < result.hard)
	{
		result.hard = Speed;
		result.hard_why = Cause;
	}
}

// the limits of the cant and the curvature changing along the stretch from Start to End; returns the change of the cant, m per m
double limitChanges(PointLimit &Limit, CheckedPath const &Path, CheckedRoute const &Route, double const Start, double const End)
{
	auto const run{End - Start};
	auto const cantchange{(value_at(Route.samples, End, &sample::cant) - value_at(Route.samples, Start, &sample::cant)) / run};
	auto const curvaturechange{(value_at(Route.samples, End, &sample::curvature) - value_at(Route.samples, Start, &sample::curvature)) / run};
	if (std::abs(cantchange) > 1e-7)
	{
		Limit.lower(3.6 * Path.asked.norms.cant_rate / 1000.0 / std::abs(cantchange), cause::cant_rate);
		Limit.lower(1.0 / (Path.asked.norms.ramp_factor * std::abs(cantchange)), cause::cant_ramp);
	}
	// switches have no transitions by design, their limits cover it
	if (auto const regular{std::ranges::all_of(Route.route.spans, [Start, End](editor_track::route_span const &Span) { return Span.to < Start || Span.from > End || Span.track->eType == tt_Normal; })};
	    regular && (std::abs(curvaturechange) > 1e-9 || std::abs(cantchange) > 1e-9))
		Limit.lower(jerk_limit(curvaturechange, cantchange, Path.gauge, Path.asked.norms.jerk, Path.asked.top), cause::jerk);
	return cantchange;
}

// the point is the tightest found so far
void keepTightest(PointLimit const &Limit, CheckedPath const &Path, CheckedRoute const &Route, CheckedPoint const &Point)
{
	auto const from{Route.own.from};
	auto const to{Route.own.to};
	auto const &here{Point.here};
	auto &result{Limit.result};
	auto const share{to > from ? (here.chainage - from) / (to - from) : 0.0};
	result.safe = Limit.safe;
	result.why = Limit.why;
	result.position = Path.curve.point(std::clamp(Path.curve.parameter(share * Path.curve.plan_length()), 0.0, 1.0));
	result.radius = Point.curvature > 1e-7 ? 1.0 / Point.curvature : 0.0;
	result.cant = Point.cant * 1000.0;
	// signed as the curvature here, a reverse curve getting the other sign
	auto const sign{here.curvature < 0.0 ? -1.0 : 1.0};
	auto const radius_at = [&Route, sign](double const Chainage) {
		auto const value{value_at(Route.samples, Chainage, &sample::curvature) * sign};
		return std::abs(value) > 1e-7 ? 1.0 / value : 0.0;
	};
	result.radius_from = radius_at(Point.start);
	result.radius_to = radius_at(Point.end);
	result.cant_from = value_at(Route.samples, Point.start, &sample::cant) * sign * 1000.0;
	result.cant_to = value_at(Route.samples, Point.end, &sample::cant) * sign * 1000.0;
	result.cant_slope = std::abs(Point.cantchange) * 1000.0;
}

void checkPoint(verdict &Result, CheckedPath const &Path, CheckedRoute const &Route, sample const &Here)
{
	auto const curvature{Path.kept > 0.0 ? std::min(std::abs(Here.curvature), 1.0 / Path.kept) : std::abs(Here.curvature)};
	auto const cant{std::abs(Here.cant)};
	PointLimit limit{Result, Path.asked.top};
	if (curvature > 1e-7)
	{
		auto const allowed{(Path.branch ? Path.asked.branch_unbalanced : Path.asked.norms.unbalanced) + kGravity * cant / Path.gauge};
		limit.lower(3.6 * std::sqrt(std::max(0.0, allowed) / curvature), Path.branch ? cause::branch : cause::radius);
	}
	auto const half{Path.asked.reference_length * 0.5};
	auto const start{std::max(0.0, Here.chainage - half)};
	auto const end{std::min(Route.route.length, Here.chainage + half)};
	auto const cantchange{end - start > Path.asked.step * 0.5 ? limitChanges(limit, Path, Route, start, end) : 0.0};
	if (limit.safe < Result.safe)
		keepTightest(limit, Path, Route, {Here, curvature, cant, start, end, cantchange});
}

void checkRoute(verdict &Result, CheckedPath const &Path, editor_track::route &Route, std::size_t const Own)
{
	auto const sampled{editor_track::sample_route(Route, Path.asked.step)};
	std::vector<sample> samples;
	samples.reserve(sampled.size());
	for (auto const &entry : sampled)
	{
		auto const sign{entry.curvature < 0.0 ? -1.0 : 1.0};
		samples.emplace_back(entry.chainage, entry.curvature, entry.cant * sign);
	}
	CheckedRoute const route{Route, Route.spans[Own], samples};
	for (std::size_t i = 0; i < sampled.size(); ++i)
		if (sampled[i].span == Own)
			checkPoint(Result, Path, route, samples[i]);
}

// the paths a route may go on by; a route ending there is one more way, when there are none
std::vector<editor_track::route_span const *> ways(std::vector<editor_track::route_span> const &Spans)
{
	if (Spans.empty())
		return {nullptr};
	std::vector<editor_track::route_span const *> result;
	for (auto const &span : Spans)
		result.push_back(&span);
	return result;
}

} // namespace

char const *describe(cause const Cause)
{
	switch (Cause)
	{
	case cause::radius: return "radius";
	case cause::cant_rate: return "cant change rate";
	case cause::cant_ramp: return "cant ramp";
	case cause::jerk: return "no transition";
	case cause::branch: return "switch branch";
	default: return "-";
	}
}

bool verdict::violated(options const &Options) const
{
	if (hard >= Options.top)
		return false;
	if (set <= 0.0)
		return true;
	return set > hard + 0.5;
}

bool verdict::warned(options const &Options) const
{
	if (safe >= Options.top || violated(Options))
		return false;
	return set <= 0.0 || set > safe + 0.5;
}

std::string explain(verdict const &Verdict, options const &Options)
{
	if (Verdict.safe >= Options.top)
		return format(STR_C("The geometry allows any speed up to %.0f km/h"), Options.top);
	auto const gauge{Options.norms.gauge / 1000.0};
	// the numbers are given at the speed set, or at the safe one when none is set
	auto const speed{Verdict.set > 0.0 ? Verdict.set : Verdict.safe};
	auto const radius_text = [](double const Radius) {
		if (Radius == 0.0)
			return std::string{STR_C("a straight")};
		return format("R %.0f m%s", std::abs(Radius), Radius < 0.0 ? STR_C(" the other way") : "");
	};
	auto const unbalanced = [&](double const Radius, double const Cant) { return (Radius != 0.0 ? speed * speed / (12.96 * Radius) : 0.0) - kGravity * Cant / 1000.0 / gauge; };
	std::string text;
	if (Verdict.warned(Options))
		text = STR_C("Warning only, the limit of a switch branch: ");
	if (Verdict.set <= 0.0)
		text += format(STR_C("No speed limit is set, so the trains run at the line speed, while the geometry allows %.0f km/h.\n"), Verdict.safe);
	else if (Verdict.set > Verdict.safe + 0.5)
		text += format(STR_C("The speed set, %.0f km/h, is above the %.0f km/h the geometry allows.\n"), Verdict.set, Verdict.safe);
	else
		text += format(STR_C("The speed set, %.0f km/h, is within the %.0f km/h the geometry allows.\n"), Verdict.set, Verdict.safe);
	if (Verdict.why == cause::branch)
		text += Verdict.hard < Options.top ? format(STR_C("Without the switch branch limit the geometry allows %.0f km/h (%s).\n"), Verdict.hard, STR_C(describe(Verdict.hard_why)))
		                                   : std::string{STR_C("Without the switch branch limit the geometry allows any speed.\n")};
	switch (Verdict.why)
	{
	case cause::radius:
	case cause::branch:
	{
		bool const branch{Verdict.why == cause::branch};
		text += format(STR_C("%s, %s, cant %.0f mm.\n"), branch ? STR_C("Diverging track of the switch") : STR_C("Curve"), radius_text(Verdict.radius).c_str(), Verdict.cant);
		text += format(STR_C("Unbalanced acceleration V²/(12.96 R) - g h/s at %.0f km/h: %.2f m/s², the limit is %.2f m/s²%s.\n"), speed, unbalanced(Verdict.radius, Verdict.cant),
		               branch ? Options.branch_unbalanced : Options.norms.unbalanced, branch ? STR_C(" for the switch branches, which have no cant") : "");
		text += branch ? STR_C("A switch of a larger radius would allow more") : STR_C("More cant or a larger radius would allow more");
		break;
	}
	case cause::cant_rate:
		text += format(STR_C("The cant changes from %.0f to %.0f mm over %.0f m, %.2f mm per m.\n"), Verdict.cant_from, Verdict.cant_to, Options.reference_length, Verdict.cant_slope);
		text += format(STR_C("A train at %.0f km/h feels it change by %.0f mm/s, the limit is %.0f mm/s.\n"), speed, Verdict.cant_slope * speed / 3.6, Options.norms.cant_rate);
		text += STR_C("A longer cant ramp, along a longer transition curve, would allow more");
		break;
	case cause::cant_ramp:
		text += format(STR_C("The cant changes from %.0f to %.0f mm over %.0f m, a ramp of 1:%.0f.\n"), Verdict.cant_from, Verdict.cant_to, Options.reference_length, 1000.0 / std::max(1e-6, Verdict.cant_slope));
		text += format(STR_C("At %.0f km/h the ramp can't be steeper than 1:(k V) = 1:%.0f, k = %.1f.\n"), speed, Options.norms.ramp_factor * speed, Options.norms.ramp_factor);
		text += STR_C("A longer cant ramp would allow more");
		break;
	case cause::jerk:
	{
		auto const from{unbalanced(Verdict.radius_from, Verdict.cant_from)};
		auto const to{unbalanced(Verdict.radius_to, Verdict.cant_to)};
		auto const time{Options.reference_length / std::max(1.0, speed / 3.6)};
		text += format(STR_C("Within %.0f m the track goes from %s, cant %.0f mm, to %s, cant %.0f mm.\n"), Options.reference_length, radius_text(Verdict.radius_from).c_str(), Verdict.cant_from,
		               radius_text(Verdict.radius_to).c_str(), Verdict.cant_to);
		text += format(STR_C("At %.0f km/h the unbalanced acceleration changes from %.2f to %.2f m/s² in %.1f s: %.2f m/s³, the limit is %.2f m/s³.\n"), speed, from, to, time,
		               std::abs(to - from) / time, Options.norms.jerk);
		text += STR_C("The curve lacks a transition, or it is too short");
		break;
	}
	default: break;
	}
	return text;
}

double suggested(double const Safe)
{
	if (Safe >= 40.0)
		return std::floor(Safe / 10.0) * 10.0;
	return std::max(5.0, std::floor(Safe / 5.0) * 5.0);
}

double path_velocity(TTrack const &Track, int const Path)
{
	auto const velocity{editor_track::velocity(Track)};
	if (Track.eType == tt_Switch && velocity <= -2.0)
		return Path == 0 ? -1.0 : -velocity;
	return velocity > 0.0 ? velocity : -1.0;
}

double switch_velocity(double const Main, double const Diverging)
{
	if (Main <= 0.0)
		return Diverging > 0.0 ? -std::max(2.0, Diverging) : -1.0;
	return Diverging > 0.0 ? std::min(Main, Diverging) : Main;
}

verdict check(TTrack &Track, int const Path, options const &Options)
{
	verdict result;
	result.track = &Track;
	result.path = Path;
	result.set = path_velocity(Track, Path);
	result.safe = Options.top;
	result.hard = Options.top;
	if (Path < 0 || Path >= static_cast<int>(Track.m_paths.size()))
		return result;

	bool const branch{Track.eType == tt_Switch && Path == 1};
	double kept{0.0};
	if (branch)
		if (auto const known{switch_store::of(Track)})
			kept = switch_store::branch_radius(*known);
	geometry::bezier const curve{Track.m_paths[Path]};
	auto const before{continuations(Track, Path, false, curve.first(0.0), true)};
	auto const after{continuations(Track, Path, true, curve.first(1.0), false)};
	auto const previous{ways(before)};
	auto const next{ways(after)};

	CheckedPath const checked{Options, Options.norms.gauge / 1000.0, branch, kept, curve};
	for (auto const *first : previous)
	{
		for (auto const *last : next)
		{
			editor_track::route route;
			if (first != nullptr)
				route.spans.push_back(*first);
			route.spans.emplace_back(&Track, Path, true);
			if (last != nullptr)
				route.spans.push_back(*last);
			auto const own_span{first != nullptr ? std::size_t{1} : std::size_t{0}};
			checkRoute(result, checked, route, own_span);
		}
	}
	return result;
}

} // namespace speed_check
