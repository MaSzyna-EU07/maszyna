/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http:
*/

#include "stdafx.h"
#include "editor/editorAlignment.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/layout/layoutElements.hpp"
#include "utilities/functionref.h"
#include "utilities/translation.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>

namespace alignment
{

namespace
{

double const kGravity{9.81};
constexpr double kPi{std::numbers::pi};

using geometry::cross;
using geometry::plan_of;
using geometry::turned;

glm::dvec2 perpendicular(glm::dvec2 const &Vector)
{
	return {-Vector.y, Vector.x};
}

double ceil_to(double const Value, double const Step)
{
	return std::ceil(Value / Step - 1e-9) * Step;
}

using layout::blossom;
using layout::local_point;
using layout::spiral_point;

local_point transition_point(transition_shape const Shape, double const Length, double const Radius, double const Parameter)
{
	if (Shape == transition_shape::cubic_parabola)
		return layout::parabola_point(Length, Radius, Parameter);
	return layout::clothoid_point(Length, Radius, Parameter);
}

// a piece of a compound curve of which the curvature changes evenly, or stays the same
struct CompoundSegment
{
	// the curvature at the start and at the end
	double from{0.0};
	double to{0.0};
	double length{0.0};
	double cantFrom{0.0};
	double cantTo{0.0};
};

struct compound_curve
{
	std::vector<CompoundSegment> segments;
	local_point end;
	double shortened{1.0};
};

// the curvature and the cant a curve goes on from at its start and into at its end, those of the curve of the adjoining track turning
// its way; 0 on a straight
struct curve_ends
{
	double from{0.0};
	double to{0.0};
	double from_cant{0.0};
	double to_cant{0.0};
};

// Cants: of the arcs, the cants of the segments stay 0 without them
compound_curve build_compound(double const Deflection, std::vector<compound_arc> const &Arcs, double const Lengthin, double const Lengthout, std::vector<double> const &Cants = {}, curve_ends const &Ends = {})
{
	compound_curve result;
	if (Arcs.empty())
		return result;
	std::vector<double> curvatures;
	for (auto const &arc : Arcs)
		curvatures.push_back(1.0 / std::max(1.0, arc.radius));
	auto const cant = [&](std::size_t const Arc) { return Arc < Cants.size() ? Cants[Arc] : 0.0; };
	auto transitions{(Ends.from + curvatures.front()) * Lengthin + (curvatures.back() + Ends.to) * Lengthout};
	for (std::size_t i = 1; i < Arcs.size(); ++i)
		transitions += (curvatures[i - 1] + curvatures[i]) * std::max(0.0, Arcs[i].transition);
	transitions *= 0.5;
	if (transitions > Deflection)
		result.shortened = Deflection / transitions * (1.0 - 1e-9);
	auto const f{result.shortened};
	auto const arcs{std::max(0.0, Deflection - transitions * f)};
	double total{0.0};
	for (auto const &arc : Arcs)
		total += std::max(0.0, arc.share);
	std::vector<CompoundSegment> segments{{Ends.from, curvatures.front(), Lengthin * f, Ends.from_cant, cant(0)}};
	for (std::size_t i = 0; i < Arcs.size(); ++i)
	{
		if (i > 0)
			segments.emplace_back(curvatures[i - 1], curvatures[i], std::max(0.0, Arcs[i].transition) * f, cant(i - 1), cant(i));
		auto const share{total > 0.0 ? std::max(0.0, Arcs[i].share) / total : 1.0 / static_cast<double>(Arcs.size())};
		segments.emplace_back(curvatures[i], curvatures[i], share * arcs / curvatures[i], cant(i), cant(i));
	}
	segments.emplace_back(curvatures.back(), Ends.to, Lengthout * f, cant(Arcs.size() - 1), Ends.to_cant);
	double x{0.0};
	double y{0.0};
	double heading{0.0};
	for (auto const &segment : segments)
	{
		if (segment.length < 1e-6)
			continue;
		result.segments.push_back(segment);
		auto const local{spiral_point(segment.from, segment.to, segment.length, segment.length)};
		x += local.x * std::cos(heading) - local.y * std::sin(heading);
		y += local.x * std::sin(heading) + local.y * std::cos(heading);
		heading += local.angle;
	}
	result.end = {x, y, heading};
	return result;
}

// the cants of the arcs, each its own or Cant at the sharpest of them in proportion to the curvature
std::vector<double> arc_cants(std::vector<compound_arc> const &Arcs, double const Cant)
{
	auto sharpest{std::numeric_limits<double>::max()};
	for (auto const &arc : Arcs)
		sharpest = std::min(sharpest, std::max(1.0, arc.radius));
	std::vector<double> cants;
	for (auto const &arc : Arcs)
		cants.push_back(arc.cant >= 0.0 ? arc.cant : std::max(0.0, Cant) * sharpest / std::max(1.0, arc.radius));
	return cants;
}

void element_point(element const &Element, transition_shape const Shape, double const Distance, glm::dvec2 &Position, glm::dvec2 &Direction)
{
	switch (Element.kind)
	{
	case element_kind::straight:
		Position = Element.origin + Element.direction * Distance;
		Direction = Element.direction;
		break;
	case element_kind::arc:
	{
		auto const angle{Element.turn * Distance / Element.radius};
		Position = Element.origin + turned(Element.normal, angle);
		Direction = turned(Element.direction, angle);
		break;
	}
	case element_kind::transition_in:
	{
		auto const local{transition_point(Shape, Element.transition, Element.radius, Distance / Element.transition)};
		Position = Element.origin + Element.direction * local.x + Element.normal * local.y;
		Direction = Element.direction * std::cos(local.angle) + Element.normal * std::sin(local.angle);
		break;
	}
	case element_kind::spiral:
	{
		auto const local{spiral_point(Element.curvature_start, Element.curvature_end, Element.length, Distance)};
		Position = Element.origin + Element.direction * local.x + Element.normal * local.y;
		Direction = Element.direction * std::cos(local.angle) + Element.normal * std::sin(local.angle);
		break;
	}
	case element_kind::transition_out:
	{
		auto const local{transition_point(Shape, Element.transition, Element.radius, 1.0 - Distance / Element.transition)};
		Position = Element.origin + Element.direction * local.x + Element.normal * local.y;
		Direction = -(Element.direction * std::cos(local.angle) + Element.normal * std::sin(local.angle));
		break;
	}
	}
}

double element_cant(element const &Element, double const Distance)
{
	switch (Element.kind)
	{
		using enum element_kind;
	case transition_in: return Element.cant * Distance / Element.transition;
	case transition_out: return Element.cant * (1.0 - Distance / Element.transition);
	case arc: return Element.cant;
	case spiral: return Element.cant_start + (Element.cant_end - Element.cant_start) * std::clamp(Distance / std::max(Element.length, 1e-9), 0.0, 1.0);
	default: return 0.0;
	}
}

element const &element_at(result const &Result, double const Chainage)
{
	auto const lookup = std::ranges::upper_bound(Result.elements, Chainage, {}, &element::chainage);
	return lookup == Result.elements.begin() ? Result.elements.front() : *std::prev(lookup);
}

// the cant of the line at the chainage, signed with the turn of its curve; where it changes all at once there, the one before the
// chainage or the one after it
double signed_cant(result const &Result, element const &Element, double const Distance, bool const Before)
{
	auto const &cants{Result.cants};
	if (cants.empty())
		return Element.turn * element_cant(Element, Distance);
	auto const chainage{Element.chainage + Distance};
	auto const next{Before ? std::ranges::lower_bound(cants, chainage, {}, &glm::dvec2::x)
	                       : std::ranges::upper_bound(cants, chainage, {}, &glm::dvec2::x)};
	if (next == cants.begin())
		return cants.front().y;
	if (next == cants.end())
		return cants.back().y;
	auto const previous{std::prev(next)};
	auto const span{next->x - previous->x};
	return span < 1e-9 ? next->y : previous->y + (next->y - previous->y) * (chainage - previous->x) / span;
}

std::size_t element_pieces(element const &Element, transition_shape const Shape, int const Transitions, double const Arcangle)
{
	if (Element.length < 1e-3)
		return 0;
	switch (Element.kind)
	{
		using enum element_kind;
	case arc:
		return static_cast<std::size_t>(std::max(1.0, std::ceil(Element.length / Element.radius / (Arcangle * kPi / 180.0) - 1e-9)));
	case transition_in:
	case transition_out:
		return std::max<std::size_t>(std::max(1, Transitions), Shape == transition_shape::cubic_parabola ? 1 : static_cast<std::size_t>(std::max(1.0, std::ceil(Element.length / 20.0 - 1e-9))));
	case spiral:
	{
		auto const turn{(Element.curvature_start + Element.curvature_end) * 0.5 * Element.length};
		auto const arcs{std::max(1.0, std::ceil(turn / (Arcangle * kPi / 180.0) - 1e-9))};
		if (Element.curvature_start == Element.curvature_end)
			return static_cast<std::size_t>(arcs);
		auto const count{static_cast<std::size_t>(std::max(arcs, std::ceil(Element.length / 20.0 - 1e-9)))};
		return std::max<std::size_t>(count, std::max(1, Transitions));
	}
	default:
		return 1;
	}
}

}

double unbalanced_acceleration(double const Speed, double const Radius, double const Cant, limits const &Limits)
{
	if (Radius <= 0.0)
		return 0.0;
	return Speed * Speed / (12.96 * Radius) - kGravity * Cant / Limits.gauge;
}

std::vector<double> compound_cants(vertex const &Vertex)
{
	if (false == Vertex.compound || Vertex.arcs.empty())
		return {std::max(0.0, Vertex.cant)};
	std::vector<compound_arc> arcs{{Vertex.radius, 0.0, Vertex.share, Vertex.first_cant}};
	arcs.insert(arcs.end(), Vertex.arcs.begin(), Vertex.arcs.end());
	return arc_cants(arcs, Vertex.cant);
}

std::size_t ClearOldRamp(std::vector<std::array<double, 2>> &Rolls)
{
	auto constexpr none{1e-3};
	std::size_t changed{0};
	auto falling{true};
	while (falling && changed < Rolls.size() && std::abs(Rolls[changed][0]) > none)
	{
		auto &[inner, outer] = Rolls[changed];
		// the cant falling on the same side away from the line is the ramp of the old curve: cleared, on along the next path
		falling = inner * outer > 0.0 && std::abs(outer) <= std::abs(inner) + none;
		inner = 0.0;
		++changed;
		// the far end of the last path keeps its cant unless it's about none: the cant ramps up to it along that path, rather than
		// stepping where the paths beyond end
		if (falling && (changed < Rolls.size() || std::abs(outer) <= none))
			outer = 0.0;
	}
	return changed;
}

double transition_length(double const Speed, double const Radius, double const Cant, limits const &Limits)
{
	double length{0.0};
	if (Cant > 0.0)
	{
		length = std::max(length, Speed * Cant / (3.6 * Limits.cant_rate));
		length = std::max(length, Cant / 1000.0 * Limits.ramp_factor * Speed);
	}
	auto const unbalanced{std::max(0.0, unbalanced_acceleration(Speed, Radius, Cant, Limits))};
	length = std::max(length, unbalanced * Speed / (3.6 * Limits.jerk));
	return length > 0.0 ? ceil_to(length, 5.0) : 0.0;
}

double transition_between(double const Speed, double const Curvature0, double const Cant0, double const Curvature1, double const Cant1, limits const &Limits)
{
	auto const cant{std::abs(Cant1 - Cant0)};
	double length{0.0};
	if (cant > 0.0)
	{
		length = std::max(length, Speed * cant / (3.6 * Limits.cant_rate));
		length = std::max(length, cant / 1000.0 * Limits.ramp_factor * Speed);
	}
	auto const unbalanced = [&](double const Curvature, double const Cant) { return Speed * Speed / 12.96 * Curvature - kGravity * Cant / Limits.gauge; };
	length = std::max(length, std::abs(unbalanced(Curvature1, Cant1) - unbalanced(Curvature0, Cant0)) * Speed / (3.6 * Limits.jerk));
	return length > 0.0 ? ceil_to(length, 5.0) : 0.0;
}

recommendation recommend(double const Speed, double const Radius, limits const &Limits)
{
	recommendation result;
	auto const factor{Limits.gauge / (kGravity * 12.96)};
	auto const allowance{Limits.gauge * Limits.unbalanced / kGravity};
	result.radius_min = factor * Speed * Speed / (Limits.cant_max + allowance);
	if (Radius <= 0.0)
		return result;
	result.cant_equilibrium = factor * Speed * Speed / Radius;
	result.cant_min = std::max(0.0, result.cant_equilibrium - allowance);
	if (false == Limits.checked)
		return result;
	result.cant = std::min(Limits.cant_max, ceil_to(std::max(result.cant_min, result.cant_equilibrium * 2.0 / 3.0), 5.0));
	result.transition = std::min(5000.0, transition_length(Speed, Radius, result.cant, Limits));
	return result;
}

namespace
{

struct tangent_lengths
{
	double in{0.0};
	double out{0.0};
};

// the tangents of a curve of the radius with transitions of the lengths, from the vertex back along the straight in and on along the
// one out
tangent_lengths curve_tangents(transition_shape const Shape, double const Lengthin, double const Lengthout, double const Radius, glm::dvec2 const &Directionin, glm::dvec2 const &Directionout, int const Side)
{
	auto const endin{transition_point(Shape, Lengthin, Radius, 1.0)};
	auto const endout{transition_point(Shape, Lengthout, Radius, 1.0)};
	auto const a{Radius + endin.y - Radius * (1.0 - std::cos(endin.angle))};
	auto const b{Radius + endout.y - Radius * (1.0 - std::cos(endout.angle))};
	auto const normalin{perpendicular(Directionin) * static_cast<double>(Side)};
	auto const normalout{perpendicular(Directionout) * static_cast<double>(Side)};
	auto const determinant{cross(normalin, normalout)};
	glm::dvec2 const offset{(a * normalout.y - normalin.y * b) / determinant, (normalin.x * b - a * normalout.x) / determinant};
	auto const curvestart{offset - normalin * a - Directionin * (endin.x - Radius * std::sin(endin.angle))};
	auto const curveend{offset - normalout * b + Directionout * (endout.x - Radius * std::sin(endout.angle))};
	return {std::max(0.0, -glm::dot(curvestart, Directionin)), std::max(0.0, glm::dot(curveend, Directionout))};
}

}

// each of the two transitions turns half of the deflection, ending at the curvature of the radius
double spirals_length(transition_shape const Shape, double const Deflection, double const Radius)
{
	auto const half{std::clamp(Deflection * 0.5, 0.0, 0.5 * kPi - 1e-6)};
	return Shape == transition_shape::clothoid ? 2.0 * Radius * half : 2.0 * Radius * std::tan(half);
}

namespace
{

// the transition between the curve of an adjoining track and the arc next to it, as between two arcs; none where the curvature differs
// by 5 % at most and the cant by less than 5 mm, the curve going on at the radius of the adjoining one
double between_curves(double const Speed, double const Curvature0, double const Cant0, double const Curvature1, double const Cant1, limits const &Limits)
{
	if (std::abs(Curvature1 - Curvature0) <= 0.05 * std::max(std::abs(Curvature0), std::abs(Curvature1)) && std::abs(Cant1 - Cant0) < 5.0)
		return 0.0;
	return transition_between(Speed, Curvature0, Cant0, Curvature1, Cant1, Limits);
}

} // namespace

double curve_speed(design const &Design, vertex const &Vertex)
{
	return Vertex.speed > 0.0 ? std::min(Design.speed, Vertex.speed) : Design.speed;
}

bool meets_norms(curve_report const &Curve, design const &Design)
{
	auto const &norms{Design.norms};
	// at the speed the curve is laid for, a curve slowed down below the speed of the design at its own
	auto const speed{Curve.speed > 0.0 ? Curve.speed : Design.speed};
	auto sharpest{Curve.radius};
	for (auto const radius : Curve.radii)
		sharpest = std::min(sharpest, radius);
	if (Curve.unbalanced > norms.unbalanced + 1e-6 || Curve.cant > norms.cant_max + 1e-6)
		return false;
	if (false == Curve.spirals && sharpest < Curve.recommended.radius_min - 1e-6)
		return false;
	// going on from the curve of an adjoining track, or into it: the transition there between its curvature and cant and those of the
	// arc next to it
	if ((Curve.curvature_in > 0.0 || Curve.curvature_out > 0.0) && false == Curve.radii.empty() && Curve.cants.size() == Curve.radii.size())
	{
		auto const required = [&](double const Curvature, double const Cant, double const Radius, double const Arccant) {
			return Curvature > 0.0 ? between_curves(speed, Curvature, Cant, 1.0 / Radius, Arccant, norms) : transition_length(speed, Radius, Arccant, norms);
		};
		return Curve.transition_in + 1e-6 >= required(Curve.curvature_in, Curve.cant_in, Curve.radii.front(), Curve.cants.front()) &&
		       Curve.transition_out + 1e-6 >= required(Curve.curvature_out, Curve.cant_out, Curve.radii.back(), Curve.cants.back());
	}
	if (Curve.radii.size() > 1 && Curve.cants.size() == Curve.radii.size())
		// a compound curve ramps the cant of its first arc in and the one of its last arc out
		return Curve.transition_in + 1e-6 >= transition_length(speed, Curve.radii.front(), Curve.cants.front(), norms) &&
		       Curve.transition_out + 1e-6 >= transition_length(speed, Curve.radii.back(), Curve.cants.back(), norms);
	auto const required{transition_length(speed, sharpest, Curve.cant, norms)};
	return Curve.transition_in + 1e-6 >= required && Curve.transition_out + 1e-6 >= required;
}

namespace
{

// the length of a straight cant ramp the norms ask for to raise the cant at the speed: slow enough in time and along the track
double ramp_length(double const Speed, double const Cant, limits const &Limits)
{
	if (Cant <= 0.0)
		return 0.0;
	return ceil_to(std::max(Speed * Cant / (3.6 * Limits.cant_rate), Cant / 1000.0 * Limits.ramp_factor * Speed), 5.0);
}

// the elements of the curve of a vertex along the line, its transitions at the ends and the cant between them
struct CurveSpan
{
	int first{-1};
	int last{-1};
	double start{0.0};
	double end{0.0};
	double turn{0.0};
	// the lengths of the transitions at the ends: the first and the last element, where the curvature grows from 0 and goes back to it
	double entry{0.0};
	double exit{0.0};
	double cantin{0.0};
	double cantout{0.0};
	// a curve going on from the curve of the adjoining track, or into it, has its cant there from the first: no ramp at that end
	bool continuedin{false};
	bool continuedout{false};
};

// none where the vertex has no curve
std::optional<CurveSpan> curveSpan(std::vector<element> const &Elements, std::size_t const Vertex)
{
	using enum element_kind;
	CurveSpan span;
	for (std::size_t i = 0; i < Elements.size(); ++i)
		if (Elements[i].vertex == static_cast<int>(Vertex) && Elements[i].length > 1e-6)
		{
			span.first = span.first < 0 ? static_cast<int>(i) : span.first;
			span.last = static_cast<int>(i);
		}
	if (span.first < 0)
		return std::nullopt;
	auto const &head{Elements[span.first]};
	auto const &tail{Elements[span.last]};
	span.start = head.chainage;
	span.end = tail.chainage + tail.length;
	span.turn = static_cast<double>(head.turn);
	span.entry = head.kind == transition_in || (head.kind == spiral && head.curvature_start == 0.0 && head.curvature_end > 0.0) ? head.length : 0.0;
	span.exit = tail.kind == transition_out || (tail.kind == spiral && tail.curvature_end == 0.0 && tail.curvature_start > 0.0) ? tail.length : 0.0;
	span.cantin = element_cant(head, span.entry);
	span.cantout = element_cant(tail, tail.length - span.exit);
	span.continuedin = head.kind == spiral && head.curvature_start > 0.0;
	span.continuedout = tail.kind == spiral && tail.curvature_end > 0.0;
	return span;
}

// whether the element is an arc which goes on in the next one, of another vertex: the halves of one turn, its cant kept over the joint
bool arcGoesOn(std::vector<element> const &Elements, int const Index)
{
	if (Index < 0 || Index + 1 >= static_cast<int>(Elements.size()))
		return false;
	auto const &one{Elements[Index]};
	auto const &next{Elements[Index + 1]};
	return one.kind == element_kind::arc && next.kind == element_kind::arc && one.vertex != next.vertex && one.turn == next.turn && std::abs(one.radius - next.radius) <= 1e-3 * one.radius && std::abs(one.cant - next.cant) < 1.0;
}

void pushCant(result &R, double const Chainage, double const Cant)
{
	if (false == R.cants.empty() && std::abs(R.cants.back().x - Chainage) < 1e-6 && std::abs(R.cants.back().y - Cant) < 1e-6)
		return;
	R.cants.push_back({Chainage, Cant});
}

// the cant of a curve going on from the curve of the adjoining track, or into it
void pushContinuedCants(result &R, CurveSpan const &Span, int const Vertex)
{
	pushCant(R, Span.start, Span.continuedin ? Span.turn * Span.cantin : 0.0);
	for (auto i{Span.first}; i <= Span.last; ++i)
	{
		auto const &e{R.elements[i]};
		for (auto const distance : {0.0, e.length})
			pushCant(R, e.chainage + distance, Span.turn * element_cant(e, distance));
	}
	auto const &tail{R.elements[Span.last]};
	pushCant(R, Span.end, Span.continuedout ? Span.turn * element_cant(tail, tail.length) : 0.0);
	if (false == Span.continuedin && Span.cantin >= 0.5)
		R.ramps.emplace_back(Vertex, Span.start, Span.start + Span.entry, Span.cantin, false);
	if (false == Span.continuedout && Span.cantout >= 0.5)
		R.ramps.emplace_back(Vertex, Span.end - Span.exit, Span.end, Span.cantout, false);
}

// the ramps kept off the curve before, within the line and off each other; Reached: where the cant of the curve before is down to 0
void keepRampsApart(result &R, std::size_t const Vertex, double const Reached, result::cant_ramp &In, result::cant_ramp &Out)
{
	if (In.from < Reached - 1e-6)
	{
		R.warnings.emplace_back(R.ramps.empty() ? format(STR_C("Vertex %zu: the cant ramp in reaches back past the start of the line, cut %.1f m shorter"), Vertex + 1, Reached - In.from) :
		                                          format(STR_C("Vertex %zu: the cant ramp in reaches back into the curve before it, cut %.1f m shorter"), Vertex + 1, Reached - In.from));
		In.from = std::min(Reached, In.to);
	}
	if (Out.to > R.length + 1e-6)
	{
		R.warnings.emplace_back(format(STR_C("Vertex %zu: the cant ramp out reaches past the end of the line, cut %.1f m shorter"), Vertex + 1, Out.to - R.length));
		Out.to = std::max(R.length, Out.from);
	}
	if (In.to > Out.from + 1e-6)
	{
		R.warnings.emplace_back(format(STR_C("Vertex %zu: the cant ramps in and out of the curve overlap by %.1f m"), Vertex + 1, In.to - Out.from));
		auto const middle{(In.to + Out.from) * 0.5};
		In.to = std::max(In.from, middle);
		Out.from = std::min(Out.to, middle);
	}
}

void warnShortRamp(design const &Design, result &R, std::size_t const Vertex, double const Speed, result::cant_ramp const &Ramp)
{
	if (false == Ramp.own || false == Design.norms.checked)
		return;
	if (auto const required{ramp_length(Speed, Ramp.cant, Design.norms)}; Ramp.to - Ramp.from + 1e-6 < required)
		R.warnings.emplace_back(format(STR_C("Vertex %zu: the cant ramp of %.1f m is shorter than the %.0f m a cant of %.0f mm asks for"), Vertex + 1, Ramp.to - Ramp.from, required, Ramp.cant));
}

// the curve between its ramps as its elements carry the cant, the transitions at its ends with the full cant of the curve where
// the ramps went off them
void pushCantsBetween(result &R, CurveSpan const &Span, double const Low, double const High)
{
	pushCant(R, Low, Span.turn * Span.cantin);
	for (auto i{Span.first}; i <= Span.last; ++i)
	{
		auto const &e{R.elements[i]};
		for (auto const distance : {0.0, e.length})
			if (auto const chainage{e.chainage + distance}; chainage > Low + 1e-6 && chainage < High - 1e-6)
				pushCant(R, chainage, Span.turn * element_cant(e, distance));
	}
	pushCant(R, High, Span.turn * Span.cantout);
}

// the time the cant takes to rise along the ramps of their own
void rateOwnRamps(result &R, double const Speed, result::cant_ramp const &In, result::cant_ramp const &Out)
{
	for (auto &curve : R.curves)
	{
		if (curve.vertex != In.vertex)
			continue;
		if (In.own && In.to > In.from)
			curve.cant_rate_in = In.cant * Speed / 3.6 / (In.to - In.from);
		if (Out.own && Out.to > Out.from)
			curve.cant_rate_out = Out.cant * Speed / 3.6 / (Out.to - Out.from);
	}
}

// the cant along the line: in each curve as its elements carry it, raised from 0 and lowered back to it on its ramps, which go along
// its transition curves unless the vertex gives them a place and a length of their own
void make_cants(design const &Design, result &R)
{
	R.cants.clear();
	R.ramps.clear();
	double reached{0.0}; // where the cant of the curve before is down to 0 again
	for (std::size_t k = 0; k < Design.vertices.size(); ++k)
	{
		auto span{curveSpan(R.elements, k)};
		if (false == span.has_value())
			continue;
		span->continuedin = span->continuedin || arcGoesOn(R.elements, span->first - 1);
		span->continuedout = span->continuedout || arcGoesOn(R.elements, span->last);
		auto const start{span->start};
		auto const end{span->end};
		if (span->continuedin || span->continuedout)
		{
			pushContinuedCants(R, *span, static_cast<int>(k));
			reached = end;
			continue;
		}
		if (std::max(span->cantin, span->cantout) < 0.5)
		{
			reached = end;
			continue;
		}
		auto const &vertex{Design.vertices[k]};
		result::cant_ramp in{static_cast<int>(k), start, start + span->entry, span->cantin, vertex.ramp_in_length >= 0.0};
		result::cant_ramp out{static_cast<int>(k), end - span->exit, end, span->cantout, vertex.ramp_out_length >= 0.0};
		if (in.own)
		{
			in.from = start + vertex.ramp_in_offset;
			in.to = in.from + vertex.ramp_in_length;
		}
		if (out.own)
		{
			out.to = end - vertex.ramp_out_offset;
			out.from = out.to - vertex.ramp_out_length;
		}
		keepRampsApart(R, k, reached, in, out);
		auto const speed{std::max(1.0, curve_speed(Design, vertex))};
		for (auto const *ramp : {&in, &out})
			warnShortRamp(Design, R, k, speed, *ramp);
		pushCant(R, in.from, 0.0);
		pushCant(R, in.to, span->turn * span->cantin);
		auto const low{std::max(in.to, start + span->entry)};
		if (auto const high{std::min(out.from, end - span->exit)}; high > low + 1e-6)
			pushCantsBetween(R, *span, low, high);
		pushCant(R, out.from, span->turn * span->cantout);
		pushCant(R, out.to, 0.0);
		R.ramps.push_back(in);
		R.ramps.push_back(out);
		reached = out.to;
		rateOwnRamps(R, speed, in, out);
	}
	std::ranges::stable_sort(R.cants, [](glm::dvec2 const &A, glm::dvec2 const &B) { return A.x < B.x; });
}

// the straights either side of a vertex, their directions, and the turn from the one to the other
struct VertexTurn
{
	glm::dvec2 in{0.0};
	glm::dvec2 out{0.0};
	bool reverse{false}; // the longer way round
	double geometric{0.0};
	double deflection{0.0};
	int side{1};

	VertexTurn(std::vector<glm::dvec2> const &Polygon, std::size_t const Vertex, bool const Reverse)
	    : in{glm::normalize(Polygon[Vertex + 1] - Polygon[Vertex])}, out{glm::normalize(Polygon[Vertex + 2] - Polygon[Vertex + 1])}, reverse{Reverse}
	{
		auto const turn{cross(in, out)};
		geometric = std::atan2(std::abs(turn), glm::dot(in, out));
		deflection = reverse ? 2.0 * kPi - geometric : geometric;
		side = (turn > 0.0) != reverse ? 1 : -1;
	}
	bool none() const { return deflection < 1e-7; }
	// about 180 or 360 degrees
	bool back() const { return geometric > kPi - 1e-3 || (reverse && geometric < 1e-3); }
	glm::dvec2 normalin() const { return perpendicular(in) * static_cast<double>(side); }
	glm::dvec2 normalout() const { return perpendicular(out) * static_cast<double>(side); }
};

// the curve of a vertex as it's fitted: its size, and how far it reaches along the straights either side
struct FittedCurve
{
	double radius{0.0};
	double transition_in{0.0};
	double transition_out{0.0};
	double tangent_in{0.0};
	double tangent_out{0.0};
	double deflection{0.0};
	double cant{0.0};
	bool compound{false};
	bool spirals{false};
	// going on from the curve of the adjoining track: its size is fixed by the start or by the end, the curves next to it make room
	bool curved{false};
	curve_ends ends;
	std::vector<compound_arc> arcs;
	std::function<void(double, double &, double &)> tangents;

	double sharpest() const
	{
		auto result{radius};
		for (auto const &arc : arcs)
			result = std::min(result, arc.radius);
		return result;
	}
};

std::vector<compound_arc> scaledArcs(std::vector<compound_arc> Arcs, double const Scale)
{
	for (auto &arc : Arcs)
	{
		arc.radius *= Scale;
		arc.transition *= Scale;
	}
	return Arcs;
}

// the arcs of a compound curve, the first one of the radius
std::vector<compound_arc> compoundArcs(vertex const &Vertex, double const Radius)
{
	std::vector<compound_arc> arcs{{Radius, 0.0, Vertex.share, Vertex.first_cant}};
	for (auto const &arc : Vertex.arcs)
		arcs.emplace_back(std::max(1.0, arc.radius), std::max(0.0, arc.transition), arc.share, arc.cant);
	return arcs;
}

// how far the two transitions of the curve turn it at the radius, both the length times the factor
double transitionsTurn(transition_shape const Shape, FittedCurve const &Fit, double const Factor, double const Radius)
{
	return transition_point(Shape, Fit.transition_in * Factor, Radius, 1.0).angle + transition_point(Shape, Fit.transition_out * Factor, Radius, 1.0).angle;
}

// the curve going on from the curve of the adjoining track turning its way, at the start or at the end: a compound curve of the
// arcs it has, one or more, as large as begin it right at the start, or end it at the end. Its size: the scale of its radii, the arc
// held at the radius of a switch kept; of a single arc held so the length of the transition on its other side
class AdjoiningFit
{
  public:
	AdjoiningFit(design const &Design, vertex const &Vertex, VertexTurn const &Turn, bool const From, FittedCurve &Fit) : fit{Fit}, turn{Turn}, from{From}, held{From ? Design.start_held : Design.end_held}
	{
		fit.compound = true;
		fit.curved = true;
		fit.deflection = turn.deflection;
		// going on from the diverging track of a switch: at its radius, no transition between them
		if (held)
			(from ? fit.transition_in : fit.transition_out) = 0.0;
		fit.arcs = {{fit.radius, 0.0, 1.0, -1.0}};
		if (Vertex.compound && false == Vertex.arcs.empty())
			fit.arcs = compoundArcs(Vertex, fit.radius);
		if (held)
			(from ? fit.arcs.front() : fit.arcs.back()).radius = from ? Design.start_radius : Design.end_radius;
		if (from)
		{
			fit.ends.from = 1.0 / Design.start_radius;
			fit.ends.from_cant = std::max(0.0, Design.start_cant);
			// with no transition between them the cant of the adjoining track goes on into the arc
			if (fit.transition_in < 1.0)
				fit.arcs.front().cant = fit.ends.from_cant;
		}
		else
		{
			fit.ends.to = 1.0 / Design.end_radius;
			fit.ends.to_cant = std::max(0.0, Design.end_cant);
			if (fit.transition_out < 1.0)
				fit.arcs.back().cant = fit.ends.to_cant;
		}
		lengthened = held && fit.arcs.size() == 1;
	}
	// Wanted: the length of the straight it begins at, or ends at, all along the tangent: no straight between. False where no curve does
	bool made(double const Wanted)
	{
		wanted = Wanted;
		auto const start{lengthened ? 0.0 : 1.0};
		auto const startmiss{miss(start)};
		Bracket bracket{start, startmiss, start, startmiss};
		if (lengthened)
			lengthen(bracket);
		else
			widen(bracket);
		// an arc held which begins right there with no transition out of it
		auto const met{lengthened && std::abs(bracket.lowmiss) <= 1e-5};
		if (false == met && false == bracket.crossed())
			return false;
		auto const size{met ? bracket.low : root(bracket)};
		if (lengthened)
			(from ? fit.transition_out : fit.transition_in) = size;
		else
			resize(size, fit.arcs);
		fit.radius = fit.arcs.front().radius;
		tangentsAt(lengthened ? size : 1.0, fit.tangent_in, fit.tangent_out);
		return true;
	}

  private:
	struct Bracket
	{
		double low;
		double lowmiss;
		double high;
		double highmiss;
		bool crossed() const { return (lowmiss < 0.0) != (highmiss < 0.0); }
	};

	void resize(double const Value, std::vector<compound_arc> &Arcs) const
	{
		for (std::size_t i = 0; i < Arcs.size(); ++i)
			if (false == held || i != (from ? 0 : Arcs.size() - 1))
				Arcs[i].radius *= Value;
	}
	void tangentsAt(double const Value, double &Tangentin, double &Tangentout) const
	{
		auto arcs{fit.arcs};
		auto in{fit.transition_in};
		auto out{fit.transition_out};
		if (lengthened)
			(from ? out : in) = Value;
		else
			resize(Value, arcs);
		auto const shape{build_compound(turn.deflection, arcs, in, out, {}, fit.ends)};
		auto const shapeend{turn.in * shape.end.x + turn.normalin() * shape.end.y};
		Tangentin = cross(turn.out, shapeend) / cross(turn.out, turn.in);
		Tangentout = glm::dot(shapeend - turn.in * Tangentin, turn.out);
	}
	double miss(double const Value) const
	{
		double in;
		double out;
		tangentsAt(Value, in, out);
		return (from ? in : out) - wanted;
	}
	// the radii grow with the tangent: from those given the way the miss says, doubled or halved until it changes its sign, then
	// the root between, by the regula falsi of Illinois. The transition out of an arc held moves it in, the tangent growing with it:
	// from none, doubled up to one turning by nearly all the deflection
	void lengthen(Bracket &Between) const
	{
		auto const longest{1.96 * fit.arcs.front().radius * turn.deflection};
		while (false == Between.crossed() && Between.lowmiss < -1e-5 && Between.high < longest)
		{
			Between.low = Between.high;
			Between.lowmiss = Between.highmiss;
			Between.high = std::min(longest, std::max(1.0, 2.0 * Between.high));
			Between.highmiss = miss(Between.high);
		}
	}
	void widen(Bracket &Between) const
	{
		auto const smallest{5.0 / fit.radius};
		auto const largest{1e6 / fit.radius};
		while (false == Between.crossed() && Between.high < largest && Between.low > smallest)
		{
			if (Between.lowmiss < 0.0)
			{
				Between.low = Between.high;
				Between.lowmiss = Between.highmiss;
				Between.high *= 2.0;
				Between.highmiss = miss(Between.high);
			}
			else
			{
				Between.high = Between.low;
				Between.highmiss = Between.lowmiss;
				Between.low *= 0.5;
				Between.lowmiss = miss(Between.low);
			}
		}
	}
	double root(Bracket Between) const
	{
		auto &[low, lowmiss, high, highmiss] = Between;
		auto scale{low};
		int kept{0};
		for (int i = 0; i < 60; ++i)
		{
			scale = (low * highmiss - high * lowmiss) / (highmiss - lowmiss);
			auto const value{miss(scale)};
			if (std::abs(value) < 1e-7 || high - low < 1e-12 * high)
				break;
			if ((value < 0.0) == (lowmiss < 0.0))
			{
				low = scale;
				lowmiss = value;
				if (kept == -1)
					highmiss *= 0.5;
				kept = -1;
			}
			else
			{
				high = scale;
				highmiss = value;
				if (kept == 1)
					lowmiss *= 0.5;
				kept = 1;
			}
		}
		return scale;
	}

	FittedCurve &fit;
	VertexTurn const &turn;
	bool from;
	bool held;
	bool lengthened{false};
	double wanted{0.0};
};

// where the arc of a curve with a transition at each end lies: the ends of the transitions along their straights, the centre of the arc,
// where the curve starts and ends and how far the arc turns
struct ArcPlace
{
	local_point endin;
	local_point endout;
	glm::dvec2 centre{0.0};
	glm::dvec2 start{0.0};
	glm::dvec2 end{0.0};
	double angle{0.0};
};

ArcPlace placeArc(transition_shape const Shape, FittedCurve const &Fit, VertexTurn const &Turn, glm::dvec2 const &Position)
{
	auto const radius{Fit.radius};
	ArcPlace place;
	place.endin = transition_point(Shape, Fit.transition_in, radius, 1.0);
	place.endout = transition_point(Shape, Fit.transition_out, radius, 1.0);
	auto const &endin{place.endin};
	auto const &endout{place.endout};
	auto const shiftin{endin.y - radius * (1.0 - std::cos(endin.angle))};
	auto const shiftout{endout.y - radius * (1.0 - std::cos(endout.angle))};
	auto const middlein{endin.x - radius * std::sin(endin.angle)};
	auto const middleout{endout.x - radius * std::sin(endout.angle)};

	auto const normalin{Turn.normalin()};
	auto const normalout{Turn.normalout()};
	auto const a{radius + shiftin};
	auto const b{radius + shiftout};
	auto const determinant{cross(normalin, normalout)};
	place.centre = Position + glm::dvec2{(a * normalout.y - normalin.y * b) / determinant, (normalin.x * b - a * normalout.x) / determinant};
	place.start = place.centre - normalin * a - Turn.in * middlein;
	place.end = place.centre - normalout * b + Turn.out * middleout;
	place.angle = Turn.deflection - endin.angle - endout.angle;
	return place;
}

// the only vertex, where the tangents of the ends meet
void placeSingle(design const &Design, glm::dvec2 const &Startdirection, glm::dvec2 const &Enddirection, result &R)
{
	auto const start{plan_of(Design.start)};
	auto const offset{plan_of(Design.end) - start};
	auto const determinant{cross(Startdirection, Enddirection)};
	if (std::abs(determinant) < 1e-9)
	{
		R.errors.emplace_back(STR_C("Tangents of the ends are parallel, use two vertices"));
		return;
	}
	auto const t{cross(offset, Enddirection) / determinant};
	if (auto const u{cross(Startdirection, offset) / determinant}; (t <= 0.0 || u <= 0.0) && false == Design.vertices.front().reverse_turn)
		R.errors.emplace_back(STR_C("Tangents of the ends intersect outside of the fragment, turn the longer way or use two vertices"));
	R.vertices[0] = start + Startdirection * t;
}

// the vertices where the design puts them; false where they can't be
bool placeVertices(design const &Design, result &R)
{
	if (glm::length(Design.start_direction) < 1e-9 || glm::length(Design.end_direction) < 1e-9)
	{
		R.errors.emplace_back(STR_C("The direction of an end of the fragment is undefined, its end path has zero length"));
		return false;
	}
	auto const start{plan_of(Design.start)};
	auto const end{plan_of(Design.end)};
	auto const startdirection{glm::normalize(Design.start_direction)};
	auto const enddirection{glm::normalize(Design.end_direction)};
	auto const count{Design.vertices.size()};

	R.vertices.resize(count);
	if (count == 0)
	{
		auto const offset{end - start};
		if (std::abs(cross(startdirection, offset)) > 0.01 || glm::dot(startdirection, enddirection) < std::cos(1e-4) || glm::dot(startdirection, offset) <= 0.0)
			R.errors.emplace_back(STR_C("The ends don't lie on a common straight line, add a vertex"));
	}
	else if (count == 1)
	{
		placeSingle(Design, startdirection, enddirection, R);
	}
	else
	{
		for (std::size_t i = 1; i + 1 < count; ++i)
			R.vertices[i] = Design.vertices[i].position;
		R.vertices.front() = start + startdirection * Design.vertices.front().offset;
		R.vertices.back() = end - enddirection * Design.vertices.back().offset;
	}
	return R.errors.empty();
}

// the ends of the line with the vertices between them; empty where two of them lie at one place
std::vector<glm::dvec2> linePolygon(design const &Design, result &R)
{
	std::vector polygon{plan_of(Design.start)};
	polygon.insert(polygon.end(), R.vertices.begin(), R.vertices.end());
	polygon.push_back(plan_of(Design.end));
	for (std::size_t i = 0; i + 1 < polygon.size(); ++i)
		if (glm::distance(polygon[i], polygon[i + 1]) < 1e-3)
		{
			R.errors.emplace_back(format(STR_C("Tangent %zu has zero length"), i + 1));
			return {};
		}
	return polygon;
}

// a turn which one curve can't make told
bool turnsBack(VertexTurn const &Turn, std::size_t const Vertex, result &R)
{
	if (Turn.back())
		R.errors.emplace_back(format(STR_C("Vertex %zu: a turn of about 180 or 360 degrees needs one more vertex"), Vertex + 1));
	return Turn.back();
}

// the curves of the vertices, each as the design asks for, made smaller where they don't fit between the ends and one another
class CurveFitter
{
  public:
	CurveFitter(design const &Design, std::vector<glm::dvec2> const &Polygon, result &R) : plan{Design}, polygon{Polygon}, line{R}, count{Design.vertices.size()}, fits(count) {}
	CurveFitter(CurveFitter const &) = delete;
	CurveFitter &operator=(CurveFitter const &) = delete;

	std::vector<FittedCurve> const &curves() const { return fits; }
	// false where one of them can't be made
	bool made()
	{
		for (std::size_t k = 0; k < count; ++k)
			if (false == fitCurve(k))
				return false;
		auto const scales{sharedScales()};
		for (std::size_t k = 0; k < count; ++k)
			if (false == (scales[k] >= 1.0 || fits[k].tangents == nullptr))
				shrink(k, scales[k]);
		for (std::size_t k = 0; k < count; ++k)
			setCant(k);
		return true;
	}

  private:
	VertexTurn turnAt(std::size_t const K) const { return {polygon, K, plan.vertices[K].reverse_turn}; }
	bool fitCurve(std::size_t const K)
	{
		auto const &vertex{plan.vertices[K]};
		auto &fit{fits[K]};
		fit.radius = std::max(1.0, vertex.radius);
		fit.transition_in = std::max(0.0, vertex.transition_in);
		fit.transition_out = std::max(0.0, vertex.transition_out);
		auto const turn{turnAt(K)};
		if (turn.none())
			return true;
		if (turnsBack(turn, K, line))
			return false;
		auto const from{K == 0 && plan.start_curved && plan.start_radius > 0.0 && plan.start_turn == turn.side};
		if (auto const to{K + 1 == count && plan.end_curved && plan.end_radius > 0.0 && plan.end_turn == turn.side && false == from}; (from || to) && false == turn.reverse && false == vertex.spirals)
			return fitAdjoining(K, turn, from);
		if (vertex.compound && false == vertex.arcs.empty())
			fitCompound(K, turn);
		else if (vertex.spirals)
			fitSpirals(K, turn);
		else
			fitArc(K, turn);
		fit.tangents(fit.radius, fit.tangent_in, fit.tangent_out);
		return true;
	}
	bool fitAdjoining(std::size_t const K, VertexTurn const &Turn, bool const From)
	{
		if (AdjoiningFit adjoining{plan, plan.vertices[K], Turn, From, fits[K]}; adjoining.made(From ? glm::distance(polygon[0], polygon[1]) : glm::distance(polygon[count], polygon[count + 1])))
			return true;
		line.errors.emplace_back(From ? format(STR_C("Vertex %zu: no curve goes on from the curve of the adjoining track (R %.0f m) to the straight after it"), K + 1, plan.start_radius) :
		                                format(STR_C("Vertex %zu: no curve goes on from the straight before it into the curve of the adjoining track (R %.0f m)"), K + 1, plan.end_radius));
		return false;
	}
	void fitCompound(std::size_t const K, VertexTurn const &Turn)
	{
		auto &fit{fits[K]};
		fit.compound = true;
		fit.arcs = compoundArcs(plan.vertices[K], fit.radius);
		fit.deflection = Turn.deflection;
		fit.tangents = [Turn, &fit](double const Radius, double &Tangentin, double &Tangentout) {
			auto const scale{Radius / fit.radius};
			auto const shape{build_compound(fit.deflection, scaledArcs(fit.arcs, scale), fit.transition_in * scale, fit.transition_out * scale)};
			auto const shapeend{Turn.in * shape.end.x + Turn.normalin() * shape.end.y};
			auto const along{cross(Turn.out, shapeend) / cross(Turn.out, Turn.in)};
			Tangentin = std::max(0.0, along);
			Tangentout = std::max(0.0, glm::dot(shapeend - Turn.in * along, Turn.out));
		};
	}
	void fitSpirals(std::size_t const K, VertexTurn const &Turn)
	{
		// the lengths follow from the radius, so a smaller one makes the whole curve smaller in proportion
		auto &fit{fits[K]};
		fit.spirals = true;
		fit.deflection = Turn.deflection;
		fit.transition_out = spirals_length(plan.shape, Turn.deflection, fit.radius);
		fit.transition_in = fit.transition_out;
		fit.tangents = [this, Turn](double const Radius, double &Tangentin, double &Tangentout) {
			auto const length{spirals_length(plan.shape, Turn.deflection, Radius)};
			auto const tangents{curve_tangents(plan.shape, length, length, Radius, Turn.in, Turn.out, Turn.side)};
			Tangentin = tangents.in;
			Tangentout = tangents.out;
		};
	}
	void fitArc(std::size_t const K, VertexTurn const &Turn)
	{
		auto &fit{fits[K]};
		if (transitionsTurn(plan.shape, fit, 1.0, fit.radius) > Turn.deflection)
		{
			double low{0.0};
			double high{1.0};
			for (int i = 0; i < 50; ++i)
			{
				auto const middle{(low + high) * 0.5};
				(transitionsTurn(plan.shape, fit, middle, fit.radius) > Turn.deflection ? high : low) = middle;
			}
			line.warnings.emplace_back(format(STR_C("Vertex %zu: transition curves shortened to %.1f / %.1f m to fit the deflection angle"), K + 1, fit.transition_in * low, fit.transition_out * low));
			fit.transition_in *= low;
			fit.transition_out *= low;
		}
		fit.deflection = Turn.deflection;
		fit.tangents = [this, Turn, &fit](double const Radius, double &Tangentin, double &Tangentout) {
			auto const tangents{curve_tangents(plan.shape, fit.transition_in, fit.transition_out, Radius, Turn.in, Turn.out, Turn.side)};
			Tangentin = tangents.in;
			Tangentout = tangents.out;
		};
	}
	// how much smaller each curve has to be for the straights between them
	std::vector<double> sharedScales() const
	{
		std::vector scales(count, 1.0);
		for (std::size_t leg = 0; leg + 1 < polygon.size(); ++leg)
			shareLeg(leg, scales);
		return scales;
	}
	void shareLeg(std::size_t const Leg, std::vector<double> &Scales) const
	{
		auto const available{glm::distance(polygon[Leg], polygon[Leg + 1]) + (Leg == 0 ? std::max(0.0, plan.start_reserve) : 0.0) + (Leg == count ? std::max(0.0, plan.end_reserve) : 0.0)};
		auto const before{Leg > 0 ? fits[Leg - 1].tangent_out : 0.0};
		auto const after{Leg < count ? fits[Leg].tangent_in : 0.0};
		if (before + after <= available + 1e-6)
			return;
		// a curve going on from the adjoining track keeps its size, the one on the other side of the straight makes room for it
		auto const fixedbefore{Leg > 0 && fits[Leg - 1].curved};
		auto const fixedafter{Leg < count && fits[Leg].curved};
		if (fixedbefore != fixedafter)
		{
			makeRoom(available, fixedbefore ? before : after, fixedbefore ? after : before, Scales[fixedbefore ? Leg : Leg - 1]);
			return;
		}
		auto const scale{available / (before + after) * (1.0 - 1e-9)};
		if (Leg > 0 && false == fixedbefore)
			Scales[Leg - 1] = std::min(Scales[Leg - 1], scale);
		if (Leg < count && false == fixedafter)
			Scales[Leg] = std::min(Scales[Leg], scale);
	}
	// the curve on the other side of the straight in what the one of the fixed size leaves
	static void makeRoom(double const Available, double const Fixed, double const Other, double &Scale)
	{
		if (Other > 1e-9)
			Scale = std::min(Scale, std::clamp((Available - Fixed) / Other, 1e-3, 1.0) * (1.0 - 1e-9));
	}
	void shrink(std::size_t const K, double const Scale)
	{
		auto &fit{fits[K]};
		auto const budgetin{fit.tangent_in * Scale};
		auto const budgetout{fit.tangent_out * Scale};
		auto const fits_budget = [this, &fit, &budgetin, &budgetout](double const Radius) {
			if (transitionsTurn(plan.shape, fit, 1.0, Radius) > fit.deflection)
				return false;
			double tangentin;
			double tangentout;
			fit.tangents(Radius, tangentin, tangentout);
			return tangentin <= budgetin && tangentout <= budgetout;
		};
		double low{1e-3};
		double high{fit.radius};
		for (int i = 0; i < 60; ++i)
		{
			auto const middle{(low + high) * 0.5};
			(transitionsTurn(plan.shape, fit, 1.0, middle) > fit.deflection ? low : high) = middle;
		}
		low = high * (1.0 + 1e-9);
		high = fit.radius;
		if (false == fit.compound && false == fit.spirals && fits_budget(low))
		{
			for (int i = 0; i < 60; ++i)
			{
				auto const middle{(low + high) * 0.5};
				(fits_budget(middle) ? low : high) = middle;
			}
			fit.radius = low;
		}
		else
		{
			fit.radius *= Scale;
			fit.arcs = scaledArcs(fit.arcs, Scale);
			fit.transition_in *= Scale;
			fit.transition_out *= Scale;
		}
		line.warnings.emplace_back(format(STR_C("Vertex %zu: R reduced from %.1f to %.1f m, transitions to %.1f / %.1f m, to fit between the ends"), K + 1, plan.vertices[K].radius, fit.radius, fit.transition_in, fit.transition_out));
		line.radius_warnings.push_back(line.warnings.back());
	}
	// the cant of the curve, lowered to what its transitions can ramp where they were shortened
	void setCant(std::size_t const K)
	{
		auto &fit{fits[K]};
		auto const &vertex{plan.vertices[K]};
		fit.cant = fit.spirals ? 0.0 : std::max(0.0, vertex.cant);
		if (fit.compound || fit.spirals || fit.deflection < 1e-7 || fit.transition_in + fit.transition_out <= 0.0)
			return;
		// the arc of the norms too short is told, with the radius all of it fits at: the transitions aren't given up for it, that would
		// cost them their own length and the cant with it
		auto const minimum{std::max(plan.norms.arc_min, plan.norms.arc_min_factor * curve_speed(plan, vertex))};
		if (auto const arc{fit.radius * (fit.deflection - transitionsTurn(plan.shape, fit, 1.0, fit.radius))}; arc < minimum - 1e-6)
			line.warnings.emplace_back(format(STR_C("Vertex %zu: the circular arc is %.0f m, the norms ask for %.0f m; all of it fits from R %.0f m"), K + 1, arc, minimum, ((vertex.transition_in + vertex.transition_out) * 0.5 + minimum) / fit.deflection));
		if (fit.transition_in < 1.0)
			fit.transition_in = 0.0;
		if (fit.transition_out < 1.0)
			fit.transition_out = 0.0;
		auto const shortest{std::min(fit.transition_in, fit.transition_out)};
		if (fit.cant <= 0.0 || (fit.transition_in >= vertex.transition_in - 1e-6 && fit.transition_out >= vertex.transition_out - 1e-6))
			return;
		auto const speed{std::max(1.0, curve_speed(plan, vertex))};
		auto const ramp{std::min(shortest * 1000.0 / (plan.norms.ramp_factor * speed), plan.norms.cant_rate * 3.6 * shortest / speed)};
		if (ramp >= fit.cant)
			return;
		fit.cant = ramp < 5.0 ? 0.0 : std::floor(ramp / 5.0) * 5.0;
		line.warnings.emplace_back(format(STR_C("Vertex %zu: cant lowered to %.0f mm, the shortened transition curves can't ramp more"), K + 1, fit.cant));
	}

	design const &plan;
	std::vector<glm::dvec2> const &polygon;
	result &line;
	std::size_t count;
	std::vector<FittedCurve> fits;
};

// the elements of the line, the curves with the straights between them, laid one after another
class LineLayer
{
  public:
	LineLayer(design const &Design, std::vector<glm::dvec2> const &Polygon, std::vector<FittedCurve> const &Fits, result &R)
	    : plan{Design}, polygon{Polygon}, fits{Fits}, line{R}, count{Design.vertices.size()}, startreserve{std::max(0.0, Design.start_reserve)}, endreserve{std::max(0.0, Design.end_reserve)}, chainages(count, 0.0),
	      cursor{Polygon.front()}
	{
	}
	// false where one of them can't be laid
	bool lay()
	{
		for (std::size_t k = 0; k < count; ++k)
		{
			auto const turn{turnAt(k)};
			if (turn.none())
			{
				layThrough(k, turn);
				continue;
			}
			if (turnsBack(turn, k, line))
				return false;
			if (fits[k].compound)
				layCompound(k, turn);
			else if (false == layArc(k, turn))
				return false;
		}
		layTail();
		line.length = chainage;
		line.vertex_chainages = chainages;
		return true;
	}

  private:
	VertexTurn turnAt(std::size_t const K) const { return {polygon, K, plan.vertices[K].reverse_turn}; }
	void push(element Element)
	{
		Element.chainage = chainage;
		chainage += Element.length;
		line.elements.push_back(Element);
	}
	void pushStraight(glm::dvec2 const &From, glm::dvec2 const &Direction, double const Length)
	{
		if (Length <= 1e-6)
			return;
		element straight;
		straight.kind = element_kind::straight;
		straight.origin = From;
		straight.direction = Direction;
		straight.length = Length;
		push(straight);
	}
	// a vertex the line doesn't turn at
	void layThrough(std::size_t const K, VertexTurn const &Turn)
	{
		auto const &position{polygon[K + 1]};
		auto const lead{glm::dot(position - cursor, Turn.in)};
		if (lead < -1e-4)
			line.errors.emplace_back(format(STR_C("Vertex %zu lies inside the curve of the previous vertex"), K + 1));
		pushStraight(cursor, Turn.in, lead);
		chainages[K] = chainage;
		cursor = position;
	}
	void startsEarly(double const Straight)
	{
		if (Straight < 0.0)
			line.start_extension = -Straight;
		if (Straight >= -1e-4 || -Straight <= startreserve + 1e-4)
			return;
		if (startreserve > 0.0)
			line.errors.emplace_back(format(STR_C("Vertex 1: the curve starts %.2f m before the adjoining straight"), -Straight - startreserve));
		else
			line.errors.emplace_back(format(STR_C("Vertex 1: the curve starts %.2f m before the fixed start"), -Straight));
	}
	// the straight up to the start of the curve
	void leadTo(std::size_t const K, VertexTurn const &Turn, glm::dvec2 const &Curvestart)
	{
		auto const straight{glm::dot(Curvestart - cursor, Turn.in)};
		if (K == 0)
			startsEarly(straight);
		else if (straight < -1e-4)
			line.errors.emplace_back(format(STR_C("Curves of vertices %zu and %zu overlap by %.2f m"), K, K + 1, -straight));
		pushStraight(cursor, Turn.in, straight);
	}

	void layCompound(std::size_t const K, VertexTurn const &Turn)
	{
		auto const &fit{fits[K]};
		auto const &position{polygon[K + 1]};
		auto const cants{arc_cants(fit.arcs, fit.cant)};
		auto const shape{build_compound(Turn.deflection, fit.arcs, fit.transition_in, fit.transition_out, cants, fit.ends)};
		if (shape.shortened < 1.0)
			line.warnings.emplace_back(format(STR_C("Vertex %zu: transition curves shortened to fit the deflection angle"), K + 1));
		auto const endoffset{Turn.in * shape.end.x + Turn.normalin() * shape.end.y};
		auto const along{cross(Turn.out, endoffset) / cross(Turn.out, Turn.in)};
		auto const curvestart{position - Turn.in * along};
		leadTo(K, Turn, curvestart);
		auto const startchainage{chainage};
		cursor = pushSegments(K, Turn, shape.segments, curvestart);
		chainages[K] = (startchainage + chainage) * 0.5;

		curve_report report;
		report.vertex = static_cast<int>(K);
		report.speed = curve_speed(plan, plan.vertices[K]);
		report.radius = fit.radius;
		for (auto const &arc : fit.arcs)
			report.radii.push_back(arc.radius);
		report.transition_in = fit.transition_in * shape.shortened;
		report.transition_out = fit.transition_out * shape.shortened;
		report.deflection = Turn.deflection;
		report.arc_length = chainage - startchainage;
		report.tangent_in = glm::distance(position, curvestart);
		report.tangent_out = glm::distance(position, cursor);
		report.cants = cants;
		report.curvature_in = fit.ends.from;
		report.cant_in = fit.ends.from_cant;
		report.curvature_out = fit.ends.to;
		report.cant_out = fit.ends.to_cant;
		report.unbalanced = -std::numeric_limits<double>::max();
		for (std::size_t i = 0; i < cants.size(); ++i)
		{
			report.unbalanced = std::max(report.unbalanced, unbalanced_acceleration(report.speed, fit.arcs[i].radius, cants[i], plan.norms));
			report.cant = std::max(report.cant, cants[i]);
		}
		report.recommended = recommend(report.speed, fit.sharpest(), plan.norms);
		line.curves.push_back(report);
		if (false == plan.norms.checked)
			return;
		checkCompound(K, report);
		checkEndTransitions(K, report);
		checkTransitionsBetween(K, report, shape.shortened);
	}
	// the segments of a compound curve from its start on, returns where they end
	glm::dvec2 pushSegments(std::size_t const K, VertexTurn const &Turn, std::vector<CompoundSegment> const &Segments, glm::dvec2 const &Curvestart)
	{
		glm::dvec2 origin{Curvestart};
		glm::dvec2 heading{Turn.in};
		for (auto const &segment : Segments)
		{
			element piece;
			piece.kind = element_kind::spiral;
			piece.vertex = static_cast<int>(K);
			piece.turn = Turn.side;
			piece.cant = std::max(segment.cantFrom, segment.cantTo);
			piece.cant_start = segment.cantFrom;
			piece.cant_end = segment.cantTo;
			piece.curvature_start = segment.from;
			piece.curvature_end = segment.to;
			piece.radius = std::max(segment.from, segment.to) > 0.0 ? 1.0 / std::max(segment.from, segment.to) : 0.0;
			piece.length = segment.length;
			piece.origin = origin;
			piece.direction = heading;
			piece.normal = perpendicular(heading) * static_cast<double>(Turn.side);
			push(piece);
			auto const local{spiral_point(segment.from, segment.to, segment.length, segment.length)};
			origin += heading * local.x + piece.normal * local.y;
			heading = turned(heading, Turn.side * local.angle);
		}
		return origin;
	}
	void checkCompound(std::size_t const K, curve_report const &Report)
	{
		auto const &norms{plan.norms};
		if (auto const sharpest{fits[K].sharpest()}; sharpest < Report.recommended.radius_min - 1e-6)
			line.warnings.emplace_back(format(STR_C("Vertex %zu: R %.0f m is below the minimum %.0f m for %.0f km/h"), K + 1, sharpest, Report.recommended.radius_min, Report.speed));
		if (Report.unbalanced > norms.unbalanced + 1e-6)
			line.warnings.emplace_back(format(STR_C("Vertex %zu: unbalanced acceleration %.2f m/s2 exceeds %.2f m/s2"), K + 1, Report.unbalanced, norms.unbalanced));
		if (Report.cant > norms.cant_max + 1e-6)
			line.warnings.emplace_back(format(STR_C("Vertex %zu: cant %.0f mm exceeds %.0f mm"), K + 1, Report.cant, norms.cant_max));
	}
	// the speed the sharpest arc of a compound curve allows
	double allowedSpeed(std::size_t const K) const { return std::max(1.0, std::min(curve_speed(plan, plan.vertices[K]), speed_limit(fits[K].sharpest(), plan.norms))); }
	// the length of the transition from the curve of an adjoining track, or from the straight, to the arc, and the other way round: long
	// enough for the change of the curvature and of the cant along it, at the speed the sharpest arc allows, as the transitions of the
	// norms are set between the arcs; between two curves at the speed the sharper of them allows
	double requiredFrom(double const Allowed, double const Curvature, double const Cant, double const Radius, double const Arccant) const
	{
		if (Curvature > 0.0)
			return between_curves(slowerOf(Allowed, Curvature), Curvature, Cant, 1.0 / Radius, Arccant, plan.norms);
		return transition_length(Allowed, Radius, Arccant, plan.norms);
	}
	double requiredTo(double const Allowed, double const Radius, double const Arccant, double const Curvature, double const Cant) const
	{
		if (Curvature > 0.0)
			return between_curves(slowerOf(Allowed, Curvature), 1.0 / Radius, Arccant, Curvature, Cant, plan.norms);
		return transition_length(Allowed, Radius, Arccant, plan.norms);
	}
	double slowerOf(double const Allowed, double const Curvature) const { return std::max(1.0, std::min(Allowed, speed_limit(1.0 / Curvature, plan.norms))); }
	void checkEndTransitions(std::size_t const K, curve_report const &Report)
	{
		auto const &fit{fits[K]};
		auto const &cants{Report.cants};
		auto const allowed{allowedSpeed(K)};
		auto const requiredin{requiredFrom(allowed, fit.ends.from, fit.ends.from_cant, fit.arcs.front().radius, cants.front())};
		auto const requiredout{requiredTo(allowed, fit.arcs.back().radius, cants.back(), fit.ends.to, fit.ends.to_cant)};
		// the transition between the curve of the adjoining track and the arc told apart from the one to the straight
		auto const shortin{Report.transition_in + 1e-6 < requiredin};
		auto const shortout{Report.transition_out + 1e-6 < requiredout};
		auto const betweenin{shortin && fit.ends.from > 0.0};
		auto const betweenout{shortout && fit.ends.to > 0.0};
		auto const straightin{shortin && false == betweenin};
		auto const straightout{shortout && false == betweenout};
		if (betweenin || betweenout)
			line.warnings.emplace_back(format(STR_C("Vertex %zu: the transition curve between the curve of the adjoining track and R %.0f m is shorter than the required %.0f m"), K + 1,
			                                  betweenin ? fit.arcs.front().radius : fit.arcs.back().radius, betweenin ? requiredin : requiredout));
		if (straightin || straightout)
			line.warnings.emplace_back(format(STR_C("Vertex %zu: transition curves shorter than the required %.0f m"), K + 1, std::max(straightin ? requiredin : 0.0, straightout ? requiredout : 0.0)));
	}
	void checkTransitionsBetween(std::size_t const K, curve_report const &Report, double const Shortened)
	{
		auto const &fit{fits[K]};
		auto const &cants{Report.cants};
		auto const allowed{allowedSpeed(K)};
		for (std::size_t i = 1; i < fit.arcs.size(); ++i)
		{
			auto const required{transition_between(allowed, 1.0 / fit.arcs[i - 1].radius, cants[i - 1], 1.0 / fit.arcs[i].radius, cants[i], plan.norms)};
			if (fit.arcs[i].transition * Shortened + 1e-6 < required)
				line.warnings.emplace_back(format(STR_C("Vertex %zu: the transition curve between R %.0f and R %.0f m shorter than the required %.0f m"), K + 1, fit.arcs[i - 1].radius, fit.arcs[i].radius, required));
		}
	}

	// whether the curve goes on into the one of the next vertex as one arc: both of one radius turning the same way, of the same cant,
	// with neither transitions nor a straight between them, as the halves of a turn of a half circle
	bool goesOn(std::size_t const K) const
	{
		if (K + 1 >= count)
			return false;
		auto const &one{fits[K]};
		auto const &next{fits[K + 1]};
		if (auto const plain = [](FittedCurve const &Fit) { return false == Fit.compound && false == Fit.spirals && Fit.deflection > 1e-7; }; false == plain(one) || false == plain(next) || one.transition_out > 0.0 || next.transition_in > 0.0 || std::abs(one.radius - next.radius) > 1e-3 * one.radius || std::abs(one.cant - next.cant) >= 1.0)
			return false;
		auto const turn{turnAt(K)};
		auto const after{turnAt(K + 1)};
		if (turn.side != after.side || turn.reverse || after.reverse)
			return false;
		auto const out{curve_tangents(plan.shape, one.transition_in, 0.0, one.radius, turn.in, turn.out, turn.side).out};
		auto const in{curve_tangents(plan.shape, 0.0, next.transition_out, next.radius, after.in, after.out, after.side).in};
		return glm::distance(polygon[K + 1], polygon[K + 2]) - out - in < 0.01;
	}

	// a curve of one radius, or of two transitions meeting
	bool layArc(std::size_t const K, VertexTurn const &Turn)
	{
		auto const &fit{fits[K]};
		auto const &position{polygon[K + 1]};
		auto const place{placeArc(plan.shape, fit, Turn, position)};
		if (place.angle < -1e-9 && false == fit.spirals)
		{
			line.errors.emplace_back(format(STR_C("Vertex %zu: transition curves are too long for the deflection angle"), K + 1));
			return false;
		}
		leadTo(K, Turn, place.start);
		pushArc(K, Turn, place);
		cursor = place.end;

		curve_report report;
		report.vertex = static_cast<int>(K);
		report.speed = curve_speed(plan, plan.vertices[K]);
		report.radius = fit.radius;
		report.transition_in = fit.transition_in;
		report.transition_out = fit.transition_out;
		report.deflection = Turn.deflection;
		report.arc_length = fit.radius * std::max(0.0, place.angle);
		report.tangent_in = glm::distance(position, place.start);
		report.tangent_out = glm::distance(position, place.end);
		report.unbalanced = unbalanced_acceleration(report.speed, fit.radius, fit.cant, plan.norms);
		report.cant = fit.cant;
		auto const speed{report.speed / 3.6};
		if (fit.transition_in > 0.0)
		{
			report.cant_rate_in = fit.cant * speed / fit.transition_in;
			report.jerk_in = std::max(0.0, report.unbalanced) * speed / fit.transition_in;
		}
		if (fit.transition_out > 0.0)
		{
			report.cant_rate_out = fit.cant * speed / fit.transition_out;
			report.jerk_out = std::max(0.0, report.unbalanced) * speed / fit.transition_out;
		}
		report.recommended = recommend(report.speed, fit.radius, plan.norms);
		report.spirals = fit.spirals;
		auto const goingin{K > 0 && goesOn(K - 1)};
		if (auto const goingout{goesOn(K)}; goingin || goingout)
		{
			report.radii = {fit.radius};
			report.cants = {fit.cant};
			report.curvature_in = goingin ? 1.0 / fit.radius : 0.0;
			report.cant_in = goingin ? fit.cant : 0.0;
			report.curvature_out = goingout ? 1.0 / fit.radius : 0.0;
			report.cant_out = goingout ? fit.cant : 0.0;
		}
		line.curves.push_back(report);
		if (plan.norms.checked)
			checkArc(K, report);
		return true;
	}
	void pushArc(std::size_t const K, VertexTurn const &Turn, ArcPlace const &Place)
	{
		auto const &fit{fits[K]};
		auto const normalin{Turn.normalin()};
		element curve;
		curve.vertex = static_cast<int>(K);
		curve.radius = fit.radius;
		curve.turn = Turn.side;
		curve.cant = fit.cant;
		if (fit.transition_in > 0.0)
		{
			curve.kind = element_kind::transition_in;
			curve.length = fit.transition_in;
			curve.transition = curve.length;
			curve.origin = Place.start;
			curve.direction = Turn.in;
			curve.normal = normalin;
			push(curve);
		}
		auto const arcstart{Place.start + Turn.in * Place.endin.x + normalin * Place.endin.y};
		curve.kind = element_kind::arc;
		curve.transition = 0.0;
		curve.length = fit.radius * std::max(0.0, Place.angle);
		curve.origin = Place.centre;
		curve.normal = arcstart - Place.centre;
		curve.direction = turned(Turn.in, Turn.side * Place.endin.angle);
		chainages[K] = chainage + curve.length * 0.5;
		if (curve.length > 1e-6)
			push(curve);
		if (fit.transition_out > 0.0)
		{
			curve.kind = element_kind::transition_out;
			curve.length = fit.transition_out;
			curve.transition = curve.length;
			curve.origin = Place.end;
			curve.direction = -Turn.out;
			curve.normal = Turn.normalout();
			push(curve);
		}
	}
	void checkArc(std::size_t const K, curve_report const &Report)
	{
		auto const &norms{plan.norms};
		auto const radius{Report.radius};
		if (Report.spirals)
		{
			// with no cant all the acceleration across is unbalanced
			if (Report.unbalanced > norms.unbalanced + 1e-6)
				line.warnings.emplace_back(format(STR_C("Vertex %zu: the transition curves meet at R %.0f m, with no cant at least %.0f m for %.0f km/h"), K + 1, radius, Report.speed * Report.speed / (12.96 * norms.unbalanced), Report.speed));
		}
		else
		{
			if (radius < Report.recommended.radius_min - 1e-6)
				line.warnings.emplace_back(format(STR_C("Vertex %zu: R %.0f m is below the minimum %.0f m for %.0f km/h"), K + 1, radius, Report.recommended.radius_min, Report.speed));
			if (Report.unbalanced > norms.unbalanced + 1e-6)
				line.warnings.emplace_back(format(STR_C("Vertex %zu: unbalanced acceleration %.2f m/s2 exceeds %.2f m/s2 (cant at least %.0f mm)"), K + 1, Report.unbalanced, norms.unbalanced, Report.recommended.cant_min));
		}
		if (Report.cant > norms.cant_max + 1e-6)
			line.warnings.emplace_back(format(STR_C("Vertex %zu: cant %.0f mm exceeds %.0f mm"), K + 1, Report.cant, norms.cant_max));
		// where the arc goes on into the one of the next vertex it needs no transition
		auto const entry{Report.curvature_in <= 0.0};
		auto const exit{Report.curvature_out <= 0.0};
		if (auto const required{transition_length(Report.speed, radius, Report.cant, norms)}; (entry && Report.transition_in + 1e-6 < required) || (exit && Report.transition_out + 1e-6 < required))
			line.warnings.emplace_back(format(STR_C("Vertex %zu: transition curves shorter than the required %.0f m"), K + 1, required));
		if (Report.cant > 0.0 && ((entry && Report.transition_in <= 0.0) || (exit && Report.transition_out <= 0.0)))
			line.warnings.emplace_back(format(STR_C("Vertex %zu: cant without a transition curve to ramp it"), K + 1));
	}

	// the straight after the last curve
	void layTail()
	{
		auto const lastdirection{glm::normalize(polygon.back() - polygon[polygon.size() - 2])};
		auto const tail{glm::dot(polygon.back() - cursor, lastdirection)};
		if (tail < 0.0)
			line.end_extension = -tail;
		if (tail < -1e-4 && -tail > endreserve + 1e-4)
		{
			if (endreserve > 0.0)
				line.errors.emplace_back(format(STR_C("Vertex %zu: the curve ends %.2f m past the adjoining straight"), count, -tail - endreserve));
			else
				line.errors.emplace_back(format(STR_C("Vertex %zu: the curve ends %.2f m past the fixed end"), count, -tail));
		}
		pushStraight(cursor, lastdirection, tail);
	}

	design const &plan;
	std::vector<glm::dvec2> const &polygon;
	std::vector<FittedCurve> const &fits;
	result &line;
	std::size_t count;
	double startreserve;
	double endreserve;
	std::vector<double> chainages; // of the vertices
	double chainage{0.0};
	glm::dvec2 cursor;
};

// the straights between the curves long enough for the norms
void checkStraights(design const &Design, result &R)
{
	if (false == Design.norms.checked || false == (Design.norms.tangent_min_time > 0.0))
		return;
	auto const minimum{Design.norms.tangent_min_time * Design.speed / 3.6};
	for (std::size_t i = 1; i + 1 < R.elements.size(); ++i)
	{
		using enum element_kind;
		auto const &e{R.elements[i]};
		if (e.kind == straight && e.length < minimum && R.elements[i - 1].kind != straight && R.elements[i + 1].kind != straight)
			R.warnings.emplace_back(format(STR_C("Straight between curves is %.1f m long, less than %.0f m"), e.length, minimum));
	}
}

void makeProfile(design const &Design, result &R)
{
	R.profile.emplace_back(0.0, Design.start.y, 0.0, 0.0);
	auto const radius{std::max(Design.norms.vertical_min, Design.norms.vertical_factor * Design.speed * Design.speed)};
	for (std::size_t k = 0; k < Design.vertices.size(); ++k)
	{
		auto const elevation{Design.start.y + (Design.end.y - Design.start.y) * R.vertex_chainages[k] / std::max(R.length, 1e-6)};
		R.vertex_elevations.push_back(elevation);
		if (R.vertex_chainages[k] <= R.profile.back().chainage + 1e-3)
			continue;
		R.profile.emplace_back(R.vertex_chainages[k], elevation, radius, 0.0);
	}
	R.profile.emplace_back(R.length, Design.end.y, 0.0, 0.0);
	for (std::size_t i = 1; i + 1 < R.profile.size(); ++i)
	{
		auto &point{R.profile[i]};
		auto const gradebefore{(point.elevation - R.profile[i - 1].elevation) / (point.chainage - R.profile[i - 1].chainage)};
		auto const gradeafter{(R.profile[i + 1].elevation - point.elevation) / (R.profile[i + 1].chainage - point.chainage)};
		point.tangent = point.radius * std::abs(gradeafter - gradebefore) / 2.0;
	}
}

// a curved track adjoining the design which has its own curvature there: a jump of the curvature
bool abruptJoint(double const Radius, int const Turn, double const Own)
{
	if (Radius <= 0.0 || Radius >= 10000.0)
		return false;
	// the side not known, as of a design kept in the scenery before it was: taken for the one the design turns to
	auto const own{Own < 0.0 ? -1 : 1};
	auto const theirs{(Turn != 0 ? Turn : own) / Radius};
	return std::abs(theirs - Own) > 0.05 * std::max(1.0 / Radius, std::abs(Own));
}

// a curved track adjoining is a jump of the curvature only where the design meets it at another one: a curve going on from
// the diverging track of a switch at its radius isn't. The curvature of the design there is signed by the side it turns to, a
// piece shorter than 1 cm, as a straight the fit leaves before the curve, passed over
double curvatureAt(result const &R, bool const End)
{
	for (std::size_t n = 0; n < R.elements.size(); ++n)
	{
		auto const &e{R.elements[End ? R.elements.size() - 1 - n : n]};
		if (e.length < 0.01)
			continue;
		auto const [before, after]{end_curvatures(e)};
		return (End ? after : before) * e.turn;
	}
	return 0.0;
}

void checkJoints(design const &Design, result &R)
{
	// a design asked to go on from the curve where its curve turns its way leaves the end where it doesn't to the one laying it: it eases
	// out of the curve there, or keeps the jump at the end of the diverging track of a switch, as the switch has it at its start
	if (false == Design.start_curved && abruptJoint(Design.start_radius, Design.start_turn, curvatureAt(R, false)))
		R.warnings.emplace_back(format(STR_C("The adjoining track at the start is curved (R %.0f m), the curvature changes abruptly"), Design.start_radius));
	if (false == Design.end_curved && abruptJoint(Design.end_radius, Design.end_turn, curvatureAt(R, true)))
		R.warnings.emplace_back(format(STR_C("The adjoining track at the end is curved (R %.0f m), the curvature changes abruptly"), Design.end_radius));
}

result fit_between(design const &Design)
{
	result r;
	r.shape = Design.shape;
	r.gauge = Design.norms.gauge;
	r.start = Design.start;
	r.end = Design.end;
	if (false == placeVertices(Design, r))
		return r;
	auto const polygon{linePolygon(Design, r)};
	if (polygon.empty())
		return r;
	CurveFitter fitter{Design, polygon, r};
	if (false == fitter.made())
		return r;
	if (LineLayer layer{Design, polygon, fitter.curves(), r}; false == layer.lay())
		return r;

	checkStraights(Design, r);
	makeProfile(Design, r);
	checkJoints(Design, r);
	make_cants(Design, r);

	r.valid = r.errors.empty() && r.length > 1e-3;
	return r;
}

glm::dvec3 along_end(glm::dvec3 const &Point, glm::dvec2 const &Direction, double const Grade, double const Distance)
{
	auto const direction{glm::normalize(Direction)};
	return {Point.x + direction.x * Distance, Point.y + Grade * Distance, Point.z + direction.y * Distance};
}

} // namespace

double cant_ramp_length(double const Speed, double const Cant, limits const &Limits)
{
	return ramp_length(Speed, std::abs(Cant), Limits);
}

std::pair<double, double> end_curvatures(element const &Element)
{
	auto const own{Element.radius > 0.0 ? 1.0 / Element.radius : 0.0};
	switch (Element.kind)
	{
		using enum element_kind;
	case transition_in: return {0.0, own};
	case arc: return {own, own};
	case transition_out: return {own, 0.0};
	case spiral: return {Element.curvature_start, Element.curvature_end};
	default: return {0.0, 0.0};
	}
}

result compute(design const &Design)
{
	auto first{fit_between(Design)};
	auto const startextension{first.start_extension > 1e-4 ? first.start_extension : 0.0};
	auto const endextension{first.end_extension > 1e-4 ? first.end_extension : 0.0};
	if (false == first.errors.empty() || (startextension == 0.0 && endextension == 0.0))
	{
		first.start_extension = 0.0;
		first.end_extension = 0.0;
		return first;
	}
	auto extended{Design};
	extended.start = along_end(Design.start, Design.start_direction, Design.start_grade, -startextension);
	extended.end = along_end(Design.end, Design.end_direction, Design.end_grade, endextension);
	extended.start_reserve = 0.0;
	extended.end_reserve = 0.0;
	// a curve going on from the adjoining track begins right at the end, which isn't moved; an end moved is on a straight
	extended.start_curved = Design.start_curved && startextension == 0.0;
	extended.end_curved = Design.end_curved && endextension == 0.0;
	if (extended.vertices.size() >= 2)
	{
		extended.vertices.front().offset += startextension;
		extended.vertices.back().offset += endextension;
	}
	auto r{fit_between(extended)};
	r.start_extension = startextension;
	r.end_extension = endextension;
	return r;
}

double speed_limit(double const Radius, limits const &Limits)
{
	if (Radius <= 0.0)
		return 0.0;
	auto const factor{Limits.gauge / (kGravity * 12.96)};
	auto const allowance{Limits.gauge * Limits.unbalanced / kGravity};
	return std::sqrt(Radius * (Limits.cant_max + allowance) / factor);
}

namespace
{

// the design with the transitions and the cant of the norms at the curves the line has, the transitions cut to the share and the cant to
// what they can ramp, the speed lowered to what the sharpest of the curves allows
design withNorms(design const &Design, result const &Line, double const Speed, double const Share)
{
	auto attempt{Design};
	auto slowest{Speed};
	for (auto const &curve : Line.curves)
	{
		if (curve.vertex < 0 || curve.vertex >= static_cast<int>(attempt.vertices.size()) || attempt.vertices[curve.vertex].spirals)
			continue;
		auto const allowed{std::max(1.0, std::min(Speed, speed_limit(curve.radius, attempt.norms)))};
		auto const recommended{recommend(allowed, curve.radius, attempt.norms)};
		auto const length{recommended.transition * Share};
		auto &vertex{attempt.vertices[curve.vertex]};
		vertex.transition_out = length;
		vertex.transition_in = vertex.transition_out;
		vertex.cant = std::min({recommended.cant, length * 1000.0 / (attempt.norms.ramp_factor * allowed), attempt.norms.cant_rate * 3.6 * length / allowed});
		vertex.cant = vertex.cant < 5.0 ? 0.0 : std::floor(vertex.cant / 5.0) * 5.0;
		slowest = std::min(slowest, allowed);
	}
	attempt.speed = slowest;
	return attempt;
}

// whether the curves of the line have the transitions of the design, or almost
bool transitionsKept(design const &Design, result const &Line)
{
	return std::ranges::all_of(Line.curves, [&Design](curve_report const &Curve) {
		auto const &vertex{Design.vertices[Curve.vertex]};
		return Curve.transition_in >= 0.95 * vertex.transition_in && Curve.transition_out >= 0.95 * vertex.transition_out;
	});
}

// the longest transitions of the norms which fit taken; false where none does
bool takeNorms(design &Design, result &Line, double const Speed)
{
	for (auto const share : {1.0, 0.75, 0.5, 0.35, 0.25})
	{
		auto const attempt{withNorms(Design, Line, Speed, share)};
		auto const next{compute(attempt)};
		if (next.valid && (share <= 0.25 || transitionsKept(attempt, next)))
		{
			Design = attempt;
			Line = next;
			return true;
		}
	}
	return false;
}

} // namespace

result compute_recommended(design &Design)
{
	for (auto &vertex : Design.vertices)
	{
		vertex.cant = 0.0;
		vertex.transition_in = 0.0;
		vertex.transition_out = 0.0;
	}
	auto r{compute(Design)};
	if (false == r.valid)
		return r;
	auto const speed{Design.speed};
	for (int i = 0; i < 3; ++i)
		if (false == takeNorms(Design, r, speed))
			break;
	return r;
}

namespace
{

double turning(result const &Result)
{
	double total{0.0};
	for (auto const &e : Result.elements)
	{
		using enum element_kind;
		if (e.radius <= 0.0)
			continue;
		if (e.kind == arc)
			total += e.length / e.radius;
		else if (e.kind == transition_in || e.kind == transition_out)
			total += e.length / (2.0 * e.radius);
	}
	return total;
}

void spread_rolls(std::vector<segment_data> &Pieces, double const Start, double const End)
{
	auto const count{static_cast<double>(Pieces.size())};
	for (std::size_t i = 0; i < Pieces.size(); ++i)
		Pieces[i].rolls = {static_cast<float>(Start + (End - Start) * i / count), static_cast<float>(Start + (End - Start) * (i + 1) / count)};
}

} // namespace

namespace
{

struct join_frame
{
	join_request const &request;
	glm::dvec2 start_direction;
	glm::dvec2 end_direction;
	glm::dvec2 chord;
	double distance;
	double tolerance;
	double heading;
	double rise;
};

std::optional<join_result> straight_join(join_frame const &Frame)
{
	auto const &a{Frame.request.start};
	auto const &b{Frame.request.end};
	auto const kink{std::max(std::abs(geometry::signed_angle(Frame.start_direction, Frame.chord)), std::abs(geometry::signed_angle(Frame.chord, Frame.end_direction)))};
	if (kink > Frame.tolerance)
		return std::nullopt;
	join_result straight;
	straight.kind = join_kind::straight;
	straight.kink = kink;
	segment_data path;
	path.points[segment_data::point::start] = a.position;
	path.points[segment_data::point::end] = b.position;
	straight.pieces = {path};
	spread_rolls(straight.pieces, a.roll, b.roll);
	straight.length = glm::distance(a.position, b.position);
	return straight;
}

// the widest turn a single arc is laid with, a little short of a loop closing on itself
double constexpr kWidestArc{geometry::kWidestArc * kPi / 180.0};

std::optional<join_result> arc_join(join_frame const &Frame)
{
	auto const &a{Frame.request.start};
	auto const &b{Frame.request.end};
	auto const lateral{cross(Frame.start_direction, Frame.chord)};
	if (std::abs(lateral) <= 1e-6)
		return std::nullopt;
	auto const angle{2.0 * std::atan2(std::abs(lateral), glm::dot(Frame.start_direction, Frame.chord))};
	int const side{lateral > 0.0 ? 1 : -1};
	auto const radius{Frame.distance * Frame.distance / (2.0 * std::abs(lateral))};
	auto const kink{std::abs(geometry::signed_angle(turned(Frame.start_direction, side * angle), Frame.end_direction))};
	if (angle > kWidestArc || kink > Frame.tolerance)
		return std::nullopt;
	join_result arc;
	arc.kind = join_kind::arc;
	arc.kink = kink;
	arc.pieces = geometry::arc_pieces(a.position, Frame.start_direction, Frame.rise / (radius * angle), radius, angle, side);
	arc.pieces.back().points[segment_data::point::end] = b.position;
	spread_rolls(arc.pieces, a.roll, b.roll);
	arc.radius = radius;
	arc.length = radius * angle;
	return arc;
}

design join_design(join_frame const &Frame, join_kind const Kind)
{
	auto const &request{Frame.request};
	design shape;
	shape.norms = request.norms;
	shape.shape = request.shape;
	shape.speed = request.speed;
	shape.arc_piece_angle = 90.0;
	shape.start = request.start.position;
	shape.end = request.end.position;
	shape.start_direction = Frame.start_direction;
	shape.end_direction = Frame.end_direction;
	shape.start_grade = Frame.rise / Frame.distance;
	shape.end_grade = shape.start_grade;
	vertex corner;
	corner.radius = request.radius > 0.0 ? request.radius : 100000.0;
	if (Kind == join_kind::curve)
		shape.vertices = {corner};
	else
	{
		corner.offset = Frame.distance / 4.0;
		shape.vertices = {corner, corner};
	}
	return shape;
}

// the curve of the join laid as the halves of one turn, where the ends ask for a turn of about a half circle or more
bool turnedRound(design &Shape)
{
	Shape.vertices.resize(1);
	return split_turn(Shape, true) && halves_of_turn(Shape);
}

std::optional<join_result> fitted_join(join_frame const &Frame, join_kind const Kind)
{
	auto shape{join_design(Frame, Kind)};
	auto r{compute_recommended(shape)};
	// a turn of a half circle or so: one curve in two halves, not two curves with a vertex a quarter of the way from each end
	if (auto turn{shape}; Kind == join_kind::reverse_curve && turnedRound(turn))
	{
		auto const sharpest = [](result const &Line) { return Line.curves.empty() ? 0.0 : std::ranges::min(Line.curves, {}, &curve_report::radius).radius; };
		// round the longer way only where that's gentler
		auto const about{is_wide(geometry::signed_angle(Frame.start_direction, Frame.end_direction))};
		if (auto const laid{compute(turn)}; laid.valid && (about || false == r.valid || sharpest(laid) >= sharpest(r)))
		{
			shape = std::move(turn);
			r = laid;
		}
	}
	if (auto const sharp{std::ranges::any_of(r.curves, [](curve_report const &Report) { return Report.radius < 10.0; })}; false == r.valid || sharp || turning(r) > Frame.heading + kPi + 1e-6 || r.length > 3.0 * Frame.distance + 1.0)
		return std::nullopt;
	join_result curve;
	curve.kind = Kind;
	curve.pieces = pieces(r, shape, 0);
	if (curve.pieces.empty())
		return curve;
	curve.pieces.front().rolls[0] = static_cast<float>(Frame.request.start.roll);
	curve.pieces.back().rolls[1] = static_cast<float>(Frame.request.end.roll);
	curve.length = r.length;
	curve.speed = shape.speed;
	curve.warnings = r.warnings;
	curve.radius_warnings = r.radius_warnings;
	curve.radius = r.curves.empty() ? 0.0 : std::numeric_limits<double>::max();
	for (auto const &report : r.curves)
	{
		curve.radius = std::min(curve.radius, report.radius);
		curve.transition = std::max({curve.transition, report.transition_in, report.transition_out});
	}
	for (auto const &e : r.elements)
		curve.cant = std::max(curve.cant, e.cant);
	return curve;
}

std::optional<join_result> curve_join(join_frame const &Frame)
{
	design probe;
	probe.start = Frame.request.start.position;
	probe.end = Frame.request.end.position;
	probe.start_direction = Frame.start_direction;
	probe.end_direction = Frame.end_direction;
	glm::dvec2 intersection;
	return fitted_join(Frame, tangent_intersection(probe, intersection) ? join_kind::curve : join_kind::reverse_curve);
}

// the free curve between ends no curve fits between: a cubic, its handles as long as keeps it widest, the sharpest bend of it as wide as
// can be; with the ends turned away from each other a third of the chord each makes a loop, or a bend as sharp as a corner. None widening
// to this or not crossing itself, the ends aren't joined: a loop isn't a track
double constexpr kFreeSharpest{10.0}; // m

// whether the parts of the line from the two points on cross each other between their ends
bool partsCross(std::vector<glm::dvec2> const &Line, std::size_t const One, std::size_t const Other)
{
	auto const r{Line[One + 1] - Line[One]};
	auto const q{Line[Other + 1] - Line[Other]};
	auto const denominator{cross(r, q)};
	if (std::abs(denominator) < 1e-12)
		return false;
	auto const t{cross(Line[Other] - Line[One], q) / denominator};
	auto const u{cross(Line[Other] - Line[One], r) / denominator};
	return t > 1e-9 && t < 1.0 - 1e-9 && u > 1e-9 && u < 1.0 - 1e-9;
}

bool crossesItself(std::vector<glm::dvec2> const &Line)
{
	for (std::size_t i = 0; i + 1 < Line.size(); ++i)
		for (std::size_t k = i + 2; k + 1 < Line.size(); ++k)
			if (partsCross(Line, i, k))
				return true;
	return false;
}

// the sharpest bend of the cubic from From to To with the handles so long, 0 where it crosses itself or stops
double sharpestBend(join_frame const &Frame, glm::dvec2 const &From, glm::dvec2 const &To, double const First, double const Second)
{
	auto const p1{From + Frame.start_direction * First};
	auto const p2{To - Frame.end_direction * Second};
	int constexpr steps{192};
	std::vector<glm::dvec2> line;
	std::vector<glm::dvec2> headings;
	auto sharpest{std::numeric_limits<double>::max()};
	for (int i = 0; i <= steps; ++i)
	{
		auto const t{static_cast<double>(i) / steps};
		auto const s{1.0 - t};
		line.push_back(From * (s * s * s) + p1 * (3.0 * s * s * t) + p2 * (3.0 * s * t * t) + To * (t * t * t));
		auto const speed{((p1 - From) * (s * s) + (p2 - p1) * (2.0 * s * t) + (To - p2) * (t * t)) * 3.0};
		auto const bend{((p2 - p1 * 2.0 + From) * s + (To - p2 * 2.0 + p1) * t) * 6.0};
		auto const length{glm::length(speed)};
		if (length < 1e-9)
			return 0.0;
		if (auto const curvature{std::abs(cross(speed, bend)) / (length * length * length)}; curvature > 1e-12)
			sharpest = std::min(sharpest, 1.0 / curvature);
		headings.push_back(speed / length);
		if (i == 0)
			continue;
		// a point all but stopping on, a cusp between two of them, by the turn from one to the next
		if (auto const turn{std::abs(geometry::signed_angle(headings[i - 1], headings[i]))}; turn > 1e-9)
			sharpest = std::min(sharpest, glm::distance(line[i - 1], line[i]) / turn);
	}
	return crossesItself(line) ? 0.0 : sharpest;
}

join_result bezier_join(join_frame const &Frame)
{
	auto const &a{Frame.request.start};
	auto const &b{Frame.request.end};
	join_result fallback;
	auto const grade{Frame.rise / Frame.distance};
	auto const from{plan_of(a.position)};
	auto const to{plan_of(b.position)};
	std::array const shares{0.1, 0.2, 1.0 / 3.0, 0.5, 0.75, 1.0, 1.4};
	auto first{Frame.distance / 3.0};
	auto second{Frame.distance / 3.0};
	auto best{sharpestBend(Frame, from, to, first, second)};
	for (auto const one : shares)
		for (auto const other : shares)
			if (auto const radius{sharpestBend(Frame, from, to, Frame.distance * one, Frame.distance * other)}; radius > best * 1.001)
			{
				best = radius;
				first = Frame.distance * one;
				second = Frame.distance * other;
			}
	if (best < kFreeSharpest)
	{
		fallback.warnings.emplace_back(STR_C("No curve fits between the ends, and a free curve between them would make a loop: click a point or two between them"));
		return fallback;
	}
	fallback.kind = join_kind::bezier;
	segment_data path;
	path.points[segment_data::point::start] = a.position;
	path.points[segment_data::point::end] = b.position;
	path.points[segment_data::point::control1] = glm::dvec3{Frame.start_direction.x, grade, Frame.start_direction.y} * first;
	path.points[segment_data::point::control2] = -glm::dvec3{Frame.end_direction.x, grade, Frame.end_direction.y} * second;
	fallback.pieces = {path};
	spread_rolls(fallback.pieces, a.roll, b.roll);
	fallback.length = Frame.distance;
	return fallback;
}

} // namespace

join_result join(join_request const &Request)
{
	auto const &a{Request.start};
	auto const &b{Request.end};
	auto const chord{plan_of(b.position) - plan_of(a.position)};
	auto const distance{glm::length(chord)};
	if (distance < 0.05 || glm::length(a.direction) < 1e-9 || glm::length(b.direction) < 1e-9)
		return {};
	auto const startdirection{glm::normalize(a.direction)};
	auto const enddirection{glm::normalize(b.direction)};
	join_frame const frame{Request, startdirection, enddirection, chord, distance, glm::radians(Request.kink), std::abs(geometry::signed_angle(startdirection, enddirection)), b.position.y - a.position.y};
	std::vector<join_result> candidates;
	std::vector<join_result> kinked;
	for (auto const &candidate : {straight_join(frame), arc_join(frame), curve_join(frame)})
		if (candidate.has_value())
			(candidate->kink > 0.1 * frame.tolerance ? kinked : candidates).push_back(*candidate);
	candidates.insert(candidates.end(), kinked.begin(), kinked.end());
	if (candidates.empty())
		candidates.push_back(bezier_join(frame));
	auto const count{static_cast<int>(candidates.size())};
	auto chosen{candidates[((Request.variant % count) + count) % count]};
	chosen.variants = count;
	if (chosen.speed <= 0.0)
		chosen.speed = Request.speed;
	return chosen;
}

namespace
{

// elements laid one after another from a point in a direction, put together the way the alignment computes them; the cant along
// them is kept apart, a transition between two canted arcs ramps it from the one to the other
struct element_chain
{
	result shape;
	glm::dvec2 position{0.0};
	glm::dvec2 direction{0.0, 1.0};
	std::vector<std::array<double, 2>> cants; // chainage, cant
};

void chain_push(element_chain &Chain, element Element, double const Cant0, double const Cant1)
{
	Element.chainage = Chain.shape.length;
	Chain.shape.length += Element.length;
	Chain.shape.elements.push_back(Element);
	Chain.cants.push_back({Element.chainage, Cant0});
	Chain.cants.push_back({Chain.shape.length, Cant1});
}

void chain_straight(element_chain &Chain, double const Length)
{
	if (Length < 1e-6)
		return;
	element straight;
	straight.kind = element_kind::straight;
	straight.origin = Chain.position;
	straight.direction = Chain.direction;
	straight.length = Length;
	Chain.position += Chain.direction * Length;
	chain_push(Chain, straight, 0.0, 0.0);
}

void chain_arc(element_chain &Chain, double const Curvature, double const Length, double const Cant)
{
	if (Length < 1e-6)
		return;
	if (std::abs(Curvature) < 1e-9)
	{
		chain_straight(Chain, Length);
		return;
	}
	element arc;
	arc.kind = element_kind::arc;
	arc.turn = Curvature > 0.0 ? 1 : -1;
	arc.radius = 1.0 / std::abs(Curvature);
	arc.length = Length;
	arc.origin = Chain.position + perpendicular(Chain.direction) / Curvature;
	arc.normal = Chain.position - arc.origin;
	arc.direction = Chain.direction;
	auto const angle{arc.turn * Length / arc.radius};
	Chain.position = arc.origin + turned(arc.normal, angle);
	Chain.direction = turned(Chain.direction, angle);
	chain_push(Chain, arc, Cant, Cant);
}

// a curvature going on through 0 turns the curve the other way: it's kept signed, the element turning to the left
void chain_spiral(element_chain &Chain, double const From, double const To, double const Length, double const Cant0, double const Cant1)
{
	if (Length < 1e-6)
		return;
	int const turn{(From * To < 0.0 || From + To >= 0.0) ? 1 : -1};
	element spiral;
	spiral.kind = element_kind::spiral;
	spiral.turn = turn;
	spiral.curvature_start = From * turn;
	spiral.curvature_end = To * turn;
	auto const peak{std::max(std::abs(From), std::abs(To))};
	spiral.radius = peak > 1e-12 ? 1.0 / peak : 0.0;
	spiral.length = Length;
	spiral.origin = Chain.position;
	spiral.direction = Chain.direction;
	spiral.normal = perpendicular(Chain.direction) * static_cast<double>(turn);
	auto const local{spiral_point(spiral.curvature_start, spiral.curvature_end, Length, Length)};
	Chain.position = spiral.origin + spiral.direction * local.x + spiral.normal * local.y;
	Chain.direction = glm::normalize(spiral.direction * std::cos(local.angle) + spiral.normal * std::sin(local.angle));
	chain_push(Chain, spiral, Cant0, Cant1);
}

lay_result chain_pieces(element_chain &Chain, lay_request const &Request)
{
	auto &shape{Chain.shape};
	shape.gauge = Request.norms.gauge;
	shape.start = Request.start.position;
	shape.end = {Chain.position.x, Request.target.y, Chain.position.y};
	shape.profile = {{0.0, Request.start.position.y, 0.0, 0.0}, {shape.length, Request.target.y, 0.0, 0.0}};
	shape.valid = shape.length > 1e-3;
	design style;
	style.norms = Request.norms;
	lay_result result;
	result.length = shape.length;
	auto const count{std::max(minimum_pieces(shape, style), static_cast<std::size_t>(std::ceil(shape.length / std::max(5.0, Request.piece_length) - 1e-9)))};
	result.pieces = pieces(shape, style, count);
	auto const cant_at = [&](double const Chainage) {
		auto const &cants{Chain.cants};
		for (std::size_t i = 0; i + 1 < cants.size(); i += 2)
			if (Chainage <= cants[i + 1][0] + 1e-6)
			{
				auto const span{cants[i + 1][0] - cants[i][0]};
				auto const t{span > 1e-9 ? std::clamp((Chainage - cants[i][0]) / span, 0.0, 1.0) : 1.0};
				return cants[i][1] + (cants[i + 1][1] - cants[i][1]) * t;
			}
		return cants.empty() ? 0.0 : cants.back()[1];
	};
	auto const roll = [&](double const Cant) { return static_cast<float>(glm::degrees(std::asin(std::clamp(Cant / Request.norms.gauge, -1.0, 1.0)))); };
	double chainage{0.0};
	for (auto &piece : result.pieces)
	{
		piece.rolls[0] = roll(cant_at(chainage));
		chainage += geometry::bezier{piece}.plan_length();
		piece.rolls[1] = roll(cant_at(chainage));
	}
	if (false == result.pieces.empty())
		result.pieces.front().rolls[0] = static_cast<float>(Request.start.roll);
	return result;
}

// a transition of the length given from the curvature of the start, as the position and the direction it ends with
struct spiral_end
{
	double x{0.0};
	double y{0.0};
	double angle{0.0};
	int turn{1};

	spiral_end(double const From, double const To, double const Length) : turn{(From * To < 0.0 || From + To >= 0.0) ? 1 : -1}
	{
		auto const local{spiral_point(From * turn, To * turn, Length, Length)};
		x = local.x;
		y = local.y;
		angle = local.angle;
	}
	void apply(glm::dvec2 &Position, glm::dvec2 &Direction) const
	{
		auto const normal{perpendicular(Direction) * static_cast<double>(turn)};
		Position += Direction * x + normal * y;
		Direction = glm::normalize(Direction * std::cos(angle) + normal * std::sin(angle));
	}
};

void arc_end(glm::dvec2 &Position, glm::dvec2 &Direction, double const Curvature, double const Length)
{
	auto const centre{Position + perpendicular(Direction) / Curvature};
	auto const angle{Curvature * Length};
	Position = centre + turned(Position - centre, angle);
	Direction = turned(Direction, angle);
}

// the transitions of the norms cut to the share, the cant of the arc lowered to what they can ramp
struct LayoutPlan
{
	double out{0.0}; // out of the curvature of the end to the straight, before the straight of the layout
	double entry{0.0};
	double exit{0.0};
	double cant{0.0};
	double from{0.0}; // the curvature and the cant the entry starts from
	double fromcant{0.0};
	bool lowered{false};
};

// the layouts of a track laid on from an end, each made with a share of the length of the transitions of the norms
class LayoutMaker
{
  public:
	LayoutMaker(lay_request const &Request, glm::dvec2 const &Start, glm::dvec2 const &Direction, glm::dvec2 const &Target)
	    : request{Request}, norms{Request.norms}, start{Start}, direction{Direction}, target{Target}, lateral{cross(Direction, Target - Start)}, chord{glm::length(Target - Start)}, side{lateral > 0.0 ? 1 : -1},
	      k0{Request.curvature}, c0{norms.gauge * std::sin(glm::radians(Request.start.roll))}
	{
	}
	double cant() const { return c0; }
	// the layout asked for with the longest transitions it can be made with, or the arc through the target where it can't
	std::optional<lay_result> made() const
	{
		using enum lay_kind;
		if (request.kind == straight)
			return longest(&LayoutMaker::straightOn);
		if (request.kind == arc)
			return longest(&LayoutMaker::arcThrough);
		if (auto laid{longest(request.kind == straight_arc ? &LayoutMaker::straightArc : &LayoutMaker::arcStraight)}; laid.has_value())
			return laid;
		return longest(&LayoutMaker::arcThrough);
	}

  private:
	// Made: the layout with a share of the lengths, one of the functions below
	std::optional<lay_result> longest(auto const Made) const
	{
		for (auto const share : {1.0, 0.75, 0.5, 0.35, 0.25})
			if (auto laid{(this->*Made)(share)}; laid.has_value())
				return laid;
		return std::nullopt;
	}
	// the speed the arc allows and its cant; a transition is ramped for the lower speed of its two ends
	double allowed(double const Curvature) const { return std::abs(Curvature) < 1e-9 ? request.speed : std::max(1.0, std::min(request.speed, speed_limit(1.0 / std::abs(Curvature), norms))); }
	double cantOf(double const Curvature) const { return std::abs(Curvature) < 1e-9 ? 0.0 : std::copysign(recommend(allowed(Curvature), 1.0 / std::abs(Curvature), norms).cant, Curvature); }
	double slower(double const From, double const To) const { return std::min(allowed(From), allowed(To)); }
	double between(double const From, double const Fromcant, double const To, double const Tocant) const
	{
		if (std::abs(To - From) <= 0.05 * std::max(std::abs(From), std::abs(To)) && std::abs(Tocant - Fromcant) < 5.0)
			return 0.0;
		return transition_between(slower(From, To), From, Fromcant, To, Tocant, norms);
	}
	// the change of the cant a transition of the length ramps at the speed
	double ramped(double const Length, double const Speed) const { return std::min(Length * 1000.0 / (norms.ramp_factor * Speed), norms.cant_rate * 3.6 * Length / Speed); }

	// none where the cant of the end can't be ramped to one leaning into the arc
	std::optional<LayoutPlan> planned(double const Curvature, bool const Lead, bool const Exit, double const Share) const
	{
		LayoutPlan plan;
		auto const wanted{cantOf(Curvature)};
		if (Lead)
		{
			plan.out = between(k0, c0, 0.0, 0.0) * Share;
			if (std::abs(c0) > ramped(plan.out, slower(k0, 0.0)) + 1e-6)
				return std::nullopt;
		}
		else
		{
			plan.from = k0;
			plan.fromcant = c0;
		}
		plan.entry = between(plan.from, plan.fromcant, Curvature, wanted) * Share;
		plan.exit = Exit ? between(Curvature, wanted, 0.0, 0.0) * Share : 0.0;
		plan.cant = rampedCant(plan, Curvature, wanted, Exit);
		if (plan.cant * Curvature < -1e-9 || outOfReach(plan, Curvature))
			return std::nullopt;
		plan.lowered = std::abs(plan.cant) < std::abs(wanted) - 0.5;
		return plan;
	}
	double rampedCant(LayoutPlan const &Plan, double const Curvature, double const Wanted, bool const Exit) const
	{
		auto cant{Wanted};
		if (Plan.entry > 0.0)
		{
			auto const reach{ramped(Plan.entry, slower(Plan.from, Curvature))};
			cant = std::clamp(cant, Plan.fromcant - reach, Plan.fromcant + reach);
		}
		else
			cant = Plan.fromcant;
		if (Exit)
		{
			auto const reach{Plan.exit > 0.0 ? ramped(Plan.exit, allowed(Curvature)) : 0.0};
			cant = std::clamp(cant, -reach, reach);
		}
		return cant;
	}
	// the cant of the arc further from the one the entry starts from than the entry can ramp
	bool outOfReach(LayoutPlan const &Plan, double const Curvature) const
	{
		if (Plan.entry > 0.0)
			return std::abs(Plan.cant - Plan.fromcant) > ramped(Plan.entry, slower(Plan.from, Curvature)) + 1e-6;
		return Plan.entry <= 0.0 && std::abs(Plan.cant - Plan.fromcant) > 1e-6;
	}
	element_chain begin() const
	{
		element_chain chain;
		chain.position = start;
		chain.direction = direction;
		return chain;
	}
	lay_result finished(element_chain &Chain, double const Curvature, LayoutPlan const &Plan, double const Share) const
	{
		auto result{chain_pieces(Chain, request)};
		result.radius = std::abs(Curvature) > 1e-9 ? 1.0 / std::abs(Curvature) : 0.0;
		result.cant = std::abs(Plan.cant);
		result.entry = Plan.out > 0.0 ? Plan.out : Plan.entry;
		result.exit = Plan.out > 0.0 ? Plan.entry : Plan.exit;
		result.from_radius = std::abs(k0) > 1e-9 ? 1.0 / std::abs(k0) : 0.0;
		result.compound = k0 * Curvature > 0.0 && Plan.out <= 0.0 && Plan.entry > 0.0;
		if (Share < 1.0)
			result.note = format(STR_C("The transition curves are cut to %.0f%% of what the norms ask for, there's no more room"), Share * 100.0);
		if (Plan.lowered)
			result.note += (result.note.empty() ? "" : "\n") + format(STR_C("The cant is lowered to %.0f mm, what the transition curves ramp"), std::abs(Plan.cant));
		if (result.pieces.empty())
			result.note = refusal(result.length, request.piece_length);
		return result;
	}

	// the curvature of the arc which runs through the target after the entry of the plan; none where no arc does
	std::optional<double> curvatureThrough(LayoutPlan const &Plan) const
	{
		// over the curvatures turning to the target, from flat to sharp, it goes from inside of the circle of the arc to outside
		auto const outside = [this, &Plan](double const Curvature) {
			auto position{start};
			auto heading{direction};
			spiral_end{k0, Curvature, Plan.entry}.apply(position, heading);
			return glm::distance(target, position + perpendicular(heading) / Curvature) - 1.0 / std::abs(Curvature);
		};
		auto low{std::log(1e-6)};
		auto high{std::log(0.1)};
		if (outside(side * std::exp(low)) >= 0.0 || outside(side * std::exp(high)) <= 0.0)
			return std::nullopt;
		for (int i = 0; i < 60; ++i)
		{
			auto const middle{(low + high) * 0.5};
			(outside(side * std::exp(middle)) < 0.0 ? low : high) = middle;
		}
		return side * std::exp((low + high) * 0.5);
	}
	std::optional<lay_result> arcThrough(double const Share) const
	{
		auto const reference{2.0 * lateral / (chord * chord)};
		auto curvature{reference};
		std::optional<LayoutPlan> plan;
		// the transition and the cant follow the curvature found, which moves with them
		for (int pass = 0; pass < 4; ++pass)
		{
			plan = planned(curvature, false, false, Share);
			if (false == plan.has_value())
				return std::nullopt;
			auto const through{curvatureThrough(*plan)};
			if (false == through.has_value())
				return std::nullopt;
			curvature = *through;
		}
		// a transition too long for the way to the target squeezes the arc after it, a shorter one is tried then
		if (std::abs(curvature) > 1.3 * std::abs(reference) + 1e-5)
			return std::nullopt;
		auto chain{begin()};
		chain_spiral(chain, k0, curvature, plan->entry, c0, plan->cant);
		auto const centre{chain.position + perpendicular(chain.direction) / curvature};
		auto angle{geometry::signed_angle(chain.position - centre, target - centre) * side};
		// a target beside the end or behind it: the arc goes round by more than a half circle
		constexpr double kBeside{0.2};
		auto const round{glm::dot(direction, target - start) < kBeside * glm::distance(target, start)};
		if (round && angle < kWidestArc - 2.0 * kPi)
			angle += 2.0 * kPi;
		if (angle <= 1e-4 || angle > (round ? kWidestArc : kPi))
			return std::nullopt;
		chain_arc(chain, curvature, angle / std::abs(curvature), plan->cant);
		return finished(chain, curvature, *plan, Share);
	}

	std::optional<lay_result> arcStraight(double const Share) const
	{
		auto const curvature{side / std::max(1.0, request.radius)};
		auto const plan{planned(curvature, false, true, Share)};
		if (false == plan.has_value())
			return std::nullopt;
		auto position{start};
		auto heading{direction};
		spiral_end{k0, curvature, plan->entry}.apply(position, heading);
		spiral_end const out{curvature, 0.0, plan->exit};
		// the arc grows until the straight after the transition out of it runs through the target
		auto const miss = [this, &position, &heading, &curvature, &out](double const Arc) {
			auto at{position};
			auto towards{heading};
			arc_end(at, towards, curvature, Arc);
			out.apply(at, towards);
			return std::array<double, 2>{cross(towards, target - at) * side, glm::dot(towards, target - at)};
		};
		if (miss(0.0)[0] <= 0.0)
			return std::nullopt;
		auto const radius{1.0 / std::abs(curvature)};
		auto const step{std::max(0.5, radius * glm::radians(2.0))};
		double low{0.0};
		double high{-1.0};
		int k{1};
		while (k * step < 2.0 * kPi * radius && high < 0.0)
		{
			auto const arc{k * step};
			(miss(arc)[0] <= 0.0 ? high : low) = arc;
			++k;
		}
		if (high < 0.0)
			return std::nullopt;
		for (int i = 0; i < 60; ++i)
		{
			auto const middle{(low + high) * 0.5};
			(miss(middle)[0] > 0.0 ? low : high) = middle;
		}
		auto const arc{(low + high) * 0.5};
		auto const straight{miss(arc)[1]};
		if (straight < 0.0)
			return std::nullopt;
		auto chain{begin()};
		chain_spiral(chain, k0, curvature, plan->entry, c0, plan->cant);
		chain_arc(chain, curvature, arc, plan->cant);
		chain_spiral(chain, curvature, 0.0, plan->exit, plan->cant, 0.0);
		chain_straight(chain, straight);
		return finished(chain, curvature, *plan, Share);
	}

	std::optional<lay_result> straightArc(double const Share) const
	{
		auto const curvature{side / std::max(1.0, request.radius)};
		auto const plan{planned(curvature, true, false, Share)};
		if (false == plan.has_value())
			return std::nullopt;
		auto lead{begin()};
		chain_spiral(lead, k0, 0.0, plan->out, c0, 0.0);
		spiral_end const into{0.0, curvature, plan->entry};
		// the end of the arc with no straight before it; the straight moves it along the lead, the arc sideways
		auto const end = [&lead, &into, &curvature](double const Arc) {
			auto at{lead.position};
			auto towards{lead.direction};
			into.apply(at, towards);
			arc_end(at, towards, curvature, Arc);
			return at;
		};
		auto const miss = [this, &lead, &end](double const Arc) { return cross(lead.direction, target - end(Arc)) * side; };
		auto const most{kPi / std::abs(curvature)};
		if (miss(0.0) <= 0.0 || miss(most) > 0.0)
			return std::nullopt;
		double low{0.0};
		double high{most};
		for (int i = 0; i < 60; ++i)
		{
			auto const middle{(low + high) * 0.5};
			(miss(middle) > 0.0 ? low : high) = middle;
		}
		auto const arc{(low + high) * 0.5};
		auto const straight{glm::dot(lead.direction, target - end(arc))};
		if (straight < 0.5)
			return std::nullopt;
		auto chain{lead};
		chain_straight(chain, straight);
		chain_spiral(chain, 0.0, curvature, plan->entry, 0.0, plan->cant);
		chain_arc(chain, curvature, arc, plan->cant);
		return finished(chain, curvature, *plan, Share);
	}

	std::optional<lay_result> straightOn(double const Share) const
	{
		auto const plan{planned(0.0, true, false, Share)};
		if (false == plan.has_value())
			return std::nullopt;
		auto chain{begin()};
		chain_spiral(chain, k0, 0.0, plan->out, c0, 0.0);
		auto const along{glm::dot(chain.direction, target - chain.position)};
		if (along < 0.5)
			return std::nullopt;
		chain_straight(chain, along);
		return finished(chain, 0.0, *plan, Share);
	}

	lay_request const &request;
	limits const &norms;
	glm::dvec2 start;
	glm::dvec2 direction;
	glm::dvec2 target;
	double lateral;
	double chord;
	int side;
	double k0; // the curvature and the cant of the end
	double c0;
};

} // namespace

std::optional<lay_result> lay_on(lay_request const &Request)
{
	if (glm::length(Request.start.direction) < 1e-9)
		return std::nullopt;
	glm::dvec2 const start{Request.start.position.x, Request.start.position.z};
	auto const direction{glm::normalize(Request.start.direction)};
	glm::dvec2 const target{Request.target.x, Request.target.z};
	auto const offset{target - start};
	auto const chord{glm::length(offset)};
	// a target beside the end or behind it is reached by an arc, not by a straight; straight back there's nothing to lay
	if (chord < 0.5 || (glm::dot(offset, direction) <= 0.0 && (Request.kind == lay_kind::straight || std::abs(cross(direction, offset)) < std::sin(0.5 * (2.0 * kPi - kWidestArc)) * chord)))
		return std::nullopt;
	LayoutMaker const maker{Request, start, direction, target};
	auto const cant{maker.cant()};
	if (std::abs(Request.curvature) < 1e-9 && std::abs(cant) < 5.0 && (Request.kind == lay_kind::straight || (Request.kind == lay_kind::arc && std::abs(cross(direction, offset)) < 0.005 * chord + 0.05)))
		return std::nullopt;
	if (auto const laid{maker.made()}; laid.has_value())
		return laid;
	lay_result refused;
	refused.note = std::abs(cant) >= 5.0 ? format(STR_C("No room to ramp the cant of %.0f mm the track ends with, the track is laid without transition curves"), std::abs(cant))
	                                     : std::string{STR_C("No room for the transition curves of the norms, the track is laid without them")};
	return refused;
}

void recommend_between(vertex &Vertex, double const Speed, limits const &Limits)
{
	if (false == Vertex.compound || Vertex.arcs.empty())
		return;
	auto sharpest{std::max(1.0, Vertex.radius)};
	for (auto const &arc : Vertex.arcs)
		sharpest = std::min(sharpest, std::max(1.0, arc.radius));
	auto const speed{std::max(1.0, std::min(Speed, speed_limit(sharpest, Limits)))};
	auto const cants{compound_cants(Vertex)};
	auto previous{std::max(1.0, Vertex.radius)};
	for (std::size_t i = 0; i < Vertex.arcs.size(); ++i)
	{
		auto &arc{Vertex.arcs[i]};
		auto const radius{std::max(1.0, arc.radius)};
		arc.transition = transition_between(speed, 1.0 / previous, cants[i], 1.0 / radius, cants[i + 1], Limits);
		previous = radius;
	}
}

void norm_transitions(vertex &Vertex, double const Speed, limits const &Limits)
{
	if (Vertex.spirals)
		return;
	if (false == Vertex.compound || Vertex.arcs.empty())
	{
		Vertex.transition_out = transition_length(std::max(1.0, Speed), std::max(1.0, Vertex.radius), std::max(0.0, Vertex.cant), Limits);
		Vertex.transition_in = Vertex.transition_out;
		return;
	}
	// at the speed the sharpest arc allows, as the warnings of compute check them
	auto sharpest{std::max(1.0, Vertex.radius)};
	for (auto const &arc : Vertex.arcs)
		sharpest = std::min(sharpest, std::max(1.0, arc.radius));
	auto const allowed{std::max(1.0, std::min(Speed, speed_limit(sharpest, Limits)))};
	auto const cants{compound_cants(Vertex)};
	Vertex.transition_in = transition_length(allowed, std::max(1.0, Vertex.radius), cants.front(), Limits);
	Vertex.transition_out = transition_length(allowed, std::max(1.0, Vertex.arcs.back().radius), cants.back(), Limits);
	recommend_between(Vertex, Speed, Limits);
}

bool tangent_intersection(design const &Design, glm::dvec2 &Point)
{
	auto const start{plan_of(Design.start)};
	auto const offset{plan_of(Design.end) - start};
	auto const startdirection{glm::normalize(Design.start_direction)};
	auto const enddirection{glm::normalize(Design.end_direction)};
	auto const determinant{cross(startdirection, enddirection)};
	if (std::abs(determinant) < 1e-9)
		return false;
	auto const t{cross(offset, enddirection) / determinant};
	if (auto const u{cross(startdirection, offset) / determinant}; t <= 0.0 || u <= 0.0)
		return false;
	Point = start + startdirection * t;
	return true;
}

bool spiral_tangents(transition_shape const Shape, double const TurnIn, double const TurnOut, double &TangentIn, double &TangentOut)
{
	auto const length = [&](double const Turn) { return Shape == transition_shape::clothoid ? 2.0 * Turn : 2.0 * std::tan(Turn); };
	if (TurnIn <= 0.0 || TurnOut <= 0.0 || TurnIn >= 0.5 * kPi || TurnOut >= 0.5 * kPi)
		return false;
	auto const in{transition_point(Shape, length(TurnIn), 1.0, 1.0)};
	auto const out{transition_point(Shape, length(TurnOut), 1.0, 1.0)};
	auto const deflection{in.angle + out.angle};
	if (deflection >= kPi - 1e-3)
		return false;
	glm::dvec2 const direction{std::cos(deflection), std::sin(deflection)};
	glm::dvec2 const normal{-direction.y, direction.x};
	auto const end{glm::dvec2{in.x, in.y} + direction * out.x - normal * out.y};
	TangentOut = end.y / std::sin(deflection);
	TangentIn = end.x - TangentOut * std::cos(deflection);
	return TangentIn > 0.0 && TangentOut > 0.0;
}

bool collinear(design const &Design)
{
	auto const offset{plan_of(Design.end) - plan_of(Design.start)};
	auto const startdirection{glm::normalize(Design.start_direction)};
	auto const enddirection{glm::normalize(Design.end_direction)};
	return std::abs(cross(startdirection, offset)) <= 0.01 && glm::dot(startdirection, enddirection) >= std::cos(1e-4) && glm::dot(startdirection, offset) > 0.0;
}

double elevation(result const &Result, double const Chainage)
{
	auto const &profile{Result.profile};
	if (profile.size() < 2)
		return 0.0;
	auto const s{std::clamp(Chainage, 0.0, Result.length)};
	std::size_t segment{0};
	while (segment + 2 < profile.size() && s > profile[segment + 1].chainage)
		++segment;
	auto const &from{profile[segment]};
	auto const &to{profile[segment + 1]};
	double height{from.elevation + (to.elevation - from.elevation) * (s - from.chainage) / (to.chainage - from.chainage)};
	for (std::size_t i = 1; i + 1 < profile.size(); ++i)
	{
		auto const &point{profile[i]};
		auto const distance{std::abs(s - point.chainage)};
		if (point.tangent <= 0.0 || distance >= point.tangent)
			continue;
		auto const gradebefore{(point.elevation - profile[i - 1].elevation) / (point.chainage - profile[i - 1].chainage)};
		auto const gradeafter{(profile[i + 1].elevation - point.elevation) / (profile[i + 1].chainage - point.chainage)};
		auto const offset{(point.tangent - distance) * (point.tangent - distance) / (2.0 * point.radius)};
		height += gradeafter > gradebefore ? offset : -offset;
	}
	return height;
}

double grade(result const &Result, double const Chainage)
{
	auto const &profile{Result.profile};
	if (profile.size() < 2)
		return 0.0;
	auto const s{std::clamp(Chainage, 0.0, Result.length)};
	std::size_t segment{0};
	while (segment + 2 < profile.size() && s > profile[segment + 1].chainage)
		++segment;
	auto const &from{profile[segment]};
	auto const &to{profile[segment + 1]};
	double slope{(to.elevation - from.elevation) / (to.chainage - from.chainage)};
	for (std::size_t i = 1; i + 1 < profile.size(); ++i)
	{
		auto const &point{profile[i]};
		auto const distance{s - point.chainage};
		if (point.tangent <= 0.0 || std::abs(distance) >= point.tangent)
			continue;
		auto const gradebefore{(point.elevation - profile[i - 1].elevation) / (point.chainage - profile[i - 1].chainage)};
		auto const gradeafter{(profile[i + 1].elevation - point.elevation) / (profile[i + 1].chainage - point.chainage)};
		auto const change{(point.tangent - std::abs(distance)) / point.radius * (distance < 0.0 ? 1.0 : -1.0)};
		slope += gradeafter > gradebefore ? change : -change;
	}
	return slope;
}

station evaluate(result const &Result, double const Chainage)
{
	station result;
	if (Result.elements.empty())
		return result;
	auto const s{std::clamp(Chainage, 0.0, Result.length)};
	auto const &e{element_at(Result, s)};
	auto const distance{std::clamp(s - e.chainage, 0.0, e.length)};
	glm::dvec2 position;
	glm::dvec2 direction;
	element_point(e, Result.shape, distance, position, direction);
	result.position = {position.x, elevation(Result, s), position.y};
	result.direction = glm::normalize(glm::dvec3{direction.x, grade(Result, s), direction.y});
	// a cant ramp of its own may lie on the straight before the curve, its cant turned the way the curve turns
	auto const cant{signed_cant(Result, e, distance, false)};
	result.cant = std::abs(cant);
	result.turn = e.turn != 0 ? e.turn : static_cast<int>(cant > 0.0) - static_cast<int>(cant < 0.0);
	return result;
}

namespace
{

// the plan from From to To in chords short enough to keep to the curves, the directions of its ends carried on far, so that a point
// past them is measured across the track
struct plan_line
{
	std::vector<glm::dvec2> points;
	std::vector<double> chainages;
};

plan_line sample_plan(result const &Result, double const From, double const To, double const Step)
{
	constexpr double kFar{5000.0};
	plan_line line;
	if (Result.elements.empty())
		return line;
	auto const from{std::clamp(From, 0.0, Result.length)};
	auto const to{std::clamp(To, from, Result.length)};
	auto const push = [&](glm::dvec2 const &Position, double const Chainage) {
		line.points.push_back(Position);
		line.chainages.push_back(Chainage);
	};
	for (auto const &e : Result.elements)
	{
		auto const low{std::max(from, e.chainage)};
		auto const high{std::min(to, e.chainage + e.length)};
		if (high < low)
			continue;
		auto const count{std::max(1, static_cast<int>(std::ceil((high - low) / Step)))};
		auto const at = [&](int const Index) { return low + (high - low) * Index / count; };
		if (e.kind != element_kind::spiral)
		{
			glm::dvec2 position;
			glm::dvec2 direction;
			for (int i = 0; i <= count; ++i)
			{
				element_point(e, Result.shape, at(i) - e.chainage, position, direction);
				push(position, at(i));
			}
			continue;
		}
		// spiral_point integrates from the start of the element for every point, here it goes on from the previous one
		auto const heading = [&](double const S) { return e.curvature_start * S + (e.curvature_end - e.curvature_start) * S * S / (2.0 * std::max(e.length, 1e-9)); };
		double x{0.0};
		double y{0.0};
		double s{0.0};
		auto const advance = [&](double const Distance) {
			auto const pieces{std::max(1, static_cast<int>(std::ceil((Distance - s) / 2.0)))};
			auto const h{(Distance - s) / pieces};
			for (int i = 0; i < pieces; ++i)
			{
				auto const a{heading(s + h * i)};
				auto const m{heading(s + h * (i + 0.5))};
				auto const b{heading(s + h * (i + 1))};
				x += h / 6.0 * (std::cos(a) + 4.0 * std::cos(m) + std::cos(b));
				y += h / 6.0 * (std::sin(a) + 4.0 * std::sin(m) + std::sin(b));
			}
			s = Distance;
		};
		for (int i = 0; i <= count; ++i)
		{
			advance(at(i) - e.chainage);
			push(e.origin + e.direction * x + e.normal * y, at(i));
		}
	}
	if (line.points.size() < 2)
		return line;
	auto const away = [](glm::dvec2 const &End, glm::dvec2 const &Inner) {
		auto const offset{End - Inner};
		return glm::length(offset) > 1e-9 ? offset / glm::length(offset) : glm::dvec2{0.0};
	};
	std::size_t first{1};
	while (first + 1 < line.points.size() && glm::distance(line.points[first], line.points.front()) < 1e-6)
		++first;
	auto last{line.points.size() - 2};
	while (last > 0 && glm::distance(line.points[last], line.points.back()) < 1e-6)
		--last;
	auto const before{away(line.points.front(), line.points[first])};
	auto const after{away(line.points.back(), line.points[last])};
	line.points.insert(line.points.begin(), line.points.front() + before * kFar);
	line.chainages.insert(line.chainages.begin(), line.chainages.front() - kFar);
	push(line.points.back() + after * kFar, line.chainages.back() + kFar);
	return line;
}

plan_projection project_on(plan_line const &Line, glm::dvec2 const &Point)
{
	plan_projection best;
	auto nearest{std::numeric_limits<double>::max()};
	for (std::size_t i = 0; i + 1 < Line.points.size(); ++i)
	{
		auto const segment{Line.points[i + 1] - Line.points[i]};
		auto const length2{glm::dot(segment, segment)};
		if (length2 < 1e-18)
			continue;
		auto const t{std::clamp(glm::dot(Point - Line.points[i], segment) / length2, 0.0, 1.0)};
		auto const offset{Point - (Line.points[i] + segment * t)};
		auto const distance2{glm::dot(offset, offset)};
		if (distance2 >= nearest)
			continue;
		nearest = distance2;
		best.chainage = Line.chainages[i] + (Line.chainages[i + 1] - Line.chainages[i]) * t;
		best.offset = std::copysign(std::sqrt(distance2), cross(segment, offset));
	}
	return best;
}

double squares(std::vector<double> const &Values)
{
	double sum{0.0};
	for (auto const value : Values)
		sum += value * value;
	return sum;
}

using residuals_of = std::function<bool(std::vector<double> const &, std::vector<double> &)>;

// the least sum of the squares of the residuals sought from the parameters given
class LeastSquares
{
  public:
	LeastSquares(std::vector<double> &Parameters, residuals_of const &Residuals) : parameters{Parameters}, residualsAt{Residuals}, n{Parameters.size()} {}

	double cost()
	{
		if (false == residualsAt(parameters, residuals))
			return std::numeric_limits<double>::max();
		lowest = squares(residuals);
		m = residuals.size();
		for (int iteration = 0; iteration < 40 && lowest > 1e-12; ++iteration)
			if (false == improved())
				break;
		return lowest;
	}

  private:
	// a step to a lower sum, damped until there's one; false where there's none or where it hardly lowers it
	bool improved()
	{
		linearise();
		for (int attempt = 0; attempt < 12; ++attempt)
		{
			auto candidate{parameters};
			auto const step{dampedStep()};
			for (std::size_t j = 0; j < n; ++j)
				candidate[j] += step[j];
			if (residualsAt(candidate, trial) && trial.size() == m && squares(trial) < lowest)
			{
				auto const lower{squares(trial)};
				auto const settled{lowest - lower < 1e-6 * lowest};
				parameters = candidate;
				residuals = trial;
				lowest = lower;
				damping = std::max(1e-9, damping * 0.3);
				return false == settled;
			}
			damping *= 8.0;
		}
		return false;
	}
	bool measured(std::vector<double> const &Parameters) { return residualsAt(Parameters, trial) && trial.size() == m; }
	// how the residuals change with the parameter; nought where they fail on both sides of it
	std::vector<double> derivatives(std::size_t const J)
	{
		constexpr double kDifference{1e-4};
		std::vector result(m, 0.0);
		auto moved{parameters};
		moved[J] += kDifference;
		auto sign{1.0};
		if (false == measured(moved))
		{
			moved[J] = parameters[J] - kDifference;
			sign = -1.0;
			if (false == measured(moved))
				return result;
		}
		for (std::size_t i = 0; i < m; ++i)
			result[i] = sign * (trial[i] - residuals[i]) / kDifference;
		return result;
	}
	void linearise()
	{
		std::vector<std::vector<double>> jacobian;
		for (std::size_t j = 0; j < n; ++j)
			jacobian.push_back(derivatives(j));
		normal.assign(n * n, 0.0);
		gradient.assign(n, 0.0);
		for (std::size_t j = 0; j < n; ++j)
		{
			for (std::size_t i = 0; i < m; ++i)
				gradient[j] += jacobian[j][i] * residuals[i];
			for (std::size_t k = 0; k < n; ++k)
				for (std::size_t i = 0; i < m; ++i)
					normal[j * n + k] += jacobian[j][i] * jacobian[k][i];
		}
	}
	std::vector<double> dampedStep() const
	{
		auto system{normal};
		std::vector<double> step(n);
		for (std::size_t j = 0; j < n; ++j)
		{
			system[j * n + j] += damping * std::max(normal[j * n + j], 1e-9);
			step[j] = -gradient[j];
		}
		for (std::size_t c = 0; c < n; ++c)
			if (false == eliminated(system, step, c))
				break;
		for (std::size_t c = n; c-- > 0;)
		{
			for (std::size_t k = c + 1; k < n; ++k)
				step[c] -= system[c * n + k] * step[k];
			step[c] = std::abs(system[c * n + c]) > 1e-300 ? step[c] / system[c * n + c] : 0.0;
		}
		return step;
	}
	// the column cleared below the diagonal, the row with the largest number in it brought there; false where there's none but nought
	bool eliminated(std::vector<double> &System, std::vector<double> &Step, std::size_t const C) const
	{
		auto pivot{C};
		for (std::size_t r = C + 1; r < n; ++r)
			if (std::abs(System[r * n + C]) > std::abs(System[pivot * n + C]))
				pivot = r;
		if (std::abs(System[pivot * n + C]) < 1e-300)
			return false;
		for (std::size_t k = 0; k < n; ++k)
			std::swap(System[C * n + k], System[pivot * n + k]);
		std::swap(Step[C], Step[pivot]);
		for (std::size_t r = C + 1; r < n; ++r)
		{
			auto const factor{System[r * n + C] / System[C * n + C]};
			for (std::size_t k = C; k < n; ++k)
				System[r * n + k] -= factor * System[C * n + k];
			Step[r] -= factor * Step[C];
		}
		return true;
	}

	std::vector<double> &parameters;
	residuals_of const &residualsAt;
	std::size_t n; // of the parameters and of the residuals
	std::size_t m{0};
	double lowest{0.0};
	double damping{1e-3};
	std::vector<double> residuals;
	std::vector<double> trial;
	std::vector<double> normal;
	std::vector<double> gradient;
};

// Levenberg-Marquardt: the parameters of the least sum of the squares of the residuals; a step to where Residuals fails isn't taken
double least_squares(std::vector<double> &Parameters, residuals_of const &Residuals)
{
	return LeastSquares{Parameters, Residuals}.cost();
}

bool compound_residuals(design const &Trial, std::vector<glm::dvec2> const &Points, std::vector<double> &Residuals);

constexpr double kTraceRadiusMin{15.0};
constexpr double kTraceRadiusMax{50000.0};
constexpr double kTraceRobust{0.25};
// m, how far the points clicked along a curve should be from the curve laid through them: a shape keeping to them no closer is
// given more radii
constexpr double kPointsWithin{0.3};
// m, how far they may be from it, clicked by hand far out: a row of bends making a curve no closer is cut in parts
constexpr double kPointsLoose{1.0};
// m, the shortest arc of a compound curve fitted through points: a shorter one is a kink the points made, no arc
constexpr double kShortestArc{10.0};

// the parameters: the logarithms of the radii, then the weights of the shares of all but the first radius, as logarithms too.
// Between: the transitions between the arcs those of the norms, else the ones of the base
vertex traced_shape(design const &Design, vertex const &Base, std::vector<double> const &Parameters, int const Radii, bool const Between = true)
{
	auto shape{Base};
	auto const radius = [&](int const Index) { return std::exp(std::clamp(Parameters[Index], std::log(kTraceRadiusMin), std::log(kTraceRadiusMax))); };
	shape.radius = radius(0);
	shape.share = 1.0;
	if (Radii == 1)
	{
		shape.compound = false;
		return shape;
	}
	std::vector weights{1.0};
	for (int i = 1; i < Radii; ++i)
		weights.push_back(std::exp(std::clamp(Parameters[Radii + i - 1], -5.0, 5.0)));
	double total{0.0};
	for (auto const weight : weights)
		total += weight;
	shape.compound = true;
	shape.share = weights[0] / total;
	shape.arcs.clear();
	for (int i = 1; i < Radii; ++i)
	{
		compound_arc arc;
		arc.radius = radius(i);
		arc.transition = i - 1 < static_cast<int>(Base.arcs.size()) ? Base.arcs[i - 1].transition : 0.0;
		arc.cant = i - 1 < static_cast<int>(Base.arcs.size()) ? Base.arcs[i - 1].cant : -1.0;
		arc.share = weights[i] / total;
		shape.arcs.push_back(arc);
	}
	if (Between && Design.norms.checked)
		recommend_between(shape, Design.speed, Design.norms);
	return shape;
}

// the departures of the points from the curve of the vertex as the design tried has it
bool trialResiduals(design const &Trial, std::size_t const Vertex, std::vector<glm::dvec2> const &Points, std::vector<double> &Residuals)
{
	auto const result{compute(Trial)};
	if (false == result.valid)
		return false;
	auto from{std::numeric_limits<double>::max()};
	auto to{std::numeric_limits<double>::lowest()};
	for (auto const &e : result.elements)
	{
		if (e.vertex != static_cast<int>(Vertex))
			continue;
		from = std::min(from, e.chainage);
		to = std::max(to, e.chainage + e.length);
	}
	if (from > to)
		return false;
	auto const line{sample_plan(result, from - 1.0, to + 1.0, std::clamp((to - from) / 300.0, 0.25, 2.0))};
	Residuals.clear();
	for (auto const &point : Points)
	{
		// a point clicked by mistake far off pulls the curve less than the square of its departure would
		auto const offset{project_on(line, point).offset};
		auto const departure{std::abs(offset)};
		Residuals.push_back(departure <= kTraceRobust ? offset : std::copysign(std::sqrt(2.0 * kTraceRobust * departure - kTraceRobust * kTraceRobust), offset));
	}
	return true;
}

// the departures of the points from the curve of the vertex shaped by the parameters, as traced_shape takes them
residuals_of trace_residuals(design const &Design, std::size_t const Vertex, std::vector<glm::dvec2> const &Points, int const Count, bool const Between)
{
	return [&Design, &Points, Vertex, Count, Between](std::vector<double> const &Parameters, std::vector<double> &Residuals) {
		auto trial{Design};
		trial.norms.checked = false;
		trial.vertices[Vertex] = traced_shape(Design, Design.vertices[Vertex], Parameters, Count, Between);
		// a compound curve alone made straight away
		if (Count >= 2 && trial.vertices.size() == 1)
			return compound_residuals(trial, Points, Residuals);
		return trialResiduals(trial, Vertex, Points, Residuals);
	};
}

// the curve of the vertex given the shape, and how far the points are from it
trace_fit trace_of(design const &Design, std::size_t const Vertex, vertex const &Shape, std::vector<glm::dvec2> const &Points)
{
	trace_fit fit;
	auto trial{Design};
	trial.vertices[Vertex] = Shape;
	auto const result{compute(trial)};
	if (false == result.valid)
		return fit;
	fit.valid = true;
	fit.fitted = Shape;
	double sum{0.0};
	for (auto const &projection : project(result, Points))
	{
		sum += projection.offset * projection.offset;
		fit.worst = std::max(fit.worst, std::abs(projection.offset));
	}
	fit.rms = std::sqrt(sum / static_cast<double>(Points.size()));
	return fit;
}

} // namespace

std::vector<plan_projection> project(result const &Result, std::vector<glm::dvec2> const &Points)
{
	std::vector<plan_projection> projections;
	if (Result.elements.empty())
		return projections;
	auto const line{sample_plan(Result, 0.0, Result.length, std::max(0.5, Result.length / 4000.0))};
	for (auto const &point : Points)
		projections.push_back(project_on(line, point));
	return projections;
}

namespace
{

// the parameters of the radii which follow the points best, and what is left of the departures
struct FittedRadii
{
	std::vector<double> parameters;
	double cost{std::numeric_limits<double>::max()};

	double rms(std::size_t const Points) const { return std::sqrt(cost / static_cast<double>(Points)); }
};

double costOf(function_ref<bool(std::vector<double> const &, std::vector<double> &)> const Residuals, std::vector<double> const &Parameters)
{
	std::vector<double> values;
	return Residuals(Parameters, values) ? squares(values) : std::numeric_limits<double>::max();
}

// the best of the fits started from each of the parameters
FittedRadii bestFrom(std::vector<std::vector<double>> const &Starts, residuals_of const &Residuals)
{
	FittedRadii best;
	for (auto parameters : Starts)
		if (auto const cost{least_squares(parameters, Residuals)}; cost < best.cost)
			best = {parameters, cost};
	return best;
}

// the golden section between A and B
double goldenSection(residuals_of const &Residuals, double A, double B)
{
	constexpr double kGolden{0.6180339887498949};
	auto c{B - (B - A) * kGolden};
	auto d{A + (B - A) * kGolden};
	auto fc{costOf(Residuals, {c})};
	auto fd{costOf(Residuals, {d})};
	for (int i = 0; i < 50; ++i)
	{
		if (fc < fd)
		{
			B = d;
			d = c;
			fd = fc;
			c = B - (B - A) * kGolden;
			fc = costOf(Residuals, {c});
		}
		else
		{
			A = c;
			c = d;
			fc = fd;
			d = A + (B - A) * kGolden;
			fd = costOf(Residuals, {d});
		}
	}
	return (A + B) * 0.5;
}

// one radius: a scan over the whole range from the one given, then the golden section around the best of it
FittedRadii oneRadius(residuals_of const &Residuals, double const Radius)
{
	auto const low{std::log(kTraceRadiusMin)};
	auto const high{std::log(kTraceRadiusMax)};
	constexpr int kScan{60};
	auto const spacing{(high - low) / kScan};
	auto best{std::log(std::max(kTraceRadiusMin, Radius))};
	auto lowest{costOf(Residuals, {best})};
	for (int i = 0; i <= kScan; ++i)
		if (auto const cost{costOf(Residuals, {low + spacing * i})}; cost < lowest)
		{
			lowest = cost;
			best = low + spacing * i;
		}
	if (auto const alone{lowest < std::numeric_limits<double>::max()}; false == alone)
		return {{best}, lowest};
	if (auto const middle{goldenSection(Residuals, best - spacing, best + spacing)}; costOf(Residuals, {middle}) < lowest)
		best = middle;
	return {{best}, costOf(Residuals, {best})};
}

// two radii from the one found, a sharper and a flatter either way round. Going: the curve goes on from another one, radii far apart too
FittedRadii twoRadii(residuals_of const &Residuals, double const One, bool const Going)
{
	std::vector shifts{std::log(1.3)};
	if (Going)
		shifts.insert(shifts.end(), {std::log(3.0), std::log(8.0)});
	std::vector<std::vector<double>> starts;
	for (auto const apart : shifts)
		for (auto const fraction : {0.3, 0.5, 0.7})
			for (auto const sign : {-1.0, 1.0})
				starts.push_back({One + sign * apart, One - sign * apart, std::log((1.0 - fraction) / fraction)});
	return bestFrom(starts, Residuals);
}

// three radii from the one found and from the two
FittedRadii threeRadii(residuals_of const &Residuals, double const One, std::vector<double> const &Two)
{
	auto const shift{std::log(1.3)};
	std::vector<std::vector<double>> starts;
	for (auto const sign : {-1.0, 1.0})
		starts.push_back({One + sign * shift, One - sign * shift, One + sign * shift, 0.0, 0.0});
	if (false == Two.empty())
	{
		auto const second{std::exp(Two[2])};
		starts.push_back({Two[0], Two[0], Two[1], 0.0, std::log(2.0 * second)});
		starts.push_back({Two[0], Two[1], Two[1], std::log(0.5 * second), std::log(0.5 * second)});
	}
	return bestFrom(starts, Residuals);
}

} // namespace

trace_fit fit_trace(design const &Design, std::size_t const Vertex, std::vector<glm::dvec2> const &Points, int const Radii)
{
	if (Vertex >= Design.vertices.size() || Points.empty())
		return {};
	auto const &base{Design.vertices[Vertex]};
	std::array<FittedRadii, 4> fits;
	fits[1] = oneRadius(trace_residuals(Design, Vertex, Points, 1, true), base.radius);
	// two points for each radius; a curve going on from the one of the adjoining track has its start, its curvature there given too, and
	// where one radius doesn't reach the end from there two are tried: a sharper one after the one it goes on from
	auto const going{Design.start_curved || Design.end_curved};
	auto const alone{fits[1].cost < std::numeric_limits<double>::max()};
	auto const most{std::clamp(Radii > 0 ? Radii : 3, 1, std::max(going && false == alone ? 2 : 1, static_cast<int>(Points.size()) / 2))};
	if (false == alone && most < 2)
		return {};

	auto const one{fits[1].parameters.front()};
	// the next radius has to halve the departure about, a curve which keeps to the points already gets none
	constexpr double kClose{0.08};
	auto chosen{1};
	auto const wanted = [&most, &Radii, &fits, &chosen, &Points](int const Count) { return Count <= most && (Radii > 0 || fits[chosen].rms(Points.size()) > kClose); };
	auto const take = [&fits, &Radii, &chosen, &Points](int const Count) {
		if (fits[Count].cost == std::numeric_limits<double>::max())
			return;
		if (Radii > 0 || fits[Count].rms(Points.size()) < 0.6 * fits[chosen].rms(Points.size()))
			chosen = Count;
	};
	if (wanted(2))
	{
		fits[2] = twoRadii(trace_residuals(Design, Vertex, Points, 2, true), one, going);
		take(2);
	}
	if (wanted(3))
	{
		fits[3] = threeRadii(trace_residuals(Design, Vertex, Points, 3, true), one, fits[2].parameters);
		take(3);
	}

	auto shape{traced_shape(Design, base, fits[chosen].parameters, chosen)};
	shape.radius = std::max(kTraceRadiusMin, std::round(shape.radius));
	for (auto &arc : shape.arcs)
		arc.radius = std::max(kTraceRadiusMin, std::round(arc.radius));
	if (Design.norms.checked)
		recommend_between(shape, Design.speed, Design.norms);
	return trace_of(Design, Vertex, shape, Points);
}

trace_fit refit_radii(design const &Design, std::size_t const Vertex, std::vector<glm::dvec2> const &Points)
{
	if (Vertex >= Design.vertices.size() || Points.empty())
		return {};
	auto const &base{Design.vertices[Vertex]};
	auto const compound{base.compound && false == base.arcs.empty()};
	auto const count{compound ? static_cast<int>(base.arcs.size()) + 1 : 1};
	// started from the curve as it is: the radii, then the shares weighed against the one of the first arc
	std::vector parameters{std::log(std::max(kTraceRadiusMin, base.radius))};
	if (compound)
	{
		for (auto const &arc : base.arcs)
			parameters.push_back(std::log(std::max(kTraceRadiusMin, arc.radius)));
		for (auto const &arc : base.arcs)
			parameters.push_back(std::log(std::max(1e-3, arc.share) / std::max(1e-3, base.share)));
	}
	least_squares(parameters, trace_residuals(Design, Vertex, Points, count, false));
	auto shape{traced_shape(Design, base, parameters, count, false)};
	shape.radius = std::max(kTraceRadiusMin, std::round(shape.radius));
	for (auto &arc : shape.arcs)
		arc.radius = std::max(kTraceRadiusMin, std::round(arc.radius));
	return trace_of(Design, Vertex, shape, Points);
}

std::vector<double> breaks_at(result const &Result, std::vector<glm::dvec2> const &Points, double const From, double const To)
{
	double constexpr apart{0.2};
	std::vector<double> breaks;
	auto previous{From};
	for (auto const &at : project(Result, Points))
	{
		if (at.chainage < previous + apart || at.chainage > To - apart)
			return {};
		previous = at.chainage;
		breaks.push_back(previous);
	}
	return breaks;
}

std::vector<segment_data> pieces_at(result const &Result, design const &Design, std::size_t const Count, std::vector<glm::dvec2> const &Joints, std::vector<std::size_t> &Intervals)
{
	Intervals.clear();
	auto const breaks{breaks_at(Result, Joints, 0.0, Result.length)};
	if (breaks.empty() || breaks.size() != Joints.size())
		return pieces(Result, Design, Count);
	return pieces(Result, Design, Count, breaks, std::vector<std::size_t>(breaks.size() + 1, 1), &Intervals);
}

std::string refusal(double const Length, double const PieceLength)
{
	if (PieceLength < usual_path && Length <= usual_path * static_cast<double>(most_pieces))
		return format(STR_C("Paths of %.0f m are too short for a line of %.0f km, lay it with longer ones"), PieceLength, Length * 0.001);
	return format(STR_C("The line of %.0f km is too long to be laid"), Length * 0.001);
}

std::size_t minimum_pieces(result const &Result, design const &Design)
{
	std::size_t count{0};
	for (auto const &e : Result.elements)
		count += element_pieces(e, Design.shape, Design.transition_pieces, Design.arc_piece_angle);
	return count;
}

namespace
{

// a stretch of the line which one path is to lay: a part of an element, or, generic, from a chainage to another across elements
struct PieceSpan
{
	std::size_t element;
	double from;
	double to;
	bool generic{false};
	double start{0.0};
	double end{0.0};
};

// the line cut into the stretches of its paths. Breaks: ascending chainages at which they have to end
class PieceSpans
{
  public:
	PieceSpans(result const &Result, std::vector<double> const &Breaks) : line{Result}, breaks{Breaks} {}

	std::vector<PieceSpan> const &all() const { return spans; }
	// the number of the interval between the breaks the stretch lies in
	std::size_t interval(PieceSpan const &Span) const { return static_cast<std::size_t>(std::ranges::upper_bound(breaks, (from(Span) + to(Span)) * 0.5) - breaks.begin()); }

	// each element in as many pieces as the design wants, one too short for any going to the piece before it, or after it at the start
	void cutElements(design const &Design)
	{
		std::optional<double> lead;
		for (std::size_t i = 0; i < line.elements.size(); ++i)
		{
			auto const &e{line.elements[i]};
			auto const count{element_pieces(e, Design.shape, Design.transition_pieces, Design.arc_piece_angle)};
			if (count == 0)
			{
				passShort(e, lead);
				continue;
			}
			for (std::size_t j = 0; j < count; ++j)
				spans.emplace_back(i, e.length * static_cast<double>(j) / static_cast<double>(count), e.length * static_cast<double>(j + 1) / static_cast<double>(count));
			if (lead.has_value())
			{
				extendBack(spans[spans.size() - count], *lead);
				lead.reset();
			}
		}
	}
	// a straight shorter than a metre goes to the piece before it, or after it at the start
	void dropShortStraights()
	{
		double const shortest{1.0};
		for (std::size_t i = 0; i < spans.size() && spans.size() > 1;)
		{
			if (line.elements[spans[i].element].kind != element_kind::straight || extent(spans[i]) >= shortest)
			{
				++i;
				continue;
			}
			drop(i, i > 0);
		}
	}
	void splitAt(double const Chainage)
	{
		double constexpr margin{0.01};
		auto const inside{std::ranges::find_if(spans, [this, &Chainage](PieceSpan const &Span) { return from(Span) < Chainage - margin && to(Span) > Chainage + margin; })};
		if (inside != spans.end())
			split(static_cast<std::size_t>(inside - spans.begin()), Chainage);
	}
	// no path of a few millimetres, as an arc of a compound curve squeezed to almost nothing or a joint by the end of an element
	// leaves: the simulation takes a path under 5 cm for one of no length. Such a stretch goes to the path next to it, the one
	// between the same joints if there's one
	void dropSlivers()
	{
		double constexpr shortest_piece{0.1};
		for (std::size_t i = 0; i < spans.size() && spans.size() > 1;)
		{
			if (extent(spans[i]) >= shortest_piece)
			{
				++i;
				continue;
			}
			auto const own{interval(spans[i])};
			drop(i, i > 0 && (i + 1 == spans.size() || interval(spans[i - 1]) == own || interval(spans[i + 1]) != own));
			if (i > 0)
				--i;
		}
	}
	// the longest pieces of the interval halved until there are as many
	void fillInterval(std::size_t const Interval, std::size_t const Count)
	{
		while (true)
		{
			if (auto const inside{static_cast<std::size_t>(std::ranges::count_if(spans, [this, &Interval](PieceSpan const &Span) { return interval(Span) == Interval; }))}; inside == 0 || inside >= Count)
				break;
			auto longest{spans.size()};
			for (std::size_t i = 0; i < spans.size(); ++i)
				if (interval(spans[i]) == Interval && (longest == spans.size() || extent(spans[i]) > extent(spans[longest])))
					longest = i;
			halve(longest);
		}
	}
	// the same for the whole line
	void fill(std::size_t const Count)
	{
		while (false == spans.empty() && spans.size() < Count)
		{
			auto const longest{std::ranges::max_element(spans, [this](PieceSpan const &A, PieceSpan const &B) { return extent(A) < extent(B); })};
			halve(static_cast<std::size_t>(longest - spans.begin()));
		}
	}
	// no path longer than a track may be
	void splitLong()
	{
		for (std::size_t i = 0; i < spans.size();)
		{
			auto const start{from(spans[i])};
			auto const length{to(spans[i]) - start};
			// a length not finite would be split for ever
			if (length <= geometry::longest_path || false == std::isfinite(length))
			{
				++i;
				continue;
			}
			auto const count{static_cast<int>(std::ceil(length / geometry::longest_path))};
			split(i, start + length / count);
		}
	}

  private:
	double extent(PieceSpan const &Span) const { return Span.generic ? Span.end - Span.start : Span.to - Span.from; }
	double from(PieceSpan const &Span) const { return Span.generic ? Span.start : line.elements[Span.element].chainage + Span.from; }
	double to(PieceSpan const &Span) const { return Span.generic ? Span.end : line.elements[Span.element].chainage + Span.to; }
	void extendBack(PieceSpan &Span, double const Start) const
	{
		Span.end = to(Span);
		Span.start = Start;
		Span.generic = true;
	}
	void extendOn(PieceSpan &Span, double const End) const
	{
		Span.start = from(Span);
		Span.end = End;
		Span.generic = true;
	}
	void passShort(element const &Element, std::optional<double> &Lead)
	{
		if (Element.length <= 0.0)
			return;
		if (spans.empty())
			Lead = Lead.value_or(Element.chainage);
		else
			extendOn(spans.back(), Element.chainage + Element.length);
	}
	// the stretch given to the one before it, or after it
	void drop(std::size_t const Index, bool const Backward)
	{
		if (Backward)
			extendOn(spans[Index - 1], to(spans[Index]));
		else
			extendBack(spans[Index + 1], from(spans[Index]));
		spans.erase(spans.begin() + static_cast<std::ptrdiff_t>(Index));
	}
	void split(std::size_t const Index, double const Chainage)
	{
		auto &first{spans[Index]};
		auto second{first};
		if (first.generic)
		{
			second.start = Chainage;
			first.end = Chainage;
		}
		else
		{
			auto const local{Chainage - line.elements[first.element].chainage};
			second.from = local;
			first.to = local;
		}
		spans.insert(spans.begin() + static_cast<std::ptrdiff_t>(Index) + 1, second);
	}
	void halve(std::size_t const Index) { split(Index, (from(spans[Index]) + to(spans[Index])) * 0.5); }

	result const &line;
	std::vector<double> const &breaks;
	std::vector<PieceSpan> spans;
};

// the path of a stretch across elements, from the line at its ends
segment_data genericPath(result const &Result, double const Gauge, PieceSpan const &Span)
{
	auto const first{evaluate(Result, Span.start)};
	auto const last{evaluate(Result, Span.end)};
	glm::dvec2 const p0{first.position.x, first.position.z};
	glm::dvec2 const p3{last.position.x, last.position.z};
	auto const d0{glm::normalize(glm::dvec2{first.direction.x, first.direction.z})};
	auto const d3{glm::normalize(glm::dvec2{last.direction.x, last.direction.z})};
	auto const handle{glm::distance(p0, p3) / 3.0};
	auto const p1{p0 + d0 * handle};
	auto const p2{p3 - d3 * handle};
	auto const y0{first.position.y};
	auto const y3{last.position.y};
	auto const y1{y0 + grade(Result, Span.start) * handle};
	auto const y2{y3 - grade(Result, Span.end) * handle};
	auto const roll = [&Gauge](station const &Station) { return static_cast<float>(Station.turn * glm::degrees(std::asin(std::clamp(Station.cant / Gauge, -1.0, 1.0)))); };
	segment_data path;
	path.points[segment_data::point::start] = first.position;
	path.points[segment_data::point::end] = last.position;
	path.points[segment_data::point::control1] = glm::dvec3{p1.x, y1, p1.y} - first.position;
	path.points[segment_data::point::control2] = glm::dvec3{p2.x, y2, p2.y} - last.position;
	path.rolls[0] = roll(first);
	path.rolls[1] = roll(last);
	auto const &e{Result.elements[Span.element]};
	path.radius = e.kind == element_kind::straight ? 0.f : static_cast<float>(e.radius);
	return path;
}

// the points of the cubic laying a part of the element in the plan
std::array<glm::dvec2, 4> planPoints(element const &Element, transition_shape const Shape, double const From, double const To)
{
	using enum element_kind;
	glm::dvec2 p0;
	glm::dvec2 p3;
	glm::dvec2 d0;
	glm::dvec2 d3;
	element_point(Element, Shape, From, p0, d0);
	element_point(Element, Shape, To, p3, d3);
	if (Element.kind == straight)
		return {p0, p0 + (p3 - p0) / 3.0, p0 + (p3 - p0) * (2.0 / 3.0), p3};
	if (Element.kind == arc)
	{
		auto const angle{(To - From) / Element.radius};
		auto const handle{4.0 / 3.0 * std::tan(angle / 4.0) * Element.radius};
		return {p0, p0 + d0 * handle, p3 - d3 * handle, p3};
	}
	if (Shape == transition_shape::cubic_parabola && Element.kind != spiral)
	{
		auto const transition{Element.transition};
		std::array<glm::dvec2, 4> const local{glm::dvec2{0.0, 0.0}, glm::dvec2{transition / 3.0, 0.0}, glm::dvec2{transition * 2.0 / 3.0, 0.0}, glm::dvec2{transition, transition * transition / (6.0 * Element.radius)}};
		auto const a{Element.kind == transition_in ? From / transition : 1.0 - From / transition};
		auto const b{Element.kind == transition_in ? To / transition : 1.0 - To / transition};
		auto const world = [&Element](glm::dvec2 const &Point) { return Element.origin + Element.direction * Point.x + Element.normal * Point.y; };
		return {world(blossom(local, a, a, a)), world(blossom(local, a, a, b)), world(blossom(local, a, b, b)), world(blossom(local, b, b, b))};
	}
	auto const chord{glm::distance(p0, p3) / 3.0};
	return {p0, p0 + d0 * chord, p3 - d3 * chord, p3};
}

// the path of a part of an element
segment_data elementPath(result const &Result, design const &Design, PieceSpan const &Span)
{
	auto const &e{Result.elements[Span.element]};
	auto const [p0, p1, p2, p3]{planPoints(e, Design.shape, Span.from, Span.to)};
	auto const s0{e.chainage + Span.from};
	auto const s3{e.chainage + Span.to};
	auto const y0{elevation(Result, s0)};
	auto const y3{elevation(Result, s3)};
	auto const y1{y0 + grade(Result, s0) * glm::distance(p0, p1)};
	auto const y2{y3 - grade(Result, s3) * glm::distance(p2, p3)};

	// the cant signed with the turn, a ramp of its own on a straight too; where it changes all at once, the one of the piece itself
	auto const roll = [&Design](double const Cant) { return static_cast<float>(glm::degrees(std::asin(std::clamp(Cant / Design.norms.gauge, -1.0, 1.0)))); };

	segment_data path;
	path.points[segment_data::point::start] = {p0.x, y0, p0.y};
	path.points[segment_data::point::end] = {p3.x, y3, p3.y};
	path.points[segment_data::point::control1] = glm::dvec3{p1.x, y1, p1.y} - path.points[segment_data::point::start];
	path.points[segment_data::point::control2] = glm::dvec3{p2.x, y2, p2.y} - path.points[segment_data::point::end];
	path.rolls[0] = roll(signed_cant(Result, e, Span.from, false));
	path.rolls[1] = roll(signed_cant(Result, e, Span.to, true));
	path.radius = e.kind == element_kind::straight ? 0.f : static_cast<float>(e.radius);
	if (e.kind == element_kind::spiral)
	{
		auto const curvature{e.curvature_start + (e.curvature_end - e.curvature_start) * (Span.from + Span.to) * 0.5 / std::max(e.length, 1e-9)};
		path.radius = curvature > 1e-9 ? static_cast<float>(1.0 / curvature) : 0.f;
	}
	return path;
}

} // namespace

std::vector<segment_data> pieces(result const &Result, design const &Design, std::size_t const Count, std::vector<double> const &Breaks, std::vector<std::size_t> const &Counts,
                                 std::vector<std::size_t> *Intervals)
{
	if (Result.length > geometry::longest_path * static_cast<double>(most_pieces) || std::max(Count, minimum_pieces(Result, Design)) > most_pieces)
	{
		if (Intervals != nullptr)
			Intervals->clear();
		return {};
	}
	PieceSpans spans{Result, Breaks};
	spans.cutElements(Design);
	spans.dropShortStraights();
	// the ends of the cant ramps of their own, where the cant starts or stops changing along a straight, a transition or an arc
	for (auto const &ramp : Result.ramps)
		if (ramp.own)
		{
			spans.splitAt(ramp.from);
			spans.splitAt(ramp.to);
		}
	for (auto const chainage : Breaks)
		spans.splitAt(chainage);
	spans.dropSlivers();
	for (std::size_t k = 0; k < Counts.size(); ++k)
		spans.fillInterval(k, Counts[k]);
	spans.fill(Count);
	spans.splitLong();
	if (Intervals != nullptr)
	{
		Intervals->clear();
		for (auto const &span : spans.all())
			Intervals->push_back(spans.interval(span));
	}

	std::vector<segment_data> result;
	for (auto const &span : spans.all())
		result.push_back(span.generic ? genericPath(Result, Design.norms.gauge, span) : elementPath(Result, Design, span));
	return result;
}

namespace
{

// the vertices where fit_between puts them, the start before them and the end after; empty where it can't
std::vector<glm::dvec2> polygon_of(design const &Design)
{
	if (glm::length(Design.start_direction) < 1e-9 || glm::length(Design.end_direction) < 1e-9)
		return {};
	auto const count{Design.vertices.size()};
	auto const start{plan_of(Design.start)};
	auto const end{plan_of(Design.end)};
	std::vector<glm::dvec2> polygon{start};
	if (count == 1)
	{
		glm::dvec2 corner;
		if (false == tangent_intersection(Design, corner))
			return {};
		polygon.push_back(corner);
	}
	else if (count >= 2)
	{
		polygon.push_back(start + glm::normalize(Design.start_direction) * Design.vertices.front().offset);
		for (std::size_t i = 1; i + 1 < count; ++i)
			polygon.push_back(Design.vertices[i].position);
		polygon.push_back(end - glm::normalize(Design.end_direction) * Design.vertices.back().offset);
	}
	polygon.push_back(end);
	return polygon;
}

// the angle the line turns by at the vertex, nought where it can't be told
double vertex_deflection(design const &Design, std::size_t const Vertex)
{
	auto const polygon{polygon_of(Design)};
	if (Vertex + 2 >= polygon.size())
		return 0.0;
	auto const in{polygon[Vertex + 1] - polygon[Vertex]};
	auto const out{polygon[Vertex + 2] - polygon[Vertex + 1]};
	if (glm::length(in) < 1e-9 || glm::length(out) < 1e-9)
		return 0.0;
	return std::atan2(std::abs(cross(in, out)), glm::dot(in, out));
}

// the cant the transitions of the length can ramp at the speed, in steps of 5 mm
double ramped_cant(double const Cant, double const Length, double const Speed, limits const &Norms)
{
	auto const cant{std::min({Cant, Length * 1000.0 / (Norms.ramp_factor * Speed), Norms.cant_rate * 3.6 * Length / Speed})};
	return cant < 5.0 ? 0.0 : std::floor(cant / 5.0) * 5.0;
}

// the transitions and the cant of the norms for the radii of the vertex, at the speed its sharpest arc allows
void recommended_curve(vertex &Vertex, double const Speed, limits const &Norms)
{
	auto sharpest{std::max(1.0, Vertex.radius)};
	if (Vertex.compound)
		for (auto const &arc : Vertex.arcs)
			sharpest = std::min(sharpest, std::max(1.0, arc.radius));
	auto const allowed{std::max(1.0, std::min(Speed, speed_limit(sharpest, Norms)))};
	auto const recommended{recommend(allowed, sharpest, Norms)};
	Vertex.transition_out = recommended.transition;
	Vertex.transition_in = Vertex.transition_out;
	Vertex.cant = ramped_cant(recommended.cant, recommended.transition, allowed, Norms);
	recommend_between(Vertex, Speed, Norms);
}

// a curve a bend can be eased with, and how far it reaches along the straights either side of it
struct corner_shape
{
	bool spirals{false};
	double radius{0.0};
	double transition{0.0};
	double cant{0.0};
	double reach{0.0};
};

// a bend of the line: the straights before and after it and the turn from the one to the other
struct BendTurn
{
	glm::dvec2 in{0.0};
	glm::dvec2 out{0.0};
	double deflection{0.0};
	int side{1};

	// how far a curve with two such transitions reaches along the straights
	double reach(transition_shape const Shape, double const Length, double const Radius) const
	{
		auto const tangents{curve_tangents(Shape, Length, Length, Radius, in, out, side)};
		return std::max(tangents.in, tangents.out);
	}
};

// what a curve gets of the straight shared with another one: what it wants where they both fit, else the one wanting less than a half gets
// it, the other the rest, or each a half
double sharedRoom(double const Room, double const Own, double const Other)
{
	if (auto const half{Room * 0.5}; Own + Other > Room && Other > half)
		return Own <= half ? Own : half;
	return Room - Other;
}

// the bends of a line eased one by one, each with the curve as large as fits between its neighbours
class BendEaser
{
  public:
	BendEaser(design &Design, std::vector<char> const &Corners, corner_radii const &Radii, std::vector<glm::dvec2> const &Polygon)
	    : plan{Design}, corners{Corners}, polygon{Polygon}, norms{Design.norms}, count{Design.vertices.size()}, speed{std::max(1.0, Design.speed)}, low{std::max(10.0, std::min(Radii.low, Radii.high))},
	      high{std::max(low, Radii.high)}, kept(count, {0.0, 0.0}), fixed(count, 0), ladders(count), picks(count, 0)
	{
	}
	void ease()
	{
		measureOthers();
		for (std::size_t k = 0; k < count; ++k)
			if (corner(k) && (k == 0 || k + 1 == count))
				goOn(k);
		for (std::size_t k = 0; k < count; ++k)
			if (corner(k) && fixed[k] == 0)
				makeLadder(k);
		pickShapes();
		for (std::size_t k = 0; k < count; ++k)
			if (false == ladders[k].empty())
			{
				auto const &shape{ladders[k][picks[k]]};
				setCurve(plan.vertices[k], shape.spirals, shape.radius, shape.transition, shape.transition, shape.cant);
			}
	}

  private:
	bool corner(std::size_t const K) const { return K < corners.size() && corners[K] != 0; }
	static void setCurve(vertex &Vertex, bool const Spirals, double const Radius, double const In, double const Out, double const Cant)
	{
		Vertex.spirals = Spirals;
		Vertex.radius = Radius;
		Vertex.transition_in = In;
		Vertex.transition_out = Out;
		Vertex.cant = Cant;
		Vertex.reverse_turn = false;
		Vertex.compound = false;
		Vertex.share = 1.0;
		Vertex.arcs.clear();
	}
	// the curves of the vertices left as they are reach along the straights as far as they do with the bends kept out of their way
	void measureOthers()
	{
		auto bare{plan};
		for (std::size_t k = 0; k < count; ++k)
			if (corner(k))
				bare.vertices[k] = {bare.vertices[k].position, bare.vertices[k].offset, 1.0};
		for (auto const &curve : compute(bare).curves)
			if (curve.vertex >= 0 && curve.vertex < static_cast<int>(count))
				kept[curve.vertex] = {curve.tangent_in, curve.tangent_out};
	}

	// a bend at the start, or at the end, turning the way of the curve of the adjoining track goes on from it: its curve begins right
	// there, as large as the bend makes it, with the transitions and the cant of the norms between it and the adjoining curve and out of
	// it to the straight. Its size fixed so, the curves next to it share the straight with it as with a curve left as it is
	void goOn(std::size_t const K)
	{
		auto const in{polygon[K + 1] - polygon[K]};
		auto const out{polygon[K + 2] - polygon[K + 1]};
		if (glm::length(in) < 1e-6 || glm::length(out) < 1e-6)
			return;
		int const side{cross(in, out) > 0.0 ? 1 : -1};
		auto const from{K == 0 && plan.start_curved && plan.start_radius > 0.0 && plan.start_turn == side};
		if (auto const to{K + 1 == count && plan.end_curved && plan.end_radius > 0.0 && plan.end_turn == side && false == from}; false == from && false == to)
			return;
		auto single{from ? aloneFrom(K, out) : aloneTo(K, in)};
		auto const made{laidAlone(single, from)};
		if (false == made.has_value())
			return;
		auto const &shape{single.vertices.front()};
		setCurve(plan.vertices[K], false, shape.radius, shape.transition_in, shape.transition_out, shape.cant);
		fixed[K] = 1;
		kept[K] = {made->tangent_in, made->tangent_out};
	}
	// the bend alone between the end and the point after it, or before it, the straight there as long as the curve wants
	design alone(std::size_t const K) const
	{
		auto single{plan};
		single.vertices.assign(1, vertex{});
		single.vertices.front().radius = std::max(1.0, plan.vertices[K].radius);
		return single;
	}
	design aloneFrom(std::size_t const K, glm::dvec2 const &Out) const
	{
		auto single{alone(K)};
		single.end = {polygon[K + 2].x, plan.end.y, polygon[K + 2].y};
		single.end_direction = glm::normalize(Out);
		single.end_curved = false;
		single.end_reserve = 1e4;
		return single;
	}
	design aloneTo(std::size_t const K, glm::dvec2 const &In) const
	{
		auto single{alone(K)};
		single.start = {polygon[K].x, plan.start.y, polygon[K].y};
		single.start_direction = glm::normalize(In);
		single.start_curved = false;
		single.start_reserve = 1e4;
		return single;
	}
	// the curve of the only bend, From the adjoining one or into it
	std::optional<curve_report> laidAlone(design &Single, bool const From) const
	{
		auto const adjoining{From ? 1.0 / plan.start_radius : 1.0 / plan.end_radius};
		auto const adjoiningcant{std::max(0.0, From ? plan.start_cant : plan.end_cant)};
		auto &shape{Single.vertices.front()};
		std::optional<curve_report> made;
		// the transitions and the cant follow the radius, which the transitions move a little
		for (int pass = 0; pass < 6; ++pass)
		{
			auto const allowed{std::max(1.0, std::min(speed, speed_limit(shape.radius, norms)))};
			auto const recommended{recommend(allowed, shape.radius, norms)};
			auto const slower{std::max(1.0, std::min(allowed, speed_limit(1.0 / adjoining, norms)))};
			auto const along{recommended.transition};
			auto const cant{ramped_cant(recommended.cant, along, allowed, norms)};
			auto const between{between_curves(slower, adjoining, adjoiningcant, 1.0 / shape.radius, cant, norms)};
			(From ? shape.transition_in : shape.transition_out) = between;
			(From ? shape.transition_out : shape.transition_in) = along;
			shape.cant = cant;
			auto const laid{compute(Single)};
			if (false == laid.valid || laid.curves.size() != 1)
				return std::nullopt;
			auto const previous{shape.radius};
			made = laid.curves.front();
			shape.radius = made->radius;
			if (std::abs(shape.radius - previous) < 0.01)
				break;
		}
		return made;
	}

	// the shapes the bend can take, the best first
	void makeLadder(std::size_t const K)
	{
		auto const in{polygon[K + 1] - polygon[K]};
		auto const out{polygon[K + 2] - polygon[K + 1]};
		if (glm::length(in) < 1e-6 || glm::length(out) < 1e-6)
			return;
		BendTurn turn{glm::normalize(in), glm::normalize(out)};
		auto const sine{cross(turn.in, turn.out)};
		turn.deflection = std::atan2(std::abs(sine), glm::dot(turn.in, turn.out));
		turn.side = sine > 0.0 ? 1 : -1;
		if (turn.deflection < 1e-7 || turn.deflection > kPi - 1e-3)
			return;
		addSpirals(turn, ladders[K]);
		addArcs(turn, ladders[K]);
	}
	// two transitions meeting with no cant, long enough for the acceleration across to change gently at the speed
	bool longEnough(BendTurn const &Turn, double const Radius) const { return spirals_length(plan.shape, Turn.deflection, Radius) >= transition_length(speed, Radius, 0.0, norms) - 1e-6; }
	// a bend too slight for them at the highest radius takes a larger one
	double topRadius(BendTurn const &Turn) const
	{
		if (longEnough(Turn, high))
			return high;
		auto below{high};
		auto above{high * 2.0};
		while (false == longEnough(Turn, above) && above < 1e7)
		{
			below = above;
			above *= 2.0;
		}
		for (int i = 0; i < 40; ++i)
		{
			auto const middle{(below + above) * 0.5};
			(longEnough(Turn, middle) ? above : below) = middle;
		}
		return std::ceil(above / 10.0) * 10.0;
	}
	void addSpirals(BendTurn const &Turn, std::vector<corner_shape> &Ladder) const
	{
		auto const top{topRadius(Turn)};
		constexpr int kSpirals{30};
		auto const last{top <= low ? 0 : kSpirals};
		for (int i = 0; i <= last; ++i)
		{
			auto const radius{std::round(top * std::pow(low / top, static_cast<double>(i) / kSpirals))};
			if (false == longEnough(Turn, radius))
				break;
			auto const length{spirals_length(plan.shape, Turn.deflection, radius)};
			Ladder.emplace_back(true, radius, length, 0.0, Turn.reach(plan.shape, length, radius));
		}
	}
	// arcs with the transitions and the cant of the norms, as large as fit, to any radius
	void addArcs(BendTurn const &Turn, std::vector<corner_shape> &Ladder) const
	{
		constexpr int kArcs{60};
		for (int i = 0; i <= kArcs; ++i)
		{
			auto const radius{std::round(high * std::pow(10.0 / high, static_cast<double>(i) / kArcs))};
			auto const allowed{std::max(1.0, std::min(speed, speed_limit(radius, norms)))};
			auto const recommended{recommend(allowed, radius, norms)};
			auto const length{shortened(recommended.transition, radius, Turn.deflection)};
			auto const cant{length > 0.0 ? ramped_cant(recommended.cant, length, allowed, norms) : 0.0};
			Ladder.emplace_back(false, radius, length, cant, Turn.reach(plan.shape, length, radius));
		}
	}
	// the transitions shortened the way fit_between does it, to leave the arc its least length
	double shortened(double const Length, double const Radius, double const Deflection) const
	{
		auto const turn_of = [this, &Radius](double const Transition) { return 2.0 * transition_point(plan.shape, Transition, Radius, 1.0).angle; };
		auto const keep_arc{std::max(norms.arc_min, norms.arc_min_factor * speed)};
		auto const least{std::min(Radius * Deflection, keep_arc)};
		if (auto const cramped{Length > 0.0 && Radius * (Deflection - turn_of(Length)) < least - 1e-6}; false == cramped)
			return Length;
		double shorter{0.0};
		double longer{Length};
		for (int j = 0; j < 50; ++j)
		{
			auto const middle{(shorter + longer) * 0.5};
			(Radius * (Deflection - turn_of(middle)) < least ? longer : shorter) = middle;
		}
		return shorter < 1.0 ? 0.0 : shorter;
	}

	// how long the straight is for the curves at its ends, the straight of the norms between them left
	double leg(std::size_t const Leg) const
	{
		auto const between{norms.tangent_min_time * speed / 3.6};
		return glm::distance(polygon[Leg], polygon[Leg + 1]) + (Leg == 0 ? std::max(0.0, plan.start_reserve) : 0.0) + (Leg == count ? std::max(0.0, plan.end_reserve) : 0.0) -
		       (Leg > 0 && Leg < count ? between : 0.0);
	}
	double reachOf(std::size_t const K, bool const Out) const
	{
		if (false == ladders[K].empty())
			return ladders[K][picks[K]].reach;
		if (corner(K) && fixed[K] == 0)
			return 0.0;
		return kept[K][Out ? 1 : 0];
	}
	// the best shape reaching no further than the room, or the smallest one
	std::size_t bestWithin(std::size_t const K, double const Room) const
	{
		auto const &ladder{ladders[K]};
		for (std::size_t i = 0; i < ladder.size(); ++i)
			if (ladder[i].reach <= Room + 1e-6)
				return i;
		return ladder.size() - 1;
	}
	// each straight between two curves shared, then each bend takes the best shape the room its neighbours leave fits
	void pickShapes()
	{
		std::vector roomin(count, std::numeric_limits<double>::max());
		std::vector roomout(count, std::numeric_limits<double>::max());
		for (std::size_t j = 0; j <= count; ++j)
		{
			auto const room{std::max(0.0, leg(j))};
			auto const before{j > 0 ? reachOf(j - 1, true) : 0.0};
			auto const after{j < count ? reachOf(j, false) : 0.0};
			if (j > 0)
				roomout[j - 1] = sharedRoom(room, before, after);
			if (j < count)
				roomin[j] = sharedRoom(room, after, before);
		}
		for (std::size_t k = 0; k < count; ++k)
			if (false == ladders[k].empty())
				picks[k] = bestWithin(k, std::min(roomin[k], roomout[k]));
		for (int pass = 0; pass < 3; ++pass)
			for (std::size_t k = 0; k < count; ++k)
				if (false == ladders[k].empty())
					pickAgain(k);
	}
	void pickAgain(std::size_t const K)
	{
		auto const in{leg(K) - (K > 0 ? reachOf(K - 1, true) : 0.0)};
		auto const out{leg(K + 1) - (K + 1 < count ? reachOf(K + 1, false) : 0.0)};
		picks[K] = bestWithin(K, std::min(in, out));
	}

	design &plan;
	std::vector<char> const &corners;
	std::vector<glm::dvec2> const &polygon;
	limits const &norms;
	std::size_t count;
	double speed;
	double low;
	double high;
	std::vector<std::array<double, 2>> kept;
	std::vector<char> fixed;
	std::vector<std::vector<corner_shape>> ladders; // of the bends, the best shape first
	std::vector<std::size_t> picks;
};

result ease_bends(design &Design, std::vector<char> const &Corners, corner_radii const &Radii)
{
	if (auto const polygon{polygon_of(Design)}; polygon.size() == Design.vertices.size() + 2)
		BendEaser{Design, Corners, Radii, polygon}.ease();
	return compute(Design);
}

// the curves the line lays at its vertices: the side each turns to, where each begins and ends
struct laid_curve
{
	int vertex{-1};
	int side{0};
	double from{0.0};
	double to{0.0};
};

std::vector<laid_curve> laid_curves(result const &Line)
{
	std::vector<laid_curve> curves;
	for (auto const &e : Line.elements)
	{
		if (e.vertex < 0 || e.kind == element_kind::straight)
			continue;
		if (curves.empty() || curves.back().vertex != e.vertex)
			curves.emplace_back(e.vertex, e.turn, e.chainage, e.chainage + e.length);
		else
			curves.back().to = e.chainage + e.length;
	}
	return curves;
}

// the shortest straight the line keeps between two curves turning the same way, as many metres as km/h of the speed, 30 m at least:
// two curves with a shorter one between them are one compound curve
double shortest_between(design const &Design)
{
	return std::max(30.0, Design.speed);
}

} // namespace

void settle_laid(std::vector<vertex> &Vertices, result const &Laid)
{
	for (auto const &curve : Laid.curves)
	{
		// a curve going on from an adjoining one is begun by that one's radius, not made smaller
		if (curve.vertex < 0 || curve.vertex >= static_cast<int>(Vertices.size()) || curve.curvature_in > 0.0 || curve.curvature_out > 0.0)
			continue;
		auto &vertex{Vertices[curve.vertex]};
		// two transitions meeting have their lengths from the radius they meet at
		if (auto const transitions{vertex.spirals || (curve.transition_in >= vertex.transition_in - 1e-6 && curve.transition_out >= vertex.transition_out - 1e-6)}; curve.radius >= vertex.radius * (1.0 - 1e-6) && transitions)
			continue;
		auto const scale{curve.radius / std::max(1.0, vertex.radius)};
		vertex.radius = curve.radius;
		for (auto &arc : vertex.arcs)
		{
			arc.radius *= scale;
			arc.transition *= scale;
		}
		if (false == vertex.spirals)
		{
			vertex.transition_in = curve.transition_in;
			vertex.transition_out = curve.transition_out;
		}
	}
}

namespace
{

// a row of bends turning the same way, by its first and its last curve along the line
struct BendRow
{
	std::size_t first;
	std::size_t last;
};

// what one curve is to be laid along in place of a row of bends: between which straights, through which points and how close to them
struct RowStretch
{
	design base;
	std::vector<glm::dvec2> points;
	double within{kPointsLoose};
};

enum class RowOutcome
{
	apart,
	merged,
	pending // still being fitted on the thread
};

// the rows of bends of a line laid through one curve each
class RowMerger
{
  public:
	RowMerger(design &Design, std::vector<char> &Corners, result const &Line, std::vector<glm::dvec2> const &Polygon, stretch_fit const &Fit)
	    : plan{Design}, corners{Corners}, line{Line}, polygon{Polygon}, fitted{Fit}, curves{laid_curves(Line)}, shortest{shortest_between(Design)}
	{
	}
	// the first row which makes one curve merged
	RowOutcome merge()
	{
		for (auto const &row : rows())
			if (auto const made{mergeRow(row)}; made != RowOutcome::apart)
				return made;
		return RowOutcome::apart;
	}

  private:
	bool bend(int const K) const { return K >= 0 && K < static_cast<int>(corners.size()) && corners[K] == 1; }
	// whether the curve after the Last goes on the row begun by the First
	bool goesOn(std::size_t const First, std::size_t const Last) const
	{
		return bend(curves[First].vertex) && bend(curves[Last + 1].vertex) && curves[Last + 1].vertex == curves[Last].vertex + 1 && curves[Last + 1].side == curves[First].side &&
		       curves[Last + 1].from - curves[Last].to < shortest;
	}
	std::vector<BendRow> rows() const
	{
		std::vector<BendRow> found;
		for (std::size_t i = 0; i < curves.size();)
		{
			auto j{i};
			while (j + 1 < curves.size() && goesOn(i, j))
				++j;
			if (j > i)
				found.emplace_back(i, j);
			i = j + 1;
		}
		return found;
	}
	// a row which doesn't make one curve is tried in parts, cut at its longest straight
	RowOutcome mergeRow(BendRow const &Row)
	{
		std::vector<BendRow> parts{Row};
		while (false == parts.empty())
		{
			auto const part{parts.back()};
			parts.pop_back();
			if (part.first == part.last)
				continue;
			auto const stretch{stretchOf(part)};
			auto const fit{fitted ? fitted(stretch.base, stretch.points) : std::optional<trace_stretch>{fit_trace_stretch(stretch.base, stretch.points, 0, false)}};
			// still being fitted on the thread: the bends stay apart until it's done
			if (false == fit.has_value())
				return RowOutcome::pending;
			if (fit->valid && fit->vertices.size() == 1 && fit->worst <= stretch.within)
			{
				replaceRow(part, fit->vertices.front());
				return RowOutcome::merged;
			}
			if (part.last - part.first < 2)
				continue;
			auto const cut{longestStraight(part)};
			parts.emplace_back(part.first, cut);
			parts.emplace_back(cut + 1, part.last);
		}
		return RowOutcome::apart;
	}
	// the curve of the row which the longest straight follows
	std::size_t longestStraight(BendRow const &Row) const
	{
		auto cut{Row.first};
		for (auto i{Row.first}; i < Row.last; ++i)
			if (curves[i + 1].from - curves[i].to > curves[cut + 1].from - curves[cut].to)
				cut = i;
		return cut;
	}
	RowStretch stretchOf(BendRow const &Row) const
	{
		auto const k{curves[Row.first].vertex};
		auto const m{curves[Row.last].vertex};
		RowStretch stretch{plan, {polygon.begin() + k + 1, polygon.begin() + m + 2}};
		auto &base{stretch.base};
		base.vertices.clear();
		base.start = {polygon[k].x, plan.start.y, polygon[k].y};
		base.start_direction = glm::normalize(polygon[k + 1] - polygon[k]);
		base.end = {polygon[m + 2].x, plan.end.y, polygon[m + 2].y};
		base.end_direction = glm::normalize(polygon[m + 2] - polygon[m + 1]);
		base.start_reserve = 0.0;
		base.end_reserve = 0.0;
		// the curve of the row goes on from the curve of the adjoining track where the row begins at the start, or ends at the end
		base.start_curved = plan.start_curved && k == 0;
		base.end_curved = plan.end_curved && m + 1 == static_cast<int>(plan.vertices.size());
		if (Row.last == Row.first + 1)
			alongTwo(Row, stretch);
		return stretch;
	}
	// two bends don't show the curve between them: the curve goes through the line their two curves laid, with no
	// straight between them, from where the first begins to where the second ends, the straights either side its room
	void alongTwo(BendRow const &Row, RowStretch &Stretch) const
	{
		auto const [first, last]{Row};
		auto &[base, points, within]{Stretch};
		auto const from{curves[first].from};
		auto const to{curves[last].to};
		points.clear();
		auto const count{std::max(4, static_cast<int>(std::ceil((to - from) / 5.0)))};
		for (int i = 0; i <= count; ++i)
		{
			auto const station{evaluate(line, from + (to - from) * i / count)};
			points.push_back(plan_of(station.position));
		}
		auto const before{evaluate(line, from)};
		auto const after{evaluate(line, to)};
		base.start = before.position;
		base.start_direction = glm::normalize(plan_of(before.direction));
		base.end = after.position;
		base.end_direction = glm::normalize(plan_of(after.direction));
		base.start_reserve = from - (first > 0 ? curves[first - 1].to : 0.0);
		base.end_reserve = (last + 1 < curves.size() ? curves[last + 1].from : line.length) - to;
		base.start_curved = base.start_curved && from < 1e-6;
		base.end_curved = base.end_curved && to > line.length - 1e-6;
		within = kPointsWithin;
	}
	// the row of bends one vertex, kept as it is
	void replaceRow(BendRow const &Row, vertex const &Curve)
	{
		auto const k{curves[Row.first].vertex};
		auto const m{curves[Row.last].vertex};
		std::vector<vertex> vertices(plan.vertices.begin(), plan.vertices.begin() + k);
		vertices.push_back(Curve);
		vertices.insert(vertices.end(), plan.vertices.begin() + m + 1, plan.vertices.end());
		std::vector<char> kept(corners.begin(), corners.begin() + k);
		kept.push_back(0);
		kept.insert(kept.end(), corners.begin() + m + 1, corners.end());
		auto const own{static_cast<std::size_t>(k)};
		for (std::size_t i = 0; i < vertices.size(); ++i)
			if (i != own)
				vertices[i].position = polygon[(i < own ? i : i + (m - k)) + 1];
		if (vertices.size() >= 2)
		{
			vertices.front().offset = glm::dot(vertices.front().position - plan_of(plan.start), glm::normalize(plan.start_direction));
			vertices.back().offset = glm::dot(plan_of(plan.end) - vertices.back().position, glm::normalize(plan.end_direction));
		}
		plan.vertices = std::move(vertices);
		corners = std::move(kept);
	}

	design &plan;
	std::vector<char> &corners;
	result const &line;
	std::vector<glm::dvec2> const &polygon;
	stretch_fit const &fitted;
	std::vector<laid_curve> curves;
	double shortest;
};

} // namespace

result ease_corners(design &Design, std::vector<char> &Corners, corner_radii const &Radii, stretch_fit const &Fit)
{
	// a point following a slight bend clicked closer than the curves leave a straight of the shortest length was clicked on a curve
	// seen on the photo: the bends of a row of such, turning the same way, are the points of a curve traced through them, between
	// the straights before and after them, one compound curve rather than short straights between curves, or several where one
	// doesn't keep to them
	auto line{ease_bends(Design, Corners, Radii)};
	for (int pass = 0; pass < 32 && line.valid; ++pass)
	{
		if (auto const polygon{polygon_of(Design)}; polygon.size() != Design.vertices.size() + 2 || RowMerger{Design, Corners, line, polygon, Fit}.merge() != RowOutcome::merged)
			break;
		line = ease_bends(Design, Corners, Radii);
	}
	if (line.valid)
		settle_laid(Design.vertices, line);
	return line;
}

namespace
{

// a turn laid with two vertices: the straights it joins, and the way of the line between the vertices
struct HalvedTurn
{
	glm::dvec2 start;
	glm::dvec2 in;
	glm::dvec2 end;
	glm::dvec2 out;
	glm::dvec2 middle{0.0};

	struct spans
	{
		double middle; // between the vertices
		double after; // from the second one to the end
	};
	// how far apart the vertices are and how far the second one is before the end, the first one that far along the first straight;
	// both change evenly with it. None where the middle line runs along the last straight
	std::optional<spans> beyond(double const Along) const
	{
		auto const offset{end - start - in * Along};
		auto const determinant{cross(middle, out)};
		if (std::abs(determinant) < 0.05)
			return std::nullopt;
		return spans{cross(offset, out) / determinant, cross(middle, offset) / determinant};
	}
	int side() const { return cross(in, middle) > 0.0 ? 1 : -1; }
	double first() const { return geometry::signed_angle(in, middle); }
	double second() const { return geometry::signed_angle(middle, out); }
};

// the lines of the design either side of its two vertices; none where two points of it lie at one place
std::optional<HalvedTurn> halvedTurn(design const &Design)
{
	if (Design.vertices.size() != 2 || glm::length(Design.start_direction) < 1e-9 || glm::length(Design.end_direction) < 1e-9)
		return std::nullopt;
	HalvedTurn turn{plan_of(Design.start), glm::normalize(Design.start_direction), plan_of(Design.end), glm::normalize(Design.end_direction)};
	auto const between{turn.end - turn.out * Design.vertices.back().offset - turn.start - turn.in * Design.vertices.front().offset};
	if (glm::length(between) < 1e-3)
		return std::nullopt;
	turn.middle = glm::normalize(between);
	return turn;
}

// the two curves of a turn with the transitions asked for, each shortened where it would turn more than most of its half of the turn at the
// radius: how far they reach along the straights
class TurnCurves
{
  public:
	TurnCurves(design const &Design, HalvedTurn const &Turn) : turn{Turn}, shape{Design.shape}, entry{Design.vertices.front().transition_in}, exit{Design.vertices.back().transition_out} {}

	// Apart: with a straight between the two, each with transitions of its own there
	double entryAt(double const Radius, bool const Apart) const { return fitting(entry, turn.first(), Radius, Apart); }
	double exitAt(double const Radius, bool const Apart) const { return fitting(exit, turn.second(), Radius, Apart); }
	tangent_lengths before(double const Radius, bool const Apart) const
	{
		auto const length{entryAt(Radius, Apart)};
		return curve_tangents(shape, length, Apart ? length : 0.0, Radius, turn.in, turn.middle, turn.side());
	}
	tangent_lengths after(double const Radius, bool const Apart) const
	{
		auto const length{exitAt(Radius, Apart)};
		return curve_tangents(shape, Apart ? length : 0.0, length, Radius, turn.middle, turn.out, turn.side());
	}
	// the radius their curves fill the room between the vertices with
	double filling(double const Room, bool const Apart) const
	{
		double low{0.1};
		double high{1e6};
		for (int i = 0; i < 80; ++i)
		{
			auto const middle{(low + high) * 0.5};
			(before(middle, Apart).out + after(middle, Apart).in > Room ? high : low) = middle;
		}
		return low;
	}

  private:
	// the transition turns no more than a share of the half of the turn, less than a half of it where there are two
	double fitting(double const Length, double const Angle, double const Radius, bool const Apart) const
	{
		auto const share{Apart ? 0.45 : 0.8};
		auto const length{std::min(Length, spirals_length(shape, 2.0 * std::min(share * std::abs(Angle), 1.0), Radius))};
		return length < 1.0 ? 0.0 : length;
	}

	HalvedTurn const &turn;
	transition_shape shape;
	double entry;
	double exit;
};

// the radius the curves of the turn are laid with, the one wanted where a straight is left between them
struct TurnRadius
{
	double radius;
	bool apart;
};

TurnRadius turnRadius(TurnCurves const &Curves, double const Room, double const Wanted)
{
	auto const whole{Curves.filling(Room, false)};
	if (Wanted >= whole * (1.0 - 1e-3))
		return {whole, false};
	auto const parted{Curves.filling(Room, true)};
	if (Wanted > (whole + parted) * 0.5)
		return {whole, false};
	return {std::min(Wanted, parted), true};
}

// a turn by the angle halved, the arc with no transitions which begins right at the start of the line, or ends right at its end: how far
// the first vertex is along the first straight and the radius; none where no such arc joins the ends
struct ShortestArc
{
	double along;
	double radius;
};

std::optional<ShortestArc> shortestArc(HalvedTurn const &Turn, double const Angle)
{
	auto const none{Turn.beyond(0.0)};
	auto const one{Turn.beyond(1.0)};
	if (false == none.has_value() || false == one.has_value())
		return std::nullopt;
	auto const middlegrowth{one->middle - none->middle};
	auto const aftergrowth{one->after - none->after};
	auto const reach{std::tan(std::abs(Angle) * 0.25)}; // of an arc of 1 m along each of the straights
	std::optional<ShortestArc> best;
	auto const consider = [&Turn, &best, reach](double const Along, double const Tangent) {
		if (auto const laid{Turn.beyond(Along)}; false == (Tangent > 1e-3) || Along < Tangent - 1e-6 || false == laid.has_value() || laid->after < Tangent - 1e-6)
			return;
		if (false == best.has_value() || Tangent / reach > best->radius)
			best = ShortestArc{Along, Tangent / reach};
	};
	// from the start: the vertex as far along as the arc reaches, the middle line twice that
	if (std::abs(2.0 - middlegrowth) > 1e-6)
	{
		auto const tangent{none->middle / (2.0 - middlegrowth)};
		consider(tangent, tangent);
	}
	// up to the end: the same of the second vertex
	if (auto const slope{middlegrowth - 2.0 * aftergrowth}; std::abs(slope) > 1e-6)
	{
		auto const along{(2.0 * none->after - none->middle) / slope};
		consider(along, none->after + aftergrowth * along);
	}
	return best;
}

// the vertices moved out along their straights as far as their curves reach, the middle line kept the way it runs where it can be
bool roomMade(design &Design, HalvedTurn const &Turn, double const First, double const Last)
{
	auto &before{Design.vertices.front().offset};
	auto &after{Design.vertices.back().offset};
	auto const needed{First - std::max(0.0, Design.start_reserve)};
	auto const neededafter{Last - std::max(0.0, Design.end_reserve)};
	if (before >= needed - 1e-7 && after >= neededafter - 1e-7)
		return true;
	auto const none{Turn.beyond(0.0)};
	auto const one{Turn.beyond(1.0)};
	auto along{std::max(before, needed)};
	if (none.has_value() && one.has_value() && one->after - none->after > 0.05)
	{
		along = std::max(along, (neededafter - none->after) / (one->after - none->after));
		if (auto const laid{Turn.beyond(along)}; laid.has_value() && laid->middle > 1.0)
		{
			before = along;
			after = laid->after;
			return false;
		}
	}
	before = along;
	after = std::max(after, neededafter);
	return false;
}

// the wider the turn, the slower the vertices moved out and the arc growing with them settle: once two moves tell how they shrink, moved
// by all that is left at once. What the next pass compares its move with
std::optional<double> movedOn(design &Design, HalvedTurn const &Turn, double const Moved, std::optional<double> const &Earlier)
{
	if (false == Earlier.has_value() || Moved <= 0.0 || Moved >= *Earlier)
		return Moved;
	auto const ratio{Moved / *Earlier};
	auto const along{Design.vertices.front().offset + Moved * std::min(ratio / (1.0 - ratio), 100.0) + 1e-6};
	if (auto const laid{Turn.beyond(along)}; laid.has_value() && laid->middle > 1.0 && laid->after > 0.1)
	{
		Design.vertices.front().offset = along;
		Design.vertices.back().offset = laid->after;
	}
	return std::nullopt;
}

// two curves between the ends, most often a reverse curve: the vertices where they can be the largest, up to about as large as the ends are apart, the
// line no longer than it has to be
bool splitReverse(design &Design)
{
	auto const start{plan_of(Design.start)};
	auto const end{plan_of(Design.end)};
	auto const in{glm::normalize(Design.start_direction)};
	auto const out{glm::normalize(Design.end_direction)};
	auto const distance{glm::distance(start, end)};
	if (distance < 1.0)
		return false;
	auto const radius = [&start, &end, &in, &out, distance](double const Before, double const After) {
		auto const between{end - out * After - start - in * Before};
		auto const length{glm::length(between)};
		if (length < 1e-3)
			return 0.0;
		auto const middle{between / length};
		auto const first{std::tan(0.5 * std::abs(geometry::signed_angle(in, middle)))};
		auto const last{std::tan(0.5 * std::abs(geometry::signed_angle(middle, out)))};
		return std::min({4.0 * distance, Before / std::max(1e-9, first), After / std::max(1e-9, last), length / std::max(1e-9, first + last)});
	};
	auto const worth = [&start, &end, &in, &out, &radius, distance](double const Before, double const After) {
		auto const between{glm::length(end - out * After - start - in * Before)};
		return std::min(radius(Before, After), 0.75 * distance) - 0.04 * (Before + After + between);
	};
	glm::dvec2 best{distance / 3.0};
	auto most{worth(best.x, best.y)};
	auto const consider = [&best, &most, &worth](double const Before, double const After) {
		if (auto const value{worth(Before, After)}; value > most)
		{
			most = value;
			best = {Before, After};
		}
	};
	constexpr int kSteps{24};
	auto const step = [&distance](int const Index) { return distance * std::pow(10.0, -1.5 + 2.0 * Index / kSteps); };
	for (int i = 0; i <= kSteps; ++i)
		for (int j = 0; j <= kSteps; ++j)
			consider(step(i), step(j));
	auto share{0.1};
	while (share > 1e-4)
	{
		auto const from{best};
		for (auto const one : {-share, 0.0, share})
			for (auto const other : {-share, 0.0, share})
				consider(from.x * (1.0 + one), from.y * (1.0 + other));
		share *= 0.7;
	}
	Design.vertices.front().offset = best.x;
	Design.vertices.back().offset = best.y;
	for (auto &vertex : Design.vertices)
		vertex.radius = std::min({vertex.radius, radius(best.x, best.y), distance});
	return Design.vertices.front().radius >= kTraceRadiusMin;
}

// the curves of the reverse curve with the transitions and the cant of the norms, as large as fit with them; false where none do
bool reverseByNorms(design &Design)
{
	auto const most{Design.vertices.front().radius};
	auto const laid = [&Design, &most](double const Share) {
		for (auto &vertex : Design.vertices)
		{
			vertex.radius = most * Share;
			recommended_curve(vertex, Design.speed, Design.norms);
		}
		auto const line{fit_between(Design)};
		return line.valid && transitionsKept(Design, line) && line.radius_warnings.empty();
	};
	auto low{kTraceRadiusMin / most};
	if (laid(1.0))
		return true;
	if (low >= 1.0 || false == laid(low))
	{
		// no room for the transitions of the norms: two arcs
		for (auto &vertex : Design.vertices)
		{
			vertex.radius = most * (1.0 - 1e-6);
			vertex.transition_in = 0.0;
			vertex.transition_out = 0.0;
			vertex.cant = 0.0;
		}
		return true;
	}
	auto high{1.0};
	for (int i = 0; i < 20; ++i)
	{
		auto const middle{(low + high) * 0.5};
		(laid(middle) ? low : high) = middle;
	}
	return laid(low);
}

// a vertex halved: the entry stays with the first half, the exit with the second one
void halveVertex(design &Design)
{
	auto whole{Design.vertices.empty() ? vertex{} : Design.vertices.front()};
	whole.reverse_turn = false;
	whole.compound = false;
	whole.spirals = false;
	whole.share = 1.0;
	whole.first_cant = -1.0;
	whole.arcs.clear();
	Design.vertices.assign(2, whole);
	Design.vertices.front().ramp_out_length = -1.0;
	Design.vertices.back().ramp_in_length = -1.0;
}

} // namespace

bool straights_miss(design const &Design)
{
	if (Design.vertices.size() != 1 || glm::length(Design.start_direction) < 1e-9 || glm::length(Design.end_direction) < 1e-9)
		return false;
	if (glm::dvec2 meeting; tangent_intersection(Design, meeting))
	{
		// about a half circle: the straights meet, but so far off that no vertex could be got hold of there
		constexpr double kHalf{5.0 * std::numbers::pi / 180.0};
		return kPi - std::abs(geometry::signed_angle(glm::normalize(Design.start_direction), glm::normalize(Design.end_direction))) < kHalf;
	}
	return false == Design.vertices.front().reverse_turn && false == collinear(Design);
}

bool halves_of_turn(design const &Design)
{
	auto const turn{halvedTurn(Design)};
	if (false == turn.has_value())
		return false;
	auto const &first{Design.vertices.front()};
	auto const &last{Design.vertices.back()};
	auto const plain = [](vertex const &Vertex) { return false == Vertex.compound && false == Vertex.spirals && false == Vertex.reverse_turn; };
	return turn->first() * turn->second() > 0.0 && std::abs(turn->first() + turn->second()) > 0.5 * kPi && plain(first) && plain(last) && std::abs(first.radius - last.radius) <= 1e-3 * first.radius;
}

void settle_turn(design &Design)
{
	auto &vertices{Design.vertices};
	std::optional<double> earlier; // how far out the pass before moved the vertices
	for (int pass = 0; pass < 60; ++pass)
	{
		auto const from{vertices.front().offset};
		auto const turn{halvedTurn(Design)};
		if (false == turn.has_value() || turn->first() * turn->second() <= 0.0)
			return;
		TurnCurves const curves{Design, *turn};
		auto const room{glm::distance(turn->start + turn->in * vertices.front().offset, turn->end - turn->out * vertices.back().offset)};
		auto const [radius, apart]{turnRadius(curves, room, std::max(1.0, vertices.front().radius))};
		if (false == roomMade(Design, *turn, curves.before(radius, apart).in, curves.after(radius, apart).out))
		{
			earlier = movedOn(Design, *turn, vertices.front().offset - from, earlier);
			continue;
		}
		vertices.front().radius = radius;
		vertices.back().radius = radius;
		vertices.front().transition_in = curves.entryAt(radius, apart);
		vertices.front().transition_out = apart ? vertices.front().transition_in : 0.0;
		vertices.back().transition_out = curves.exitAt(radius, apart);
		vertices.back().transition_in = apart ? vertices.back().transition_out : 0.0;
		vertices.back().cant = vertices.front().cant;
		return;
	}
}

void slide_turn(design &Design, bool const Atend, double const Offset)
{
	auto const turn{halvedTurn(Design)};
	if (false == turn.has_value())
		return;
	auto const none{turn->beyond(0.0)};
	auto const one{turn->beyond(1.0)};
	if (false == none.has_value() || false == one.has_value())
		return;
	auto const growth{one->after - none->after};
	auto along{Offset};
	if (Atend)
	{
		if (std::abs(growth) < 1e-6)
			return;
		along = (Offset - none->after) / growth;
	}
	auto const laid{turn->beyond(along)};
	if (along < 0.1 || false == laid.has_value() || laid->middle < 1.0 || laid->after < 0.1)
		return;
	Design.vertices.front().offset = along;
	Design.vertices.back().offset = laid->after;
}

bool split_turn(design &Design, bool const Norms, double const At)
{
	if (Design.vertices.size() > 1 || glm::length(Design.start_direction) < 1e-9 || glm::length(Design.end_direction) < 1e-9)
		return false;
	HalvedTurn turn{plan_of(Design.start), glm::normalize(Design.start_direction), plan_of(Design.end), glm::normalize(Design.end_direction)};
	auto const angle{geometry::signed_angle(turn.in, turn.out)};
	// less than this is a curve of one vertex or a reverse curve, more a loop nobody asked for
	constexpr double kLeast{100.0 * std::numbers::pi / 180.0};
	constexpr double kMost{260.0 * std::numbers::pi / 180.0};
	std::array ways{angle, angle > 0.0 ? angle - 2.0 * kPi : angle + 2.0 * kPi};
	std::optional<ShortestArc> found;
	for (auto const way : ways)
	{
		if (found.has_value() || std::abs(way) < kLeast || std::abs(way) > kMost)
			continue;
		turn.middle = turned(turn.in, way * 0.5);
		found = shortestArc(turn, way);
		// too sharp, or going far out: the ends are nearer one another by a reverse curve or by two curves with a straight between them
		if (found.has_value() && (found->radius < kTraceRadiusMin || found->radius > glm::distance(turn.start, turn.end)))
			found.reset();
	}
	auto trial{Design};
	auto const wanted{Design.vertices.empty() ? std::numeric_limits<double>::max() : Design.vertices.front().radius};
	halveVertex(trial);
	if (false == found.has_value())
	{
		if (false == splitReverse(trial) || (Norms && false == reverseByNorms(trial)))
			return false;
		Design = std::move(trial);
		return true;
	}
	auto along{found->along};
	if (auto const there{turn.beyond(At)}; At > along && there.has_value() && there->after > 1.0 && there->middle > 1.0)
		along = At;
	auto const laid{turn.beyond(along)};
	trial.vertices.front().offset = along;
	trial.vertices.back().offset = laid->after;
	for (auto &half : trial.vertices)
	{
		half.radius = std::min(wanted, laid->middle * 0.5 / std::tan(std::abs(turn.first()) * 0.5));
		if (Norms)
			recommended_curve(half, trial.speed, trial.norms);
		// one arc, whatever its transitions leave it, unless a smaller radius is asked for
		if (half.radius < wanted)
			half.radius = wanted;
	}
	settle_turn(trial);
	// the transitions make the arc smaller, and a smaller one is laid slower
	if (Norms)
	{
		auto &first{trial.vertices.front()};
		auto const allowed{std::max(1.0, std::min(trial.speed, speed_limit(first.radius, trial.norms)))};
		first.cant = ramped_cant(first.cant, std::min(first.transition_in, trial.vertices.back().transition_out), allowed, trial.norms);
		trial.vertices.back().cant = first.cant;
	}
	Design = std::move(trial);
	return true;
}

bool split_curve(design &Design, double const Turn, double const Length)
{
	if (Design.vertices.size() != 1 || Design.vertices.front().compound || Design.vertices.front().spirals || std::abs(Turn) < 0.5 * kPi || std::abs(Turn) > 340.0 * kPi / 180.0)
		return false;
	HalvedTurn turn{plan_of(Design.start), glm::normalize(Design.start_direction), plan_of(Design.end), glm::normalize(Design.end_direction)};
	turn.middle = turned(turn.in, Turn * 0.5);
	auto trial{Design};
	halveVertex(trial);
	TurnCurves const curves{trial, turn};
	auto const radius{trial.vertices.front().radius};
	auto const [before, inner]{curves.before(radius, false)};
	auto const [innerafter, after]{curves.after(radius, false)};
	// what's left of the line beside the curve lies on its straights, as much on the one as on the other but for what the ends are apart
	auto along{before};
	auto const least{turn.beyond(before)};
	if (false == least.has_value())
		return false;
	if (least->after < after)
		along += after - least->after;
	auto const [entry, exit]{std::pair{trial.vertices.front().transition_in, trial.vertices.back().transition_out}};
	// as long as it's laid: a cubic parabola turns less than a clothoid as long does, and is longer than its abscissa
	auto const eased = [shape = trial.shape, radius](double const Transition) {
		auto const length{shape == transition_shape::cubic_parabola ? layout::parabola_length(Transition, radius, Transition) : Transition};
		return length - radius * transition_point(shape, Transition, radius, 1.0).angle;
	};
	auto const arc{radius * std::abs(Turn) + eased(entry) + eased(exit)};
	if (auto const laid{turn.beyond(along)}; laid.has_value() && Length > 0.0)
		along += std::max(0.0, 0.5 * (Length - arc - (along - before) - (laid->after - after)));
	auto const laid{turn.beyond(along)};
	if (false == laid.has_value() || laid->middle < 1.0)
		return false;
	trial.vertices.front().offset = along;
	trial.vertices.back().offset = laid->after;
	// one arc filling the room it was given, whatever the rounding left of it
	for (auto &half : trial.vertices)
		half.radius = kTraceRadiusMax;
	settle_turn(trial);
	Design = std::move(trial);
	return true;
}

namespace
{

// a curve a single radius follows the points about as closely as this needs no more of them
constexpr double kStretchClose{0.08};

// the stretch as the design lays it, how far the points are from it
std::optional<trace_stretch> stretch_of(design const &Design, std::vector<glm::dvec2> const &Points)
{
	auto const laid{compute(Design)};
	if (false == laid.valid)
		return std::nullopt;
	trace_stretch stretch;
	stretch.valid = true;
	stretch.vertices = Design.vertices;
	for (std::size_t k = 0; k < stretch.vertices.size() && k < laid.vertices.size(); ++k)
		stretch.vertices[k].position = laid.vertices[k];
	// a curve going on from an adjoining one with the radii it was laid with, which begin it at the end
	for (auto const &curve : laid.curves)
		if ((curve.curvature_in > 0.0 || curve.curvature_out > 0.0) && curve.vertex >= 0 && curve.vertex < static_cast<int>(stretch.vertices.size()))
		{
			auto &vertex{stretch.vertices[curve.vertex]};
			auto const scale{curve.radius / std::max(1.0, vertex.radius)};
			vertex.radius = curve.radius;
			for (auto &arc : vertex.arcs)
				arc.radius *= scale;
		}
	settle_laid(stretch.vertices, laid);
	double sum{0.0};
	for (auto const &projection : project(laid, Points))
	{
		stretch.offsets.push_back(projection.offset);
		sum += projection.offset * projection.offset;
		stretch.worst = std::max(stretch.worst, std::abs(projection.offset));
	}
	stretch.rms = Points.empty() ? 0.0 : std::sqrt(sum / static_cast<double>(Points.size()));
	return stretch;
}

// how far the points are from the line laid, a point clicked by mistake far off pulling it less than the square of its departure would
bool laid_residuals(result const &Laid, std::vector<glm::dvec2> const &Points, std::vector<double> &Residuals)
{
	if (false == Laid.valid)
		return false;
	auto const line{sample_plan(Laid, 0.0, Laid.length, std::clamp(Laid.length / 300.0, 0.5, 4.0))};
	Residuals.clear();
	for (auto const &point : Points)
	{
		auto const offset{project_on(line, point).offset};
		auto const departure{std::abs(offset)};
		Residuals.push_back(departure <= kTraceRobust ? offset : std::copysign(std::sqrt(2.0 * kTraceRobust * departure - kTraceRobust * kTraceRobust), offset));
	}
	return true;
}

// the same for the line the design lays
bool stretch_residuals(design Trial, std::vector<glm::dvec2> const &Points, std::vector<double> &Residuals)
{
	Trial.norms.checked = false;
	return laid_residuals(compute(Trial), Points, Residuals);
}

// the same for a design of one compound curve, its shape made straight away as fit_between makes it, many times quicker than the whole
// design laid: the fits of compound curves try it some thousand times
bool compound_residuals(design const &Trial, std::vector<glm::dvec2> const &Points, std::vector<double> &Residuals)
{
	// a curve going on from an adjoining one is placed by its end, not by the vertex: laid as a whole
	if (Trial.vertices.size() != 1 || false == Trial.vertices.front().compound || Trial.vertices.front().arcs.empty() || Trial.start_curved || Trial.end_curved)
		return stretch_residuals(Trial, Points, Residuals);
	glm::dvec2 corner;
	if (false == tangent_intersection(Trial, corner))
		return false;
	auto const start{plan_of(Trial.start)};
	auto const end{plan_of(Trial.end)};
	auto const in{glm::normalize(Trial.start_direction)};
	auto const out{glm::normalize(Trial.end_direction)};
	auto const turn{cross(in, out)};
	auto const deflection{std::atan2(std::abs(turn), glm::dot(in, out))};
	if (deflection < 1e-7 || deflection > kPi - 1e-3)
		return false;
	int const side{turn > 0.0 ? 1 : -1};
	auto const &vertex{Trial.vertices.front()};
	std::vector<compound_arc> arcs{{std::max(1.0, vertex.radius), 0.0, vertex.share}};
	for (auto const &arc : vertex.arcs)
		arcs.emplace_back(std::max(1.0, arc.radius), std::max(0.0, arc.transition), arc.share);
	auto const shape{build_compound(deflection, arcs, std::max(0.0, vertex.transition_in), std::max(0.0, vertex.transition_out))};
	auto const normalin{perpendicular(in) * static_cast<double>(side)};
	auto const offset{in * shape.end.x + normalin * shape.end.y};
	auto const along{cross(out, offset) / cross(out, in)};
	auto const after{glm::dot(offset - in * along, out)};
	if (along <= 0.0 || after <= 0.0)
		return false;
	// a curve too large for the straights is made smaller as a whole, its radii and its transitions alike, as fit_between does it
	auto const scale{std::min({1.0, (glm::distance(corner, start) + std::max(0.0, Trial.start_reserve)) / along, (glm::distance(end, corner) + std::max(0.0, Trial.end_reserve)) / after})};
	// the curve in chords of 4 m at most, the straights either side carried on far
	constexpr double kFar{5000.0};
	auto const begin{corner - in * along * scale};
	auto origin{glm::dvec2{0.0}};
	auto heading{in};
	std::vector<glm::dvec2> line{begin - in * kFar, begin};
	for (auto const &segment : shape.segments)
	{
		auto const normal{perpendicular(heading) * static_cast<double>(side)};
		auto const steps{std::max(1, static_cast<int>(std::ceil(segment.length * scale / 4.0)))};
		local_point local;
		for (int i = 1; i <= steps; ++i)
		{
			local = spiral_point(segment.from, segment.to, segment.length, segment.length * i / steps);
			line.push_back(begin + (origin + heading * local.x + normal * local.y) * scale);
		}
		origin += heading * local.x + normal * local.y;
		heading = turned(heading, side * local.angle);
	}
	line.push_back(line.back() + out * kFar);
	plan_line plan;
	plan.points = std::move(line);
	plan.chainages.assign(plan.points.size(), 0.0);
	Residuals.clear();
	for (auto const &point : Points)
	{
		auto const lateral{project_on(plan, point).offset};
		auto const departure{std::abs(lateral)};
		Residuals.push_back(departure <= kTraceRobust ? lateral : std::copysign(std::sqrt(2.0 * kTraceRobust * departure - kTraceRobust * kTraceRobust), lateral));
	}
	return true;
}

// the longest transition a fit gives an arc of the radius at the speed: half as long again as the norms ask for, 30 m at least; one
// longer only keeps to points clicked a little off better, not to the track
double longest_transition(double const Speed, double const Radius, limits const &Norms)
{
	auto const allowed{std::max(1.0, std::min(std::max(1.0, Speed), speed_limit(Radius, Norms)))};
	return std::max(30.0, 1.5 * recommend(allowed, Radius, Norms).transition);
}

// a curve of one radius with transitions of the length: the cant of the norms for it, as much as the transitions ramp
void plain_curve(vertex &Vertex, double const Radius, double const Transition, double const Speed, limits const &Norms)
{
	Vertex.radius = Radius;
	Vertex.compound = false;
	Vertex.share = 1.0;
	Vertex.arcs.clear();
	Vertex.spirals = false;
	Vertex.transition_out = Transition;
	Vertex.transition_in = Vertex.transition_out;
	auto const allowed{std::max(1.0, std::min(Speed, speed_limit(Radius, Norms)))};
	Vertex.cant = Transition > 0.0 ? ramped_cant(recommend(allowed, Radius, Norms).cant, Transition, allowed, Norms) : 0.0;
}

// the cant of the norms for a curve going on from the curve of an adjoining track, or into it, as much as its transitions ramp: the one
// to the straight from 0, the one between it and the adjoining curve from the cant of that one, which goes on into the arc with none
double curved_cant(double const Radius, double const Between, double const Out, double const Adjoining, double const Speed, limits const &Norms)
{
	if (Between < 1.0)
		return Adjoining;
	auto const allowed{std::max(1.0, std::min(Speed, speed_limit(Radius, Norms)))};
	auto const cant{ramped_cant(recommend(allowed, Radius, Norms).cant, Out, allowed, Norms)};
	auto const reach{std::min(Between * 1000.0 / (Norms.ramp_factor * allowed), Norms.cant_rate * 3.6 * Between / allowed)};
	if (std::abs(cant - Adjoining) <= reach)
		return cant;
	auto const ramped{cant > Adjoining ? Adjoining + std::floor(reach / 5.0) * 5.0 : Adjoining - std::floor(reach / 5.0) * 5.0};
	return std::max(0.0, ramped);
}

// the transitions of the curve of the vertex going on from the curve of the adjoining track at the start, or into the one at the end,
// following the points best: its radius the one which begins it there, its cant that of the norms as far as the transitions ramp it
class CurvedFitter
{
  public:
	CurvedFitter(design const &Design, std::size_t const Vertex, std::vector<glm::dvec2> const &Points, bool const Fromstart)
	    : plan{Design}, own{Vertex}, points{Points}, fromstart{Fromstart}, speed{std::max(1.0, Design.speed)}, adjoining{std::max(kTraceRadiusMin, Fromstart ? Design.start_radius : Design.end_radius)},
	      adjoiningcant{std::max(0.0, Fromstart ? Design.start_cant : Design.end_cant)}, longest{longest_transition(speed, adjoining, Design.norms)}, radius{adjoining}
	{
	}
	CurvedFitter(CurvedFitter const &) = delete;
	CurvedFitter &operator=(CurvedFitter const &) = delete;

	std::optional<design> fitted()
	{
		// the transition between the curves short or none, as where the curve goes on at the radius of the adjoining one, or as long as the
		// one to the straight; this one as long as the norms ask for at the radius of the adjoining curve. The square roots of the lengths,
		// a length of nought holding the step at nought
		auto const allowed{std::max(1.0, std::min(speed, speed_limit(adjoining, plan.norms)))};
		auto const out{std::clamp(recommend(allowed, adjoining, plan.norms).transition, 10.0, 0.9 * longest)};
		std::vector<double> best;
		auto lowest{std::numeric_limits<double>::max()};
		for (auto const between : {2.0, 0.5 * out})
		{
			radius = adjoining;
			std::vector parameters{parameterOf(between), parameterOf(out)};
			if (auto const cost{least_squares(parameters, residuals)}; cost < lowest)
			{
				lowest = cost;
				best = parameters;
			}
		}
		if (std::vector parameters{parameterOf(out)}; goesOnAlong(parameters, best.empty(), lowest))
			best = parameters;
		// a curve of another radius than the adjoining one, from too few points to show the transition between them: one as long as the
		// norms ask for at the speed the sharper of them allows, rather than the curvature jumping at the joint
		if (best.size() == 2 && points.size() <= 3)
			for (int pass = 0; pass < 2; ++pass)
				if (false == lengthenBetween(best))
					break;
		if (best.empty())
			return std::nullopt;
		return rounded(best);
	}

  private:
	// the square roots of the lengths of the transitions, between the curves and to the straight, a 30th of them: the step the fit takes
	// its derivatives with moving the curve more than the chords the points are measured against do; one parameter: none between them,
	// the curve going on at the radius of the adjoining one
	static constexpr double kScale{30.0};
	static double lengthOf(double const Parameter) { return kScale * kScale * Parameter * Parameter; }
	static double parameterOf(double const Length) { return std::sqrt(Length) / kScale; }

	design shaped(std::vector<double> const &Parameters) const
	{
		auto trial{plan};
		auto &curve{trial.vertices[own]};
		curve = {curve.position, curve.offset, radius};
		auto const between{Parameters.size() > 1 ? std::min(lengthOf(Parameters[0]), longest) : 0.0};
		auto const out{std::min(lengthOf(Parameters.back()), longest)};
		curve.transition_in = fromstart ? between : out;
		curve.transition_out = fromstart ? out : between;
		curve.cant = 0.0;
		return trial;
	}
	// the design laid, the radius the curve got kept
	result lay(design const &Design)
	{
		auto laid{compute(Design)};
		for (auto const &curve : laid.curves)
			if (curve.vertex == static_cast<int>(own))
				radius = curve.radius;
		return laid;
	}
	result layUnchecked(std::vector<double> const &Parameters)
	{
		auto trial{shaped(Parameters)};
		trial.norms.checked = false;
		return lay(trial);
	}
	// the curve going on at the radius of the adjoining one, with no transition between them, where it keeps to the points about as well:
	// a short transition the fit leaves only follows points clicked a little off
	bool goesOnAlong(std::vector<double> &Parameters, bool const Only, double const Lowest)
	{
		radius = adjoining;
		auto const cost{least_squares(Parameters, residuals)};
		auto const count{static_cast<double>(std::max<std::size_t>(1, points.size()))};
		// the radius it begins with the one of the adjoining curve, within 5 %, else the curvature would jump between them
		layUnchecked(Parameters);
		auto const along{std::abs(radius - adjoining) <= 0.05 * adjoining};
		return along && cost < std::numeric_limits<double>::max() && (Only || std::sqrt(cost / count) <= std::sqrt(Lowest / count) + 0.01);
	}
	// the transition between the curves as long as the norms ask for, the other one fitted again; false where it is or where it can't be
	bool lengthenBetween(std::vector<double> &Best)
	{
		layUnchecked(Best);
		auto const allowed{std::max(1.0, std::min(speed, speed_limit(std::min(radius, adjoining), plan.norms)))};
		auto const needed{std::min(between_curves(allowed, 1.0 / adjoining, adjoiningcant, 1.0 / radius, 0.0, plan.norms), 0.9 * longest)};
		if (lengthOf(Best[0]) >= needed - 0.5)
			return false;
		auto const between{parameterOf(needed)};
		residuals_of const rest{[this, &between](std::vector<double> const &Parameters, std::vector<double> &Residuals) { return residuals({between, Parameters[0]}, Residuals); }};
		std::vector out{Best[1]};
		if (least_squares(out, rest) == std::numeric_limits<double>::max())
			return false;
		Best = {between, out[0]};
		return true;
	}
	std::optional<design> rounded(std::vector<double> const &Parameters)
	{
		auto result{shaped(Parameters)};
		auto &curve{result.vertices[own]};
		curve.transition_in = std::round(curve.transition_in);
		curve.transition_out = std::round(curve.transition_out);
		if (false == lay(result).valid)
			return std::nullopt;
		curve.radius = radius;
		curve.cant = fromstart ? curved_cant(radius, curve.transition_in, curve.transition_out, adjoiningcant, speed, result.norms) : curved_cant(radius, curve.transition_out, curve.transition_in, adjoiningcant, speed, result.norms);
		return result;
	}

	design const &plan;
	std::size_t own; // the vertex of the curve
	std::vector<glm::dvec2> const &points;
	bool fromstart;
	double speed;
	double adjoining;
	double adjoiningcant;
	double longest;
	// the radius is sought from the one laid last, a step of the fit moving it little
	double radius;
	residuals_of residuals{[this](std::vector<double> const &Parameters, std::vector<double> &Residuals) { return laid_residuals(layUnchecked(Parameters), points, Residuals); }};
};

void fit_curved(design &Design, std::size_t const Vertex, std::vector<glm::dvec2> const &Points, bool const Fromstart)
{
	if (auto const fitted{CurvedFitter{Design, Vertex, Points, Fromstart}.fitted()}; fitted.has_value())
		Design = *fitted;
}

// the radius and the length of the transitions of the curve of the vertex following the points best, the rest of the design kept: the
// transitions of a line on the photo are what they are, the norms may have asked for others
void fit_curve(design &Design, std::size_t const Vertex, std::vector<glm::dvec2> const &Points)
{
	auto const speed{std::max(1.0, Design.speed)};
	// the transitions together turn no more than the curve: longer ones would only be cut to it
	auto const deflection{vertex_deflection(Design, Vertex)};
	// the transition into the curve and the one out of it each as long as the points show it, where there are points enough for both: a
	// curve begun short after a free end and running out long into the straight after it is one curve, not a sharp arc with a flat
	// one after it
	auto const apart{Points.size() >= 4};
	auto const shaped = [&](std::vector<double> const &Parameters, design &Trial) {
		Trial = Design;
		auto const radius{std::exp(std::clamp(Parameters[0], std::log(kTraceRadiusMin), std::log(kTraceRadiusMax)))};
		auto const longest{longest_transition(speed, radius, Trial.norms)};
		auto in{std::min(Parameters[1] * Parameters[1], longest)};
		auto out{std::min(Parameters.back() * Parameters.back(), longest)};
		if (auto const room{2.0 * radius * deflection}; in + out > room)
		{
			auto const scale{room / (in + out)};
			in *= scale;
			out *= scale;
		}
		auto &curve{Trial.vertices[Vertex]};
		plain_curve(curve, radius, std::min(in, out), speed, Trial.norms);
		curve.transition_in = in;
		curve.transition_out = out;
	};
	residuals_of const residuals{[&](std::vector<double> const &Parameters, std::vector<double> &Residuals) {
		design trial;
		shaped(Parameters, trial);
		return stretch_residuals(trial, Points, Residuals);
	}};
	// from the transitions it has and from those of the norms; the square root of the length, as a length of nought would hold the step
	// at nought
	auto const radius{std::max(kTraceRadiusMin, Design.vertices[Vertex].radius)};
	auto const allowed{std::max(1.0, std::min(speed, speed_limit(radius, Design.norms)))};
	// started below the longest transition: above it the length is held, the fit no longer moving it
	auto const started = [&](double const Length) { return std::sqrt(std::max(std::min(Length, 0.9 * std::min(radius * deflection, longest_transition(speed, radius, Design.norms))), 1.0)); };
	auto const norm{std::max(recommend(allowed, radius, Design.norms).transition, 10.0)};
	auto const fitted_from = [&](std::vector<std::vector<double>> const &Starts, std::vector<double> &Best) {
		auto lowest{std::numeric_limits<double>::max()};
		for (auto parameters : Starts)
			if (auto const cost{least_squares(parameters, residuals)}; cost < lowest)
			{
				lowest = cost;
				Best = parameters;
			}
		return lowest;
	};
	std::vector<double> best;
	auto const alike{fitted_from({{std::log(radius), started(std::max(Design.vertices[Vertex].transition_in, 10.0))}, {std::log(radius), started(norm)}}, best)};
	// the two apart, from the ones alike and from one short and the other long: taken where they keep to the points clearly closer, not
	// only to points clicked a little off
	constexpr double kApart{0.8};
	if (apart && false == best.empty())
	{
		std::vector<double> two;
		if (fitted_from({{best[0], best[1], best[1]}, {std::log(radius), started(10.0), started(norm)}, {std::log(radius), started(norm), started(10.0)}}, two) < kApart * alike)
			best = two;
	}
	if (best.empty())
		return;
	design fitted;
	shaped(best, fitted);
	auto &curve{fitted.vertices[Vertex]};
	auto const in{std::round(curve.transition_in)};
	auto const out{std::round(curve.transition_out)};
	plain_curve(curve, std::max(kTraceRadiusMin, std::round(curve.radius)), std::min(in, out), speed, fitted.norms);
	curve.transition_in = in;
	curve.transition_out = out;
	Design = fitted;
}

// how long the transitions into the first arc of the curve and out of the last one can be, turning no more than those arcs
double compoundReach(vertex const &Curve, double const Deflection)
{
	auto total{std::max(0.0, Curve.share)};
	for (auto const &arc : Curve.arcs)
		total += std::max(0.0, arc.share);
	auto const first{total > 0.0 ? std::max(0.0, Curve.share) / total : 1.0};
	auto const last{total > 0.0 && false == Curve.arcs.empty() ? std::max(0.0, Curve.arcs.back().share) / total : 1.0};
	return std::min(Curve.radius * first, Curve.arcs.empty() ? Curve.radius : Curve.arcs.back().radius * last) * Deflection;
}

// the radii and the shares of the curve as traced_shape takes them
std::vector<double> compoundParameters(vertex const &Curve)
{
	std::vector parameters{std::log(std::max(kTraceRadiusMin, Curve.radius))};
	for (auto const &arc : Curve.arcs)
		parameters.push_back(std::log(std::max(kTraceRadiusMin, arc.radius)));
	for (auto const &arc : Curve.arcs)
		parameters.push_back(std::log(std::max(1e-3, arc.share) / std::max(1e-3, Curve.share)));
	return parameters;
}

// the radii of the curve and its transitions to the metre, the cant of the norms for the sharpest arc
void roundCompound(vertex &Curve, double const Speed, limits const &Norms)
{
	Curve.radius = std::max(kTraceRadiusMin, std::round(Curve.radius));
	auto smallest{Curve.radius};
	for (auto &arc : Curve.arcs)
	{
		arc.radius = std::max(kTraceRadiusMin, std::round(arc.radius));
		smallest = std::min(smallest, arc.radius);
	}
	Curve.transition_out = std::round(Curve.transition_in);
	Curve.transition_in = Curve.transition_out;
	auto const limit{std::max(1.0, std::min(Speed, speed_limit(smallest, Norms)))};
	Curve.cant = Curve.transition_in > 0.0 ? ramped_cant(recommend(limit, smallest, Norms).cant, Curve.transition_in, limit, Norms) : 0.0;
}

// the radii and the shares of the compound curve of the vertex together with the length of its transitions, following the points
// best, from the shape it has; Between: the transitions of the norms between the arcs, else the arcs meet with none
void fit_compound(design &Design, std::size_t const Vertex, std::vector<glm::dvec2> const &Points, bool const Between = true)
{
	auto const base{Design.vertices[Vertex]};
	if (false == base.compound || base.arcs.empty())
		return;
	auto const speed{std::max(1.0, Design.speed)};
	int const radii{static_cast<int>(base.arcs.size()) + 1};
	auto const deflection{vertex_deflection(Design, Vertex)};
	// the parameters: the radii and the shares, the square root of the length of the transitions last
	auto const start{compoundParameters(base)};
	auto const shaped = [&Design, &Vertex, &Between, &base, &radii, &deflection, &speed](std::vector<double> const &Parameters, design &Trial) {
		Trial = Design;
		auto &curve{Trial.vertices[Vertex]};
		auto shape{Design};
		shape.norms.checked = Between;
		curve = traced_shape(shape, base, Parameters, radii);
		if (false == Between)
			for (auto &arc : curve.arcs)
				arc.transition = 0.0;
		curve.transition_out = std::min({Parameters.back() * Parameters.back(), compoundReach(curve, deflection), longest_transition(speed, curve.radius, Trial.norms), longest_transition(speed, curve.arcs.empty() ? curve.radius : curve.arcs.back().radius, Trial.norms)});
		curve.transition_in = curve.transition_out;
	};
	residuals_of const residuals{[&shaped, &Points](std::vector<double> const &Parameters, std::vector<double> &Residuals) {
		design trial;
		shaped(Parameters, trial);
		return compound_residuals(trial, Points, Residuals);
	}};
	std::vector<double> best;
	auto lowest{std::numeric_limits<double>::max()};
	// from the transitions it has, from half of them and from those of the norms for its sharpest arc
	auto sharpest{base.radius};
	for (auto const &arc : base.arcs)
		sharpest = std::min(sharpest, arc.radius);
	auto const allowed{std::max(1.0, std::min(speed, speed_limit(sharpest, Design.norms)))};
	for (auto const length : {base.transition_in, 0.5 * base.transition_in, recommend(allowed, sharpest, Design.norms).transition})
	{
		auto parameters{start};
		parameters.push_back(std::sqrt(std::max(std::min(length, 0.9 * std::min({compoundReach(base, deflection), longest_transition(speed, base.radius, Design.norms), longest_transition(speed, base.arcs.back().radius, Design.norms)})), 10.0)));
		if (auto const cost{least_squares(parameters, residuals)}; cost < lowest)
		{
			lowest = cost;
			best = parameters;
		}
	}
	if (best.empty())
		return;
	design fitted;
	shaped(best, fitted);
	auto &curve{fitted.vertices[Vertex]};
	roundCompound(curve, speed, fitted.norms);
	if (Between)
		recommend_between(curve, speed, fitted.norms);
	Design = fitted;
}

// a compound curve of an arc this many times flatter than its sharpest one follows a straight the points show between two curves turning
// the same way, or off the straight at its end: curves with a straight between them are taken over it where they keep to the points
// about as closely
constexpr double kCompoundSpread{4.0};

bool flattened(vertex const &Curve)
{
	if (false == Curve.compound || Curve.arcs.empty())
		return false;
	auto sharpest{Curve.radius};
	auto flattest{Curve.radius};
	for (auto const &arc : Curve.arcs)
	{
		sharpest = std::min(sharpest, arc.radius);
		flattest = std::max(flattest, arc.radius);
	}
	return flattest > kCompoundSpread * sharpest;
}

// the arcs of a curve as a list, the first one too
std::vector<compound_arc> arcsOf(vertex const &Curve)
{
	std::vector<compound_arc> arcs{{Curve.radius, 0.0, Curve.compound ? Curve.share : 1.0}};
	if (Curve.compound)
		arcs.insert(arcs.end(), Curve.arcs.begin(), Curve.arcs.end());
	return arcs;
}

// the longest of the arcs cut in two, one a little sharper than the other
void cutLongest(std::vector<compound_arc> &Arcs)
{
	auto longest{Arcs.begin()};
	for (auto arc{Arcs.begin()}; arc != Arcs.end(); ++arc)
		if (arc->share * arc->radius > longest->share * longest->radius)
			longest = arc;
	auto const radius{longest->radius};
	auto const share{longest->share * 0.5};
	*longest = {radius * 0.9, longest->transition, share};
	Arcs.emplace(std::next(longest), radius * 1.1, 0.0, share);
}

// the curvature at each point of the circle through it and the points either side, at the chainage of the point on the line
std::vector<std::pair<double, double>> shownCurvatures(result const &Line, std::vector<glm::dvec2> const &Points)
{
	auto const projections{project(Line, Points)};
	std::vector<std::pair<double, double>> curvatures;
	for (std::size_t i = 1; i + 1 < Points.size(); ++i)
	{
		auto const a{glm::distance(Points[i - 1], Points[i])};
		auto const b{glm::distance(Points[i], Points[i + 1])};
		auto const c{glm::distance(Points[i - 1], Points[i + 1])};
		if (a * b * c < 1e-9)
			continue;
		curvatures.emplace_back(projections[i].chainage, 2.0 * std::abs(cross(Points[i] - Points[i - 1], Points[i + 1] - Points[i - 1])) / (a * b * c));
	}
	return curvatures;
}

// the one curve of a design fitted as a compound curve, with the curvature the points show along it
class ArcsFitter
{
  public:
	// a curve with the transitions of the norms between its arcs, how far the points are from it
	struct Fit
	{
		design shape;
		trace_stretch stretch;
	};

	ArcsFitter(design const &Single, std::vector<glm::dvec2> const &Points, result const &Laid) : single{Single}, points{Points}, from{Laid.length}
	{
		for (auto const &e : Laid.elements)
			if (e.vertex == 0)
			{
				from = std::min(from, e.chainage);
				to = std::max(to, e.chainage + e.length);
			}
		if (false == empty())
			curvatures = shownCurvatures(Laid, Points);
	}
	bool empty() const { return from >= to; }
	// the better of the curve started from the one fitted with an arc less, its longest arc cut in two, and the one from the curvature
	// the points show; none where neither is one
	std::optional<Fit> withArcs(std::size_t const Count, design const &Previous) const
	{
		auto arcs{arcsOf(Previous.vertices.front())};
		cutLongest(arcs);
		auto choice{fitted(arcs)};
		if (auto other{fitted(shownArcs(Count))}; other.has_value() && (false == choice.has_value() || other->stretch.worst < choice->stretch.worst))
			choice = other;
		return choice;
	}

  private:
	// each arc along its share of the curve, of the curvature the points show there
	std::vector<compound_arc> shownArcs(std::size_t const Count) const
	{
		std::vector<compound_arc> shown;
		auto const span{(to - from) / Count};
		for (std::size_t j = 0; j < Count; ++j)
		{
			double sum{0.0};
			int inside{0};
			for (auto const &[chainage, curvature] : curvatures)
				if (chainage >= from + span * static_cast<double>(j) && chainage < from + span * static_cast<double>(j + 1))
				{
					sum += curvature;
					++inside;
				}
			auto const curvature{inside > 0 ? sum / inside : 1.0 / std::max(kTraceRadiusMin, single.vertices.front().radius)};
			shown.emplace_back(std::clamp(1.0 / std::max(curvature, 1.0 / kTraceRadiusMax), kTraceRadiusMin, kTraceRadiusMax), 0.0, span * std::max(curvature, 1e-6));
		}
		return shown;
	}
	// a curve with the transitions of the norms between its arcs fitted from the arcs given, all along with them; none where an
	// arc came out too short to be one, a kink the points made
	std::optional<Fit> fitted(std::vector<compound_arc> const &Arcs) const
	{
		auto shaped{single};
		auto &curve{shaped.vertices.front()};
		curve.compound = true;
		curve.spirals = false;
		curve.radius = Arcs.front().radius;
		curve.share = Arcs.front().share;
		curve.arcs.assign(Arcs.begin() + 1, Arcs.end());
		recommend_between(curve, single.speed, single.norms);
		fit_compound(shaped, 0, points);
		if (auto const laid{compute(shaped)}; std::ranges::any_of(laid.elements, [](element const &Element) {
			    return Element.vertex == 0 && Element.curvature_start == Element.curvature_end && Element.curvature_start > 0.0 && Element.length < kShortestArc;
		    }))
			return std::nullopt;
		auto const stretch{stretch_of(shaped, points)};
		if (false == stretch.has_value())
			return std::nullopt;
		return Fit{shaped, *stretch};
	}

	design const &single;
	std::vector<glm::dvec2> const &points;
	double from; // the curve along the line
	double to{0.0};
	std::vector<std::pair<double, double>> curvatures;
};

// the fewest arcs within kPointsWithin; where none keeps within it, the fewest no more than 0.1 m further off than the closest:
// more arcs only to follow points clicked a little off aren't worth it. Counts: the fit of each count of arcs, the fewest first
trace_stretch const &fewestArcs(std::vector<trace_stretch> const &Counts)
{
	auto closest{Counts.front().worst};
	for (auto const &fit : Counts)
		closest = std::min(closest, fit.worst);
	for (auto const &fit : Counts)
		if (fit.worst <= std::max(kPointsWithin, closest + 0.1))
			return fit;
	return Counts.back();
}

// the one curve of the design as a compound curve of more arcs than it has, up to Most, as few as keep within kPointsWithin of the
// points, all along with the transitions of the norms between the arcs: each count started from the curve fitted with an arc less,
// its longest arc cut in two, and from the curvature the points show, the better fit taken
std::optional<trace_stretch> fit_arcs(design const &Single, std::vector<glm::dvec2> const &Points, int const Most)
{
	auto const laid{compute(Single)};
	if (false == laid.valid || Points.size() < 3)
		return std::nullopt;
	ArcsFitter const fitter{Single, Points, laid};
	if (fitter.empty())
		return std::nullopt;
	std::vector<trace_stretch> counts;
	auto previous{Single};
	for (auto count{arcsOf(Single.vertices.front()).size() + 1}; count <= static_cast<std::size_t>(Most); ++count)
	{
		auto const choice{fitter.withArcs(count, previous)};
		if (false == choice.has_value())
			continue;
		previous = choice->shape;
		counts.push_back(choice->stretch);
		if (choice->stretch.worst <= kPointsWithin)
			break;
	}
	if (counts.empty())
		return std::nullopt;
	return fewestArcs(counts);
}

} // namespace

namespace
{

// the curves of the design with the radii and the transitions they were laid with, to the metre, or, Exact, as they were laid, a hair
// under: where a curve fills the room up to an end of the stretch or to the next curve, a metre more doesn't fit there, the design laid
// again warning of radii made smaller
design settled_curves(design Design, result const &Laid, bool const Exact, double const Speed)
{
	for (auto const &curve : Laid.curves)
	{
		if (curve.vertex < 0 || curve.vertex >= static_cast<int>(Design.vertices.size()))
			continue;
		auto &curved{Design.vertices[curve.vertex]};
		auto const radius{Exact ? curve.radius * (1.0 - 1e-6) : std::max(kTraceRadiusMin, std::round(curve.radius))};
		auto const in{Exact ? curve.transition_in * (1.0 - 1e-6) : std::round(curve.transition_in)};
		auto const out{Exact ? curve.transition_out * (1.0 - 1e-6) : std::round(curve.transition_out)};
		plain_curve(curved, radius, std::min(in, out), Speed, Design.norms);
		curved.transition_in = in;
		curved.transition_out = out;
	}
	return Design;
}

// the same laid again: to the metre where that gives no warning, else as laid
design settled_curves(design const &Design, double const Speed)
{
	auto const laid{compute(Design)};
	auto rounded{settled_curves(Design, laid, false, Speed)};
	if (auto const again{compute(rounded)}; again.valid && false == again.radius_warnings.empty())
		return settled_curves(Design, laid, true, Speed);
	return rounded;
}

// the curvature the points show, of the circle through each point and its neighbours, a little smoothed
std::vector<double> smoothedCurvature(std::vector<glm::dvec2> const &Points)
{
	auto const n{Points.size()};
	std::vector bends(n, 0.0);
	for (std::size_t i = 1; i + 1 < n; ++i)
	{
		auto const a{Points[i] - Points[i - 1]};
		auto const b{Points[i + 1] - Points[i]};
		auto const c{Points[i + 1] - Points[i - 1]};
		auto const lengths{glm::length(a) * glm::length(b) * glm::length(c)};
		if (lengths > 1e-9)
			bends[i] = 2.0 * cross(a, b) / lengths;
	}
	std::vector curvature(n, 0.0);
	for (std::size_t i = 1; i + 1 < n; ++i)
		curvature[i] = (bends[i - 1] + 2.0 * bends[i] + bends[i + 1]) / ((i > 1 ? 1.0 : 0.0) + 2.0 + (i + 2 < n ? 1.0 : 0.0));
	return curvature;
}

// a part of the points turning one way
struct TurningPart
{
	int side;
	std::size_t first;
	std::size_t last;
};

// the side a curvature of more than the Least turns to, nought where it hardly turns
int turningSide(double const Curvature, double const Least)
{
	if (Curvature > Least)
		return 1;
	return Curvature < -Least ? -1 : 0;
}

// the parts turning one way, of two points at least, the ones turning hardly at all between them
std::vector<TurningPart> turningParts(std::vector<double> const &Curvature, double const Peak)
{
	std::vector<TurningPart> parts;
	for (std::size_t i = 1; i + 1 < Curvature.size(); ++i)
	{
		int const side{turningSide(Curvature[i], 0.2 * Peak)};
		if (side == 0)
			continue;
		if (false == parts.empty() && parts.back().side == side && parts.back().last + 1 == i)
			parts.back().last = i;
		else
			parts.emplace_back(side, i, i);
	}
	std::erase_if(parts, [](TurningPart const &Part) { return Part.last == Part.first; });
	// the same way again right after, with nothing straight between, is the same curve
	for (std::size_t i = 1; i < parts.size();)
		if (parts[i].side == parts[i - 1].side && parts[i].first <= parts[i - 1].last + 1)
		{
			parts[i - 1].last = parts[i].last;
			parts.erase(parts.begin() + static_cast<std::ptrdiff_t>(i));
		}
		else
			++i;
	return parts;
}

// a chain of curves laid from its parameters: of each line between two curves its direction and its distance from the start across it,
// then the logarithms of the radii, then the square roots of the lengths of the transitions
class ChainShape
{
  public:
	ChainShape(design const &Base, std::size_t const Count, double const Speed)
	    : base{Base}, count{Count}, speed{Speed}, start{plan_of(Base.start)}, startdirection{glm::normalize(Base.start_direction)}, end{plan_of(Base.end)}, enddirection{glm::normalize(Base.end_direction)}
	{
	}
	// false where the lines don't cross one after another
	bool shaped(std::vector<double> const &Parameters, design &Trial) const
	{
		auto const lines{linesOf(Parameters)};
		std::vector<glm::dvec2> vertices;
		double first;
		double last;
		if (false == crossings(lines, vertices, first, last))
			return false;
		// each vertex on from the one before along the line between them
		for (std::size_t j = 0; j < lines.size(); ++j)
			if (glm::dot(vertices[j + 1] - vertices[j], lines[j].direction) <= 0.0)
				return false;
		Trial = base;
		Trial.vertices.assign(count, vertex{});
		Trial.vertices.front().offset = first;
		Trial.vertices.back().offset = last;
		for (std::size_t i = 1; i + 1 < count; ++i)
			Trial.vertices[i].position = vertices[i];
		auto const radii{2 * lines.size()};
		for (std::size_t i = 0; i < count; ++i)
		{
			auto const radius{std::exp(std::clamp(Parameters[radii + i], std::log(kTraceRadiusMin), std::log(kTraceRadiusMax)))};
			auto const length{Parameters.size() > radii + count ? Parameters[radii + count + i] * Parameters[radii + count + i] : 0.0};
			plain_curve(Trial.vertices[i], radius, std::min({length, radius * vertex_deflection(Trial, i), longest_transition(speed, radius, Trial.norms)}), speed, Trial.norms);
		}
		return true;
	}
	// the parameters from the line through the points where the curvature changes, the ones hardly turning there or the two either side
	std::optional<std::vector<double>> started(std::vector<TurningPart> const &Parts, std::vector<glm::dvec2> const &Points, std::vector<double> const &Curvature) const
	{
		std::vector<double> parameters;
		auto const travel{end - start};
		for (std::size_t j = 0; j + 1 < Parts.size(); ++j)
		{
			auto const from{Parts[j].last};
			auto const to{Parts[j + 1].first};
			auto direction{Points[to] - Points[from]};
			if (glm::length(direction) < 1e-3)
				return std::nullopt;
			if (glm::dot(direction, travel) < 0.0)
				direction = -direction;
			auto const angle{std::atan2(direction.y, direction.x)};
			glm::dvec2 const across{-std::sin(angle), std::cos(angle)};
			parameters.push_back(angle);
			parameters.push_back(glm::dot(across, 0.5 * (Points[from] + Points[to]) - start));
		}
		for (auto const &each : Parts)
		{
			double sum{0.0};
			for (auto i{each.first}; i <= each.last; ++i)
				sum += std::abs(Curvature[i]);
			parameters.push_back(std::log(std::clamp(static_cast<double>(each.last - each.first + 1) / std::max(sum, 1e-9), kTraceRadiusMin, kTraceRadiusMax)));
		}
		return parameters;
	}

  private:
	struct Line
	{
		glm::dvec2 origin;
		glm::dvec2 direction;
	};

	std::vector<Line> linesOf(std::vector<double> const &Parameters) const
	{
		std::vector<Line> lines;
		for (std::size_t j = 0; j + 1 < count; ++j)
		{
			glm::dvec2 const direction{std::cos(Parameters[2 * j]), std::sin(Parameters[2 * j])};
			glm::dvec2 const across{-direction.y, direction.x};
			lines.emplace_back(start + across * Parameters[2 * j + 1], direction);
		}
		return lines;
	}
	// where each two lines cross, the straights of the ends the first and the last one; how far from the ends the outer ones do
	bool crossings(std::vector<Line> const &Lines, std::vector<glm::dvec2> &Vertices, double &First, double &Last) const
	{
		// along the first line, along the second
		double along;
		if (false == geometry::lines_cross(start, startdirection, Lines.front().origin, Lines.front().direction, First, along) || First <= 0.0)
			return false;
		Vertices.push_back(start + startdirection * First);
		for (std::size_t j = 0; j + 1 < Lines.size(); ++j)
		{
			double a;
			if (double b; false == geometry::lines_cross(Lines[j].origin, Lines[j].direction, Lines[j + 1].origin, Lines[j + 1].direction, a, b))
				return false;
			Vertices.push_back(Lines[j].origin + Lines[j].direction * a);
		}
		if (false == geometry::lines_cross(end, -enddirection, Lines.back().origin, Lines.back().direction, Last, along) || Last <= 0.0)
			return false;
		Vertices.push_back(end - enddirection * Last);
		return true;
	}

	design const &base;
	std::size_t count;
	double speed;
	glm::dvec2 start;
	glm::dvec2 startdirection;
	glm::dvec2 end;
	glm::dvec2 enddirection;
};

// the chain laid with all its curves, none of them too sharp, too flat or too slight to be one, with the straights a line keeps between
// two curves turning the same way
bool soundChain(result const &Laid, std::size_t const Count, double const Shortest)
{
	if (false == Laid.valid || Laid.curves.size() != Count || false == Laid.radius_warnings.empty())
		return false;
	if (std::ranges::any_of(Laid.curves, [](curve_report const &Curve) {
		    return Curve.radius < 1.05 * kTraceRadiusMin || Curve.radius > 0.95 * kTraceRadiusMax || Curve.deflection < 0.25 * kPi / 180.0 || Curve.curvature_in > 0.0 || Curve.curvature_out > 0.0;
	    }))
		return false;
	auto const curves{laid_curves(Laid)};
	for (std::size_t i = 1; i < curves.size(); ++i)
		if (curves[i].side == curves[i - 1].side && curves[i].from - curves[i - 1].to < Shortest)
			return false;
	return true;
}

// a chain of curves the points show, two to four: a curve where they turn one way, the next where they turn the other way or after a
// straight. The lines between the curves, the common tangents of two curves of a reverse curve, are fitted with the radii and the
// transitions; two curves turning the other way may meet with no straight between them, their tangents filling the room between their
// vertices. Two turning the same way are two curves only with a straight of shortest_between between them, else one compound curve, and
// only with Straights
std::optional<trace_stretch> fit_chain(design const &Base, std::vector<glm::dvec2> const &Points, double const Speed, bool const Straights)
{
	if (Points.size() < 6)
		return std::nullopt;
	auto const curvature{smoothedCurvature(Points)};
	double peak{0.0};
	for (auto const value : curvature)
		peak = std::max(peak, std::abs(value));
	if (peak < 1.0 / kTraceRadiusMax)
		return std::nullopt;
	auto const parts{turningParts(curvature, peak)};
	auto const count{parts.size()};
	if (count < 2 || count > 4 || (false == Straights && std::ranges::adjacent_find(parts, {}, &TurningPart::side) != parts.end()))
		return std::nullopt;

	ChainShape const shape{Base, count, Speed};
	residuals_of const residuals{[&shape, &Points](std::vector<double> const &Parameters, std::vector<double> &Residuals) {
		design trial;
		return shape.shaped(Parameters, trial) && stretch_residuals(trial, Points, Residuals);
	}};
	auto const parameters{shape.started(parts, Points, curvature)};
	if (false == parameters.has_value())
		return std::nullopt;
	auto best{*parameters};
	auto const lowest{least_squares(best, residuals)};
	if (lowest == std::numeric_limits<double>::max())
		return std::nullopt;
	auto longer{best};
	for (std::size_t i = 0; i < count; ++i)
		longer.push_back(std::sqrt(20.0));
	if (least_squares(longer, residuals) < lowest)
		best = longer;
	design chain;
	if (false == shape.shaped(best, chain))
		return std::nullopt;
	if (auto const laid{compute(chain)}; false == laid.valid || laid.curves.size() != count)
		return std::nullopt;
	// where two curves of a reverse curve meet, filling the room between their vertices, as they were laid
	chain = settled_curves(chain, Speed);
	if (false == soundChain(compute(chain), count, shortest_between(Base)))
		return std::nullopt;
	return stretch_of(chain, Points);
}

} // namespace

namespace
{

// a curve going on from the curve of an adjoining track: the transition from its curvature to the first arc, the arcs with the
// transitions between them, the transition from the last one to the straight, which goes on to the last point where the points clicked
// after the curve show it
struct GoingShape
{
	double in{0.0};
	std::vector<double> curvatures;
	std::vector<double> arcs;
	std::vector<double> between;
	double out{0.0};
	double straight{0.0};
};

// a piece of a shape: the curvature at its start and at its end, and its length
struct GoingSegment
{
	double from{0.0};
	double to{0.0};
	double length{0.0};
};

// where a shape ends, heading which way
struct GoingEnd
{
	glm::dvec2 position{0.0};
	glm::dvec2 leaving{0.0};
};

// such a curve fitted to points, ending at the last of them
class GoingOnFitter
{
  public:
	GoingOnFitter(design const &Base, std::vector<glm::dvec2> const &Points)
	    : base{Base}, points{Points}, speed{std::max(1.0, Base.speed)}, start{plan_of(Base.start)}, heading{glm::normalize(Base.start_direction)}, side{Base.start_turn > 0 ? 1.0 : -1.0}, from{1.0 / Base.start_radius},
	      fromcant{std::max(0.0, Base.start_cant)}, held{Base.start_held}, target{Points.back()}, lateral{glm::dot(target - start, perpendicular(heading) * side)}, chord{glm::length(target - start)}
	{
	}
	GoingOnFitter(GoingOnFitter const &) = delete;
	GoingOnFitter &operator=(GoingOnFitter const &) = delete;

	std::optional<trace_stretch> fitted()
	{
		// none where the last point lies on the other side of the heading
		if (lateral < 1e-3 || chord < 1.0)
			return std::nullopt;
		seekOne();
		auto one{settledBest()};
		if (auto const alone{switchArc()}; alone.has_value() && (false == one.has_value() || alone->rms < one->rms))
			one = alone;
		// two arcs where one doesn't keep to the points and there are enough of them to tell
		if (points.size() >= 3 && (false == one.has_value() || one->worst > kPointsWithin))
		{
			seekTwo();
			if (auto const two{settledBest()}; two.has_value() && (false == one.has_value() || two->rms < 0.6 * one->rms))
				one = two;
		}
		return one;
	}

  private:
	static double curvatureOf(double const Logarithm) { return 1.0 / std::exp(std::clamp(Logarithm, std::log(kTraceRadiusMin), std::log(kTraceRadiusMax))); }
	std::vector<GoingSegment> segmentsOf(GoingShape const &Shape) const
	{
		std::vector<GoingSegment> segments{{from, Shape.curvatures.front(), Shape.in}};
		for (std::size_t i = 0; i < Shape.curvatures.size(); ++i)
		{
			if (i > 0)
				segments.emplace_back(Shape.curvatures[i - 1], Shape.curvatures[i], Shape.between[i - 1]);
			segments.emplace_back(Shape.curvatures[i], Shape.curvatures[i], Shape.arcs[i]);
		}
		segments.emplace_back(Shape.curvatures.back(), 0.0, Shape.out);
		segments.emplace_back(0.0, 0.0, Shape.straight);
		return segments;
	}
	double turnOf(GoingShape const &Shape) const
	{
		double turn{0.0};
		for (auto const &[first, last, length] : segmentsOf(Shape))
			turn += 0.5 * (first + last) * length;
		return turn;
	}
	GoingEnd endOf(GoingShape const &Shape) const
	{
		glm::dvec2 origin{start};
		glm::dvec2 direction{heading};
		for (auto const &[first, last, length] : segmentsOf(Shape))
		{
			if (length < 1e-9)
				continue;
			auto const local{spiral_point(first, last, length, length)};
			origin += direction * local.x + perpendicular(direction) * side * local.y;
			direction = turned(direction, side * local.angle);
		}
		return {origin, direction};
	}
	// the line of the shape in the plan, a point every half a metre about
	plan_line lineOf(GoingShape const &Shape) const
	{
		plan_line line;
		glm::dvec2 origin{start};
		glm::dvec2 direction{heading};
		double chainage{0.0};
		line.points.push_back(origin);
		line.chainages.push_back(0.0);
		for (auto const &[first, last, length] : segmentsOf(Shape))
		{
			if (length < 1e-6)
				continue;
			glm::dvec2 const across{perpendicular(direction) * side};
			int const count{std::clamp(static_cast<int>(std::ceil(length / 0.5)), 1, 400)};
			for (int i = 1; i <= count; ++i)
			{
				auto const local{spiral_point(first, last, length, length * i / count)};
				line.points.push_back(origin + direction * local.x + across * local.y);
				line.chainages.push_back(chainage + length * i / count);
			}
			auto const local{spiral_point(first, last, length, length)};
			origin += direction * local.x + across * local.y;
			direction = turned(direction, side * local.angle);
			chainage += length;
		}
		return line;
	}

	// the shape of the parameters: the square roots of the lengths of the transitions and of the straight, then for each arc but the
	// last the logarithm of its radius, the square root of its length and of the transition after it; the last arc, its radius and
	// length, Last. Held, going on from the diverging track of a switch, the transition in is none and the first arc of the radius of the
	// switch; a single arc so is given the square root of the straight after it in Last in place of its radius
	bool singleHeld(std::vector<double> const &Parameters) const { return held && Parameters.size() == 3; }
	GoingShape shaped(std::vector<double> const &Parameters, std::array<double, 2> const &Last) const
	{
		GoingShape result;
		result.in = held ? 0.0 : Parameters[0] * Parameters[0];
		result.out = Parameters[1] * Parameters[1];
		result.straight = Parameters[2] * Parameters[2];
		for (std::size_t i = 3; i + 2 < Parameters.size(); i += 3)
		{
			result.curvatures.push_back(held && i == 3 ? from : curvatureOf(Parameters[i]));
			result.arcs.push_back(Parameters[i + 1] * Parameters[i + 1]);
			result.between.push_back(Parameters[i + 2] * Parameters[i + 2]);
		}
		if (singleHeld(Parameters))
		{
			result.curvatures.push_back(from);
			result.straight = Last[0] * Last[0];
		}
		else
			result.curvatures.push_back(curvatureOf(Last[0]));
		result.arcs.push_back(Last[1] * Last[1]);
		return result;
	}
	// how far from the last point the shape ends; none where it turns back
	std::optional<glm::dvec2> miss(std::vector<double> const &Parameters, std::array<double, 2> const &Last) const
	{
		auto const trial{shaped(Parameters, Last)};
		if (turnOf(trial) > kPi - 1e-2)
			return std::nullopt;
		return endOf(trial).position - target;
	}
	// the radius and the length of the last arc bringing the end to the last point, the rest given: by Newton from the ones found last
	bool reach(std::vector<double> const &Parameters, std::array<double, 2> &Solution) const
	{
		auto at{Solution};
		for (int i = 0; i < 40; ++i)
		{
			auto const here{miss(Parameters, at)};
			if (false == here.has_value())
				return false;
			if (glm::length(*here) < 1e-5)
			{
				Solution = at;
				return true;
			}
			if (false == step(Parameters, *here, at))
				return false;
		}
		return false;
	}
	bool step(std::vector<double> const &Parameters, glm::dvec2 const &Here, std::array<double, 2> &At) const
	{
		constexpr double kStep{1e-6};
		auto byradius{At};
		byradius[0] += kStep;
		auto byarc{At};
		byarc[1] += kStep;
		auto const missradius{miss(Parameters, byradius)};
		auto const missarc{miss(Parameters, byarc)};
		if (false == missradius.has_value() || false == missarc.has_value())
			return false;
		auto const radial{(*missradius - Here) / kStep};
		auto const along{(*missarc - Here) / kStep};
		auto const determinant{radial.x * along.y - radial.y * along.x};
		if (std::abs(determinant) < 1e-12)
			return false;
		auto const stepradius{(along.x * Here.y - Here.x * along.y) / determinant};
		auto const steparc{(Here.x * radial.y - radial.x * Here.y) / determinant};
		// half a step of the logarithm of the radius at most, the curve not swinging round; of the root of the straight after an arc
		// held two
		auto const damped{std::min(1.0, (singleHeld(Parameters) ? 2.0 : 0.5) / std::max(std::abs(stepradius), 1e-12))};
		At[0] += stepradius * damped;
		if (singleHeld(Parameters))
			At[0] = std::abs(At[0]);
		At[1] = std::abs(At[1] + steparc * damped);
		return true;
	}

	// the length of the transition the norms ask for between the two curvatures
	double neededBetween(double const First, double const Second) const
	{
		auto const sharper{1.0 / std::max({First, Second, 1e-9})};
		auto const allowed{std::max(1.0, std::min(speed, speed_limit(sharper, base.norms)))};
		return std::min(between_curves(allowed, First, 0.0, Second, 0.0, base.norms), 0.9 * longest_transition(speed, sharper, base.norms));
	}
	bool residualsAt(std::vector<double> const &Parameters, std::vector<double> &Residuals)
	{
		// the transitions as long as the norms ask for where the points don't show them shorter: a metre short of it weighed as a millimetre
		// off a point, which only chooses among the shapes too few points leave open
		constexpr double kShort{0.001};
		auto at{solution};
		if (false == reach(Parameters, at))
			return false;
		solution = at;
		auto const trial{shaped(Parameters, at)};
		auto const line{lineOf(trial)};
		Residuals.clear();
		for (std::size_t i = 0; i + 1 < points.size(); ++i)
			Residuals.push_back(project_on(line, points[i]).offset);
		auto const last{1.0 / trial.curvatures.back()};
		auto const allowed{std::max(1.0, std::min(speed, speed_limit(last, base.norms)))};
		Residuals.push_back(kShort * std::max(0.0, neededBetween(from, trial.curvatures.front()) - trial.in));
		for (std::size_t i = 1; i < trial.curvatures.size(); ++i)
			Residuals.push_back(kShort * std::max(0.0, neededBetween(trial.curvatures[i - 1], trial.curvatures[i]) - trial.between[i - 1]));
		Residuals.push_back(kShort * std::max(0.0, std::min(transition_length(allowed, last, 0.0, base.norms), 0.9 * longest_transition(speed, last, base.norms)) - trial.out));
		// the curve ending at the last point where the points don't show a straight after it
		Residuals.push_back(kShort * trial.straight);
		return true;
	}
	// an arc of a compound curve shorter than the shortest one, a sharp one squeezed between two long transitions to bring the curve to
	// the points (R 21 m for a millimetre after R 229 m): no curve to lay, as the fit of the arcs through the points has it. The first arc
	// going on from a switch at its radius may be as short as it is
	bool kinked(GoingShape const &Shape) const
	{
		if (Shape.curvatures.size() < 2)
			return false;
		return std::any_of(Shape.arcs.begin() + (held ? 1 : 0), Shape.arcs.end(), [](double const Arc) { return Arc < kShortestArc; });
	}
	// the parameters fitted: all but those of a curve going on from a switch which the shape doesn't take, the transition in and the
	// radius of the first arc, or the straight after a single arc, which the reach finds then
	std::vector<std::size_t> looseOf(std::vector<double> const &Parameters) const
	{
		std::size_t const taken{singleHeld(Parameters) ? 2u : 3u};
		std::vector<std::size_t> loose;
		for (std::size_t i = 0; i < Parameters.size(); ++i)
			if (false == held || (i != 0 && i != taken))
				loose.push_back(i);
		return loose;
	}
	// the fit from the parameters and the last arc given, kept where it's the best one
	void attempt(std::vector<double> const &Parameters, std::array<double, 2> const &Start)
	{
		solution = Start;
		auto const loose{looseOf(Parameters)};
		auto const whole = [&Parameters, &loose](std::vector<double> const &Loose) {
			auto result{Parameters};
			for (std::size_t i = 0; i < loose.size(); ++i)
				result[loose[i]] = Loose[i];
			return result;
		};
		std::vector<double> fit;
		for (auto const i : loose)
			fit.push_back(Parameters[i]);
		residuals_of const residuals{[this, &whole](std::vector<double> const &Loose, std::vector<double> &Residuals) { return residualsAt(whole(Loose), Residuals); }};
		if (auto const cost{least_squares(fit, residuals)}; cost < lowest && false == kinked(shaped(whole(fit), solution)))
		{
			lowest = cost;
			best = whole(fit);
			bestsolution = solution;
		}
	}

	// two guesses of how far one arc turns: as the points head at the end, the base ending that way, and as the circle going on from the
	// start through the last point does
	std::vector<double> turns() const
	{
		std::vector<double> guesses;
		if (glm::length(base.end_direction) > 1e-9)
		{
			auto const ending{glm::normalize(base.end_direction)};
			auto turn{std::atan2(side * cross(heading, ending), glm::dot(heading, ending))};
			if (turn < 0.0)
				turn += 2.0 * kPi;
			if (turn > 1e-3 && turn < kPi - 2e-2)
				guesses.push_back(turn);
		}
		guesses.push_back(2.0 * std::asin(std::clamp(lateral / chord, 0.0, 1.0)));
		return guesses;
	}
	// one arc; held at the radius of a switch, as far round as the guess, the straight after it the rest of the way
	void seekOne()
	{
		for (auto const turn : turns())
			for (auto const length : {10.0, 25.0})
			{
				if (held)
				{
					auto const arc{std::max(1.0, base.start_radius * turn - 0.5 * length)};
					attempt({0.0, std::sqrt(length), 0.0}, {std::sqrt(std::max(1.0, chord - arc)), std::sqrt(arc)});
					continue;
				}
				auto const radius{std::clamp(chord / std::max(1e-3, 2.0 * std::sin(0.5 * turn)), kTraceRadiusMin, kTraceRadiusMax)};
				attempt({std::sqrt(length), std::sqrt(length), kSeed}, {std::log(radius), std::sqrt(std::max(1.0, radius * turn - length))});
			}
	}
	// two arcs: a flatter one going on from the end, even a straight about, then a sharper one, as where the line turns hard at the last
	// points. Going on from a switch, the first one of its radius, then a flatter or a sharper one
	void seekTwo()
	{
		auto const single{best.empty() || held ? std::array<double, 2>{std::log(std::clamp(chord, kTraceRadiusMin, kTraceRadiusMax)), std::sqrt(chord)} : bestsolution};
		auto const radius{std::exp(single[0])};
		lowest = std::numeric_limits<double>::max();
		best.clear();
		std::vector<double> const firsts{held ? std::vector<double>{base.start_radius} : std::vector<double>{base.start_radius, 2.0 * base.start_radius, 3000.0}};
		std::vector<double> const seconds{held ? std::vector<double>{0.5 * base.start_radius, 2.0 * base.start_radius} : std::vector<double>{0.5 * radius}};
		auto const shares{held ? std::array<double, 2>{0.15, 0.5} : std::array<double, 2>{0.4, 0.7}};
		for (auto const first : firsts)
			for (auto const second : seconds)
				for (auto const share : shares)
				{
					auto const along{std::max(1.0, share * chord)};
					attempt({std::sqrt(10.0), std::sqrt(10.0), kSeed, std::log(first), std::sqrt(along), std::sqrt(10.0)}, {std::log(std::max(kTraceRadiusMin, second)), std::sqrt(std::max(1.0, (1.0 - share) * chord))});
				}
	}

	std::optional<trace_stretch> settledBest() const
	{
		if (best.empty())
			return std::nullopt;
		return settle(shaped(best, bestsolution), false);
	}
	// held, the arc of the switch alone, as far round as abreast of the last point seen from its centre and ending there: as the points
	// clicked along it show it, no transition out of it bringing it to a point on it
	std::optional<trace_stretch> switchArc() const
	{
		if (false == held)
			return std::nullopt;
		auto const centre{start + perpendicular(heading) * side * base.start_radius};
		auto const outward{target - centre};
		auto sweep{std::fmod(side * (std::atan2(outward.y, outward.x) - std::atan2(start.y - centre.y, start.x - centre.x)), 2.0 * kPi)};
		if (sweep < 0.0)
			sweep += 2.0 * kPi;
		if (false == (glm::length(outward) > 0.5 && sweep > 1e-3 && sweep < kPi - 2e-2))
			return std::nullopt;
		GoingShape arc;
		arc.curvatures = {from};
		arc.arcs = {base.start_radius * sweep};
		return settle(arc, true);
	}
	// Abreast: the shape ends abreast of the last point, not on it
	std::optional<trace_stretch> settle(GoingShape const &Found, bool const Abreast) const
	{
		auto const [end, leaving]{endOf(Found)};
		if (false == Abreast && glm::distance(end, target) > 0.01)
			return std::nullopt;
		// laid as the design lays a curve going on from an adjoining one: its vertex where the straights cross, its radii scaled to make
		// the tangent before it reach the start, which they do
		design laid{base};
		laid.end = {end.x, base.end.y, end.y};
		laid.end_direction = leaving;
		laid.end_curved = false;
		laid.end_reserve = 0.0;
		laid.vertices.assign(1, vertex{});
		glm::dvec2 meeting;
		if (false == tangent_intersection(laid, meeting))
			return std::nullopt;
		laid.vertices.front() = curveOf(Found, meeting);
		auto stretch{stretch_of(laid, points)};
		if (stretch.has_value())
		{
			stretch->leaving = leaving;
			stretch->ending = end;
		}
		return stretch;
	}
	vertex curveOf(GoingShape const &Found, glm::dvec2 const &Position) const
	{
		vertex curve;
		curve.position = Position;
		curve.radius = 1.0 / Found.curvatures.front();
		curve.transition_in = Found.in;
		curve.transition_out = Found.out;
		if (Found.curvatures.size() < 2)
		{
			curve.cant = curved_cant(curve.radius, Found.in, Found.out, fromcant, speed, base.norms);
			return curve;
		}
		// the shares of the arcs by how far they turn
		curve.compound = true;
		curve.share = std::max(1e-6, Found.arcs.front() * Found.curvatures.front());
		for (std::size_t i = 1; i < Found.curvatures.size(); ++i)
		{
			compound_arc arc;
			arc.radius = 1.0 / Found.curvatures[i];
			arc.transition = Found.between[i - 1];
			arc.share = std::max(1e-6, Found.arcs[i] * Found.curvatures[i]);
			curve.arcs.push_back(arc);
		}
		curve.cant = 0.0;
		return curve;
	}

	// the square root of the straight to start from: off nought, where the fit couldn't move it
	static constexpr double kSeed{0.5};

	design const &base;
	std::vector<glm::dvec2> const &points;
	double speed;
	glm::dvec2 start;
	glm::dvec2 heading;
	double side;
	double from; // the curvature and the cant of the adjoining track
	double fromcant;
	bool held; // going on from the diverging track of a switch: its first arc of the radius of the switch, with no transition before it
	glm::dvec2 target;
	double lateral;
	double chord;
	std::array<double, 2> solution{}; // the last arc as the reach found it last
	std::vector<double> best;
	std::array<double, 2> bestsolution{};
	double lowest{std::numeric_limits<double>::max()};
};

} // namespace

namespace
{

// how far the line turns from its first straight along the points to its last one, to the left positive, a half circle and more told apart
// from the shorter way round
double turnAlong(design const &Base, std::vector<glm::dvec2> const &Points, bool const Toend)
{
	auto heading{glm::normalize(Base.start_direction)};
	auto at{plan_of(Base.start)};
	auto total{0.0};
	auto const towards = [&heading, &total](glm::dvec2 const &Next) {
		total += geometry::signed_angle(heading, Next);
		heading = Next;
	};
	for (auto const &point : Points)
		if (auto const chord{point - at}; glm::length(chord) > 0.5)
		{
			towards(glm::normalize(chord));
			at = point;
		}
	if (Toend)
		towards(glm::normalize(Base.end_direction));
	return total;
}

// a curve of one radius turning by about a half circle or more, from the straight the design starts with along the points to the last one of
// them, where it ends heading as it does there
class WideTurn
{
  public:
	WideTurn(design const &Base, std::vector<glm::dvec2> const &Points) : base{Base}, points{Points}, turn{turnAlong(Base, Points, true)}, side{turn > 0.0 ? 1 : -1} {}

	std::optional<trace_stretch> fitted() const
	{
		if (points.size() < 3 || glm::length(base.start_direction) < 1e-9)
			return std::nullopt;
		residuals_of const residuals{[this](std::vector<double> const &Parameters, std::vector<double> &Residuals) { return laid_residuals(chained(shapeOf(Parameters)).shape, points, Residuals); }};
		// near the curve first, by the plain distances: the ones told less of further off lead there slowly
		residuals_of const distances{[this](std::vector<double> const &Parameters, std::vector<double> &Residuals) { return offsetsFrom(shapeOf(Parameters), Residuals); }};
		std::vector<double> best;
		auto lowest{std::numeric_limits<double>::max()};
		// from the start on, and with a straight before the curve
		for (auto const lead : {0.0, 0.1, 0.25})
		{
			auto const first{started(lead)};
			std::vector parameters{first.lead / kScale, std::log(first.radius) / kLogScale, std::sqrt(first.transition) / kRoot};
			least_squares(parameters, distances);
			if (auto const cost{least_squares(parameters, residuals)}; cost < lowest)
			{
				lowest = cost;
				best = parameters;
			}
		}
		if (best.empty())
			return std::nullopt;
		// the transitions half as long as the norms ask for at least, where the points don't show how long they are: the rest fitted to them
		auto const shape{shapeOf(best)};
		auto const shortest{std::sqrt(std::min(std::floor(0.5 * wanted(shape.radius)), 0.4 * kPi * shape.radius)) / kRoot};
		std::optional<Shape> chosen;
		lowest = std::numeric_limits<double>::max();
		for (auto const transition : {shortest, std::max(shortest, best.back())})
		{
			residuals_of const rest{[this, transition](std::vector<double> const &Parameters, std::vector<double> &Residuals) { return laid_residuals(chained(shapeOf({Parameters[0], Parameters[1], transition})).shape, points, Residuals); }};
			std::vector parameters{best[0], best[1]};
			if (auto const cost{least_squares(parameters, rest)}; cost < lowest)
			{
				lowest = cost;
				chosen = shapeOf({parameters[0], parameters[1], transition});
			}
		}
		return chosen.has_value() ? laid(*chosen) : std::nullopt;
	}

  private:
	// the parameters a small part of what they stand for: the step the fit takes its derivatives with moves the curve more than the chords
	// the points are measured against do
	static constexpr double kScale{5000.0};
	static constexpr double kLogScale{20.0};
	static constexpr double kRoot{30.0};
	static constexpr double kWidest{340.0 * kPi / 180.0};
	struct Shape
	{
		double lead{0.0};
		double radius{0.0};
		double transition{0.0};
		double turn{0.0}; // of the whole curve, positive
	};

	bool offsetsFrom(Shape const &Curve, std::vector<double> &Offsets) const
	{
		auto const chain{chained(Curve)};
		auto const line{sample_plan(chain.shape, 0.0, chain.shape.length, std::clamp(chain.shape.length / 300.0, 0.5, 4.0))};
		Offsets.clear();
		for (auto const &point : points)
			Offsets.push_back(project_on(line, point).offset);
		return true;
	}
	Shape started(double const Lead) const
	{
		auto length{0.0};
		auto at{plan_of(base.start)};
		for (auto const &point : points)
		{
			length += glm::distance(at, point);
			at = point;
		}
		auto const angle{std::clamp(std::abs(turn), 1.0, kWidest)};
		auto const radius{std::clamp(length * (1.0 - Lead) / angle, kTraceRadiusMin, kTraceRadiusMax)};
		return {length * Lead, radius, 0.25 * wanted(radius), angle};
	}
	double speedAt(double const Radius) const { return std::max(1.0, std::min(std::max(1.0, base.speed), speed_limit(Radius, base.norms))); }
	double wanted(double const Radius) const { return recommend(speedAt(Radius), Radius, base.norms).transition; }
	Shape shapeOf(std::vector<double> const &Parameters) const
	{
		Shape shape;
		shape.lead = std::max(-std::max(0.0, base.start_reserve), Parameters[0] * kScale);
		shape.radius = std::exp(std::clamp(Parameters[1] * kLogScale, std::log(kTraceRadiusMin), std::log(kTraceRadiusMax)));
		// the two transitions turn no more than most of the curve
		shape.transition = std::min({kRoot * kRoot * Parameters[2] * Parameters[2], longest_transition(base.speed, shape.radius, base.norms), 0.4 * kPi * shape.radius});
		reachLast(shape);
		return shape;
	}
	// the curve turned as far as it takes to end abreast of the last point
	void reachLast(Shape &Curve) const
	{
		auto low{std::max(0.5 * kPi, std::abs(turn) - 0.8)};
		auto high{std::min(kWidest, std::abs(turn) + 0.8)};
		for (int i = 0; i < 40; ++i)
		{
			Curve.turn = 0.5 * (low + high);
			auto const chain{chained(Curve)};
			(glm::dot(chain.direction, points.back() - chain.position) > 0.0 ? low : high) = Curve.turn;
		}
	}
	element_chain chained(Shape const &Curve) const
	{
		element_chain chain;
		chain.direction = glm::normalize(base.start_direction);
		chain.position = plan_of(base.start) + chain.direction * std::min(0.0, Curve.lead);
		auto const curvature{side / Curve.radius};
		chain_straight(chain, std::max(0.0, Curve.lead));
		chain_spiral(chain, 0.0, curvature, Curve.transition, 0.0, 0.0);
		chain_arc(chain, curvature, Curve.radius * Curve.turn - Curve.transition, 0.0);
		chain_spiral(chain, curvature, 0.0, Curve.transition, 0.0, 0.0);
		chain.shape.valid = true;
		return chain;
	}
	std::optional<trace_stretch> laid(Shape const &Curve) const
	{
		auto const chain{chained(Curve)};
		auto line{base};
		line.end = {chain.position.x, base.end.y, chain.position.y};
		line.end_direction = chain.direction;
		line.end_reserve = 0.0;
		vertex curve;
		plain_curve(curve, Curve.radius, Curve.transition, std::max(1.0, base.speed), base.norms);
		line.vertices = {curve};
		// a curve beginning before the start: split from there, its first vertex measured from the start again
		auto const before{std::min(0.0, Curve.lead)};
		auto const start{plan_of(base.start) + glm::normalize(base.start_direction) * before};
		line.start = {start.x, base.start.y, start.y};
		line.start_reserve = 0.0;
		if (false == split_curve(line, side * Curve.turn, chain.shape.length))
			return std::nullopt;
		line.start = base.start;
		line.start_reserve = base.start_reserve;
		line.vertices.front().offset += before;
		auto result{stretch_of(line, points)};
		if (result.has_value())
		{
			result->leaving = line.end_direction;
			result->ending = chain.position;
		}
		return result;
	}

	design const &base;
	std::vector<glm::dvec2> const &points;
	double turn;
	int side;
};

// the same between two straights both given: how far along the first of them the curve goes is all there's left to find
std::optional<trace_stretch> wideBetween(design const &Base, std::vector<glm::dvec2> const &Points)
{
	auto start{Base};
	start.vertices.clear();
	start.start_curved = false;
	start.end_curved = false;
	std::optional<trace_stretch> best;
	auto bestalong{0.0};
	auto const consider = [&start, &best, &bestalong, &Points](double const Along) {
		auto trial{start};
		if (false == split_turn(trial, true, Along))
			return;
		if (auto const laid{stretch_of(trial, Points)}; laid.has_value() && (false == best.has_value() || laid->rms < best->rms))
		{
			best = laid;
			bestalong = Along;
		}
	};
	auto const reach{std::accumulate(Points.begin(), Points.end(), 1.0, [&Base](double const Most, glm::dvec2 const &Point) { return std::max(Most, glm::distance(plan_of(Base.start), Point)); })};
	constexpr int kSteps{30};
	for (int i = 0; i <= kSteps; ++i)
		consider(2.0 * reach * i / kSteps);
	auto step{reach / kSteps};
	while (step > 0.02)
	{
		for (auto const way : {-1.0, 1.0})
			consider(std::max(0.0, bestalong + way * step));
		step *= 0.5;
	}
	return best;
}

} // namespace

bool turns_wide(design const &Base, std::vector<glm::dvec2> const &Points)
{
	constexpr double kWide{155.0 * kPi / 180.0};
	return Points.size() >= 3 && glm::length(Base.start_direction) > 1e-9 && glm::length(Base.end_direction) > 1e-9 && std::abs(turnAlong(Base, Points, true)) > kWide;
}

namespace
{

// the last two points clicked on the straight after a wide curve: the curve between that straight and the one it starts from, ending at the
// last point. None where the points don't keep to it, or lie closer to the curve going on to the last of them, as far as Open is from it
std::optional<trace_stretch> wideOntoStraight(design const &Base, std::vector<glm::dvec2> const &Points, std::optional<trace_stretch> const &Open)
{
	if (Points.size() < 4)
		return std::nullopt;
	auto const &last{Points.back()};
	auto const chord{last - Points[Points.size() - 2]};
	if (glm::length(chord) < 1.0)
		return std::nullopt;
	auto line{Base};
	line.end = {last.x, Base.end.y, last.y};
	line.end_direction = glm::normalize(chord);
	line.end_reserve = 0.0;
	if (false == turns_wide(line, Points))
		return std::nullopt;
	auto straight{wideBetween(line, Points)};
	if (false == straight.has_value())
		return std::nullopt;
	line.vertices = straight->vertices;
	if (false == halves_of_turn(line))
		return std::nullopt;
	if (Open.has_value() && straight->worst > 0.5 * std::max(Open->worst, glm::distance(Open->ending, last)))
		return std::nullopt;
	straight->leaving = line.end_direction;
	straight->ending = last;
	return straight;
}

} // namespace

trace_stretch fit_going_on(design const &Base, std::vector<glm::dvec2> const &Points)
{
	if (false == Base.start_curved)
	{
		auto const open{WideTurn{Base, Points}.fitted()};
		return wideOntoStraight(Base, Points, open).value_or(open.value_or(trace_stretch{}));
	}
	if (Points.empty() || false == Base.start_curved || Base.start_radius <= 0.0 || glm::length(Base.start_direction) < 1e-9)
		return {};
	return GoingOnFitter{Base, Points}.fitted().value_or(trace_stretch{});
}

namespace
{

// two curves with a straight between them laid from their parameters: the direction of the straight, its distance from the start across
// it, the logarithms of the radii, then the square roots of the lengths of the transitions of each curve, or none: the Transition given
class TwoCurves
{
  public:
	TwoCurves(design const &Base, double const Transition, double const Speed)
	    : base{Base}, transition{Transition}, speed{Speed}, start{plan_of(Base.start)}, startdirection{glm::normalize(Base.start_direction)}, end{plan_of(Base.end)}, enddirection{glm::normalize(Base.end_direction)}
	{
	}
	// the parameters without the transitions
	static constexpr std::size_t kParameters{4};

	// false where the straight doesn't meet the ones of the ends one after another
	bool shaped(std::vector<double> const &Parameters, design &Trial) const
	{
		glm::dvec2 const direction{std::cos(Parameters[0]), std::sin(Parameters[0])};
		glm::dvec2 const across{-direction.y, direction.x};
		auto const meet = [this, &across, &Parameters](glm::dvec2 const &From, glm::dvec2 const &Along, double &Distance) {
			auto const denominator{glm::dot(across, Along)};
			if (std::abs(denominator) < 1e-9)
				return false;
			Distance = (Parameters[1] - glm::dot(across, From - start)) / denominator;
			return Distance > 0.0;
		};
		double first;
		double second;
		if (false == meet(start, startdirection, first) || false == meet(end, -enddirection, second))
			return false;
		if (glm::dot((end - enddirection * second) - (start + startdirection * first), direction) <= 0.0)
			return false;
		Trial = base;
		Trial.vertices.assign(2, vertex{});
		Trial.vertices[0].offset = first;
		Trial.vertices[1].offset = second;
		for (std::size_t i = 0; i < 2; ++i)
		{
			auto const radius{std::exp(std::clamp(Parameters[2 + i], std::log(kTraceRadiusMin), std::log(kTraceRadiusMax)))};
			auto const length{Parameters.size() > kParameters ? Parameters[kParameters + i] * Parameters[kParameters + i] : transition};
			plain_curve(Trial.vertices[i], radius, std::min({length, radius * vertex_deflection(Trial, i), longest_transition(speed, radius, Trial.norms)}), speed, Trial.norms);
		}
		return true;
	}
	// the parameters following the points best, first with the transitions given, then with those of each curve too; empty where none do.
	// Guess: the logarithm of the radii to start from
	std::vector<double> fitted(std::vector<glm::dvec2> const &Points, double const Guess) const
	{
		residuals_of const residuals{[this, &Points](std::vector<double> const &Parameters, std::vector<double> &Residuals) {
			design trial;
			return shaped(Parameters, trial) && stretch_residuals(trial, Points, Residuals);
		}};
		std::vector<double> best;
		auto lowest{std::numeric_limits<double>::max()};
		// started from the lines through neighbouring points spread over the stretch, short of the two on the straight at its end
		auto const pairs{Points.size() - 2};
		auto const starts{std::min<std::size_t>(4, pairs)};
		for (std::size_t s = 0; s < starts; ++s)
		{
			auto const i{starts > 1 ? s * (pairs - 1) / (starts - 1) : 0};
			auto along{Points[i + 1] - Points[i]};
			if (glm::length(along) < 1e-3)
				continue;
			if (glm::dot(along, end - start) < 0.0)
				along = -along;
			auto const angle{std::atan2(along.y, along.x)};
			glm::dvec2 const across{-std::sin(angle), std::cos(angle)};
			std::vector parameters{angle, glm::dot(across, Points[i] - start), Guess, Guess};
			if (auto const cost{least_squares(parameters, residuals)}; cost < lowest)
			{
				lowest = cost;
				best = parameters;
			}
		}
		if (best.empty())
			return best;
		auto longer{best};
		longer.push_back(std::sqrt(std::max(transition, 10.0)));
		longer.push_back(longer.back());
		return least_squares(longer, residuals) < lowest ? longer : best;
	}

  private:
	design const &base;
	double transition;
	double speed;
	glm::dvec2 start;
	glm::dvec2 startdirection;
	glm::dvec2 end;
	glm::dvec2 enddirection;
};

// the shapes of a stretch through points tried one after another, from the simplest one, the best kept
class StretchChooser
{
  public:
	StretchChooser(design const &Base, std::vector<glm::dvec2> const &Points, int const Radii, bool const Straights)
	    : base{Base}, points{Points}, radii{Radii}, straights{Straights}, speed{std::max(1.0, Base.speed)}, startdirection{glm::normalize(Base.start_direction)}, enddirection{glm::normalize(Base.end_direction)}
	{
	}
	trace_stretch const &choose()
	{
		tryStraight();
		tryOne();
		tryTwo();
		tryChain();
		return chosen;
	}

  private:
	// one compound curve with an arc flattened to a straight between its curves, where straights between curves may be laid
	bool flat() const { return straights && chosen.valid && chosen.vertices.size() == 1 && flattened(chosen.vertices.front()); }
	// a shape with more curves is taken where it follows the points much closer than the simpler one, which doesn't keep to them; curves
	// with straights between them over such a compound curve where they keep to the points about as closely
	void take(std::optional<trace_stretch> const &Candidate)
	{
		if (false == Candidate.has_value())
			return;
		if (false == chosen.valid || (chosen.rms > kStretchClose && Candidate->rms < 0.6 * chosen.rms) ||
		    (flat() && Candidate->vertices.size() >= 2 && Candidate->rms < std::max(kStretchClose, 2.0 * chosen.rms)))
			chosen = *Candidate;
	}
	static bool loose(trace_stretch const &Stretch) { return Stretch.rms > kStretchClose || Stretch.worst > kPointsWithin; }

	// one straight, where the two are one
	void tryStraight()
	{
		auto const offset{plan_of(base.end) - plan_of(base.start)};
		if (false == (glm::dot(startdirection, enddirection) > std::cos(2e-3) && std::abs(cross(startdirection, offset)) < 0.25 && glm::dot(startdirection, offset) > 0.0))
			return;
		auto straight{base};
		straight.vertices.clear();
		auto const along{glm::dot(startdirection, offset)};
		straight.end = {base.start.x + startdirection.x * along, base.end.y, base.start.z + startdirection.y * along};
		straight.end_direction = startdirection;
		take(stretch_of(straight, points));
	}

	// one curve where the straights meet: the radius of a plain arc first, then the radius and the transitions together; the radii of
	// a compound curve where one radius doesn't keep to the points, or where they're asked for
	void tryOne()
	{
		if (glm::dvec2 meeting; false == tangent_intersection(base, meeting))
			return;
		auto single{base};
		single.vertices.assign(1, vertex{});
		auto &curve{single.vertices.front()};
		curve.cant = 0.0;
		curve.transition_out = curve.cant;
		curve.transition_in = curve.transition_out;
		if (int const side{cross(startdirection, enddirection) > 0.0 ? 1 : -1}; adjoins(true, side) || adjoins(false, side))
			one = goingOn(single, adjoins(true, side));
		else if (auto const arc{fit_trace(single, 0, points, 1)}; arc.valid)
			one = apart(single, arc.fitted);
		take(one);
	}
	// the adjoining track at the start, or at the end, is a curve turning the way of Side
	bool adjoins(bool const Start, int const Side) const
	{
		if (Start)
			return base.start_curved && base.start_radius > 0.0 && base.start_turn == Side;
		return base.end_curved && base.end_radius > 0.0 && base.end_turn == Side;
	}
	// a curve going on from the curve of the adjoining track at the start, or into the one at the end, turning its way: the
	// transitions the points show, the radius the one which begins it there; the radii of a compound curve where they're asked for
	// or one doesn't keep to the points
	std::optional<trace_stretch> goingOn(design &Single, bool const Fromstart) const
	{
		Single.vertices.front().radius = Fromstart ? base.start_radius : base.end_radius;
		// going on from the diverging track of a switch: at its radius, the transition on the other side of the arc making it begin there
		if (Fromstart ? base.start_held : base.end_held)
			return stretch_of(Single, points);
		fit_curved(Single, 0, points, Fromstart);
		auto const plain{stretch_of(Single, points)};
		// a compound curve where one radius doesn't keep to points enough for two; where it doesn't reach the end at all, as where a
		// curve sharper than the one it goes on from ends the stretch, of two radii from fewer points too
		if (radii == 1 || (plain.has_value() && (points.size() < 4 || (radii <= 1 && false == loose(*plain)))))
			return plain;
		auto const compound{goingOnCompound(Single, Fromstart)};
		return compound.has_value() && (radii > 1 || false == plain.has_value() || compound->rms < 0.75 * plain->rms) ? compound : plain;
	}
	// its transition from the curve of the adjoining track as long as the norms ask for at least, the curvature not jumping at the joint
	std::optional<trace_stretch> goingOnCompound(design const &Single, bool const Fromstart) const
	{
		auto const fit{fit_trace(Single, 0, points, radii > 1 ? radii : 2)};
		if (false == fit.valid || false == fit.fitted.compound)
			return std::nullopt;
		auto several{Single};
		several.vertices.front() = fit.fitted;
		fit_compound(several, 0, points);
		auto &shape{several.vertices.front()};
		auto const joining{Fromstart || shape.arcs.empty() ? shape.radius : shape.arcs.back().radius};
		auto const adjoining{Fromstart ? base.start_radius : base.end_radius};
		auto const allowed{std::max(1.0, std::min(speed, speed_limit(std::min(joining, adjoining), base.norms)))};
		auto const needed{std::min(between_curves(allowed, 1.0 / adjoining, std::max(0.0, Fromstart ? base.start_cant : base.end_cant), 1.0 / std::max(1.0, joining), 0.0, base.norms),
		                           0.9 * longest_transition(speed, adjoining, base.norms))};
		auto &between{Fromstart ? shape.transition_in : shape.transition_out};
		between = std::max(between, std::round(needed));
		return stretch_of(several, points);
	}
	// a curve between two straights, from the arc fitted
	std::optional<trace_stretch> apart(design &Single, vertex const &Arc) const
	{
		Single.vertices.front() = Arc;
		fit_curve(Single, 0, points);
		// a fit running off to the largest radius, its transitions eating the arc, is two transitions meeting
		std::optional<trace_stretch> best;
		if (auto const runaway{Single.vertices.front().radius > 0.95 * kTraceRadiusMax}; false == runaway)
			best = stretch_of(Single, points);
		if (auto const spirals{meeting(Single, Arc.radius)}; spirals.has_value() && (false == best.has_value() || spirals->rms < best->rms))
			best = spirals;
		// a compound curve is the one curve which keeps to the points the closest: of as few radii as keep within kPointsWithin of
		// them, up to three, or up to eight where three don't; fitted with the transitions between the arcs from several starts,
		// the problem having more than one bottom
		if (best.has_value() && radii != 1 && (radii > 1 || loose(*best)))
			if (auto const compound{compoundOf(Single)}; compound.has_value() && closer(*compound, *best))
				best = compound;
		return best;
	}
	// two transitions meeting, the radius they meet at sought from the one given
	std::optional<trace_stretch> meeting(design const &Single, double const Radius) const
	{
		auto spirals{Single};
		spirals.vertices.front() = {};
		spirals.vertices.front().spirals = true;
		residuals_of const peak{[this, &spirals](std::vector<double> const &Parameters, std::vector<double> &Residuals) {
			auto trial{spirals};
			trial.vertices.front().radius = std::exp(std::clamp(Parameters[0], std::log(kTraceRadiusMin), std::log(kTraceRadiusMax)));
			return stretch_residuals(trial, points, Residuals);
		}};
		std::vector radius{std::log(std::clamp(Radius, kTraceRadiusMin, kTraceRadiusMax))};
		least_squares(radius, peak);
		spirals.vertices.front().radius = std::round(std::exp(std::clamp(radius[0], std::log(kTraceRadiusMin), std::log(kTraceRadiusMax))));
		return stretch_of(spirals, points);
	}
	std::optional<trace_stretch> compoundOf(design const &Single) const
	{
		std::optional<trace_stretch> compound;
		if (auto const fit{fit_trace(Single, 0, points, radii)}; fit.valid && fit.fitted.compound)
		{
			auto several{Single};
			several.vertices.front() = fit.fitted;
			fit_compound(several, 0, points);
			compound = stretch_of(several, points);
		}
		// no more radii than half the points: a few points clicked a little off don't show a curve of many radii
		if (auto const more{fit_arcs(Single, points, radii > 1 ? radii : std::clamp(static_cast<int>(points.size()) / 2, 2, 8))}; more.has_value() && (false == compound.has_value() || more->worst < compound->worst))
			compound = more;
		return compound;
	}
	// one with an arc as flat as a straight between its curves only where it keeps to all the points much closer: not to come
	// nearer to a point clicked a little off, sharp curves either side of a straight
	bool closer(trace_stretch const &Compound, trace_stretch const &Plain) const
	{
		return radii > 1 || Compound.rms < 0.75 * Plain.rms || (Plain.worst > kPointsWithin && Compound.worst < Plain.worst && (Compound.vertices.empty() || false == flattened(Compound.vertices.front())));
	}

	// two curves with a straight between them, turning the same way or not: the straight is where the points keep to a line between
	// the curves
	void tryTwo()
	{
		if (auto const wanted{false == chosen.valid || chosen.rms > kStretchClose || flat()}; false == straights || points.size() <= TwoCurves::kParameters || false == wanted)
			return;
		auto const known{one.has_value() && false == one->vertices.empty()};
		TwoCurves const shape{base, known ? one->vertices.front().transition_in : 0.0, speed};
		auto const best{shape.fitted(points, std::log(known ? std::max(kTraceRadiusMin, one->vertices.front().radius) : 1000.0))};
		design two;
		if (best.empty() || false == shape.shaped(best, two))
			return;
		// a curve ending at the last point, filling the room up to the end, as it was laid
		two = settled_curves(two, speed);
		auto const laid{compute(two)};
		if (false == soundPair(laid))
			return;
		if (auto const candidate{stretch_of(two, points)}; candidate.has_value() && separate(laid_curves(laid), *candidate))
			take(candidate);
	}
	// not where a curve ran to the end of the radii tried, turns hardly at all, or doesn't fit between the straights: the points made
	// the fit find two curves where they show one. A curve of the two going on from the curve of an adjoining track has its transitions
	// tied together here, to the straight and between the curves alike: none such, the one curve going on from it is fitted on its own
	static bool soundPair(result const &Laid)
	{
		return Laid.valid && Laid.radius_warnings.empty() && Laid.curves.size() == 2 && std::ranges::all_of(Laid.curves, [](curve_report const &Curve) {
			return Curve.radius > 1.05 * kTraceRadiusMin && Curve.radius < 0.95 * kTraceRadiusMax && Curve.deflection > 0.25 * kPi / 180.0 && Curve.curvature_in <= 0.0 && Curve.curvature_out <= 0.0;
		});
	}
	// one compound curve rather than two turning the same way with a short straight between them; two such only where the
	// straight is long and they keep to the points much closer
	bool separate(std::vector<laid_curve> const &Curves, trace_stretch const &Pair) const
	{
		if (Curves.size() != 2 || Curves[0].side != Curves[1].side)
			return true;
		return Curves[1].from - Curves[0].to >= shortest_between(base) && (false == chosen.valid || Pair.rms < 0.5 * chosen.rms || flat());
	}

	// a reverse curve, or more curves turning to and fro or the same way with straights between them; of no more curves than the two
	// fitted above, the closer one
	void tryChain()
	{
		if (auto const wanted{false == chosen.valid || chosen.rms > kStretchClose || chosen.vertices.size() >= 2 || flat()}; false == wanted)
			return;
		auto const chain{fit_chain(base, points, speed, straights)};
		if (chain.has_value() && chosen.valid && chosen.vertices.size() >= 2 && chain->vertices.size() <= chosen.vertices.size() && chain->rms < chosen.rms)
			chosen = *chain;
		else
			take(chain);
	}

	design const &base;
	std::vector<glm::dvec2> const &points;
	int radii;
	bool straights;
	double speed;
	glm::dvec2 startdirection;
	glm::dvec2 enddirection;
	trace_stretch chosen;
	std::optional<trace_stretch> one; // the best of one curve
};

} // namespace

trace_stretch fit_trace_stretch(design const &Base, std::vector<glm::dvec2> const &Points, int const Radii, bool const Straights)
{
	if (Points.empty() || glm::length(Base.start_direction) < 1e-9 || glm::length(Base.end_direction) < 1e-9)
		return {};
	if (turns_wide(Base, Points))
		if (auto const wide{wideBetween(Base, Points)}; wide.has_value())
			return *wide;
	return StretchChooser{Base, Points, Radii, Straights}.choose();
}

stretch_fitter::~stretch_fitter()
{
	{
		std::scoped_lock lock{m_mutex};
		m_stop = true;
	}
	m_wake.notify_all();
	if (m_thread.joinable())
		m_thread.join();
}

void stretch_fitter::ask(request Request)
{
	{
		std::scoped_lock lock{m_mutex};
		if (auto const same = [&](std::vector<double> const &Key) { return Key == Request.key; }; std::ranges::any_of(m_asked, [&](request const &Asked) { return same(Asked.key); }) || (m_fitting.has_value() && same(m_fitting->key)) ||
		    std::ranges::any_of(m_results, [&](auto const &Result) { return same(Result.first); }))
			return;
		m_asked.push_back(std::move(Request));
		// the cursor moves on: what was asked for long ago waits no more
		if (constexpr std::size_t kWaiting{8}; m_asked.size() > kWaiting)
			m_asked.erase(m_asked.begin());
		if (false == m_thread.joinable())
			m_thread = std::jthread{[this]() { work(); }};
	}
	m_wake.notify_one();
}

bool stretch_fitter::done(std::vector<double> const &Key, trace_stretch &Fit) const
{
	std::scoped_lock lock{m_mutex};
	for (auto const &[resultFirst, resultSecond] : m_results)
		if (resultFirst == Key)
		{
			Fit = resultSecond;
			return true;
		}
	return false;
}

bool stretch_fitter::latest(std::vector<double> &Key, trace_stretch &Fit) const
{
	std::scoped_lock lock{m_mutex};
	if (m_results.empty())
		return false;
	Key = m_results.front().first;
	Fit = m_results.front().second;
	return true;
}

void stretch_fitter::work()
{
	std::unique_lock lock{m_mutex};
	for (;;)
	{
		m_wake.wait(lock, [this]() { return m_stop || false == m_asked.empty(); });
		if (m_stop)
			return;
		// the one asked for last first: it's what the cursor shows now
		m_fitting = std::move(m_asked.back());
		m_asked.pop_back();
		auto const asked{*m_fitting};
		lock.unlock();
		auto fit{asked.going ? fit_going_on(asked.base, asked.points) : fit_trace_stretch(asked.base, asked.points, asked.radii, asked.straights)};
		lock.lock();
		constexpr std::size_t kKept{16};
		m_results.emplace(m_results.begin(), asked.key, std::move(fit));
		if (m_results.size() > kKept)
			m_results.pop_back();
		m_fitting.reset();
	}
}

}
