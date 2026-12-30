/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/layout/layoutLine.hpp"
#include "editor/editorGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <numbers>
#include <optional>

namespace layout
{

namespace
{

double constexpr kSame{1e-6}; // m: a straight shorter than this is none, a curve within this of its node begins at it
double constexpr kCantStep{0.5}; // mm: a smaller change isn't a step of the cant (the norms engine takes it alike)
double constexpr kRailBase{1500.0}; // mm between the middles of the rail heads, the base of the roll

double sign_of(double const Value)
{
	return Value < 0.0 ? -1.0 : 1.0;
}

// the elements of the curve after one another from the frame of the tangent point: the next starts where the last ended
void chain(std::vector<element> &Elements, element Element, glm::dvec2 &Origin, glm::dvec2 &Direction)
{
	Element.origin = Origin;
	Element.direction = Direction;
	Origin = Element.position(Element.length);
	Direction = glm::normalize(Element.tangent(Element.length));
	Elements.push_back(Element);
}

element in_frame(element Element, glm::dvec2 const &Origin, glm::dvec2 const &Direction)
{
	auto const left{left_of(Direction)};
	Element.origin = Origin + Direction * Element.origin.x + left * Element.origin.y;
	Element.direction = glm::normalize(Direction * Element.direction.x + left * Element.direction.y);
	return Element;
}

std::optional<double> tier_value(norms::thresholds const &Limits)
{
	for (auto const *bound : {&Limits.prefer, &Limits.warn, &Limits.block})
		if (bound->has_value())
			return (*bound)->value;
	return std::nullopt;
}

// what each element is in its curve: the transitions there are, first and last, and the arc between them
void name_roles(std::vector<element> &Elements, bool const In, bool const Out)
{
	for (auto &element : Elements)
		element.role = element_role::arc;
	if (Out)
		Elements.back().role = element_role::transition_out;
	if (In)
		Elements.front().role = element_role::transition_in;
}

// the line laid between its ends, a step after another: each false, with the reason in the errors, where the line can't be laid as given
class line_solver
{
  public:
	line_solver(line_shape const &Shape, end_condition const &Start, end_condition const &End) : m_shape{Shape}, m_start{Start}, m_end{End}, m_count{Shape.vertices.size()} {}

	solved_line solve()
	{
		if (lay_polygon() && fit_curves() && measure_straights() && lay_elements() && lay_cant() && lay_grades())
			set_ends();
		return std::move(m_result);
	}

  private:
	bool fail(std::string Error)
	{
		m_result.errors.push_back(std::move(Error));
		return false;
	}
	static bool curved(end_condition const &At) { return At.curvature != 0.0 || At.cant != 0.0; }
	std::string vertex_name(std::size_t const Index) const { return std::format("vertex {}", number(m_shape.vertices[Index].id)); }

	// the point at the end of the side of the polygon lies on the one at its start
	std::string no_side(std::size_t const Side) const
	{
		if (Side == 0)
			return std::format("{} lies on the start of the line", m_count > 0 ? vertex_name(0) : "the end");
		return std::format("{} lies on {}", vertex_name(Side - 1), Side < m_count ? vertex_name(Side) : "the end of the line");
	}

	// the sides of the polygon: the start, the vertices, the end
	bool lay_polygon()
	{
		m_polygon.push_back(geometry::plan_of(m_start.position));
		for (auto const &vertex : m_shape.vertices)
			m_polygon.push_back(vertex.point);
		m_polygon.push_back(geometry::plan_of(m_end.position));
		for (std::size_t i = 0; i + 1 < m_polygon.size(); ++i)
		{
			auto const length{glm::distance(m_polygon[i], m_polygon[i + 1])};
			if (length < 1e-3)
				return fail(no_side(i));
			m_lengths.push_back(length);
			m_directions.push_back((m_polygon[i + 1] - m_polygon[i]) / length);
		}
		if (m_count == 0 && (m_start.continues || m_end.continues) && (curved(m_start) || curved(m_end)))
			return fail("a line going on from a curve at its end needs a vertex for the curve");
		return true;
	}

	// the curves of the vertices, each in the frame of its first tangent point
	bool fit_curves()
	{
		m_curves.resize(m_count);
		m_cants.resize(m_count);
		for (std::size_t k = 0; k < m_count; ++k)
		{
			auto const &vertex{m_shape.vertices[k]};
			auto const deflection{geometry::signed_angle(m_directions[k], m_directions[k + 1])};
			if (std::abs(deflection) > std::numbers::pi - 1e-6)
				return fail(std::format("the line turns back at {}", vertex_name(k)));
			if (vertex.cant < 0.0)
				return fail(std::format("{}: a cant leaning out of the turn", vertex_name(k)));
			auto const from{k == 0 && m_start.continues ? m_start.curvature : 0.0};
			auto const to{k + 1 == m_count && m_end.continues ? m_end.curvature : 0.0};
			m_curves[k] = fit_curve(m_shape.transition, deflection, vertex.radius, vertex.transition_in, vertex.transition_out, from, to);
			if (false == m_curves[k].error.empty())
				return fail(std::format("{}: {}", vertex_name(k), m_curves[k].error));
			if (m_curves[k].elements.empty() && vertex.cant > 0.0)
				return fail(std::format("{}: a cant where the line doesn't turn", vertex_name(k)));
			m_cants[k] = sign_of(deflection) * vertex.cant;
		}
		return true;
	}

	// the curves leave less than nothing of the side of the polygon
	std::string overlap(std::size_t const Side) const
	{
		if (Side == 0)
			return std::format("{}: the curve starts {:.3f} m before the start of the line", vertex_name(0), -m_straights[Side]);
		if (Side == m_count)
			return std::format("{}: the curve ends {:.3f} m past the end of the line", vertex_name(m_count - 1), -m_straights[Side]);
		return std::format("the curves of {} and {} overlap by {:.3f} m", vertex_name(Side - 1), vertex_name(Side), -m_straights[Side]);
	}

	// the straights between the curves: what the tangents leave of the sides of the polygon
	bool measure_straights()
	{
		m_straights.resize(m_count + 1);
		for (std::size_t i = 0; i <= m_count; ++i)
		{
			auto const taken{(i > 0 ? m_curves[i - 1].tangent_out : 0.0) + (i < m_count ? m_curves[i].tangent_in : 0.0)};
			m_straights[i] = m_lengths[i] - taken;
			if (m_straights[i] < -kSame)
				return fail(overlap(i));
			if (auto const held{(i == 0 && m_start.continues) || (i == m_count && m_end.continues)}; held && m_straights[i] > kSame)
				return fail(std::format("{}: the curve has to {} right at the node, where the track goes on from a curve; it's {:.3f} m off", vertex_name(i == 0 ? 0 : m_count - 1),
				                        i == 0 ? "begin" : "end", m_straights[i]));
		}
		return true;
	}

	void push(element Element)
	{
		Element.chainage = m_result.length;
		m_result.length += Element.length;
		m_result.elements.push_back(Element);
	}

	// the elements one after another, each placed from the points of the polygon: the straights along its sides, the curves from their
	// tangent points, so nothing drifts along the line
	bool lay_elements()
	{
		for (std::size_t i = 0; i <= m_count; ++i)
		{
			if (m_straights[i] > kSame)
			{
				auto const from{i == 0 ? m_polygon[0] : m_polygon[i] + m_directions[i] * m_curves[i - 1].tangent_out};
				auto straight{make_straight(from, m_directions[i], m_straights[i])};
				straight.vertex = i < m_count ? number(m_shape.vertices[i].id) : 0;
				push(straight);
			}
			if (i < m_count)
				lay_curve(i);
		}
		return false == m_result.elements.empty() || fail("the line has no length");
	}
	void lay_curve(std::size_t const Index)
	{
		// a curve beginning at the start node begins there to the bit
		auto const tangent_point{Index == 0 && m_straights[0] <= kSame ? m_polygon[0] : m_polygon[Index + 1] - m_directions[Index] * m_curves[Index].tangent_in};
		for (auto const &local : m_curves[Index].elements)
		{
			auto placed{in_frame(local, tangent_point, m_directions[Index])};
			placed.vertex = number(m_shape.vertices[Index].id);
			push(placed);
		}
	}

	void stretch(element const &Along, double const Begin, double const Finish, ramp_shape const Ramp)
	{
		if (Along.end_chainage() - Along.chainage > 0.0)
			m_result.cant.emplace_back(Along.chainage, Along.end_chainage(), Begin, Finish, Ramp);
	}

	// the cant: held along the arcs, ramped along the transitions, 0 along the straights; a change with no transition to ramp it along
	// is a step, which isn't allowed
	bool lay_cant()
	{
		m_cant = m_start.continues ? m_start.cant : 0.0;
		std::size_t curve{0};
		for (std::size_t i = 0; i < m_result.elements.size(); ++i)
		{
			auto const &e{m_result.elements[i]};
			if (e.role == element_role::straight)
			{
				if (std::abs(m_cant) > kCantStep)
					return fail(std::format("a cant of {:.0f} mm on the straight at {:.1f} m", std::abs(m_cant), e.chainage));
				stretch(e, 0.0, 0.0, ramp_shape::linear);
				m_cant = 0.0;
				continue;
			}
			while (curve + 1 < m_count && number(m_shape.vertices[curve].id) != e.vertex)
				++curve;
			auto const after{curve + 1 == m_count && m_end.continues ? m_end.cant : 0.0};
			if (false == lay_cant_of(e, curve, after))
				return false;
			if (false == ends_curve(i))
				continue;
			// the last element of a curve with no transition out: what follows starts at the cant the curve leaves
			if (std::abs(m_cant - after) > kCantStep)
				return fail(std::format("{}: the cant steps by {:.0f} mm where the curve ends, with no transition curve to ramp it along", vertex_name(curve), std::abs(m_cant - after)));
			m_cant = after;
		}
		if (auto const end_cant{m_end.continues ? m_end.cant : 0.0}; std::abs(m_cant - end_cant) > kCantStep)
			return fail(std::format("the cant steps by {:.0f} mm at the end of the line", std::abs(m_cant - end_cant)));
		return true;
	}
	// the cant along an element of the curve, After it the cant of what follows
	bool lay_cant_of(element const &Element, std::size_t const Curve, double const After)
	{
		auto const target{m_cants[Curve]};
		if (Element.role == element_role::transition_in)
		{
			stretch(Element, m_cant, target, m_shape.ramp);
			m_cant = target;
			return true;
		}
		auto const arc{Element.role == element_role::arc};
		if (std::abs(m_cant - target) > kCantStep)
			return fail(arc ? std::format("{}: the cant steps by {:.0f} mm where the arc begins, with no transition curve to ramp it along", vertex_name(Curve), std::abs(m_cant - target)) :
			                  std::format("{}: the cant steps by {:.0f} mm in the curve", vertex_name(Curve), std::abs(m_cant - target)));
		m_cant = arc ? target : After;
		stretch(Element, target, m_cant, arc ? ramp_shape::linear : m_shape.ramp);
		return true;
	}
	bool ends_curve(std::size_t const Index) const
	{
		auto const &elements{m_result.elements};
		return Index + 1 == elements.size() || elements[Index + 1].vertex != elements[Index].vertex || elements[Index + 1].role == element_role::straight;
	}

	// the grade line: the heights of the nodes at the ends, the breaks between them rounded with their vertical curves
	bool lay_grades()
	{
		auto &profile{m_result.profile};
		profile.emplace_back(0.0, m_start.position.y, 0.0, 0.0);
		for (auto const &point : m_shape.grades)
		{
			if (point.chainage <= profile.back().chainage + 1e-3 || point.chainage >= m_result.length - 1e-3)
				return fail(std::format("the grade break at {:.1f} m isn't between the one before it and the end of the line, {:.1f} m long", point.chainage, m_result.length));
			if (point.vertical_radius <= 0.0)
				return fail(std::format("the grade break at {:.1f} m has no vertical radius", point.chainage));
			profile.emplace_back(point.chainage, point.elevation, point.vertical_radius, 0.0);
		}
		profile.emplace_back(m_result.length, m_end.position.y, 0.0, 0.0);
		for (std::size_t i = 1; i + 1 < profile.size(); ++i)
		{
			auto &point{profile[i]};
			auto const before{(point.elevation - profile[i - 1].elevation) / (point.chainage - profile[i - 1].chainage)};
			auto const after{(profile[i + 1].elevation - point.elevation) / (profile[i + 1].chainage - point.chainage)};
			point.tangent = point.vertical_radius * std::abs(after - before) * 0.5;
		}
		for (std::size_t i = 0; i + 1 < profile.size(); ++i)
		{
			auto const &a{profile[i]};
			auto const &b{profile[i + 1]};
			if (a.tangent + b.tangent > b.chainage - a.chainage + 1e-9)
				return fail(std::format("the vertical curves at {:.1f} m and {:.1f} m overlap by {:.2f} m", a.chainage, b.chainage, a.tangent + b.tangent - (b.chainage - a.chainage)));
		}
		return true;
	}

	void set_ends()
	{
		auto const &first{m_result.elements.front()};
		auto const &last{m_result.elements.back()};
		m_result.start = {m_start.position, m_directions.front(), first.curvature(0.0), m_result.cant_at(0.0), m_result.grade(0.0)};
		m_result.end = {m_end.position, m_directions.back(), last.curvature(last.length), m_result.cant.empty() ? 0.0 : m_result.cant.back().end, m_result.grade(m_result.length)};
	}

	line_shape const &m_shape;
	end_condition const &m_start;
	end_condition const &m_end;
	std::size_t m_count; // of the vertices, and of their curves
	std::vector<glm::dvec2> m_polygon;
	std::vector<glm::dvec2> m_directions; // of the sides of the polygon
	std::vector<double> m_lengths;
	std::vector<curve_fit> m_curves;
	std::vector<double> m_cants; // of the curves, signed
	std::vector<double> m_straights;
	double m_cant{0.0}; // reached so far along the line
	solved_line m_result;
};

norms::element_kind kind_in_norms(element_kind const Kind)
{
	if (Kind == element_kind::straight)
		return norms::element_kind::straight;
	return Kind == element_kind::arc ? norms::element_kind::arc : norms::element_kind::transition;
}

// the cant rounded to 5 mm, within the limits
double rounded_cant(double const Cant, double const Low, double const High)
{
	auto rounded{std::round(Cant / 5.0) * 5.0};
	if (rounded > High)
		rounded = std::floor(High / 5.0) * 5.0;
	else if (rounded < Low)
		rounded = std::ceil(Low / 5.0) * 5.0;
	return std::clamp(rounded, Low, High);
}

// the limits of the cant of a curve: by its deficiency, its excess and its greatest cant
struct cant_bounds
{
	norms::thresholds deficiency;
	norms::thresholds excess;
	norms::thresholds cant;
};

// the cant within the deficiency, the excess and the greatest cant of the preferred values, else within the ones which only warn,
// else the most the cant may be: the regular cant where it's among them, rounded to 5 mm
double cant_within(cant_bounds const &Bounds, double const Speed, double const Slow, double const Radius)
{
	double most{0.0};
	for (auto const tier : {&norms::thresholds::prefer, &norms::thresholds::warn, &norms::thresholds::block})
	{
		auto low{0.0};
		auto high{1e9};
		if (auto const &bound{Bounds.deficiency.*tier})
			low = std::max(low, norms::least_cant(Speed, Radius, bound->value));
		if (auto const &bound{Bounds.excess.*tier})
			high = std::min(high, norms::greatest_cant(Slow, Radius, bound->value));
		if (auto const &bound{Bounds.cant.*tier})
			high = std::min(high, bound->value);
		if (low <= high)
			return std::max(0.0, rounded_cant(std::clamp(norms::regular_cant(Speed, Radius), low, high), low, high));
		most = high;
	}
	return std::max(0.0, std::floor(most / 5.0) * 5.0);
}

} // namespace

curve_fit fit_curve(transition_shape const Shape, double const Deflection, double const Radius, double const In, double const Out, double const From, double const To)
{
	curve_fit result;
	auto const in{std::max(0.0, In)};
	auto const out{std::max(0.0, Out)};
	if (std::abs(Deflection) < 1e-9 && in == 0.0 && out == 0.0)
		return result; // the tangents go on alike: no curve
	if (Radius < 1.0)
	{
		result.error = std::format("the radius {:.1f} m is too small", Radius);
		return result;
	}
	auto const side{sign_of(Deflection)};
	auto const curvature{side / Radius};
	auto const kind{Shape == transition_shape::bloss ? element_kind::bloss : element_kind::clothoid};
	auto const parabola{Shape == transition_shape::cubic_parabola};
	if (parabola && ((in > 0.0 && From != 0.0) || (out > 0.0 && To != 0.0)))
	{
		result.error = "a cubic parabola runs between a straight and an arc only";
		return result;
	}
	// how far the transitions turn: a clothoid and a Bloss curve by the mean of their curvatures, a cubic parabola by its end slope
	auto const turning = [&](double const Length, double const Other) {
		if (Length <= 0.0)
			return 0.0;
		return parabola ? side * std::atan(Length / (2.0 * Radius)) : 0.5 * (Other + curvature) * Length;
	};
	auto const arcangle{Deflection - turning(in, From) - turning(out, To)};
	auto arc{arcangle / curvature};
	if (arc < -1e-9)
	{
		result.error = std::format("the transition curves turn {:.4f} rad, more than the {:.4f} rad the tangents do", std::abs(Deflection - arcangle), std::abs(Deflection));
		return result;
	}
	arc = std::max(0.0, arc);
	result.arc = arc;
	glm::dvec2 origin{0.0};
	glm::dvec2 direction{1.0, 0.0};
	if (in > 0.0)
		chain(result.elements, parabola ? make_parabola({}, {1.0, 0.0}, in, side * Radius, true) : make_spiral(kind, {}, {1.0, 0.0}, From, curvature, in), origin, direction);
	if (arc > kSame)
		chain(result.elements, make_arc({}, {1.0, 0.0}, curvature, arc), origin, direction);
	if (out > 0.0)
		chain(result.elements, parabola ? make_parabola({}, {1.0, 0.0}, out, side * Radius, false) : make_spiral(kind, {}, {1.0, 0.0}, curvature, To, out), origin, direction);
	name_roles(result.elements, in > 0.0, out > 0.0);
	// the tangent points: where the tangent at the start and the one at the end cross
	glm::dvec2 const leaving{std::cos(Deflection), std::sin(Deflection)};
	double first{0.0};
	double second{0.0};
	if (false == geometry::lines_cross({0.0, 0.0}, {1.0, 0.0}, origin, leaving, first, second))
	{
		result.error = "the curve ends heading as it starts";
		return result;
	}
	result.tangent_in = first;
	result.tangent_out = -second;
	return result;
}

std::size_t solved_line::element_at(double const Chainage) const
{
	if (elements.empty())
		return 0;
	auto const next{std::ranges::upper_bound(elements, Chainage, {}, &element::chainage)};
	return next == elements.begin() ? 0 : static_cast<std::size_t>(std::prev(next) - elements.begin());
}

glm::dvec2 solved_line::position(double const Chainage) const
{
	auto const &e{elements[element_at(Chainage)]};
	return e.position(Chainage - e.chainage);
}

glm::dvec2 solved_line::tangent(double const Chainage) const
{
	auto const &e{elements[element_at(Chainage)]};
	return e.tangent(Chainage - e.chainage);
}

double solved_line::curvature(double const Chainage) const
{
	auto const &e{elements[element_at(Chainage)]};
	return e.curvature(Chainage - e.chainage);
}

double solved_line::cant_at(double const Chainage) const
{
	if (cant.empty())
		return 0.0;
	auto const next{std::ranges::upper_bound(cant, Chainage, {}, &cant_stretch::from)};
	auto const &stretch{next == cant.begin() ? cant.front() : *std::prev(next)};
	auto const span{stretch.to - stretch.from};
	auto const t{span > 0.0 ? std::clamp((Chainage - stretch.from) / span, 0.0, 1.0) : 1.0};
	auto const share{stretch.shape == ramp_shape::bloss ? bloss_share(t) : t};
	return stretch.start + (stretch.end - stretch.start) * share;
}

double solved_line::elevation(double const Chainage) const
{
	if (profile.size() < 2)
		return profile.empty() ? 0.0 : profile.front().elevation;
	auto const s{std::clamp(Chainage, 0.0, length)};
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
		auto const before{(point.elevation - profile[i - 1].elevation) / (point.chainage - profile[i - 1].chainage)};
		auto const after{(profile[i + 1].elevation - point.elevation) / (profile[i + 1].chainage - point.chainage)};
		auto const offset{(point.tangent - distance) * (point.tangent - distance) / (2.0 * point.vertical_radius)};
		height += after > before ? offset : -offset;
	}
	return height;
}

double solved_line::grade(double const Chainage) const
{
	if (profile.size() < 2)
		return 0.0;
	auto const s{std::clamp(Chainage, 0.0, length)};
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
		auto const before{(point.elevation - profile[i - 1].elevation) / (point.chainage - profile[i - 1].chainage)};
		auto const after{(profile[i + 1].elevation - point.elevation) / (profile[i + 1].chainage - point.chainage)};
		auto const change{(point.tangent - std::abs(distance)) / point.vertical_radius * (distance < 0.0 ? 1.0 : -1.0)};
		slope += after > before ? change : -change;
	}
	return slope;
}

glm::dvec3 solved_line::point(double const Chainage) const
{
	auto const plan{position(Chainage)};
	return {plan.x, elevation(Chainage), plan.y};
}

double solved_line::nearest(glm::dvec2 const &Point) const
{
	auto best{0.0};
	auto closest{std::numeric_limits<double>::max()};
	auto const count{std::max(2, static_cast<int>(std::ceil(length / 2.0)))};
	for (int i = 0; i <= count; ++i)
	{
		auto const s{length * i / count};
		if (auto const d{glm::distance(position(s), Point)}; d < closest)
		{
			closest = d;
			best = s;
		}
	}
	for (int i = 0; i < 20; ++i)
	{
		auto const shift{glm::dot(Point - position(best), glm::normalize(tangent(best)))};
		best = std::clamp(best + shift, 0.0, length);
		if (std::abs(shift) < 1e-12)
			break;
	}
	return best;
}

solved_line solve(line_shape const &Shape, end_condition const &Start, end_condition const &End)
{
	return line_solver{Shape, Start, End}.solve();
}

norms::line described(solved_line const &Line, norms::line_class const &Class, std::string Name)
{
	norms::line result;
	result.name = std::move(Name);
	for (auto const &e : Line.elements)
	{
		norms::element element;
		element.kind = kind_in_norms(e.kind);
		element.start = e.chainage;
		element.length = e.length;
		element.curvature_start = e.curvature(0.0);
		element.curvature_end = e.curvature(e.length);
		element.bloss = e.kind == element_kind::bloss;
		element.speed = Class.vmax;
		auto const from{e.position(0.0)};
		auto const to{e.position(e.length)};
		element.from = {from.x, from.y};
		element.to = {to.x, to.y};
		result.elements.push_back(element);
	}
	auto const add = [&](double const Chainage, double const Cant) {
		if (false == result.cant.empty() && std::abs(result.cant.back().chainage - Chainage) < 1e-9 && std::abs(result.cant.back().cant - Cant) < 1e-9)
			return;
		result.cant.push_back({Chainage, Cant});
	};
	for (auto const &stretch : Line.cant)
	{
		// a Bloss ramp as eight even pieces, so its steeper middle is seen
		auto const pieces{stretch.shape == ramp_shape::bloss && stretch.start != stretch.end ? 8 : 1};
		for (int i = 0; i <= pieces; ++i)
		{
			auto const t{static_cast<double>(i) / pieces};
			auto const share{stretch.shape == ramp_shape::bloss ? bloss_share(t) : t};
			add(stretch.from + (stretch.to - stretch.from) * t, stretch.start + (stretch.end - stretch.start) * share);
		}
	}
	auto const &profile{Line.profile};
	for (std::size_t i = 0; i + 1 < profile.size(); ++i)
	{
		auto const &a{profile[i]};
		auto const &b{profile[i + 1]};
		auto const grade{(b.elevation - a.elevation) / (b.chainage - a.chainage)};
		if (i > 0 && a.tangent > 0.0)
		{
			auto const before{(a.elevation - profile[i - 1].elevation) / (a.chainage - profile[i - 1].chainage)};
			result.grades.emplace_back(a.chainage - a.tangent, 2.0 * a.tangent, before, grade);
		}
		auto const from{a.chainage + a.tangent};
		auto const to{b.chainage - b.tangent};
		if (to - from > 1e-9)
			result.grades.emplace_back(from, to - from, grade, grade);
	}
	return result;
}

curve_norms preferred_curve(norms::profile_id const Profile, norms::line_class const &Class, double const Radius)
{
	curve_norms result;
	norms::query where;
	where.speed = Class.vmax;
	where.radius = Radius;
	where.load = Class.load;
	where.kind = Class.kind;
	where.track = Class.track;
	where.features = Class.features;
	auto const limit = [&](norms::parameter const What) { return tier_value(norms::limits(Profile, What, where)); };
	auto const speed{Class.vmax};
	auto const slow{Class.vmin > 0.0 ? Class.vmin : norms::slow_speed(Class.kind, Class.vmax)};
	cant_bounds const bounds{norms::limits(Profile, norms::parameter::cant_deficiency, where), norms::limits(Profile, norms::parameter::cant_excess, where),
	                         norms::limits(Profile, norms::parameter::cant, where)};
	auto cant{cant_within(bounds, speed, slow, Radius)};
	// a cant given at all is at least the least one: that, or none where the curve does as well without
	if (auto const least{limit(norms::parameter::cant_min)}; least && cant > 0.0 && cant < *least)
	{
		auto const needed{bounds.deficiency.prefer ? norms::least_cant(speed, Radius, bounds.deficiency.prefer->value) : 0.0};
		cant = needed > 0.0 || cant >= 0.5 * *least ? std::ceil(*least / 5.0) * 5.0 : 0.0;
	}
	result.cant = cant;
	auto const metres{speed / 3.6};
	auto const deficiency{std::max(0.0, norms::equilibrium_cant(speed, Radius) - cant)};
	double transition{0.0};
	if (auto const gradient{limit(norms::parameter::cant_gradient)}; gradient && *gradient > 0.0)
		transition = std::max(transition, cant / *gradient);
	if (auto const rate{limit(norms::parameter::cant_rate)}; rate && *rate > 0.0)
		transition = std::max(transition, metres * cant / *rate);
	if (auto const rate{limit(norms::parameter::deficiency_rate)}; rate && *rate > 0.0)
		transition = std::max(transition, metres * deficiency / *rate);
	if (auto const shortest{limit(norms::parameter::transition_length)}; shortest.has_value() && cant > 0.0)
		transition = std::max(transition, *shortest);
	result.transition = std::ceil(transition - 1e-9);
	result.radius_prefer = limit(norms::parameter::radius).value_or(0.0);
	auto const block{norms::limits(Profile, norms::parameter::radius, where).block};
	result.radius_block = block ? block->value : 0.0;
	return result;
}

double roll_of(double const Cant)
{
	return glm::degrees(std::asin(std::clamp(Cant / kRailBase, -1.0, 1.0)));
}

double chainage_of(solved_line const &Line, glm::dvec2 const &Point, double *Distance)
{
	if (Distance != nullptr)
		*Distance = std::numeric_limits<double>::infinity();
	if (Line.elements.empty() || Line.length <= 0.0)
		return 0.0;
	// the nearest of points a metre apart, then narrowed down within the metres either side of it: the line has no bend sharper than that
	auto const off = [&](double const Chainage) { return glm::distance(Line.position(Chainage), Point); };
	auto const steps{static_cast<int>(std::ceil(Line.length))};
	double best{0.0};
	double nearest{off(0.0)};
	for (int i = 1; i <= steps; ++i)
	{
		auto const at{std::min(Line.length, static_cast<double>(i))};
		if (auto const d{off(at)}; d < nearest)
		{
			nearest = d;
			best = at;
		}
	}
	auto low{std::max(0.0, best - 1.0)};
	auto high{std::min(Line.length, best + 1.0)};
	// golden section
	double constexpr kRatio{0.6180339887498949};
	auto a{high - kRatio * (high - low)};
	auto b{low + kRatio * (high - low)};
	auto fa{off(a)};
	auto fb{off(b)};
	for (int i = 0; i < 80; ++i)
	{
		if (high - low <= 1e-9)
			break;
		if (fa < fb)
		{
			high = b;
			b = a;
			fb = fa;
			a = high - kRatio * (high - low);
			fa = off(a);
		}
		else
		{
			low = a;
			a = b;
			fa = fb;
			b = low + kRatio * (high - low);
			fb = off(b);
		}
	}
	auto const found{(low + high) * 0.5};
	if (off(found) > nearest)
	{
		if (Distance != nullptr)
			*Distance = nearest;
		return best;
	}
	if (Distance != nullptr)
		*Distance = off(found);
	return found;
}

} // namespace layout
