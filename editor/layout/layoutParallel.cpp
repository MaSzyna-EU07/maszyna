/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/layout/layoutParallel.hpp"
#include "editor/editorGauge.hpp"
#include "editor/editorGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <utility>

namespace layout
{

namespace
{

// m the arc of a curve is moved in from its tangents by a transition of the length: the shift of the clothoid, L^2 / 24 R, as the cubic
// parabola has it too
double shift_of(double const Radius, double const Transition)
{
	return Radius > 0.0 ? Transition * Transition / (24.0 * Radius) : 0.0;
}

// the transition giving the shift at the radius
double transition_of(double const Radius, double const Shift)
{
	return Shift > 0.0 ? std::sqrt(24.0 * Radius * Shift) : 0.0;
}

// the corners of the polygon of the tangents: the start, the vertices, the end
std::vector<glm::dvec2> corners_of(glm::dvec3 const &Start, std::vector<vertex> const &Vertices, glm::dvec3 const &End)
{
	std::vector result{glm::dvec2{Start.x, Start.z}};
	for (auto const &vertex : Vertices)
		result.push_back(vertex.point);
	result.emplace_back(End.x, End.z);
	return result;
}

double length_of(std::vector<glm::dvec2> const &Corners)
{
	double result{0.0};
	for (std::size_t i = 0; i + 1 < Corners.size(); ++i)
		result += glm::distance(Corners[i], Corners[i + 1]);
	return result;
}

// the plan of the line alongside a line which is laid, made part by part; the first part which can't be made ends it with its error
class line_alongside
{
  public:
	line_alongside(line const &Line, double const Offset, bool const Widen) : m_line{Line}, m_offset{Offset}, m_widen{Widen} {}

	parallel_plan between(glm::dvec3 const &Start, glm::dvec3 const &End)
	{
		m_corners = corners_of(Start, m_line.shape.vertices, End);
		if (find_legs())
		{
			m_plan.command.start = beside(Start, m_legs.front());
			m_plan.command.end = beside(End, m_legs.back());
			m_plan.valid = lay_vertices();
		}
		if (m_plan.valid)
			lay_rest();
		return m_plan;
	}

  private:
	line const &m_line;
	double m_offset;
	bool m_widen;
	std::vector<glm::dvec2> m_corners; // of the polygon of the tangents of the line
	std::vector<glm::dvec2> m_legs; // the directions of its legs
	parallel_plan m_plan;

	bool refused(std::string Why)
	{
		m_plan.errors.push_back(std::move(Why));
		return false;
	}

	bool find_legs()
	{
		for (std::size_t i = 0; i + 1 < m_corners.size(); ++i)
		{
			auto const leg{m_corners[i + 1] - m_corners[i]};
			if (glm::length(leg) < 1e-9)
				return refused(std::format("line {} has a leg of no length", number(m_line.id)));
			m_legs.push_back(glm::normalize(leg));
		}
		return true;
	}

	glm::dvec3 beside(glm::dvec3 const &Point, glm::dvec2 const &Leg) const
	{
		auto const left{left_of(Leg)};
		return {Point.x + left.x * m_offset, Point.y, Point.z + left.y * m_offset};
	}

	// what the spacing in the curve of the vertex is widened by: what the gauge of each track widens by on the side of the other one, the
	// inner track on its outer side, the outer track on its inner side
	double widening_at(std::size_t const Index, bool const Inner)
	{
		if (false == m_widen)
			return 0.0;
		auto const &source{m_line.shape.vertices[Index]};
		auto const spacing{std::abs(m_offset)};
		auto const inside{Inner ? source.radius - spacing : source.radius};
		auto const outside{Inner ? source.radius : source.radius + spacing};
		auto const widening{gauge::curve_widening(std::max(1.0, inside), false) + gauge::curve_widening(outside, true)};
		// the arcs concentric: the centre the same distance from the offset tangents as the arc of the line is from its own, the arc
		// nearer the other track by the widening; on the outside its shift less by it, which a curve with no transition to take it from
		// hasn't, nor one whose transitions are shorter than that
		if (auto const least_shift{std::min(shift_of(source.radius, source.transition_in), shift_of(source.radius, source.transition_out))};
		    widening > 0.0 && (source.transition_in <= 0.0 || source.transition_out <= 0.0 || (false == Inner && least_shift < widening)))
		{
			m_plan.notes.push_back(std::format("the spacing in the curve at vertex {} isn't widened by {:.0f} mm: its transitions can't take it", Index + 1, widening * 1000.0));
			return 0.0;
		}
		return widening;
	}

	bool lay_vertices()
	{
		for (std::size_t i = 0; i < m_line.shape.vertices.size(); ++i)
			if (false == lay_vertex(i))
				return false;
		return true;
	}

	bool lay_vertex(std::size_t const Index)
	{
		auto const &source{m_line.shape.vertices[Index]};
		auto const &before{m_legs[Index]};
		auto const &after{m_legs[Index + 1]};
		auto const deflection{geometry::signed_angle(before, after)};
		auto const spacing{std::abs(m_offset)};
		vertex made{source};
		made.id = vertex_id::none;
		// where the offset legs meet: the vertex moved along the bisector of its legs
		auto const turn{1.0 + glm::dot(before, after)};
		if (turn < 1e-6)
			return refused(std::format("line {} turns back at its vertex {}", number(m_line.id), Index + 1));
		made.point = source.point + (left_of(before) + left_of(after)) * (m_offset / turn);
		if (std::abs(deflection) < 1e-12)
		{
			m_plan.command.vertices.push_back(made);
			m_plan.spacings.push_back(spacing);
			return true;
		}
		// the new track on the inside of the curve, or on the outside
		auto const inner{(deflection > 0.0) == (m_offset > 0.0)};
		auto const widening{widening_at(Index, inner)};
		made.radius = inner ? source.radius - spacing - widening : source.radius + spacing + widening;
		if (made.radius < 1.0)
			return refused(std::format("the curve at vertex {} would be of a radius of {:.1f} m alongside", Index + 1, made.radius));
		auto const change{inner ? widening : -widening};
		made.transition_in = source.transition_in > 0.0 ? transition_of(made.radius, shift_of(source.radius, source.transition_in) + change) : 0.0;
		made.transition_out = source.transition_out > 0.0 ? transition_of(made.radius, shift_of(source.radius, source.transition_out) + change) : 0.0;
		m_plan.command.vertices.push_back(made);
		m_plan.spacings.push_back(spacing + widening);
		return true;
	}

	// the grade line as the line's, its breaks where they lie across, the same share of the length along it; the rest as the line has it
	void lay_rest()
	{
		auto &command{m_plan.command};
		auto const across{length_of(corners_of(command.start, command.vertices, command.end))};
		auto const polygon{length_of(m_corners)};
		for (auto grade : m_line.shape.grades)
		{
			grade.chainage *= polygon > 0.0 ? across / polygon : 1.0;
			command.grades.push_back(grade);
		}
		command.transition = m_line.shape.transition;
		command.ramp = m_line.shape.ramp;
		command.category = m_line.category;
		command.chainage_start = m_line.chainage_start;
	}
};

} // namespace

parallel_plan parallel_line(network const &Network, line_id const Line, double const Offset, bool const Widen)
{
	parallel_plan refused;
	auto const *line{Network.find(Line)};
	if (line == nullptr)
	{
		refused.errors.push_back(std::format("there's no line {}", number(Line)));
		return refused;
	}
	auto const *start{Network.find(line->start)};
	auto const *end{Network.find(line->end)};
	if (start == nullptr || end == nullptr || false == line->solved.valid())
	{
		refused.errors.push_back(std::format("line {} isn't laid", number(Line)));
		return refused;
	}
	if (std::abs(Offset) < 0.1)
	{
		refused.errors.push_back(std::format("a spacing of {:.2f} m", std::abs(Offset)));
		return refused;
	}
	return line_alongside{*line, Offset, Widen}.between(start->position, end->position);
}

} // namespace layout
