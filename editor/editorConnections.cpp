/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorConnections.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "utilities/translation.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string_view>

namespace connection
{

namespace
{

using geometry::bezier;
using geometry::cross;
using geometry::grade_of;
using geometry::has_controls;
using geometry::plan_of;
using geometry::signed_angle;

double constexpr kStraightTolerance{2e-3};
double constexpr kCrossingHalf{2.0};

struct branch
{
	glm::dvec3 end{0.0};
	glm::dvec2 heading{0.0, 1.0};
	double grade{0.0};
	double tail{0.0}; // straight at the end of the diverging track
};

bool plain(segment_data const &Piece)
{
	if (false == has_controls(Piece))
		return true;
	bezier const curve{Piece};
	auto const first{plan_of(curve.first(0.0))};
	auto const last{plan_of(curve.first(1.0))};
	if (glm::length(first) < 1e-9 || glm::length(last) < 1e-9)
		return true;
	return std::abs(signed_angle(first, last)) < 1e-6;
}

branch branch_of(std::vector<segment_data> const &Paths)
{
	branch result;
	if (Paths.size() < 2)
		return result;
	auto const &path{Paths[1]};
	result.end = path.points[segment_data::point::end];
	auto const &last{path.pieces.empty() ? path : path.pieces.back()};
	auto tangent{bezier{last}.first(1.0)};
	if (glm::length(plan_of(tangent)) < 1e-9)
		tangent = last.points[segment_data::point::end] - last.points[segment_data::point::start];
	result.heading = glm::normalize(plan_of(tangent));
	result.grade = grade_of(tangent);
	for (auto piece{path.pieces.rbegin()}; piece != path.pieces.rend() && plain(*piece); ++piece)
		result.tail += bezier{*piece}.plan_length();
	return result;
}

glm::dvec2 middle_point(placed const &Switch)
{
	auto const &main{Switch.paths[0]};
	auto const origin{plan_of(main.points[segment_data::point::start])};
	auto const axis{glm::normalize(plan_of(main.points[segment_data::point::end] - main.points[segment_data::point::start]))};
	auto const diverging{branch_of(Switch.paths)};
	auto const determinant{cross(diverging.heading, axis)};
	if (std::abs(determinant) < 1e-9)
		return origin;
	return origin + axis * (cross(diverging.heading, plan_of(diverging.end) - origin) / determinant);
}

glm::dvec3 start_of(placed const &Switch)
{
	return Switch.paths[0].points[segment_data::point::start];
}

bool fits(line const &Line, double const Along, int const Forward, double const Length)
{
	auto const from{Forward > 0 ? Along : Along - Length};
	return from >= -1e-3 && from + Length <= Line.length + 1e-3;
}

placed put(line const &Line, int const Index, double const Along, int const Forward, int const Side, editor_track::switch_template const &Shape, bool const Second)
{
	placed result;
	result.line = Index;
	result.along = Along;
	result.forward = Forward;
	result.side = Side;
	result.second = Second;
	result.paths = editor_track::place_switch(Shape, Line.point(Along), Line.direction * static_cast<double>(Forward), Side, Line.grade * Forward);
	return result;
}

segment_data straight(glm::dvec3 const &From, glm::dvec3 const &To)
{
	segment_data path;
	path.points[segment_data::point::start] = From;
	path.points[segment_data::point::end] = To;
	return path;
}

double sharper(editor_track::switch_template const &One, editor_track::switch_template const &Two)
{
	double result{0.0};
	for (auto const radius : {One.radius, Two.radius})
		if (radius > 1.0 && (result == 0.0 || radius < result))
			result = radius;
	return result > 0.0 ? result : 190.0;
}

struct crossing_over
{
	bool valid{false};
	bool straight{false};
	std::string error;
	std::string warning;
	placed one;
	placed two;
	std::vector<segment_data> inserts;
	std::vector<double> straights;
	double radius{0.0};
};

// a straight joined by cross_over(), and the switch to lie on it
struct crossing_end
{
	line const &track;
	int index; // of the straight, for placed::line
	editor_track::switch_template const &shape;
	bool second; // the switch is the second one of the request
};

// the first switch on From diverging towards To and the switch on To facing it, joined by a straight insert when their angles
// agree, by an aligning curve between straight inserts when they don't, the switch on To then starting as near Target as it can
crossing_over cross_over(crossing_end const &From, double const Along, int const Forward, crossing_end const &To, double const Target, request const &Request)
{
	crossing_over result;
	if (false == fits(From.track, Along, Forward, From.shape.length))
	{
		result.error = STR_C("A switch of the connection runs off the end of its straight");
		return result;
	}
	glm::dvec2 const direction{From.track.direction * static_cast<double>(Forward)};
	auto const origin{From.track.point(Along)};
	auto const nearest{To.track.point(To.track.along(origin))};
	auto const side{cross(direction, plan_of(nearest) - plan_of(origin)) > 0.0 ? 1 : -1};
	result.one = put(From.track, From.index, Along, Forward, side, From.shape, From.second);
	if (result.one.paths.size() < 2)
	{
		result.error = STR_C("The switch template has no diverging track");
		return result;
	}
	auto const diverging{branch_of(result.one.paths)};
	auto faced{face(diverging.end, diverging.heading, To.track, To.index, To.shape)};
	if (faced.valid)
	{
		faced.partner.second = To.second;
		result.two = faced.partner;
		result.straight = true;
		if (faced.length >= 0.01)
			result.inserts.push_back(faced.insert);
		result.straights.push_back(faced.length);
		if (auto const curves{faced.length + diverging.tail + branch_of(result.two.paths).tail}; curves < Request.insert - 1e-3)
			result.warning = format(STR_C("The straight between the curves of the switches is %.2f m, under %.0f m"), curves, Request.insert);
		result.valid = true;
		return result;
	}
	if (faced.partner.paths.empty())
	{
		result.error = faced.error;
		return result;
	}
	auto const forward{faced.partner.forward};
	auto const otherside{faced.partner.side};
	auto const radius{Request.radius > 0.0 ? Request.radius : sharper(From.shape, To.shape)};
	auto const trial{branch_of(put(To.track, To.index, 0.0, forward, otherside, To.shape, To.second).paths)};
	auto const into{-trial.heading};
	auto const turn{signed_angle(diverging.heading, into)};
	auto const determinant{cross(diverging.heading, into)};
	if (std::abs(determinant) < 1e-9 || std::abs(turn) > glm::radians(60.0))
	{
		result.error = STR_C("The switches can't face each other across these tracks");
		return result;
	}
	auto const tangent{radius * std::tan(std::abs(turn) * 0.5)};
	auto const offset{plan_of(trial.end) - plan_of(diverging.end)};
	auto const reach{cross(offset, into) / determinant};
	auto const after{cross(diverging.heading, offset) / determinant};
	auto const reachrate{cross(To.track.direction, into) / determinant};
	auto const afterrate{cross(diverging.heading, To.track.direction) / determinant};
	auto low{forward > 0 ? 0.0 : To.shape.length};
	auto high{forward > 0 ? To.track.length - To.shape.length : To.track.length};
	auto const bound = [&](double const Value, double const Rate, double const Need) {
		if (std::abs(Rate) < 1e-12)
		{
			if (Value - tangent < Need - 1e-6)
			{
				low = std::numeric_limits<double>::infinity();
				high = -low;
			}
			return;
		}
		auto const limit{(Need + tangent - Value) / Rate};
		if (Rate > 0.0)
			low = std::max(low, limit);
		else
			high = std::min(high, limit);
	};
	bound(reach, reachrate, std::max(0.0, Request.insert - diverging.tail));
	bound(after, afterrate, std::max(0.0, Request.insert - trial.tail));
	if (low > high + 1e-6)
	{
		result.error = format(STR_C("The aligning curve R %.0f m with %.0f m straights doesn't fit between the switches"), radius, Request.insert);
		return result;
	}
	result.two = put(To.track, To.index, std::clamp(Target, low, std::max(low, high)), forward, otherside, To.shape, To.second);
	auto const arrived{branch_of(result.two.paths)};
	auto const link{editor_track::link_branch({diverging.end, diverging.heading, diverging.grade, 0.0}, radius, {arrived.end, -arrived.heading, -arrived.grade, 0.0}, 1e-4, Request.insert, false)};
	if (false == link.valid || link.pieces.empty() || link.trim != 0.0 || link.reverse)
	{
		result.error = format(STR_C("The aligning curve R %.0f m with %.0f m straights doesn't fit between the switches"), radius, Request.insert);
		return result;
	}
	result.inserts = link.pieces;
	result.straights = {link.before, link.after};
	result.radius = radius;
	result.valid = true;
	return result;
}

void take(result &Result, crossing_over const &Part, bool const Inserts)
{
	Result.switches.push_back(Part.one);
	Result.switches.push_back(Part.two);
	if (Inserts)
		Result.inserts.insert(Result.inserts.end(), Part.inserts.begin(), Part.inserts.end());
	Result.straights.insert(Result.straights.end(), Part.straights.begin(), Part.straights.end());
	if (Part.radius > 0.0)
		Result.radius = Part.radius;
	if (Result.warning.empty())
		Result.warning = Part.warning;
}

bool overlapping(std::vector<placed> const &Switches, std::vector<line> const &Lines)
{
	for (std::size_t i = 0; i < Switches.size(); ++i)
		for (std::size_t j = i + 1; j < Switches.size(); ++j)
		{
			auto const &one{Switches[i]};
			auto const &two{Switches[j]};
			if (one.line != two.line || one.line < 0 || one.line >= static_cast<int>(Lines.size()))
				continue;
			auto const &line{Lines[one.line]};
			auto const span = [&](placed const &Switch) {
				auto const a{line.along(Switch.paths[0].points[segment_data::point::start])};
				auto const b{line.along(Switch.paths[0].points[segment_data::point::end])};
				return std::pair{std::min(a, b), std::max(a, b)};
			};
			auto const [from1, to1]{span(one)};
			auto const [from2, to2]{span(two)};
			if (from2 < to1 - 0.01 && from1 < to2 - 0.01)
				return true;
		}
	return false;
}

} // namespace

char const *word(kind const Kind)
{
	switch (Kind)
	{
	using enum kind;
	case double_crossover: return "double_crossover";
	case scissors: return "scissors";
	case ladder: return "ladder";
	default: return "crossover";
	}
}

bool parse(std::string_view const Word, kind &Kind)
{
	for (int i = 0; i < kind_count; ++i)
		if (Word == word(static_cast<kind>(i)))
		{
			Kind = static_cast<kind>(i);
			return true;
		}
	return false;
}

glm::dvec3 line::point(double const Along) const
{
	return start + glm::dvec3{direction.x, grade, direction.y} * Along;
}

double line::along(glm::dvec3 const &Point) const
{
	return glm::dot(plan_of(Point) - plan_of(start), direction);
}

double line::lateral(glm::dvec3 const &Point) const
{
	return cross(direction, plan_of(Point) - plan_of(start));
}

line of(editor_track::straight const &Straight)
{
	line result;
	result.start = Straight.start;
	result.direction = Straight.direction;
	result.grade = Straight.grade;
	result.length = Straight.length;
	return result;
}

facing face(glm::dvec3 const &End, glm::dvec2 const &Heading, line const &To, int const Index, editor_track::switch_template const &Shape)
{
	facing result;
	auto const forward{glm::dot(To.direction, Heading) > 0.0 ? -1 : 1};
	glm::dvec2 const direction{To.direction * static_cast<double>(forward)};
	auto const side{cross(direction, plan_of(End) - plan_of(To.start)) > 0.0 ? 1 : -1};
	auto const trial{put(To, Index, 0.0, forward, side, Shape, true)};
	if (trial.paths.size() < 2)
	{
		result.error = STR_C("The switch template has no diverging track");
		return result;
	}
	auto const diverging{branch_of(trial.paths)};
	if (auto const mismatch{signed_angle(Heading, -diverging.heading)}; std::abs(mismatch) > kStraightTolerance)
	{
		result.partner = trial;
		result.error = format(STR_C("The diverging tracks meet at %.2f deg, a straight insert can't join them"), glm::degrees(std::abs(mismatch)));
		return result;
	}
	auto const across{cross(Heading, To.direction)};
	if (std::abs(across) < 1e-9)
	{
		result.error = STR_C("The diverging track runs along the other track");
		return result;
	}
	auto const shift{-cross(Heading, plan_of(diverging.end) - plan_of(End)) / across};
	auto const meeting{plan_of(diverging.end) + To.direction * shift};
	result.length = glm::dot(Heading, meeting - plan_of(End));
	if (result.length < -0.005)
	{
		result.error = format(STR_C("The tracks are %.2f m too close for these switches"), -result.length * std::abs(across));
		return result;
	}
	result.length = std::max(0.0, result.length);
	if (false == fits(To, shift, forward, Shape.length))
	{
		result.error = STR_C("The switch on the other track runs off the end of its straight");
		return result;
	}
	result.partner = put(To, Index, shift, forward, side, Shape, true);
	result.insert = straight(End, result.partner.paths[1].points[segment_data::point::end]);
	result.valid = true;
	return result;
}

namespace
{

// the starting track and the others, as the overlap of the switches is looked for along them
std::vector<line> lines_of(request const &Request)
{
	std::vector<line> lines{Request.from};
	lines.insert(lines.end(), Request.to.begin(), Request.to.end());
	return lines;
}

// where the tracks of a fan lie: their distances from the starting track, the nearest first, and the side they are on. False with
// the reason in Out
bool fan_offsets(request const &Request, glm::dvec2 const &Travel, glm::dvec3 const &Origin, int &Side, std::vector<double> &Offsets, result &Out)
{
	auto const &first{Request.to.front()};
	Side = cross(Travel, plan_of(first.point(first.along(Origin))) - plan_of(Origin)) > 0.0 ? 1 : -1;
	for (auto const &fan : Request.to)
	{
		auto const offset{Side * cross(Travel, plan_of(fan.point(fan.along(Origin))) - plan_of(Origin))};
		if (offset < 1.0 || (false == Offsets.empty() && offset < Offsets.back() + 1.0) || std::abs(cross(fan.direction, Request.from.direction)) > 1e-3)
		{
			Out.error = STR_C("The tracks of a fan have to be parallel, on one side and at least 1 m apart");
			return false;
		}
		Offsets.push_back(offset);
	}
	return true;
}

// the same for a fan of the tracks which don't exist yet, from the spacings between them. False with the reason in Out
bool spacing_offsets(request const &Request, std::vector<double> &Offsets, result &Out)
{
	double sum{0.0};
	for (auto const spacing : Request.spacings)
	{
		if (spacing < 1.0)
		{
			Out.error = STR_C("The spacings of the tracks of a ladder have to be at least 1 m");
			return false;
		}
		sum += spacing;
		Offsets.push_back(sum);
	}
	if (Offsets.empty())
	{
		Out.error = STR_C("Give the spacings of the tracks of the ladder");
		return false;
	}
	return true;
}

// the ladder as it climbs from its first switch towards the fan: one rung of it, a switch with the curve turning its diverging
// track back along the starting one, and the track leading from it onto a track of the fan, after another
class ladder_layout
{
  public:
	ladder_layout(request const &Request, glm::dvec2 const &Travel, glm::dvec3 const &Origin, int const Side, branch const &Climbing, double const Climb, std::vector<double> const &Offsets) :
	    m_request{Request}, m_travel{Travel}, m_origin{Origin}, m_side{Side}, m_ladder{Climbing}, m_climb{Climb}, m_offsets{Offsets}
	{
	}

	// the rung of the number Index, its switch and curve and the track onto the fan put into Out. False with the reason in Out
	bool lay_rung(result &Out, std::size_t const Index)
	{
		bool const last{Index + 1 == m_offsets.size()};
		auto shape{shape_of(last)};
		auto const along{(m_offsets[Index] - lateral(shape.landing)) / m_climb};
		if (along < m_reached - 1e-3)
		{
			Out.error = format(STR_C("Track %d of the fan is %.2f m too close to the previous one for these switches"), static_cast<int>(Index + 1), (m_reached - along) * m_climb);
			return false;
		}
		auto const shift{m_step * along};
		if (along - m_reached >= 0.01)
		{
			Out.inserts.push_back(straight(rung(m_reached), rung(along)));
			Out.straights.push_back(along - m_reached);
		}
		for (auto &path : shape.paths)
			path.translate(shift);
		for (auto &piece : shape.bend)
			piece.translate(shift);
		if (false == last)
		{
			placed rungswitch;
			rungswitch.line = -1;
			rungswitch.along = along;
			rungswitch.side = m_back;
			rungswitch.second = true;
			rungswitch.paths = shape.paths;
			Out.switches.push_back(rungswitch);
			m_reached = along + m_request.second.length;
		}
		if (false == shape.bend.empty())
			Out.radius = m_radius;
		Out.inserts.insert(Out.inserts.end(), shape.bend.begin(), shape.bend.end());
		return lead_to_fan(Out, Index, shape.landing + shift);
	}

  private:
	struct rung_shape
	{
		std::vector<segment_data> paths;
		std::vector<segment_data> bend;
		glm::dvec3 landing{0.0};
	};

	glm::dvec3 rung(double const Along) const
	{
		return m_ladder.end + m_step * Along;
	}

	double lateral(glm::dvec3 const &Point) const
	{
		return m_side * cross(m_travel, plan_of(Point) - plan_of(m_origin));
	}

	// the curve turning a track at Heading back along the starting one, none when it goes that way already
	std::vector<segment_data> settle(glm::dvec3 const &Point, glm::dvec2 const &Heading, double const Grade) const
	{
		// written so that a turn which is NaN (a switch with no diverging track) gives no curve
		if (auto const turn{signed_angle(Heading, m_travel)}; std::abs(turn) > kStraightTolerance)
		{
			auto const side{turn > 0.0 ? 1 : -1};
			return geometry::arc_pieces(Point, Heading, Grade, m_radius, std::abs(turn), side);
		}
		return {};
	}

	// the switch of a rung with the curve after its diverging track, the last rung having the curve only
	rung_shape shape_of(bool const Last) const
	{
		rung_shape result;
		if (Last)
		{
			result.bend = settle(rung(0.0), m_ladder.heading, m_ladder.grade);
			result.landing = result.bend.empty() ? rung(0.0) : result.bend.back().points[segment_data::point::end];
			return result;
		}
		result.paths = editor_track::place_switch(m_request.second, rung(0.0), m_ladder.heading, m_back, m_ladder.grade);
		auto const diverging{branch_of(result.paths)};
		result.bend = settle(diverging.end, diverging.heading, diverging.grade);
		result.landing = result.bend.empty() ? diverging.end : result.bend.back().points[segment_data::point::end];
		return result;
	}

	// the track from Fanstart to the nearer end of the track of the fan of the rung, or a stub of a new one. False with the reason in Out
	bool lead_to_fan(result &Out, std::size_t const Index, glm::dvec3 const &Fanstart) const
	{
		if (Index >= m_request.to.size())
		{
			Out.inserts.push_back(straight(Fanstart, Fanstart + glm::dvec3{m_travel.x, m_request.from.grade * m_request.forward, m_travel.y} * std::max(1.0, m_request.stub)));
			return true;
		}
		auto const &fan{m_request.to[Index]};
		auto end{fan.start};
		auto ahead{glm::dot(m_travel, plan_of(fan.start) - plan_of(Fanstart))};
		auto const other{fan.point(fan.length)};
		if (auto const further{glm::dot(m_travel, plan_of(other) - plan_of(Fanstart))}; further < ahead)
		{
			end = other;
			ahead = further;
		}
		if (ahead < -0.01)
		{
			Out.error = format(STR_C("Track %d of the fan reaches into the ladder, it has to start %.2f m further on"), static_cast<int>(Index + 1), -ahead);
			return false;
		}
		if (ahead >= 0.01)
			Out.inserts.push_back(straight(Fanstart, end));
		return true;
	}

	request const &m_request;
	glm::dvec2 m_travel;
	glm::dvec3 m_origin;
	int m_side;
	branch m_ladder;
	double m_climb;
	std::vector<double> const &m_offsets;
	glm::dvec3 m_step{m_ladder.heading.x, m_ladder.grade, m_ladder.heading.y};
	int m_back{cross(m_ladder.heading, m_travel) > 0.0 ? 1 : -1};
	double m_radius{m_request.radius > 0.0 ? m_request.radius : sharper(m_request.second, m_request.second)};
	double m_reached{0.0};
};

// a ladder of switches leading onto a fan of tracks
result plan_ladder(request const &Request, glm::dvec2 const &Travel, glm::dvec3 const &Origin)
{
	result out;
	auto side{Request.side >= 0 ? 1 : -1};
	std::vector<double> offsets;
	if (Request.to.empty() ? false == spacing_offsets(Request, offsets, out) : false == fan_offsets(Request, Travel, Origin, side, offsets, out))
		return out;
	if (false == fits(Request.from, Request.along, Request.forward, Request.first.length))
	{
		out.error = STR_C("A switch of the connection runs off the end of its straight");
		return out;
	}
	auto const start{put(Request.from, 0, Request.along, Request.forward, side, Request.first, false)};
	auto const ladder{branch_of(start.paths)};
	auto const climb{side * cross(Travel, ladder.heading)};
	if (climb < 1e-4)
	{
		out.error = STR_C("The switch template has no diverging track");
		return out;
	}
	out.switches.push_back(start);
	ladder_layout layout{Request, Travel, Origin, side, ladder, climb, offsets};
	for (std::size_t i = 0; i < offsets.size(); ++i)
		if (false == layout.lay_rung(out, i))
			return out;
	out.fan = offsets;
	out.spacing = offsets.front();
	out.valid = true;
	return out;
}

// a double crossover: the first crossover and a second one after it on the other track or before it on the starting one
void plan_double_crossover(request const &Request, crossing_over const &One, glm::dvec2 const &Travel, result &Out)
{
	auto const &from{Request.from};
	auto const &to{Request.to.front()};
	auto const towards{glm::dot(to.direction, Travel) > 0.0 ? 1 : -1};
	auto const span{glm::dot(Travel, plan_of(start_of(One.two)) - plan_of(start_of(One.one)))};
	crossing_over two;
	if (false == Request.together)
	{
		auto const along{One.two.along + towards * std::max(0.0, Request.gap)};
		two = cross_over({to, 1, Request.second, true}, along, towards, {from, 0, Request.first, false}, from.along(to.point(along)) + Request.forward * span, Request);
	}
	else
	{
		auto const along{Request.along - Request.forward * std::max(0.0, Request.gap)};
		two = cross_over({from, 0, Request.first, false}, along, -Request.forward, {to, 1, Request.second, true}, to.along(from.point(along)) - towards * span, Request);
	}
	if (false == two.valid)
	{
		Out.error = two.error;
		return;
	}
	take(Out, One, true);
	take(Out, two, true);
	if (overlapping(Out.switches, lines_of(Request)))
	{
		Out.error = STR_C("The switches of the two crossovers overlap, the gap between them has to be longer");
		return;
	}
	Out.valid = true;
}

// a scissors crossover: two crossovers around one centre, and a crossing between their inserts
void plan_scissors(request const &Request, crossing_over const &One, glm::dvec2 const &Travel, result &Out)
{
	auto const &from{Request.from};
	auto const &to{Request.to.front()};
	if (false == One.straight || std::abs(cross(from.direction, to.direction)) > 1e-4)
	{
		Out.error = STR_C("A scissors crossover needs parallel tracks and switches of the same angle");
		return;
	}
	auto const p1{branch_of(One.one.paths).end};
	auto const p2{branch_of(One.two.paths).end};
	auto const middle{(p1 + p2) * 0.5};
	auto const two{cross_over({from, 0, Request.first, false}, 2.0 * from.along(middle) - Request.along, -Request.forward, {to, 1, Request.second, true}, 0.0, Request)};
	if (false == two.valid || false == two.straight)
	{
		Out.error = two.valid ? std::string{STR_C("A scissors crossover needs parallel tracks and switches of the same angle")} : two.error;
		return;
	}
	take(Out, One, false);
	take(Out, two, false);
	if (overlapping(Out.switches, lines_of(Request)))
	{
		Out.error = STR_C("The tracks are too close for a scissors crossover with these switches, its switches overlap");
		return;
	}
	auto const q1{branch_of(two.one.paths).end};
	auto const q2{branch_of(two.two.paths).end};
	auto const first{plan_of(p2 - p1)};
	auto const second{plan_of(q2 - q1)};
	auto const determinant{cross(first, second)};
	auto const sine{std::abs(cross(glm::normalize(Travel), glm::length(first) > 1e-9 ? glm::normalize(first) : Travel))};
	auto const shortfall{(2.0 * kCrossingHalf - One.straights.front()) * sine};
	if (std::abs(determinant) < 1e-9 || glm::length(first) < 2.0 * kCrossingHalf || glm::length(second) < 2.0 * kCrossingHalf)
	{
		Out.error = format(STR_C("The tracks are too close for the crossing of a scissors crossover: %.2f m more spacing is needed"), std::max(0.01, shortfall));
		return;
	}
	auto const fraction{cross(plan_of(q1) - plan_of(p1), second) / determinant};
	auto const meeting{plan_of(p1) + first * fraction};
	if (auto const half{std::min({glm::distance(meeting, plan_of(p1)), glm::distance(meeting, plan_of(p2)), glm::distance(meeting, plan_of(q1)), glm::distance(meeting, plan_of(q2))})}; half < kCrossingHalf)
	{
		Out.error = format(STR_C("The tracks are too close for the crossing of a scissors crossover: %.2f m more spacing is needed"), std::max(0.01, shortfall));
		return;
	}
	Out.crossing = true;
	Out.ends = {p1, p2, q1, q2};
	Out.centre = {meeting.x, p1.y + (p2.y - p1.y) * fraction, meeting.y};
	auto const unitone{glm::normalize(first)};
	auto unittwo{glm::normalize(second)};
	if (glm::dot(unitone, unittwo) < 0.0)
		unittwo = -unittwo;
	Out.angle = std::atan2(std::abs(cross(unitone, unittwo)), glm::dot(unitone, unittwo));
	Out.valid = true;
}

// a crossover, a double crossover or a scissors crossover between the starting track and the other one
result plan_crossing(request const &Request, glm::dvec2 const &Travel, glm::dvec3 const &Origin)
{
	result out;
	if (Request.to.empty())
	{
		out.error = STR_C("Drag onto the other track");
		return out;
	}
	auto const &from{Request.from};
	auto const &to{Request.to.front()};
	out.spacing = std::abs(to.lateral(Origin));
	auto const one{cross_over({from, 0, Request.first, false}, Request.along, Request.forward, {to, 1, Request.second, true}, Request.target, Request)};
	if (false == one.valid)
	{
		out.error = one.error;
		return out;
	}
	out.points = glm::distance(middle_point(one.one), middle_point(one.two));
	if (Request.type == kind::crossover)
	{
		take(out, one, true);
		out.valid = true;
	}
	else if (Request.type == kind::double_crossover)
		plan_double_crossover(Request, one, Travel, out);
	else
		plan_scissors(Request, one, Travel, out);
	return out;
}

} // namespace

result plan(request const &Request)
{
	result out;
	if (auto const usable = [](editor_track::switch_template const &Shape) { return false == Shape.double_slip && false == Shape.twofold() && Shape.length > 0.5; };
	    false == usable(Request.first) || false == usable(Request.second))
	{
		out.error = STR_C("A connection is made of ordinary switches, not of slips, crossings or double switches");
		return out;
	}
	glm::dvec2 const travel{Request.from.direction * static_cast<double>(Request.forward)};
	auto const origin{Request.from.point(Request.along)};
	return Request.type == kind::ladder ? plan_ladder(Request, travel, origin) : plan_crossing(Request, travel, origin);
}

namespace
{

// moved along both tracks to the nearest place it fits at; how far, none where it fits nowhere near
std::optional<double> movedToFit(request &Request, result &Result)
{
	constexpr int kReach{60};
	for (int i = 0; i <= kReach; ++i)
		for (auto const way : {1.0, -1.0})
		{
			auto trial{Request};
			auto const by{way * i};
			trial.along += by;
			// the other track may run the other way
			auto const same{Request.to.empty() || glm::dot(Request.from.direction, Request.to.front().direction) >= 0.0};
			trial.target += same ? by : -by;
			if (trial.along < 0.0 || trial.along > trial.from.length)
				continue;
			if (auto laid{plan(trial)}; laid.valid)
			{
				Request = std::move(trial);
				Result = std::move(laid);
				return std::abs(by);
			}
		}
	return std::nullopt;
}

void tell(result &Result, std::string const &Note)
{
	Result.warning = Result.warning.empty() ? Note : Note + "\n" + Result.warning;
}

} // namespace

bool settle(request &Request, result &Result, std::vector<editor_track::switch_template> const &Others)
{
	if (Result.valid || Request.to.empty())
		return Result.valid;
	if (auto const moved{movedToFit(Request, Result)}; moved.has_value())
	{
		tell(Result, format(STR_C("It doesn't fit right there: laid %.0f m away"), *moved));
		return true;
	}
	// the curves between the switches as sharp as it takes, down to the sharpest one trains get through
	constexpr double kSharpest{150.0};
	auto const radius{Request.radius > 0.0 ? Request.radius : std::min(Request.first.radius, Request.second.radius)};
	auto trial{radius * 0.9};
	while (trial >= kSharpest)
	{
		auto sharper{Request};
		sharper.radius = std::floor(trial);
		if (movedToFit(sharper, Result).has_value())
		{
			Request = std::move(sharper);
			tell(Result, format(STR_C("Laid with a curve of R %.0f m between the switches, a larger one doesn't fit"), Request.radius));
			return true;
		}
		trial *= 0.9;
	}
	for (auto const &other : Others)
	{
		auto shorter{Request};
		shorter.first = other;
		shorter.second = other;
		if (movedToFit(shorter, Result).has_value())
		{
			Request = std::move(shorter);
			tell(Result, format(STR_C("The switches chosen don't fit there, laid of shorter ones: R %.0f m, 1:%.1f"), other.radius, other.ratio));
			return true;
		}
	}
	return false;
}

} // namespace connection
