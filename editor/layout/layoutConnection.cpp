/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/layout/layoutConnection.hpp"
#include "editor/layout/layoutCommands.hpp"
#include "editor/layout/layoutTurnout.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorSwitchCurve.hpp"
#include "editor/editorSwitchDesign.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace layout
{

namespace
{

double constexpr kStep{1.0}; // m between the points of the first line the spacing is measured at
double constexpr kAlongside{0.2}; // rad: the lines run alongside where their headings differ by less
double constexpr kSolved{1e-13}; // rad: the line between the ends turns alike at both of them within this
int constexpr kIterations{40};

// the nearest point of the line to the point of the plan: its chainage
double nearest_on(solved_line const &Line, glm::dvec2 const &Point)
{
	return Line.nearest(Point);
}

// the end of the diverging track of the type laid on a straight from the origin along x: how far along, how far aside, its angle
struct diverging_end
{
	double along{0.0};
	double aside{0.0};
	double angle{0.0};
	bool valid{false};
};

diverging_end end_of(std::string const &Type)
{
	diverging_end result;
	auto const type{turnout_type_of(Type)};
	if (false == type.has_value() || type->kind != turnout_kind::ordinary)
		return result;
	turnout_frame frame;
	frame.heading = {1.0, 0.0};
	frame.valid = true;
	auto const laid{lay_diverging(frame, *type, 1)};
	if (false == laid.valid())
		return result;
	result.along = laid.end.position.x;
	result.aside = laid.end.position.z;
	result.angle = geometry::signed_angle({1.0, 0.0}, laid.end.heading);
	result.valid = true;
	return result;
}

// the least of tab. 11.2 the catalogue gives the type, 0 where it gives none
double table_spacing(std::string const &Type)
{
	auto const &entries{switch_design::catalogue_entries()};
	auto const found{std::ranges::find_if(entries, [&](switch_design::design const &Each) { return Each.name == Type; })};
	return found != entries.end() ? found->spacing : 0.0;
}

// m, the least straight the norms ask between two turnouts on the line, at the speed through them: the normal limit of the profile, or the
// one it prefers where it has none, and the hard ones
double least_straight(network const &Network, line const &Line, glm::dvec2 const &At, double const Speed)
{
	norms::query where;
	where.speed = Speed;
	where.kind = Line.category.kind;
	where.track = Line.category.track;
	where.features = Line.category.vmax >= 160.0 ? norms::feature::fast_line : 0u;
	auto const profile{Line.profile.value_or(Network.areas.at({At.x, At.y}, {}))};
	double result{0.0};
	for (auto const &limits : {norms::limits(profile, norms::parameter::switch_straight, where), norms::hard_limits(norms::parameter::switch_straight, where)})
	{
		if (limits.warn.has_value())
			result = std::max(result, limits.warn->value);
		else if (limits.prefer.has_value())
			result = std::max(result, limits.prefer->value);
		if (limits.block.has_value())
			result = std::max(result, limits.block->value);
	}
	return result;
}

// the spacing of the type for the norms on the line: of tab. 11.2, or of its geometry with the least straight at its speed
double spacing_needed(network const &Network, line const &Line, glm::dvec2 const &At, std::string const &Type, double &Straight)
{
	auto const type{turnout_type_of(Type)};
	if (false == type.has_value())
		return 0.0;
	auto const speed{switch_curve::branch_speed(type->radius, type->ratio, 0.0, 0.0, type->movable).speed};
	Straight = least_straight(Network, Line, At, speed);
	return std::max(table_spacing(Type), crossover_spacing(Type, Straight));
}

// the type of the catalogue which fits the spacing: of the rail of the type asked for before the others, the fastest of them
std::string best_fitting(network const &Network, line const &Line, glm::dvec2 const &At, std::string const &Asked, double const Spacing)
{
	auto const asked{turnout_type_of(Asked)};
	std::string best;
	auto best_rank{-1.0};
	for (auto const &name : turnout_types())
	{
		auto const type{turnout_type_of(name)};
		if (type->kind != turnout_kind::ordinary || name.find("16/12") != std::string::npos)
			continue;
		if (double straight{0.0}; spacing_needed(Network, Line, At, name, straight) > Spacing)
			continue;
		auto const speed{switch_curve::branch_speed(type->radius, type->ratio, 0.0, 0.0, type->movable).speed};
		auto const rank{(asked.has_value() && type->rail == asked->rail ? 1e7 : 0.0) + speed * 1e4 + type->radius};
		if (rank > best_rank)
		{
			best_rank = rank;
			best = name;
		}
	}
	return best;
}

// the second turnout laid on its line in a copy of the network with the first one: the end of its diverging track, its heading
struct second_end
{
	glm::dvec2 point{0.0};
	glm::dvec2 heading{0.0};
	std::vector<std::string> reasons;
};

second_end lay_second(network const &Trial, connect_tracks const &Request, double const Chainage, int const Hand, int const Direction)
{
	second_end result;
	model again{Trial};
	auto const made{again.execute(insert_turnout{Request.to, Chainage, Request.type, Hand, Direction})};
	if (false == made.done)
	{
		result.reasons = made.reasons;
		return result;
	}
	auto const *end{again.state().find(again.state().find(made.turnouts.front())->diverging_end)};
	result.point = geometry::plan_of(end->position);
	result.heading = end->heading;
	return result;
}

// the place of the second turnout looked for: where the line between the ends of the diverging tracks turns by as much at both of them, on one
// straight between straight lines alongside
class second_search
{
  public:
	// Trial: the network with the first turnout, whose diverging track ends at End1; Plan: with the hand and the direction of the second one
	second_search(network const &Trial, connect_tracks const &Request, connection_plan const &Plan, node const &End1)
	    : m_trial{Trial}, m_request{Request}, m_hand{Plan.hand2}, m_direction{Plan.direction}, m_point1{geometry::plan_of(End1.position)}, m_heading1{End1.heading}
	{
	}

	// from the guess and a metre on of it; false: the turnout doesn't fit into its line at the chainage it was put to last
	bool run(double const Guess, double const Progress)
	{
		if (false == lay(Guess) || false == lay(Guess + Progress))
			return false;
		for (int i = 0; i < kIterations && std::abs(m_tried.back().second) > kSolved; ++i)
		{
			auto const next{next_chainage()};
			if (false == next.has_value())
				break;
			if (false == lay(*next))
				return false;
		}
		return true;
	}

	double chainage() const { return m_chainage; }
	second_end const &end() const { return m_end; }

  private:
	network const &m_trial;
	connect_tracks const &m_request;
	int m_hand;
	int m_direction;
	glm::dvec2 m_point1;
	glm::dvec2 m_heading1;
	double m_chainage{0.0};
	second_end m_end;
	std::vector<std::pair<double, double>> m_tried; // the chainages and the difference of the turns at both ends

	bool lay(double const Chainage)
	{
		m_chainage = Chainage;
		m_end = lay_second(m_trial, m_request, Chainage, m_hand, m_direction);
		if (false == m_end.reasons.empty())
			return false;
		auto const toward{glm::normalize(m_end.point - m_point1)};
		m_tried.emplace_back(Chainage, geometry::signed_angle(m_heading1, toward) - geometry::signed_angle(toward, -m_end.heading));
		return true;
	}

	// the secant along the other line, the turn nearly even in the chainage; none where it goes no further
	std::optional<double> next_chainage() const
	{
		auto const &[s0, f0]{m_tried[m_tried.size() - 2]};
		auto const &[s1, f1]{m_tried.back()};
		if (std::abs(f1 - f0) < 1e-18)
			return std::nullopt;
		auto const next{s1 - f1 * (s1 - s0) / (f1 - f0)};
		if (std::abs(next - s1) < 1e-12)
			return std::nullopt;
		return next;
	}
};

// why the lines can't be joined by a crossover, empty where they may be
std::string refusal_of(connect_tracks const &Request, line const *From, line const *To)
{
	if (From == nullptr || To == nullptr || From->turnout != turnout_id::none || To->turnout != turnout_id::none)
		return "a crossover joins two lines of their own";
	if (Request.from == Request.to)
		return "a crossover joins two lines, not a line to itself";
	if (false == From->solved.valid() || false == To->solved.valid())
		return "the lines aren't laid";
	if (Request.direction != 1 && Request.direction != -1)
		return "the first turnout runs along its line (1) or against it (-1)";
	return {};
}

// the spacing of the lines at every metre of A from the chainage, the way of Direction, as far as Reach
void measure_spacing(connection_plan &Plan, solved_line const &A, solved_line const &B, double const Chainage, int const Direction, double const Reach)
{
	Plan.spacing_least = std::numeric_limits<double>::max();
	for (int step{0}; step * kStep <= Reach + 1e-9; ++step)
	{
		// whole metres, as exact as the sum of the steps was
		auto const s{step * kStep};
		auto const station{std::clamp(Chainage + Direction * s, 0.0, A.length)};
		auto const point{A.position(station)};
		auto const spacing{glm::distance(point, B.position(nearest_on(B, point)))};
		Plan.spacing_least = std::min(Plan.spacing_least, spacing);
		Plan.spacing_most = std::max(Plan.spacing_most, spacing);
	}
}

// the norms: the straight between the turnouts at the speed through them, the spacing of the type
void check_norms(connection_plan &Plan, std::string const &Type, double const Speed)
{
	if (Plan.straight < Plan.straight_needed - 1e-9)
		Plan.reasons.push_back(std::format("the line between the turnouts is {:.2f} m long, the norms ask for {:.2f} m between two turnouts at {:.0f} km/h (ST-T1-A6 11.3 pkt 7)", Plan.straight,
		                                   Plan.straight_needed, Speed));
	if (Plan.spacing_least < Plan.spacing_needed - 1e-9)
		Plan.reasons.push_back(std::format("the lines are {:.3f} m apart along the crossover (to {:.3f} m), {} needs {:.3f} m (ST-T1-A6 tab. 11.2 and the straight between its turnouts)",
		                                   Plan.spacing_least, Plan.spacing_most, Type, Plan.spacing_needed));
}

// the best which fits the lines where the type asked for doesn't
std::string proposal_of(network const &Network, line const &From, glm::dvec2 const &At, std::string const &Asked, connection_plan const &Plan)
{
	auto const best{best_fitting(Network, From, At, Asked, Plan.spacing_least)};
	if (best.empty())
		return std::format("no ordinary turnout of the catalogue fits lines {:.3f} m apart; {} needs them {:.3f} m apart", Plan.spacing_least, Asked, Plan.spacing_needed);
	auto const type{turnout_type_of(best)};
	return std::format("{} fits lines {:.3f} m apart, at {:.0f} km/h; {} needs them {:.3f} m apart", best, Plan.spacing_least,
	                   switch_curve::branch_speed(type->radius, type->ratio, 0.0, 0.0, type->movable).speed, Asked, Plan.spacing_needed);
}

} // namespace

double crossover_spacing(std::string const &Type, double const Straight)
{
	auto const end{end_of(Type)};
	if (false == end.valid)
		return 0.0;
	return 2.0 * std::abs(end.aside) + Straight * std::sin(std::abs(end.angle));
}

connection_plan plan_connection(network const &Network, connect_tracks const &Request)
{
	connection_plan plan;
	auto const refuse = [&plan](std::string Why) {
		plan.reasons.push_back(std::move(Why));
		return plan;
	};
	auto const *from{Network.find(Request.from)};
	auto const *to{Network.find(Request.to)};
	if (auto const refusal{refusal_of(Request, from, to)}; false == refusal.empty())
		return refuse(refusal);
	std::string why;
	auto const type{turnout_type_of(Request.type, &why)};
	if (false == type.has_value())
		return refuse(why);
	if (type->kind != turnout_kind::ordinary)
		return refuse(std::format("a crossover is made of ordinary turnouts, not of {}", Request.type));
	auto const end{end_of(Request.type)};
	if (false == end.valid || std::abs(end.angle) < 1e-6)
		return refuse(std::format("{}: its diverging track doesn't leave the main one", Request.type));
	// the first turnout, toward the other line
	auto const &a{from->solved};
	auto const &b{to->solved};
	auto const s1{std::clamp(Request.chainage, 0.0, a.length)};
	auto const at{a.position(s1)};
	auto const heading{glm::normalize(a.tangent(s1)) * static_cast<double>(Request.direction)};
	auto const beside{nearest_on(b, at)};
	auto const there{b.position(beside)};
	auto const other{glm::normalize(b.tangent(beside))};
	if (std::abs(geometry::cross(heading, other)) > std::sin(kAlongside))
		return refuse(std::format("line {} doesn't run alongside line {} there", number(Request.to), number(Request.from)));
	plan.hand = geometry::cross(heading, there - at) > 0.0 ? 1 : -1;
	// the second one runs back toward the first: against the other line where it runs the way of the crossover
	auto const progress{glm::dot(other, heading) > 0.0 ? 1.0 : -1.0};
	plan.direction = progress > 0.0 ? -1 : 1;
	plan.hand2 = geometry::cross(other * static_cast<double>(plan.direction), at - there) > 0.0 ? 1 : -1;
	model trial{Network};
	auto const first{trial.execute(insert_turnout{Request.from, s1, Request.type, plan.hand, Request.direction})};
	if (false == first.done)
	{
		plan.reasons = first.reasons;
		return plan;
	}
	auto const &laid{*trial.state().find(first.turnouts.front())};
	auto const &end1{*trial.state().find(laid.diverging_end)};
	auto const p1{geometry::plan_of(end1.position)};
	auto const beside_end{nearest_on(b, p1)};
	auto const lateral{glm::distance(p1, b.position(beside_end)) - std::abs(end.aside)};
	auto const guess{beside_end + progress * (lateral / std::tan(std::abs(end.angle)) + end.along)};
	second_search search{trial.state(), Request, plan, end1};
	if (false == search.run(guess, progress))
	{
		plan.reasons = search.end().reasons;
		plan.reasons.insert(plan.reasons.begin(), std::format("the second turnout doesn't fit into line {} at {:.2f} m", number(Request.to), search.chainage()));
		return plan;
	}
	plan.chainage = search.chainage();
	plan.straight = glm::distance(search.end().point, p1);
	plan.turn = geometry::signed_angle(end1.heading, -search.end().heading);
	// the spacing along the crossover: from the start of the first turnout as far as the start of the second one lies along the first line
	measure_spacing(plan, a, b, s1, Request.direction, plan.straight * std::cos(std::abs(end.angle)) + 2.0 * end.along);
	plan.straight_needed = least_straight(Network, *from, at, laid.speed_diverging);
	plan.spacing_needed = std::max(table_spacing(Request.type), crossover_spacing(Request.type, plan.straight_needed));
	check_norms(plan, Request.type, laid.speed_diverging);
	if (false == plan.reasons.empty())
	{
		plan.proposal = proposal_of(Network, *from, at, Request.type, plan);
		plan.reasons.push_back("proposed: " + plan.proposal);
		return plan;
	}
	plan.fits = true;
	return plan;
}

} // namespace layout
