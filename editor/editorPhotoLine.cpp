/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorPhotoLine.hpp"

#include "editor/editorGeometry.hpp"
#include "utilities/stepped.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

namespace photo_line
{

namespace
{

constexpr double kSameWay{0.012}; // the sine of the angle two straights are one within
constexpr double kSlight{0.0175}; // radians, a degree: a bend of less tells no radius
constexpr double kShortestElement{20.0}; // m, a transition of less is none
constexpr double kSharpest{140.0}; // m
constexpr double kNoRadius{60000.0};
constexpr double kCompound{30.0}; // m of a straight between two curves the same way which is none

double cross(glm::dvec2 const &A, glm::dvec2 const &B)
{
	return A.x * B.y - A.y * B.x;
}

// where the line through A the way U crosses the one through B the way V
std::optional<glm::dvec2> meeting(glm::dvec2 const &A, glm::dvec2 const &U, glm::dvec2 const &B, glm::dvec2 const &V)
{
	auto const sine{cross(U, V)};
	if (std::abs(sine) < 1e-7)
		return std::nullopt;
	return A + U * (cross(B - A, V) / sine);
}

// how far a curve of a radius lies off the vertex more than one of another, the bend of so many radians
double off_by(double const Radius, double const Other, double const Turn)
{
	return std::abs(Radius - Other) * (1.0 / std::cos(0.5 * Turn) - 1.0);
}

double transition_or_none(double const Length)
{
	return Length < kShortestElement ? 0.0 : Length;
}

layout::curve_fit fit_of(layout::vertex const &Vertex, double const Turn)
{
	return layout::fit_curve(layout::transition_shape::clothoid, Turn, Vertex.radius, Vertex.transition_in, Vertex.transition_out);
}

struct leg
{
	glm::dvec2 origin{0.0};
	glm::dvec2 way{0.0, 1.0};
	double length{0.0};
	glm::dvec2 foot(glm::dvec2 const &Point) const { return origin + way * glm::dot(Point - origin, way); }
};

// the radius of a curve between two legs and its transitions: 0 none told, below 0 a slight bend, as wide as there's room
struct bend
{
	double radius{0.0};
	double transition{0.0};
};

class drafter
{
  public:
	drafter(photo_plan::plan const &Plan, std::optional<entry> const &First, std::optional<entry> const &Last, stretches const &Turnouts) : m_plan{Plan}, m_first{First}, m_last{Last}, m_turnouts{Turnouts} {}
	draft made();

  private:
	void enter(entry const &Entry);
	bool turned_off(entry const &Entry) const;
	bool first_stays(entry const &Entry) const;
	void led_onto(entry const &Entry);
	void flip();
	double gap_behind(entry const &Entry, leg const &Leg, leg const *Next) const;
	bool drop(std::size_t Leg);
	void bends();
	std::size_t shorter_of(std::size_t Leg) const;
	double tangent(std::size_t K) const { return (m_radii[K] + m_transitions[K] * m_transitions[K] / (24.0 * m_radii[K])) * std::tan(0.5 * m_turns[K]) + 0.5 * m_transitions[K]; }
	// of the curve before a span and the one after it, 0 where there's none
	double tangent_before(std::size_t K) const { return K > 0 ? tangent(K - 1) : 0.0; }
	double tangent_after(std::size_t K) const { return K < m_vertices.size() ? tangent(K) : 0.0; }
	double span(std::size_t K) const { return glm::distance(K > 0 ? m_vertices[K - 1] : m_start, K < m_vertices.size() ? m_vertices[K] : m_end); }
	void radii_told();
	void clear_of_turnouts();
	void keep_off();
	void fit_between();
	void fit_between(std::size_t K);
	void scale(std::size_t K, double Part);
	void shorten_transitions(std::size_t K, double Room);
	double slighter_gives_way(std::size_t K, double Room);
	double room_beyond(std::size_t K, std::size_t Slight) const;
	bool take_out_worst();
	void straights_or_none();
	void touch_exactly();
	void radii();

	photo_plan::plan const &m_plan;
	std::optional<entry> m_first;
	std::optional<entry> m_last;
	stretches const &m_turnouts;
	std::vector<leg> m_legs;
	std::vector<bend> m_bends;
	glm::dvec2 m_start{0.0};
	glm::dvec2 m_end{0.0};
	std::vector<glm::dvec2> m_vertices;
	std::vector<std::size_t> m_of; // the bend of each vertex
	std::vector<double> m_turns;
	std::vector<double> m_radii;
	std::vector<double> m_transitions;
	std::vector<double> m_most; // m, the longest tangent of each
	std::vector<double> m_told_radii;
	std::vector<double> m_told_transitions;
};

// a straight of its own, turned off the tangent of the turnout: the tangent goes before it and a bend between the two, the straight stays
// where it lies
bool drafter::turned_off(entry const &Entry) const
{
	auto const &first{m_legs.front()};
	if (std::abs(cross(first.way, Entry.out)) < kSameWay)
		return false;
	if (m_legs.size() == 1)
		return true;
	if (first.length < 25.0)
		return false;
	auto const at{meeting(Entry.position, Entry.out, first.origin, first.way)};
	return at.has_value() && glm::dot(*at - Entry.position, Entry.out) > 3.0 && glm::dot(first.origin + first.way * (0.5 * first.length) - *at, first.way) > 10.0;
}

// where the line leaves the tangent of a turnout, and over how many metres it's led onto its straight
struct lead
{
	double at{15.0};
	double room{60.0};
};

// the first place with room for it between the stretches taken along the tangent, before the end of a straight of the length
std::optional<lead> lead_between(std::vector<std::pair<double, double>> const &Taken, double const Length)
{
	if (Taken.empty())
		return lead{};
	auto at{8.0};
	for (auto const &[from, to] : Taken)
	{
		if (from - at >= 45.0)
			return lead{at, std::min(60.0, from - at)};
		at = std::max(at, to);
	}
	if (auto const room{Length - 20.0 - at}; room >= 45.0)
		return lead{at, std::min(60.0, room)};
	return std::nullopt;
}

// a long straight stays as it was measured: led onto it gently, at the first place with room for it where no other turnout lies
void drafter::led_onto(entry const &Entry)
{
	auto &first{m_legs.front()};
	std::vector<std::pair<double, double>> taken;
	for (auto const &[tip, end] : m_turnouts)
	{
		auto const [from, to]{std::minmax({glm::dot(tip - Entry.position, Entry.out), glm::dot(end - Entry.position, Entry.out)})};
		if (to > 2.0 && from < first.length)
			taken.emplace_back(from - 3.0, to + 3.0);
	}
	std::ranges::sort(taken);
	auto const led{lead_between(taken, first.length)};
	if (false == led.has_value())
	{
		first = {Entry.position, Entry.out, first.length};
		return;
	}
	auto const [at, room]{*led};
	auto const from{Entry.position + Entry.out * at};
	auto const onto{first.origin + first.way * (glm::dot(Entry.position - first.origin, first.way) + at + room)};
	m_legs.insert(m_legs.begin(), {leg{Entry.position, Entry.out, at}, leg{from, glm::normalize(onto - from), room}});
	m_bends.insert(m_bends.begin(), {bend{-1.0, 0.0}, bend{-1.0, 0.0}});
}

// the first leg is one of its own: neither the tangent of the turnout nor behind its end
bool drafter::first_stays(entry const &Entry) const
{
	auto const &first{m_legs[0]};
	auto const &next{m_legs[1]};
	auto const at{meeting(Entry.position, Entry.out, next.origin, next.way)};
	auto const ahead{at.has_value() && glm::dot(*at - Entry.position, Entry.out) > 3.0 && glm::dot(next.origin - *at, next.way) > 0.0};
	auto const same{std::abs(cross(first.way, Entry.out)) < kSameWay && std::abs(cross(Entry.position - first.origin, first.way)) < 0.35};
	return ahead && (same || std::abs(cross(next.way, Entry.out)) >= kSameWay);
}

// the first legs which are the tangent of the turnout, or lie behind its end, are the tangent itself
void drafter::enter(entry const &Entry)
{
	while (m_legs.size() > 1 && false == first_stays(Entry))
	{
		m_legs.erase(m_legs.begin());
		m_bends.erase(m_bends.begin());
	}
	auto &first{m_legs.front()};
	if (turned_off(Entry))
	{
		auto const added{m_legs.emplace(m_legs.begin())};
		added->origin = Entry.position;
		added->way = Entry.out;
		m_bends.emplace(m_bends.begin());
		return;
	}
	auto const turned{std::abs(cross(first.way, Entry.out))};
	if (auto const drift{turned * first.length + std::abs(cross(Entry.position - first.origin, first.way))}; first.length > 90.0 && drift > 0.05 && turned < kSameWay)
	{
		led_onto(Entry);
		return;
	}
	if (m_legs.size() > 1 && turned >= kSameWay)
		m_bends.front().radius = 0.0;
	first = {Entry.position, Entry.out, first.length};
}

void drafter::flip()
{
	std::ranges::reverse(m_legs);
	std::ranges::reverse(m_bends);
	for (auto &one : m_legs)
		one.way = -one.way;
}

// the short piece of the line right behind a turnout, no longer than up to the next one there
double drafter::gap_behind(entry const &Entry, leg const &Leg, leg const *Next) const
{
	auto room{30.0};
	if (Next != nullptr)
		if (auto const at{meeting(Leg.origin, Leg.way, Next->origin, Next->way)}; at.has_value())
			room = glm::distance(*at, Entry.position);
	auto gap{std::min(6.0, 0.25 * room)};
	for (auto const &[tip, end] : m_turnouts)
		for (auto const &point : {tip, end})
			if (auto const on{glm::dot(point - Entry.position, Entry.out)}; on > -1.5 && on < gap + 2.0 && std::abs(cross(Entry.out, point - Entry.position)) < 1.0)
				gap = std::min(gap, std::max(0.6, on - 0.2));
	return gap;
}

// a leg taken out, the bends beside it made one
bool drafter::drop(std::size_t const Leg)
{
	auto const last{Leg + 1 == m_legs.size()};
	if (m_legs.size() < (Leg == 0 || last ? 2U : 3U))
		return false;
	if (Leg == 0)
	{
		m_legs.erase(m_legs.begin());
		m_bends.erase(m_bends.begin());
		m_start = m_legs.front().foot(m_start);
		return true;
	}
	if (last)
	{
		m_legs.pop_back();
		m_bends.pop_back();
		m_end = m_legs.back().foot(m_end);
		return true;
	}
	auto const at{static_cast<std::ptrdiff_t>(Leg)};
	m_legs.erase(m_legs.begin() + at);
	m_bends[Leg - 1] = {-1.0, 0.0};
	m_bends.erase(m_bends.begin() + at);
	return true;
}

// of the leg and the next one the shorter, but not the tangent of a turnout
std::size_t drafter::shorter_of(std::size_t const Leg) const
{
	auto result{m_legs[Leg].length < m_legs[Leg + 1].length ? Leg : Leg + 1};
	if (result == 0 && m_first.has_value())
		result = 1;
	if (result + 1 == m_legs.size() && m_last.has_value())
		result = m_legs.size() - 2;
	return result;
}

// where the straights meet; of two alongside, which meet nowhere near, the shorter one goes
void drafter::bends()
{
	for (auto again{true}; again;)
	{
		again = false;
		m_vertices.clear();
		m_of.clear();
		for (std::size_t i = 0; i + 1 < m_legs.size() && false == again; ++i)
		{
			auto const at{meeting(m_legs[i].origin, m_legs[i].way, m_legs[i + 1].origin, m_legs[i + 1].way)};
			if (auto const before{m_vertices.empty() ? m_start : m_vertices.back()}; at.has_value() && glm::dot(*at - before, m_legs[i].way) > -0.5 && glm::dot(m_end - *at, m_legs.back().way) > -0.5)
			{
				m_vertices.push_back(*at);
				m_of.push_back(i);
				continue;
			}
			auto const out{shorter_of(i)};
			again = false == (out == 0 && m_first.has_value()) && drop(out);
		}
	}
}

// half of the room between two bends: a straight of more than 20 m left there, or none
double half_of(double const Room)
{
	return Room > 70.0 ? 0.5 * (Room - 24.0) : 0.5 * Room;
}

void drafter::radii_told()
{
	auto const count{m_vertices.size()};
	m_turns.clear();
	m_radii.clear();
	m_transitions.clear();
	for (std::size_t k = 0; k < count; ++k)
	{
		auto const in{glm::normalize(m_vertices[k] - (k > 0 ? m_vertices[k - 1] : m_start))};
		auto const out{glm::normalize((k + 1 < count ? m_vertices[k + 1] : m_end) - m_vertices[k])};
		m_turns.push_back(std::max(1e-7, std::abs(std::atan2(cross(in, out), glm::dot(in, out)))));
		m_radii.push_back(m_bends[m_of[k]].radius);
		m_transitions.push_back(m_bends[m_of[k]].transition);
	}
	auto const room_for = [this](std::size_t const K) { return half_of(std::min(span(K), span(K + 1))) / std::tan(0.5 * m_turns[K]); };
	for (std::size_t k = 0; k < count; ++k)
		if (m_turns[k] < kSlight && m_radii[k] > 0.0 && m_radii[k] < 4000.0)
			m_radii[k] = -1.0;
	// a radius not measured: as large as there's room for
	for (std::size_t k = 0; k < count; ++k)
		if (m_radii[k] <= 0.0)
		{
			m_transitions[k] = 0.0;
			m_radii[k] = std::min(m_radii[k] < 0.0 ? kNoRadius : 500.0, room_for(k));
		}
	// the two transitions turn no more than the curve does, an arc left between them
	for (std::size_t k = 0; k < count; ++k)
		m_transitions[k] = transition_or_none(m_turns[k] < kSlight ? 0.0 : std::min({m_transitions[k], 0.8 * m_turns[k] * m_radii[k], m_turns[k] * m_radii[k] - 21.5}));
	// an arc of 21 m at least, where there's room for it
	for (std::size_t k = 0; k < count; ++k)
		if (m_radii[k] > 0.0 && m_turns[k] < 0.1 && m_radii[k] * m_turns[k] < 21.5 + m_transitions[k])
			m_radii[k] = std::max(m_radii[k], std::min((22.0 + m_transitions[k]) / m_turns[k], room_for(k)));
	m_told_radii = m_radii;
	m_told_transitions = m_transitions;
}

// no curve reaches into a turnout beside it: the tangents end where it begins. But a turnout the curve told runs through most of is a bent
// one: the curve stays
void drafter::clear_of_turnouts()
{
	auto const count{m_vertices.size()};
	m_most.assign(count, 1e18);
	auto const through = [this](std::size_t const K, double const From, double const To) {
		auto const reach{m_told_radii[K] * std::tan(0.5 * m_turns[K]) + 0.5 * m_told_transitions[K]};
		return m_turns[K] > 0.03 && std::min(reach, To) - From > 0.5 * (To - From);
	};
	for (std::size_t j = 0; j <= count; ++j)
	{
		auto const from{j > 0 ? m_vertices[j - 1] : m_start};
		auto const length{span(j)};
		if (length < 1.0)
			continue;
		auto const way{((j < count ? m_vertices[j] : m_end) - from) / length};
		for (auto const &[tip, end] : m_turnouts)
		{
			auto const middle{0.5 * (tip + end) - from};
			if (auto const on{glm::dot(middle, way)}; on < 0.0 || on > length || std::abs(cross(way, middle)) > 1.5)
				continue;
			auto const [first, last]{std::minmax({glm::dot(tip - from, way), glm::dot(end - from, way)})};
			if (j > 0 && false == through(j - 1, first, last))
				m_most[j - 1] = std::min(m_most[j - 1], std::max(4.0, first));
			if (j < count && false == through(j, length - last, length - first))
				m_most[j] = std::min(m_most[j], std::max(4.0, length - last));
		}
	}
}

void drafter::keep_off()
{
	for (std::size_t k = 0; k < m_vertices.size(); ++k)
		if (auto const own{tangent(k)}; own > m_most[k])
		{
			auto const part{std::max((m_most[k] - 1e-6) / own, std::min(1.0, 800.0 / m_radii[k]))};
			scale(k, part);
		}
}

void drafter::scale(std::size_t const K, double const Part)
{
	m_radii[K] *= Part;
	m_transitions[K] *= Part;
}

// where the arcs alone fit, their transitions give way: shorter ones move the line by centimetres, smaller radii by metres
void drafter::shorten_transitions(std::size_t const K, double const Room)
{
	auto const before{K > 0};
	auto const after{K < m_vertices.size()};
	auto const arcs{(before ? m_radii[K - 1] * std::tan(0.5 * m_turns[K - 1]) : 0.0) + (after ? m_radii[K] * std::tan(0.5 * m_turns[K]) : 0.0)};
	auto const transitions{0.5 * ((before ? m_transitions[K - 1] : 0.0) + (after ? m_transitions[K] : 0.0))};
	if (transitions <= 0.0 || arcs >= Room)
		return;
	auto const part{std::max(0.0, (Room - arcs - 0.5) / transitions)};
	if (part >= 1.0)
		return;
	if (before)
		m_transitions[K - 1] = transition_or_none(m_transitions[K - 1] * part);
	if (after)
		m_transitions[K] = transition_or_none(m_transitions[K] * part);
}

// of two curves the one which turns less gives way first, down to a tangent of 3 m: its line hardly moves by that, the other one's does by
// metres. The two tangents together after it
double drafter::slighter_gives_way(std::size_t const K, double const Room)
{
	auto const before{tangent_before(K)};
	auto const after{tangent_after(K)};
	if (K == 0 || K == m_vertices.size())
		return before + after;
	auto const second{m_turns[K - 1] >= m_turns[K]};
	auto const slight{second ? K : K - 1};
	auto const large{second ? K - 1 : K};
	auto const own{second ? after : before};
	auto const other{second ? before : after};
	auto const left{std::max(3.0, Room - other)};
	if (m_turns[slight] >= 0.5 * m_turns[large] || own <= left)
		return before + after;
	scale(slight, left / own);
	return left + other;
}

// two curves meeting each other, or a curve at the end: no longer than the tangents let them be
void drafter::fit_between(std::size_t const K)
{
	auto const room{span(K) - 1e-9};
	if (tangent_before(K) + tangent_after(K) <= room || room <= 0.0)
		return;
	shorten_transitions(K, room);
	auto const both{slighter_gives_way(K, room)};
	if (both <= room)
		return;
	if (K > 0)
		scale(K - 1, room / both);
	if (K < m_vertices.size())
		scale(K, room / both);
}

void drafter::fit_between()
{
	for (auto round = 0; round < 6; ++round)
		for (std::size_t k = 0; k <= m_vertices.size(); ++k)
			fit_between(k);
}

// a bend with no room for a curve of a track: taken out, the straights beside it meeting without it
bool drafter::take_out_worst()
{
	std::optional<std::size_t> worst;
	for (std::size_t k = 0; k < m_vertices.size(); ++k)
		if (((m_radii[k] < kSharpest && m_turns[k] < 0.06) || false == std::isfinite(m_radii[k]) || m_radii[k] < 20.0) && (false == worst.has_value() || m_turns[k] < m_turns[*worst]))
			worst = k;
	if (false == worst.has_value())
		return false;
	if (auto const out{shorter_of(m_of[*worst])}; (out == 0 && m_first.has_value()) || false == drop(out))
	{
		m_vertices.erase(m_vertices.begin() + static_cast<std::ptrdiff_t>(*worst));
		m_of.erase(m_of.begin() + static_cast<std::ptrdiff_t>(*worst));
	}
	else
		bends();
	return true;
}

// the room on the far side of the slighter one of the two curves by a span, up to the next curve there
double drafter::room_beyond(std::size_t const K, std::size_t const Slight) const
{
	return Slight == K ? span(K + 1) - tangent_after(K + 1) : span(K - 1) - tangent_before(K - 1);
}

// what's left between two bends is no straight at all or one of 21 m at least: the slighter one of the two gives way, or takes it
void drafter::straights_or_none()
{
	for (std::size_t k = 1; k < m_vertices.size(); ++k)
	{
		auto const gap{span(k) - tangent(k - 1) - tangent(k)};
		if (gap < 1e-7 || gap > 21.0)
			continue;
		auto const slight{m_turns[k - 1] < m_turns[k] ? k - 1 : k};
		if (m_turns[slight] > 0.05)
			continue;
		m_transitions[slight] = 0.0;
		auto const own{m_radii[slight] * std::tan(0.5 * m_turns[slight])};
		auto const less{own - (21.0 - gap)};
		auto const more{own + gap};
		auto const beyond{room_beyond(k, slight)};
		auto const other{slight == k ? k - 1 : k};
		auto wanted{less};
		if (less <= 12.0 && false == (m_transitions[other] > 0.0 && less > 3.0) && (more < beyond - 21.0 || more > beyond - 1e-3))
			wanted = std::min(more - 1e-9, beyond - 1e-9);
		if (wanted > 1.0)
			m_radii[slight] = wanted / std::tan(0.5 * m_turns[slight]);
	}
}

// and two that touch do so exactly
void drafter::touch_exactly()
{
	for (auto round = 0; round < 6; ++round)
		for (std::size_t k = 1; k < m_vertices.size(); ++k)
			if (auto const gap{span(k) - tangent(k - 1) - tangent(k)}; std::abs(gap) < 0.02 && gap != 0.0)
			{
				auto const slight{m_turns[k - 1] < m_turns[k] ? k - 1 : k};
				m_radii[slight] += (gap - 1e-10) / std::tan(0.5 * m_turns[slight]);
			}
}

void drafter::radii()
{
	for (auto again = 0; again < 20; ++again)
	{
		radii_told();
		clear_of_turnouts();
		keep_off();
		fit_between();
		if (take_out_worst())
			continue;
		straights_or_none();
		keep_off();
		touch_exactly();
		return;
	}
	// no radii which fit were found: the straights alone
	m_vertices.clear();
	m_turns.clear();
	m_told_radii.clear();
}

// two curves the same way with hardly a straight between them touch each other
class compounder
{
  public:
	compounder(draft &Draft, std::vector<double> const &Radii, std::vector<double> const &Transitions, bool const First, bool const Last)
	    : m_draft{Draft}, m_vertices{Draft.vertices}, m_told{Radii}, m_transitions{Transitions}, m_first{First}, m_last{Last}
	{
	}
	void run();

  private:
	using vertices = std::vector<layout::vertex>;
	double turn(std::size_t K) const;
	double half(std::size_t const K) const { return std::tan(0.5 * std::abs(turn(K))); }
	double apart(std::size_t const K) const { return glm::distance(m_vertices[K - 1].point, m_vertices[K].point); }
	std::vector<double> radii_from(std::size_t First, std::size_t Last, double Radius) const;
	double cost(std::size_t First, std::vector<double> const &Radii) const;
	bool runs_on(std::size_t K) const;
	std::size_t chain_from(std::size_t First) const;
	void chain(std::size_t First, std::size_t Last);
	bool touching(std::size_t First, std::size_t Last);
	bool gives_way(std::size_t Beside, std::size_t Curve);
	bool within_ends(std::size_t First, std::size_t Last) const;
	std::optional<layout::curve_fit> made_to_fit(layout::vertex &Vertex, std::size_t K, bool Last, double Room) const;
	std::optional<double> room_inside(std::size_t K, bool Last) const;
	void beyond_end(bool Last);
	double off_told(std::size_t K, layout::vertex const &Before, layout::vertex const &Own) const;
	void pair(std::size_t K);

	draft &m_draft;
	vertices &m_vertices;
	std::vector<double> const &m_told;
	std::vector<double> const &m_transitions;
	bool m_first;
	bool m_last;
};

double compounder::turn(std::size_t const K) const
{
	auto const in{m_vertices[K].point - (K > 0 ? m_vertices[K - 1].point : m_draft.start)};
	auto const out{(K + 1 < m_vertices.size() ? m_vertices[K + 1].point : m_draft.end) - m_vertices[K].point};
	return std::atan2(cross(in, out), glm::dot(in, out));
}

// one radius gives all the others of a chain, from joint to joint
std::vector<double> compounder::radii_from(std::size_t const First, std::size_t const Last, double const Radius) const
{
	std::vector result{Radius};
	for (auto k{First + 1}; k <= Last; ++k)
		result.push_back((apart(k) - result.back() * half(k - 1)) / half(k));
	return result;
}

double compounder::cost(std::size_t const First, std::vector<double> const &Radii) const
{
	auto sum{0.0};
	for (std::size_t i = 0; i < Radii.size(); ++i)
	{
		if (Radii[i] < kSharpest)
			return 1e18;
		auto const off{off_by(Radii[i], m_told[First + i], turn(First + i))};
		sum += off * off;
	}
	return sum;
}

// the curve and the next one turn the same way with hardly a straight between them
bool compounder::runs_on(std::size_t const K) const
{
	auto const one{turn(K)};
	auto const other{turn(K + 1)};
	auto const straight{apart(K + 1) - m_told[K] * half(K) - m_told[K + 1] * half(K + 1)};
	return one * other > 0.0 && std::min(std::abs(one), std::abs(other)) > kSlight && straight < std::max(kCompound, std::min(90.0, 0.5 * (m_transitions[K] + m_transitions[K + 1])));
}

std::size_t compounder::chain_from(std::size_t const First) const
{
	auto last{First};
	while (last + 1 < m_vertices.size() && runs_on(last))
		++last;
	return last;
}

// a transition moves the arc a little: the tangents made to touch again
bool compounder::touching(std::size_t const First, std::size_t const Last)
{
	for (auto round = 0; round < 30; ++round)
		for (auto k{First + 1}; k <= Last; ++k)
		{
			auto const before{fit_of(m_vertices[k - 1], turn(k - 1))};
			auto const own{fit_of(m_vertices[k], turn(k))};
			if (false == before.error.empty() || false == own.error.empty())
				return false;
			auto const gap{apart(k) - before.tangent_out - own.tangent_in};
			m_vertices[k].radius += (gap - 1e-10) / half(k);
		}
	return true;
}

// the curve beside a chain, before it or behind it, made as small as it leaves room for
bool compounder::gives_way(std::size_t const Beside, std::size_t const Curve)
{
	auto const before{Beside < Curve};
	auto const own{fit_of(m_vertices[Curve], turn(Curve))};
	auto const other{fit_of(m_vertices[Beside], turn(Beside))};
	if (false == own.error.empty() || false == other.error.empty())
		return false;
	auto const room{glm::distance(m_vertices[Curve].point, m_vertices[Beside].point) - (before ? own.tangent_in : own.tangent_out)};
	auto const needs{before ? other.tangent_out : other.tangent_in};
	if (needs <= room - 1e-6)
		return true;
	if (room < 3.0)
		return false;
	auto const part{(room - 1e-6) / needs};
	auto &vertex{m_vertices[Beside]};
	vertex.radius *= part;
	vertex.transition_in *= part;
	vertex.transition_out *= part;
	return off_by(m_told[Beside], vertex.radius, turn(Beside)) < 0.3;
}

bool compounder::within_ends(std::size_t const First, std::size_t const Last) const
{
	if (First == 0 && fit_of(m_vertices[First], turn(First)).tangent_in >= glm::distance(m_draft.start, m_vertices[First].point))
		return false;
	return Last + 1 != m_vertices.size() || fit_of(m_vertices[Last], turn(Last)).tangent_out < glm::distance(m_draft.end, m_vertices[Last].point);
}

// a chain of curves, one touching the next: the radii as near to the ones told as the tangents let them be, those of the longest curves
// most of all
void compounder::chain(std::size_t const First, std::size_t const Last)
{
	auto const count{Last - First + 1};
	auto best{1e18};
	auto at{0.0};
	for (auto const part : scaled(0.5, std::nextafter(2.0, 0.0), 1.002))
		if (auto const sum{cost(First, radii_from(First, Last, m_told[First] * part))}; sum < best)
		{
			best = sum;
			at = m_told[First] * part;
		}
	if (best >= 1e17 || std::sqrt(best / static_cast<double>(count)) >= 0.6)
		return;
	auto const radii{radii_from(First, Last, at)};
	auto const as_before{m_vertices};
	for (std::size_t i = 0; i < count; ++i)
	{
		auto &vertex{m_vertices[First + i]};
		vertex.radius = radii[i] - (i > 0 ? 1e-9 : 0.0);
		vertex.transition_in = i == 0 ? transition_or_none(std::min(m_transitions[First], 0.6 * std::abs(turn(First)) * radii.front())) : 0.0;
		vertex.transition_out = i + 1 == count ? transition_or_none(std::min(m_transitions[Last], 0.6 * std::abs(turn(Last)) * radii.back())) : 0.0;
	}
	auto fits{touching(First, Last)};
	if (fits && First > 0)
		fits = gives_way(First - 1, First);
	if (fits && Last + 1 < m_vertices.size())
		fits = gives_way(Last + 1, Last);
	if (false == (fits && within_ends(First, Last)))
	{
		m_vertices = as_before;
		return;
	}
	for (auto k{First}; k <= Last; ++k)
		m_draft.settled[k] = 1;
}

// the curve at an end of the line, its radius made smaller until its tangent ends within the room there; none: no curve fits
std::optional<layout::curve_fit> compounder::made_to_fit(layout::vertex &Vertex, std::size_t const K, bool const Last, double const Room) const
{
	for (auto round = 0; round < 40; ++round)
	{
		auto const fit{fit_of(Vertex, turn(K))};
		auto const over{(Last ? fit.tangent_out : fit.tangent_in) - (Room - 1e-6)};
		if (false == fit.error.empty() || over <= 0.0)
			break;
		Vertex.radius -= over / half(K) + 1e-9;
	}
	auto fit{fit_of(Vertex, turn(K))};
	return fit.error.empty() ? std::optional{std::move(fit)} : std::nullopt;
}

// the room on the inner side of the curve at an end of the line, up to the curve beside it; none: that one doesn't fit itself
std::optional<double> compounder::room_inside(std::size_t const K, bool const Last) const
{
	if (m_vertices.size() == 1)
		return glm::distance(Last ? m_draft.start : m_draft.end, m_vertices[K].point);
	auto const other{Last ? K - 1 : K + 1};
	auto const beside{fit_of(m_vertices[other], turn(other))};
	if (false == beside.error.empty())
		return std::nullopt;
	return glm::distance(m_vertices[other].point, m_vertices[K].point) - (Last ? beside.tangent_out : beside.tangent_in);
}

// a track ending in a curve, which goes on beyond its end: no transition there, and the radius as told where that lets it be
void compounder::beyond_end(bool const Last)
{
	auto const k{Last ? m_vertices.size() - 1 : 0};
	if (m_draft.settled[k] != 0 || (Last ? m_last : m_first) || std::abs(turn(k)) < 0.05)
		return;
	auto vertex{m_vertices[k]};
	auto const room{glm::distance(Last ? m_draft.end : m_draft.start, vertex.point)};
	auto const own_half{half(k)};
	if (vertex.radius > 0.995 * m_told[k] || m_told[k] * own_half + 0.5 * m_transitions[k] < room - 20.0)
		return;
	vertex.radius = std::min(m_told[k], (room - 1e-6) / own_half);
	(Last ? vertex.transition_out : vertex.transition_in) = 0.0;
	(Last ? vertex.transition_in : vertex.transition_out) = transition_or_none(std::min(m_transitions[k], 0.6 * std::abs(turn(k)) * vertex.radius));
	auto const fit{made_to_fit(vertex, k, Last, room)};
	auto const free{room_inside(k, Last)};
	if (false == fit.has_value() || false == free.has_value())
		return;
	if ((Last ? fit->tangent_in : fit->tangent_out) > *free - 1e-6 || std::abs(vertex.radius - m_told[k]) >= std::abs(m_vertices[k].radius - m_told[k]))
		return;
	m_vertices[k] = vertex;
	m_draft.settled[k] = 1;
}

// how far two curves beside each other lie off the ones told, the one further off
double compounder::off_told(std::size_t const K, layout::vertex const &Before, layout::vertex const &Own) const
{
	return std::max(off_by(Before.radius, m_told[K - 1], turn(K - 1)), off_by(Own.radius, m_told[K], turn(K)));
}

// two curves the same way with hardly a straight between them touch, the transitions left at the outer ends alone; both radii taken larger or
// smaller alike until they do. Not where that takes the track off its place: a short straight between them then
void compounder::pair(std::size_t const K)
{
	auto const turn_before{turn(K - 1)};
	auto const turn_own{turn(K)};
	if (m_draft.settled[K - 1] != 0 || m_draft.settled[K] != 0 || turn_before * turn_own <= 0.0 || std::min(std::abs(turn_before), std::abs(turn_own)) < kSlight)
		return;
	auto const &before{m_vertices[K - 1]};
	auto const &own{m_vertices[K]};
	auto const room{apart(K)};
	auto const fit_before{fit_of(before, turn_before)};
	auto const fit_own{fit_of(own, turn_own)};
	if (false == fit_before.error.empty() || false == fit_own.error.empty())
		return;
	if (auto const gap{room - fit_before.tangent_out - fit_own.tangent_in}; gap > kCompound || (std::abs(gap) < 1e-6 && before.transition_out == 0.0 && own.transition_in == 0.0))
		return;
	auto const free_before{glm::distance(K > 1 ? m_vertices[K - 2].point : m_draft.start, before.point) - (K > 1 ? fit_of(m_vertices[K - 2], turn(K - 2)).tangent_out : 0.0)};
	auto const behind{K + 1 < m_vertices.size()};
	auto const free_after{glm::distance(behind ? m_vertices[K + 1].point : m_draft.end, own.point) - (behind ? fit_of(m_vertices[K + 1], turn(K + 1)).tangent_in : 0.0)};
	auto first{before};
	auto second{own};
	first.transition_out = 0.0;
	second.transition_in = 0.0;
	auto const needs = [&first, &before, &second, &own, turn_before, turn_own](double const Part) {
		first.radius = before.radius * Part;
		second.radius = own.radius * Part;
		auto const one{fit_of(first, turn_before)};
		auto const other{fit_of(second, turn_own)};
		return one.error.empty() && other.error.empty() ? one.tangent_out + other.tangent_in : -1.0;
	};
	auto low{0.6};
	auto high{1.8};
	if (needs(low) > room || needs(high) < room)
		return;
	for (auto i = 0; i < 80; ++i)
	{
		auto const middle{0.5 * (low + high)};
		(needs(middle) > room ? high : low) = middle;
	}
	needs(low);
	if (fit_of(first, turn_before).tangent_in > free_before - 1e-6 || fit_of(second, turn_own).tangent_out > free_after - 1e-6)
		return;
	if (off_told(K, first, second) > std::max(0.4, off_told(K, before, own)))
		return;
	m_vertices[K - 1] = first;
	m_vertices[K] = second;
	m_draft.settled[K - 1] = 1;
	m_draft.settled[K] = 1;
}

void compounder::run()
{
	if (m_vertices.empty())
		return;
	for (std::size_t first = 0; first + 1 < m_vertices.size();)
	{
		auto const last{chain_from(first)};
		if (last > first)
			chain(first, last);
		first = last + 1;
	}
	beyond_end(false);
	beyond_end(true);
	for (std::size_t k = 1; k < m_vertices.size(); ++k)
		pair(k);
}

draft drafter::made()
{
	for (auto const &one : m_plan.straights)
	{
		auto &own{m_legs.emplace_back()};
		own.origin = one.origin + one.direction * (0.5 * one.length());
		own.way = one.direction;
		own.length = one.length();
	}
	for (auto const &one : m_plan.curves)
		m_bends.push_back({one.radius, one.transition});
	draft result;
	if (m_legs.empty())
		return result;
	if (m_first.has_value())
		enter(*m_first);
	if (m_last.has_value())
	{
		flip();
		enter(*m_last);
		flip();
	}
	auto const several{m_legs.size() > 1};
	leg const *const second{several ? &m_legs[1] : nullptr};
	leg const *const last_but_one{several ? &m_legs[m_legs.size() - 2] : nullptr};
	m_start = m_first.has_value() ? m_first->position + m_first->out * gap_behind(*m_first, m_legs.front(), second) : m_legs.front().foot(m_plan.start);
	m_end = m_last.has_value() ? m_last->position + m_last->out * gap_behind(*m_last, m_legs.back(), last_but_one) : m_legs.back().foot(m_plan.end);
	result.joined = m_first.has_value() && m_last.has_value() && false == several;
	if (result.joined)
		return result;
	bends();
	radii();
	result.start = m_start;
	result.end = m_end;
	result.turns = m_turns;
	for (std::size_t k = 0; k < m_vertices.size(); ++k)
	{
		layout::vertex vertex;
		vertex.point = m_vertices[k];
		vertex.radius = m_radii[k];
		vertex.transition_in = m_transitions[k] < 5.0 ? 0.0 : m_transitions[k];
		vertex.transition_out = vertex.transition_in;
		result.vertices.push_back(vertex);
	}
	result.settled.assign(result.vertices.size(), 0);
	compounder{result, m_told_radii, m_told_transitions, m_first.has_value(), m_last.has_value()}.run();
	return result;
}

} // namespace

draft draft_of(photo_plan::plan const &Plan, std::optional<entry> const &First, std::optional<entry> const &Last, stretches const &Turnouts)
{
	return drafter{Plan, First, Last, Turnouts}.made();
}

std::vector<layout::vertex> rounded(draft const &Draft)
{
	auto result{Draft.vertices};
	for (std::size_t k = 0; k < result.size(); ++k)
	{
		if (Draft.settled[k] != 0)
			continue;
		auto &vertex{result[k]};
		auto step{500.0};
		if (vertex.radius < 400.0)
			step = 5.0;
		else if (vertex.radius < 1000.0)
			step = 10.0;
		else if (vertex.radius < 4000.0)
			step = 50.0;
		if (auto const round{std::round(vertex.radius / step) * step}; Draft.turns[k] > kSlight && off_by(round, vertex.radius, Draft.turns[k]) < 0.04)
			vertex.radius = round;
		vertex.transition_in = std::min(std::round(vertex.transition_in / 10.0) * 10.0, std::floor(0.9 * Draft.turns[k] * vertex.radius / 10.0) * 10.0);
		vertex.transition_out = vertex.transition_in;
	}
	return result;
}

void cant(std::vector<layout::vertex> &Vertices, std::vector<char> const &Settled, double const Speed)
{
	auto const own = [Speed](layout::vertex const &Vertex, double const Transition) { return Transition >= kShortestElement ? std::clamp(std::round((11.8 * Speed * Speed / Vertex.radius - 60.0) / 5.0) * 5.0, 0.0, 150.0) : 0.0; };
	for (std::size_t first = 0; first < Vertices.size();)
	{
		auto last{first};
		while (Settled[first] != 0 && last + 1 < Vertices.size() && Settled[last + 1] != 0 && Vertices[last].transition_out == 0.0 && Vertices[last + 1].transition_in == 0.0)
			++last;
		// a curve going on beyond the end of the line has one transition, on its inner side
		auto common{last == first ? own(Vertices[first], std::max(Vertices[first].transition_in, Vertices[first].transition_out)) : 150.0};
		if (last > first)
			for (auto k{first}; k <= last; ++k)
				common = std::min(common, own(Vertices[k], std::min(Vertices[first].transition_in, Vertices[last].transition_out)));
		for (auto k{first}; k <= last; ++k)
			Vertices[k].cant = common;
		first = last + 1;
	}
}

bool canted_at(std::vector<layout::vertex> const &Vertices, std::vector<double> const &Turns, stretches const &Turnouts)
{
	for (std::size_t k = 0; k < Vertices.size(); ++k)
	{
		auto const &vertex{Vertices[k]};
		if (vertex.cant <= 0.0)
			continue;
		auto const reach{vertex.radius * std::tan(0.5 * Turns[k]) + 0.5 * std::max(vertex.transition_in, vertex.transition_out) + 5.0};
		if (std::ranges::any_of(Turnouts, [&vertex, reach](auto const &One) { return glm::distance(One.first, vertex.point) < reach || glm::distance(One.second, vertex.point) < reach; }))
			return true;
	}
	return false;
}

} // namespace photo_line
