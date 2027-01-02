/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorPhotoLay.hpp"

#include "editor/editorGeometry.hpp"
#include "editor/editorPhotoLine.hpp"
#include "editor/editorPhotoPlan.hpp"
#include "editor/layout/layoutTurnout.hpp"
#include "utilities/stepped.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string_view>
#include <utility>

namespace photo_lay
{

namespace
{

constexpr double kShort{200.0}; // m: a track of less, leaving no other one, may be none
constexpr double kNothing{40.0}; // m, one that short tells nothing
constexpr double kNoRoom{3.3}; // m, two tracks can't run closer than that beside each other
constexpr double kPastFrog{48.0}; // m from the tip of its turnout a branch lies nearer than that to its main track
constexpr double kSide{2500.0}; // m, a longer track is a running line
constexpr double kLedOn{28.0}; // m an end is led on at most for a turnout by it
constexpr double kNotToEnd{4.0}; // m a turnout keeps from the end of the track: the plan begins a line some metres within its points
constexpr double kOff{1.0}; // m a tip lies off the line laid at most
constexpr double kWorst{0.2}; // m, the branch off the diverging track of a type
constexpr double kSeen{0.12}; // m, of a turnout the photo itself told
constexpr double kLoose{70.0}; // m from a turnout its track is joined to it at most
constexpr double kMeet{3.0}; // m, two tracks in line whose ends lie closer are one
constexpr double kBeside{12.0}; // m, a track further off isn't beside it
constexpr double kParallel{2e-4}; // rad: two straights within it are meant to run alike, 2 cm off in 100 m
constexpr double kCornerMoved{10.0}; // m a vertex moves for that at most, all but a centimetre or so of it along the track
constexpr double kMovedAside{1.0}; // m a track moves for that at most
constexpr int kRounds{3};

// the turnouts in common use, first the ones a branch is taken for when it fits several alike. The 1:6,6 isn't in the catalogue: a branch of
// its shape is laid as the one of these it fits
struct common_type
{
	std::string_view name;
	int shape;      // of shapes()
	double penalty; // m, more than the others it has to fit
};
constexpr std::array<common_type, 6> kTypes{{{"Rz 60E1-300-1:9", 1, 0.0},
                                             {"Rz 60E1-190-1:9", 0, 0.0},
                                             {"Rz 60E1-500-1:12", 6, 0.0},
                                             {"Rz 60E1-760-1:14", 8, 0.004},
                                             {"Rz 60E1-1200-1:18,5", 9, 0.012},
                                             {"Rz 49E1-190-1:7,5", 4, 0.012}}};
constexpr int kLong300{0}; // of kTypes, and the shorter one of the same angle
constexpr int kShort190{1};

struct shape_data
{
	double radius;
	double ratio;
	double a;
	double b;
};
constexpr std::array<shape_data, 11> kShapes{{{190.0, 9.0, 10.523, 16.615},
                                              {300.0, 9.0, 16.615, 16.615},
                                              {140.0, 6.6, 16.0, 12.0},
                                              {190.0, 6.6, 14.312, 10.91},
                                              {190.0, 7.5, 12.611, 12.611},
                                              {300.0, 9.403, 15.907, 17.343},
                                              {500.0, 12.0, 20.797, 20.797},
                                              {500.0, 14.0, 17.834, 24.537},
                                              {760.0, 14.0, 27.108, 27.108},
                                              {1200.0, 18.5, 32.409, 32.409},
                                              {2500.0, 26.5, 47.153, 47.153}}};

// the diverging track as the fit sees it: the lead, the arc and the straight to the end of it
trace_station::turnout_shape shape_of(shape_data const &Data)
{
	constexpr double step{0.5};
	trace_station::turnout_shape result;
	auto const angle{std::atan(1.0 / Data.ratio)};
	auto const tangent{Data.radius * std::tan(angle / 2.0)};
	auto const lead{Data.a - tangent};
	for (int i = 0; i * step < lead; ++i)
		result.diverging.emplace_back(i * step, 0.0);
	for (int i = 0; i * step / Data.radius < angle; ++i)
	{
		auto const turned{i * step / Data.radius};
		result.diverging.emplace_back(lead + Data.radius * std::sin(turned), Data.radius * (1.0 - std::cos(turned)));
	}
	for (int i = 0; i * step <= Data.b - tangent; ++i)
	{
		auto const on{tangent + i * step};
		result.diverging.emplace_back(Data.a + on * std::cos(angle), on * std::sin(angle));
	}
	result.length = Data.a + Data.b;
	return result;
}

double cross(glm::dvec2 const &A, glm::dvec2 const &B)
{
	return A.x * B.y - A.y * B.x;
}

glm::dvec2 left_of(glm::dvec2 const &Way)
{
	return {-Way.y, Way.x};
}

std::string slip_name(photo_auto::slip const &Slip)
{
	if (Slip.curves == 2)
		return "Rkpd 60E1-190-1:9";
	return Slip.curves == 1 ? "Rkp 60E1-190-1:9" : "Skrz 49E1-1:9";
}

// from the point to the nearest one of the line of points
double off_axis(std::vector<photo_follow::point> const &Axis, glm::dvec2 const &Point)
{
	auto result{std::numeric_limits<double>::max()};
	for (std::size_t i = 1; i < Axis.size(); ++i)
	{
		auto const from{Axis[i - 1].position};
		auto const way{Axis[i].position - from};
		auto const square{glm::dot(way, way)};
		auto const part{square > 0.0 ? std::clamp(glm::dot(Point - from, way) / square, 0.0, 1.0) : 0.0};
		result = std::min(result, glm::distance(from + way * part, Point));
	}
	return result;
}

bool tells(std::string_view const Why, std::string_view const What)
{
	return Why.find(What) != std::string_view::npos;
}

bool of_the_cant(std::string const &Why)
{
	return tells(Why, "cant deficiency") || tells(Why, "The cant");
}

// an end of a track: its number and the end, 0 the first point, 1 the last
using end_key = std::pair<int, int>;

struct piece
{
	photo_auto::track track;
	std::vector<photo_follow::point> seen; // before the longest track set it
	photo_plan::settings settings;
	photo_plan::plan plan;
	bool dropped{false};
	bool laid{false};
	std::vector<photo_follow::point> &axis() { return track.axis; }
	std::vector<photo_follow::point> const &axis() const { return track.axis; }
	double length() const { return track.length(); }
};

class layer
{
  public:
	layer(layout::network const &Network, found const &Found, std::set<end_key> Forced, height const &Height, progress const &Progress);
	bool run(); // false: stopped
	layout::network const &network() const { return m_model.state(); }
	report told() const;
	// the turnouts refused for the track not being straight there, or for its cant: the next round holds it straight under them
	std::set<end_key> refused_for_curves() const;

  private:
	struct spot
	{
		layout::line_id line{layout::line_id::none};
		double at{0.0};
		double off{std::numeric_limits<double>::max()};
	};
	struct tip
	{
		layout::node_id node{layout::node_id::none};
		photo_line::entry entry;
	};
	struct fitted
	{
		layout::line_id line{layout::line_id::none};
		double at{0.0};
		int type{0}; // of kTypes
		int direction{1};
		double side{0.0};
	};
	using ends = std::pair<std::optional<tip>, std::optional<tip>>;
	// the points of a branch by its turnout: along the line it leaves and beside it, how well each is known, and which side they lie on
	struct branch_seen
	{
		std::vector<glm::dvec2> points;
		std::vector<double> sigmas;
		double side{0.0};
	};
	struct typed_fit
	{
		int type{-1}; // of kTypes, below 0 none
		trace_station::turnout_fit fit;
	};

	void drop_short();
	void drop_doubles();
	bool room_for(int Track) const;
	void lead_on();
	void lead_on(int Track, bool Last);
	double nearest_turnout(int Track, bool Last) const;
	void straighten_slips();
	void make_plans();
	void choose_turnouts();
	bool of_slip(int Track) const;
	std::vector<std::pair<double, double>> under_turnouts(int Track, bool Forced) const;

	layout::outcome execute(layout::command const &Command, bool Strict) { return m_model.execute(Command, Strict ? layout::edit_policy::refuse_block : layout::edit_policy::no_new_block); }
	bool executed(layout::command const &Command);
	void back_to(std::size_t Steps);
	spot locate(glm::dvec2 const &Point, glm::dvec2 const &Way) const;
	layout::solved_line const &solved(layout::line_id const Line) const { return m_model.state().find(Line)->solved; }
	glm::dvec2 place(layout::node_id const Node) const { return geometry::plan_of(m_model.state().find(Node)->position); }

	int end_at(int Track, photo_auto::slip const &Slip) const;
	void put_slip(std::size_t Slip);
	bool slip_crosses(layout::outcome const &Outcome, photo_auto::slip const &Slip);
	bool put_slip(photo_auto::slip const &Slip, spot const &Spot, layout::turnout_type const &Type, bool Strict, std::string &Why);
	glm::dvec2 main_way(photo_auto::turnout const &Turnout) const;
	bool on_straight(photo_auto::turnout const &Turnout) const;
	spot under(photo_auto::turnout const &Turnout);
	branch_seen seen_beside(layout::solved_line const &Line, double At, photo_auto::turnout const &Turnout) const;
	typed_fit best_type(branch_seen const &Seen, int Shape, int Direction) const;
	std::optional<fitted> fit(photo_auto::turnout const &Turnout);
	std::optional<tip> insert(photo_auto::turnout const &Turnout, double Moved = 0.0);
	std::optional<tip> insert(photo_auto::turnout const &Turnout, fitted const &Fit, bool Strict);
	std::optional<tip> insert_slower(photo_auto::turnout const &Turnout, fitted const &Fit);
	std::optional<tip> inserted(layout::outcome const &Outcome, fitted const &Fit, layout::solved_line const &Before) const;
	std::string &why(photo_auto::turnout const &Turnout) { return m_why[{Turnout.branch, Turnout.branch_start ? 0 : 1}]; }

	std::optional<glm::dvec2> way_beside(glm::dvec2 const &From, glm::dvec2 const &To) const;
	bool set_parallel(photo_line::draft &Draft, ends const &Ends) const;
	bool lay_line(photo_plan::plan const &Plan, ends const &Ends, bool Side);
	bool lay_draft(photo_line::draft const &Draft, ends const &Ends, bool Side);
	bool lay_as_built(layout::create_line const &Line);
	void join_ends(layout::outcome const &Laid, ends const &Ends);
	bool lay_plan(photo_plan::plan const &Plan, ends const &Ends, bool Side);
	double astray(int Track, std::set<layout::line_id> const &Before) const;
	bool lay_best(int Track, ends const &Ends);

	std::optional<photo_auto::turnout> turnout_at(int Track, int End) const;
	bool ready(int Track) const;
	bool crossover(int Track, photo_auto::turnout const &First, photo_auto::turnout const &Last);
	bool crossover(fitted const &First, fitted const &Last, layout::solved_line const &Onto);
	bool connect(fitted const &First, fitted const &Last, layout::solved_line const &Onto, int Type, bool Strict);
	void face(photo_auto::turnout const &Last, ends &Ends, double Length);
	photo_line::stretches turnouts_on(int Track) const;
	void lay_track(int Track);
	bool on_curve(int Track, int End) const;
	bool lay_ready(bool Straights);
	std::vector<int> waits_for(int Track) const;
	bool free_one();
	void join_later();
	// a diverging track nothing goes on from, and the line of its track lying loose by it: where that comes nearest, and which way it goes on
	struct loose
	{
		layout::node_id tip{layout::node_id::none};
		layout::line_id line{layout::line_id::none};
		double at{0.0};
		double ahead{1.0};
		layout::node_id near_end{layout::node_id::none};
		layout::node_id far_end{layout::node_id::none};
	};
	std::vector<layout::node_id> loose_tips() const;
	std::vector<layout::node_id> loose_ends() const;
	std::optional<loose> loose_by(layout::node_id Tip, double Within) const;
	bool join_loose(loose const &Loose, double Reach, bool Strict);
	bool moved_aside(std::vector<glm::dvec2> const &Seen) const;
	bool join(layout::node_id From, layout::node_id To, bool Strict);
	glm::dvec2 way_out(layout::node_id Free) const;
	bool join_loose(layout::node_id Tip, double Within);
	void join_loose();
	void drop_scraps();
	void drop_loose();
	bool going_on();

	layout::model m_model;
	std::vector<piece> m_tracks;
	std::vector<photo_auto::turnout> m_turnouts;
	std::vector<photo_auto::slip> m_slips;
	std::set<end_key> m_forced;
	height const &m_height;
	progress const &m_progress;
	bool m_stopped{false};

	std::vector<layout::turnout_type> m_types;
	std::vector<trace_station::turnout_shape> m_type_shapes;

	std::map<end_key, photo_auto::turnout> m_at_end; // the turnout an end of a track leaves
	std::set<layout::line_id> m_there; // the lines of the network given
	std::map<end_key, photo_auto::turnout> m_all_ends; // the same, with the ones laid later
	std::map<end_key, photo_auto::turnout> m_later;
	std::map<end_key, std::size_t> m_slip_at;
	std::map<end_key, tip> m_slip_tips;
	std::map<std::size_t, std::string> m_slip_why; // of the ones tried, empty once laid
	std::map<end_key, std::string> m_why; // empty once laid
	std::set<end_key> m_put;
	std::map<end_key, layout::node_id> m_free_ends;
	std::map<end_key, layout::node_id> m_tips; // of the turnouts put for the ends of the tracks
	std::array<layout::node_id, 2> m_last_nodes{layout::node_id::none, layout::node_id::none};
	photo_line::stretches m_under; // the turnouts on the track being laid
};

layer::layer(layout::network const &Network, found const &Found, std::set<end_key> Forced, height const &Height, progress const &Progress)
    : m_model{Network}, m_turnouts{Found.turnouts}, m_slips{Found.slips}, m_forced{std::move(Forced)}, m_height{Height}, m_progress{Progress}
{
	for (auto const &[id, line] : Network.lines())
		m_there.insert(id);
	for (auto const &track : Found.tracks)
	{
		piece one;
		one.track = track;
		m_tracks.push_back(std::move(one));
	}
	for (auto const &type : kTypes)
	{
		m_types.push_back(*layout::turnout_type_of(std::string{type.name}));
		auto const &made{m_types.back()};
		m_type_shapes.push_back(shape_of({made.radius, made.ratio, made.a, made.b}));
	}
}

bool layer::of_slip(int const Track) const
{
	return std::ranges::any_of(m_slips, [Track](photo_auto::slip const &Slip) { return Slip.main == Track || Slip.before == Track || Slip.after == Track; });
}

// half of the track and more lies too near to longer ones
bool layer::room_for(int const Track) const
{
	auto const &own{m_tracks[Track]};
	std::size_t tight{0};
	for (auto const &point : own.axis())
		if (std::ranges::any_of(m_tracks, [&own, &point](piece const &Other) { return &Other != &own && false == Other.dropped && Other.axis().size() > 1 && Other.length() >= own.length() && off_axis(Other.axis(), point.position) < kNoRoom; }))
			++tight;
	return 2 * tight <= own.axis().size();
}

// a short track leaving no other one, too short to tell anything or with no room for it between the others, is none
void layer::drop_short()
{
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
	{
		auto &track{m_tracks[i]};
		if (track.axis().size() < 2)
		{
			track.dropped = true;
			continue;
		}
		if (of_slip(i) || track.length() >= kShort || std::ranges::any_of(m_turnouts, [i](photo_auto::turnout const &Turnout) { return Turnout.branch == i; }))
			continue;
		track.dropped = track.length() < kNothing || false == room_for(i);
	}
}

// of two tracks closer beside each other than they can run the shorter one is none. A branch lies so near its main track up to beyond the frog
void layer::drop_doubles()
{
	auto const beside = [](piece const &Track, photo_follow::point const &Point) {
		auto result{std::numeric_limits<double>::max()};
		auto const &axis{Track.axis()};
		for (std::size_t i = 1; i < axis.size(); ++i)
		{
			auto const from{axis[i - 1].position};
			auto const way{axis[i].position - from};
			auto const part{std::clamp(glm::dot(Point.position - from, way) / std::max(glm::dot(way, way), 1e-9), 0.0, 1.0)};
			auto const off{glm::distance(Point.position, from + way * part)};
			if (off < result && std::abs(glm::dot(glm::normalize(way), Point.direction)) > 0.9994)
				result = off;
		}
		return result;
	};
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
	{
		auto &own{m_tracks[i]};
		if (own.dropped || of_slip(i))
			continue;
		auto const by_its_turnout = [this, i](photo_follow::point const &Point) { return std::ranges::any_of(m_turnouts, [i, &Point](photo_auto::turnout const &Turnout) { return Turnout.branch == i && glm::distance(Turnout.tip, Point.position) < kPastFrog; }); };
		auto const too_close = [this, &own, &beside](photo_follow::point const &Point) {
			return std::ranges::any_of(m_tracks, [&own, &beside, &Point](piece const &Other) {
				if (&Other == &own || Other.dropped || Other.length() <= own.length())
					return false;
				auto const off{beside(Other, Point)};
				return off > 0.9 && off < kNoRoom;
			});
		};
		auto const close{std::ranges::count_if(own.axis(), [&by_its_turnout, &too_close](photo_follow::point const &Point) { return false == by_its_turnout(Point) && too_close(Point); })};
		own.dropped = static_cast<double>(close) > 0.4 * static_cast<double>(own.axis().size());
	}
}

// how near to the end of the track the turnouts on it come, m along it
double layer::nearest_turnout(int const Track, bool const Last) const
{
	auto const length{m_tracks[Track].axis().back().along};
	auto closest{std::numeric_limits<double>::max()};
	for (auto const &turnout : m_turnouts)
		if (turnout.main == Track && turnout.length < 60.0 && false == m_tracks[turnout.branch].dropped)
		{
			auto const [from, to]{std::minmax({turnout.start, turnout.start + turnout.direction * turnout.length})};
			closest = std::min(closest, Last ? length - to : from);
		}
	return closest;
}

// a turnout by the very end of its main track, seen some metres short: the free end led on straight till the turnout lies on it
void layer::lead_on(int const Track, bool const Last)
{
	auto &axis{m_tracks[Track].axis()};
	auto const end{Last ? axis.back().position : axis.front().position};
	if (std::ranges::any_of(m_turnouts, [Track, Last](photo_auto::turnout const &Turnout) { return Turnout.branch == Track && Turnout.branch_start != Last; }) ||
	    std::ranges::any_of(m_slips, [Track, &end](photo_auto::slip const &Slip) { return (Slip.main == Track || Slip.before == Track || Slip.after == Track) && glm::distance(Slip.middle, end) < 45.0; }))
		return;
	auto const length{axis.back().along};
	auto const needs{kNotToEnd - nearest_turnout(Track, Last)};
	if (needs < 0.0 || needs > kLedOn)
		return;
	auto const back{std::min<std::size_t>(4, axis.size() - 1)};
	auto const way{glm::normalize(Last ? end - axis[axis.size() - 1 - back].position : end - axis[back].position)};
	std::vector<photo_follow::point> more;
	auto const add = [&more, &end, &way, Last, length](double const On) {
		photo_follow::point point;
		point.position = end + way * On;
		point.direction = Last ? way : -way;
		point.along = Last ? length + On : -On;
		point.led = true;
		more.push_back(point);
	};
	for (int i = 1; i * 2.5 < needs; ++i)
		add(i * 2.5);
	add(needs);
	if (Last)
	{
		axis.insert(axis.end(), more.begin(), more.end());
		return;
	}
	axis.insert(axis.begin(), more.rbegin(), more.rend());
	for (auto &point : axis)
		point.along += needs;
	for (auto &turnout : m_turnouts)
		if (turnout.main == Track)
			turnout.start += needs;
}

void layer::lead_on()
{
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
		if (false == m_tracks[i].dropped && m_tracks[i].axis().size() > 4)
			for (auto const last : {false, true})
				lead_on(i, last);
}

// a slip lies on a straight: its rails tell the axis of its main track badly, so what's before it and beyond it tells it, and the points
// within it are put on the line between them
void layer::straighten_slips()
{
	constexpr std::size_t beside{8};
	for (auto const &slip : m_slips)
	{
		auto &axis{m_tracks[slip.main].axis()};
		std::vector<std::size_t> within;
		for (std::size_t i = 0; i < axis.size(); ++i)
			if (glm::distance(axis[i].position, slip.middle) < 22.0)
				within.push_back(i);
		if (within.empty() || within.front() < beside || within.back() + beside >= axis.size())
			continue;
		std::vector<glm::dvec2> points;
		for (auto i{within.front() - beside}; i < within.front(); ++i)
			points.push_back(axis[i].position);
		for (auto i{within.back() + 1}; i <= within.back() + beside; ++i)
			points.push_back(axis[i].position);
		glm::dvec2 middle{0.0};
		for (auto const &point : points)
			middle += point / static_cast<double>(points.size());
		auto way{glm::normalize(points.back() - points.front())};
		auto leaning{0.0};
		auto spread{0.0};
		for (auto const &point : points)
		{
			auto const along{glm::dot(point - middle, way)};
			leaning += along * cross(way, point - middle);
			spread += along * along;
		}
		way = glm::normalize(way + left_of(way) * (leaning / spread));
		if (std::ranges::any_of(points, [&middle, &way](glm::dvec2 const &Point) { return std::abs(cross(way, Point - middle)) > 0.35; }))
			continue;
		for (auto i{within.front()}; i <= within.back(); ++i)
			axis[i].position = middle + way * glm::dot(axis[i].position - middle, way);
	}
}

// where turnouts lie along the track, the ones refused once with the tangents of the curves beside them kept off too
std::vector<std::pair<double, double>> layer::under_turnouts(int const Track, bool const Forced) const
{
	std::vector<std::pair<double, double>> result;
	for (auto const &turnout : m_turnouts)
	{
		if (turnout.main != Track || m_tracks[turnout.branch].dropped)
			continue;
		auto const forced{m_forced.contains({turnout.branch, turnout.branch_start ? 0 : 1})};
		if (Forced && false == forced)
			continue;
		auto const [from, to]{std::minmax({turnout.start, turnout.start + turnout.direction * turnout.length})};
		auto const more{forced ? 12.0 : 2.0};
		result.emplace_back(std::max(0.0, from - more), std::min(m_tracks[Track].length(), to + more));
	}
	return result;
}

// the plan of the longest track first: the others are set by it, as a photo lies off the ground by the same all over
void layer::make_plans()
{
	auto first{-1};
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
		if (false == m_tracks[i].dropped && (first < 0 || m_tracks[i].length() > m_tracks[first].length()))
			first = i;
	if (first < 0)
		return;
	auto &longest{m_tracks[first]};
	longest.settings.turnouts = under_turnouts(first, false);
	longest.settings.forced = under_turnouts(first, true);
	longest.plan = photo_plan::plan_of(longest.axis(), longest.settings);
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
	{
		auto &track{m_tracks[i]};
		if (track.dropped || i == first)
			continue;
		track.seen = track.axis();
		track.axis() = photo_plan::set_by(track.seen, longest.axis(), longest.plan);
		auto const length{track.length()};
		for (auto &turnout : m_turnouts)
		{
			if (turnout.main != i)
				continue;
			auto const nearest{std::ranges::min_element(track.seen, {}, [&turnout](photo_follow::point const &Point) { return std::abs(Point.along - turnout.start); }) - track.seen.begin()};
			auto const moved{track.axis()[nearest].position - track.seen[nearest].position};
			turnout.tip += moved;
			turnout.end += moved;
			if (m_tracks[turnout.branch].dropped)
				continue;
			auto const [from, to]{std::minmax({turnout.start, turnout.start + turnout.direction * turnout.length})};
			if (from < track.settings.start_tail)
				track.settings.start_tail = 1.0;
			if (to > length - track.settings.end_tail)
				track.settings.end_tail = 1.0;
		}
		track.settings.turnouts = under_turnouts(i, false);
		track.settings.forced = under_turnouts(i, true);
		track.plan = photo_plan::plan_of(track.axis(), track.settings);
	}
}

// the best turnout of each end of a branch; an end at a slip leaves that
void layer::choose_turnouts()
{
	for (auto const &turnout : m_turnouts)
	{
		if (m_tracks[turnout.main].dropped || m_tracks[turnout.branch].dropped || turnout.main == turnout.branch)
			continue;
		end_key const key{turnout.branch, turnout.branch_start ? 0 : 1};
		if (auto const known{m_at_end.find(key)}; known == m_at_end.end() || turnout.rms < known->second.rms)
			m_at_end[key] = turnout;
	}
	for (std::size_t k = 0; k < m_slips.size(); ++k)
		for (auto const track : {m_slips[k].before, m_slips[k].after})
			if (track >= 0 && m_tracks[track].axis().size() > 1)
			{
				end_key const key{track, end_at(track, m_slips[k])};
				m_slip_at[key] = k;
				m_at_end.erase(key);
			}
	m_all_ends = m_at_end;
}

void layer::back_to(std::size_t const Steps)
{
	while (m_model.undoable() > Steps)
		m_model.undo();
}

// by the norms, or with none of their limits broken more than they were
bool layer::executed(layout::command const &Command)
{
	return execute(Command, true).done || execute(Command, false).done;
}

// the line of its own running at the point about that way
layer::spot layer::locate(glm::dvec2 const &Point, glm::dvec2 const &Way) const
{
	spot result;
	for (auto const &[id, line] : m_model.state().lines())
	{
		// of the lines laid now alone: the ones there were stay as they are, changed by hand or not
		if (m_there.contains(id) || line.turnout != layout::turnout_id::none || false == line.solved.valid())
			continue;
		auto const at{line.solved.nearest(Point)};
		if (auto const off{glm::distance(line.solved.position(at), Point)}; off < result.off && std::abs(glm::dot(line.solved.tangent(at), Way)) > 0.99)
			result = {id, at, off};
	}
	return result;
}

int layer::end_at(int const Track, photo_auto::slip const &Slip) const
{
	auto const &axis{m_tracks[Track].axis()};
	return glm::distance(axis.front().position, Slip.middle) < glm::distance(axis.back().position, Slip.middle) ? 0 : 1;
}

// whether the slip just put crosses its track the way it does on the photo: the tracks crossing there go on from its nodes then
bool layer::slip_crosses(layout::outcome const &Outcome, photo_auto::slip const &Slip)
{
	auto const &made{*m_model.state().find(Outcome.turnouts.front())};
	auto const middle{0.5 * (place(made.cross_start) + place(made.cross_end))};
	if (std::abs(cross(glm::normalize(place(made.cross_end) - place(made.cross_start)), Slip.across)) > 0.03)
		return false;
	for (auto const node : {made.cross_start, made.cross_end})
	{
		auto const out{glm::normalize(place(node) - middle)};
		if (auto const track{glm::dot(out, Slip.across) < 0.0 ? Slip.before : Slip.after}; track >= 0 && m_tracks[track].axis().size() > 1)
			m_slip_tips[{track, end_at(track, Slip)}] = {node, {place(node), out}};
	}
	return true;
}

bool layer::put_slip(photo_auto::slip const &Slip, spot const &Spot, layout::turnout_type const &Type, bool const Strict, std::string &Why)
{
	auto const name{slip_name(Slip)};
	auto const direction{glm::dot(solved(Spot.line).tangent(Spot.at), Slip.way) > 0.0 ? 1 : -1};
	for (auto const moved : {0.0, 0.5, -0.5, 1.0, -1.0, 2.0, -2.0})
		for (auto const hand : {1, -1})
		{
			auto const outcome{execute(layout::insert_turnout{Spot.line, Spot.at - direction * Type.half + moved, name, hand, direction}, Strict)};
			if (outcome.done && slip_crosses(outcome, Slip))
			{
				Why.clear();
				return true;
			}
			if (outcome.done)
				m_model.undo();
			else if (moved == 0.0 && false == outcome.reasons.empty())
				Why = outcome.reasons.front();
		}
	return false;
}

// the slip laid on its main track, the two tracks crossing it leaving its nodes
void layer::put_slip(std::size_t const Slip)
{
	auto const [known, first]{m_slip_why.try_emplace(Slip)};
	if (false == first)
		return;
	auto &why{known->second};
	auto const &slip{m_slips[Slip]};
	auto const type{layout::turnout_type_of(slip_name(slip))};
	auto const at{locate(slip.middle, slip.way)};
	if (false == type.has_value())
		why = "no type of the catalogue";
	else if (at.line == layout::line_id::none || at.off > 0.7)
		why = "its track isn't laid there";
	else
	{
		why = "the tracks don't cross at the angle of its type";
		if (false == put_slip(slip, at, *type, true, why))
			put_slip(slip, at, *type, false, why);
	}
}

// the way of the track a turnout lies on, at its tip: the branch runs off it by up to ten degrees
glm::dvec2 layer::main_way(photo_auto::turnout const &Turnout) const
{
	auto const &axis{m_tracks[Turnout.main].axis()};
	auto const nearest{static_cast<std::size_t>(std::ranges::min_element(axis, {}, [&Turnout](photo_follow::point const &Point) { return glm::distance(Point.position, Turnout.tip); }) - axis.begin())};
	auto const from{nearest > 1 ? nearest - 2 : 0};
	auto const to{std::min(nearest + 2, axis.size() - 1)};
	return glm::normalize(axis[to].position - axis[from].position);
}

bool layer::on_straight(photo_auto::turnout const &Turnout) const
{
	auto const at{locate(Turnout.tip, main_way(Turnout))};
	if (at.line == layout::line_id::none || at.off > kOff)
		return false;
	auto const &line{solved(at.line)};
	auto const end{line.nearest(Turnout.end)};
	auto const straight = [&line](double const At) { return std::abs(line.curvature(At)) < 1e-5; };
	return straight(at.at) && straight(end) && straight(0.5 * (at.at + end));
}

// the line under the tip of the turnout. Its tip upon the end of a turnout laid already: from the first place free beyond that on. On the
// last metres of a line which ends there, the turnout itself on the next one: on that, from the joint on
layer::spot layer::under(photo_auto::turnout const &Turnout)
{
	auto const way{main_way(Turnout)};
	auto result{locate(Turnout.tip, way)};
	auto const missed = [&result] { return result.line == layout::line_id::none || result.off > kOff; };
	if (missed())
	{
		auto const ahead{glm::dot(way, Turnout.heading) < 0.0 ? -way : way};
		for (auto on = 1; on < 8; ++on)
		{
			auto next{locate(Turnout.tip + ahead * static_cast<double>(on), way)};
			if (next.line == layout::line_id::none || next.off > 0.8)
				continue;
			auto const length{solved(next.line).length};
			if (auto const end{next.at < length - next.at ? 0.0 : length}; std::abs(next.at - end) < 2.5)
			{
				next.at = end;
				result = next;
			}
			break;
		}
	}
	if (missed())
	{
		why(Turnout) = std::format("no track laid under it, the nearest {:.1f} m off", result.off);
		return {};
	}
	auto const &line{solved(result.line)};
	auto const tangent{line.tangent(result.at)};
	auto const ahead{glm::dot(tangent, Turnout.heading) > 0.0 ? 1.0 : -1.0};
	auto const room{ahead > 0.0 ? line.length - result.at : result.at};
	if (room >= 4.5)
		return result;
	auto next{locate(Turnout.tip + tangent * (ahead * (room + 8.0)), way)};
	if (next.line == layout::line_id::none || next.line == result.line || next.off >= 0.6)
		return result;
	auto const &beyond{solved(next.line)};
	auto const at_start{glm::distance(beyond.position(0.0), Turnout.tip) < glm::distance(beyond.position(beyond.length), Turnout.tip)};
	next.at = at_start ? 0.0 : beyond.length;
	return glm::distance(beyond.position(next.at), Turnout.tip) < 5.0 ? next : result;
}

// the points of the branch of the turnout as they lie beside the line, from the place of its tip on
layer::branch_seen layer::seen_beside(layout::solved_line const &Line, double const At, photo_auto::turnout const &Turnout) const
{
	branch_seen result;
	result.points.emplace_back(At, 0.0);
	result.sigmas.push_back(3.0);
	auto const &axis{m_tracks[Turnout.branch].axis()};
	for (std::size_t i = 0; i < axis.size(); ++i)
	{
		auto const &point{axis[Turnout.branch_start ? i : axis.size() - 1 - i]};
		auto const along{Line.nearest(point.position)};
		if (along <= 0.0 || along >= Line.length)
			continue;
		auto const aside{cross(Line.tangent(along), point.position - Line.position(along))};
		if (std::abs(aside) > 5.0 || std::abs(along - At) > 90.0)
			break;
		if (std::abs(aside) < 0.12 || point.led)
			continue;
		result.points.emplace_back(along, aside);
		result.sigmas.push_back(0.05);
		result.side += aside;
	}
	return result;
}

// the type of the catalogue the points of the branch follow best; Shape: the only one tried, where that is one of the types
layer::typed_fit layer::best_type(branch_seen const &Seen, int const Shape, int const Direction) const
{
	typed_fit result;
	if (Seen.points.size() < 3)
		return result;
	auto const told{std::ranges::find(kTypes, Shape, &common_type::shape) != kTypes.end()};
	auto score{std::numeric_limits<double>::max()};
	for (int k = 0; k < static_cast<int>(kTypes.size()); ++k)
	{
		if (told && kTypes[k].shape != Shape)
			continue;
		if (auto const tried{trace_station::fit_turnout({{0.0, 0.0}, {1.0, 0.0}}, {m_type_shapes[k]}, Seen.points, Seen.sigmas, 0)}; tried.valid && tried.direction == Direction && tried.rms + kTypes[k].penalty < score)
		{
			score = tried.rms + kTypes[k].penalty;
			result.type = k;
			result.fit = tried;
		}
	}
	return result;
}

// the turnout fitted again to its branch, on the line as it's laid
std::optional<layer::fitted> layer::fit(photo_auto::turnout const &Turnout)
{
	auto const at{under(Turnout)};
	if (at.line == layout::line_id::none)
		return std::nullopt;
	auto const &line{solved(at.line)};
	auto const direction{glm::dot(line.tangent(at.at), Turnout.heading) > 0.0 ? 1 : -1};
	auto const seen{seen_beside(line, at.at, Turnout)};
	auto const &[best, best_fit]{best_type(seen, Turnout.shape, direction)};
	if (best < 0 || best_fit.rms > kWorst)
	{
		// the one the photo told by its blades and frog, at the place it told, where the points of the branch as it's laid tell none
		if (auto const told{std::ranges::find(kTypes, Turnout.shape, &common_type::shape)}; Turnout.rms < kSeen && told != kTypes.end())
		{
			auto const end{line.nearest(Turnout.end)};
			if (auto const aside{cross(line.tangent(end), Turnout.end - line.position(end))}; std::abs(aside) >= 0.5)
				return fitted{at.line, at.at, static_cast<int>(told - kTypes.begin()), direction, aside};
		}
		why(Turnout) = "the branch follows no type of the catalogue";
		return std::nullopt;
	}
	auto start{best_fit.start};
	if (start < 0.0 && start > -5.0)
		start = 0.0;
	else if (start > line.length && start < line.length + 5.0)
		start = line.length;
	return fitted{at.line, start, best, direction, seen.side};
}

// the node the branch goes on from, when the turnout just laid leaves its line to the right side
std::optional<layer::tip> layer::inserted(layout::outcome const &Outcome, fitted const &Fit, layout::solved_line const &Before) const
{
	auto const &made{*m_model.state().find(Outcome.turnouts.front())};
	auto const end{place(made.diverging_end)};
	if (auto const abreast{Before.nearest(end)}; (cross(Before.tangent(abreast), end - Before.position(abreast)) > 0.0) != (Fit.side > 0.0))
		return std::nullopt;
	auto out{m_model.state().find(made.diverging_end)->heading};
	if (glm::dot(out, end - place(made.start)) < 0.0)
		out = -out;
	return tip{made.diverging_end, {end, out}};
}

// where it was told or up to 3 m beside, or moved off the end of the line it reaches over by some metres. The side: hand 1 is the side the
// cross product measures above 0 along the turnout, or the other, told by trying
std::optional<layer::tip> layer::insert(photo_auto::turnout const &Turnout, fitted const &Fit, bool const Strict)
{
	auto const line{solved(Fit.line)};
	auto const &type{m_types[Fit.type]};
	std::vector<double> places;
	for (auto const moved : {0.0, 0.5, -0.5, 1.0, -1.0, 2.0, -2.0, 3.0, -3.0})
		places.push_back(Fit.at + moved);
	auto const [from, to]{std::minmax({Fit.at, Fit.at + Fit.direction * (type.a + type.b)})};
	if (auto const over{std::max(0.0, to - line.length) - std::max(0.0, -from)}; over != 0.0 && std::abs(over) <= 8.0)
		places.push_back(Fit.at - over - (over > 0.0 ? 0.01 : -0.01));
	for (std::size_t i = 0; i < places.size(); ++i)
		for (auto const hand : {1, -1})
		{
			auto const outcome{execute(layout::insert_turnout{Fit.line, places[i], std::string{kTypes[Fit.type].name}, hand, Fit.direction}, Strict)};
			if (auto const made{outcome.done ? inserted(outcome, Fit, line) : std::nullopt}; made.has_value())
				return made;
			if (outcome.done)
				m_model.undo();
			else if (false == Strict && i == 8 && hand < 0)
				why(Turnout) = outcome.reasons.empty() ? "?" : outcome.reasons.front();
		}
	return std::nullopt;
}

// on a curve the speed the line was laid for may be too high with a turnout in it, whose curve begins at once: the line slower there then
std::optional<layer::tip> layer::insert_slower(photo_auto::turnout const &Turnout, fitted const &Fit)
{
	auto const as_laid{m_model.state().find(Fit.line)->category};
	for (auto const speed : {60.0, 40.0, 30.0, 20.0})
	{
		if (speed >= as_laid.vmax)
			continue;
		if (false == of_the_cant(why(Turnout)))
			return std::nullopt;
		auto slower{as_laid};
		slower.vmax = speed;
		if (false == execute(layout::set_line_class{Fit.line, slower}, false).done)
			continue;
		for (auto const strict : {true, false})
			if (auto const made{insert(Turnout, Fit, strict)}; made.has_value())
				return made;
		m_model.undo();
	}
	return std::nullopt;
}

std::optional<layer::tip> layer::insert(photo_auto::turnout const &Turnout, double const Moved)
{
	auto told{fit(Turnout)};
	if (false == told.has_value())
		return std::nullopt;
	told->at += Moved;
	std::vector<fitted> tries{*told};
	// where the one told doesn't go in: a shorter one of the same angle, its frog at the same place
	if (told->type == kLong300)
	{
		auto shorter{*told};
		shorter.type = kShort190;
		shorter.at += told->direction * (m_types[kLong300].a - m_types[kShort190].a);
		tries.push_back(shorter);
	}
	for (auto const &one : tries)
	{
		auto made{insert(Turnout, one, true)};
		if (false == made.has_value())
			made = insert(Turnout, one, false);
		if (false == made.has_value())
			made = insert_slower(Turnout, one);
		if (made.has_value())
		{
			m_put.insert({Turnout.branch, Turnout.branch_start ? 0 : 1});
			return made;
		}
	}
	return std::nullopt;
}

void layer::join_ends(layout::outcome const &Laid, ends const &Ends)
{
	for (std::size_t k = 0; k < m_last_nodes.size() && k < Laid.nodes.size(); ++k)
		m_last_nodes[k] = Laid.nodes[k];
	if (Ends.first.has_value())
		executed(layout::join_ends{Ends.first->node, Laid.nodes.front()});
	if (Ends.second.has_value())
		executed(layout::join_ends{Ends.second->node, Laid.nodes[1]});
}

// the norms don't let it: as it was built, where it's free at both ends
bool layer::lay_as_built(layout::create_line const &Line)
{
	layout::take_over::taken taken;
	taken.start = Line.start;
	taken.end = Line.end;
	taken.shape.vertices = Line.vertices;
	taken.category = Line.category;
	return execute(layout::take_over{{taken}}, false).done;
}

// the way a straight laid beside the one between the two points runs, where the two are as good as parallel
std::optional<glm::dvec2> layer::way_beside(glm::dvec2 const &From, glm::dvec2 const &To) const
{
	auto const middle{0.5 * (From + To)};
	auto const way{glm::normalize(To - From)};
	std::optional<glm::dvec2> result;
	auto nearest{kBeside};
	for (auto const &[id, line] : m_model.state().lines())
	{
		if (line.turnout != layout::turnout_id::none || false == line.solved.valid())
			continue;
		auto const at{line.solved.nearest(middle)};
		auto const off{glm::distance(line.solved.position(at), middle)};
		auto const tangent{line.solved.tangent(at)};
		if (off >= nearest || line.solved.curvature(at) != 0.0 || std::abs(cross(tangent, way)) > kParallel)
			continue;
		nearest = off;
		result = glm::dot(tangent, way) > 0.0 ? tangent : -tangent;
	}
	return result;
}

// the way the straight from a corner to the next one runs
glm::dvec2 way_from(std::vector<glm::dvec2> const &Corners, std::size_t const Straight)
{
	return (Corners[Straight + 1] - Corners[Straight]) / std::max(glm::distance(Corners[Straight], Corners[Straight + 1]), 1e-9);
}

// how sharp the track turns at a corner: the flatter, the further it goes along the track for a straight turned there
double sharp_at(std::vector<glm::dvec2> const &Corners, std::size_t const Corner)
{
	return Corner == 0 || Corner + 1 == Corners.size() ? std::numeric_limits<double>::max() : std::abs(cross(way_from(Corners, Corner - 1), way_from(Corners, Corner)));
}

// a line through a point, and the way it runs
using straight_line = std::pair<glm::dvec2, glm::dvec2>;

// the draft along the straights given anew: its corners moved from where they were
void move_corners(photo_line::draft &Draft, std::vector<glm::dvec2> const &Corners, std::vector<glm::dvec2> const &Moved, std::vector<straight_line> const &Straights)
{
	auto const shift = [&Moved, &Corners](std::size_t const Corner) { return glm::distance(Moved[Corner], Corners[Corner]); };
	for (std::size_t k = 0; k < Draft.vertices.size(); ++k)
	{
		auto &vertex{Draft.vertices[k]};
		vertex.point = Moved[k + 1];
		// a flat curve turns by a good part more for next to nothing: it keeps to the length it had
		auto const before{std::asin(std::min(1.0, sharp_at(Corners, k + 1)))};
		auto const turn{std::asin(std::min(1.0, std::abs(cross(Straights[k].second, Straights[k + 1].second))))};
		if (auto const tangent{vertex.radius * std::tan(0.5 * before) - shift(k) - shift(k + 1) - shift(k + 2)}; turn > 1e-6 && turn != before && tangent > 0.0)
			vertex.radius = std::min(vertex.radius, tangent / std::tan(0.5 * turn));
		Draft.turns[k] = turn;
	}
	Draft.start = Moved.front();
	Draft.end = Moved.back();
}

// the straights running beside one laid before made parallel to it to the last digit: a turnout facing one on the other track is joined to it
// by a straight, and only then is there one. The ones at a turnout stay as that has them, and so do two curves touching each other
bool layer::set_parallel(photo_line::draft &Draft, ends const &Ends) const
{
	std::vector<glm::dvec2> corners{Draft.start};
	for (auto const &vertex : Draft.vertices)
		corners.push_back(vertex.point);
	corners.push_back(Draft.end);
	auto const straights{corners.size() - 1};
	// each turned about its flatter corner, that stays
	std::vector<straight_line> lines;
	auto any{false};
	for (std::size_t k = 0; k < straights; ++k)
	{
		auto const settled = [&Draft](std::size_t const Vertex) { return Vertex < Draft.settled.size() && Draft.settled[Vertex] != 0; };
		auto const held{(k == 0 && Ends.first.has_value()) || (k + 1 == straights && Ends.second.has_value()) || (k > 0 && settled(k - 1)) || settled(k)};
		auto const length{glm::distance(corners[k], corners[k + 1])};
		auto const way{held || length < 1.0 ? std::nullopt : way_beside(corners[k], corners[k + 1])};
		any = any || way.has_value();
		lines.emplace_back(corners[sharp_at(corners, k) < sharp_at(corners, k + 1) ? k : k + 1], way.value_or(way_from(corners, k)));
	}
	if (false == any)
		return false;
	auto moved{corners};
	if (false == Ends.first.has_value())
		moved.front() = lines.front().first + lines.front().second * glm::dot(corners.front() - lines.front().first, lines.front().second);
	if (false == Ends.second.has_value())
		moved.back() = lines.back().first + lines.back().second * glm::dot(corners.back() - lines.back().first, lines.back().second);
	for (std::size_t k = 1; k < straights; ++k)
	{
		auto const &[from, in]{lines[k - 1]};
		auto const &[to, out]{lines[k]};
		if (auto const sine{cross(in, out)}; std::abs(sine) > 1e-6)
			moved[k] = from + in * (cross(to - from, out) / sine);
	}
	for (std::size_t k = 0; k < corners.size(); ++k)
		if (glm::distance(moved[k], corners[k]) > kCornerMoved)
			return false;
	move_corners(Draft, corners, moved, lines);
	return true;
}

// one line along the plan, from a node of a turnout or free to a node or free
bool layer::lay_line(photo_plan::plan const &Plan, ends const &Ends, bool const Side)
{
	auto const entry_of = [](std::optional<tip> const &Tip) { return Tip.has_value() ? std::optional{Tip->entry} : std::nullopt; };
	auto const draft{photo_line::draft_of(Plan, entry_of(Ends.first), entry_of(Ends.second), m_under)};
	m_last_nodes = {layout::node_id::none, layout::node_id::none};
	if (draft.joined && Ends.first.has_value() && Ends.second.has_value())
		return join(Ends.first->node, Ends.second->node, false);
	auto parallel{draft};
	return (set_parallel(parallel, Ends) && lay_draft(parallel, Ends, Side)) || lay_draft(draft, Ends, Side);
}

bool layer::lay_draft(photo_line::draft const &Draft, ends const &Ends, bool const Side)
{
	layout::create_line measured;
	measured.category.track = Side ? norms::track_kind::side : norms::track_kind::main;
	auto const at_height = [this](glm::dvec2 const &Point) { return glm::dvec3{Point.x, m_height ? m_height(Point) : 0.0, Point.y}; };
	measured.start = at_height(Draft.start);
	measured.end = at_height(Draft.end);
	measured.vertices = Draft.vertices;
	auto round{measured};
	round.vertices = photo_line::rounded(Draft);
	auto const at_speed = [this, &Draft, &Ends](layout::create_line &Line, double const Speed, bool const Strict) {
		Line.category.vmax = Speed;
		photo_line::cant(Line.vertices, Draft.settled, Speed);
		// a side track isn't canted where a turnout lies in its curve: slower there
		if (Strict && Line.category.track == norms::track_kind::side && Speed > 30.0 && photo_line::canted_at(Line.vertices, Draft.turns, m_under))
			return false;
		auto const outcome{execute(Line, Strict)};
		if (outcome.done)
			join_ends(outcome, Ends);
		return outcome.done;
	};
	// the norms kept whole, at the highest speed they let: with round radii and transitions as well as with the ones measured
	for (auto const speed : {160.0, 140.0, 120.0, 100.0, 80.0, 60.0, 40.0, 30.0})
		if (false == (Side && speed > 100.0) && (at_speed(round, speed, true) || at_speed(measured, speed, true)))
			return true;
	for (auto const speed : {100.0, 80.0, 60.0, 40.0, 30.0})
		if (false == (Side && speed > 40.0) && at_speed(measured, speed, false))
			return true;
	return false == Ends.first.has_value() && false == Ends.second.has_value() && lay_as_built(measured);
}

bool layer::lay_plan(photo_plan::plan const &Plan, ends const &Ends, bool const Side)
{
	if (lay_line(Plan, Ends, Side))
		return true;
	if (false == Ends.first.has_value() && false == Ends.second.has_value())
		return false;
	return lay_line(Plan, {Ends.first, std::nullopt}, Side) || lay_line(Plan, {}, Side);
}

// how far the track lies off the points it was found by, over 0.2 m, times how long
double layer::astray(int const Track, std::set<layout::line_id> const &Before) const
{
	std::vector<layout::solved_line const *> made;
	for (auto const &[id, line] : m_model.state().lines())
		if (false == Before.contains(id) && line.solved.valid())
			made.push_back(&line.solved);
	auto const &axis{m_tracks[Track].axis()};
	auto const length{m_tracks[Track].length()};
	auto sum{0.0};
	for (std::size_t k = 0; k < axis.size(); k += 2)
	{
		auto const &point{axis[k]};
		if (point.led || point.along < 20.0 || point.along > length - 20.0)
			continue;
		auto off{3.0};
		for (auto const *line : made)
			off = std::min(off, glm::distance(line->position(line->nearest(point.position)), point.position));
		sum += std::max(0.0, off - 0.2) * (axis[std::min(k + 2, axis.size() - 1)].along - point.along);
	}
	return sum;
}

// how the straights of the plans of a track tried in turn are merged; the first one is the plan it has
constexpr std::array kMerged{0.0, 1e9, 0.15, 0.3};

// the track planned otherwise, the last time by the points as they were seen, not set by the longest track; none: no such plan
std::optional<photo_plan::plan> planned_otherwise(piece const &Track, std::size_t const Variant)
{
	auto const as_seen{Variant + 1 == kMerged.size()};
	if (as_seen && Track.seen.size() != Track.axis().size())
		return std::nullopt;
	auto settings{Track.settings};
	settings.merged = kMerged[Variant];
	auto plan{photo_plan::plan_of(as_seen ? Track.seen : Track.axis(), settings)};
	return plan.straights.empty() ? std::nullopt : std::optional{std::move(plan)};
}

// laid, then measured against the points it was found by: where it lies astray, planned otherwise, and the plan kept which does best
bool layer::lay_best(int const Track, ends const &Ends)
{
	auto const &track{m_tracks[Track]};
	auto const side{track.length() < kSide};
	auto const from_turnout{Ends.first.has_value() || Ends.second.has_value()};
	std::set<layout::line_id> before;
	for (auto const &[id, line] : m_model.state().lines())
		before.insert(id);
	// the diverging tracks of its turnouts are the first metres of it
	for (auto const &one : {Ends.first, Ends.second})
		if (one.has_value())
			before.erase(m_model.state().find(one->node)->ends.front().line);
	auto const steps{m_model.undoable()};
	auto const enough{0.015 * track.length()};
	auto best{std::numeric_limits<double>::max()};
	auto at{-1};
	std::vector plans{track.plan};
	for (std::size_t variant = 0; variant < kMerged.size(); ++variant)
	{
		if (best < enough)
			break;
		if (variant > 0)
		{
			auto plan{planned_otherwise(track, variant)};
			if (false == plan.has_value())
				continue;
			plans.push_back(std::move(*plan));
		}
		back_to(steps);
		if (false == lay_plan(plans.back(), Ends, side))
			continue;
		if (auto const off{astray(Track, before)}; off < best)
		{
			best = off;
			at = static_cast<int>(plans.size()) - 1;
		}
	}
	auto const &chosen{plans[std::max(0, at)]};
	auto const drawn_off{from_turnout && best > 0.25 * track.length()};
	// drawn far off its place by the turnout at an end of it: where it lies then, not joined to that
	if (drawn_off)
	{
		back_to(steps);
		if (lay_line(chosen, {}, side) && astray(Track, before) < 0.4 * best)
			return true;
	}
	if (at < 0)
		return false;
	if (drawn_off || at + 1 != static_cast<int>(plans.size()))
	{
		back_to(steps);
		return lay_plan(chosen, Ends, side);
	}
	return true;
}

std::optional<photo_auto::turnout> layer::turnout_at(int const Track, int const End) const
{
	auto const known{m_at_end.find({Track, End})};
	return known != m_at_end.end() ? std::optional{known->second} : std::nullopt;
}

// the tracks not laid yet whose turnouts and slips the track leaves
std::vector<int> layer::waits_for(int const Track) const
{
	std::vector<int> result;
	for (auto const end : {0, 1})
	{
		if (auto const known{m_at_end.find({Track, end})}; known != m_at_end.end() && false == m_tracks[known->second.main].laid)
			result.push_back(known->second.main);
		if (auto const known{m_slip_at.find({Track, end})}; known != m_slip_at.end() && false == m_tracks[m_slips[known->second].main].laid)
			result.push_back(m_slips[known->second].main);
	}
	return result;
}

bool layer::ready(int const Track) const
{
	return waits_for(Track).empty();
}

// the two lines connected by turnouts of the type, the second one where it was found on the other line
bool layer::connect(fitted const &First, fitted const &Last, layout::solved_line const &Onto, int const Type, bool const Strict)
{
	static constexpr std::array kMoved{0.0, 0.5, -0.5, 1.0, -1.0, 1.5, -1.5};
	return std::ranges::any_of(kMoved, [&](double const Moved) {
		auto const outcome{execute(layout::connect_tracks{First.line, First.at + Moved, First.direction, Last.line, std::string{kTypes[Type].name}}, Strict)};
		if (false == outcome.done)
			return false;
		if (glm::distance(place(m_model.state().find(outcome.turnouts.back())->start), Onto.position(Last.at)) <= 4.0)
			return true;
		m_model.undo();
		return false;
	});
}

bool layer::crossover(fitted const &First, fitted const &Last, layout::solved_line const &Onto)
{
	for (auto const strict : {true, false})
		for (auto const type : {First.type, Last.type})
			if (connect(First, Last, Onto, type, strict))
				return true;
	return false;
}

// a short track between two others, laid with its turnouts as one connection
bool layer::crossover(int const Track, photo_auto::turnout const &First, photo_auto::turnout const &Last)
{
	auto const first{fit(First)};
	auto const last{fit(Last)};
	if (false == first.has_value() || false == last.has_value())
		return false;
	if (false == crossover(*first, *last, layout::solved_line{solved(last->line)}))
		return false;
	m_put.insert({Track, 0});
	m_put.insert({Track, 1});
	return true;
}

// a short track between two turnouts is one straight: the second one moved along its track till it faces the first
void layer::face(photo_auto::turnout const &Last, ends &Ends, double const Length)
{
	if (false == Ends.first.has_value() || false == Ends.second.has_value() || Length >= kShort || std::abs(cross(Ends.first->entry.out, Ends.second->entry.out)) >= 0.004)
		return;
	auto way{main_way(Last)};
	if (auto const at{locate(Last.tip, way)}; at.line != layout::line_id::none)
		way = solved(at.line).tangent(at.at);
	auto const &second{Ends.second->entry};
	auto const sine{cross(second.out, way)};
	if (std::abs(sine) <= 0.02)
		return;
	auto const moved{cross(second.out, Ends.first->entry.position - second.position) / sine};
	if (std::abs(moved) >= 4.0 || std::abs(moved) <= 0.001)
		return;
	m_model.undo();
	m_put.erase({Last.branch, Last.branch_start ? 0 : 1});
	Ends.second = insert(Last, moved);
}

// where the turnouts leaving the track lie on it, each from its tip to its end
photo_line::stretches layer::turnouts_on(int const Track) const
{
	photo_line::stretches result;
	for (auto const &turnout : m_turnouts)
		if (turnout.main == Track && false == m_tracks[turnout.branch].dropped)
		{
			auto const way{main_way(turnout)};
			result.emplace_back(turnout.tip, turnout.tip + way * (glm::dot(way, turnout.heading) > 0.0 ? turnout.length : -turnout.length));
		}
	return result;
}

void layer::lay_track(int const Track)
{
	auto &track{m_tracks[Track]};
	track.laid = true;
	auto const first{turnout_at(Track, 0)};
	auto const last{turnout_at(Track, 1)};
	if (first.has_value() && last.has_value() && first->main != last->main && track.length() < 170.0 && crossover(Track, *first, *last))
		return;
	auto const slip_tip = [this, Track](int const End) {
		auto const known{m_slip_tips.find({Track, End})};
		return known != m_slip_tips.end() ? std::optional{known->second} : std::nullopt;
	};
	ends own{slip_tip(0), slip_tip(1)};
	auto const between_slips{own.first.has_value() && own.second.has_value()};
	if (first.has_value())
		own.first = insert(*first);
	if (last.has_value())
		own.second = insert(*last);
	if (first.has_value() && last.has_value())
		face(*last, own, track.length());
	if (first.has_value() && own.first.has_value())
		m_tips[{Track, 0}] = own.first->node;
	if (last.has_value() && own.second.has_value())
		m_tips[{Track, 1}] = own.second->node;
	m_under = turnouts_on(Track);
	if (between_slips && track.length() < 60.0 && execute(layout::join_ends{own.first->node, own.second->node}, false).done)
		return;
	track.dropped = track.plan.straights.empty() || false == lay_best(Track, own);
	if (false == track.dropped && false == between_slips)
		for (auto const end : {0, 1})
			m_free_ends[{Track, end}] = m_last_nodes[end];
}

bool layer::going_on()
{
	auto const wanted{std::ranges::count(m_tracks, false, &piece::dropped)};
	auto const done{std::ranges::count_if(m_tracks, [](piece const &Track) { return Track.laid && false == Track.dropped; })};
	m_stopped = m_stopped || (m_progress && false == m_progress(static_cast<double>(done) / static_cast<double>(std::max<std::ptrdiff_t>(1, wanted))));
	return false == m_stopped;
}

// the track leaves a turnout at that end which lies on a curve
bool layer::on_curve(int const Track, int const End) const
{
	auto const turnout{turnout_at(Track, End)};
	return turnout.has_value() && false == on_straight(*turnout);
}

// the tracks whose others lie there, one after another; Straights: only the ones whose turnouts go on straights
bool layer::lay_ready(bool const Straights)
{
	auto any{false};
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
	{
		if (m_tracks[i].dropped || m_tracks[i].laid || false == ready(i))
			continue;
		if (false == going_on())
			return false;
		for (auto const end : {0, 1})
			if (auto const known{m_slip_at.find({i, end})}; known != m_slip_at.end())
				put_slip(known->second);
		if (Straights && (on_curve(i, 0) || on_curve(i, 1)))
			continue;
		lay_track(i);
		any = true;
	}
	return any;
}

// tracks waiting for each other: the one most others wait for, the longest of these, is laid with its unready ends free, joined later
bool layer::free_one()
{
	std::vector<int> wanted(m_tracks.size());
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
		if (false == m_tracks[i].dropped && false == m_tracks[i].laid)
			for (auto const main : waits_for(i))
				++wanted[main];
	auto best{-1};
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
		if (false == m_tracks[i].dropped && false == m_tracks[i].laid && (best < 0 || std::pair{wanted[i], m_tracks[i].length()} > std::pair{wanted[best], m_tracks[best].length()}))
			best = i;
	if (best < 0)
		return false;
	for (auto const end : {0, 1})
	{
		end_key const key{best, end};
		if (auto const known{m_slip_at.find(key)}; known != m_slip_at.end() && false == m_tracks[m_slips[known->second].main].laid)
			m_slip_at.erase(known);
		if (auto const known{m_at_end.find(key)}; known != m_at_end.end() && false == m_tracks[known->second.main].laid)
		{
			m_later[key] = known->second;
			m_at_end.erase(known);
		}
	}
	return true;
}

// the ends left free for a while: their turnouts now, and the line on to them. The end of this very track, close by: nothing is led across
// the country
void layer::join_later()
{
	for (auto const &[key, turnout] : m_later)
	{
		auto const free{m_free_ends.find(key)};
		if (free == m_free_ends.end() || m_model.state().find(free->second) == nullptr)
			continue;
		auto const made{insert(turnout)};
		if (made.has_value())
			m_tips[key] = made->node;
		if (made.has_value() && glm::distance(place(free->second), made->entry.position) <= kLoose)
			executed(layout::join_ends{made->node, free->second});
	}
}

// the ends of the diverging tracks laid now which no line goes on from
std::vector<layout::node_id> layer::loose_tips() const
{
	std::vector<layout::node_id> result;
	for (auto const &[id, turnout] : m_model.state().turnouts())
		for (auto const node : {turnout.diverging_end, turnout.diverging2_end})
			if (auto const *end{m_model.state().find(node)}; end != nullptr && end->ends.size() == 1 && false == m_there.contains(end->ends.front().line))
				result.push_back(node);
	return result;
}

// the way the only line at the node runs on out of it
glm::dvec2 layer::way_out(layout::node_id const Free) const
{
	auto const &end{m_model.state().find(Free)->ends.front()};
	auto const &line{solved(end.line)};
	return end.end == layout::line_end::end ? line.tangent(line.length) : -line.tangent(0.0);
}

// a line laid between the two ends, slower than the line there where the norms ask for it: past a turnout the trains go no faster anyway
bool layer::join(layout::node_id const From, layout::node_id const To, bool const Strict)
{
	auto const vmax{m_model.state().find(m_model.state().find(From)->ends.front().line)->category.vmax};
	for (auto const speed : {vmax, 60.0, 40.0, 30.0})
		for (auto const transition : {-1.0, 0.0})
			if (speed <= vmax && execute(layout::join_ends{From, To, 0.0, transition, -1.0, speed}, Strict).done)
				return true;
	return false;
}

// the free ends of the lines laid now
std::vector<layout::node_id> layer::loose_ends() const
{
	std::vector<layout::node_id> result;
	for (auto const &[id, line] : m_model.state().lines())
	{
		if (m_there.contains(id) || line.turnout != layout::turnout_id::none)
			continue;
		for (auto const node : {line.start, line.end})
			if (m_model.state().find(node)->ends.size() == 1)
				result.push_back(node);
	}
	return result;
}

// the line with a free end nearest ahead of it, or beside it, hardly off the way it runs
std::optional<layer::loose> layer::loose_by(layout::node_id const Tip, double const Within) const
{
	auto const &state{m_model.state()};
	auto const out{way_out(Tip)};
	auto const from{place(Tip)};
	std::optional<loose> result;
	auto nearest{Within};
	for (auto const &[id, line] : state.lines())
	{
		if (line.start == Tip || line.end == Tip || m_there.contains(id) || line.turnout != layout::turnout_id::none || false == line.solved.valid())
			continue;
		auto const at{line.solved.nearest(from)};
		auto const to{line.solved.position(at) - from};
		auto const tangent{line.solved.tangent(at)};
		auto const along{glm::dot(to, out)};
		if (along < -1.0 || along >= nearest || std::abs(cross(out, to)) > 1.0 + 0.1 * std::max(0.0, along) || std::abs(glm::dot(tangent, out)) < 0.97)
			continue;
		auto const ahead{glm::dot(tangent, out) > 0.0 ? 1.0 : -1.0};
		loose const found{Tip, id, at, ahead, ahead > 0.0 ? line.start : line.end, ahead > 0.0 ? line.end : line.start};
		if (state.find(found.near_end)->ends.size() != 1)
			continue;
		nearest = along;
		result = found;
	}
	return result;
}

// the lines laid now run past one of the places further off than a track may move for being joined
bool layer::moved_aside(std::vector<glm::dvec2> const &Seen) const
{
	return std::ranges::any_of(Seen, [this](glm::dvec2 const &Point) {
		return std::ranges::none_of(m_model.state().lines(), [this, &Point](auto const &Entry) {
			auto const &line{Entry.second.solved};
			return false == m_there.contains(Entry.first) && line.valid() && glm::distance(line.position(line.nearest(Point)), Point) < kMovedAside;
		});
	});
}

// the line cut that far past the diverging track, or taken away whole, and the piece on to the rest of it laid anew
bool layer::join_loose(loose const &Loose, double const Reach, bool const Strict)
{
	auto const steps{m_model.undoable()};
	auto to{Loose.near_end};
	std::vector<glm::dvec2> seen; // where the piece laid anew ran
	if (Reach > 0.0)
	{
		auto const &line{solved(Loose.line)};
		for (auto const on : stepped(0.0, Reach, 5.0))
			if (auto const at{Loose.at + Loose.ahead * on}; at >= 0.0 && at <= line.length)
				seen.push_back(line.position(at));
		if (auto const cut{Loose.at + Loose.ahead * Reach}; cut < 5.0 || cut > solved(Loose.line).length - 5.0)
			to = Loose.far_end;
		else if (auto const made{execute(layout::split_line{Loose.line, cut}, Strict)}; made.done)
			to = made.nodes.front();
		else
			return false;
		auto const piece{m_model.state().find(Loose.near_end)->ends.front().line};
		if (false == execute(layout::delete_line{piece}, Strict).done || m_model.state().find(to) == nullptr)
		{
			back_to(steps);
			return false;
		}
	}
	if (join(Loose.tip, to, Strict) && false == moved_aside(seen))
		return true;
	back_to(steps);
	return false;
}

bool layer::join_loose(layout::node_id const Tip, double const Within)
{
	auto const found{loose_by(Tip, Within)};
	if (false == found.has_value())
		return false;
	for (auto const strict : {true, false})
		for (auto const reach : {0.0, 5.0, 10.0, 20.0, 35.0, 50.0, 80.0, 120.0})
			if (join_loose(*found, reach, strict))
				return true;
	return false;
}

// the tracks which couldn't be laid from a turnout by the norms whole, laid free: joined to it now by a piece laid anew
void layer::join_loose()
{
	// each may take many tries, Stop is asked before every one
	for (auto const tip : loose_tips())
		if (going_on())
			join_loose(tip, kLoose);
	// two tracks found which end where the other begins
	for (auto const end : loose_ends())
		if (auto const *node{m_model.state().find(end)}; node != nullptr && node->ends.size() == 1 && going_on())
			join_loose(end, kMeet);
}

// what is left of a track under its turnouts, a few metres of it joined to nothing
void layer::drop_scraps()
{
	std::vector<layout::line_id> scraps;
	auto const &state{m_model.state()};
	for (auto const &[id, line] : state.lines())
		if (false == m_there.contains(id) && line.turnout == layout::turnout_id::none && line.solved.length < kNothing && state.find(line.start)->ends.size() == 1 && state.find(line.end)->ends.size() == 1)
			scraps.push_back(id);
	for (auto const id : scraps)
		execute(layout::delete_line{id}, false);
}

// a turnout its track lies beside and can't be joined to: a train would run off it, so it's left to be laid by hand
void layer::drop_loose()
{
	for (auto const &[key, tip] : m_tips)
	{
		auto const *end{m_model.state().find(tip)};
		if (end == nullptr || end->ends.size() != 1 || false == loose_by(tip, kLoose).has_value())
			continue;
		if (auto const owner{m_model.state().find(end->ends.front().line)->turnout}; owner == layout::turnout_id::none || false == execute(layout::remove_turnout{owner}, false).done)
			continue;
		m_put.erase(key);
		m_why[key] = "its track can't be joined to it by the norms";
	}
}

bool layer::run()
{
	drop_short();
	drop_doubles();
	lead_on();
	straighten_slips();
	make_plans();
	choose_turnouts();
	// the turnouts on straights first, the ones on curves after them
	while (lay_ready(true))
	{
		// each round lays the tracks the last one made ready
	}
	while (false == m_stopped && (lay_ready(false) || free_one()))
	{
		// and so on, one waiting for others laid first where none is ready
	}
	if (m_stopped)
		return false;
	join_later();
	join_loose();
	if (m_stopped)
		return false;
	drop_scraps();
	drop_loose();
	return true;
}

report layer::told() const
{
	report result;
	result.stopped = m_stopped;
	result.tracks = m_tracks.size();
	result.laid = static_cast<std::size_t>(std::ranges::count_if(m_tracks, [](piece const &Track) { return Track.laid && false == Track.dropped; }));
	result.turnouts = m_all_ends.size();
	result.slips = m_slips.size();
	for (auto const &[key, turnout] : m_all_ends)
	{
		if (m_put.contains(key))
		{
			++result.turnouts_laid;
			continue;
		}
		auto const reason{m_why.find(key)};
		auto &left{result.left.emplace_back()};
		left.main = turnout.main;
		left.branch = turnout.branch;
		left.branch_start = turnout.branch_start;
		left.place = turnout.tip;
		if (reason != m_why.end())
			left.why = reason->second;
	}
	for (std::size_t k = 0; k < m_slips.size(); ++k)
	{
		auto const tried{m_slip_why.find(k)};
		if (tried != m_slip_why.end() && tried->second.empty())
		{
			++result.slips_laid;
			continue;
		}
		auto &left{result.left.emplace_back()};
		left.main = m_slips[k].main;
		left.place = m_slips[k].middle;
		left.why = tried != m_slip_why.end() ? tried->second : "the track crossing there isn't laid";
	}
	return result;
}

std::set<end_key> layer::refused_for_curves() const
{
	std::set<end_key> result;
	for (auto const &one : told().left)
		if (one.branch >= 0 && (tells(one.why, "curvature") || tells(one.why, "cant ")))
			result.emplace(one.branch, one.branch_start ? 0 : 1);
	return result;
}

} // namespace

std::vector<trace_station::turnout_shape> shapes()
{
	std::vector<trace_station::turnout_shape> result;
	for (auto const &one : kShapes)
		result.push_back(shape_of(one));
	return result;
}

result lay(layout::network const &Network, found const &Found, height const &Height, progress const &Progress)
{
	result best{Network, {}};
	std::set<end_key> forced;
	for (auto round = 0; round < kRounds; ++round)
	{
		progress const part = [&Progress, round](double const Done) { return false == static_cast<bool>(Progress) || Progress((round + Done) / kRounds); };
		layer one{Network, Found, forced, Height, part};
		if (false == one.run())
		{
			best.told.stopped = true;
			return best;
		}
		if (auto told{one.told()}; round == 0 || told.turnouts_laid + told.slips_laid > best.told.turnouts_laid + best.told.slips_laid)
			best = {one.network(), std::move(told)};
		auto const before{forced.size()};
		forced.merge(one.refused_for_curves());
		if (forced.size() == before)
			break;
	}
	return best;
}

} // namespace photo_lay
