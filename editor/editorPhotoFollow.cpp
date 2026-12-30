/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorPhotoFollow.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <ranges>
#include <utility>

#include "utilities/stepped.h"

namespace photo_follow
{

namespace
{

constexpr double pi{std::numbers::pi};
// the patch of the photo read around each point: the strip across the track and the parts of it either way along it, and the turn
constexpr double kPatch{9.0};
// the sharpest bend the track is led on with: 1/m
constexpr double kSharpest{1.0 / 140.0};
// a bend gentler than this is a straight for the thinning of the points: 1/m
constexpr double kStraight{1.0 / 3000.0};
// a bend sharper than this is a curve, which may go on where the track isn't seen, that far: 1/m, m
constexpr double kCurve{1.0 / 1000.0};
constexpr double kCurveUnseen{90.0};
// the bend of it is known within so much of itself
constexpr double kBendKnown{0.2};
// degrees: a track caught again beyond what hid it runs no further off the azimuth it was looked for at
constexpr double kCaughtTurn{2.5};
// m the axis is known within where the track alongside led it
constexpr double kLedSigma{0.25};
// the places at the first wagons of a train which tell how far their roofs lie off the track, and how many places in a row may show none
constexpr std::size_t kFirstWagons{4};
constexpr int kWagonsMissed{4};
// m a track may be led on with nothing seen to hide it: it has ended there, more likely. Further only under a train, its wagons seen at
// this share of the places at least (kWagonsStanding)
constexpr double kLedUnseen{60.0};
// told over so many places back, and their middles as far off the track there, m: what looks like one here and there lies anywhere
constexpr std::size_t kWagonPlaces{24};
constexpr double kWagonsAlike{0.5}; // the roof of a container is seen further to the side than the frame of an empty wagon beside it
constexpr double kWagonsStanding{0.4};
// the places which tell how far off the bodies lie; and the share of it a train pulls the track led to itself by at each place, m at most,
// once it lies further off. The next body is looked for that near to the last ones
constexpr std::size_t kWagonsTold{10};
constexpr double kPulls{0.25};
constexpr double kPullsMost{0.15};
constexpr double kNextBody{0.8};
constexpr double kPulledFrom{0.2};
// grey levels over the edges of a body: of a flat wagon, empty, hardly any, which is enough where a track beside leads
constexpr double kEdges{9.0};
constexpr double kEdgesBeside{5.0};
// m off where it was led to the track is looked for at most; led by a track beside, nearer to it than half way at any rate
constexpr double kFarthest{1.2};
constexpr double kFarthestBeside{2.6};
// m not seen from which on it's caught again by its sleepers too, not by a pair of lines alone
constexpr double kCaughtBySleepers{25.0};
// and at that many places one after another, but for one
constexpr int kCaughtPlaces{6};
// or sooner than that, where the sleepers show here and there alone: at so many of the next places its rails, with sleepers or without
constexpr int kCaughtNear{3};
constexpr int kCaughtRails{2};
// a track overgrown or in concrete is caught by its rails alone: its sleepers seen at less than this share of the last so many places
constexpr std::size_t kBareBack{12};
constexpr double kBareShare{0.3};
constexpr double kSeenToEdge{25.0};
// m along the run from which on a place it passed before is told as such
constexpr double kLoop{100.0};
// the points which tell how the track bends; before there are as many it may turn off the way led to by so many times more
constexpr std::size_t kTellBend{8};
constexpr double kUntold{1.8};
// m back the bend is told over where the track went into a curve just now
constexpr double kIntoCurve{25.0};
// the bodies of vehicles: m from place to place along a row, m further on it's looked for past a gap; m aside and degrees from place to
// place, a body being the chord of the curve its track takes; grey levels over the edges from place to place; and a row back, m, which
// tells its way
constexpr double kRowStep{3.0};
constexpr double kRowGap{12.0};
constexpr double kRowReach{0.45};
constexpr double kRowTurn{6.0};
constexpr double kRowEdges{8.0};
constexpr double kRowBack{45.0};
constexpr double kRowNear{21.0};
constexpr double kRowTurnFar{4.0};
constexpr double kRowLongest{900.0};
// m: the sleepers of a track are no longer, seen a little wider
constexpr double kSleepersWide{2.75};
// grey levels all across a body, over a few decimetres along it, tell its end; ends no further apart than that, m, are of one gap
constexpr double kEndSeen{9.0};
constexpr double kOneGap{2.5};

double angle_of(glm::dvec2 const &Way)
{
	return std::atan2(Way.x, Way.y);
}

double wrapped(double Angle)
{
	while (Angle > pi)
		Angle -= 2.0 * pi;
	while (Angle < -pi)
		Angle += 2.0 * pi;
	return Angle;
}

double degrees_between(glm::dvec2 const &A, glm::dvec2 const &B)
{
	return std::abs(wrapped(angle_of(A) - angle_of(B))) * 180.0 / pi;
}

// how the track runs over the last metres found: a parabola along its way there, by the points, which tell the way far better than the
// way read at any one of them
struct lead
{
	glm::dvec2 origin{0.0}; // the last point found
	glm::dvec2 way{0.0, 1.0};
	double offset{0.0}; // of the parabola from the last point, to the right of the way
	double slope{0.0};
	double bend{0.0}; // 1/m, to the right

	glm::dvec2 right() const { return {way.y, -way.x}; }
	// the point Ahead metres on and the way there; the bend taken on over the first metres alone, then the azimuth kept
	std::pair<glm::dvec2, glm::dvec2> at(double const Ahead) const
	{
		constexpr double bending{30.0};
		auto const curved{std::min(Ahead, bending)};
		auto const slope_there{slope + bend * curved};
		auto const across{offset + slope * curved + 0.5 * bend * curved * curved + slope_there * (Ahead - curved)};
		return {origin + way * Ahead + right() * across, glm::normalize(way + right() * slope_there)};
	}
	// the same with the bend kept all the way: on along the arc
	std::pair<glm::dvec2, glm::dvec2> along_arc(double const Ahead) const
	{
		auto const start{std::atan(slope)};
		auto const turned{start + bend * Ahead};
		auto const over{(std::sin(turned) - std::sin(start)) / bend};
		auto const across{offset + (std::cos(start) - std::cos(turned)) / bend};
		return {origin + way * over + right() * across, way * std::cos(turned) + right() * std::sin(turned)};
	}
};

// weighted least squares of y = c0 + c1 x (+ c2 x^2), x from the last point back
lead lead_of(std::vector<point> const &Found, double const Back)
{
	lead result;
	auto const &last{Found.back()};
	result.origin = last.position;
	result.way = last.direction;
	std::vector<glm::dvec2> run; // along (0 at the last, negative back), across
	for (auto it = Found.rbegin(); it != Found.rend() && last.along - it->along <= Back; ++it)
	{
		auto const from{it->position - result.origin};
		run.emplace_back(glm::dot(from, result.way), glm::dot(from, result.right()));
	}
	if (run.size() < 3 || run.front().x - run.back().x < 9.0)
		return result;
	// over a few metres back alone fewer points and a shorter run tell it too: a point every ten metres on a straight leaves no more
	auto const into_curve{Back <= kIntoCurve};
	auto const curved{run.size() >= (into_curve ? 4u : 5u) && run.front().x - run.back().x >= (into_curve ? 0.7 * Back : 20.0)};
	// the normal equations, x in tens of metres
	glm::dmat3 sums{0.0};
	glm::dvec3 values{0.0};
	for (auto const &p : run)
	{
		auto const x{p.x / 10.0};
		glm::dvec3 const powers{1.0, x, curved ? x * x : 0.0};
		sums += glm::outerProduct(powers, powers);
		values += powers * p.y;
	}
	if (false == curved)
		sums[2][2] = 1.0;
	if (std::abs(glm::determinant(sums)) < 1e-9)
		return result;
	auto const fit{glm::inverse(sums) * values};
	result.offset = fit.x;
	result.slope = fit.y / 10.0;
	result.bend = std::clamp(2.0 * fit.z / 100.0, -kSharpest, kSharpest);
	return result;
}

// the axis looked for near where the track is led to, at the way it runs there
std::optional<photo_snap::result> axis_near(photo_source const &Photo, glm::dvec2 const &At, glm::dvec2 const &Way, double const Rails, double const Reach, double const Turn)
{
	photo_snap::settings close;
	close.rails = Rails;
	close.reach = Reach;
	close.near_by = 0.5 * Reach;
	close.heading = Way;
	close.spread = Turn;
	// where it runs is known: what isn't clear there is told by the places further on
	close.quick = true;
	auto const axis{photo_snap::find_axis(Photo(At, kPatch), At, close)};
	if (axis.found && glm::distance(axis.point, At) <= Reach && degrees_between(axis.direction, Way) <= Turn)
		return axis;
	return std::nullopt;
}

point point_of(photo_snap::result const &Axis, point const &Before)
{
	point here;
	here.position = Axis.point;
	here.direction = Axis.direction;
	here.sigma = Axis.sigma;
	here.along = Before.along + glm::distance(Axis.point, Before.position);
	here.guard_rails = Axis.guard_rails;
	here.sleepers = Axis.sleepers;
	return here;
}

// a track alongside the one followed, which leads it where it can't be seen itself: under a train
struct neighbour
{
	std::vector<point> found;
	double spacing{0.0}; // m from it to the track followed, to the right of the way
};

// the track alongside the last point found, on either side: seen there and at two places further back, parallel, at one spacing
std::optional<neighbour> neighbour_of(photo_source const &Photo, std::vector<point> const &Found, settings const &Settings)
{
	std::optional<neighbour> best;
	auto const &last{Found.back()};
	for (auto const side : {-1.0, 1.0})
		for (auto const spacing : {4.1, 5.6, 7.2})
		{
			neighbour one;
			std::vector<double> spacings;
			for (auto const back : {50.0, 25.0, 0.0})
			{
				auto const from{std::ranges::find_if(Found, [&](point const &P) { return P.along >= last.along - back - 1e-6; })};
				glm::dvec2 const right{from->direction.y, -from->direction.x};
				auto const off{spacings.empty() ? spacing : std::abs(spacings.back())};
				auto const axis{axis_near(Photo, from->position + right * (side * off), from->direction, Settings.rails, spacings.empty() ? 0.9 : 0.4, 2.0)};
				if (false == axis.has_value())
					break;
				one.found.push_back(point_of(*axis, one.found.empty() ? point{axis->point} : one.found.back()));
				spacings.push_back(glm::dot(axis->point - from->position, right));
			}
			if (spacings.size() < 3 || (best.has_value() && std::abs(best->spacing) <= std::abs(spacings.back())))
				continue;
			one.spacing = -spacings.back();
			best = one;
		}
	return best;
}

std::optional<double> median_of(std::vector<double> Values)
{
	if (Values.empty())
		return std::nullopt;
	auto const middle{Values.begin() + static_cast<std::ptrdiff_t>(Values.size() / 2)};
	std::ranges::nth_element(Values, middle);
	return *middle;
}

struct wagon
{
	double middle{0.0};
	double clear{0.0}; // grey levels over the fainter one of its edges
};

// the middle of the body of a wagon seen from above, m to the right of the point across the way, within Reach of Usual: two edges along
// the way as far apart as the bodies of wagons and containers are wide, both by Least grey levels over 20 cm
std::optional<wagon> wagon_at(photo_snap::raster const &Photo, glm::dvec2 const &At, glm::dvec2 const &Way, double const Usual, double const Reach, double const Least = 9.0)
{
	constexpr double across{0.05};
	auto const profile{photo_snap::profile(Photo, At, Way, 3.4, across, 4.0, 0.25)};
	auto const count{static_cast<int>(profile.size())};
	auto const half{count / 2};
	auto const edge_at = [&profile, count, half](double const Off) {
		auto const at{half + static_cast<int>(std::lround(Off / across))};
		if (at < 2 || at + 2 >= count || std::isnan(profile[at - 2]) || std::isnan(profile[at + 2]))
			return 0.0;
		return std::abs(profile[at + 2] - profile[at - 2]);
	};
	std::optional<wagon> best;
	auto clearest{Least};
	auto const middles{stepped(Usual - Reach, Usual + Reach, across)};
	for (auto const wide : stepped(2.4, 3.2, 0.05))
		for (auto const middle : middles)
			if (auto const clear{std::min(edge_at(middle - 0.5 * wide), edge_at(middle + 0.5 * wide))}; clear > clearest)
			{
				clearest = clear;
				best = wagon{middle, clear};
			}
	return best;
}

// the wagons seen at the last places led to: those of a train lie off its track by as much, whatever its roofs are seen to the side by
struct rake
{
	std::vector<std::optional<wagon>> places;

	// the last places, and how far off the track the bodies there lie
	std::pair<std::size_t, std::optional<double>> last() const
	{
		auto const from{places.size() > kWagonPlaces ? places.size() - kWagonPlaces : 0};
		std::vector<double> middles;
		for (auto i = from; i < places.size(); ++i)
			if (places[i].has_value())
				middles.push_back(places[i]->middle);
		return {from, median_of(middles)};
	}
	// how much further to the right the bodies lie now than at the first places: what leads the track runs off it by that much
	double off() const
	{
		if (places.size() < 2 * kWagonsTold)
			return 0.0;
		auto const usual_of = [this](std::size_t const From) {
			std::vector<double> middles;
			for (auto i = From; i < From + kWagonsTold; ++i)
				if (places[i].has_value())
					middles.push_back(places[i]->middle);
			return median_of(middles);
		};
		auto const first{usual_of(0)};
		auto const now{usual_of(places.size() - kWagonsTold)};
		return first.has_value() && now.has_value() ? *now - *first : 0.0;
	}
	bool standing() const
	{
		auto const [from, usual]{last()};
		auto alike{0};
		for (auto i = from; i < places.size(); ++i)
			if (places[i].has_value() && std::abs(places[i]->middle - *usual) <= kWagonsAlike)
				++alike;
		return alike >= kWagonsStanding * static_cast<double>(places.size() - from);
	}
	// a body seen clearly at the last place, on a line with the others
	bool clear() const { return false == places.empty() && places.back().has_value() && places.back()->clear >= kEdges && std::abs(places.back()->middle - *last().second) <= kWagonsAlike; }
};

struct follower
{
	photo_source const &photo;
	settings const &options;
	stop_test const &stop;
	progress const &told;
	result run;

	// the run back on what it followed before, either way: a track closed in a loop, or a balloon at its end
	bool back_on_itself(glm::dvec2 const &Guess, glm::dvec2 const &Way, double const Along) const
	{
		return std::ranges::any_of(run.found, [&](point const &Before) {
			auto const from{Guess - Before.position};
			return Along - Before.along > kLoop && std::abs(glm::dot(from, Before.direction)) < options.probe && std::abs(from.x * Before.direction.y - from.y * Before.direction.x) < 1.0 &&
			       std::abs(glm::dot(Before.direction, Way)) > 0.98;
		});
	}

	// a step ends the run
	bool ends(glm::dvec2 const &Guess, glm::dvec2 const &Way, double const Along)
	{
		if (told && false == told(Along))
			run.ending = end::stopped;
		else if (Along > options.free && stop && stop(Guess, Way))
			run.ending = end::laid;
		else if (back_on_itself(Guess, Way, Along))
			run.ending = end::closed;
		else if (auto const seen{photo(Guess, 1.0)}; seen.values.empty())
			run.ending = end::edge;
		else
			return false;
		return true;
	}

	// the track followed shows its rails alone, hardly any sleepers
	bool bare() const
	{
		auto places{0};
		auto sleepers{0};
		for (auto const &one : run.found | std::views::reverse | std::views::filter([](point const &Point) { return false == Point.led; }) | std::views::take(kBareBack))
		{
			++places;
			sleepers += one.sleepers ? 1 : 0;
		}
		return sleepers < kBareShare * places;
	}

	// the axis caught again beyond what hid the track: seen there and once more a step on, on a line with it
	std::optional<photo_snap::result> caught(glm::dvec2 const &Guess, glm::dvec2 const &Way, double const Reach, double const Unseen) const
	{
		auto const axis{axis_near(photo, Guess, Way, options.rails, Reach, kCaughtTurn)};
		if (false == axis.has_value())
			return std::nullopt;
		// for some metres on: the beams of an empty flat wagon look like sleepers too, not for long
		auto const far_on{Unseen > kCaughtBySleepers};
		auto const places{far_on ? kCaughtPlaces : kCaughtNear};
		auto const by_rails{bare()};
		auto at{*axis};
		auto seen{0};
		for (int i = 0; i < places; ++i)
		{
			auto const guess{at.point + at.direction * options.step};
			auto const further{axis_near(photo, guess, at.direction, options.rails, options.lateral, kCaughtTurn)};
			if (i == 0 && false == far_on && further.has_value() && further->sleepers == axis->sleepers)
				return axis;
			auto const track{further.has_value() && (by_rails || false == far_on || (axis->sleepers && further->sleepers))};
			seen += track ? 1 : 0;
			at.point = track ? further->point : guess;
			at.direction = track ? further->direction : at.direction;
		}
		if (seen < (far_on ? kCaughtPlaces - 1 : kCaughtRails) || (false == far_on && false == by_rails && seen < kCaughtNear))
			return std::nullopt;
		return axis;
	}

	// further on at the same azimuth, till the track is caught again; false: the run ended
	bool straight_on(lead const &Leading)
	{
		// as the last metres alone tell it: a siding bends all at once, which the longer way back smooths out
		auto const recent{lead_of(run.found, kIntoCurve)};
		for (auto const ahead : stepped(2.0 * options.step, options.gap, options.probe))
		{
			auto const [guess, way]{Leading.at(ahead)};
			if (ends(guess, way, run.found.back().along + ahead))
			{
				// the photo ends long after the track wasn't seen any more
				if (run.ending == end::edge && ahead > kSeenToEdge)
					run.ending = end::lost;
				return false;
			}
			++run.looked;
			// the further from where it was seen last, the less it's known where it runs: never as far as the track alongside
			auto const reach{std::min(1.5, options.lateral + 0.012 * ahead)};
			auto axis{caught(guess, way, reach, ahead)};
			// or on along the curve it was seen last in
			for (auto const &one : {Leading, recent})
				if (false == axis.has_value() && std::abs(one.bend) > kCurve && ahead <= kCurveUnseen)
				{
					auto const [on_arc, there]{one.along_arc(ahead)};
					axis = caught(on_arc, there, std::min(1.5, reach + 0.5 * kBendKnown * std::abs(one.bend) * ahead * ahead), ahead);
				}
			if (axis.has_value())
			{
				run.found.push_back(point_of(*axis, run.found.back()));
				return true;
			}
		}
		run.ending = end::lost;
		return false;
	}

	// where the track runs a step on, by what's seen instead of it: its place and its way
	using guide = std::function<std::optional<std::pair<glm::dvec2, glm::dvec2>>(std::vector<point> const &Led)>;

	// along what leads the track where it's hidden; true: caught again, false: the run ended; nothing: it doesn't lead that far
	std::optional<bool> led_by(guide const &Guide, double const Edges, double const Farthest, bool const Pulled = false)
	{
		std::vector<point> led;
		rake train;
		auto pull{0.0};
		auto last{run.found.back()};
		auto const from{last.along};
		while (last.along - from < options.led)
		{
			auto const next{Guide(led)};
			if (false == next.has_value())
				return std::nullopt;
			auto const &[own_led, way]{*next};
			// two tracks draw apart or together, and the train on this one tells: it runs along the middle of the bodies
			if (auto const off{Pulled && train.standing() ? train.off() : 0.0}; std::abs(off) > kPulledFrom)
				pull += std::clamp(kPulls * off, -kPullsMost, kPullsMost);
			auto const own{own_led + glm::dvec2{way.y, -way.x} * pull};
			auto const along{last.along + glm::distance(own, last.position)};
			// nothing it was led to counts till the track is seen again
			if (ends(own, way, along))
				return false;
			++run.looked;
			auto const told{train.places.size() >= kWagonsTold && train.standing() ? train.last().second : std::nullopt};
			train.places.push_back(wagon_at(photo(own, kPatch), own, way, told.value_or(0.0), told.has_value() ? kNextBody : 1.3, Edges));
			if (along - from > kLedUnseen && false == train.standing())
				return std::nullopt;
			// what drifts apart over a hundred metres is no more than half a metre: two tracks at a platform draw together beyond it
			auto const reach{std::min(Farthest, 0.4 + 0.005 * (along - from))};
			if (auto const back{caught(own, way, reach, along - from)}; back.has_value())
			{
				// it lies off where it was led to by what the leading drifted on the way there: shared out over the points led
				auto const off{glm::dot(back->point - own, glm::dvec2{way.y, -way.x})};
				for (auto &one : led)
				{
					glm::dvec2 const side{one.direction.y, -one.direction.x};
					one.position += side * (off * (one.along - from) / (along - from));
				}
				run.found.insert(run.found.end(), led.begin(), led.end());
				run.found.push_back(point_of(*back, run.found.back()));
				return true;
			}
			point here;
			here.position = own;
			here.direction = way;
			here.sigma = kLedSigma;
			here.along = along;
			here.led = true;
			here.train = train.clear();
			led.push_back(here);
			last = here;
		}
		return std::nullopt;
	}

	// the track beside leads it, at the spacing the two had
	std::optional<bool> along_neighbour(neighbour Beside)
	{
		return led_by([this, &Beside](std::vector<point> const &) -> std::optional<std::pair<glm::dvec2, glm::dvec2>> {
			auto const leading{lead_of(Beside.found, options.back)};
			for (auto const ahead : stepped(options.step, 40.0, options.step))
			{
				auto const [there, on]{leading.at(ahead)};
				auto const near_by{ahead <= options.step};
				auto const axis{axis_near(photo, there, on, options.rails, near_by ? options.lateral : options.lateral + 0.012 * ahead, near_by ? options.turn : kCaughtTurn)};
				if (false == axis.has_value())
					continue;
				Beside.found.push_back(point_of(*axis, Beside.found.back()));
				return std::pair{axis->point + glm::dvec2{axis->direction.y, -axis->direction.x} * Beside.spacing, axis->direction};
			}
			return std::nullopt;
		}, kEdgesBeside, std::min(kFarthestBeside, 0.45 * std::abs(Beside.spacing)), true);
	}

	// the bodies of the wagons standing on it lead it. Their roofs lie off the track, seen from the side by the camera, by as much along
	// the whole train: by what they do at its first wagons
	std::optional<bool> along_wagons()
	{
		std::vector<double> aside;
		auto missed{0};
		return led_by([this, &aside, &missed](std::vector<point> const &Led) -> std::optional<std::pair<glm::dvec2, glm::dvec2>> {
			auto points{run.found};
			points.insert(points.end(), Led.begin(), Led.end());
			auto const [there, on]{lead_of(points, options.back).at(options.step)};
			glm::dvec2 const right{on.y, -on.x};
			auto const usual{median_of(aside)};
			auto const body{wagon_at(photo(there, kPatch), there, on, usual.value_or(0.0), usual.has_value() ? 0.45 : 1.1)};
			missed = body.has_value() ? 0 : missed + 1;
			if (missed > kWagonsMissed)
				return std::nullopt;
			if (false == body.has_value())
				return std::pair{there, on};
			if (aside.size() < kFirstWagons)
			{
				aside.push_back(body->middle);
				return std::pair{there, on};
			}
			return std::pair{there + right * (body->middle - *usual), on};
		}, kEdges, kFarthest);
	}
};

} // namespace

result follow(photo_source const &Photo, glm::dvec2 const &Start, glm::dvec2 const &Way, settings const &Settings, stop_test const &Stop, progress const &Progress)
{
	follower walk{Photo, Settings, Stop, Progress, {}};
	auto &run{walk.run};
	if (glm::length(Way) < 1e-9)
		return run;
	point first;
	first.position = Start;
	first.direction = glm::normalize(Way);
	first.sigma = 0.0;
	run.found.push_back(first);
	for (;;)
	{
		auto const leading{lead_of(run.found, Settings.back)};
		// where it ran as it was led to over the last metres, twice as far at once
		if (run.found.size() > 12 && std::abs(leading.bend) < kStraight && std::ranges::none_of(run.found | std::views::reverse | std::views::take(6), &point::led))
		{
			auto const [far_on, on]{leading.at(2.0 * Settings.step)};
			auto const there{run.found.back().along + 2.0 * Settings.step};
			if (false == (Stop && Stop(leading.at(Settings.step).first, on)) && false == walk.ends(far_on, on, there))
			{
				++run.looked;
				if (auto const axis{axis_near(Photo, far_on, on, Settings.rails, 0.6 * Settings.lateral, 0.5 * Settings.turn)}; axis.has_value())
				{
					run.found.push_back(point_of(*axis, run.found.back()));
					continue;
				}
			}
			else
				run.ending = end::lost;
		}
		auto const [guess, way]{leading.at(Settings.step)};
		if (walk.ends(guess, way, run.found.back().along + Settings.step))
			break;
		++run.looked;
		auto axis{axis_near(Photo, guess, way, Settings.rails, Settings.lateral, Settings.turn)};
		if (false == axis.has_value() && run.found.size() < kTellBend)
			axis = axis_near(Photo, guess, way, Settings.rails, kUntold * Settings.lateral, kUntold * Settings.turn);
		// into a sharp curve all at once, as a siding goes: told by the last points alone
		if (false == axis.has_value() && run.found.size() >= kTellBend)
		{
			auto const [into, there]{lead_of(run.found, kIntoCurve).at(Settings.step)};
			axis = axis_near(Photo, into, there, Settings.rails, Settings.lateral, kUntold * Settings.turn);
		}
		if (axis.has_value())
		{
			run.found.push_back(point_of(*axis, run.found.back()));
			continue;
		}
		// not seen there: at the same azimuth a little further on first, then along the track beside, then on at the azimuth as far as it goes
		if (auto const [there, on]{leading.at(2.0 * Settings.step)}; false == walk.ends(there, on, run.found.back().along + 2.0 * Settings.step))
			if (auto const axis{walk.caught(there, on, Settings.lateral + 0.1, 2.0 * Settings.step)}; axis.has_value())
			{
				run.found.push_back(point_of(*axis, run.found.back()));
				continue;
			}
		std::optional<bool> on_again;
		if (auto const beside{neighbour_of(Photo, run.found, Settings)}; beside.has_value())
			on_again = walk.along_neighbour(*beside);
		if (false == on_again.has_value())
			on_again = walk.along_wagons();
		if (false == on_again.has_value())
			on_again = walk.straight_on(leading);
		if (false == *on_again)
			break;
	}
	run.length = run.found.back().along;
	run.stopped = run.found.back().position;
	run.clicks = thinned(run.found, Settings);
	return run;
}

std::optional<body> body_near(photo_source const &Photo, glm::dvec2 const &At, glm::dvec2 const &Way, double const Reach, double const Turn, double const Least, double const Wide)
{
	constexpr double across{0.06};
	constexpr double half{1.5};
	constexpr double clear{16.0}; // grey levels: clearer than that isn't any surer
	constexpr double narrowest{2.4};
	constexpr double widest{3.3};
	auto const photo{Photo(At, 6.5)};
	if (photo.values.empty())
		return std::nullopt;
	auto const azimuth{angle_of(Way)};
	std::optional<body> best;
	auto highest{-1e9};
	for (auto const turn : stepped(-Turn, Turn + 1e-9, 2.0))
	{
		auto const angle{azimuth + turn * pi / 180.0};
		glm::dvec2 const way{std::sin(angle), std::cos(angle)};
		// each edge in three pieces along it: a line of a vehicle's length, not a speck
		std::array<std::vector<double>, 3> steps;
		auto const reach{Reach + 0.5 * widest + 0.4};
		for (std::size_t k = 0; k < steps.size(); ++k)
		{
			auto const strip{photo_snap::profile(photo, At + way * (2.0 * half * (static_cast<double>(k) - 1.0)), way, reach, across, half, 0.3)};
			auto &step{steps[k]};
			step.assign(strip.size(), 0.0);
			for (std::size_t i = 4; i + 4 < strip.size(); ++i)
				if (auto const over{(strip[i + 2] + strip[i + 3] + strip[i + 4] - strip[i - 2] - strip[i - 3] - strip[i - 4]) / 3.0}; false == std::isnan(over))
					step[i] = std::clamp(over, -30.0, 30.0);
		}
		auto const count{static_cast<int>(steps[0].size())};
		std::vector<double> edge(steps[0].size(), 0.0);
		for (int i = 0; i < count; ++i)
		{
			// the middle one of the three, the same way lighter or darker
			std::array of{steps[0][i], steps[1][i], steps[2][i]};
			std::ranges::sort(of);
			edge[i] = of[1] * of[0] > 0.0 || of[1] * of[2] > 0.0 ? of[1] : 0.0;
		}
		auto const middle{count / 2};
		for (auto wide = static_cast<int>(narrowest / across); wide <= static_cast<int>(widest / across); ++wide)
			for (int left = 0; left + wide < count; ++left)
			{
				auto const strength{std::min(std::abs(edge[left]), std::abs(edge[left + wide]))};
				auto const aside{(left + 0.5 * wide - middle) * across};
				if (strength < Least || std::abs(aside) > Reach)
					continue;
				auto const score{std::min(strength, clear) - 6.0 * std::abs(aside) / Reach - (Wide > 0.0 ? 20.0 * std::abs(wide * across - Wide) : 0.0) - 0.3 * std::abs(turn)};
				if (score <= highest)
					continue;
				highest = score;
				best = body{At + glm::dvec2{way.y, -way.x} * aside, way, wide * across, strength, edge[left] < 0.0 && edge[left + wide] > 0.0};
			}
	}
	return best;
}

namespace
{

// along the axis, where a line lies all across a body: the ends of the vehicles, m along
std::vector<double> ends_of(photo_source const &Photo, std::vector<point> const &Axis)
{
	constexpr double along{0.12};
	std::vector<double> found;
	std::array<std::vector<double>, 3> lanes;
	for (std::size_t i = 1; i < Axis.size(); ++i)
	{
		auto const &from{Axis[i - 1]};
		auto const run{Axis[i].along - from.along};
		auto const way{(Axis[i].position - from.position) / std::max(run, 1e-6)};
		glm::dvec2 const right{way.y, -way.x};
		auto const photo{Photo(from.position + way * (0.5 * run), 0.5 * run + 2.0)};
		for (auto const on : stepped_below(std::ceil(from.along / along) * along - from.along, run, along))
			for (std::size_t lane = 0; lane < lanes.size(); ++lane)
			{
				auto sum{0.0};
				for (auto const more : {-0.2, 0.0, 0.2})
				{
					float grey{0.0F};
					photo.sample(from.position + way * on + right * ((static_cast<double>(lane) - 1.0) * 0.85 + more), grey);
					sum += grey / 3.0;
				}
				lanes[lane].push_back(sum);
			}
	}
	for (std::size_t i = 3; i + 3 < lanes[0].size(); ++i)
	{
		auto least{1e9};
		auto most{-1e9};
		for (auto const &lane : lanes)
		{
			auto const over{(lane[i + 1] + lane[i + 2] + lane[i + 3] - lane[i - 1] - lane[i - 2] - lane[i - 3]) / 3.0};
			least = std::min(least, over);
			most = std::max(most, over);
		}
		if ((least > kEndSeen || most < -kEndSeen) && (found.empty() || static_cast<double>(i) * along - found.back() > kOneGap))
			found.push_back(static_cast<double>(i) * along);
	}
	return found;
}

} // namespace

row follow_row(photo_source const &Photo, body const &First, double const Rails)
{
	// the rails seen there, their sleepers under them: no vehicle
	auto const bare = [&Photo, Rails](body const &Body) {
		if (Body.wide > kSleepersWide)
			return false;
		auto const axis{axis_near(Photo, Body.point, Body.direction, Rails, 0.7, 5.0)};
		return axis.has_value() && axis->sleepers;
	};
	auto const run = [&Photo, &First, &bare](double const Side) {
		std::vector<double> wides;
		// how wide the last ones are, once some tell it: the front of the first one is narrower
		auto const usual = [&wides] { return wides.size() < 4 ? 0.0 : median_of({wides.end() - static_cast<std::ptrdiff_t>(std::min<std::size_t>(wides.size(), 15)), wides.end()}).value_or(0.0); };
		std::vector<point> found;
		point first;
		first.position = First.point;
		first.direction = First.direction * Side;
		first.sigma = kLedSigma;
		first.led = true;
		first.vehicle = true;
		first.edges = First.strength;
		first.wide = First.wide;
		first.darker = First.darker;
		found.push_back(first);
		for (auto caught = true; caught && found.back().along < kRowLongest;)
		{
			caught = false;
			for (auto const ahead : stepped(kRowStep, kRowGap, kRowStep))
			{
				if (caught)
					continue;
				auto const reach{kRowReach + 0.01 * ahead};
				auto const past_gap{ahead > 2.0 * kRowStep};
				std::optional<body> seen;
				// by the last vehicles; or by the last one alone, where a curve begins or ends
				for (auto const back : {kRowBack, kRowNear})
				{
					auto const [there, way]{lead_of(found, back).at(ahead)};
					seen = body_near(Photo, there, way, reach, past_gap ? kRowTurnFar : kRowTurn, kRowEdges, usual());
					if (seen.has_value() && bare(*seen))
						seen.reset();
					// past a gap a vehicle, not a speck: seen once more a step on
					if (seen.has_value() && past_gap && false == body_near(Photo, seen->point + seen->direction * kRowStep, seen->direction, kRowReach, kRowTurnFar, kRowEdges).has_value())
						seen.reset();
					if (seen.has_value())
						break;
				}
				if (false == seen.has_value())
					continue;
				auto here{first};
				here.position = seen->point;
				here.direction = seen->direction;
				here.along = found.back().along + glm::distance(here.position, found.back().position);
				here.vehicle = false == past_gap;
				here.edges = seen->strength;
				here.wide = seen->wide;
				here.darker = seen->darker;
				found.push_back(here);
				wides.push_back(seen->wide);
				caught = true;
			}
		}
		return found;
	};
	auto const ahead{run(1.0)};
	auto const back{run(-1.0)};
	row result;
	result.axis.assign(back.rbegin(), back.rend());
	auto const behind{back.back().along};
	for (auto &one : result.axis)
	{
		one.along = behind - one.along;
		one.direction = -one.direction;
	}
	for (std::size_t i = 1; i < ahead.size(); ++i)
	{
		result.axis.push_back(ahead[i]);
		result.axis.back().along += behind;
	}
	for (std::size_t i = 1; i < result.axis.size(); ++i)
		if (auto const step{result.axis[i].along - result.axis[i - 1].along}; step < 2.5 * kRowStep)
			result.bodies += step;
	result.ends = ends_of(Photo, result.axis);
	return result;
}

std::vector<point> thinned(std::vector<point> const &Found, settings const &Settings)
{
	std::vector<point> kept;
	if (Found.size() < 2)
		return kept;
	// the bend at a point: the way turning between its neighbours two either side
	auto const bend_at = [&Found](std::size_t const Index) {
		auto const before{Index >= 2 ? Index - 2 : 0};
		auto const after{std::min(Found.size() - 1, Index + 2)};
		auto const run{Found[after].along - Found[before].along};
		if (run < 1.0)
			return 0.0;
		return wrapped(angle_of(Found[after].direction) - angle_of(Found[before].direction)) / run;
	};
	auto last{Found.front().along};
	for (std::size_t i = 1; i + 1 < Found.size(); ++i)
	{
		auto const spacing{std::abs(bend_at(i)) > kStraight ? Settings.on_curves : Settings.on_straights};
		if (Found[i].along - last >= spacing - 1e-6)
		{
			kept.push_back(Found[i]);
			last = Found[i].along;
		}
	}
	// the last one always: where the run ended, a point too close to the one before taken back for it
	if (false == kept.empty() && Found.back().along - kept.back().along < 0.4 * Settings.on_curves)
		kept.pop_back();
	kept.push_back(Found.back());
	return kept;
}

} // namespace photo_follow
