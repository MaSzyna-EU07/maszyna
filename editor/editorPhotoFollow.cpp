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
#include <cmath>
#include <numbers>
#include <optional>
#include <ranges>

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
// degrees: a track caught again beyond what hid it runs no further off the azimuth it was looked for at
constexpr double kCaughtTurn{2.5};
// m the axis is known within where the track alongside led it
constexpr double kLedSigma{0.25};
// the places at the first wagons of a train which tell how far their roofs lie off the track, and how many places in a row may show none
constexpr std::size_t kFirstWagons{4};
constexpr int kWagonsMissed{4};
// m a track may be led on with nothing seen to hide it: it has ended there, more likely. Further only under a train, its wagons seen at
// this share of the places at least
constexpr double kLedUnseen{60.0};
constexpr double kWagonsSeen{0.6};
// m not seen from which on it's caught again by its sleepers too, not by a pair of lines alone
constexpr double kCaughtBySleepers{25.0};
constexpr double kSeenToEdge{25.0};
// m along the run from which on a place it passed before is told as such
constexpr double kLoop{100.0};
// the points which tell how the track bends; before there are as many it may turn off the way led to by so many times more
constexpr std::size_t kTellBend{8};
constexpr double kUntold{1.8};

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
	auto const curved{run.size() >= 5 && run.front().x - run.back().x >= 20.0};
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
		for (auto const spacing : {4.1, 5.6})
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

// the middle of the body of a wagon seen from above, m to the right of the point across the way, within Reach of Usual: two edges along
// the way as far apart as the bodies of wagons and containers are wide, both clear
std::optional<double> wagon_middle(photo_snap::raster const &Photo, glm::dvec2 const &At, glm::dvec2 const &Way, double const Usual, double const Reach)
{
	constexpr double across{0.05};
	constexpr double least{9.0}; // grey levels over the 20 cm of an edge
	auto const profile{photo_snap::profile(Photo, At, Way, 3.4, across, 4.0, 0.25)};
	auto const count{static_cast<int>(profile.size())};
	auto const half{count / 2};
	auto const edge_at = [&profile, count, half](double const Off) {
		auto const at{half + static_cast<int>(std::lround(Off / across))};
		if (at < 2 || at + 2 >= count || std::isnan(profile[at - 2]) || std::isnan(profile[at + 2]))
			return 0.0;
		return std::abs(profile[at + 2] - profile[at - 2]);
	};
	std::optional<double> best;
	auto clearest{least};
	auto const middles{stepped(Usual - Reach, Usual + Reach, across)};
	for (auto const wide : stepped(2.4, 3.2, 0.05))
		for (auto const middle : middles)
			if (auto const clear{std::min(edge_at(middle - 0.5 * wide), edge_at(middle + 0.5 * wide))}; clear > clearest)
			{
				clearest = clear;
				best = middle;
			}
	return best;
}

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

	// the axis caught again beyond what hid the track: seen there and once more a step on, on a line with it
	std::optional<photo_snap::result> caught(glm::dvec2 const &Guess, glm::dvec2 const &Way, double const Reach, double const Unseen) const
	{
		auto const axis{axis_near(photo, Guess, Way, options.rails, Reach, kCaughtTurn)};
		if (false == axis.has_value())
			return std::nullopt;
		auto const further{axis_near(photo, axis->point + axis->direction * options.step, axis->direction, options.rails, options.lateral, kCaughtTurn)};
		if (false == further.has_value() || (Unseen > kCaughtBySleepers && (false == axis->sleepers || false == further->sleepers)))
			return std::nullopt;
		return axis;
	}

	// further on at the same azimuth, till the track is caught again; false: the run ended
	bool straight_on(lead const &Leading)
	{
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
			if (auto const axis{caught(guess, way, std::min(1.5, options.lateral + 0.012 * ahead), ahead)}; axis.has_value())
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
	std::optional<bool> led_by(guide const &Guide)
	{
		std::vector<point> led;
		auto wagons{0};
		auto last{run.found.back()};
		auto const from{last.along};
		while (last.along - from < options.led)
		{
			auto const next{Guide(led)};
			if (false == next.has_value())
				return std::nullopt;
			auto const [own, way]{*next};
			auto const along{last.along + glm::distance(own, last.position)};
			// nothing it was led to counts till the track is seen again
			if (ends(own, way, along))
				return false;
			++run.looked;
			wagons += wagon_middle(photo(own, kPatch), own, way, 0.0, 1.3).has_value() ? 1 : 0;
			if (along - from > kLedUnseen && wagons < kWagonsSeen * static_cast<double>(led.size() + 1))
				return std::nullopt;
			// what drifts apart over a hundred metres is no more than a metre
			auto const reach{std::min(1.2, 0.4 + 0.004 * (along - from))};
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
		});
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
			auto const middle{wagon_middle(photo(there, kPatch), there, on, usual.value_or(0.0), usual.has_value() ? 0.45 : 1.1)};
			missed = middle.has_value() ? 0 : missed + 1;
			if (missed > kWagonsMissed)
				return std::nullopt;
			if (false == middle.has_value())
				return std::pair{there, on};
			if (aside.size() < kFirstWagons)
			{
				aside.push_back(*middle);
				return std::pair{there, on};
			}
			return std::pair{there + right * (*middle - *usual), on};
		});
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

std::vector<point> thinned(std::vector<point> const &Found, settings const &Settings)
{
	std::vector<point> kept;
	if (Found.size() < 2)
		return kept;
	// the bend at a point: the way turning between its neighbours two either side
	auto const bend_at = [&](std::size_t const Index) {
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
