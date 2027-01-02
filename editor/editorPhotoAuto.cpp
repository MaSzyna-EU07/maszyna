/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorPhotoAuto.hpp"
#include "utilities/stepped.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <functional>
#include <future>
#include <iterator>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <tuple>
#include <utility>

namespace photo_auto
{

namespace
{

constexpr double kCell{4.0};
constexpr double kWays{64.0};
// degrees: tracks no further apart than that run the same way
constexpr double kSameWay{5.0};
// m from a track found before a run going its way has run into it
constexpr double kInto{0.3};
// and m from its last point seen it lies at most
constexpr double kMetAtEnd{12.0};
// a track is this long at least, m: shorter is a speck of the photo; one that leaves no other, much longer. A trap siding is short
constexpr double kLeast{15.0};
constexpr double kLeastAlone{120.0};
// or that long where it was seen all the way, its every point
constexpr double kLeastSeen{60.0};
// a seed stands out this much at least
constexpr double kSeed{9.0};
// rails without sleepers seen under them, overgrown, covered by soil or laid in concrete: looked for once more every so many metres either
// way, at so many places each, standing out this much, m off and degrees off the line at most; of all of them at least so many
constexpr double kRailsStep{5.0};
constexpr int kRailsPlaces{8};
constexpr double kRailsSeen{4.0};
constexpr double kRailsOff{0.3};
constexpr double kRailsTurn{3.0};
constexpr int kRailsOn{11};
// and alike: about each of the two the photo is the same across it, the shadow and the shining head on the same sides, so that the edge of
// a road with the line painted along it, or the two walls of a gutter, are none. Correlated m either side of each, the middle one of the
// places at least so
constexpr double kAlikeAbout{0.35};
constexpr double kAlikeRails{0.9};
// a track no longer than that, m, whose two rails aren't even so alike lies on the roofs of a train or the slabs of a platform
constexpr double kAlikeLength{200.0};
constexpr double kAlikeLeast{0.6};
// a track the sleepers of which show at less than this share of its places is this long at least, m
constexpr double kBareShare{0.15};
constexpr double kLeastBare{80.0};
// alone as long as any other. It was seen, not led on, but for this share of its places; and no nearer to a track running along it than that, m
constexpr double kBareLed{0.25};
constexpr double kBareApart{3.8};
// m from where a branch runs into its track its points tell the turnout within
constexpr double kTells{75.0};
// m the branch may lie off the diverging track of the turnout fitted
constexpr double kFits{0.25};
// m off its track the branch is clear of the rails of it, about the frog; and the points beyond it which tell the turnout by themselves
constexpr double kClearOf{1.6};
constexpr std::size_t kClearPoints{5};
// a turnout longer than that, m, is one of a line for high speeds, rare: it has to fit this well, else the others are tried alone
constexpr double kLong{60.0};
constexpr double kLongFits{0.05};
// and one no longer than that is one of a station
constexpr double kShort{45.0};
// the share of a turnout which may lie past the end of its track, not seen any further
constexpr double kPastEnd{0.4};
// a branch not seen through the frog of its turnout: m on from its end, straight, the track it leaves is looked for, crossing it at no
// more than so many degrees; and m from there to the tip of the turnout, about
constexpr double kOnToTrack{70.0};
constexpr double kFrog{10.0};
constexpr double kToTip{15.0};
// m between the tips of two turnouts of a track leaving it the same way to one side, at least
constexpr double kTipsApart{10.0};
// m from the tip on the track shows the turnout
constexpr double kUnderVehicle{25.0};
// m along a track between the places a track leaving it is looked for beside it, and m off it
constexpr double kBeside{12.0};
constexpr double kOff{2.9};
// m along a track between the places the tracks beside it are looked for at, how far off to its side, and from one to the next
constexpr double kAround{30.0};
constexpr double kAroundFrom{2.0};
constexpr double kAroundTo{12.5};
constexpr double kAroundStep{1.75};
// m beyond an open end of a track the lines across its way tracks are looked for along lie at, how far to either side they go; and the
// degrees a track there may run off the way of the end
constexpr std::array kBeyondEnd{10.0, 35.0, 65.0, 100.0};
constexpr double kBeyondSide{30.0};
constexpr double kBeyondTurn{40.0};
// m before the tip of a turnout which tell the way straight on, from and to; m beyond the tip where the two tracks are compared with it,
// and how much nearer to it the branch has to be to be the track going on
constexpr double kBeforeFrom{5.0};
constexpr std::array kBeforeReaches{70.0, 50.0, 35.0, 25.0};
constexpr std::size_t kBeforePoints{4};
// m the points before a tip may lie off a straight, one sigma; and beyond it the one which goes on off that line at most, the other one at least
constexpr double kBeforeNoise{0.12};
constexpr double kPlainlyOn{0.8};
constexpr double kPlainlyOff{1.8};
// m about the tip of a turnout and on from it, beyond its frog, where the ways of the two tracks are told; and degrees the one which leaves it
// turns at least, 1:9 being more than six, and the one which goes straight on at most
constexpr double kTipAbout{12.0};
constexpr double kFrogFrom{24.0};
constexpr double kFrogTo{48.0};
constexpr double kTurnsOff{4.2};
constexpr double kKeepsOn{1.6};
constexpr double kBeyondFrom{30.0};
constexpr double kBeyondTo{50.0};
constexpr double kNearer{0.8};
// m: a branch shorter than that is a siding, whichever way it goes; and m off the track a branch begins at
constexpr double kGoesOn{60.0};
constexpr double kGoesOnShort{25.0}; // shorter than that it tells no way at all
constexpr double kApart{0.6};
// the points at the end of a track which tell the way it runs out; two ends of one track: no more metres apart ahead, metres beside each
// other and degrees one against the other, where they lie close and where the frog of a turnout lies between them
constexpr std::size_t kEndPoints{4};
constexpr double kNearEnds{12.0};
constexpr double kFarEnds{55.0};
// m the one may run on past where the other one ends: each was followed till it met the other
constexpr double kOverlap{6.0};
constexpr double kBesideNear{0.6};
constexpr double kBesideFar{0.4};
constexpr double kTurnNear{4.8};
constexpr double kTurnFar{1.0};
// or on along one arc, as far apart: the bends of the two and of the arc between them alike, 1/m, and the angles the arc makes with the
// line from the one end to the other, degrees. The way out and the bend are told by the last points, two stretches of that many
constexpr double kArcGap{130.0};
constexpr double kBendsAlike{1.0 / 450.0};
constexpr double kArcEven{2.0};
constexpr double kArcTurn{2.0};
constexpr double kArcSharpest{1.0 / 140.0};
// what such a join costs at least, more than one straight on
constexpr double kArcCost{10.0};
// m of a track at most, and the share of it seen at least, else it is none
constexpr double kUnseenLength{500.0};
constexpr double kSeenShare{0.5};
// of a longer one that share at least: led on beside another track all the way it's none
constexpr double kLongSeenShare{0.2};
// but for one seen all the way for so many metres: a train stands on the rest of it
constexpr double kSeenRun{60.0};
// m unseen across another track at least, for a track to be cut there; a slip hides less of it
// the pattern of the sleepers under a track, how many times the usual one: 140 and more under the running lines, about 9 on a field, 50
// and less on old overgrown sidings too
constexpr double kSleepersPlain{40.0};
constexpr std::size_t kSleepersSmooth{20};
constexpr double kFieldBeside{8.0};
constexpr double kStationWithin{80.0};
constexpr int kStationTracks{3};
constexpr double kBlind{40.0}; // m of a track with nothing seen of it
constexpr double kBlindEnds{12.0}; // m before or behind that stretch the branch may begin
constexpr double kBlindOff{4.0}; // m off it, the end of the branch leaving there
constexpr double kUnseenAcross{40.0};
// m from axis to axis two tracks lie apart at least; and m a track may run nearer than that to another one: into its turnout
constexpr double kLeastApart{3.2};
// the same of a track led on, which may lie some decimetres off its own place
constexpr double kLedApart{2.6};
constexpr double kBesideLong{45.0};
// m how far off another one all along it may differ, for a track to run beside it, not into it or across
constexpr double kBesideAlike{1.0};
// m: nearer than that it has run into it
constexpr double kMerged{0.6};
// the share of a gap lying so on another track from which on there's nothing else in it
constexpr double kAllMerged{0.8};
// m from another track, and degrees off its way, a track runs along it within, as one; m of it at least; and m of the rest of it on
// either side at least: less is none
constexpr double kAsOne{0.5};
constexpr double kAsOneWay{2.5};
constexpr double kAsOneLong{8.0};
constexpr double kAsOneRest{25.0};
// of the two the one is parted which bends to get there and away: m along it either side it's looked at over, and m more it lies off the
// line between the ends of that than the other one does; the shorter one where neither does
constexpr double kAsOneAbout{45.0};
constexpr double kAsOneBends{0.2};
// how alike the photo and the rails drawn have to be for the photo to tell a turnout, and how much more than with the one it was
constexpr double kBladesSeen{0.3};
// the same of a slip or a crossing, and of either half of it: half of one is a turnout; m from it a track across begins at most
constexpr double kSlipSeen{0.4};
constexpr double kSlipHalf{0.33};
constexpr double kSlipFar{60.0};
// no other turnout lies upon a slip: its middle within the slip, and that near one of its tracks
constexpr double kSlipAside{1.6};
// the places where tracks meet, looked at for a slip in any way it may lie: m from one to the next, m between the two tracks there at
// most, degrees the slip may be turned from the track, m along it's looked for either way; and how alike it has to be, found so freely
constexpr double kPlaceApart{9.0};
constexpr double kPlaceNear{1.0};
constexpr double kPlaceTurn{9.0};
constexpr double kPlaceReach{10.0};
constexpr double kFreeSeen{0.45};
constexpr double kBladesTell{0.03};
// half metres the blades are looked for at either way along the track; beyond nine metres only where the turnout leads to its branch, whose
// points tell it that far on, no further off them than that
constexpr int kBladesMoved{44};
constexpr double kBladesLead{50.0};
constexpr double kBladesOff{0.2};
// as alike as that it's clear; and m from the tip to about the middle of a turnout
constexpr double kBladesClear{0.33};
constexpr double kLongLength{36.0};
constexpr double kLongLess{0.04};
// m two turnouts of one track may lie one on the other, by what their places are told with; and how nearly as alike as the best place the
// best free one has to be
constexpr double kOnAnother{0.75};
// m out from the middle of a slip its tracks are looked for to, off the way of its end and points at least; and m of track, all in all, which
// may lie in the slip itself and be left out where the two are led through it
constexpr double kArmTo{46.0};
constexpr double kArmOff{1.0};
constexpr std::size_t kArmPoints{3};
constexpr double kSlipLeftOut{160.0};
constexpr double kBladesNearly{0.8};
constexpr double kBladesMiddle{16.0};
// and than with the rails of its track alone
constexpr double kBladesMore{0.05};
// how much less than with those there is no turnout where the branch wasn't seen to run into its track
constexpr double kBladesNone{0.08};
// vehicles standing beyond an open end: m on from it the first one is looked for within, m aside there and more for each m on, degrees off
// its way; grey levels over its edges; m of bodies one after another at least, m of a vehicle, and m without the end of one at most
constexpr double kVehiclesWithin{45.0};
constexpr double kVehiclesAside{1.0};
constexpr double kVehiclesSpread{0.02};
constexpr double kVehiclesTurn{7.5};
// degrees the way to a row of several may turn off the way of the end, and the row off that
constexpr double kRowsTurn{20.0};
// and degrees all of a vehicle alone lies off it at most
constexpr double kVehicleStrays{3.0};
constexpr double kVehiclesEdges{10.0};
constexpr double kVehiclesLeast{15.0};
constexpr double kVehicleShort{9.0};
constexpr double kVehicleLong{32.0};
constexpr double kRowMany{4.0};
constexpr double kVehiclesApart{15.0};
constexpr int kRowsFollowed{8};
// grey levels over the edges of a row at four places of five at least; m a place lies off the line between the ones about it, at three of
// five at most; and m a vehicle alone is wide at most, its middle: what's as wide as may be is something else
constexpr double kVehiclesClear{14.0};
constexpr double kVehiclesStray{0.17};
constexpr double kVehicleWide{3.15};
constexpr double kVehicleEnd{6.0}; // m from the first place its body is seen at to its end
// m a found track lies off the middle of vehicles at least, for them to stand on another one
constexpr double kVehiclesOff{2.2};
// and along most of them, m
constexpr double kVehiclesBeside{3.1};
// further than that from the end alone, m: up to there the tracks of a fan part
constexpr double kThroat{30.0};
// roofs lean aside alike so far about, m; told where the rails end no further before the first vehicle, m; and m they lean at most
constexpr double kLeanAbout{400.0};
constexpr double kLeanTold{15.0};
constexpr double kLeanMost{1.2};
// how many tell it at least, m one lies off the rest, counting half, and what it takes to be sure of a lean at all
constexpr int kLeansLeast{3};
constexpr double kLeanStrays{0.25};
constexpr double kLeanSure{0.5};
// turnouts changed at most
constexpr int kExchanges{200};
// m between two tracks a crossover is looked for at, and along them from place to place; m of its rails compared either side of its
// middle, half of it; and grey levels they are darker by
constexpr double kApartLeast{3.4};
constexpr double kApartMost{7.0};
constexpr double kPieceStep{1.5};
constexpr double kPieceHalf{2.5};
constexpr double kPieceSeen{8.0};
constexpr double kPalest{0.5}; // of what is asked of a piece between two tracks, where these are pale themselves
constexpr double kPalestCrossover{0.75};
constexpr double kOtherTurn{3.0}; // deg, a trap siding leans off the track it runs beside
// m from the middle of a crossover to its tips at most, and what its middle may lie elsewhere; grey levels its rails are darker by, on
// the average, at least
constexpr double kCrossoverHalf{62.0};
constexpr double kCrossoverMoved{8.0};
constexpr double kCrossoverSeen{10.0};

long long cell_of(glm::dvec2 const &Point, double const Size = kCell)
{
	auto const x{static_cast<long long>(std::floor(Point.x / Size))};
	auto const y{static_cast<long long>(std::floor(Point.y / Size))};
	return x * 4000037LL + y;
}

bool same_way(glm::dvec2 const &A, glm::dvec2 const &B, double const Degrees = kSameWay)
{
	return std::abs(A.x * B.y - A.y * B.x) < std::sin(glm::radians(Degrees));
}

glm::dvec2 left_of(glm::dvec2 const &Way)
{
	return {-Way.y, Way.x};
}

// from a point into the cell it lies in and into each one about that
std::array const kCellsAbout{glm::dvec2{-kCell, -kCell}, glm::dvec2{-kCell, 0.0}, glm::dvec2{-kCell, kCell}, glm::dvec2{0.0, -kCell}, glm::dvec2{0.0, 0.0},
                             glm::dvec2{0.0, kCell},     glm::dvec2{kCell, -kCell}, glm::dvec2{kCell, 0.0},  glm::dvec2{kCell, kCell}};

seed seed_of(photo_snap::result const &Axis)
{
	return {Axis.point, Axis.direction, Axis.strength};
}

} // namespace

std::pair<glm::dvec2, glm::dvec2> point_on(track const &Track, double const Along)
{
	auto const &axis{Track.axis};
	auto const next{std::ranges::upper_bound(axis, Along, {}, &photo_follow::point::along)};
	auto const i{std::clamp<std::ptrdiff_t>(next - axis.begin(), 1, static_cast<std::ptrdiff_t>(axis.size()) - 1)};
	auto const &a{axis[i - 1]};
	auto const &b{axis[i]};
	auto const run{b.along - a.along};
	auto const t{run > 1e-9 ? (Along - a.along) / run : 0.0};
	// between two points a cubic with their ways, beyond the ends straight on
	if (t <= 0.0)
		return {a.position + a.direction * (Along - a.along), a.direction};
	if (t >= 1.0)
		return {b.position + b.direction * (Along - b.along), b.direction};
	auto const s{1.0 - t};
	auto const c1{a.position + a.direction * (run / 3.0)};
	auto const c2{b.position - b.direction * (run / 3.0)};
	auto const at{s * s * s * a.position + 3.0 * s * s * t * c1 + 3.0 * s * t * t * c2 + t * t * t * b.position};
	auto const way{s * s * (c1 - a.position) + 2.0 * s * t * (c2 - c1) + t * t * (b.position - c2)};
	return {at, glm::length(way) > 1e-9 ? glm::normalize(way) : a.direction};
}

glm::dvec2 place_by(track const &Track, glm::dvec2 const &Point, double const Near, double const Within)
{
	auto best{Near};
	auto nearest{1e18};
	for (auto const along : stepped(Near - Within, Near + Within, 2.0))
		if (auto const off{glm::distance(point_on(Track, along).first, Point)}; off < nearest)
		{
			nearest = off;
			best = along;
		}
	for (int i = 0; i < 6; ++i)
	{
		auto const [at, way]{point_on(Track, best)};
		best += glm::dot(Point - at, way);
	}
	auto const [at, way]{point_on(Track, best)};
	return {best, glm::dot(Point - at, left_of(way))};
}

finder::finder(photo_follow::photo_source Photo, double const Rails) : m_photo{std::move(Photo)}, m_rails{Rails} {}

void finder::cover(int const Track)
{
	auto const &found{m_tracks[Track]};
	std::size_t next{0};
	for (auto const along : stepped(0.0, found.length(), 1.0))
	{
		auto const [at, way]{point_on(found, along)};
		while (next + 1 < found.axis.size() && found.axis[next].along < along)
			++next;
		auto &one{m_cells[cell_of(at)].emplace_back()};
		one.point = at;
		one.way = way;
		one.track = Track;
		one.led = found.axis[next].led;
		m_ways[cell_of(at, kWays)] = way;
	}
}

void finder::add(track const &Track)
{
	m_tracks.push_back(Track);
	cover(static_cast<int>(m_tracks.size()) - 1);
}

std::pair<int, glm::dvec2> finder::met_beyond(photo_follow::point const &End, glm::dvec2 const &Out, int const Itself) const
{
	for (auto const on : stepped_below(0.0, kOnToTrack, 1.0))
	{
		auto const at{End.position + Out * on};
		if (auto const track{covered(at, Out, 0.5, kFrog)}; track >= 0 && track != Itself)
			return {track, at};
	}
	return {-1, End.position};
}

int finder::covered(glm::dvec2 const &Point, glm::dvec2 const &Way, double const Distance, double const Turn) const
{
	auto best{Distance};
	auto result{-1};
	for (auto const &by : kCellsAbout)
	{
		auto const cell{m_cells.find(cell_of(Point + by))};
		if (cell == m_cells.end())
			continue;
		for (auto const &one : cell->second)
		{
			auto const from{Point - one.point};
			if (std::abs(glm::dot(from, one.way)) > 0.8 || false == same_way(one.way, Way, Turn))
				continue;
			if (auto const off{std::abs(glm::dot(from, left_of(one.way)))}; off < best)
			{
				best = off;
				result = one.track;
			}
		}
	}
	return result;
}

namespace
{

// how alike the photo is across the one rail and across the other one, dark in the middle both: 1 the same, -1 mirrored
double rails_alike(photo_snap::raster const &Photo, glm::dvec2 const &Point, glm::dvec2 const &Way, double const Rails)
{
	constexpr double across{0.05};
	constexpr double half{1.5};
	auto const profile{photo_snap::profile(Photo, Point, Way, half, across, 4.0, 0.25)};
	auto const count{static_cast<int>(profile.size())};
	constexpr auto about{static_cast<int>(kAlikeAbout / across + 0.5)};
	auto const at = [](double const Off) { return static_cast<int>(std::lround((Off + half) / across)); };
	auto best{-1.0};
	for (auto wide = -2; wide <= 5; ++wide)
		for (auto beside = -5; beside <= 5; ++beside)
		{
			auto const left{at(across * beside - 0.5 * (Rails + across * wide))};
			auto const right{at(across * beside + 0.5 * (Rails + across * wide))};
			if (left < about || right + about >= count)
				continue;
			auto one{0.0};
			auto other{0.0};
			for (auto k = -about; k <= about; ++k)
			{
				one += profile[left + k] / (2 * about + 1);
				other += profile[right + k] / (2 * about + 1);
			}
			if (false == (profile[left] < one && profile[right] < other))
				continue;
			auto both{0.0};
			auto ones{0.0};
			auto others{0.0};
			for (auto k = -about; k <= about; ++k)
			{
				both += (profile[left + k] - one) * (profile[right + k] - other);
				ones += (profile[left + k] - one) * (profile[left + k] - one);
				others += (profile[right + k] - other) * (profile[right + k] - other);
			}
			if (ones * others > 0.0)
				best = std::max(best, both / std::sqrt(ones * others));
		}
	return best;
}

} // namespace

bool finder::is_track(photo_snap::result const &Axis) const
{
	if (Axis.sleepers)
		return true;
	// beside a track found, nearer than another one lies: the edge of its ballast or of a platform
	if (covered(Axis.point, Axis.direction, kBareApart, kRailsTurn) >= 0)
		return false;
	std::vector<double> alikes;
	for (auto const side : {-1.0, 1.0})
	{
		auto at{Axis.point};
		auto way{Axis.direction * side};
		auto missed{0};
		for (int i = 0; i < kRailsPlaces; ++i)
		{
			if (missed > 1)
				break;
			at += way * kRailsStep;
			photo_snap::settings settings;
			settings.rails = m_rails;
			settings.reach = kRailsOff;
			settings.near_by = 0.5 * kRailsOff;
			settings.strength = kRailsSeen;
			settings.quick = true;
			settings.heading = way;
			settings.spread = kRailsTurn;
			auto const photo{m_photo(at, 9.0)};
			auto const axis{photo_snap::find_axis(photo, at, settings)};
			missed = axis.found ? 0 : missed + 1;
			if (false == axis.found)
				continue;
			alikes.push_back(rails_alike(photo, axis.point, axis.direction, m_rails));
			at = axis.point;
			way = axis.direction;
		}
	}
	if (static_cast<int>(alikes.size()) < kRailsOn)
		return false;
	auto const middle{alikes.begin() + static_cast<std::ptrdiff_t>(alikes.size() / 2)};
	std::ranges::nth_element(alikes, middle);
	return *middle >= kAlikeRails;
}

std::vector<seed> finder::seeds_along(glm::dvec2 const &A, glm::dvec2 const &B, double const Step) const
{
	std::vector<seed> result;
	auto const steps{std::max(1, static_cast<int>(std::ceil(glm::distance(A, B) / Step)))};
	for (int i = 0; i <= steps; ++i)
	{
		auto const at{glm::mix(A, B, static_cast<double>(i) / steps)};
		photo_snap::settings settings;
		settings.rails = m_rails;
		settings.reach = 0.6 * Step;
		settings.strength = kSeed;
		settings.quick = true;
		settings.spread = 13.0;
		for (auto const &by : {glm::dvec2{0.0}, glm::dvec2{kWays, 0.0}, glm::dvec2{-kWays, 0.0}, glm::dvec2{0.0, kWays}, glm::dvec2{0.0, -kWays}})
			if (auto const way{m_ways.find(cell_of(at + by, kWays))}; way != m_ways.end())
			{
				settings.heading = way->second;
				break;
			}
		if (settings.heading.has_value() && covered(at, *settings.heading, 1.2) >= 0)
			continue;
		auto const photo{m_photo(at, 9.0)};
		auto axis{photo_snap::find_axis(photo, at, settings)};
		// a siding may leave the others there: all round then
		if (false == axis.found && settings.heading.has_value())
		{
			settings.heading.reset();
			axis = photo_snap::find_axis(photo, at, settings);
		}
		if (false == axis.found || covered(axis.point, axis.direction, 1.0) >= 0)
			continue;
		if (std::ranges::none_of(result, [&axis](seed const &Other) { return glm::distance(Other.point, axis.point) < 1.5 * kCell && std::abs(glm::dot(Other.point - axis.point, left_of(axis.direction))) < 0.6; }) && is_track(axis))
			result.push_back(seed_of(axis));
	}
	return result;
}

std::optional<photo_snap::result> finder::new_axis(glm::dvec2 const &At, glm::dvec2 const &Way, double const Reach, double const Spread) const
{
	photo_snap::settings settings;
	settings.rails = m_rails;
	settings.reach = Reach;
	settings.strength = kSeed;
	settings.quick = true;
	settings.heading = Way;
	settings.spread = Spread;
	auto const axis{photo_snap::find_axis(m_photo(At, 9.0), At, settings)};
	return axis.found && covered(axis.point, axis.direction, 1.0, kFrog) < 0 ? std::optional{axis} : std::nullopt;
}

std::vector<seed> finder::seeds_beside(int const Track, double const From, double const To) const
{
	std::vector<seed> result;
	auto const &track{m_tracks[Track]};
	auto const look = [this, &result](glm::dvec2 const &At, glm::dvec2 const &Way, double const Turn) {
		auto const leaving{glm::normalize(Way + left_of(Way) * (Turn * std::tan(glm::radians(6.0))))};
		if (auto const axis{new_axis(At, leaving, 1.3, 4.0)}; axis.has_value() && false == same_way(axis->direction, Way, 1.5) && is_track(*axis))
			result.push_back(seed_of(*axis));
	};
	for (auto const along : stepped_below(From, std::min(To, track.length()), kBeside))
		for (auto const side : {-1.0, 1.0})
		{
			// off to the side by what a turnout leads to within some twenty metres, at its angle
			auto const [on, way]{point_on(track, along)};
			auto const at{on + left_of(way) * (side * kOff)};
			if (covered(at, way, 1.6, kFrog) >= 0)
				continue;
			look(at, way, -1.0);
			look(at, way, 1.0);
		}
	return result;
}

std::vector<seed> finder::seeds_around(int const Track, double const From, double const To) const
{
	std::vector<seed> result;
	auto const &track{m_tracks[Track]};
	auto const look = [this, &result](glm::dvec2 const &At, glm::dvec2 const &Way) {
		if (covered(At, Way, 0.7 * kAroundStep, 13.0) >= 0)
			return;
		if (auto const axis{new_axis(At, Way, 0.6 * kAroundStep, 13.0)}; axis.has_value() && is_track(*axis))
			result.push_back(seed_of(*axis));
	};
	for (auto const along : stepped_below(From, std::min(To, track.length()), kAround))
	{
		auto const [on, way]{point_on(track, along)};
		for (auto const side : {-1.0, 1.0})
			for (auto const off : stepped_below(kAroundFrom, kAroundTo, kAroundStep))
				look(on + left_of(way) * (side * off), way);
	}
	return result;
}

std::vector<seed> finder::seeds_beyond(int const Track) const
{
	std::vector<seed> result;
	auto const &track{m_tracks[Track]};
	auto const look = [this, &result](glm::dvec2 const &At, glm::dvec2 const &Out) {
		if (covered(At, Out, 0.7 * kAroundStep, kBeyondTurn) >= 0)
			return;
		if (auto const axis{new_axis(At, Out, 0.6 * kAroundStep, kBeyondTurn)}; axis.has_value() && axis->sleepers)
			result.push_back(seed_of(*axis));
	};
	for (auto const last : {false, true})
	{
		if ((last ? track.into : track.from) >= 0)
			continue;
		auto const &end{last ? track.axis.back() : track.axis.front()};
		auto const out{last ? end.direction : -end.direction};
		for (auto const on : kBeyondEnd)
			for (auto const off : stepped(-kBeyondSide, kBeyondSide, kAroundStep))
				look(end.position + out * on + left_of(out) * off, out);
	}
	return result;
}

namespace
{

// the points put one after another, told how far along they are and which way they run
std::vector<photo_follow::point> joined(std::vector<photo_follow::point> Points)
{
	for (std::size_t i = 0; i < Points.size(); ++i)
	{
		auto const &before{Points[i == 0 ? 0 : i - 1]};
		auto const &after{Points[std::min(i + 1, Points.size() - 1)]};
		if (auto const way{after.position - before.position}; glm::length(way) > 0.0)
			Points[i].direction = glm::normalize(way);
		Points[i].along = i == 0 ? 0.0 : before.along + glm::distance(before.position, Points[i].position);
	}
	return Points;
}

// points led on, unseen, every five metres from the one given to the place the track goes on at
std::vector<photo_follow::point> led_between(photo_follow::point Point, glm::dvec2 const &To)
{
	std::vector<photo_follow::point> result;
	auto const from{Point.position};
	auto const gap{glm::distance(from, To)};
	Point.led = true;
	for (auto const on : stepped_below(5.0, gap - 2.5, 5.0))
	{
		Point.position = glm::mix(from, To, on / gap);
		result.push_back(Point);
	}
	return result;
}

// how much darker the two rails of a track are than what's beside them: the fainter half of the fainter rail, the track running through
// the point that way or somewhat beside; and how far beside
std::pair<double, double> rails_at(photo_snap::raster const &Photo, glm::dvec2 const &Point, glm::dvec2 const &Way, double const Rails)
{
	constexpr double across{0.05};
	constexpr double half{1.6};
	std::array<std::vector<double>, 2> const strips{
	    photo_snap::profile(Photo, Point - Way * kPieceHalf, Way, half, across, kPieceHalf, 0.1), photo_snap::profile(Photo, Point + Way * kPieceHalf, Way, half, across, kPieceHalf, 0.1)};
	auto const value = [](std::vector<double> const &Strip, double const At) {
		auto const index{static_cast<std::ptrdiff_t>(std::lround((At + half) / across))};
		return index < 1 || index + 1 >= static_cast<std::ptrdiff_t>(Strip.size()) ? std::numeric_limits<double>::quiet_NaN() : (Strip[index - 1] + Strip[index] + Strip[index + 1]) / 3.0;
	};
	std::pair best{0.0, 0.0};
	for (auto i = -8; i <= 8; ++i)
	{
		auto const beside{across * i};
		auto faintest{1e9};
		for (auto const &strip : strips)
			for (auto const side : {-0.5, 0.5})
			{
				auto const at{beside + side * Rails};
				faintest = std::min(faintest, std::min(value(strip, at - 0.3), value(strip, at + 0.3)) - value(strip, at));
			}
		if (faintest > best.first)
			best = {faintest, beside};
	}
	return best;
}

} // namespace

std::pair<int, glm::dvec2> finder::beside_at(int const Track, glm::dvec2 const &On, glm::dvec2 const &Way, glm::dvec2 const &Beside) const
{
	for (auto const off : stepped_below(kApartLeast, kApartMost, 0.5))
	{
		auto const at{On + Beside * off};
		if (auto const found{covered(at, Way, 0.3, kOtherTurn)}; found >= 0 && found != Track)
			return {found, at};
	}
	return {-1, On};
}

double finder::plain_at(glm::dvec2 const &On, glm::dvec2 const &Beside, glm::dvec2 const &Way) const
{
	auto const seen{std::min(rails_at(m_photo(On, 10.0), On, Way, m_rails).first, rails_at(m_photo(Beside, 10.0), Beside, Way, m_rails).first)};
	return std::clamp(seen / (kPieceSeen * m_fainter), kPalest, 1.0);
}

std::vector<crossover> finder::crossovers_at(int const Track, double const Along, double const Hand, std::vector<double> const &Ratios) const
{
	std::vector<crossover> result;
	auto const [on, way]{point_on(m_tracks[Track], Along)};
	auto const beside_way{left_of(way) * Hand};
	auto const [to, other]{beside_at(Track, on, way, beside_way)};
	if (to < 0)
		return result;
	// of two running the same way the right one has the other to its left, and of two each to the right of the other one is enough
	if (Hand < 0.0 && (to < Track || glm::dot(point_on(m_tracks[to], place_near(to, other)).second, way) > 0.0))
		return result;
	auto const apart{std::abs(place_by(m_tracks[to], on, place_near(to, other), 30.0).y)};
	if (apart < kApartLeast || apart > kApartMost)
		return result;
	auto const middle{on + beside_way * (0.5 * apart)};
	auto const photo{m_photo(middle, 10.0)};
	if (photo.values.empty())
		return result;
	std::optional<double> plain;
	for (auto const ratio : Ratios)
		for (auto const side : {-1.0, 1.0})
		{
			auto const across{glm::normalize(way + left_of(way) * (side / ratio))};
			auto const [strength, beside]{rails_at(photo, middle, across, m_rails)};
			if (strength < kPalest * kPieceSeen * m_fainter)
				continue;
			// no more is asked of it than the fainter of the two tracks beside it shows
			if (false == plain.has_value())
				plain = plain_at(on, on + beside_way * apart, way);
			auto const at{middle + left_of(across) * beside};
			if (strength < *plain * kPieceSeen * m_fainter || covered(at, across, 1.2, kFrog) >= 0)
				continue;
			auto &one{result.emplace_back()};
			std::tie(one.from, one.to) = side * Hand > 0.0 ? std::pair{Track, to} : std::pair{to, Track};
			one.middle = at;
			one.way = across;
			one.strength = strength;
			one.plain = *plain;
		}
	return result;
}

std::vector<crossover> finder::crossovers(int const Track, double const From, double const To, std::vector<double> const &Ratios) const
{
	std::vector<crossover> result;
	for (auto const along : stepped_below(From, std::min(To, m_tracks[Track].length()), kPieceStep))
		for (auto const hand : {1.0, -1.0})
			std::ranges::copy(crossovers_at(Track, along, hand, Ratios), std::back_inserter(result));
	// each once, as the photo shows it best
	std::ranges::sort(result, std::ranges::greater{}, &crossover::strength);
	std::vector<crossover> once;
	for (auto const &one : result)
		if (std::ranges::none_of(once, [&one](crossover const &Other) { return glm::distance(Other.middle, one.middle) < 25.0; }))
			once.push_back(one);
	return once;
}

namespace
{

// how far aside the diverging track of the shape lies so far from its tip, straight on beyond its end
double aside_at(trace_station::turnout_shape const &Shape, double const Along)
{
	auto const &line{Shape.diverging};
	auto const second{std::clamp(std::ranges::upper_bound(line, Along, {}, &glm::dvec2::x), line.begin() + 1, line.end() - 1)};
	auto const first{second - 1};
	return std::max(0.0, first->y + (Along - first->x) * (second->y - first->y) / std::max(1e-6, second->x - first->x));
}

double grey_at(photo_snap::raster const &Photo, glm::dvec2 const &Point)
{
	float grey{0.0F};
	return Photo.sample(Point, grey) ? static_cast<double>(grey) : std::numeric_limits<double>::quiet_NaN();
}

// a crossover drawn with turnouts of one shape, between two tracks so far apart
struct drawn_crossover
{
	trace_station::turnout_shape const &shape;
	double apart{0.0};
	double half{0.0}; // m from its middle to its tips

	// how far from the track it leaves, so far from its middle on
	double off_main(double const On) const { return On < 0.0 ? aside_at(shape, half + On) : apart - aside_at(shape, half - On); }
};

// where a crossover lies: its middle along the track it leaves, the side it leaves to and the way it runs along that
struct crossover_place
{
	track const &main;
	double middle{0.0};
	double side{1.0};
	double forth{1.0};

	glm::dvec2 at(double const On, double const Off) const
	{
		auto const [foot, way]{point_on(main, middle + forth * On)};
		return foot + left_of(way) * (side * Off);
	}
};

// which turnouts the photo shows a crossover made of
struct crossover_judge
{
	crossover const &asked;
	photo_snap::raster const &photo;
	crossover_place place;
	double rails{1.5};
	double least{0.0}; // grey levels its rails have to be darker by
	std::optional<crossover> best;

	// how much darker its rails are than what's beside them, moved along the track and aside; nothing where too few places tell it
	std::optional<double> darker(drawn_crossover const &Drawn, double const Moved, double const Beside) const
	{
		auto sum{0.0};
		auto count{0};
		for (auto const on : stepped_below(-Drawn.half + 1.0, Drawn.half - 1.0, 0.5))
			for (auto const rail : {-0.5 * rails, 0.5 * rails})
			{
				auto const off{Drawn.off_main(on) + rail};
				// by the rails of the two tracks nothing tells the one from the other
				if (std::min({std::abs(off + 0.5 * rails), std::abs(off - 0.5 * rails), std::abs(off - Drawn.apart + 0.5 * rails), std::abs(off - Drawn.apart - 0.5 * rails)}) < 0.45)
					continue;
				auto const by{0.5 * (grey_at(photo, place.at(on + Moved, off + Beside - 0.28)) + grey_at(photo, place.at(on + Moved, off + Beside + 0.28))) - grey_at(photo, place.at(on + Moved, off + Beside))};
				if (std::isnan(by))
					continue;
				sum += std::clamp(by, -15.0, 25.0);
				++count;
			}
		return count < 40 ? std::nullopt : std::optional{sum / count};
	}

	// kept where the photo shows it better than the ones tried before
	void look(drawn_crossover const &Drawn, int const Shape, double const Moved, double const Beside)
	{
		auto const strength{darker(Drawn, Moved, Beside)};
		if (false == strength.has_value() || *strength < std::max(least, best.has_value() ? best->strength : 0.0))
			return;
		best = asked;
		best->strength = *strength;
		best->shape = Shape;
		best->axis.clear();
		for (auto const on : stepped(-Drawn.half, Drawn.half, 1.5))
			if (Drawn.off_main(on) > 1.0 && Drawn.off_main(on) < Drawn.apart - 1.0)
				best->axis.push_back(place.at(on + Moved, Drawn.off_main(on)));
	}
};

} // namespace

std::optional<crossover> finder::judged(crossover const &Crossover, std::vector<trace_station::turnout_shape> const &Shapes) const
{
	auto const &main{m_tracks[Crossover.from]};
	auto const middle{place_by(main, Crossover.middle, place_near(Crossover.from, Crossover.middle), 60.0)};
	auto const [abreast, way]{point_on(main, middle.x)};
	auto const apart{std::abs(place_by(m_tracks[Crossover.to], abreast, place_near(Crossover.to, abreast), 60.0).y)};
	auto const photo{m_photo(Crossover.middle, kCrossoverHalf)};
	if (photo.values.empty())
		return std::nullopt;
	crossover_judge judge{Crossover,
	                      photo,
	                      {main, middle.x, middle.y < 0.0 ? -1.0 : 1.0, glm::dot(way, Crossover.way) < 0.0 ? -1.0 : 1.0},
	                      m_rails,
	                      std::max(Crossover.plain, kPalestCrossover) * kCrossoverSeen * m_fainter,
	                      {}};
	for (std::size_t s = 0; s < Shapes.size(); ++s)
	{
		auto const &shape{Shapes[s]};
		if (shape.length > kLong || shape.diverging.size() < 2)
			continue;
		auto half{0.0};
		while (half < kCrossoverHalf && aside_at(shape, half) < 0.5 * apart)
			half += 0.05;
		if (half >= kCrossoverHalf - kCrossoverMoved)
			continue;
		for (auto const moved : stepped(-kCrossoverMoved, kCrossoverMoved, 0.25))
			for (auto const beside : {-0.1, 0.0, 0.1, 0.2})
				judge.look({shape, apart, half}, static_cast<int>(s), moved, beside);
	}
	return judge.best;
}

namespace
{

// the photo about a turnout, or a drawing of its rails: rows along the track it lies on, columns across it
struct sheet
{
	static constexpr int rows{52};
	static constexpr int columns{110};
	static constexpr double from{-8.0}; // m from the tip of the first row, and from row to row
	static constexpr double row{1.0};
	static constexpr double side{-1.6}; // m aside of the first column, the branch at its positive side, and from column to column
	static constexpr double column{0.06};
	std::vector<double> values = std::vector<double>(static_cast<std::size_t>(rows) * columns, 0.0);
	double *line(int const Row) { return values.data() + static_cast<std::ptrdiff_t>(Row) * columns; }
};

// what each row varies by about its own surroundings: the ballast and the shadows out of it, the rails left
void flatten(sheet &Sheet)
{
	constexpr int half{5};
	for (int r = 0; r < sheet::rows; ++r)
	{
		auto *line{Sheet.line(r)};
		std::vector<double> const was(line, line + sheet::columns);
		for (int c = 0; c < sheet::columns; ++c)
		{
			if (c < half || c + half >= sheet::columns)
			{
				line[c] = 0.0;
				continue;
			}
			line[c] = was[c] - std::reduce(was.begin() + c - half, was.begin() + c + half + 1) / (2 * half + 1);
		}
	}
}

// the four rails of the turnout, its tip so far on and all of it so far aside
sheet drawn(trace_station::turnout_shape const &Shape, double const Tip, double const Beside, double const Rails)
{
	constexpr double wide{0.07};
	sheet result;
	for (int r = 0; r < sheet::rows; ++r)
	{
		auto const on{sheet::from + r * sheet::row - Tip};
		auto const aside{on > 0.0 && Shape.diverging.size() > 1 ? aside_at(Shape, on) : 0.0};
		auto *line{result.line(r)};
		for (auto const rail : {-0.5 * Rails, 0.5 * Rails, aside - 0.5 * Rails, aside + 0.5 * Rails})
		{
			auto const middle{static_cast<int>(std::lround((rail + Beside - sheet::side) / sheet::column))};
			for (auto c = std::max(0, middle - 4); c <= std::min(sheet::columns - 1, middle + 4); ++c)
			{
				auto const off{(sheet::side + c * sheet::column - rail - Beside) / wide};
				line[c] = std::max(line[c], std::exp(-0.5 * off * off));
			}
		}
	}
	flatten(result);
	return result;
}

// how alike the two are, lighter or darker the same: 0 to 1
double alike(sheet const &One, sheet const &Other)
{
	auto const both{std::inner_product(One.values.begin(), One.values.end(), Other.values.begin(), 0.0)};
	auto const one{std::inner_product(One.values.begin(), One.values.end(), One.values.begin(), 0.0)};
	auto const other{std::inner_product(Other.values.begin(), Other.values.end(), Other.values.begin(), 0.0)};
	return one * other > 0.0 ? std::abs(both) / std::sqrt(one * other) : 0.0;
}

// the axis of the track through a turnout, evened out: point by point the rails of the branch lead it some centimetres to and fro there.
// Off the line through the origin the way given, to its left: c0 + c1 x + c2 x^2, x on along it
glm::dvec3 level_line(track const &Track, double const Start, int const Direction, glm::dvec2 const &Origin, glm::dvec2 const &Way)
{
	constexpr double before{20.0};
	constexpr double beyond{50.0};
	constexpr double strays{0.15}; // m off the line a point counts less from there on
	std::vector<glm::dvec2> points;
	for (auto const &point : Track.axis)
		if (auto const on{(point.along - Start) * Direction}; on > -before && on < beyond && false == point.led)
			points.emplace_back(glm::dot(point.position - Origin, Way), glm::dot(point.position - Origin, left_of(Way)));
	glm::dvec3 line{0.0};
	if (points.size() < 6)
		return line;
	for (int round = 0; round < 4; ++round)
	{
		// x in tens of metres
		glm::dmat3 sums{0.0};
		glm::dvec3 values{0.0};
		for (auto const &point : points)
		{
			auto const off{point.y - line.x - line.y * point.x - line.z * point.x * point.x};
			auto const weight{round == 0 ? 1.0 : 1.0 / (1.0 + off * off / (strays * strays))};
			glm::dvec3 const powers{1.0, point.x / 10.0, point.x * point.x / 100.0};
			sums += weight * glm::outerProduct(powers, powers);
			values += powers * (weight * point.y);
		}
		if (std::abs(glm::determinant(sums)) < 1e-9)
			return line;
		auto const fit{glm::inverse(sums) * values};
		line = {fit.x, fit.y / 10.0, fit.z / 100.0};
	}
	return line;
}

// the photo along the track of a turnout, from its place on
struct turnout_photo
{
	photo_snap::raster const &photo;
	turnout const &told;
	glm::dvec2 origin{0.0};
	glm::dvec2 onward{0.0, 1.0};
	glm::dvec3 level{0.0}; // the axis of the track, evened out

	// turned by so much about the middle of the turnout
	sheet turned(double const Turned) const
	{
		sheet seen;
		for (int r = 0; r < sheet::rows; ++r)
		{
			std::array<double, sheet::columns> sums{};
			for (auto const more : {-0.4, -0.1, 0.2, 0.5})
			{
				auto const on{told.direction * (sheet::from + r * sheet::row + more)};
				auto const foot{origin + onward * on + left_of(onward) * (level.x + level.y * on + level.z * on * on + Turned * (on - told.direction * kBladesMiddle))};
				auto const way{glm::normalize(onward + left_of(onward) * (level.y + 2.0 * level.z * on + Turned)) * static_cast<double>(told.direction)};
				for (int c = 0; c < sheet::columns; ++c)
					sums[c] += grey_at(photo, foot + left_of(way) * (told.side * (sheet::side + c * sheet::column)));
			}
			for (int c = 0; c < sheet::columns; ++c)
				seen.line(r)[c] = std::isnan(sums[c]) ? 0.0 : 0.25 * sums[c];
		}
		flatten(seen);
		return seen;
	}
};

// the points of the branch beside the track: a turnout of another radius begins up to some fifteen metres off, and still leads there
std::vector<glm::dvec2> leads_of(turnout const &Turnout, track const &Main, track const &Branch)
{
	std::vector<glm::dvec2> leads;
	for (auto const &point : Branch.axis)
	{
		if (point.led || glm::distance(point.position, Turnout.tip) > kBladesLead)
			continue;
		auto const place{place_by(Main, point.position, Turnout.start, kBladesLead)};
		if (glm::dvec2 const one{Turnout.direction * (place.x - Turnout.start), Turnout.side * Turnout.direction * place.y}; one.y > 0.3 && one.y < 4.5)
			leads.push_back(one);
	}
	return leads;
}

// the turnout, of the likely shapes and the places about the one told, which the photo is most like
struct blades_search
{
	turnout const &told;
	std::vector<trace_station::turnout_shape> const &shapes;
	std::vector<std::pair<double, double>> const &taken; // from and to along the track, by other turnouts
	std::vector<glm::dvec2> leads;
	double rails{1.5};
	int shape{-1};
	double moved{0.0};
	double best{0.0}; // how alike it is
	double now{0.0};  // and at most with the shape it was told as

	bool leads_there(trace_station::turnout_shape const &Shape, double const Moved) const
	{
		auto squares{0.0};
		auto count{0};
		for (auto const &one : leads)
			if (auto const on{one.x - Moved}; on < Shape.length)
			{
				auto const off{(on > 0.0 ? aside_at(Shape, on) : 0.0) - one.y};
				squares += off * off;
				++count;
			}
		return count < 2 || squares < kBladesOff * kBladesOff * count;
	}
	bool is_free(trace_station::turnout_shape const &Shape, double const Moved) const
	{
		auto const from{told.start + told.direction * Moved};
		auto const to{from + told.direction * Shape.length};
		return std::ranges::none_of(taken, [from, to](std::pair<double, double> const &Other) { return std::min(std::max(from, to), Other.second) - std::max(std::min(from, to), Other.first) > kOnAnother; });
	}
	void look_at(sheet const &Seen, int const Shape, double const Moved, double const Beside)
	{
		// the long ones are rare in stations: told by more than a hair
		auto const value{alike(Seen, drawn(shapes[Shape], Moved, Beside, rails)) - (shapes[Shape].length > kLongLength ? kLongLess : 0.0)};
		if (Shape == told.shape)
			now = std::max(now, value);
		if (value > best)
		{
			best = value;
			shape = Shape;
			moved = Moved;
		}
	}
	void look(sheet const &Seen, std::vector<int> const &Likely, std::vector<double> const &Besides)
	{
		for (auto const one : Likely)
			for (int m = -kBladesMoved; m <= kBladesMoved; ++m)
			{
				if (((m < -18 || m > 18) && false == leads_there(shapes[one], 0.5 * m)) || false == is_free(shapes[one], 0.5 * m))
					continue;
				for (auto const beside : Besides)
					look_at(Seen, one, 0.5 * m, beside);
			}
	}
};

// the turnout with another shape, begun elsewhere on its track: the end of its diverging track goes with it
turnout put_at(turnout Turnout, track const &Main, int const Shape, trace_station::turnout_shape const &Of, double const Start)
{
	Turnout.shape = Shape;
	Turnout.length = Of.length;
	Turnout.start = Start;
	Turnout.tip = point_on(Main, Start).first;
	auto const &diverging{Of.diverging};
	auto const aside{static_cast<double>(Turnout.direction * Turnout.side)};
	auto const along{glm::normalize(diverging.back() - diverging[diverging.size() - 2])};
	auto const [foot, way]{point_on(Main, Start + Turnout.direction * diverging.back().x)};
	Turnout.end = foot + left_of(way) * (aside * diverging.back().y);
	Turnout.heading = glm::normalize(way * (Turnout.direction * along.x) + left_of(way) * (aside * along.y));
	return Turnout;
}

} // namespace

turnout finder::by_blades(turnout const &Turnout, std::vector<trace_station::turnout_shape> const &Shapes, std::vector<int> const &Likely, std::vector<std::pair<double, double>> const &Taken) const
{
	auto const &main{m_tracks[Turnout.main]};
	auto const photo{m_photo(point_on(main, Turnout.start + Turnout.direction * 18.0).first, 32.0)};
	if (photo.values.empty())
		return Turnout;
	auto const [origin, onward]{point_on(main, Turnout.start)};
	turnout_photo const along{photo, Turnout, origin, onward, level_line(main, Turnout.start, Turnout.direction, origin, onward)};
	auto const seen{along.turned(0.0)};
	blades_search search{Turnout, Shapes, Taken, leads_of(Turnout, main, m_tracks[Turnout.branch]), m_rails, Turnout.shape};
	search.look(seen, Likely, {-0.18, -0.06, 0.06, 0.18});
	// nothing clear: in a ladder the axis was led from the rails of one turnout to those of the next, off and askew
	if (search.best < kBladesClear)
		for (auto const turned : {-0.018, -0.012, -0.006, 0.0, 0.006, 0.012, 0.018})
			search.look(along.turned(turned), Likely, {-0.6, -0.48, -0.36, -0.24, -0.12, 0.0, 0.12, 0.24, 0.36, 0.48, 0.6});
	// the rails of the track alone are as alike with any turnout: what tells one is what it's more alike than those
	auto plain{0.0};
	for (auto const beside : {-0.18, -0.06, 0.06, 0.18})
		plain = std::max(plain, alike(seen, drawn({}, 0.0, beside, m_rails)));
	auto result{Turnout};
	auto const &branch{m_tracks[Turnout.branch]};
	auto const best{search.best};
	result.alike = best;
	result.doubtful = (Turnout.branch_start ? branch.from : branch.into) < 0 && best + kBladesNone < plain;
	if (false == Taken.empty() && best < kBladesNearly * Turnout.alike)
		return result;
	// a shape which isn't among the likely ones stays where those are no more alike than the track alone
	if (Taken.empty() && (best < kBladesSeen || (search.now == 0.0 && best < plain + kBladesMore) || (search.shape != Turnout.shape && best < search.now + kBladesTell)))
		return result;
	return put_at(result, main, search.shape, Shapes[search.shape], Turnout.start + Turnout.direction * search.moved);
}

int finder::part_turnouts(std::vector<turnout> &Turnouts, std::vector<trace_station::turnout_shape> const &Shapes, std::vector<int> const &Likely) const
{
	auto const lies = [](turnout const &One) { return std::minmax({One.start, One.start + One.direction * One.length}); };
	// the surest first: what they lie on is taken for the ones less sure
	std::vector<std::size_t> order(Turnouts.size());
	std::iota(order.begin(), order.end(), std::size_t{0});
	std::ranges::sort(order, [&Turnouts](std::size_t const One, std::size_t const Other) { return Turnouts[One].alike > Turnouts[Other].alike; });
	auto moved{0};
	for (std::size_t i = 1; i < order.size(); ++i)
	{
		auto &one{Turnouts[order[i]]};
		auto const [from, to]{lies(one)};
		std::vector<std::pair<double, double>> taken;
		auto on_another{false};
		for (std::size_t j = 0; j < i; ++j)
			if (auto const &other{Turnouts[order[j]]}; other.main == one.main)
			{
				auto const [first, last]{lies(other)};
				taken.emplace_back(first, last);
				on_another = on_another || std::min(to, last) - std::max(from, first) > kOnAnother;
			}
		if (false == on_another)
			continue;
		if (auto const free{by_blades(one, Shapes, Likely, taken)}; free.start != one.start || free.shape != one.shape)
		{
			one = free;
			++moved;
		}
	}
	return moved;
}

namespace
{

constexpr int kSlipRows{31}; // a metre each, the middle one at the crossing
constexpr double kSlipColumn{0.06};
constexpr int kSlipColumns{110};
constexpr double kSlipSide{-3.3};
using slip_rows = std::vector<std::array<float, kSlipColumns>>;

void flatten(std::array<float, kSlipColumns> &Row)
{
	constexpr int half{5};
	auto const was{Row};
	for (int c = 0; c < kSlipColumns; ++c)
	{
		auto sum{0.0F};
		for (int k = -half; k <= half; ++k)
			sum += was[std::clamp(c + k, 0, kSlipColumns - 1)];
		Row[c] = was[c] - sum / (2 * half + 1);
	}
}

// a slip as it's looked for on a track: its middle so far to the left of the axis
struct slip_look
{
	slip_pattern pattern;
	int side{1};
	int curves{0};
	double beside{0.0};
};

int most_curves(slip_pattern const &Pattern)
{
	return Pattern.radius > 0.0 ? 2 : 0;
}

// a rail of it across a row, so far off its middle
void draw_rail(std::array<float, kSlipColumns> &Row, double const Beside, double const Off)
{
	for (int c = 0; c < kSlipColumns; ++c)
	{
		auto const off{(kSlipSide + c * kSlipColumn - Beside - Off) / 0.07};
		Row[c] = std::max(Row[c], static_cast<float>(std::exp(-0.5 * off * off)));
	}
}

// the rails of a slip but those of the track it lies on, which tell nothing: the crossing track and so many slip curves
slip_rows drawn_slip(slip_look const &Look, double const Rails)
{
	slip_rows rows(kSlipRows);
	auto const ratio{Look.pattern.ratio};
	auto const radius{Look.pattern.radius};
	auto const reach{radius * std::tan(0.5 * std::atan(1.0 / ratio))};
	for (int r = 0; r < kSlipRows; ++r)
	{
		auto const on{static_cast<double>(r - kSlipRows / 2)};
		std::vector axes{on / ratio};
		if (Look.curves > 0 && std::abs(on) <= reach)
			axes.push_back((on + reach) * (on + reach) / (2.0 * radius));
		if (Look.curves > 1 && std::abs(on) <= reach)
			axes.push_back(-(reach - on) * (reach - on) / (2.0 * radius));
		auto &row{rows[r]};
		row.fill(0.0F);
		for (auto const axis : axes)
			for (auto const rail : {-0.5 * Rails, 0.5 * Rails})
				draw_rail(row, Look.beside, Look.side * (axis + rail));
		flatten(row);
		for (int c = 0; c < kSlipColumns; ++c)
			if (auto const aside{std::abs(std::abs(kSlipSide + c * kSlipColumn - Look.beside) - 0.5 * Rails)}; aside < 0.22 || c < 6 || c + 6 >= kSlipColumns)
				row[c] = 0.0F;
	}
	return rows;
}

// how alike the rows from First on and the drawing are between two of its rows, the columns without anything drawn beside them left out
double alike(slip_rows const &Seen, std::size_t const First, slip_rows const &Drawn, int const From, int const To, double const Beside, double const Rails)
{
	auto both{0.0};
	auto seen{0.0};
	auto drawn{0.0};
	for (int r = From; r < To; ++r)
		for (int c = 6; c + 6 < kSlipColumns; ++c)
		{
			if (std::abs(std::abs(kSlipSide + c * kSlipColumn - Beside) - 0.5 * Rails) < 0.22)
				continue;
			auto const a{Seen[First + r][c]};
			auto const b{Drawn[r][c]};
			both += a * b;
			seen += a * a;
			drawn += b * b;
		}
	return seen * drawn > 0.0 ? std::abs(both) / std::sqrt(seen * drawn) : 0.0;
}

// how alike all of the drawing is to the rows from First on; nothing where that is less than Least, or where a half of it isn't alike
std::optional<double> slip_seen(slip_rows const &Seen, std::size_t const First, slip_rows const &Drawn, double const Beside, double const Rails, double const Least)
{
	auto const strength{alike(Seen, First, Drawn, 0, kSlipRows, Beside, Rails)};
	if (strength < Least || alike(Seen, First, Drawn, 0, kSlipRows / 2 - 1, Beside, Rails) < kSlipHalf || alike(Seen, First, Drawn, kSlipRows / 2 + 2, kSlipRows, Beside, Rails) < kSlipHalf)
		return std::nullopt;
	return strength;
}

slip slip_of(slip_look const &Look, glm::dvec2 const &Middle, glm::dvec2 const &Way, double const Strength)
{
	slip one;
	one.middle = Middle;
	one.way = Way;
	one.across = glm::normalize(Way + left_of(Way) * (Look.side / Look.pattern.ratio));
	one.side = Look.side;
	one.curves = Look.curves;
	one.strength = Strength;
	one.pattern = Look.pattern;
	return one;
}

// the grey levels across the way at a place, added to a row, counting so much
void add_across(std::array<float, kSlipColumns> &Row, photo_snap::raster const &Photo, glm::dvec2 const &At, glm::dvec2 const &Way, double const Share)
{
	for (int c = 0; c < kSlipColumns; ++c)
		if (auto const grey{grey_at(Photo, At + left_of(Way) * (kSlipSide + c * kSlipColumn))}; false == std::isnan(grey))
			Row[c] += static_cast<float>(Share * grey);
}

} // namespace

std::vector<slip> finder::slips(int const Track, std::vector<slip_pattern> const &Patterns) const
{
	std::vector<slip> found;
	auto const &track{m_tracks[Track]};
	auto const count{static_cast<int>(track.length())};
	if (count < kSlipRows + 2)
		return found;
	slip_rows seen(static_cast<std::size_t>(count));
	photo_snap::raster photo;
	for (int r = 0; r < count; ++r)
	{
		auto const [foot, way]{point_on(track, r)};
		if (r % 20 == 0)
			photo = m_photo(point_on(track, r + 10.0).first, 16.0);
		seen[r].fill(0.0F);
		for (auto const more : {-0.375, -0.125, 0.125, 0.375})
			add_across(seen[r], photo, foot + way * more, way, 0.25);
		flatten(seen[r]);
	}
	auto const look = [this, &seen, Track, &track, &found](slip_look const &Look) {
		auto const drawn{drawn_slip(Look, m_rails)};
		for (std::size_t first = 0; first + kSlipRows <= seen.size(); ++first)
			if (auto const strength{slip_seen(seen, first, drawn, Look.beside, m_rails, kSlipSeen)}; strength.has_value())
			{
				auto const [foot, way]{point_on(track, static_cast<double>(first) + kSlipRows / 2)};
				found.push_back(slip_of(Look, foot, way, *strength));
				found.back().main = Track;
			}
	};
	auto const look_for = [&look](slip_pattern const &Pattern, int const Side) {
		for (auto const beside : {-0.12, 0.0, 0.12})
			for (int curves = 0; curves <= most_curves(Pattern); ++curves)
				look({Pattern, Side, curves, beside});
	};
	for (auto const &pattern : Patterns)
		for (auto const side : {-1, 1})
			look_for(pattern, side);
	std::ranges::sort(found, std::ranges::greater{}, &slip::strength);
	std::vector<slip> once;
	for (auto const &one : found)
		if (std::ranges::none_of(once, [&one](slip const &Other) { return glm::distance(Other.middle, one.middle) < 20.0; }))
			once.push_back(one);
	return once;
}

std::vector<seed> finder::meeting_places() const
{
	std::vector<seed> places;
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
		for (auto const along : stepped(0.0, m_tracks[i].length(), 2.0))
		{
			auto const [at, way]{point_on(m_tracks[i], along)};
			if (std::ranges::any_of(places, [&at](seed const &Other) { return glm::distance(Other.point, at) < kPlaceApart; }))
				continue;
			auto const cell{m_cells.find(cell_of(at))};
			if (cell == m_cells.end())
				continue;
			if (std::ranges::any_of(cell->second, [&at, &way, i](sample const &One) { return One.track != i && glm::distance(One.point, at) < kPlaceNear && false == same_way(One.way, way, 1.0) && same_way(One.way, way, kPlaceTurn); }))
			{
				auto &place{places.emplace_back()};
				place.point = at;
				place.way = way;
			}
		}
	return places;
}

std::optional<slip> finder::slip_near(seed const &Place, std::vector<slip_pattern> const &Patterns) const
{
	auto const photo{m_photo(Place.point, kPlaceReach + kSlipRows)};
	constexpr int count{kSlipRows + 2 * static_cast<int>(kPlaceReach)};
	std::vector<slip_look> looks;
	auto const add_looks = [&looks](slip_pattern const &Pattern, int const Side) {
		for (int curves = 0; curves <= most_curves(Pattern); ++curves)
			for (auto const beside : {-0.9, -0.72, -0.54, -0.36, -0.18, 0.0, 0.18, 0.36, 0.54, 0.72, 0.9})
			{
				auto &one{looks.emplace_back()};
				one.pattern = Pattern;
				one.side = Side;
				one.curves = curves;
				one.beside = beside;
			}
	};
	for (auto const &pattern : Patterns)
		for (auto const side : {-1, 1})
			add_looks(pattern, side);
	auto const rows_at = [&Place, &photo](glm::dvec2 const &Way) {
		slip_rows seen(static_cast<std::size_t>(count));
		for (int r = 0; r < count; ++r)
		{
			seen[r].fill(0.0F);
			auto const foot{Place.point + Way * static_cast<double>(r - count / 2)};
			for (auto const more : {-0.25, 0.25})
				add_across(seen[r], photo, foot + Way * more, Way, 0.5);
			flatten(seen[r]);
		}
		return seen;
	};
	std::optional<slip> best;
	auto const look = [this, &best, &Place](slip_look const &Look, slip_rows const &Seen, glm::dvec2 const &Way, double const Degrees) {
		auto const drawn{drawn_slip(Look, m_rails)};
		for (std::size_t first = 0; first + kSlipRows <= Seen.size(); ++first)
		{
			auto const strength{slip_seen(Seen, first, drawn, Look.beside, m_rails, kFreeSeen)};
			if (false == strength.has_value() || (best.has_value() && *strength <= best->strength))
				continue;
			best = slip_of(Look, Place.point + Way * (static_cast<double>(first) - kPlaceReach) + left_of(Way) * Look.beside, Way, *strength);
			best->turned = Degrees;
		}
	};
	for (auto const turn : stepped(-kPlaceTurn, kPlaceTurn, 0.75))
	{
		auto const angle{glm::radians(turn)};
		auto const way{Place.way * std::cos(angle) + left_of(Place.way) * std::sin(angle)};
		auto const seen{rows_at(way)};
		for (auto const &one : looks)
			look(one, seen, way, turn);
	}
	return best;
}

namespace
{

double nearest_to(std::vector<photo_follow::point> const &Axis, glm::dvec2 const &Point)
{
	auto best{1e18};
	for (auto const &point : Axis)
		best = std::min(best, glm::distance(point.position, Point));
	return best;
}

// how far along a track the point of it nearest to a place is
double along_near(track const &Track, glm::dvec2 const &Point)
{
	return std::ranges::min_element(Track.axis, {}, [&Point](photo_follow::point const &One) { return glm::distance(One.position, Point); })->along;
}

double end_off(track const &Track, glm::dvec2 const &Point)
{
	return std::min(glm::distance(Track.axis.front().position, Point), glm::distance(Track.axis.back().position, Point));
}

// a track going on for long beyond the slip, off the way across, isn't the one crossing there: cut, the rest of it would be lost
bool passes(track const &Whole, track const &Part, double const Half)
{
	auto const kept{Part.axis.size() < 2 ? 0.0 : std::abs(Part.axis.back().along - Part.axis.front().along)};
	return Whole.length() - kept > 2.0 * Half + kGoesOn;
}

} // namespace

std::pair<int, int> finder::across_at(slip const &Slip) const
{
	std::array nearest{std::pair{-1, kSlipFar}, std::pair{-1, kSlipFar}};
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
	{
		if (i == Slip.main)
			continue;
		for (auto const &point : m_tracks[i].axis)
		{
			auto const from{point.position - Slip.middle};
			auto const on{glm::dot(from, Slip.across)};
			if (std::abs(on) < Slip.pattern.half || point.led || std::abs(glm::dot(from, left_of(Slip.across))) > 0.7 || false == same_way(point.direction, Slip.across, 3.0))
				continue;
			if (auto &best{nearest[on < 0.0 ? 0 : 1]}; std::abs(on) < best.second)
				best = {i, std::abs(on)};
		}
	}
	return {nearest[0].first, nearest[1].first};
}

std::optional<track> finder::part_beyond(slip const &Slip, int const Track, double const Way) const
{
	if (Track < 0)
		return std::nullopt;
	track result;
	auto const half{Slip.pattern.half};
	auto const &whole{m_tracks[Track]};
	auto const forth{glm::dot(point_on(whole, place_near(Track, Slip.middle + Slip.across * (Way * (half + 5.0)))).second, Slip.across) * Way > 0.0};
	auto const at{place_near(Track, Slip.middle + Slip.across * (Way * half))};
	std::ranges::copy_if(whole.axis, std::back_inserter(result.axis), [forth, at](photo_follow::point const &Point) { return forth ? Point.along >= at : Point.along <= at; });
	result.from = forth ? -1 : whole.from;
	result.into = forth ? whole.into : -1;
	if (false == forth)
	{
		std::ranges::reverse(result.axis);
		std::swap(result.from, result.into);
	}
	std::erase_if(result.axis, [&Slip, Way, half](photo_follow::point const &Point) { return glm::dot(Point.position - Slip.middle, Slip.across) * Way < half; });
	return result;
}

int finder::keep(int const Index, std::optional<track> const &Part)
{
	if (false == Part.has_value() || Part->axis.size() < 2)
		return -1;
	auto kept{*Part};
	kept.axis = joined(kept.axis);
	m_tracks[Index] = kept;
	return Index;
}

void finder::part_in_two(slip &Slip, int const Whole, std::optional<track> const &Before, std::optional<track> const &After, std::vector<slip> &All)
{
	Slip.before = keep(Whole, Before);
	// nothing of it on one side: the other one is the track itself, not one more
	if (Slip.before < 0)
		Slip.after = keep(Whole, After);
	else if (After->axis.size() > 1)
	{
		m_tracks.emplace_back();
		Slip.after = keep(static_cast<int>(m_tracks.size()) - 1, After);
	}
	if (Slip.after < 0)
		return;
	// a slip cut before leads to the one of the two which begins at it
	for (auto &other : All)
		for (auto *side : {&other.before, &other.after})
			if (&other != &Slip && *side == Whole && (Slip.before < 0 || end_off(m_tracks[Slip.after], other.middle) < end_off(m_tracks[Slip.before], other.middle)))
				*side = Slip.after;
	if (Slip.before < 0)
		return;
	// so do the tracks running into it beyond this slip, and the slips lying on it there
	run_into_part(Slip.before, Slip.after);
	for (auto &other : All)
		if (&other != &Slip && other.main == Slip.before && nearest_to(m_tracks[Slip.after].axis, other.middle) < nearest_to(m_tracks[Slip.before].axis, other.middle))
			other.main = Slip.after;
}

void finder::cut(slip &Slip, std::vector<slip> &All)
{
	auto const [before, after]{across_at(Slip)};
	if (before < 0 && after < 0)
		return;
	// each side its own track: from the slip on, away
	auto const first{part_beyond(Slip, before, -1.0)};
	auto const second{part_beyond(Slip, after, 1.0)};
	if (auto const half{Slip.pattern.half}; before != after && ((first.has_value() && passes(m_tracks[before], *first, half)) || (second.has_value() && passes(m_tracks[after], *second, half))))
		return;
	if (before == after)
		part_in_two(Slip, before, first, second, All);
	else
	{
		Slip.before = keep(before, first);
		Slip.after = keep(after, second);
	}
	cover_all();
}

std::vector<slip> finder::cut_at(std::vector<slip> Slips)
{
	// told on the longer one of its two tracks where on both
	std::ranges::sort(Slips, [this](slip const &One, slip const &Other) { return m_tracks[One.main].length() > m_tracks[Other.main].length(); });
	std::vector<slip> once;
	for (auto const &one : Slips)
		if (std::ranges::none_of(once, [&one](slip const &Other) { return glm::distance(Other.middle, one.middle) < 20.0; }))
			once.push_back(one);
	for (auto &one : once)
		cut(one, once);
	// a crossing has its other track on both sides
	std::erase_if(once, [](slip const &One) { return One.pattern.radius > 0.0 ? One.before < 0 && One.after < 0 : One.before < 0 || One.after < 0; });
	return once;
}

std::vector<turnout> finder::off_slips(std::vector<turnout> Turnouts, std::vector<slip> const &Slips)
{
	// on one of its two tracks, by its middle
	std::erase_if(Turnouts, [&Slips](turnout const &One) {
		auto const middle{0.5 * (One.tip + One.end)};
		return std::ranges::any_of(Slips, [&middle](slip const &Slip) {
			auto const from{middle - Slip.middle};
			return glm::length(from) < Slip.pattern.half + 1.0 && std::min(std::abs(glm::dot(from, left_of(Slip.way))), std::abs(glm::dot(from, left_of(Slip.across)))) < kSlipAside;
		});
	});
	return Turnouts;
}

int finder::judge_crossovers(std::vector<trace_station::turnout_shape> const &Shapes)
{
	auto told{0};
	for (auto &track : m_tracks)
	{
		if (track.shape >= 0 || track.from < 0 || track.into < 0 || track.from == track.into || track.length() > kCrossoverHalf || track.axis.size() < 3)
			continue;
		// half way between the two
		auto const off = [this](int const Track, glm::dvec2 const &Point) { return std::abs(place_by(m_tracks[Track], Point, place_near(Track, Point), 60.0).y); };
		auto const middle{std::ranges::min_element(track.axis, {}, [&off, &track](photo_follow::point const &Point) { return std::abs(off(track.from, Point.position) - off(track.into, Point.position)); })};
		if (auto const apart{off(track.from, middle->position) + off(track.into, middle->position)}; apart < kApartLeast || apart > kApartMost + 1.0)
			continue;
		crossover one;
		one.from = track.from;
		one.to = track.into;
		one.middle = middle->position;
		one.way = middle->direction;
		auto const sure{judged(one, Shapes)};
		if (false == sure.has_value() || sure->axis.size() < 3)
			continue;
		track.shape = sure->shape;
		track.axis.clear();
		for (auto const &at : sure->axis)
		{
			photo_follow::point point;
			point.position = at;
			track.axis.push_back(point);
		}
		track.axis = joined(track.axis);
		++told;
	}
	if (told > 0)
		cover_all();
	return told;
}

double finder::place_near(int const Track, glm::dvec2 const &Point) const
{
	return along_near(m_tracks[Track], Point);
}

void finder::add(crossover const &Crossover)
{
	track one;
	one.from = Crossover.from;
	one.into = Crossover.to;
	one.shape = Crossover.shape;
	for (auto const &at : Crossover.axis)
	{
		photo_follow::point point;
		point.position = at;
		one.axis.push_back(point);
	}
	if (one.axis.size() < 2)
		return;
	one.axis = joined(one.axis);
	add(one);
}

namespace
{

// an end of a track, and the way it runs out there
struct open_end
{
	int track{-1};
	bool last{true};
	glm::dvec2 point{0.0};
	glm::dvec2 way{0.0, 1.0};
	double bend{0.0}; // 1/m on the way out, above 0 to the left
	glm::dvec2 tangent{0.0, 1.0}; // the way at the very end, the bend taken on
	double over{0.0}; // m the way was read over
	bool bend_told{false}; // long enough to tell the bend
	bool vehicle{false}; // under one: the way known less
};

double turn_between(glm::dvec2 const &From, glm::dvec2 const &To)
{
	return std::atan2(glm::dot(left_of(From), To), glm::dot(From, To));
}

glm::dvec2 turned(glm::dvec2 const &Way, double const Angle)
{
	return Way * std::cos(Angle) + left_of(Way) * std::sin(Angle);
}

open_end end_of(std::vector<photo_follow::point> const &Axis, int const Track, bool const Last)
{
	auto const count{Axis.size()};
	auto const back{std::min<std::size_t>(kEndPoints, count - 1)};
	auto const &end{Last ? Axis.back() : Axis.front()};
	auto const &before{Last ? Axis[count - 1 - back] : Axis[back]};
	open_end result{Track, Last, end.position, glm::normalize(end.position - before.position)};
	result.vehicle = end.vehicle;
	result.tangent = result.way;
	result.over = glm::distance(end.position, before.position);
	if (count <= 2 * kEndPoints)
		return result;
	auto const &further{Last ? Axis[count - 1 - 2 * back] : Axis[2 * back]};
	auto const near_by{glm::distance(end.position, before.position)};
	auto const beyond{glm::distance(before.position, further.position)};
	if (near_by < 5.0 || beyond < 5.0)
		return result;
	result.bend = turn_between(before.position - further.position, end.position - before.position) / (0.5 * (near_by + beyond));
	result.tangent = turned(result.way, 0.5 * result.bend * near_by);
	result.bend_told = true;
	return result;
}

// the bend of the arc the one goes on into the other along, 1/m to the left as the one runs out; nothing where it doesn't
std::optional<double> arc_between(open_end One, open_end Other)
{
	// a piece too short to tell its bend: the one of the other
	if (false == One.bend_told && false == Other.bend_told)
		return std::nullopt;
	auto const as_the_other = [](open_end &Short, open_end const &Long) {
		Short.bend = -Long.bend;
		Short.tangent = turned(Short.way, 0.5 * Short.bend * Short.over);
	};
	if (false == One.bend_told)
		as_the_other(One, Other);
	if (false == Other.bend_told)
		as_the_other(Other, One);
	auto const gap{Other.point - One.point};
	auto const apart{glm::length(gap)};
	if (apart < kNearEnds || apart > kArcGap || glm::dot(gap, One.tangent) < 0.0)
		return std::nullopt;
	auto const leaving{turn_between(One.tangent, gap)};
	auto const coming{turn_between(gap, -Other.tangent)};
	if (std::abs(leaving - coming) > glm::radians(kArcEven) || std::abs(leaving + coming) < glm::radians(kArcTurn))
		return std::nullopt;
	auto const bend{2.0 * std::sin(0.5 * (leaving + coming)) / apart};
	if (std::abs(bend) > kArcSharpest || std::abs(bend - One.bend) > kBendsAlike || std::abs(bend + Other.bend) > kBendsAlike || One.bend * bend <= 0.0 || Other.bend * bend >= 0.0)
		return std::nullopt;
	return bend;
}

// two ends close by on one curve: their ways, read over the last metres, part by what it turns there. How badly the one goes on into the
// other, degrees; nothing where the turn isn't the one of the two
std::optional<double> on_one_curve(open_end const &One, open_end const &Other)
{
	auto const gap{Other.point - One.point};
	auto const apart{glm::length(gap)};
	if (false == One.bend_told || false == Other.bend_told || apart > kNearEnds || glm::dot(gap, One.way) < -kOverlap)
		return std::nullopt;
	auto const over{apart + 0.5 * (One.over + Other.over)};
	auto const bend{turn_between(One.way, -Other.way) / over};
	if (std::abs(bend) > kArcSharpest || One.bend * bend <= 0.0 || Other.bend * bend >= 0.0)
		return std::nullopt;
	auto const off{std::min(std::abs(bend - One.bend), std::abs(bend + Other.bend))};
	// aside but for what the curve goes aside on the way there
	auto const aside{std::abs(glm::dot(gap, left_of(One.way)) - 0.5 * bend * apart * (apart + One.over))};
	if (off > kBendsAlike || aside > kBesideNear)
		return std::nullopt;
	return glm::degrees(off * over) + 2.0 * aside + 0.05 * apart;
}

// how badly the one goes on into the other: degrees, about; nothing where it doesn't
std::optional<double> parted(open_end const &One, open_end const &Other)
{
	auto const gap{Other.point - One.point};
	auto const turn{glm::degrees(std::acos(std::clamp(-glm::dot(One.way, Other.way), -1.0, 1.0)))};
	// by the way half between the two: the same from either of them
	auto const way{turn < 90.0 ? glm::normalize(One.way - Other.way) : One.way};
	auto const ahead{glm::dot(gap, way)};
	auto const beside{std::abs(glm::dot(gap, left_of(way)))};
	if (auto const over_frog{ahead > kNearEnds}; ahead < -kOverlap || ahead > kFarEnds || beside > (over_frog ? kBesideFar : kBesideNear) || turn > (over_frog ? kTurnFar : kTurnNear))
	{
		if (auto const bent{on_one_curve(One, Other)}; bent.has_value())
			return *bent;
		// under vehicles the ends lie some decimetres off, and a body is the chord of its curve
		if ((One.vehicle || Other.vehicle) && ahead > -kOverlap && ahead < kNearEnds && std::abs(glm::dot(gap, left_of(One.tangent)) - 0.5 * One.bend * ahead * ahead) < kVehiclesAside + kVehiclesSpread * ahead && turn < kVehiclesTurn)
			return 0.5 * kArcCost + 0.1 * turn + 0.05 * std::abs(ahead);
		// behind all those which go straight on
		if (arc_between(One, Other).has_value())
			return kArcCost + 0.05 * ahead;
		return std::nullopt;
	}
	return turn + 2.0 * beside + 0.05 * ahead;
}

} // namespace

bool finder::goes_on_from_end(std::vector<photo_follow::point> const &Axis) const
{
	return std::ranges::any_of(m_tracks, [&Axis](track const &Other) {
		if (Other.axis.size() < 2)
			return false;
		for (auto const last : {false, true})
			for (auto const other_last : {false, true})
				if (parted(end_of(Axis, -1, last), end_of(Other.axis, 0, other_last)).has_value())
					return true;
		return false;
	});
}

namespace
{

// not a point of it led on, and none passed over
bool seen_all_along(std::vector<photo_follow::point> const &Axis)
{
	return std::ranges::none_of(Axis, &photo_follow::point::led) &&
	       std::ranges::adjacent_find(Axis, [](photo_follow::point const &One, photo_follow::point const &Next) { return Next.along - One.along > 12.0; }) == Axis.end();
}

// m a track is long at least, by what tells it
double least_length(std::vector<photo_follow::point> const &Axis, bool const GoesOn)
{
	if (GoesOn)
		return kLeast;
	return seen_all_along(Axis) ? kLeastSeen : kLeastAlone;
}

} // namespace

bool finder::follow(seed const &Seed, photo_follow::progress const &Progress)
{
	if (covered(Seed.point, Seed.way, 1.0) >= 0)
		return false;
	photo_follow::settings settings;
	settings.rails = m_rails;
	settings.free = 0.0;
	auto const run = [this, &settings, &Seed, &Progress](double const Side) {
		auto into{-1};
		auto const stop = [this, &into](glm::dvec2 const &Point, glm::dvec2 const &Way) {
			into = covered(Point, Way, kInto);
			return into >= 0;
		};
		auto found{photo_follow::follow(m_photo, Seed.point, Seed.way * Side, settings, stop, Progress)};
		return std::pair{std::move(found), into};
	};
	// both ways at the same time
	auto other{std::async(std::launch::async, run, -1.0)};
	auto const [ahead, ran_into]{run(1.0)};
	auto const [back, ran_back_into]{other.get()};
	auto const into_ahead{ahead.ending == photo_follow::end::laid ? ran_into : -1};
	auto const into_back{back.ending == photo_follow::end::laid ? ran_back_into : -1};
	track found;
	// a track met further on than that, where it wasn't seen any more, is any that lies there: which one it leaves is told by its turnout
	auto const at_end = [this](int const Into, photo_follow::point const &End) { return Into >= 0 && glm::distance(point_on(m_tracks[Into], place_near(Into, End.position)).first, End.position) < kMetAtEnd ? Into : -1; };
	found.from = at_end(into_back, back.found.back());
	found.into = at_end(into_ahead, ahead.found.back());
	found.axis.assign(back.found.rbegin(), back.found.rend());
	for (auto &point : found.axis)
	{
		point.along = back.length - point.along;
		point.direction = -point.direction;
	}
	for (std::size_t i = 1; i < ahead.found.size(); ++i)
	{
		found.axis.push_back(ahead.found[i]);
		found.axis.back().along += back.length;
	}
	auto const joined{into_back >= 0 || into_ahead >= 0 ||
	                  (found.axis.size() > 1 && (met_beyond(found.axis.front(), -found.axis.front().direction, -1).first >= 0 || met_beyond(found.axis.back(), found.axis.back().direction, -1).first >= 0))};
	auto const bare{static_cast<double>(std::ranges::count(found.axis, true, &photo_follow::point::sleepers)) < kBareShare * static_cast<double>(found.axis.size())};
	auto const goes_on_there{joined || goes_on_from_end(found.axis)};
	if (bare && (2 * std::ranges::count_if(found.axis, [this](photo_follow::point const &Point) { return covered(Point.position, Point.direction, kBareApart, kRailsTurn) >= 0; }) > static_cast<std::ptrdiff_t>(found.axis.size()) || found.length() < kLeastBare || static_cast<double>(std::ranges::count(found.axis, true, &photo_follow::point::led)) > kBareLed * static_cast<double>(found.axis.size())))
		return false;
	if (found.axis.size() < 4 || found.length() < least_length(found.axis, goes_on_there))
		return false;
	add(found);
	return true;
}

namespace
{

// a track by the end it may leave another one with: its points from there on
struct branch_side
{
	track const &branch;
	bool at_start{true};
	photo_follow::point const &point(std::size_t const Index) const { return at_start ? branch.axis[Index] : branch.axis[branch.axis.size() - 1 - Index]; }
};

// points of a branch as its track has them, how far along it and how far to the left, and how sure each is
struct branch_points
{
	std::vector<glm::dvec2> places;
	std::vector<double> sigmas;
	void add(glm::dvec2 const &Place, double const Sigma)
	{
		places.push_back(Place);
		sigmas.push_back(Sigma);
	}
};

// the points of a branch from where it runs into its track on, straightened out with the track: a turnout on a curve is a straight one
// bent. SeenOn: it was seen up to the place it meets the track at
branch_points points_of(branch_side const &Side, track const &Main, glm::dvec2 const &Meets, bool const SeenOn)
{
	branch_points result;
	auto const near_by{along_near(Main, Meets)};
	if (false == SeenOn)
		result.add({place_by(Main, Meets, near_by, 30.0).x, 0.0}, 5.0);
	auto const end{Side.point(0).along};
	for (std::size_t i = 0; i < Side.branch.axis.size(); ++i)
	{
		auto const &point{Side.point(i)};
		if (std::abs(point.along - end) > (SeenOn ? kTells : 0.5 * kTells))
			return result;
		auto const place{place_by(Main, point.position, result.places.empty() ? near_by : result.places.back().x, 90.0)};
		if (std::abs(place.y) > 6.0)
			return result;
		result.add(place, std::max(0.05, point.sigma));
	}
	return result;
}

// the shapes with the longer ones not to be tried
std::vector<trace_station::turnout_shape> no_longer_than(std::vector<trace_station::turnout_shape> Shapes, double const Length)
{
	for (auto &shape : Shapes)
		if (shape.length > Length)
			shape.diverging.clear();
	return Shapes;
}

struct branch_fit
{
	trace_station::turnout_fit fit;
	bool beyond_frog{false}; // told by the points beyond the frog alone
};

// the turnout the points of a branch tell, of the shape Told where the photo told it already (-1: it didn't); nothing where none fits
std::optional<branch_fit> fit_of(branch_points const &Points, int const Told, std::vector<trace_station::turnout_shape> const &Shapes, int const Preferred)
{
	auto known{Shapes};
	for (std::size_t s = 0; s < known.size(); ++s)
		if (Told >= 0 && Told != static_cast<int>(s))
			known[s].diverging.clear();
	auto const likely{Told >= 0 ? Told : Preferred};
	// the photo told the shape of a crossover by its rails: its place alone is left to be told
	auto const poor = [fits = Told >= 0 ? 2.0 * kFits : kFits](trace_station::turnout_fit const &Fit) { return false == Fit.valid || Fit.rms > fits; };
	auto fit{trace_station::fit_turnout({{0.0, 0.0}, {1.0, 0.0}}, known, Points.places, Points.sigmas, likely)};
	if (fit.valid && Told < 0 && Shapes[fit.shape].length > kLong && fit.rms > kLongFits)
		fit = trace_station::fit_turnout({{0.0, 0.0}, {1.0, 0.0}}, no_longer_than(Shapes, kLong), Points.places, Points.sigmas, Preferred);
	if (false == poor(fit))
		return branch_fit{fit, false};
	// up to the frog the rails of the two lie among each other and lead the axis astray: by what lies beyond it
	branch_points clear;
	for (std::size_t i = 0; i < Points.places.size(); ++i)
		if (std::abs(Points.places[i].y) > kClearOf)
			clear.add(Points.places[i], Points.sigmas[i]);
	if (clear.places.size() < kClearPoints)
		return std::nullopt;
	// fewer points tell less: the short turnouts of a station alone
	fit = trace_station::fit_turnout({{0.0, 0.0}, {1.0, 0.0}}, no_longer_than(known, kShort), clear.places, clear.sigmas, likely);
	if (poor(fit))
		return std::nullopt;
	return branch_fit{fit, true};
}

// a turnout so long may lie there on its track
bool has_room(track const &Main, trace_station::turnout_fit const &Fit, double const Length)
{
	// past an end of it, the two are one track parted there
	if (auto const last{Fit.start + Fit.direction * (1.0 - kPastEnd) * Length}; last < 0.0 || last > Main.length())
		return false;
	// none is seen under vehicles
	return std::ranges::none_of(Main.axis, [&Fit](photo_follow::point const &Point) { return Point.vehicle && std::abs(Point.along - Fit.start - 0.5 * Fit.direction * kUnderVehicle) < 0.5 * kUnderVehicle; });
}

// no two turnouts lie one on the other: of two leaving a track the same way at one place the one whose branch was seen nearer to it
std::vector<turnout> none_on_another(std::vector<turnout> const &Turnouts, std::vector<track> const &Tracks)
{
	std::vector<double> reach; // m from the tip of each to where its branch was seen first
	for (auto const &one : Turnouts)
		reach.push_back(glm::distance(one.tip, branch_side{Tracks[one.branch], one.branch_start}.point(0).position));
	auto const taken = [&Turnouts, &reach](std::size_t const Index) {
		auto const &one{Turnouts[Index]};
		for (std::size_t i = 0; i < Turnouts.size(); ++i)
			if (auto const &other{Turnouts[i]}; i != Index && one.main == other.main && one.direction == other.direction && one.side == other.side && std::abs(one.start - other.start) < kTipsApart &&
			                                    (reach[i] < reach[Index] || (reach[i] == reach[Index] && i < Index)))
				return true;
		return false;
	};
	std::vector<turnout> kept;
	for (std::size_t i = 0; i < Turnouts.size(); ++i)
		if (false == taken(i))
			kept.push_back(Turnouts[i]);
	return kept;
}

} // namespace

std::optional<turnout> finder::turnout_of(int const Branch, bool const AtStart, std::vector<trace_station::turnout_shape> const &Shapes, int const Preferred) const
{
	branch_side const side{m_tracks[Branch], AtStart};
	auto const &end{side.point(0)};
	auto main{AtStart ? side.branch.from : side.branch.into};
	auto meets{end.position};
	auto const seen_on{main >= 0};
	if (false == seen_on)
	{
		auto const out{AtStart ? -end.direction : end.direction};
		std::tie(main, meets) = met_beyond(end, out, Branch);
		meets += out * kToTip;
	}
	// beyond a vehicle its way is known too little for that
	if (main < 0 || (false == seen_on && end.vehicle))
		return std::nullopt;
	auto const &track{m_tracks[main]};
	auto const points{points_of(side, track, meets, seen_on)};
	if (points.places.size() < 4)
		return std::nullopt;
	auto const told{fit_of(points, side.branch.shape, Shapes, Preferred)};
	if (false == told.has_value() || false == has_room(track, told->fit, Shapes[told->fit.shape].length))
		return std::nullopt;
	auto const &fit{told->fit};
	turnout one;
	one.main = main;
	one.branch = Branch;
	one.branch_start = AtStart;
	one.shape = fit.shape;
	one.start = fit.start;
	one.length = Shapes[fit.shape].length;
	one.direction = fit.direction;
	one.side = fit.side;
	one.rms = fit.rms;
	one.beyond_frog = told->beyond_frog;
	one.tip = point_on(track, fit.start).first;
	auto const [foot, way]{point_on(track, fit.end.x)};
	one.end = foot + left_of(way) * fit.end.y;
	one.heading = glm::normalize(way * fit.heading.x + left_of(way) * fit.heading.y);
	return one;
}

std::vector<turnout> finder::turnouts(std::vector<trace_station::turnout_shape> const &Shapes, int const Preferred) const
{
	std::vector<turnout> result;
	for (int index = 0; index < static_cast<int>(m_tracks.size()); ++index)
		for (auto const at_start : {true, false})
			if (auto const one{turnout_of(index, at_start, Shapes, Preferred)}; one.has_value())
				result.push_back(*one);
	return none_on_another(result, m_tracks);
}

namespace
{

struct line_before
{
	double offset{0.0}; // at the tip
	double slope{0.0};
	double noise{0.0};
	bool curved{false}; // the points lie on a curve rather than on a line
};

// the line of the points before a tip, x along the way: the longest part of them, from the tip back, which is straight. A bend further back
// is that of the turnout before it, and what the points tell together then is no way on
std::optional<line_before> straight_before(std::vector<glm::dvec2> const &Points)
{
	std::optional<line_before> result;
	for (auto const reach : kBeforeReaches)
	{
		std::vector<glm::dvec2> part;
		std::ranges::copy_if(Points, std::back_inserter(part), [reach](glm::dvec2 const &Point) { return Point.x > -reach; });
		if (part.size() < kBeforePoints)
			break;
		glm::dvec2 middle{0.0};
		for (auto const &point : part)
			middle += point / static_cast<double>(part.size());
		auto across{0.0};
		auto squares{0.0};
		for (auto const &point : part)
		{
			across += (point.x - middle.x) * (point.y - middle.y);
			squares += (point.x - middle.x) * (point.x - middle.x);
		}
		line_before one;
		one.slope = across / squares;
		one.offset = middle.y - one.slope * middle.x;
		auto off{0.0};
		auto bowed{0.0};
		auto bows{0.0};
		for (auto const &point : part)
		{
			auto const beside{point.y - one.offset - one.slope * point.x};
			auto const bow{(point.x - middle.x) * (point.x - middle.x) - squares / static_cast<double>(part.size())};
			off += beside * beside;
			bowed += bow * beside;
			bows += bow * bow;
		}
		one.noise = std::sqrt(off / static_cast<double>(part.size()));
		// the part of it a bow takes away
		auto const left{std::sqrt(std::max(0.0, off - (bows > 0.0 ? bowed * bowed / bows : 0.0)) / static_cast<double>(part.size()))};
		one.curved = one.noise > kBeforeNoise && left < 0.5 * kBeforeNoise;
		if (false == result.has_value() || one.noise < result->noise)
			result = one;
		if (one.noise <= kBeforeNoise || one.curved)
			return one;
	}
	return result;
}

} // namespace

bool finder::goes_on(turnout const &Turnout) const
{
	auto const &main{m_tracks[Turnout.main]};
	auto const &branch{m_tracks[Turnout.branch]};
	if (branch.length() < kGoesOnShort)
		return false;
	auto const [tip, along]{point_on(main, Turnout.start)};
	auto const way{along * static_cast<double>(Turnout.direction)};
	// the line of the track before the tip, the way it runs there
	std::vector<glm::dvec2> before;
	for (auto const &point : main.axis)
		if (auto const back{(Turnout.start - point.along) * Turnout.direction}; back > kBeforeFrom && back < kBeforeReaches.front())
			before.emplace_back(-back, glm::dot(point.position - tip, left_of(way)));
	auto const line{straight_before(before)};
	if (false == line.has_value())
		return false;
	auto const off = [&tip, &way, &line](track const &Track) {
		auto sum{0.0};
		auto count{0};
		for (auto const &point : Track.axis)
		{
			glm::dvec2 const place{glm::dot(point.position - tip, way), glm::dot(point.position - tip, left_of(way))};
			if (place.x < kBeyondFrom || place.x > kBeyondTo || std::abs(place.y) > 8.0)
				continue;
			sum += std::abs(place.y - line->offset - line->slope * place.x);
			++count;
		}
		return count < 2 ? std::nullopt : std::optional{sum / count};
	};
	auto const main_off{off(main)};
	auto const branch_off{off(branch)};
	if (false == main_off.has_value() || false == branch_off.has_value() || *branch_off + kNearer >= *main_off)
		return false;
	// on a curve the straight one of the two is the one which leaves it; and a siding is the way on only where it plainly is
	auto const plain{*branch_off < kPlainlyOn && *main_off > kPlainlyOff};
	return false == line->curved && (plain || (branch.length() >= kGoesOn && line->noise <= kBeforeNoise && false == Turnout.beyond_frog));
}

bool finder::turns_off(turnout const &Turnout) const
{
	auto const &main{m_tracks[Turnout.main]};
	auto const &branch{m_tracks[Turnout.branch]};
	if (branch.length() < kGoesOnShort)
		return false;
	auto const [tip, along]{point_on(main, Turnout.start)};
	auto const way{along * static_cast<double>(Turnout.direction)};
	// the way of the points between two distances on from the tip, by least squares
	auto const way_of = [&tip, &way](track const &Track, double const From, double const To) -> std::optional<double> {
		std::vector<glm::dvec2> points;
		for (auto const &point : Track.axis)
			if (glm::dvec2 const place{glm::dot(point.position - tip, way), glm::dot(point.position - tip, left_of(way))}; false == point.led && place.x > From && place.x < To && std::abs(place.y) < 9.0)
				points.push_back(place);
		if (points.size() < kBeforePoints)
			return std::nullopt;
		auto const middle{std::accumulate(points.begin(), points.end(), glm::dvec2{0.0}) / static_cast<double>(points.size())};
		auto across{0.0};
		auto squares{0.0};
		for (auto const &point : points)
		{
			across += (point.x - middle.x) * (point.y - middle.y);
			squares += (point.x - middle.x) * (point.x - middle.x);
		}
		return glm::degrees(std::atan2(across, squares));
	};
	auto const at_tip{way_of(main, -kTipAbout, kTipAbout)};
	auto const main_on{way_of(main, kFrogFrom, kFrogTo)};
	auto const branch_on{way_of(branch, kFrogFrom, kFrogTo)};
	return at_tip.has_value() && main_on.has_value() && branch_on.has_value() && std::abs(*main_on - *at_tip) > kTurnsOff && std::abs(*branch_on - *at_tip) < kKeepsOn;
}

void finder::exchange(turnout const &Turnout)
{
	auto main{m_tracks[Turnout.main]};
	auto branch{m_tracks[Turnout.branch]};
	auto start{Turnout.start};
	// both on from the turnout
	if (Turnout.direction < 0)
	{
		start = main.length() - start;
		std::ranges::reverse(main.axis);
		std::swap(main.from, main.into);
		main.axis = joined(main.axis);
	}
	if (false == Turnout.branch_start)
	{
		std::ranges::reverse(branch.axis);
		std::swap(branch.from, branch.into);
		branch.axis = joined(branch.axis);
	}
	track straight;
	track aside;
	straight.from = main.from;
	straight.into = branch.into;
	aside.from = Turnout.main;
	aside.into = main.into;
	// fitted to begin somewhat before the first point told of the track: from that point on then
	start = std::max(start, main.axis.front().along);
	auto const [tip, way]{point_on(main, start)};
	for (auto const &point : main.axis)
		if (point.along <= start)
			straight.axis.push_back(point);
	// the branch was seen from beyond the frog on: straight up to there
	auto const first{std::ranges::find_if(branch.axis, [&tip, &way](photo_follow::point const &Point) { return glm::dot(Point.position - tip, way) > 1.0; })};
	auto const between{led_between(straight.axis.back(), first->position)};
	straight.axis.insert(straight.axis.end(), between.begin(), between.end());
	straight.axis.insert(straight.axis.end(), first, branch.axis.end());
	straight.axis = joined(straight.axis);
	for (auto const &point : main.axis)
		if (point.along > start && (false == aside.axis.empty() || std::abs(place_by(straight, point.position, point.along, 30.0).y) > kApart))
			aside.axis.push_back(point);
	if (aside.axis.size() < 2)
		return;
	aside.axis = joined(aside.axis);
	// the tracks which run into one of the two: into which of them now
	auto const now = [&Turnout, &straight, &aside](int &Into, glm::dvec2 const &End) {
		if (Into == Turnout.main || Into == Turnout.branch)
			Into = nearest_to(straight.axis, End) <= nearest_to(aside.axis, End) ? Turnout.main : Turnout.branch;
	};
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
	{
		if (i == Turnout.main || i == Turnout.branch)
			continue;
		now(m_tracks[i].from, m_tracks[i].axis.front().position);
		now(m_tracks[i].into, m_tracks[i].axis.back().position);
	}
	// the two themselves, where one runs into the other at its far end
	auto const other_one = [&Turnout](int &Into, int const Other) {
		if (Into == Turnout.main || Into == Turnout.branch)
			Into = Other;
	};
	other_one(straight.from, Turnout.branch);
	other_one(straight.into, Turnout.branch);
	other_one(aside.into, Turnout.main);
	m_tracks[Turnout.main] = straight;
	m_tracks[Turnout.branch] = aside;
	cover_all();
}

void finder::cover_all()
{
	m_cells.clear();
	m_ways.clear();
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
		cover(i);
}

void finder::forget(int const Track, int const Instead)
{
	m_tracks.erase(m_tracks.begin() + Track);
	auto const now = [Track, Instead](int &Other) {
		if (Other == Track)
			Other = Instead;
		if (Other > Track)
			--Other;
	};
	for (auto &track : m_tracks)
	{
		now(track.from);
		now(track.into);
	}
}

bool finder::rails_differ(track const &Track) const
{
	std::vector<double> alikes;
	for (auto const &point : Track.axis)
		if (false == point.led)
			alikes.push_back(rails_alike(m_photo(point.position, 9.0), point.position, point.direction, m_rails));
	if (alikes.empty())
		return false;
	auto const middle{alikes.begin() + static_cast<std::ptrdiff_t>(alikes.size() / 2)};
	std::ranges::nth_element(alikes, middle);
	return *middle < kAlikeLeast;
}

namespace
{

// enough of a track was seen for it to be one: a share of it, or a stretch without a break
bool seen_enough(track const &Track)
{
	auto seen{0.0};
	auto run{0.0};
	auto longest{0.0};
	for (std::size_t k = 1; k < Track.axis.size(); ++k)
	{
		auto const &point{Track.axis[k]};
		auto const step{point.along - Track.axis[k - 1].along};
		auto const there{step < 12.0 && (false == point.led || point.train || point.vehicle)};
		seen += there ? step : 0.0;
		run = there ? run + step : 0.0;
		longest = std::max(longest, run);
	}
	return seen > (Track.length() > kUnseenLength ? kLongSeenShare : kSeenShare) * Track.length() || longest > kSeenRun;
}

} // namespace

int finder::forget_unseen()
{
	auto forgotten{0};
	for (auto i = static_cast<int>(m_tracks.size()) - 1; i >= 0; --i)
	{
		if (auto const &track{m_tracks[i]}; track.shape >= 0 || (seen_enough(track) && (track.length() > kAlikeLength || false == rails_differ(track))))
			continue;
		forget(i, -1);
		++forgotten;
	}
	if (forgotten > 0)
		cover_all();
	return forgotten;
}

namespace
{

// how much a pattern every so many metres along the grey values shows over the others: of the sleepers over the rest
double sleepers_in(std::vector<double> const &Along, double const Step)
{
	auto const count{Along.size()};
	auto const mean_at = [&Along, count](std::size_t const At) {
		auto const first{At < kSleepersSmooth ? std::size_t{0} : At - kSleepersSmooth};
		auto const last{std::min(count, At + kSleepersSmooth + 1)};
		return std::accumulate(Along.begin() + static_cast<std::ptrdiff_t>(first), Along.begin() + static_cast<std::ptrdiff_t>(last), 0.0) / static_cast<double>(last - first);
	};
	std::vector<double> flat(count);
	for (std::size_t i = 0; i < count; ++i)
		flat[i] = (Along[i] - mean_at(i)) * (0.5 - 0.5 * std::cos(2.0 * std::numbers::pi * static_cast<double>(i) / static_cast<double>(count - 1)));
	auto sleepers{0.0};
	std::vector<double> others;
	auto const length{Step * static_cast<double>(count)};
	for (auto waves = static_cast<int>(length / 1.6) + 1; waves < length / 0.25; ++waves)
	{
		std::complex<double> sum{0.0, 0.0};
		for (std::size_t i = 0; i < count; ++i)
			sum += flat[i] * std::polar(1.0, -2.0 * std::numbers::pi * waves * static_cast<double>(i) / static_cast<double>(count));
		auto const apart{length / waves};
		if (apart > 0.5 && apart < 0.72)
			sleepers = std::max(sleepers, std::norm(sum));
		else if (apart < 0.47 || apart > 0.76)
			others.push_back(std::norm(sum));
	}
	auto const middle{others.begin() + static_cast<std::ptrdiff_t>(others.size() / 2)};
	std::ranges::nth_element(others, middle);
	return sleepers / std::max(1e-6, *middle);
}

} // namespace

double finder::sleepers_plain(track const &Track) const
{
	constexpr std::size_t points{256};
	constexpr double step{0.06};
	std::vector<double> values;
	auto const pieces{std::clamp(static_cast<int>(Track.length() / 25.0), 1, 9)};
	for (auto piece = 0; piece < pieces; ++piece)
	{
		auto const from{Track.length() * (piece + 0.5) / pieces - 0.5 * step * points};
		if (from < 0.0)
			continue;
		auto const photo{m_photo(point_on(Track, from + 0.5 * step * points).first, 10.0)};
		if (photo.values.empty())
			continue;
		std::vector<double> along;
		for (std::size_t i = 0; i < points; ++i)
		{
			auto const [at, way]{point_on(Track, from + step * static_cast<double>(i))};
			auto sum{0.0};
			for (auto off = -4; off <= 4; ++off)
				sum += grey_at(photo, at + left_of(way) * (0.1 * off));
			along.push_back(sum / 9.0);
		}
		if (std::ranges::none_of(along, [](double const Grey) { return std::isnan(Grey); }))
			values.push_back(sleepers_in(along, step));
	}
	if (values.empty())
		return std::numeric_limits<double>::infinity();
	auto const middle{values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2)};
	std::ranges::nth_element(values, middle);
	return *middle;
}

namespace
{

// which tracks stay where furrows and the traces of wheels on the fields are forgotten
struct kept_tracks
{
	std::vector<track> const &tracks;
	std::vector<char> plain; // the sleepers of each show, or it needs none to
	std::vector<char> kept{plain};
	int count() const { return static_cast<int>(tracks.size()); }
	bool is_kept(int const Track) const { return Track >= 0 && kept[Track] != 0; }
	double distance(int const Track, glm::dvec2 const &Point) const
	{
		auto const &track{tracks[Track]};
		return track.axis.empty() ? std::numeric_limits<double>::infinity() : glm::distance(point_on(track, along_near(track, Point)).first, Point);
	}
	bool joined_to_kept(int const Track) const
	{
		if (is_kept(tracks[Track].from) || is_kept(tracks[Track].into))
			return true;
		for (int other = 0; other < count(); ++other)
			if (is_kept(other) && (tracks[other].from == Track || tracks[other].into == Track))
				return true;
		return false;
	}
	bool near_kept(glm::dvec2 const &Point) const
	{
		for (int other = 0; other < count(); ++other)
			if (is_kept(other) && distance(other, Point) < kFieldBeside)
				return true;
		return false;
	}
	bool beside_kept(int const Track) const
	{
		auto const &axis{tracks[Track].axis};
		auto const beside{std::ranges::count_if(axis, [this](photo_follow::point const &Point) { return near_kept(Point.position); })};
		return static_cast<double>(beside) > 0.3 * static_cast<double>(axis.size());
	}
	bool on_station(int const Track) const
	{
		auto const &middle{tracks[Track].axis[tracks[Track].axis.size() / 2].position};
		auto beside{0};
		for (int other = 0; other < count(); ++other)
			if (plain[other] != 0 && tracks[other].shape < 0 && distance(other, middle) < kStationWithin)
				++beside;
		return beside >= kStationTracks;
	}
	// what lies on a station stays, and what is joined to one which stays or runs beside it
	void spread()
	{
		auto changed{true};
		while (changed)
		{
			changed = false;
			for (int i = 0; i < count(); ++i)
				if (kept[i] == 0 && (on_station(i) || joined_to_kept(i) || beside_kept(i)))
				{
					kept[i] = 1;
					changed = true;
				}
		}
	}
};

} // namespace

int finder::forget_fields()
{
	std::vector<char> plain;
	for (auto const &track : m_tracks)
		plain.push_back(track.shape >= 0 || track.axis.size() < 2 || sleepers_plain(track) >= kSleepersPlain ? 1 : 0);
	kept_tracks stay{m_tracks, plain};
	stay.spread();
	auto forgotten{0};
	for (auto i = static_cast<int>(m_tracks.size()) - 1; i >= 0; --i)
		if (stay.kept[i] == 0)
		{
			forget(i, -1);
			++forgotten;
		}
	if (forgotten > 0)
		cover_all();
	return forgotten;
}

void finder::run_into_part(int const Track, int const Rest)
{
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
	{
		auto &other{m_tracks[i]};
		if (i == Track || i == Rest || other.axis.empty())
			continue;
		auto const nearer = [this, Track, Rest](glm::dvec2 const &Point) { return nearest_to(m_tracks[Rest].axis, Point) < nearest_to(m_tracks[Track].axis, Point); };
		if (other.from == Track && nearer(other.axis.front().position))
			other.from = Rest;
		if (other.into == Track && nearer(other.axis.back().position))
			other.into = Rest;
	}
}

int finder::part_at(int const Track, std::size_t const Upto, std::size_t const From, int const Met)
{
	auto &one{m_tracks[Track]};
	track rest;
	rest.axis.assign(one.axis.begin() + static_cast<std::ptrdiff_t>(From), one.axis.end());
	rest.from = Met;
	rest.into = one.into;
	one.axis.resize(Upto);
	one.into = Met;
	for (auto *part : {&rest, &one})
		if (part->axis.size() > 1)
			part->axis = joined(part->axis);
	auto const index{static_cast<int>(m_tracks.size())};
	m_tracks.push_back(rest);
	run_into_part(Track, index);
	return index;
}

int finder::cut_each(function_ref<bool(int)> const Part)
{
	auto cut{0};
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
		if (Part(i))
			++cut;
	for (auto i = static_cast<int>(m_tracks.size()) - 1; i >= 0; --i)
		if (m_tracks[i].axis.size() < 3)
			forget(i, -1);
	if (cut > 0)
		cover_all();
	return cut;
}

namespace
{

// the first point seen of a track from the one given on, its last one where none is; Bodies: one under vehicles or a train is seen too
std::size_t seen_from(std::vector<photo_follow::point> const &Axis, std::size_t const First, bool const Bodies)
{
	auto next{First};
	while (next + 1 < Axis.size() && Axis[next].led && (false == Bodies || (false == Axis[next].vehicle && false == Axis[next].train)))
		++next;
	return next;
}

// the track, long enough, which the two points of another one lie on either side of; -1 none
int crossed_between(std::vector<track> const &Tracks, int const Track, glm::dvec2 const &Before, glm::dvec2 const &After)
{
	auto const beside = [](track const &Other, glm::dvec2 const &Place) { return std::abs(Place.y) < 12.0 && Place.x > 1.0 && Place.x < Other.length() - 1.0; };
	for (int j = 0; j < static_cast<int>(Tracks.size()); ++j)
	{
		auto const &other{Tracks[j]};
		if (j == Track || other.length() < kGoesOn)
			continue;
		auto const first{place_by(other, Before, along_near(other, Before), 60.0)};
		if (auto const second{place_by(other, After, along_near(other, After), 60.0)}; first.y * second.y < 0.0 && beside(other, first) && beside(other, second))
			return j;
	}
	return -1;
}

// the branch which leaves a track within a stretch of it and runs along there from its end on; -1 none
int branch_within(std::vector<track> const &Tracks, int const Track, double const From, double const To)
{
	auto const &main{Tracks[Track]};
	for (int j = 0; j < static_cast<int>(Tracks.size()); ++j)
	{
		auto const &other{Tracks[j]};
		auto const at_start{other.from == Track};
		if (j == Track || other.axis.size() < 4 || at_start == (other.into == Track))
			continue;
		auto const end{at_start ? other.axis.front().position : other.axis.back().position};
		auto const place{place_by(main, end, along_near(main, end), 200.0)};
		auto const on{point_on(other, at_start ? kBlindEnds : other.length() - kBlindEnds).first};
		if (auto const further{place_by(main, on, along_near(main, on), 200.0)}; place.x > From - kBlindEnds && place.x < To + kBlindEnds && further.x > From && further.x < To && std::abs(place.y) < kBlindOff)
			return j;
	}
	return -1;
}

} // namespace

bool finder::part_crossing(int const Track)
{
	std::size_t first{1};
	while (first < m_tracks[Track].axis.size())
	{
		// from the last point seen to the next one
		auto const &axis{m_tracks[Track].axis};
		auto const next{seen_from(axis, first, false)};
		auto const &before{axis[first - 1]};
		auto const &after{axis[next]};
		if (auto const across{after.along - before.along < kUnseenAcross ? -1 : crossed_between(m_tracks, Track, before.position, after.position)}; across >= 0)
		{
			part_at(Track, first, next, across);
			return true;
		}
		first = next + 1;
	}
	return false;
}

int finder::cut_crossing()
{
	return cut_each([this](int const Track) { return part_crossing(Track); });
}

bool finder::vehicles_from(int const Track, std::size_t const Upto, double const Least)
{
	if (Upto < 4)
		return false;
	auto const whole{m_tracks[Track]};
	m_tracks[Track].axis.resize(Upto);
	auto const vehicles{vehicles_beyond(Track, true)};
	m_tracks[Track] = whole;
	return false == vehicles.empty() && glm::distance(vehicles.back().position, whole.axis[Upto - 1].position) > Least;
}

void finder::go_on_by(int const Track, int const Rest, int const Branch, glm::dvec2 const &Way)
{
	auto &on{m_tracks[Branch]};
	auto const at_start{on.from == Track || on.from == Rest};
	(at_start ? on.from : on.into) = -1;
	auto const out{at_start ? on.axis.front().direction : -on.axis.back().direction};
	auto const ahead{glm::dot(out, Way) > 0.0};
	if (auto const part{ahead ? Track : Rest}; m_tracks[part].axis.size() > 2)
		join(part, ahead, Branch, false == at_start, 0.0);
}

bool finder::part_blind(int const Track)
{
	std::size_t first{1};
	while (first < m_tracks[Track].axis.size())
	{
		auto const &axis{m_tracks[Track].axis};
		auto const next{seen_from(axis, first, true)};
		auto const from{axis[first - 1].along};
		auto const to{axis[next].along};
		if (auto const branch{to - from < kBlind ? -1 : branch_within(m_tracks, Track, from, to)}; branch >= 0 && false == vehicles_from(Track, first, 0.5 * (to - from)))
		{
			auto const way{axis[first - 1].direction};
			go_on_by(Track, part_at(Track, first, next, -1), branch, way);
			return true;
		}
		first = next + 1;
	}
	return false;
}

int finder::cut_blind()
{
	return cut_each([this](int const Track) { return part_blind(Track); });
}

double finder::seen_off(glm::dvec2 const &At, glm::dvec2 const &Way, int const One, int const Other) const
{
	auto nearest{kLedApart};
	for (auto const &by : kCellsAbout)
	{
		auto const cell{m_cells.find(cell_of(At + by))};
		if (cell == m_cells.end())
			continue;
		for (auto const &one : cell->second)
			if (one.track != One && one.track != Other && false == one.led && same_way(one.way, Way, kFrog))
				nearest = std::min(nearest, glm::distance(one.point, At));
	}
	return nearest;
}

bool finder::along_another(int const One, glm::dvec2 const &From, int const Other, glm::dvec2 const &To) const
{
	auto const gap{glm::distance(From, To)};
	if (gap < kNearEnds)
		return false;
	auto beside{0.0};
	auto merged{0.0};
	for (auto const on : stepped_below(0.5, gap, 1.0))
	{
		auto const nearest{seen_off(glm::mix(From, To, on / gap), (To - From) / gap, One, Other)};
		beside += nearest < kLedApart ? 1.0 : 0.0;
		merged += nearest < kMerged ? 1.0 : 0.0;
	}
	// or all of it on that track: two turnouts of it, tip to tip
	return beside > kBesideLong || merged > kAllMerged * gap;
}

bool finder::seen_beside(photo_follow::point const &Point, int const Itself) const
{
	for (auto const &by : kCellsAbout)
	{
		auto const cell{m_cells.find(cell_of(Point.position + by))};
		if (cell == m_cells.end())
			continue;
		for (auto const &one : cell->second)
		{
			auto const from{Point.position - one.point};
			if (auto const off{std::abs(glm::dot(from, left_of(one.way)))}; one.track != Itself && false == one.led && off > kMerged && off < kLedApart && std::abs(glm::dot(from, one.way)) < 0.8 && same_way(one.way, Point.direction, kFrog))
				return true;
		}
	}
	return false;
}

bool finder::part_led(int const Track)
{
	std::size_t first{1};
	while (first < m_tracks[Track].axis.size())
	{
		// all of it led: from the last point seen to the next one
		auto const &axis{m_tracks[Track].axis};
		auto next{first};
		auto beside{0.0};
		for (; next < axis.size() && axis[next].led; ++next)
			beside += seen_beside(axis[next], Track) ? axis[next].along - axis[next - 1].along : 0.0;
		if (beside > kBesideLong)
		{
			part_at(Track, first, next, -1);
			return true;
		}
		first = next + 1;
	}
	return false;
}

int finder::cut_led()
{
	return cut_each([this](int const Track) { return part_led(Track); });
}

int finder::other_beside(int const Track) const
{
	auto const &track{m_tracks[Track]};
	if (track.shape >= 0 || track.length() < kBesideLong)
		return -1;
	auto const along_all = [&track](photo_auto::track const &Other) {
		auto least{kLeastApart};
		auto most{-kLeastApart};
		auto near_by{std::ranges::min_element(Other.axis, {}, [&track](photo_follow::point const &One) { return glm::distance(One.position, track.axis.front().position); })->along};
		return std::ranges::all_of(track.axis, [&](photo_follow::point const &Point) {
			auto const place{place_by(Other, Point.position, near_by, 30.0)};
			near_by = place.x;
			least = std::min(least, place.y);
			most = std::max(most, place.y);
			return place.x > -1.0 && place.x < Other.length() + 1.0 && std::abs(place.y) < kLeastApart && most - least < kBesideAlike && same_way(point_on(Other, place.x).second, Point.direction, 4.0);
		});
	};
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
		if (i != Track && m_tracks[i].axis.size() > 1 && m_tracks[i].length() > track.length() && along_all(m_tracks[i]))
			return i;
	return -1;
}

namespace
{

// m from the first point to the last one
double length_of(std::vector<photo_follow::point> const &Axis)
{
	return Axis.back().along - Axis.front().along;
}

// on a row told already
bool lies_on(std::vector<photo_follow::point> const &Row, glm::dvec2 const &Place)
{
	return std::ranges::any_of(Row, [&Place](photo_follow::point const &Point) { return glm::distance(Point.position, Place) < 2.0 && std::abs(glm::dot(Place - Point.position, left_of(Point.direction))) < 0.3; });
}

// the row turned to run that way
void turn_to(photo_follow::row &Row, glm::dvec2 const &Way)
{
	auto &axis{Row.axis};
	if (glm::dot(axis.back().position - axis.front().position, Way) < 0.0)
	{
		auto const whole{axis.back().along};
		std::ranges::reverse(axis);
		std::ranges::for_each(Row.ends, [whole](double &End) { End = whole - End; });
		std::ranges::reverse(Row.ends);
	}
	axis = joined(axis);
}

// the vehicles alone left of a row: shorter than one is none, and what lies beyond it isn't told. How many metres of bodies there are
double keep_bodies(std::vector<photo_follow::point> &Axis)
{
	auto bodies{0.0};
	std::size_t upto{0};
	std::size_t start{0};
	while (start < Axis.size())
	{
		auto to{start};
		while (to + 1 < Axis.size() && Axis[to + 1].vehicle)
			++to;
		if (auto const length{Axis[to].along - Axis[start].along}; length >= kVehicleShort)
		{
			bodies += length;
			upto = to + 1;
		}
		else if (upto > 0 && Axis[start].along - Axis[upto - 1].along > kVehiclesApart)
			break;
		start = to + 1;
	}
	Axis.resize(upto);
	return bodies;
}

// each vehicle between two ends of its own: how far along the row the last one is told, from the first one's front on, as far as they
// follow one another; nothing where they aren't
std::optional<double> told_upto(std::vector<photo_follow::point> const &Axis, std::vector<double> const &Ends)
{
	auto const front{std::ranges::find_if(Ends, [&Axis](double const End) { return End > Axis.front().along - kVehicleEnd; })};
	// the front of the first may be hidden where several follow one another
	auto const many{length_of(Axis) > kRowMany * kVehicleLong};
	if (front == Ends.end() || *front > Axis.front().along + (many ? kVehicleLong : kVehicleEnd))
		return std::nullopt;
	auto told{*front};
	for (auto const end : std::ranges::subrange{front, Ends.end()})
	{
		if (end - told >= (many ? 2.0 : 1.0) * kVehicleLong)
			break;
		told = end;
	}
	if (told == *front)
		return std::nullopt;
	// a train by now: its flat wagons, empty, show no ends
	return many && told - *front > (kRowMany - 1.0) * kVehicleLong ? Axis.back().along : told;
}

// m a place lies aside of the way the end goes on, its bend taken on
double aside_of(open_end const &End, glm::dvec2 const &Place)
{
	auto const from{Place - End.point};
	return std::abs(glm::dot(from, left_of(End.tangent)) - 0.5 * End.bend * glm::dot(from, from));
}

// the row doesn't lie the way the end goes on. Several are no accident: on along any arc then, one alone by the way of the end
bool lies_off(std::vector<photo_follow::point> const &Axis, open_end const &End)
{
	auto const from_end{Axis.front().position - End.point};
	auto const away{glm::length(from_end)};
	auto const several{length_of(Axis) > 2.0 * kVehicleLong};
	auto const onward{glm::normalize(Axis[std::min<std::size_t>(5, Axis.size() - 1)].position - Axis.front().position)};
	if (several && away > 0.5 * kNearEnds)
		return std::abs(turn_between(End.tangent, from_end)) > glm::radians(kRowsTurn) || std::abs(turn_between(from_end, onward)) > glm::radians(kRowsTurn);
	if (auto const all{Axis.back().position - End.point}; false == several && std::abs(turn_between(End.tangent, all) - 0.5 * End.bend * glm::length(all)) > glm::radians(kVehicleStrays))
		return true;
	return aside_of(End, Axis.front().position) > kVehiclesAside + 0.2 + 1.5 * kVehiclesSpread * away || false == same_way(onward, turned(End.tangent, End.bend * away), 1.5 * kVehiclesTurn);
}

// the value so many fifths of them lie below
double fifth_of(std::vector<double> Values, std::size_t const Fifths)
{
	std::ranges::sort(Values);
	return Values.empty() ? 0.0 : Values[Values.size() * Fifths / 5];
}

// both edges of a row are clear but for a fifth of it, and it runs straight from place to place: hedges, eaves and platforms have neither
// all along. And it is no gap between two rows
bool plain_row(std::vector<photo_follow::point> const &Axis)
{
	std::vector<double> edges;
	std::vector<double> wides;
	std::vector<double> strays;
	for (auto const &point : Axis)
	{
		edges.push_back(point.edges);
		wides.push_back(point.wide);
	}
	for (std::size_t k = 2; k + 2 < Axis.size(); ++k)
		strays.push_back(std::abs(glm::dot(Axis[k].position - Axis[k - 2].position, left_of(glm::normalize(Axis[k + 2].position - Axis[k - 2].position)))));
	if (fifth_of(edges, 1) < kVehiclesClear || fifth_of(strays, 3) > kVehiclesStray || (length_of(Axis) < kVehicleLong && fifth_of(wides, 2) > kVehicleWide))
		return false;
	return 2 * std::ranges::count(Axis, true, &photo_follow::point::darker) <= static_cast<std::ptrdiff_t>(Axis.size());
}

} // namespace

bool finder::stands_on(photo_follow::point const &Point) const
{
	return covered(Point.position, Point.direction, kVehiclesOff, 20.0) >= 0;
}

bool finder::beside_tracks(std::vector<photo_follow::point> const &Row, glm::dvec2 const &End) const
{
	auto const alone{length_of(Row) < kVehicleLong};
	auto near_by{0};
	auto counted{0};
	for (auto const &point : Row)
		if (alone || glm::distance(point.position, End) > kThroat)
		{
			++counted;
			near_by += covered(point.position, point.direction, kVehiclesBeside, 8.0) >= 0 ? 1 : 0;
		}
	return 4 * near_by > counted;
}

std::vector<photo_follow::point> finder::row_beyond(int const Track, bool const Last, photo_follow::row const &Row, glm::dvec2 const &First) const
{
	auto const end{end_of(m_tracks[Track].axis, Track, Last)};
	auto axis{Row.axis};
	// from the end on, till another track
	auto from{std::ranges::min_element(axis, {}, [&First](photo_follow::point const &Point) { return glm::distance(Point.position, First); })};
	while (from != axis.begin() && glm::dot((from - 1)->position - end.point, end.tangent) > 1.0 && glm::distance((from - 1)->position, end.point) < glm::distance(from->position, end.point) && false == stands_on(*(from - 1)))
		--from;
	axis.erase(axis.begin(), from);
	axis.erase(std::ranges::find_if(axis, [this](photo_follow::point const &Point) { return stands_on(Point); }), axis.end());
	if (keep_bodies(axis) < kVehiclesLeast)
		return {};
	auto const told{told_upto(axis, Row.ends)};
	if (false == told.has_value())
		return {};
	std::erase_if(axis, [&told](photo_follow::point const &Point) { return Point.along > *told + kVehicleEnd; });
	// what runs into another track at its far end is the ground between the two, past the last vehicle
	while (false == axis.empty() && glm::distance(axis.back().position, end.point) > kThroat && covered(axis.back().position, axis.back().direction, kVehiclesBeside, 15.0) >= 0)
		axis.pop_back();
	if (axis.size() < 4 || length_of(axis) < kVehiclesLeast)
		return {};
	// the front of the first one, seen askew by what stands beside it, left out
	axis.erase(axis.begin(), std::ranges::find_if(axis, [&end](photo_follow::point const &Point) {
		           auto const away{glm::distance(Point.position, end.point)};
		           return away > kNearEnds || aside_of(end, Point.position) < 0.5 * kVehiclesAside + kVehiclesSpread * away;
	           }));
	// off the tracks beside it as far as another one lies; several but for the throat they begin in
	if (axis.size() < 5 || lies_off(axis, end) || false == plain_row(axis) || beside_tracks(axis, end.point))
		return {};
	return axis;
}

std::vector<photo_follow::point> finder::vehicles_beyond(int const Track, bool const Last) const
{
	auto const end{end_of(m_tracks[Track].axis, Track, Last)};
	// from several places on: the longest row
	std::vector<photo_follow::point> best;
	auto followed{0};
	for (auto const on : stepped_below(2.0, kVehiclesWithin, 3.0))
	{
		if (followed >= kRowsFollowed)
			break;
		auto const turn{std::clamp(end.bend, -kArcSharpest, kArcSharpest) * on};
		auto const way{turned(end.tangent, turn)};
		auto const at{end.point + turned(end.tangent, 0.5 * turn) * on};
		auto const first{photo_follow::body_near(m_photo, at, way, kVehiclesAside + kVehiclesSpread * on, kVehiclesTurn, kVehiclesEdges)};
		if (false == first.has_value() || covered(first->point, first->direction, kVehiclesOff, 20.0) >= 0)
			continue;
		// a vehicle's length of it before all of it is followed
		if (false == std::ranges::all_of(std::array{4.0, 8.0, 12.0}, [this, &first](double const On) { return photo_follow::body_near(m_photo, first->point + first->direction * On, first->direction, 0.5, 4.0, 0.8 * kVehiclesEdges, first->wide).has_value(); }))
			continue;
		if (lies_on(best, first->point) && length_of(best) > 4.0 * kVehicleLong)
			return best;
		++followed;
		auto row{photo_follow::follow_row(m_photo, *first, m_rails)};
		if (row.axis.size() < 4)
			continue;
		turn_to(row, way);
		if (auto const told{row_beyond(Track, Last, row, first->point)}; false == told.empty() && (best.empty() || length_of(told) > length_of(best) + 2.0))
			best = told;
	}
	return best;
}

std::vector<std::pair<int, bool>> finder::open_ends() const
{
	std::vector<std::pair<int, bool>> ends;
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
	{
		auto const &track{m_tracks[i]};
		if (track.shape >= 0 || track.axis.size() < 4)
			continue;
		for (auto const last : {false, true})
			if ((last ? track.into : track.from) < 0)
				ends.emplace_back(i, last);
	}
	return ends;
}

bool finder::go_along(int const Track, bool const Last, std::vector<photo_follow::point> const &Vehicles)
{
	// another one went along them meanwhile
	if (Vehicles.empty() || 2 * std::ranges::count_if(Vehicles, [this](photo_follow::point const &Point) { return stands_on(Point); }) > static_cast<std::ptrdiff_t>(Vehicles.size()))
		return false;
	auto const end{end_of(m_tracks[Track].axis, Track, Last)};
	auto &axis{m_tracks[Track].axis};
	if (false == Last)
		std::ranges::reverse(axis);
	auto const &first{Vehicles.front()};
	if (auto const from{first.position - end.point}; glm::length(from) < kLeanTold && false == axis.back().vehicle)
	{
		auto const on{glm::dot(from, end.tangent)};
		auto &told{m_leans.emplace_back()};
		told.at = first.position;
		told.left = left_of(end.tangent);
		told.off = glm::dot(from, told.left) - 0.5 * end.bend * on * on;
	}
	auto on_from{axis.back()};
	on_from.vehicle = false;
	auto const between{led_between(on_from, first.position)};
	axis.insert(axis.end(), between.begin(), between.end());
	axis.insert(axis.end(), Vehicles.begin(), Vehicles.end());
	if (false == Last)
		std::ranges::reverse(axis);
	axis = joined(axis);
	cover_all();
	return true;
}

std::optional<glm::dvec2> finder::leaning_at(glm::dvec2 const &Point) const
{
	glm::dvec2 leaning{0.0};
	auto told{0};
	for (int round = 0; round < 4; ++round)
	{
		glm::dmat2 sums{kLeanSure, 0.0, 0.0, kLeanSure};
		glm::dvec2 values{0.0};
		told = 0;
		for (auto const &one : m_leans)
		{
			if (glm::distance(one.at, Point) > kLeanAbout)
				continue;
			auto const off{one.off - glm::dot(leaning, one.left)};
			auto const weight{round == 0 ? 1.0 : 1.0 / (1.0 + off * off / (kLeanStrays * kLeanStrays))};
			sums += weight * glm::outerProduct(one.left, one.left);
			values += one.left * (weight * one.off);
			++told;
		}
		leaning = glm::inverse(sums) * values;
	}
	return told < kLeansLeast ? std::nullopt : std::optional{leaning};
}

int finder::lean_back()
{
	auto settled{0};
	for (auto &track : m_tracks)
	{
		auto any{false};
		for (auto &point : track.axis)
		{
			auto const leaning{point.vehicle ? leaning_at(point.position) : std::nullopt};
			if (false == leaning.has_value())
				continue;
			auto const left{left_of(point.direction)};
			point.position -= left * std::clamp(glm::dot(*leaning, left), -kLeanMost, kLeanMost);
			any = true;
		}
		if (false == any)
			continue;
		track.axis = joined(track.axis);
		++settled;
	}
	if (settled > 0)
		cover_all();
	return settled;
}

namespace
{

// how far to the left of a track nearer to the point than two tracks can lie; nothing where there is none
std::optional<double> beside_off(std::vector<track> const &Tracks, photo_follow::point const &Point, int const Itself)
{
	for (int j = 0; j < static_cast<int>(Tracks.size()); ++j)
	{
		auto const &other{Tracks[j]};
		if (j == Itself || other.length() < Tracks[Itself].length() * 0.3)
			continue;
		auto const along{along_near(other, Point.position)};
		if (glm::distance(point_on(other, along).first, Point.position) > kLeastApart + 10.0)
			continue;
		auto const place{place_by(other, Point.position, along, 30.0)};
		if (auto const way{point_on(other, place.x).second}; place.x > 1.0 && place.x < other.length() - 1.0 && std::abs(place.y) > kMerged && std::abs(place.y) < kLeastApart && same_way(way, Point.direction, 4.0))
			return glm::dot(way, Point.direction) > 0.0 ? place.y : -place.y;
	}
	return std::nullopt;
}

// the end of a track left out as far as it runs so beside another one, on the one side of it; false: it doesn't, or not for long enough
bool trim_end(std::vector<track> &Tracks, int const Track, bool const Last)
{
	auto axis{Tracks[Track].axis};
	if (Last)
		std::ranges::reverse(axis);
	auto const side{axis.empty() ? std::nullopt : beside_off(Tracks, axis.front(), Track)};
	if (false == side.has_value())
		return false;
	auto const upto{std::ranges::find_if(axis, [&Tracks, &side, Track](photo_follow::point const &Point) {
		auto const off{beside_off(Tracks, Point, Track)};
		return false == off.has_value() || *off * *side < 0.0;
	})};
	if (auto const count{upto - axis.begin()}; count < 3 || std::abs(axis[count - 1].along - axis[0].along) < kBesideLong || count + 3 > std::ssize(axis))
		return false;
	axis.erase(axis.begin(), upto);
	if (Last)
		std::ranges::reverse(axis);
	Tracks[Track].axis = joined(axis);
	(Last ? Tracks[Track].into : Tracks[Track].from) = -1;
	return true;
}

} // namespace

int finder::trim_beside()
{
	auto trimmed{0};
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
		for (auto const last : {false, true})
			if (trim_end(m_tracks, i, last))
				++trimmed;
	// all of a track so near another, longer one
	for (auto i = static_cast<int>(m_tracks.size()) - 1; i >= 0; --i)
		if (auto const other{other_beside(i)}; other >= 0)
		{
			forget(i, other);
			++trimmed;
		}
	if (trimmed > 0)
		cover_all();
	return trimmed;
}

namespace
{

// how far off the line from the one place along the track to the other one it lies at most
double off_chord(track const &Track, double const From, double const To)
{
	auto const first{std::max(0.0, From)};
	auto const last{std::min(Track.length(), To)};
	auto const start{point_on(Track, first).first};
	auto const chord{point_on(Track, last).first - start};
	auto const side{left_of(chord / std::max(1e-6, glm::length(chord)))};
	auto most{0.0};
	for (auto const along : stepped_below(first, last, 5.0))
		most = std::max(most, std::abs(glm::dot(point_on(Track, along).first - start, side)));
	return most;
}

// a part of a track, from one of its points to another one
struct stretch
{
	std::size_t from{0};
	std::size_t to{0};
};

// the longest stretch of a track which runs along another one, as one with it
stretch as_one_with(std::vector<photo_follow::point> const &Axis, track const &Other)
{
	auto const as_one = [&Other](photo_follow::point const &Point) {
		auto const place{place_by(Other, Point.position, along_near(Other, Point.position), 30.0)};
		return place.x > 0.0 && place.x < Other.length() && std::abs(place.y) < kAsOne && same_way(point_on(Other, place.x).second, Point.direction, kAsOneWay);
	};
	stretch longest;
	std::size_t first{0};
	while (first < Axis.size())
	{
		auto last{first};
		while (last < Axis.size() && as_one(Axis[last]))
			++last;
		if (last > first && Axis[last - 1].along - Axis[first].along > Axis[longest.to].along - Axis[longest.from].along)
			longest = {first, last - 1};
		first = last + 1;
	}
	return longest;
}

// m the track bends in and out more about that stretch of it than the other one does there
double bends_more(track const &Track, stretch const &Part, track const &Other)
{
	auto const &from{Track.axis[Part.from]};
	auto const &to{Track.axis[Part.to]};
	auto const [first, last]{std::minmax({along_near(Other, from.position), along_near(Other, to.position)})};
	return off_chord(Track, from.along - kAsOneAbout, to.along + kAsOneAbout) - off_chord(Other, first - kAsOneAbout, last + kAsOneAbout);
}

} // namespace

bool finder::part_merged_with(int const Track, int const Other)
{
	auto const &whole{m_tracks[Track]};
	auto const &other{m_tracks[Other]};
	if (Track == Other || whole.axis.size() < 3 || other.axis.size() < 3)
		return false;
	// the longest stretch along it, but where it begins or ends so
	auto const along{as_one_with(whole.axis, other)};
	auto const from{whole.axis[along.from].along};
	auto const to{whole.axis[along.to].along};
	auto const before{from >= kAsOneRest};
	auto const after{whole.length() - to >= kAsOneRest};
	if (to - from < kAsOneLong || (false == before && false == after))
		return false;
	// the other one goes straight on where this one bends in and out; or the shorter one of the two, where both do alike
	if (auto const bends{bends_more(whole, along, other)}; bends < -kAsOneBends || (bends <= kAsOneBends && whole.length() >= other.length()))
		return false;
	auto first{whole};
	auto second{whole};
	first.axis.resize(along.from + 1);
	first.into = Other;
	second.axis.erase(second.axis.begin(), second.axis.begin() + static_cast<std::ptrdiff_t>(along.to));
	second.from = Other;
	first.axis = joined(first.axis);
	second.axis = joined(second.axis);
	m_tracks[Track] = before ? first : second;
	if (before && after)
	{
		m_tracks.push_back(second);
		run_into_part(Track, static_cast<int>(m_tracks.size()) - 1);
	}
	return true;
}

int finder::part_merged()
{
	auto parted_ones{0};
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
	{
		if (m_tracks[i].shape >= 0)
			continue;
		auto other{0};
		while (other < static_cast<int>(m_tracks.size()))
		{
			auto const done{part_merged_with(i, other)};
			parted_ones += done ? 1 : 0;
			// once more along the same one, or another one
			other = done ? 0 : other + 1;
		}
	}
	if (parted_ones > 0)
		cover_all();
	return parted_ones;
}

void finder::join(int const One, bool const OneLast, int const Other, bool const OtherLast, double const Bend)
{
	auto const way{end_of(m_tracks[One].axis, One, OneLast).way};
	auto &one{m_tracks[One]};
	auto other{m_tracks[Other]};
	if (false == OneLast)
	{
		std::ranges::reverse(one.axis);
		std::swap(one.from, one.into);
	}
	if (OtherLast)
	{
		std::ranges::reverse(other.axis);
		std::swap(other.from, other.into);
	}
	auto const first{one.axis.back()};
	auto const next{other.axis.front()};
	// one of the two ran into the end of a third one there: that end runs into the two joined now
	for (auto const third : {one.into, other.from})
	{
		if (third < 0 || third == One || third == Other)
			continue;
		auto &met{m_tracks[third]};
		if (met.from < 0 && glm::distance(met.axis.front().position, first.position) < kNearEnds)
			met.from = One;
		else if (met.into < 0 && glm::distance(met.axis.back().position, first.position) < kNearEnds)
			met.into = One;
	}
	auto const gap{glm::distance(first.position, next.position)};
	// along the arc where it takes one: what it rises over the line between the ends
	auto const aside{left_of(gap > 0.0 ? (next.position - first.position) / gap : first.direction)};
	for (auto const on : stepped_below(5.0, gap - 2.5, 5.0))
	{
		auto between{first};
		between.position = glm::mix(first.position, next.position, on / gap) - aside * (0.5 * Bend * on * (gap - on));
		between.led = true;
		one.axis.push_back(between);
	}
	// what of the other one lies before the end of the first is there already, and two points at one place tell no way
	auto const beyond{std::ranges::find_if(other.axis, [&way, &first](photo_follow::point const &Point) { return glm::dot(Point.position - first.position, way) >= 2.5; })};
	one.axis.insert(one.axis.end(), beyond, other.axis.end());
	one.axis = joined(one.axis);
	one.into = other.into;
	forget(Other, One);
	cover_all();
}

namespace
{

// two ends of two tracks, and how badly the one goes on into the other
struct ends_met
{
	open_end one;
	open_end other;
	double cost{0.0};
};

// of all the ends the two which go on into each other best, but for those Hidden tells to have no track between them
std::optional<ends_met> best_met(std::vector<open_end> const &Ends, auto const &Hidden)
{
	std::optional<ends_met> best;
	for (std::size_t i = 0; i < Ends.size(); ++i)
		for (auto j = i + 1; j < Ends.size(); ++j)
		{
			if (Ends[i].track == Ends[j].track)
				continue;
			if (auto const cost{parted(Ends[i], Ends[j])}; cost.has_value() && (false == best.has_value() || *cost < best->cost) && Hidden(Ends[i], Ends[j]))
				best = {Ends[i], Ends[j], *cost};
		}
	return best;
}

} // namespace

int finder::connect()
{
	auto const hidden = [this](open_end const &One, open_end const &Other) { return false == along_another(One.track, One.point, Other.track, Other.point); };
	auto made{0};
	for (;;)
	{
		std::vector<open_end> ends;
		for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
			if (m_tracks[i].axis.size() > 1)
			{
				ends.push_back(end_of(m_tracks[i].axis, i, false));
				ends.push_back(end_of(m_tracks[i].axis, i, true));
			}
		auto const best{best_met(ends, hidden)};
		if (false == best.has_value())
			return made;
		join(best->one.track, best->one.last, best->other.track, best->other.last, best->cost >= kArcCost ? arc_between(best->one, best->other).value_or(0.0) : 0.0);
		++made;
	}
}

std::optional<finder::arm> finder::arm_of(slip const &Slip, glm::dvec2 const &Way) const
{
	std::optional<arm> best;
	std::size_t most{kArmPoints - 1};
	for (int i = 0; i < static_cast<int>(m_tracks.size()); ++i)
	{
		auto const &axis{m_tracks[i].axis};
		std::vector<std::pair<double, std::size_t>> there; // how far out, and which point
		for (std::size_t k = 0; k < axis.size(); ++k)
		{
			auto const from{axis[k].position - Slip.middle};
			auto const on{glm::dot(from, Way)};
			if (on > Slip.pattern.half + 1.0 && on < kArmTo && std::abs(glm::dot(from, left_of(Way))) < kArmOff + 0.02 * on && same_way(axis[k].direction, Way, 4.0))
				there.emplace_back(on, k);
		}
		if (there.size() <= most)
			continue;
		most = there.size();
		auto const [near_by, far_from]{std::ranges::minmax(there)};
		best = arm{i, near_by.second, far_from.second > near_by.second};
	}
	return best;
}

std::vector<photo_follow::point> finder::outer_part(arm const &Arm) const
{
	auto const &axis{m_tracks[Arm.track].axis};
	auto const from{axis.begin() + static_cast<std::ptrdiff_t>(Arm.first)};
	if (Arm.outwards)
		return {from, axis.end()};
	std::vector<photo_follow::point> result{axis.begin(), from + 1};
	std::ranges::reverse(result);
	for (auto &point : result)
		point.direction = -point.direction;
	return result;
}

std::optional<std::array<finder::arm, 4>> finder::arms_of(slip const &Slip) const
{
	std::array<arm, 4> arms;
	std::array const ways{-Slip.way, Slip.way, -Slip.across, Slip.across};
	for (std::size_t i = 0; i < arms.size(); ++i)
	{
		auto const found{arm_of(Slip, ways[i])};
		if (false == found.has_value())
			return std::nullopt;
		arms[i] = *found;
	}
	return arms;
}

track finder::led_straight(arm const &Before, arm const &Beyond) const
{
	auto const outer_link = [this](arm const &Arm) { return Arm.outwards ? m_tracks[Arm.track].into : m_tracks[Arm.track].from; };
	track result;
	result.from = outer_link(Before);
	result.into = outer_link(Beyond);
	result.axis = outer_part(Before);
	std::ranges::reverse(result.axis);
	for (auto &point : result.axis)
		point.direction = -point.direction;
	auto const second{outer_part(Beyond)};
	auto const from{result.axis.back()};
	auto const to{second.front().position};
	auto const gap{glm::distance(from.position, to)};
	for (auto const on : stepped_below(5.0, gap - 2.5, 5.0))
	{
		auto between{from};
		between.position = glm::mix(from.position, to, on / gap);
		between.direction = glm::normalize(to - from.position);
		result.axis.push_back(between);
	}
	result.axis.insert(result.axis.end(), second.begin(), second.end());
	result.axis = joined(result.axis);
	return result;
}

namespace
{

// what ran into one of the tracks used runs into the nearer one of the two made of them now, neither of these into itself
void link_to_nearer(std::vector<track> &Tracks, std::vector<int> const &Used, int const One, int const Other)
{
	auto const now = [&Tracks, &Used, One, Other](int &Link, glm::dvec2 const &End) {
		if (std::ranges::find(Used, Link) != Used.end())
			Link = nearest_to(Tracks[One].axis, End) <= nearest_to(Tracks[Other].axis, End) ? One : Other;
	};
	for (auto &track : Tracks)
	{
		if (track.axis.empty())
			continue;
		now(track.from, track.axis.front().position);
		now(track.into, track.axis.back().position);
	}
	for (auto const index : {One, Other})
		for (auto *link : {&Tracks[index].from, &Tracks[index].into})
			if (*link == index)
				*link = -1;
}

} // namespace

bool finder::lead_through(slip &Slip)
{
	// before and beyond along the main track, before and beyond along the crossing one
	auto const found{arms_of(Slip)};
	if (false == found.has_value())
		return false;
	auto const &arms{*found};
	if (arms[0].track == arms[1].track && arms[2].track == arms[3].track && arms[0].track != arms[2].track)
	{
		Slip.main = arms[0].track;
		return true;
	}
	std::vector<int> used;
	for (auto const &one : arms)
		if (std::ranges::find(used, one.track) == used.end())
			used.push_back(one.track);
	// what would be left out, but for what lies in the slip itself
	auto const whole{std::accumulate(used.begin(), used.end(), 0.0, [this](double const Sum, int const Track) { return Sum + m_tracks[Track].length(); })};
	auto kept{0.0};
	for (auto const &one : arms)
	{
		auto const part{outer_part(one)};
		if (part.size() < 2)
			return false;
		kept += std::abs(part.back().along - part.front().along);
	}
	if (whole - kept > kSlipLeftOut || kept > whole)
		return false;
	auto const main{led_straight(arms[0], arms[1])};
	auto const across{led_straight(arms[2], arms[3])};
	Slip.main = used.front();
	auto const other{used.size() > 1 ? used[1] : static_cast<int>(m_tracks.size())};
	if (used.size() < 2)
		m_tracks.emplace_back();
	m_tracks[Slip.main] = main;
	m_tracks[other] = across;
	link_to_nearer(m_tracks, used, Slip.main, other);
	// the ones whose parts went into the two
	std::vector<int> gone{used.begin() + std::min<std::ptrdiff_t>(2, static_cast<std::ptrdiff_t>(used.size())), used.end()};
	std::ranges::sort(gone, std::greater{});
	for (auto const index : gone)
	{
		forget(index, -1);
		if (Slip.main > index)
			--Slip.main;
	}
	cover_all();
	return true;
}

int finder::straighten(std::vector<trace_station::turnout_shape> const &Shapes, int const Preferred)
{
	auto changed{0};
	while (changed < kExchanges)
	{
		auto const all{turnouts(Shapes, Preferred)};
		auto const one{std::ranges::find_if(all, [this](turnout const &Turnout) { return Turnout.main != Turnout.branch && (goes_on(Turnout) || turns_off(Turnout)); })};
		if (one == all.end())
			break;
		exchange(*one);
		++changed;
	}
	return changed;
}

} // namespace photo_auto
