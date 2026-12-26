/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorKilometrage.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorTrack.hpp"

#include "world/Track.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <format>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <unordered_set>

namespace kilometrage
{

namespace
{

using geometry::plan_distance;
using geometry::plan_of;

std::string const kMark{"//$k"};
double const kReach{60000.0}; // m, of the tracks followed each way from a mark
double const kStep{2.0}; // m between the points of an axis
double const kOnAxis{12.0}; // m, of a mark from the axis of its line
double const kNear{6.0}; // m, of a mark from the track it stands on
double const kBetweenLow{3.0}; // m between the axes of the tracks of a double-track line
double const kBetweenHigh{6.5};
double const kCell{10.0}; // m, of the squares the track beside is sorted into
double const kApart{15.0}; // m between the tracks, of a double-track line on two formations
double const kBlend{100.0}; // m, the axis takes to go over from between the tracks to one of them
double const kLonger{1.0}; // m, of the track beside longer than the track of the line, for the axis to follow it
double const kDetour{20000.0}; // m, of the tracks followed each way from a via back onto the line

std::vector<mark> g_marks;
std::vector<via> g_vias;
state g_base; // as it was before the changes not yet in the undo history
bool g_changed{false};
bool g_loaded{false};
std::size_t g_edits{0};
std::map<std::string, std::optional<axis>, std::less<>> g_axes;
std::size_t g_revision{0};

void drop_axes()
{
	g_axes.clear();
	++g_revision;
}

using span = editor_track::route_span;

std::string word(std::string const &Text)
{
	return Text.empty() ? std::string{"-"} : Text;
}

// format of the lines, coordinates in the space of the file:
//   mark <line> <x y z> way <x z> km <km> [beyond <km>]
//   via <line> <x y z>
void store(scene::layer_handle const Layer)
{
	if (false == scene::Layers.valid(Layer))
		return;
	auto const &context{scene::Layers.layer(Layer).context_insert()};
	std::vector<std::string> lines;
	auto const heading = [&]() {
		if (lines.empty())
			lines.emplace_back("# kilometrage of the lines set in the track editor, the simulation skips these lines");
	};
	for (auto const &entry : g_marks)
	{
		if (entry.layer != Layer)
			continue;
		heading();
		auto const point{context.to_local(entry.point)};
		auto const ahead{context.to_local(entry.point + glm::dvec3{entry.way.x, 0.0, entry.way.y})};
		auto way{plan_of(ahead - point)};
		way = glm::length(way) > 1e-12 ? glm::normalize(way) : entry.way;
		auto text{format("mark %s %.4f %.4f %.4f way %.9f %.9f km %.3f", word(entry.line).c_str(), point.x, point.y, point.z, way.x, way.y, entry.km)};
		if (entry.beyond.has_value())
			text += format(" beyond %.3f", *entry.beyond);
		lines.push_back(text);
	}
	for (auto const &entry : g_vias)
	{
		if (entry.layer != Layer)
			continue;
		heading();
		auto const point{context.to_local(entry.point)};
		lines.push_back(format("via %s %.4f %.4f %.4f", word(entry.line).c_str(), point.x, point.y, point.z));
	}
	scene::Layers.mark(Layer, kMark, std::move(lines));
}

void changed(std::set<scene::layer_handle> const &Layers)
{
	g_changed = true;
	drop_axes();
	for (auto const layer : Layers)
		store(layer);
}

std::vector<span> flipped(std::vector<span> Spans)
{
	std::ranges::reverse(Spans);
	for (auto &entry : Spans)
		entry.forward = false == entry.forward;
	return Spans;
}

std::size_t index_of(std::vector<span> const &Spans, TTrack const *Track)
{
	auto const found{std::ranges::find_if(Spans, [&](span const &Entry) { return Entry.track == Track; })};
	return found == Spans.end() ? Spans.size() : static_cast<std::size_t>(found - Spans.begin());
}

// the run on from the end of the span the way it goes, along the main paths of the switches
std::vector<span> onward(span const &Last)
{
	auto const run{editor_track::run_route(*Last.track, kReach)};
	auto const at{index_of(run.spans, Last.track)};
	if (at == run.spans.size())
		return {};
	if (run.spans[at].forward == Last.forward)
		return {run.spans.begin() + at + 1, run.spans.end()};
	return flipped({run.spans.begin(), run.spans.begin() + at});
}

// the spans with each track once, the first time it comes
std::vector<span> once(std::vector<span> const &Spans)
{
	std::vector<span> result;
	std::unordered_set<TTrack const *> seen;
	for (auto const &entry : Spans)
		if (seen.insert(entry.track).second)
			result.push_back(entry);
	return result;
}

// the route runs along the track of the via, along the path of a switch it stands on
bool runs_by(editor_track::route const &Route, std::size_t const Via)
{
	int path{0};
	auto const *track{track_near(g_vias[Via].point, kNear, path)};
	return track != nullptr && std::ranges::any_of(Route.spans, [&](span const &Entry) { return Entry.track == track && Entry.path == path; });
}

std::vector<span> cut(std::vector<span> const &Spans, std::size_t const From, std::size_t const To)
{
	return {Spans.begin() + static_cast<std::ptrdiff_t>(From), Spans.begin() + static_cast<std::ptrdiff_t>(To)};
}

std::vector<span> joined(std::vector<std::vector<span>> const &Parts)
{
	std::vector<span> result;
	for (auto const &entry : Parts)
		result.insert(result.end(), entry.begin(), entry.end());
	return result;
}

// a run along the straight paths from the track of a via, against the route it is to come back onto
struct ViaRun
{
	std::vector<span> const &run;
	std::vector<span> const &route;

	// where on the route the span of the run is, as many as the route has for nowhere
	std::size_t on(std::size_t const Index) const { return index_of(route, run[Index].track); }
	std::optional<std::size_t> backBefore(std::size_t const At) const;
	std::optional<std::size_t> backAfter(std::size_t const At) const;
	std::vector<span> led(std::size_t const At) const;
};

std::optional<std::size_t> ViaRun::backBefore(std::size_t const At) const
{
	for (auto i = At; i-- > 0;)
		if (on(i) != route.size())
			return i;
	return std::nullopt;
}

std::optional<std::size_t> ViaRun::backAfter(std::size_t const At) const
{
	for (auto i = At + 1; i < run.size(); ++i)
		if (on(i) != route.size())
			return i;
	return std::nullopt;
}

// the route led along the run from its track At, empty when it doesn't come back onto it as it should
std::vector<span> ViaRun::led(std::size_t const At) const
{
	auto const low{backBefore(At)};
	auto const high{backAfter(At)};
	auto const part = [this](std::size_t const From, std::size_t const To) { return cut(run, From, To); };
	auto const head = [this](std::size_t const To) { return cut(route, 0, To); };
	auto const tail = [this](std::size_t const From) { return cut(route, From, route.size()); };
	if (low.has_value() && high.has_value())
	{
		auto const from{on(*low)};
		auto const to{on(*high)};
		if (from == to)
			return {};
		return from < to ? joined({head(from), part(*low, *high + 1), tail(to + 1)}) : joined({head(to), flipped(part(*low, *high + 1)), tail(from + 1)});
	}
	if (low.has_value())
	{
		auto const from{on(*low)};
		return run[*low].forward == route[from].forward ? joined({head(from), part(*low, run.size())}) : joined({flipped(part(*low, run.size())), tail(from + 1)});
	}
	if (high.has_value())
	{
		auto const to{on(*high)};
		return run[*high].forward == route[to].forward ? joined({part(0, *high + 1), tail(to + 1)}) : joined({head(to), flipped(part(0, *high + 1))});
	}
	return {};
}

// the route led along the tracks of the vias: from the track of each the run along the straight paths of the switches both ways
// back onto the route takes the place of the stretch of the route between where it comes back; where it comes back one way only,
// as at a junction, the route goes on along it from there
void through(editor_track::route &Route, std::vector<std::size_t> const &Vias)
{
	for (auto const index : Vias)
	{
		int path{0};
		auto *track{track_near(g_vias[index].point, kNear, path)};
		if (track == nullptr || runs_by(Route, index))
			continue;
		auto const run{editor_track::run_route(*track, kDetour, path)};
		auto const at{index_of(run.spans, track)};
		if (at == run.spans.size())
			continue;
		if (auto const spans{ViaRun{run.spans, Route.spans}.led(at)}; false == spans.empty())
			Route.spans = once(spans);
	}
}

double plan_gap(std::vector<editor_track::route_sample> const &Samples, glm::dvec3 const &Point)
{
	auto best{std::numeric_limits<double>::max()};
	for (auto const &sample : Samples)
		best = std::min(best, plan_distance(sample.position, Point));
	return best;
}

// the track beside the line: of each sample of the line the sample of it beside, where they run side by side
struct pairing
{
	editor_track::route route; // of the track beside
	std::vector<editor_track::route_sample> partner; // along the track beside, empty for none
	std::vector<int> match; // of each sample, -1 where the track beside isn't there
	std::vector<double> across; // to the sample beside, along the normal of the sample
};

// the squares of the plan with the samples in them
using SampleGrid = std::map<std::pair<long, long>, std::vector<std::size_t>>;

std::pair<long, long> cellOf(glm::dvec3 const &Point)
{
	return std::make_pair(static_cast<long>(std::floor(Point.x / kCell)), static_cast<long>(std::floor(Point.z / kCell)));
}

// the sample of the track beside found for a sample of the line, -1 for none
struct BesideSample
{
	int index{-1};
	double across{0.0};
	double along{std::numeric_limits<double>::max()};
};

// takes the one of the samples of a square which is the nearest along the line, if nearer than the one found so far
void searchCell(std::vector<std::size_t> const &Cell, std::vector<editor_track::route_sample> const &Partner, editor_track::route_sample const &Sample, BesideSample &Best)
{
	glm::dvec2 const normal{-Sample.direction.y, Sample.direction.x};
	for (auto const j : Cell)
	{
		auto const offset{plan_of(Partner[j].position) - plan_of(Sample.position)};
		auto const across{glm::dot(offset, normal)};
		auto const along{glm::dot(offset, Sample.direction)};
		if (std::abs(across) < kBetweenLow || std::abs(across) > kBetweenHigh || std::abs(along) >= kStep * 1.5 || std::abs(glm::dot(Sample.direction, Partner[j].direction)) <= 0.97 || std::abs(along) >= Best.along)
			continue;
		Best = {static_cast<int>(j), across, std::abs(along)};
	}
}

BesideSample sampleBeside(SampleGrid const &Grid, std::vector<editor_track::route_sample> const &Partner, editor_track::route_sample const &Sample)
{
	BesideSample best;
	auto const [cx, cz]{cellOf(Sample.position)};
	for (auto x = cx - 1; x <= cx + 1; ++x)
		for (auto z = cz - 1; z <= cz + 1; ++z)
			if (auto const found{Grid.find({x, z})}; found != Grid.end())
				searchCell(found->second, Partner, Sample, best);
	return best;
}

pairing pair_with(std::vector<editor_track::route_sample> const &Samples, TTrack &Beside, std::vector<std::size_t> const &Vias)
{
	pairing result;
	result.match.assign(Samples.size(), -1);
	result.across.assign(Samples.size(), 0.0);
	result.route = editor_track::run_route(Beside, kReach);
	through(result.route, Vias);
	result.partner = editor_track::sample_route(result.route, kStep);
	auto const &partner{result.partner};
	SampleGrid grid;
	for (std::size_t j = 0; j < partner.size(); ++j)
		grid[cellOf(partner[j].position)].push_back(j);
	for (std::size_t i = 0; i < Samples.size(); ++i)
	{
		auto const beside{sampleBeside(grid, partner, Samples[i])};
		result.match[i] = beside.index;
		result.across[i] = beside.across;
	}
	return result;
}

// the track beside comes back onto the line between the stretches it runs beside it, or both ways, as a track of a station or a
// passing loop does: not the other track
bool looped(pairing const &Pairs, std::unordered_set<TTrack const *> const &Own)
{
	auto low{Pairs.partner.size()};
	std::size_t high{0};
	for (auto const match : Pairs.match)
		if (match >= 0)
		{
			low = std::min(low, static_cast<std::size_t>(match));
			high = std::max(high, static_cast<std::size_t>(match));
		}
	auto const on_line = [&](editor_track::route_sample const &Sample) { return Sample.span < Pairs.route.spans.size() && Own.contains(Pairs.route.spans[Sample.span].track); };
	if (low >= Pairs.partner.size())
		return false;
	auto const first{Pairs.partner.begin() + static_cast<std::ptrdiff_t>(low)};
	auto const last{Pairs.partner.begin() + static_cast<std::ptrdiff_t>(high) + 1};
	return std::any_of(first, last, on_line) || (std::any_of(Pairs.partner.begin(), first, on_line) && std::any_of(last, Pairs.partner.end(), on_line));
}

// the track beside the line at the sample, on either side of it, of those the line doesn't run through and not tried yet
std::optional<pairing> pairAt(editor_track::route_sample const &At, std::vector<editor_track::route_sample> const &Samples, std::unordered_set<TTrack const *> const &Own, std::unordered_set<TTrack const *> &Tried, std::vector<std::size_t> const &Vias)
{
	glm::dvec2 const left{-At.direction.y, At.direction.x};
	for (auto const side : {1.0, -1.0})
	{
		auto const probe{plan_of(At.position) + left * (side * (kBetweenLow + kBetweenHigh) * 0.5)};
		auto *track{track_near({probe.x, At.position.y, probe.y}, 1.6)};
		if (track == nullptr || Own.contains(track) || false == Tried.insert(track).second)
			continue;
		auto result{pair_with(Samples, *track, Vias)};
		if (static_cast<double>(std::ranges::count_if(result.match, [](int const Match) { return Match >= 0; })) * kStep >= 100.0 && false == looped(result, Own))
			return result;
	}
	return std::nullopt;
}

// the track beside the line, looked for by the first mark and then every 500 m along the line: a track the line doesn't run
// through, the spacing of a double-track line away, beside it for 100 m at least
pairing pair_up(std::vector<editor_track::route_sample> const &Samples, editor_track::route const &Route, std::size_t const Origin, std::vector<std::size_t> const &Vias)
{
	std::unordered_set<TTrack const *> own;
	for (auto const &entry : Route.spans)
		own.insert(entry.track);
	std::unordered_set<TTrack const *> tried;
	auto const step{static_cast<std::size_t>(500.0 / kStep)};
	for (std::size_t k = 0; k * step < Samples.size(); ++k)
	{
		if (tried.size() >= 4)
			break;
		for (auto const way : {1, -1})
		{
			if (k == 0 && way < 0)
				continue;
			auto const index{static_cast<long>(Origin) + way * static_cast<long>(k * step)};
			if (index < 0 || index >= static_cast<long>(Samples.size()))
				continue;
			if (auto result{pairAt(Samples[static_cast<std::size_t>(index)], Samples, own, tried, Vias)})
				return std::move(*result);
		}
	}
	pairing none;
	none.match.assign(Samples.size(), -1);
	none.across.assign(Samples.size(), 0.0);
	return none;
}

glm::dvec3 shifted(glm::dvec3 const &Point, glm::dvec2 const &Direction, double const Offset)
{
	auto const planar{plan_of(Point) + glm::dvec2{-Direction.y, Direction.x} * Offset};
	return glm::dvec3{planar.x, Point.y, planar.y};
}

// from between the tracks over to one of them, within kBlend of the ends of the stretch apart
double eased(double const From, double const To, double const Low, double const High)
{
	return From < To ? Low * (1.0 - std::clamp(From / kBlend, 0.0, 1.0)) : High * (1.0 - std::clamp(To / kBlend, 0.0, 1.0));
}

// the tracks apart between the samples a and b of the line: the track beside from the sample by a to the one by b, turned along the line
struct ApartStretch
{
	std::size_t a;
	std::size_t b;
	std::vector<editor_track::route_sample> beside;
	std::vector<double> along; // of the track beside
	double ownLength;
	double besideLength;

	glm::dvec3 atShare(double const Share) const;
};

// the point of the track beside by the share of its length
glm::dvec3 ApartStretch::atShare(double const Share) const
{
	auto const target{Share * besideLength};
	auto const next{std::min<std::size_t>(beside.size() - 1, static_cast<std::size_t>(std::ranges::lower_bound(along, target) - along.begin()))};
	if (next == 0)
		return beside.front().position;
	auto const span{along[next] - along[next - 1]};
	return glm::mix(beside[next - 1].position, beside[next].position, span > 1e-9 ? (target - along[next - 1]) / span : 0.0);
}

struct AxisComposer
{
	axis &result;
	std::vector<editor_track::route_sample> const &samples;
	pairing const &pairs;
	std::optional<axis::side> pending{};
	std::vector<double> shares{};

	double half(std::size_t const Index) const { return pairs.across[Index] * 0.5; }
	void emit(glm::dvec3 const &Point, glm::dvec2 const &Direction);
	// the axis by the sample of the line, off it to the left
	void emitBy(editor_track::route_sample const &Sample, double const Offset) { emit(shifted(Sample.position, Sample.direction, Offset), Sample.direction); }
	void closeSide();
	ApartStretch stretchOf(std::size_t const A, std::size_t const B) const;
	bool together(ApartStretch const &Stretch) const;
	void layBetween(std::size_t const A, std::size_t const B, double const Length);
	void layApart(ApartStretch const &Stretch);
	void compose(std::vector<std::size_t> const &Matched);
};

void AxisComposer::emit(glm::dvec3 const &Point, glm::dvec2 const &Direction)
{
	result.chainage.push_back(result.points.empty() ? 0.0 : result.chainage.back() + plan_distance(result.points.back(), Point));
	result.points.push_back(Point);
	result.directions.push_back(Direction);
}

// the stretch apart ends where the axis has come to
void AxisComposer::closeSide()
{
	if (false == pending.has_value())
		return;
	pending->to = result.chainage.back();
	for (auto const share : shares)
		pending->chainage.push_back(pending->from + share * (pending->to - pending->from));
	result.sides.push_back(std::move(*pending));
	pending.reset();
}

ApartStretch AxisComposer::stretchOf(std::size_t const A, std::size_t const B) const
{
	auto const ja{pairs.match[A]};
	auto const jb{pairs.match[B]};
	std::vector<editor_track::route_sample> beside;
	for (auto j = ja; j != jb; j += ja < jb ? 1 : -1)
	{
		auto entry{pairs.partner[static_cast<std::size_t>(j)]};
		if (ja > jb)
			entry.direction = -entry.direction;
		beside.push_back(entry);
	}
	beside.push_back(pairs.partner[static_cast<std::size_t>(jb)]);
	if (ja > jb)
		beside.back().direction = -beside.back().direction;
	std::vector along{0.0};
	for (std::size_t q = 1; q < beside.size(); ++q)
		along.push_back(along.back() + plan_distance(beside[q - 1].position, beside[q].position));
	auto const own_length{samples[B].chainage - samples[A].chainage};
	auto const beside_length{along.back()};
	return {A, B, std::move(beside), std::move(along), own_length, beside_length};
}

// spread a little, as through a station: between them still
bool AxisComposer::together(ApartStretch const &Stretch) const
{
	auto widest{0.0};
	for (auto i = Stretch.a + 1; i < Stretch.b; ++i)
		widest = std::max(widest, plan_distance(samples[i].position, Stretch.atShare((samples[i].chainage - samples[Stretch.a].chainage) / Stretch.ownLength)));
	return widest <= kApart || Stretch.ownLength < 1e-6 || Stretch.besideLength < 1e-6;
}

void AxisComposer::layBetween(std::size_t const A, std::size_t const B, double const Length)
{
	for (auto i = A + 1; i < B; ++i)
	{
		auto const t{(samples[i].chainage - samples[A].chainage) / Length};
		emitBy(samples[i], half(A) + (half(B) - half(A)) * t);
	}
}

// the axis along the longer track, the other one a side of it
void AxisComposer::layApart(ApartStretch const &Stretch)
{
	auto const a{Stretch.a};
	auto const b{Stretch.b};
	auto const &beside{Stretch.beside};
	auto const &along{Stretch.along};
	auto const own_length{Stretch.ownLength};
	auto const beside_length{Stretch.besideLength};
	pending = axis::side{};
	shares.clear();
	pending->from = result.chainage.back();
	if (beside_length > own_length + kLonger)
	{
		for (std::size_t q = 1; q + 1 < beside.size(); ++q)
			emitBy(beside[q], -eased(along[q], beside_length - along[q], half(a), half(b)));
		pending->length = own_length;
		for (auto i = a + 1; i < b; ++i)
		{
			pending->points.push_back(samples[i].position);
			pending->along.push_back(samples[i].chainage - samples[a].chainage);
			shares.push_back(pending->along.back() / own_length);
		}
	}
	else
	{
		for (auto i = a + 1; i < b; ++i)
			emitBy(samples[i], eased(samples[i].chainage - samples[a].chainage, samples[b].chainage - samples[i].chainage, half(a), half(b)));
		pending->length = beside_length;
		for (std::size_t q = 1; q + 1 < beside.size(); ++q)
		{
			pending->points.push_back(beside[q].position);
			pending->along.push_back(along[q]);
			shares.push_back(along[q] / beside_length);
		}
	}
}

void AxisComposer::compose(std::vector<std::size_t> const &Matched)
{
	auto const first{Matched.front()};
	for (std::size_t i = 0; i < first; ++i)
		emitBy(samples[i], half(first) * std::clamp(1.0 - (samples[first].chainage - samples[i].chainage) / kBlend, 0.0, 1.0));
	for (std::size_t k = 0; k < Matched.size(); ++k)
	{
		auto const a{Matched[k]};
		emitBy(samples[a], half(a));
		closeSide();
		if (k + 1 == Matched.size() || Matched[k + 1] == a + 1)
			continue;
		if (auto const stretch{stretchOf(a, Matched[k + 1])}; together(stretch))
			layBetween(stretch.a, stretch.b, stretch.ownLength);
		else
			layApart(stretch);
	}
	auto const last{Matched.back()};
	for (auto i = last + 1; i < samples.size(); ++i)
		emitBy(samples[i], half(last) * std::clamp(1.0 - (samples[i].chainage - samples[last].chainage) / kBlend, 0.0, 1.0));
}

// the axis: between the tracks where they run side by side, along the longer one where they part and come together again
// (PKP GK-1 6.1.12), the other one getting the km by the share of its length, on the track of the line where the other one ends
void compose(axis &Result, std::vector<editor_track::route_sample> const &Samples, pairing const &Pairs)
{
	AxisComposer composer{Result, Samples, Pairs};
	std::vector<std::size_t> matched;
	for (std::size_t i = 0; i < Samples.size(); ++i)
		if (Pairs.match[i] >= 0)
			matched.push_back(i);
	if (matched.empty())
	{
		for (auto const &entry : Samples)
			composer.emit(entry.position, entry.direction);
		return;
	}
	Result.between = true;
	composer.compose(matched);
}

// the marks, or the vias, of the line
template <typename Entry_> std::vector<std::size_t> indicesOf(std::vector<Entry_> const &Entries, std::string_view const Line)
{
	std::vector<std::size_t> result;
	for (std::size_t index = 0; index < Entries.size(); ++index)
		if (Entries[index].line == Line)
			result.push_back(index);
	return result;
}

// the sample nearest to the point
std::size_t originOf(std::vector<editor_track::route_sample> const &Samples, glm::dvec3 const &Point)
{
	std::size_t origin{0};
	auto nearest{std::numeric_limits<double>::max()};
	for (std::size_t i = 0; i < Samples.size(); ++i)
		if (auto const distance{plan_distance(Samples[i].position, Point)}; distance < nearest)
		{
			nearest = distance;
			origin = i;
		}
	return origin;
}

// a line being led by its marks and vias
struct LineCourse
{
	std::vector<std::size_t> const &own; // the marks
	std::vector<TTrack *> const &tracks; // of the marks
	std::vector<std::size_t> const &passes; // the vias
	editor_track::route route{};
	std::vector<editor_track::route_sample> samples{};
	pairing pairs{};

	std::size_t firstAway(std::set<std::size_t> const &Tried) const;
	void turn(std::size_t const At, editor_track::route const &Found);
	void lead(TTrack *First, glm::dvec3 const &Origin);
};

// the first mark the line and the track beside it lead away from, of those not tried yet; as many as there are for none
std::size_t LineCourse::firstAway(std::set<std::size_t> const &Tried) const
{
	std::size_t away{own.size()};
	for (std::size_t k = 0; k < own.size() && away == own.size(); ++k)
		if (tracks[k] != nullptr && false == Tried.contains(k) && plan_gap(samples, g_marks[own[k]].point) > kOnAxis && plan_gap(pairs.partner, g_marks[own[k]].point) > kOnAxis)
			away = k;
	return away;
}

// the line turned at the track At of its route onto the route found to a mark, and on from it
void LineCourse::turn(std::size_t const At, editor_track::route const &Found)
{
	std::vector<span> spans;
	if (Found.spans.front().forward == route.spans[At].forward)
	{
		spans.assign(route.spans.begin(), route.spans.begin() + At);
		spans.insert(spans.end(), Found.spans.begin(), Found.spans.end());
		auto const more{onward(Found.spans.back())};
		spans.insert(spans.end(), more.begin(), more.end());
	}
	else
	{
		spans = flipped(onward(Found.spans.back()));
		auto const back{flipped(Found.spans)};
		spans.insert(spans.end(), back.begin(), back.end());
		spans.insert(spans.end(), route.spans.begin() + At + 1, route.spans.end());
	}
	route.spans = once(spans);
}

// the marks the main paths of the switches lead away from: the line goes their way
void LineCourse::lead(TTrack *First, glm::dvec3 const &Origin)
{
	std::set<std::size_t> tried;
	for (std::size_t round = 0; round <= own.size(); ++round)
	{
		samples = editor_track::sample_route(route, kStep);
		// the track beside goes along the vias the line doesn't
		std::vector<std::size_t> beside;
		std::ranges::copy_if(passes, std::back_inserter(beside), [this](std::size_t const Via) { return false == runs_by(route, Via); });
		pairs = pair_up(samples, route, originOf(samples, Origin), beside);
		auto const away{firstAway(tried)};
		if (away == own.size())
			return;
		tried.insert(away);
		editor_track::route found;
		if (std::string error; false == editor_track::find_route(First, tracks[away], found, error) || found.spans.size() < 2)
			continue;
		auto const at{index_of(route.spans, First)};
		if (at == route.spans.size())
			return;
		turn(at, found);
		through(route, passes);
	}
}

// the marks of the line at their places along the axis, those too far from it apart
void anchorMarks(axis &Result, std::vector<std::size_t> const &Own)
{
	for (auto const index : Own)
	{
		axis::anchor anchor;
		anchor.mark = index;
		anchor.chainage = chainage_at(Result, g_marks[index].point, anchor.gap);
		if (anchor.gap > kOnAxis)
		{
			Result.astray.push_back(index);
			continue;
		}
		anchor.before = g_marks[index].km;
		anchor.after = g_marks[index].beyond.value_or(g_marks[index].km);
		Result.anchors.push_back(anchor);
	}
}

// the km rise the way the marks grow, the way the only one says
int growthOf(axis const &Axis)
{
	auto const &low{Axis.anchors.front()};
	if (auto const &high{Axis.anchors.back()}; Axis.anchors.size() > 1 && std::abs(high.before - low.before) > 1e-6)
		return high.before > low.before ? 1 : -1;
	return glm::dot(g_marks[low.mark].way, direction_on(Axis, low.chainage)) >= 0.0 ? 1 : -1;
}

std::optional<axis> build(std::string const &Line)
{
	auto const own{indicesOf(g_marks, Line)};
	if (own.empty())
		return std::nullopt;
	std::vector<TTrack *> tracks;
	for (auto const index : own)
		tracks.push_back(track_near(g_marks[index].point, kNear));
	auto const start{std::ranges::find_if(tracks, [](TTrack const *Track) { return Track != nullptr; })};
	if (start == tracks.end())
		return std::nullopt;
	auto *first{*start};
	auto const first_mark{own[static_cast<std::size_t>(start - tracks.begin())]};
	auto const passes{indicesOf(g_vias, Line)};
	LineCourse course{own, tracks, passes};
	auto const &route{course.route};
	auto const &pairs{course.pairs};
	course.route = editor_track::run_route(*first, kReach);
	through(course.route, passes);
	if (route.spans.empty())
		return std::nullopt;
	course.lead(first, g_marks[first_mark].point);
	if (course.samples.size() < 2)
		return std::nullopt;
	axis result;
	result.line = Line;
	compose(result, course.samples, pairs);
	for (auto const &entry : route.spans)
		result.paths.emplace_back(entry.track, entry.path);
	auto const paired{std::ranges::any_of(pairs.match, [](int const Match) { return Match >= 0; })};
	if (paired)
		for (auto const &entry : pairs.route.spans)
			result.paths.emplace_back(entry.track, entry.path);
	for (auto const index : passes)
		if (false == runs_by(route, index) && (false == paired || false == runs_by(pairs.route, index)))
			result.blocked.push_back(index);
	anchorMarks(result, own);
	if (result.anchors.empty())
		return std::nullopt;
	std::ranges::sort(result.anchors, [](axis::anchor const &A, axis::anchor const &B) { return A.chainage < B.chainage; });
	result.growth = growthOf(result);
	return result;
}

} // namespace

void reset()
{
	g_marks.clear();
	g_vias.clear();
	g_base = {};
	drop_axes();
	g_changed = false;
	g_loaded = false;
}

namespace
{

// what goes on after the keyword of a line, in the space of the file
std::optional<via> readVia(std::istringstream &Line, scene::layer_context const &Context)
{
	via entry;
	glm::dvec3 point{0.0};
	Line >> entry.line >> point.x >> point.y >> point.z;
	if (Line.fail() || entry.line.empty())
		return std::nullopt;
	entry.point = Context.to_world(point);
	return entry;
}

std::optional<mark> readMark(std::istringstream &Line, scene::layer_context const &Context)
{
	std::string keyword;
	mark entry;
	glm::dvec3 point{0.0};
	glm::dvec2 way{0.0, 1.0};
	Line >> entry.line >> point.x >> point.y >> point.z >> keyword >> way.x >> way.y >> keyword >> entry.km;
	if (Line.fail() || entry.line.empty() || false == std::isfinite(entry.km))
		return std::nullopt;
	while (Line >> keyword)
		if (keyword == "beyond")
		{
			double beyond{0.0};
			if (Line >> beyond)
				entry.beyond = beyond;
		}
	entry.point = Context.to_world(point);
	entry.way = plan_of(Context.to_world(point + glm::dvec3{way.x, 0.0, way.y}) - entry.point);
	entry.way = glm::length(entry.way) > 1e-12 ? glm::normalize(entry.way) : glm::dvec2{0.0, 1.0};
	return entry;
}

void readLine(std::string const &Text, scene::layer_handle const Layer, scene::layer_context const &Context)
{
	std::istringstream line{Text};
	std::string keyword;
	line >> keyword;
	if (keyword == "via")
	{
		if (auto entry{readVia(line, Context)})
		{
			entry->layer = Layer;
			g_vias.push_back(std::move(*entry));
		}
	}
	else if (keyword == "mark")
	{
		if (auto entry{readMark(line, Context)})
		{
			entry->layer = Layer;
			g_marks.push_back(std::move(*entry));
		}
	}
}

} // namespace

void load()
{
	if (g_loaded || scene::Layers.empty())
		return;
	g_loaded = true;
	g_marks.clear();
	g_vias.clear();
	drop_axes();
	for (auto const layer : scene::Layers.marked_layers(kMark))
	{
		auto const &context{scene::Layers.layer(layer).context_insert()};
		for (auto const &text : scene::Layers.marked(layer, kMark))
			readLine(text, layer, context);
	}
	g_base = current();
	g_changed = false;
	if (false == g_marks.empty())
		WriteLog(std::format("Editor: {} kilometrage mark(s) and {} via(s) read from the scenery", g_marks.size(), g_vias.size()), logtype::generic);
}

std::vector<mark> const &marks()
{
	load();
	return g_marks;
}

std::vector<via> const &vias()
{
	load();
	return g_vias;
}

state current()
{
	return {g_marks, g_vias};
}

void put(mark Entry)
{
	load();
	auto const *track{track_near(Entry.point, kNear)};
	Entry.layer = track != nullptr ? alignment_store::layer_of(*track) : scene::Layers.active();
	if (false == scene::Layers.valid(Entry.layer))
		Entry.layer = 1;
	auto const layer{Entry.layer};
	g_marks.push_back(std::move(Entry));
	changed({layer});
}

void change(std::size_t const Index, mark Entry)
{
	load();
	if (Index >= g_marks.size())
		return;
	Entry.layer = g_marks[Index].layer;
	g_marks[Index] = std::move(Entry);
	changed({g_marks[Index].layer});
}

void remove(std::size_t const Index)
{
	load();
	if (Index >= g_marks.size())
		return;
	auto const layer{g_marks[Index].layer};
	g_marks.erase(g_marks.begin() + static_cast<std::ptrdiff_t>(Index));
	changed({layer});
}

void put(via Entry)
{
	load();
	int path{0};
	auto const *track{track_near(Entry.point, kNear, path)};
	Entry.layer = track != nullptr ? alignment_store::layer_of(*track) : scene::Layers.active();
	if (false == scene::Layers.valid(Entry.layer))
		Entry.layer = 1;
	auto const layer{Entry.layer};
	g_vias.push_back(std::move(Entry));
	changed({layer});
}

void remove_via(std::size_t const Index)
{
	load();
	if (Index >= g_vias.size())
		return;
	auto const layer{g_vias[Index].layer};
	g_vias.erase(g_vias.begin() + static_cast<std::ptrdiff_t>(Index));
	changed({layer});
}

std::optional<state> take_changes()
{
	if (false == g_changed)
		return std::nullopt;
	auto before{std::move(g_base)};
	g_base = current();
	g_changed = false;
	return before;
}

void settle()
{
	g_base = current();
	g_changed = false;
}

void restore(state State)
{
	std::set<scene::layer_handle> layers;
	for (auto const *list : {&g_marks, &State.marks})
		for (auto const &entry : *list)
			layers.insert(entry.layer);
	for (auto const *list : {&g_vias, &State.vias})
		for (auto const &entry : *list)
			layers.insert(entry.layer);
	g_marks = std::move(State.marks);
	g_vias = std::move(State.vias);
	changed(layers);
	settle();
}

void follow(std::size_t const Edits)
{
	if (Edits == g_edits)
		return;
	g_edits = Edits;
	drop_axes();
}

std::size_t revision()
{
	return g_revision;
}

std::vector<std::string> lines()
{
	load();
	std::vector<std::string> result;
	for (auto const &entry : g_marks)
		if (std::ranges::find(result, entry.line) == result.end())
			result.push_back(entry.line);
	std::ranges::sort(result);
	return result;
}

axis const *axis_of(std::string const &Line)
{
	load();
	auto found{g_axes.find(Line)};
	if (found == g_axes.end())
		found = g_axes.try_emplace(Line, build(Line)).first;
	return found->second.has_value() ? &*found->second : nullptr;
}

double km_on(axis const &Axis, double const Chainage)
{
	auto const &anchors{Axis.anchors};
	if (anchors.empty())
		return 0.0;
	auto const growth{static_cast<double>(Axis.growth)};
	// the km of an anchor on the side of the lower chainage, and of the higher one
	auto const lower = [&](axis::anchor const &Anchor) { return Axis.growth > 0 ? Anchor.before : Anchor.after; };
	auto const higher = [&](axis::anchor const &Anchor) { return Axis.growth > 0 ? Anchor.after : Anchor.before; };
	if (Chainage <= anchors.front().chainage)
		return lower(anchors.front()) - growth * (anchors.front().chainage - Chainage) / 1000.0;
	if (Chainage >= anchors.back().chainage)
		return higher(anchors.back()) + growth * (Chainage - anchors.back().chainage) / 1000.0;
	auto const next{std::ranges::upper_bound(anchors, Chainage, {}, &axis::anchor::chainage)};
	auto const &to{*next};
	auto const &from{*std::prev(next)};
	auto const span{to.chainage - from.chainage};
	if (span < 1e-6)
		return higher(from);
	return higher(from) + (lower(to) - higher(from)) * (Chainage - from.chainage) / span;
}

double km_on(axis const &Axis, axis::side const &Side, double const Along)
{
	auto const low{km_on(Axis, Side.from + 1e-6)};
	auto const high{km_on(Axis, Side.to - 1e-6)};
	auto const length{Side.length};
	if (length < 1e-6 || Side.to - Side.from < 1e-6)
		return low;
	// along the rising km: from the km the stretch starts at, the irregular hectometre before the one it ends at
	auto const rising{Axis.growth > 0};
	auto const start{rising ? low : high};
	auto const end{rising ? high : low};
	auto const s{std::clamp(rising ? Along : length - Along, 0.0, length)};
	auto const scale{std::abs(end - start) / ((Side.to - Side.from) / 1000.0)}; // km of the axis to a km of the scenery
	auto const regular{start + scale * length / 1000.0};
	auto const last{(std::ceil(std::min(regular, end) * 10.0 - 1e-9) - 1.0) / 10.0};
	if (end <= start || last <= start || scale <= 1e-9)
		return start + (end - start) * s / length;
	auto const at{(last - start) / scale * 1000.0};
	if (s <= at || at >= length)
		return start + scale * s / 1000.0;
	return last + (end - last) * (s - at) / (length - at);
}

double chainage_of(axis const &Axis, glm::dvec3 const &Point, double &Gap)
{
	Gap = std::numeric_limits<double>::max();
	auto result{0.0};
	auto const point{plan_of(Point)};
	for (std::size_t i = 1; i < Axis.points.size(); ++i)
	{
		auto const a{plan_of(Axis.points[i - 1])};
		auto const along{plan_of(Axis.points[i]) - a};
		auto const length2{glm::dot(along, along)};
		auto const t{length2 > 1e-12 ? std::clamp(glm::dot(point - a, along) / length2, 0.0, 1.0) : 0.0};
		if (auto const gap{glm::distance(point, a + along * t)}; gap < Gap)
		{
			Gap = gap;
			result = Axis.chainage[i - 1] + (Axis.chainage[i] - Axis.chainage[i - 1]) * t;
		}
	}
	return result;
}

double chainage_at(axis const &Axis, glm::dvec3 const &Point, double &Gap)
{
	auto result{chainage_of(Axis, Point, Gap)};
	auto const point{plan_of(Point)};
	for (auto const &entry : Axis.sides)
		for (std::size_t i = 1; i < entry.points.size(); ++i)
		{
			auto const a{plan_of(entry.points[i - 1])};
			auto const along{plan_of(entry.points[i]) - a};
			auto const length2{glm::dot(along, along)};
			auto const t{length2 > 1e-12 ? std::clamp(glm::dot(point - a, along) / length2, 0.0, 1.0) : 0.0};
			if (auto const gap{glm::distance(point, a + along * t)}; gap < Gap)
			{
				Gap = gap;
				result = entry.chainage[i - 1] + (entry.chainage[i] - entry.chainage[i - 1]) * t;
			}
		}
	return result;
}

glm::dvec3 point_on(axis const &Axis, double const Chainage)
{
	if (Axis.points.empty())
		return glm::dvec3{0.0};
	auto const after{std::ranges::lower_bound(Axis.chainage, Chainage)};
	if (after == Axis.chainage.begin())
		return Axis.points.front();
	if (after == Axis.chainage.end())
		return Axis.points.back();
	auto const i{static_cast<std::size_t>(after - Axis.chainage.begin())};
	auto const step{Axis.chainage[i] - Axis.chainage[i - 1]};
	return glm::mix(Axis.points[i - 1], Axis.points[i], step > 1e-9 ? (Chainage - Axis.chainage[i - 1]) / step : 0.0);
}

glm::dvec2 direction_on(axis const &Axis, double const Chainage)
{
	if (Axis.directions.empty())
		return {0.0, 1.0};
	auto const after{std::ranges::lower_bound(Axis.chainage, Chainage)};
	auto const i{std::min(Axis.directions.size() - 1, static_cast<std::size_t>(after - Axis.chainage.begin()))};
	return Axis.directions[i];
}

bool km_at(std::string const &Line, glm::dvec3 const &Point, double &Km, double const Reach)
{
	auto const *found{axis_of(Line)};
	if (found == nullptr)
		return false;
	double gap{0.0};
	auto const chainage{chainage_of(*found, Point, gap)};
	auto const point{plan_of(Point)};
	axis::side const *apart{nullptr};
	auto along{0.0};
	for (auto const &entry : found->sides)
		for (std::size_t i = 1; i < entry.points.size(); ++i)
		{
			auto const a{plan_of(entry.points[i - 1])};
			auto const ab{plan_of(entry.points[i]) - a};
			auto const length2{glm::dot(ab, ab)};
			auto const t{length2 > 1e-12 ? std::clamp(glm::dot(point - a, ab) / length2, 0.0, 1.0) : 0.0};
			if (auto const distance{glm::distance(point, a + ab * t)}; distance < gap)
			{
				gap = distance;
				apart = &entry;
				along = entry.along[i - 1] + (entry.along[i] - entry.along[i - 1]) * t;
			}
		}
	if (gap > Reach)
		return false;
	Km = apart != nullptr ? km_on(*found, *apart, along) : km_on(*found, chainage);
	return true;
}

std::string line_at(glm::dvec3 const &Point, double const Reach)
{
	std::string result;
	auto nearest{Reach};
	for (auto const &line : lines())
		if (auto const *found{axis_of(line)}; found != nullptr)
		{
			double gap{0.0};
			chainage_at(*found, Point, gap);
			if (gap < nearest)
			{
				nearest = gap;
				result = line;
			}
		}
	return result;
}

int growth_at(std::string const &Line, glm::dvec3 const &Point, glm::dvec2 const &Way, double const Reach)
{
	auto const *found{axis_of(Line)};
	if (found == nullptr)
		return 0;
	double gap{0.0};
	auto const chainage{chainage_at(*found, Point, gap)};
	if (gap > Reach)
		return 0;
	return glm::dot(direction_on(*found, chainage) * static_cast<double>(found->growth), Way) >= 0.0 ? 1 : -1;
}

namespace
{

// the hectometres along the points of a line or of a track running apart from it, Km and Chainage: of the points; none across a jump
void addHectometres(std::vector<hectometre> &Result, std::vector<double> const &Jumps, std::vector<glm::dvec3> const &Points, std::vector<double> const &Km, std::vector<double> const &Chainage)
{
	for (std::size_t i = 1; i < Points.size(); ++i)
	{
		auto const from{std::min(Chainage[i - 1], Chainage[i])};
		if (auto const to{std::max(Chainage[i - 1], Chainage[i])}; std::ranges::any_of(Jumps, [from, to](double const Jump) { return Jump >= from - 1e-6 && Jump <= to + 1e-6; }))
			continue;
		auto const k0{Km[i - 1]};
		auto const k1{Km[i]};
		if (std::abs(k1 - k0) < 1e-9)
			continue;
		auto way{plan_of(Points[i] - Points[i - 1])};
		way = glm::length(way) > 1e-9 ? glm::normalize(way) : glm::dvec2{0.0, 1.0};
		auto const first{static_cast<int>(std::floor(std::min(k0, k1) * 10.0 + 1e-9)) + 1};
		auto const last{static_cast<int>(std::floor(std::max(k0, k1) * 10.0 + 1e-9))};
		for (auto number = first; number <= last && number < first + 10; ++number)
			Result.emplace_back(glm::mix(Points[i - 1], Points[i], (number / 10.0 - k0) / (k1 - k0)), k1 > k0 ? way : -way, number);
	}
}

} // namespace

std::vector<hectometre> hectometres(axis const &Axis)
{
	std::vector<hectometre> result;
	std::vector<double> jumps;
	for (auto const &anchor : Axis.anchors)
		if (std::abs(anchor.after - anchor.before) >= 1e-6)
			jumps.push_back(anchor.chainage);
	// at a jump the post of the km on from it, as the posts of a line built anew begin there, else of the km the jump is reached at
	for (auto const &anchor : Axis.anchors)
	{
		if (std::abs(anchor.after - anchor.before) < 1e-6)
			continue;
		auto const round = [](double const Km) { return std::abs(Km * 10.0 - std::round(Km * 10.0)) < 1e-4; };
		auto const km{round(anchor.after) ? anchor.after : anchor.before};
		if (round(km))
			result.emplace_back(point_on(Axis, anchor.chainage), direction_on(Axis, anchor.chainage) * static_cast<double>(Axis.growth), static_cast<int>(std::lround(km * 10.0)));
	}
	std::vector<double> km;
	for (auto const chainage : Axis.chainage)
		km.push_back(km_on(Axis, chainage));
	addHectometres(result, jumps, Axis.points, km, Axis.chainage);
	for (auto const &side : Axis.sides)
	{
		km.clear();
		for (auto const distance : side.along)
			km.push_back(km_on(Axis, side, distance));
		addHectometres(result, jumps, side.points, km, side.chainage);
	}
	return result;
}

TTrack *track_near(glm::dvec3 const &Point, double const Reach)
{
	TTrack *best{nullptr};
	auto nearest{Reach};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 1) == 0 || false == editor_track::is_supported(*track) || track->m_paths.empty())
			continue;
		auto const &ends{track->m_paths.front().points};
		if (auto const chord{plan_distance(ends[segment_data::point::start], ends[segment_data::point::end])}; std::min(plan_distance(ends[segment_data::point::start], Point), plan_distance(ends[segment_data::point::end], Point)) > chord * 0.8 + nearest + 1.0)
			continue;
		auto const on{editor_track::point_at(*track, editor_track::nearest_parameter(*track, Point))};
		if (auto const distance{plan_distance(on, Point)}; distance < nearest)
		{
			nearest = distance;
			best = track;
		}
	}
	return best;
}

int path_near(TTrack const &Track, glm::dvec3 const &Point, glm::dvec3 &On)
{
	int result{0};
	auto nearest{std::numeric_limits<double>::max()};
	On = Point;
	for (int path = 0; path < static_cast<int>(Track.m_paths.size()); ++path)
	{
		geometry::bezier const curve{Track.m_paths[path]};
		auto previous{curve.point(0.0)};
		for (int i = 1; i <= 64; ++i)
		{
			auto const next{curve.point(i / 64.0)};
			auto const ab{plan_of(next - previous)};
			auto const length2{glm::dot(ab, ab)};
			auto const t{length2 > 1e-12 ? std::clamp(glm::dot(plan_of(Point - previous), ab) / length2, 0.0, 1.0) : 0.0};
			auto const at{glm::mix(previous, next, t)};
			// where the paths of a switch run together, the first one
			if (auto const distance{plan_distance(at, Point)}; distance < nearest - 1e-3)
			{
				nearest = distance;
				result = path;
				On = at;
			}
			previous = next;
		}
	}
	return result;
}

TTrack *track_near(glm::dvec3 const &Point, double const Reach, int &Path)
{
	TTrack *best{nullptr};
	auto nearest{Reach};
	Path = 0;
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 1) == 0 || false == editor_track::is_supported(*track) || track->m_paths.empty())
			continue;
		auto const &ends{track->m_paths.front().points};
		if (auto const chord{plan_distance(ends[segment_data::point::start], ends[segment_data::point::end])}; std::min(plan_distance(ends[segment_data::point::start], Point), plan_distance(ends[segment_data::point::end], Point)) > chord * 0.8 + nearest + 1.0)
			continue;
		glm::dvec3 on{0.0};
		auto const path{path_near(*track, Point, on)};
		if (auto const distance{plan_distance(on, Point)}; distance < nearest)
		{
			nearest = distance;
			best = track;
			Path = path;
		}
	}
	return best;
}

std::string text(double const Km)
{
	auto result{format("%.3f", Km)};
	std::ranges::replace(result, '.', ',');
	return result;
}

} // namespace kilometrage
