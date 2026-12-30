/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/scenerymerge.h"

#include <algorithm>
#include <array>
#include <bitset>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <limits>
#include <ranges>
#include <set>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include <glm/gtx/component_wise.hpp>

#include "utilities/Logs.h"
#include "utilities/functionref.h"
#include "utilities/transparenthash.h"
#include "utilities/utilities.h"
#include "world/scenarioindex.h"
#include "world/scenerymergeground.h"
#include "world/scenerymergescene.h"
#include "world/worldlogiccache.h"
#include "world/worldsource.h"
#include "world/worldsourcecatenary.h"
#include "world/worldsourceevents.h"
#include "world/worldsourcepaths.h"
#include "world/worldsourcescenario.h"
#include "world/worldsourcescenery.h"
#include "world/worldsourcetracks.h"

namespace scenery_merge {

namespace {

using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Group;
using world_source_record::Piece;
using world_source_record::Record;
using world_source_record::Value;

// a line of tracks both sceneries have lies this near in the two, and runs the same way
constexpr double sameTrackWidth{2.5};
constexpr double sameTrackHeight{4.0};
constexpr double sameTrackTurn{0.985};
// the size of the squares the land of a scenery is told by, the reach of a track's own, and how far the nearer track is looked for
constexpr double landCell{50.0};
constexpr int trackLand{2};
// what is really covered by the ground of a scenery is told by the middles of squares of this size, so many along that of the land
constexpr double coverCell{5.0};
constexpr int coverCells{10};
constexpr double ownerCell{25.0};
constexpr double ownerReach{2000.0};
// a gap between two ends facing each other is joined up to this long
constexpr double longestGap{250.0};
constexpr double joinedEnds{0.02};
// half the side of the square of the region (EU07_REGIONSIDESECTIONCOUNT sections)
constexpr double regionReach{250000.0};

std::uint64_t cellKey(double const x, double const z, double const size) {
	auto const column{static_cast<std::int32_t>(std::floor(x / size))};
	auto const row{static_cast<std::int32_t>(std::floor(z / size))};
	return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(column)) << 32) | static_cast<std::uint32_t>(row);
}

double across(glm::dvec3 const &left, glm::dvec3 const &right) {
	return std::hypot(left.x - right.x, left.z - right.z);
}

glm::dvec2 heading(glm::dvec3 const &direction) {
	auto const length{std::hypot(direction.x, direction.z)};
	return length > 0.0 ? glm::dvec2{direction.x / length, direction.z / length} : glm::dvec2{0.0};
}

// ---- where the tracks are

// the pieces of the axes of the tracks by the squares they run through, to find what runs along a place
class AxisIndex {
public:
	void Add(TrackLine const &line) {
		for (std::size_t point = 0; point + 1 < line.points.size(); ++point) {
			auto const &from{line.points[point]};
			auto const &to{line.points[point + 1]};
			m_cells[cellKey(from.x, from.z, cell)].emplace_back(from, to);
			if (cellKey(to.x, to.z, cell) != cellKey(from.x, from.z, cell))
				m_cells[cellKey(to.x, to.z, cell)].emplace_back(from, to);
		}
	}
	// the height of the track along the place running the same way (either) within the reach over it; none without one
	std::optional<double> Along(glm::dvec3 const &place, glm::dvec2 const &way, double const reach) const {
		std::optional<double> height;
		auto nearest{reach};
		for (int around = 0; around < 9; ++around) {
			auto const found{m_cells.find(cellKey(place.x + cell * (around % 3 - 1), place.z + cell * (around / 3 - 1), cell))};
			if (found == m_cells.end())
				continue;
			for (auto const &[from, to] : found->second) {
				auto const run{to - from};
				auto const length{run.x * run.x + run.z * run.z};
				if (length <= 0.0 || std::abs(glm::dot(heading(run), way)) < sameTrackTurn)
					continue;
				auto const at{std::clamp(((place.x - from.x) * run.x + (place.z - from.z) * run.z) / length, 0.0, 1.0)};
				auto const point{from + run * at};
				if (auto const distance{across(point, place)}; distance <= nearest) {
					nearest = distance;
					height = point.y;
				}
			}
		}
		return height;
	}

private:
	// longer than the pieces of an axis (linePoints()), so that a piece reaches no further than the squares next to its ends
	static constexpr double cell{25.0};
	std::unordered_map<std::uint64_t, std::vector<std::pair<glm::dvec3, glm::dvec3>>> m_cells;
};

// how far the nearest track is
class TrackDistance {
public:
	void Add(TrackLine const &line) {
		for (auto const &point : line.points)
			m_cells[cellKey(point.x, point.z, cell)].emplace_back(point.x, point.z);
	}
	// the largest double past the reach
	double To(double const x, double const z) const {
		auto nearest{std::numeric_limits<double>::max()};
		auto const rings{static_cast<int>(ownerReach / cell)};
		for (int ring = 0; ring <= rings; ++ring) {
			if (nearest <= (ring - 1) * cell)
				break;
			ringDistance(x, z, ring, nearest);
		}
		return nearest <= ownerReach ? nearest : std::numeric_limits<double>::max();
	}

private:
	void ringDistance(double const x, double const z, int const ring, double &nearest) const {
		for (int row = -ring; row <= ring; ++row) {
			auto const step{std::abs(row) == ring || ring == 0 ? 1 : 2 * ring};
			for (int column = -ring; column <= ring; column += step)
				cellDistance(x, z, cellKey(x + column * cell, z + row * cell, cell), nearest);
		}
	}
	void cellDistance(double const x, double const z, std::uint64_t const key, double &nearest) const {
		auto const found{m_cells.find(key)};
		if (found == m_cells.end())
			return;
		for (auto const &point : found->second)
			nearest = std::min(nearest, std::hypot(point.x - x, point.y - z));
	}

	static constexpr double cell{100.0};
	std::unordered_map<std::uint64_t, std::vector<glm::dvec2>> m_cells;
};

// ---- one of the two as the merge takes it apart

struct Side {
	Scene scene;
	std::vector<char> dropped;
	// the squares it has land in: triangles, and the surroundings of its tracks
	std::unordered_set<std::uint64_t> land;
	// where its terrain covers the ground in the squares the other one has land in too
	std::unordered_map<std::uint64_t, std::bitset<coverCells * coverCells>> covered;
	AxisIndex axes;
	TrackDistance distance;
	// its heightmap terrain, none without one
	std::optional<Ground> ground;

	bool Kept(std::size_t const item) const { return dropped[item] == 0; }
	// the square of the ground the place is in, within that of the land
	static std::size_t CoverPlace(double const x, double const z) {
		auto const within{[](double const value) { return std::clamp(static_cast<int>(std::floor((value - std::floor(value / landCell) * landCell) / coverCell)), 0, coverCells - 1); }};
		return static_cast<std::size_t>(within(z) * coverCells + within(x));
	}
	bool Covers(double const x, double const z) const {
		auto const found{covered.find(cellKey(x, z, landCell))};
		return found != covered.end() && found->second.test(CoverPlace(x, z));
	}
};

Record const *aloneRecord(Item const &item) {
	return false == item.opaque && item.pieces->size() <= 2 && item.pieces->back().record.has_value() ? &*item.pieces->back().record : nullptr;
}

std::vector<Piece> withRecord(Item const &item, Record record) {
	auto pieces{*item.pieces};
	pieces.back().record = std::move(record);
	return pieces;
}

void addLand(Side &side, glm::dvec3 const &low, glm::dvec3 const &high) {
	// a backdrop is no land
	if (constexpr double largest{2000.0}; high.x - low.x > largest || high.z - low.z > largest)
		return;
	auto const cellOf{[](double const value) { return static_cast<int>(std::floor(value / landCell)); }};
	for (auto column{cellOf(low.x)}; column <= cellOf(high.x); ++column) {
		for (auto row{cellOf(low.z)}; row <= cellOf(high.z); ++row)
			side.land.insert(cellKey(column * landCell, row * landCell, landCell));
	}
}

// calls Visit with the corners of each triangle of the vertices of a shape, in the scenery, and the place of its first vertex; those of a
// strip or a fan as threes of vertices one after another, near enough for the squares they cover
template <class Visit_> void eachTriangle(Item const &item, Record const &record, Visit_ const &visit) {
	auto const &numbers{record.values[FieldAt(record, "vertices")].numbers};
	auto const stride{world_source_scenery::ShapeVertexNumbers()};
	auto const corner{[&item, &numbers, stride](std::size_t const vertex) { return item.location.Vertex({numbers[vertex * stride], numbers[vertex * stride + 1], numbers[vertex * stride + 2]}); }};
	auto const list{world_source_record::FormOf(record)->name == "triangles"};
	for (std::size_t vertex = 0; (vertex + 3) * stride <= numbers.size(); vertex += list ? 3 : 1)
		visit(std::array{corner(vertex), corner(vertex + 1), corner(vertex + 2)}, vertex);
}

Record const *aloneShape(Item const &item) {
	auto const *record{aloneRecord(item)};
	return record != nullptr && record->type == world_source_scenery::shape_tag && world_source_record::FormOf(*record) != nullptr ? record : nullptr;
}

void findLand(Side &side) {
	for (auto const &item : side.scene.items) {
		if (auto const *record{aloneShape(item)}; record != nullptr)
			eachTriangle(item, *record, [&side](std::array<glm::dvec3, 3> const &corners, std::size_t) {
				addLand(side, glm::min(corners[0], glm::min(corners[1], corners[2])), glm::max(corners[0], glm::max(corners[1], corners[2])));
			});
	}
	for (auto const &line : side.scene.lines) {
		glm::dvec3 const reach{trackLand * landCell, 0.0, trackLand * landCell};
		for (auto const &point : line.points)
			addLand(side, point - reach, point + reach);
	}
}

// how far a triangle goes on the plan, twice its area; next to none for an upright one (a wall, a row of trees)
double planArea(std::array<glm::dvec3, 3> const &corners) {
	auto const first{corners[1] - corners[0]};
	auto const second{corners[2] - corners[0]};
	return first.x * second.z - first.z * second.x;
}
constexpr double uprightArea{0.02};

// calls Visit with the middle of each square of the ground in the triangle, until it returns false; Within: the squares of the land to look
// in. returns: how many it was called with
std::size_t eachMiddle(std::array<glm::dvec3, 3> const &corners, function_ref<bool(double, double)> const within, function_ref<bool(double, double)> const visit) {
	auto const area{planArea(corners)};
	auto const low{glm::min(corners[0], glm::min(corners[1], corners[2]))};
	auto const high{glm::max(corners[0], glm::max(corners[1], corners[2]))};
	auto const inside{[&corners, area](double const x, double const z) {
		for (std::size_t corner = 0; corner < 3; ++corner) {
			auto const &from{corners[corner]};
			auto const &to{corners[(corner + 1) % 3]};
			if (((to.x - from.x) * (z - from.z) - (to.z - from.z) * (x - from.x)) * area < 0.0)
				return false;
		}
		return true;
	}};
	auto const square{[&low, &high, &inside, visit](double const left, double const bottom, std::size_t &count) {
		for (int place = 0; place < coverCells * coverCells; ++place) {
			auto const x{left + (place % coverCells + 0.5) * coverCell};
			auto const row{place / coverCells};
			auto const z{bottom + (row + 0.5) * coverCell};
			if (x < low.x || x > high.x || z < low.z || z > high.z || false == inside(x, z)) // NOSONAR(cpp:S2259) low and high are locals which outlive the lambda
				continue;
			++count;
			if (false == visit(x, z))
				return false;
		}
		return true;
	}};
	std::size_t count{0};
	auto const columns{static_cast<int>(std::floor(high.x / landCell) - std::floor(low.x / landCell)) + 1};
	auto const rows{static_cast<int>(std::floor(high.z / landCell) - std::floor(low.z / landCell)) + 1};
	for (int number = 0; number < columns * rows; ++number) {
		auto const left{(std::floor(low.x / landCell) + number % columns) * landCell};
		auto const row{number / columns};
		auto const bottom{(std::floor(low.z / landCell) + row) * landCell};
		if (within(left, bottom) && false == square(left, bottom, count))
			break;
	}
	return count;
}

// the ground of the side where the other one has land too: a backdrop is none
void findCovered(Side &side, Side const &other) {
	constexpr double largest{2000.0};
	auto const shared{[&other](double const x, double const z) { return other.land.contains(cellKey(x, z, landCell)); }};
	for (auto const &item : side.scene.items) {
		auto const *record{aloneShape(item)};
		if (record == nullptr)
			continue;
		eachTriangle(item, *record, [&side, &shared](std::array<glm::dvec3, 3> const &corners, std::size_t) {
			if (auto const span{glm::max(corners[0], glm::max(corners[1], corners[2])) - glm::min(corners[0], glm::min(corners[1], corners[2]))}; std::max(span.x, span.z) > largest || std::abs(planArea(corners)) < uprightArea)
				return;
			eachMiddle(corners, shared, [&side](double const x, double const z) {
				side.covered[cellKey(x, z, landCell)].set(Side::CoverPlace(x, z));
				return true;
			});
		});
	}
}

struct Box {
	glm::dvec3 low{std::numeric_limits<double>::max()};
	glm::dvec3 high{std::numeric_limits<double>::lowest()};
	void Add(glm::dvec3 const &point) {
		low = glm::min(low, point);
		high = glm::max(high, point);
	}
	bool Empty() const { return low.x > high.x; }
};

Box boxOf(Scene const &scene) {
	Box box;
	for (auto const &line : scene.lines) {
		for (auto const &point : line.points)
			box.Add(point);
	}
	return box;
}

// ---- the tracks both have

// the part of a line the other scenery has, from its start and from its end (points in a row), and all of it
struct Shared {
	std::size_t ahead{0};
	std::size_t behind{0};
	std::size_t all{0};
};
Shared sharedPart(TrackLine const &line, AxisIndex const &other) {
	std::vector<bool> same(line.points.size(), false);
	for (std::size_t point = 0; point < line.points.size(); ++point) {
		auto const next{std::min(point + 1, line.points.size() - 1)};
		auto const way{heading(line.points[next] - line.points[next - 1])};
		auto const height{other.Along(line.points[point], way, sameTrackWidth)};
		same[point] = height.has_value() && std::abs(*height - line.points[point].y) < sameTrackHeight;
	}
	Shared shared;
	shared.all = static_cast<std::size_t>(std::ranges::count(same, true));
	shared.ahead = static_cast<std::size_t>(std::ranges::find(same, false) - same.begin());
	shared.behind = static_cast<std::size_t>(std::ranges::find(same | std::views::reverse, false) - same.rbegin());
	return shared;
}

// a path from the place on it to the place, its numbers in the fields of a path (the points of control from its ends)
void cutPath(Group &path, double const from, double const to) {
	auto const point{[&path](std::size_t const at) { return glm::dvec3{NumberOf(path[at].items.front(), nullptr), NumberOf(path[at + 1].items.front(), nullptr), NumberOf(path[at + 2].items.front(), nullptr)}; }};
	auto const start{point(0)};
	auto const end{point(10)};
	auto const first{point(4)};
	auto const second{point(7)};
	std::array<glm::dvec3, 4> made{};
	if (first == glm::dvec3{0.0} && second == glm::dvec3{0.0}) {
		made[0] = glm::mix(start, end, from);
		made[3] = glm::mix(start, end, to);
	}
	else {
		Path const whole{start, start + first, end + second, end};
		auto const way{[&whole](double const at) {
			auto const rest{1.0 - at};
			return (whole[1] - whole[0]) * (3.0 * rest * rest) + (whole[2] - whole[1]) * (6.0 * rest * at) + (whole[3] - whole[2]) * (3.0 * at * at);
		}};
		made[0] = PathPoint(whole, from);
		made[3] = PathPoint(whole, to);
		made[1] = way(from) * ((to - from) / 3.0);
		made[2] = way(to) * ((from - to) / 3.0);
	}
	auto const roll{glm::dvec2{NumberOf(path[3].items.front(), nullptr), NumberOf(path[13].items.front(), nullptr)}};
	auto const put{[&path](std::size_t const at, glm::dvec3 const &value) {
		for (int axis = 0; axis < 3; ++axis)
			path[at + static_cast<std::size_t>(axis)] = world_source_record::RealValue(value[axis]);
	}};
	put(0, made[0]);
	put(4, made[1]);
	put(7, made[2]);
	put(10, made[3]);
	path[3] = world_source_record::RealValue(glm::mix(roll.x, roll.y, from));
	path[13] = world_source_record::RealValue(glm::mix(roll.x, roll.y, to));
}

// whether the item is a plain track of its own, whose path can be cut
bool plainTrack(Item const &item) {
	auto const *record{aloneRecord(item)};
	return record != nullptr && IsRail(*record) && world_source_record::FormOf(*record)->name == "normal";
}

void cutTrack(Side &side, std::size_t const line, double const from, double const to) {
	auto &drawn{side.scene.lines[line]};
	auto &item{side.scene.items[drawn.item]};
	auto record{*aloneRecord(item)};
	auto &path{record.values[FieldAt(record, "path")].groups.front()};
	cutPath(path, from, to);
	if (auto &length{record.values[FieldAt(record, "length")]}; false == length.items.empty())
		length = world_source_record::RealValue(NumberOf(length.items.front(), nullptr) * (to - from));
	auto const whole{PathsOf(record, item.location, nullptr).front()};
	auto const parts{std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(static_cast<double>(drawn.points.size() - 1) * (to - from))))};
	drawn.points.clear();
	for (std::size_t part = 0; part <= parts; ++part)
		drawn.points.push_back(PathPoint(whole, static_cast<double>(part) / static_cast<double>(parts)));
	Scene::SetPieces(item, withRecord(item, std::move(record)));
}

// the tracks of the side the other one has left out, one which goes on past them cut there
void leaveSharedTracks(Side &side, Side const &other, Report &report) {
	std::unordered_map<std::size_t, std::pair<std::size_t, std::size_t>> shares;
	for (std::size_t line = 0; line < side.scene.lines.size(); ++line) {
		auto const &drawn{side.scene.lines[line]};
		auto const shared{sharedPart(drawn, other.axes)};
		if (shared.all == 0)
			continue;
		if (auto const last{drawn.points.size() - 1}; shared.all <= last && plainTrack(side.scene.items[drawn.item]) && shared.ahead + shared.behind == shared.all && last > 1) {
			if (auto const [from, to]{std::pair{shared.ahead > 1 ? static_cast<double>(shared.ahead - 1) / static_cast<double>(last) : 0.0, shared.behind > 1 ? 1.0 - static_cast<double>(shared.behind - 1) / static_cast<double>(last) : 1.0}};
			    from > 0.0 || to < 1.0) {
				cutTrack(side, line, from, to);
				++report.cutTracks;
			}
			continue;
		}
		auto &[same, all]{shares[drawn.item]};
		same += shared.all;
		all += drawn.points.size();
	}
	// an item of several paths (a switch, a template) by most of them; those of its paths which share nothing count too
	for (auto const &drawn : side.scene.lines) {
		if (auto const found{shares.find(drawn.item)}; found != shares.end() && sharedPart(drawn, other.axes).all == 0)
			found->second.second += drawn.points.size();
	}
	for (auto const &[item, share] : shares) {
		if (2 * share.first > share.second) {
			side.dropped[item] = 1;
			++report.sameTracks;
		}
	}
}

// ---- the land both have

// tells which of the two a place is left to, by the nearer track of those kept; asked for the places both have
class Owners {
public:
	Owners(Side const &first, Side const &second) : m_first{first}, m_second{second} {}
	// whether the place, which the side has a thing at, is left to the other one
	bool Lost(bool const ofFirst, glm::dvec3 const &place) {
		if (auto const &other{ofFirst ? m_second : m_first}; false == other.land.contains(cellKey(place.x, place.z, landCell)))
			return false;
		auto const [found, added]{m_cells.try_emplace(cellKey(place.x, place.z, ownerCell), owner::none)};
		if (added) {
			auto const x{(std::floor(place.x / ownerCell) + 0.5) * ownerCell};
			auto const z{(std::floor(place.z / ownerCell) + 0.5) * ownerCell};
			auto const first{m_first.distance.To(x, z)};
			auto const second{m_second.distance.To(x, z)};
			if (first != second)
				found->second = first < second ? owner::first : owner::second;
			else if (first != std::numeric_limits<double>::max())
				found->second = owner::first;
		}
		return found->second == (ofFirst ? owner::second : owner::first);
	}

	// whether the triangle is on the land of the other one, whose own ground is there: nothing is left bare by the seam
	bool LostGround(bool const ofFirst, std::array<glm::dvec3, 3> const &corners) {
		if (false == std::ranges::all_of(corners, [this, ofFirst](glm::dvec3 const &corner) { return Lost(ofFirst, corner); }))
			return false;
		if (std::abs(planArea(corners)) < uprightArea)
			return true;
		auto const &other{ofFirst ? m_second : m_first};
		auto bare{false};
		auto const looked{eachMiddle(corners, [](double, double) { return true; }, [this, &other, &bare, ofFirst](double const x, double const z) {
			bare = false == other.Covers(x, z) || false == Lost(ofFirst, {x, 0.0, z});
			return false == bare;
		})};
		if (looked > 0)
			return false == bare;
		return std::ranges::all_of(corners, [&other](glm::dvec3 const &corner) { return other.Covers(corner.x, corner.z); });
	}

	// how much nearer the tracks of the second are at the place, 0 to 1 over the width of the seam
	double Share(double const x, double const z) const {
		constexpr double seam{50.0};
		auto const first{m_first.distance.To(x, z)};
		auto const second{m_second.distance.To(x, z)};
		if (first == second)
			return first == std::numeric_limits<double>::max() ? 0.0 : 0.5;
		return std::clamp(0.5 + (std::min(first, 2.0 * ownerReach) - std::min(second, 2.0 * ownerReach)) / (2.0 * seam), 0.0, 1.0);
	}

private:
	enum class owner : std::uint8_t { none, first, second };
	Side const &m_first;
	Side const &m_second;
	std::unordered_map<std::uint64_t, owner> m_cells;
};

// a shape without its triangles which are whole on the land of the other: the seam overlaps by a triangle rather than showing a hole
void leaveTriangles(Side &side, std::size_t const index, Record const &record, bool const first, Owners &owners, Report &report) {
	auto &item{side.scene.items[index]};
	std::vector<std::size_t> kept;
	std::size_t all{0};
	eachTriangle(item, record, [&kept, &all, first, &owners](std::array<glm::dvec3, 3> const &corners, std::size_t const vertex) {
		++all;
		if (false == owners.LostGround(first, corners))
			kept.push_back(vertex);
	});
	if (all == 0 || kept.size() == all)
		return;
	if (kept.empty()) {
		side.dropped[index] = 1;
		report.triangles += all;
		return;
	}
	if (world_source_record::FormOf(record)->name != "triangles")
		return;
	auto cut{record};
	auto &numbers{cut.values[FieldAt(cut, "vertices")].numbers};
	auto const stride{world_source_scenery::ShapeVertexNumbers()};
	std::vector<double> left;
	left.reserve(kept.size() * 3 * stride);
	for (auto const vertex : kept)
		left.insert(left.end(), numbers.begin() + static_cast<std::ptrdiff_t>(vertex * stride), numbers.begin() + static_cast<std::ptrdiff_t>((vertex + 3) * stride));
	numbers = std::move(left);
	report.triangles += all - kept.size();
	Scene::SetPieces(item, withRecord(item, std::move(cut)));
}

void leaveLand(Side &side, bool const first, Owners &owners, Report &report) {
	for (std::size_t index = 0; index < side.scene.items.size(); ++index) {
		auto const &item{side.scene.items[index]};
		if (false == side.Kept(index) || item.rails || item.logic || false == item.anchor.has_value())
			continue;
		if (auto const *record{aloneShape(item)}; record != nullptr) {
			leaveTriangles(side, index, *record, first, owners, report);
			continue;
		}
		if (owners.Lost(first, *item.anchor)) {
			side.dropped[index] = 1;
			++report.objects;
		}
	}
}

// ---- the names

using Names = std::unordered_set<std::string, transparent_string_hash, std::equal_to<>>;

bool isName(std::string_view const word) {
	return false == word.empty() && word != "none" && word != "*" && false == word.starts_with('#');
}
// where what the events of a circuit add to its name starts (foo:busy, foo:free), the end of the name without it: any other name may
// have a colon in it (lineinfo:PL-D29-61#Kwc-A)
std::size_t circuitEnd(std::string_view const name) {
	auto const lowered{world_source_record::Lowered(name)};
	return lowered.ends_with(":busy") || lowered.ends_with(":free") ? name.size() - 5 : name.size();
}

// the thing the game runs the event of the name for, without the event being named at it: t1:event1 is of the track t1
struct Bound {
	// the kind of the thing; empty where the name is of no other thing
	std::string_view kind;
	// where what is added to the name of the thing starts
	std::size_t end{0};
};
Bound boundTo(std::string_view const name) {
	using Ending = std::pair<std::string_view, std::string_view>;
	static constexpr std::array endings{Ending{":busy", "isolated circuit"}, Ending{":free", "isolated circuit"}, Ending{":inc", "isolated circuit"}, Ending{":dec", "isolated circuit"}, Ending{":sent", "memory cell"},
	                                    Ending{":event0", "track"},          Ending{":event1", "track"},          Ending{":event2", "track"},         Ending{":eventall0", "track"},      Ending{":eventall1", "track"},
	                                    Ending{":eventall2", "track"},       Ending{":forced+", "track"},         Ending{":forced-", "track"},        Ending{":bufferstop", "track"},     Ending{":joined", "track"},
	                                    Ending{":done", "track"},            Ending{"+", "track"},                Ending{"-", "track"}};
	auto const lowered{world_source_record::Lowered(name)};
	auto const found{std::ranges::find_if(endings, [&lowered](Ending const &ending) { return lowered.ends_with(ending.first); })};
	if (found == endings.end())
		return {{}, name.size()};
	Bound bound{found->second, name.size() - found->first.size()};
	// the end of an animation: <model>.<submodel>:done, that of a turntable has its name alone
	if (auto const dot{lowered.rfind('.', bound.end)}; found->first == ":done" && dot != std::string::npos)
		bound = {"model", dot};
	// none+ is the event of no track
	return isName(std::string_view{lowered}.substr(0, bound.end)) ? bound : Bound{{}, name.size()};
}
std::string baseOf(std::string_view const name) {
	return world_source_record::Lowered(name.substr(0, boundTo(name).end));
}

// a name the scenery uses for a thing of a kind: the table of the simulation it goes into
std::string namedAs(std::string_view const kind, std::string_view const name) {
	auto const circuit{circuitEnd(name) < name.size()};
	return std::format("{}|{}", circuit ? std::string_view{"isolated circuit"} : kind, world_source_record::Lowered(name.substr(0, circuitEnd(name))));
}
// the thing whose name decides on that of the thing: for an event bound by its name the one it is bound to
std::string leadingName(std::string_view const kind, std::string_view const name) {
	auto const bound{boundTo(name)};
	return std::format("{}|{}", bound.kind.empty() || kind != "event" ? kind : bound.kind, baseOf(name));
}

// the things of the catenary, whose names are those of their file alone (uniteCatenary())
bool ofCatenary(std::string_view const kind) {
	static constexpr std::array<std::string_view, 7> const kinds{"suspension", "chain", "gantry", "anchor", "earthing", "disconnector", "substation"};
	return std::ranges::find(kinds, kind) != kinds.end();
}

// calls Visit with each name in the fields: the kind of thing, the value and whether the record makes the thing of the name
using NameVisitor = function_ref<void(std::string_view, world_source_record::Scalar &, bool)>;
void eachName(std::span<Field const> const fields, std::vector<Value> &values, std::string_view const kind, NameVisitor const visit) {
	for (std::size_t index = 0; index < fields.size() && index < values.size(); ++index) {
		auto const &field{fields[index]};
		auto const makes{false == kind.empty() && field.name == "name"};
		if (auto const refers{field.kind == FieldKind::name && field.refers != "file" && field.refers != "catenary file" && field.refers != "rail profile" && false == ofCatenary(field.refers)};
		    makes || refers || (field.kind == FieldKind::text && field.name == "pole")) {
			auto const referred{refers ? field.refers : std::string_view{"power pole"}};
			// a circuit is made by the tracks which name it
			for (auto &item : values[index].items)
				visit(makes ? kind : referred, item, makes || field.refers == "isolated circuit");
		}
		for (auto &group : values[index].groups)
			eachName(field.Group(), group, {}, visit);
	}
}
void eachName(Record &record, NameVisitor const visit) {
	auto const *type{world_source_record::FindType(record.type)};
	auto const *form{world_source_record::FormOf(record)};
	if (type != nullptr && form != nullptr)
		eachName(form->fields, record.values, record.type == world_source_catenary::catenary_tag ? std::string_view{} : type->name, visit);
}

// the names the pieces make, those of the templates with the parameters put in, in their order
struct Made {
	std::string kind;
	std::string name;
};
std::vector<Made> namesMade(Scene const &scene, std::span<Piece const> const pieces) {
	std::vector<Made> names;
	Location location;
	Walk(*scene.templates, pieces, location, nullptr, nullptr, [&names](Record const &record, Location const &, Parameters const *parameters) {
		auto copy{record.type == world_source_scenery::shape_tag || record.type == world_source_scenery::lines_tag ? Record{} : record};
		eachName(copy, [&names, parameters](std::string_view const kind, world_source_record::Scalar const &value, bool const makes) {
			if (auto word{WordOf(value, parameters)}; makes && isName(world_source_record::Lowered(word)))
				names.emplace_back(std::string{kind}, std::move(word));
		});
	});
	return names;
}

Names leadingNames(Side &side) {
	Names names;
	for (std::size_t index = 0; index < side.scene.items.size(); ++index) {
		if (false == side.Kept(index))
			continue;
		for (auto const &[kind, name] : namesMade(side.scene, *side.scene.items[index].pieces))
			names.insert(leadingName(kind, name));
	}
	for (auto const &piece : side.scene.scenario) {
		for (auto const &[kind, name] : namesMade(side.scene, {&piece.piece, 1}))
			names.insert(leadingName(kind, name));
	}
	return names;
}

// the names of the added scenery which the base has too get the prefix, and all that refers to them with them
class Renaming {
public:
	Renaming(Side &side, std::string prefix) : m_side{side}, m_prefix{std::move(prefix)} {}
	// Taken: the names of the base (leadingNames())
	void Find(Names const &taken) {
		gather(taken);
		// a value of a parameter renamed renames all the names made of it, in each instance with it
		for (auto changed{true}; changed;) {
			changed = false;
			for (auto &held : m_instances)
				changed = spread(held) || changed;
		}
	}
	std::size_t Count() const { return m_names.size(); }
	void Apply(std::vector<Piece> &pieces) {
		for (auto &piece : pieces) {
			if (Includes(piece)) {
				auto included{IncludedBy(*m_side.scene.templates, piece)};
				applyParameters(included.made, included.parameters);
				SetParameters(piece, std::move(included.parameters));
			}
			else if (piece.record.has_value())
				eachName(*piece.record, [this](std::string_view, world_source_record::Scalar &value, bool) { apply(value); });
		}
	}
	// the new name of the thing, or the word itself
	std::string Of(std::string const &word) const { return renamed(word); }
	bool Any() const { return false == m_names.empty() || false == m_values.empty(); }

private:
	struct Held {
		std::size_t item{0};
		std::vector<Made> names;
		bool renamed{false};
	};
	void gather(Names const &taken) {
		auto const &items{m_side.scene.items};
		for (std::size_t index = 0; index < items.size(); ++index) {
			if (false == m_side.Kept(index))
				continue;
			auto names{namesMade(m_side.scene, *items[index].pieces)};
			for (auto const &[kind, name] : names) {
				if (taken.contains(leadingName(kind, name)))
					m_names.insert(baseOf(name));
			}
			if (false == names.empty() && std::ranges::any_of(*items[index].pieces, Includes))
				m_instances.emplace_back(index, std::move(names));
		}
	}
	bool concerned(Held const &held) const {
		return std::ranges::any_of(held.names, [this](Made const &made) { return m_names.contains(baseOf(made.name)); });
	}
	// the values of the parameters which lead the names of the instance renamed, where one of its names is
	bool spread(Held &held) {
		auto const wanted{concerned(held)};
		if (wanted)
			expandTexts(m_side.scene.items[held.item]);
		auto const &pieces{*m_side.scene.items[held.item].pieces};
		auto changed{false};
		for (auto const &piece : pieces) {
			if (false == Includes(piece))
				continue;
			auto const included{IncludedBy(*m_side.scene.templates, piece)};
			changed = lead(included.made, included.parameters, wanted) || changed;
		}
		if (held.renamed && false == changed)
			return false;
		auto renamed{pieces};
		Apply(renamed);
		auto const after{namesMade(m_side.scene, renamed)};
		for (std::size_t index = 0; index < held.names.size() && index < after.size(); ++index) {
			if (held.names[index].name == after[index].name)
				continue;
			held.renamed = true;
			auto const base{baseOf(held.names[index].name)};
			changed = m_names.insert(base).second || changed;
			// a name whose parameter isn't its first part (sem_(p1)) isn't the prefix and the name
			if (auto const made{baseOf(after[index].name)}; made != world_source_record::Lowered(prefixed(base)))
				m_different.insert_or_assign(base, after[index].name.substr(0, boundTo(after[index].name).end));
		}
		return changed;
	}
	// a value which is a text or a file of the template as well as a name (on the plate of a signal) stays that text: the statements of
	// the template are then put in place of the instance, and their names alone are changed
	void expandTexts(Item &item) {
		auto pieces{*item.pieces};
		auto changed{false};
		constexpr std::size_t most{100000};
		std::size_t next{0};
		while (next < pieces.size() && pieces.size() < most) {
			auto const index{next++};
			if (false == Includes(pieces[index]))
				continue;
			auto const included{IncludedBy(*m_side.scene.templates, pieces[index])};
			if (auto const text{[](Template::Use const &use) { return use.leads + use.names > 0 && use.others > 0; }}; included.made == nullptr || std::ranges::none_of(included.made->uses, text))
				continue;
			auto statements{Expanded(included, m_side.scene.categories)};
			pieces[index] = {"\n"};
			pieces.insert(pieces.begin() + static_cast<std::ptrdiff_t>(index) + 1, std::make_move_iterator(statements.begin()), std::make_move_iterator(statements.end()));
			changed = true;
		}
		if (changed)
			Scene::SetPieces(item, std::move(pieces));
	}
	bool lead(Template const *made, Parameters const &parameters, bool const wanted) {
		auto changed{false};
		if (made == nullptr || false == wanted)
			return changed;
		for (std::size_t index = 0; index < made->uses.size() && index < parameters.size(); ++index) {
			if (auto const &use{made->uses[index]}; use.leads + use.names == 0 || false == isName(world_source_record::Lowered(parameters[index])))
				continue;
			// a value naming a thing of another statement alone is renamed with it (apply())
			changed = m_values.insert(world_source_record::Lowered(parameters[index])).second || changed;
		}
		return changed;
	}
	// an event none_... is never run: the prefix goes behind that, or it would come on
	std::string prefixed(std::string const &word) const {
		if (constexpr std::string_view ignored{"none_"}; world_source_record::Lowered(word).starts_with(ignored))
			return word.substr(0, ignored.size()) + m_prefix + word.substr(ignored.size());
		return m_prefix + word;
	}
	std::string renamed(std::string const &word) const {
		auto const base{baseOf(word)};
		if (auto const found{m_different.find(base)}; found != m_different.end())
			return found->second + word.substr(boundTo(word).end);
		return m_names.contains(base) ? prefixed(word) : word;
	}
	void apply(world_source_record::Scalar &value) const {
		if (auto *word{std::get_if<std::string>(&value)}; word != nullptr)
			*word = renamed(*word);
	}
	void applyParameters(Template const *made, Parameters &parameters) const {
		if (made == nullptr)
			return;
		for (std::size_t index = 0; index < made->uses.size() && index < parameters.size(); ++index) {
			if (auto const &use{made->uses[index]}; use.leads + use.names == 0 || use.others > 0)
				continue;
			auto &word{parameters[index]};
			if (m_values.contains(world_source_record::Lowered(word)))
				word = prefixed(word);
			else
				word = renamed(word);
		}
	}
	Side &m_side;
	std::string m_prefix;
	Names m_names;
	// the values of the parameters of names, in lower case
	Names m_values;
	std::unordered_map<std::string, std::string, transparent_string_hash, std::equal_to<>> m_different;
	std::vector<Held> m_instances;
};

// ---- the logic of what is left out

// takes out of a record the references to what isn't there any more; false for a record which is then of nothing
class Pruning {
public:
	explicit Pruning(Names const &gone) : m_gone{gone} {}
	bool Keep(Record &record) {
		using namespace world_source_scenario;
		using namespace world_source_scenery;
		m_changed = false;
		auto const *form{world_source_record::FormOf(record)};
		// nothing without what it names; a cell and a track go on without it, and the rest is left as it is
		static constexpr std::array nothing{world_source_events::event_tag, launcher_tag, isolated_tag, area_tag, trainset_tag, vehicle_tag};
		auto const strict{std::ranges::find(nothing, record.type) != nothing.end()};
		if (form == nullptr || (false == strict && record.type != world_source_events::memory_cell_tag && record.type != world_source_tracks::track_tag))
			return true;
		return fields(form->fields, record.values, strict);
	}
	bool Changed() const { return m_changed; }

private:
	bool gone(Field const &field, world_source_record::Scalar const &value) const {
		auto const *word{std::get_if<std::string>(&value)};
		if (word == nullptr || field.kind != FieldKind::name || field.refers == "file" || field.refers == "catenary file" || field.refers == "isolated circuit")
			return false;
		if (field.refers == "node" || field.refers.empty())
			return std::ranges::any_of(std::array{"track", "model", "traction", "sound", "event", "memory cell"}, [this, word](std::string_view const kind) { return m_gone.contains(namedAs(kind, *word)); });
		return m_gone.contains(namedAs(field.refers, *word));
	}
	bool fields(std::span<Field const> const form, std::vector<Value> &values, bool const strict) {
		for (std::size_t index = 0; index < form.size() && index < values.size(); ++index) {
			if (false == value(form[index], values[index], strict))
				return false;
		}
		return true;
	}
	bool value(Field const &field, Value &held, bool const strict) {
		auto const left{std::erase_if(held.items, [this, &field](world_source_record::Scalar const &item) { return gone(field, item); })};
		m_changed = m_changed || left > 0;
		if (left > 0 && held.items.empty()) {
			if (strict || false == field.optional)
				return false;
			held.present = false;
		}
		if (held.groups.empty())
			return true;
		// a group which names a thing left out goes whole: an attribute of a track, an event of a list
		auto const groups{std::erase_if(held.groups, [this, &field](Group &group) { return false == fields(field.Group(), group, true); })};
		m_changed = m_changed || groups > 0;
		if (groups == 0)
			return true;
		// an event whose test can't be made would run always
		if (field.name == "conditions" || (strict && held.groups.empty()))
			return false;
		if (held.groups.empty() && field.optional)
			held.present = false;
		return held.groups.empty() == false || field.list || field.optional;
	}

	Names const &m_gone;
	bool m_changed{false};
};

// the names of things of other statements in the pieces, those of the templates included
Names namesReferred(Scene const &scene, std::span<Piece const> const pieces) {
	Names names;
	Location location;
	Walk(*scene.templates, pieces, location, nullptr, nullptr, [&names](Record const &record, Location const &, Parameters const *parameters) {
		if (record.type == world_source_scenery::shape_tag || record.type == world_source_scenery::lines_tag)
			return;
		auto copy{record};
		eachName(copy, [&names, parameters](std::string_view const kind, world_source_record::Scalar const &value, bool const makes) {
			if (auto const word{WordOf(value, parameters)}; false == makes && isName(world_source_record::Lowered(word)))
				names.insert(namedAs(kind, word));
		});
	});
	return names;
}

// what the things kept name stays with them though it stands on the land of the other one: the distant signal of a signal, the signal a
// track sets. what those name in their turn doesn't, or the signals of a whole line would come back one by one
void keepReferred(Side &side, Report &report) {
	std::unordered_map<std::string, std::vector<std::size_t>, transparent_string_hash, std::equal_to<>> left;
	for (std::size_t index = 0; index < side.scene.items.size(); ++index) {
		auto const &item{side.scene.items[index]};
		if (side.Kept(index) || item.rails || aloneShape(item) != nullptr)
			continue;
		for (auto const &[kind, name] : namesMade(side.scene, *item.pieces))
			left[namedAs(kind, name)].push_back(index);
	}
	if (left.empty())
		return;
	std::set<std::size_t> back;
	for (std::size_t index = 0; index < side.scene.items.size(); ++index) {
		auto const &item{side.scene.items[index]};
		if (false == side.Kept(index) || item.logic || aloneShape(item) != nullptr)
			continue;
		for (auto const &name : namesReferred(side.scene, *item.pieces)) {
			if (auto const found{left.find(name)}; found != left.end())
				back.insert(found->second.begin(), found->second.end());
		}
	}
	for (auto const index : back)
		side.dropped[index] = 0;
	report.objects -= back.size();
}

void namesOfItem(Side &side, std::size_t const item, Names &names) {
	for (auto const &[kind, name] : namesMade(side.scene, *side.scene.items[item].pieces))
		names.insert(namedAs(kind, name));
}

Names goneNames(Side &side) {
	Names gone;
	Names kept;
	for (std::size_t index = 0; index < side.scene.items.size(); ++index)
		namesOfItem(side, index, side.Kept(index) ? kept : gone);
	std::erase_if(gone, [&kept](std::string const &name) { return kept.contains(name); });
	return gone;
}

// what refers to the things left out: its lists without them, and it left out where nothing of them is left
void leaveLogic(Side &side, Report &report) {
	auto gone{goneNames(side)};
	for (auto again{false == gone.empty()}; again;) {
		again = false;
		Pruning pruning{gone};
		for (std::size_t index = 0; index < side.scene.items.size(); ++index) {
			auto &item{side.scene.items[index]};
			auto const *record{side.Kept(index) ? aloneRecord(item) : nullptr};
			if (record == nullptr || aloneShape(item) != nullptr)
				continue;
			auto left{*record};
			if (false == pruning.Keep(left)) {
				side.dropped[index] = 1;
				++report.logic;
				again = true;
				continue;
			}
			if (pruning.Changed())
				Scene::SetPieces(item, withRecord(item, std::move(left)));
		}
		if (again)
			gone = goneNames(side);
	}
	for (std::size_t index = 0; index < side.scene.scenario.size(); ++index) {
		auto &record{side.scene.scenario[index].piece.record};
		if (Pruning pruning{gone}; false == record.has_value() || pruning.Keep(*record))
			continue;
		++(record->type == world_source_scenario::trainset_tag || record->type == world_source_scenario::vehicle_tag ? report.trains : report.logic);
		// the text ahead of the statement stays: the marks of the scenario are there
		side.scene.scenario[index].piece = {record->lead};
	}
}

// ---- the tracks across the gaps

struct Gap {
	std::size_t base{0};
	std::size_t added{0};
	double length{0.0};
};

// the ends of the two facing each other, the nearest first, each end once
std::vector<Gap> findGaps(Side const &base, Side const &added) {
	constexpr double facing{0.9};
	std::vector<Gap> found;
	for (std::size_t first = 0; first < base.scene.ends.size(); ++first) {
		auto const &from{base.scene.ends[first]};
		for (std::size_t second = 0; second < added.scene.ends.size(); ++second) {
			auto const &to{added.scene.ends[second]};
			auto const length{glm::distance(from.point, to.point)};
			if (length > longestGap || glm::dot(heading(from.outward), -heading(to.outward)) < facing)
				continue;
			// one beside the other, or behind it, leads somewhere else
			if (length > sameTrackWidth && glm::dot(heading(from.outward), heading(to.point - from.point)) < facing)
				continue;
			found.emplace_back(first, second, length);
		}
	}
	std::ranges::sort(found, {}, &Gap::length);
	std::set<std::size_t> firsts;
	std::set<std::size_t> seconds;
	std::erase_if(found, [&firsts, &seconds](Gap const &gap) {
		if (firsts.contains(gap.base) || seconds.contains(gap.added))
			return true;
		firsts.insert(gap.base);
		seconds.insert(gap.added);
		return false;
	});
	return found;
}

// how long a track has to be to lead a train from one end to the other in an even curve, by how far apart they are across
double neededLength(TrackEnd const &from, TrackEnd const &to) {
	auto const way{heading(from.outward)};
	auto const between{glm::dvec2{to.point.x - from.point.x, to.point.z - from.point.z}};
	auto const aside{std::abs(way.x * between.y - way.y * between.x)};
	return aside < joinedEnds ? 0.0 : std::max(20.0, 40.0 * aside);
}
double along(TrackEnd const &from, TrackEnd const &to) {
	auto const way{heading(from.outward)};
	return way.x * (to.point.x - from.point.x) + way.y * (to.point.z - from.point.z);
}

// the track of the end shortened at the end by the length; false where it is another kind of track, or too short
bool shorten(Side &side, TrackEnd &end, double const length) {
	auto &line{side.scene.lines[end.line]};
	double whole{0.0};
	for (std::size_t point = 0; point + 1 < line.points.size(); ++point)
		whole += glm::distance(line.points[point], line.points[point + 1]);
	if (false == plainTrack(side.scene.items[line.item]) || whole < length + 5.0)
		return false;
	auto const part{length / whole};
	cutTrack(side, end.line, end.atStart ? part : 0.0, end.atStart ? 1.0 : 1.0 - part);
	auto const &points{line.points};
	end.point = end.atStart ? points.front() : points.back();
	end.outward = glm::normalize(end.atStart ? points.front() - points[1] : points.back() - points[points.size() - 2]);
	return true;
}

// the record of a track from one end to the other, of the look and the speed of the one it goes on from
std::optional<Record> joiningTrack(Side const &side, TrackEnd const &from, TrackEnd const &to) {
	auto const &item{side.scene.items[side.scene.lines[from.line].item]};
	auto const *like{plainTrack(item) ? aloneRecord(item) : nullptr};
	if (like == nullptr) {
		auto const other{std::ranges::find_if(side.scene.items, &plainTrack)};
		like = other != side.scene.items.end() ? aloneRecord(*other) : nullptr;
	}
	if (like == nullptr)
		return std::nullopt;
	auto record{*like};
	record.lead = "\n";
	auto const length{glm::distance(from.point, to.point)};
	record.values[FieldAt(record, "name")] = world_source_record::TextValue("none");
	record.values[FieldAt(record, "length")] = world_source_record::RealValue(length);
	auto &path{record.values[FieldAt(record, "path")].groups.front()};
	auto const put{[&path](std::size_t const at, glm::dvec3 const &value) {
		for (int axis = 0; axis < 3; ++axis)
			path[at + static_cast<std::size_t>(axis)] = world_source_record::RealValue(value[axis]);
	}};
	// the cant of the track goes on where it runs the same way
	auto const cant{NumberOf(path[from.atStart ? 3 : 13].items.front(), nullptr) * (from.atStart ? -1.0 : 1.0)};
	put(0, from.point);
	put(4, from.outward * (length / 3.0));
	put(7, to.outward * (length / 3.0));
	put(10, to.point);
	path[3] = world_source_record::RealValue(like == aloneRecord(item) ? cant : 0.0);
	path[13] = world_source_record::RealValue(0.0);
	path[14] = world_source_record::RealValue(0.0);
	// the events and the circuit of the track stay its own
	auto &attributes{record.values[FieldAt(record, "attributes")].groups};
	auto const &field{world_source_record::FormOf(record)->fields[FieldAt(record, "attributes")]};
	std::erase_if(attributes, [&field](Group const &attribute) {
		auto const word{field.Group().front().choices[static_cast<std::size_t>(NumberOf(attribute.front().items.front(), nullptr))]};
		return word != "velocity" && word != "railprofile" && word != "overhead";
	});
	return record;
}

std::string placeText(glm::dvec3 const &point, double const length) {
	return std::format("{:.1f} m  ({:.0f}, {:.0f})", length, point.x, point.z);
}

// the ends of the two joined: by a track across the gap, the added one shortened where they are too near for an even curve
std::vector<Record> joinGaps(Side &base, Side &added, bool const join, Report &report) {
	base.scene.FindEnds(&base.dropped);
	added.scene.FindEnds(&added.dropped);
	std::vector<Record> tracks;
	for (auto const &gap : findGaps(base, added)) {
		auto const &from{base.scene.ends[gap.base]};
		auto &to{added.scene.ends[gap.added]};
		if (gap.length < joinedEnds) {
			report.met.emplace_back(placeText(from.point, 0.0), from.point);
			continue;
		}
		Place place{placeText(from.point, gap.length), from.point};
		if (auto const missing{neededLength(from, to) - along(from, to)}; false == join || (missing > 0.0 && false == shorten(added, to, missing))) {
			report.apart.push_back(std::move(place));
			continue;
		}
		if (auto track{joiningTrack(base, from, to)}; track.has_value()) {
			tracks.push_back(std::move(*track));
			report.joined.push_back(std::move(place));
		}
		else
			report.apart.push_back(std::move(place));
	}
	return tracks;
}

// ---- the whole

struct Work {
	Side base;
	Side added;
	std::vector<Record> joining;
	// the trainsets of the added scenario
	std::vector<Piece> trains;
	std::string prefix;
	// the new names in the scripts of the added scenery: the file of each, and its text
	std::vector<std::pair<std::string, std::string>> scripts;
};

std::string stemOf(std::string_view name) {
	name = name.substr(name.find_last_of("/\\") + 1);
	return std::string{name.ends_with(".scn") ? name.substr(0, name.size() - 4) : name};
}

// letters, digits, - and _ of the name, in lower case
std::string plainName(std::string_view const name) {
	std::string made;
	for (auto const letter : world_source_record::Lowered(name))
		made += (letter >= 'a' && letter <= 'z') || (letter >= '0' && letter <= '9') || letter == '-' || letter == '_' ? letter : '_';
	return made;
}

// what of the scenario is the scenario's own: of the added one it stays behind
bool ofScenarioAlone(std::uint32_t const type) {
	using namespace world_source_scenario;
	static constexpr std::array types{config_tag, atmo_tag, time_tag, sky_tag, first_init_tag, camera_tag, light_tag, description_tag, test_tag, trainset_tag, trainset_end_tag, vehicle_tag};
	return std::ranges::find(types, type) != types.end();
}

// the lead of a statement of the added scenario without the marks of the scenario (//$: its name, its picture, its place), Kept aside
std::string withoutMarks(std::string_view const text, std::string_view const kept = {}) {
	std::string left;
	for (std::size_t from = 0; from < text.size();) {
		auto const end{std::min(text.find('\n', from), text.size() - 1) + 1};
		auto const line{text.substr(from, end - from)};
		from = end;
		auto const mark{line.find("//$")};
		if (mark == std::string_view::npos || (false == kept.empty() && line.substr(mark).starts_with(kept)))
			left += line;
		else
			left += "\n";
	}
	return left;
}

// the statements of the added scenario itself, outside its maps, as one more file of its map; its trains apart
void takeScenario(Scene &scene, std::vector<Piece> &trains) {
	using namespace world_source_scenario;
	scene.layers.push_back(stemOf(scene.name) + "_scenario.scm");
	std::vector<Piece> pieces;
	for (auto const &[held, mapAhead] : scene.scenario) {
		auto piece{held};
		piece.text = withoutMarks(piece.text);
		if (piece.instance.has_value())
			piece.instance->marks = withoutMarks(piece.instance->marks);
		if (false == piece.record.has_value()) {
			pieces.push_back(std::move(piece));
			continue;
		}
		if (auto const type{piece.record->type}; type == trainset_tag || type == vehicle_tag) {
			piece.record->lead = withoutMarks(piece.record->lead, "//$o");
			trains.push_back(std::move(piece));
			continue;
		}
		if (ofScenarioAlone(piece.record->type))
			continue;
		piece.record->lead = withoutMarks(piece.record->lead);
		pieces.push_back(std::move(piece));
	}
	Location location;
	scene.Add(pieces, location, scene.layers.size() - 1, false);
	scene.scenario.clear();
}

void warnOf(Scene const &scene, Report &report) {
	if (scene.opaque > 0)
		report.warnings.push_back({"{} statements of \"{}\" can't be looked into and are taken over as they are: check them after the merge", {std::to_string(scene.opaque), scene.name}});
	if (scene.trackModel)
		report.warnings.push_back({"the tracks of \"{}\" go into the new scenery without their model: there they are edited one by one, not by their lines", {scene.name}});
}

// the heightmap terrain of the side, whose statement goes: the terrain of the scenery made gets one of its own. the first word of the
// statement names the folder, none the scenery
std::string takeGround(Side &side) {
	std::optional<std::string> name;
	auto const take{[&name, &side](Record const &record) {
		if (record.type != world_source_scenery::heightmap_tag)
			return false;
		auto const &words{record.values.front().items};
		if (false == name.has_value())
			name = words.empty() ? stemOf(side.scene.name) : WordOf(words.front(), nullptr);
		return true;
	}};
	for (std::size_t index = 0; index < side.scene.items.size(); ++index) {
		if (auto const *record{aloneRecord(side.scene.items[index])}; record != nullptr && take(*record))
			side.dropped[index] = 1;
	}
	for (auto &held : side.scene.scenario) {
		if (held.piece.record.has_value() && take(*held.piece.record))
			held.piece = {held.piece.record->lead};
	}
	auto const folder{"terrain/" + name.value_or(std::string{})};
	if (std::error_code error; false == name.has_value() || false == world_source_paths::Inside(*name) || false == std::filesystem::is_regular_file(FileOnDisk(folder + "/terrain.yaml"), error))
		return {};
	side.ground.emplace();
	return side.ground->Open(folder);
}

// the ground of the heightmap terrain is land too; of the added one where it is placed
void addGround(Side &side, Placement const &placement) {
	if (false == side.ground.has_value())
		return;
	Placement const back{Placed({glm::dvec3{0.0}, -placement.turn}, -placement.shift), -placement.turn};
	for (auto const &[key, pack] : side.ground->Chunks()) {
		auto const corner{heightmap::chunk_corner(key)};
		Box box;
		for (int index = 0; index < 4; ++index)
			box.Add(Placed(placement, {corner.x + heightmap::chunk_size * (index % 2), 0.0, corner.y + heightmap::chunk_size * (index / 2)}));
		// in from the edges, whose squares are those of the ground next to it
		addLand(side, box.low + glm::dvec3{1.0}, box.high - glm::dvec3{1.0});
		// the middles of the squares within the box
		auto const middles{[](double const from, double const to) { return std::max(0, static_cast<int>(std::ceil((to - from) / coverCell - 0.5))); }};
		auto const columns{middles(box.low.x, box.high.x)};
		auto const rows{middles(box.low.z, box.high.z)};
		for (int place = 0; place < columns * rows; ++place) {
			auto const x{box.low.x + (place % columns + 0.5) * coverCell};
			auto const row{place / columns};
			auto const z{box.low.z + (row + 0.5) * coverCell};
			// a chunk turned doesn't fill its box
			if (auto const own{Placed(back, {x, 0.0, z})}; heightmap::chunk_at(own.x, own.z) == key)
				side.covered[cellKey(x, z, landCell)].set(Side::CoverPlace(x, z));
		}
	}
}

void divideLand(Work &work, Options const &options, Report &report) {
	auto &base{work.base};
	auto &added{work.added};
	for (auto const &line : base.scene.lines)
		base.axes.Add(line);
	for (auto const &line : added.scene.lines)
		added.axes.Add(line);
	if (false == options.divide)
		return;
	if (options.keepBase)
		leaveSharedTracks(added, base, report);
	else
		leaveSharedTracks(base, added, report);
	for (auto *side : {&base, &added}) {
		findLand(*side);
		for (auto const &line : side->scene.lines) {
			if (side->Kept(line.item))
				side->distance.Add(line);
		}
	}
	addGround(base, {});
	addGround(added, options.placement);
	findCovered(base, added);
	findCovered(added, base);
	Owners owners{base, added};
	leaveLand(base, true, owners, report);
	leaveLand(added, false, owners, report);
}

std::string choosePrefix(std::string const &wanted, std::string const &addedName, Names const &names) {
	auto own{plainName(stemOf(addedName)).substr(0, 12)};
	own.erase(own.find_last_not_of('_') + 1);
	auto const start{wanted.empty() ? own + "_" : wanted};
	auto prefix{start};
	for (int number = 2; std::ranges::any_of(names, [&prefix](std::string const &name) { return std::string_view{name}.substr(name.find('|') + 1).starts_with(prefix); }); ++number)
		prefix = std::format("{}{}_", start, number);
	return prefix;
}

// the text of a script with the names given in its strings changed
std::string renamedScript(std::string_view const text, Renaming const &renaming) {
	std::string made;
	for (std::size_t from = 0; from < text.size();) {
		auto const quote{text.find_first_of("\"'", from)};
		auto const end{quote == std::string_view::npos ? quote : text.find_first_of(std::string{text[quote]} + "\n", quote + 1)};
		if (end == std::string_view::npos) {
			made += text.substr(from);
			return made;
		}
		made += text.substr(from, quote + 1 - from);
		// a quote with no end on its line is of a comment
		if (text[end] == '\n') {
			from = quote + 1;
			continue;
		}
		made += renaming.Of(std::string{text.substr(quote + 1, end - quote - 1)});
		made += text[end];
		from = end + 1;
	}
	return made;
}

void renameScripts(Work &work, Renaming const &renaming, std::string const &stem) {
	auto &scene{work.added.scene};
	for (auto &item : scene.items) {
		auto const *record{aloneRecord(item)};
		if (record == nullptr || record->type != world_source_scenario::lua_tag)
			continue;
		auto const file{WordOf(record->values.front().items.front(), nullptr)};
		std::string text;
		if (false == world_source_paths::Inside(file) || false == world_source::ReadBytes(FileOnDisk(scene.sceneryFolder + file), text))
			continue;
		auto made{renamedScript(text, renaming)};
		if (made == text)
			continue;
		auto const name{std::format("{}/{}/{}", stem, plainName(stemOf(scene.name)), file)};
		auto changed{*record};
		changed.values.front() = world_source_record::TextValue(name);
		Scene::SetPieces(item, withRecord(item, std::move(changed)));
		work.scripts.emplace_back(name, std::move(made));
	}
}

void renameAdded(Work &work, Options const &options, Report &report) {
	auto const taken{leadingNames(work.base)};
	work.prefix = choosePrefix(options.prefix, work.added.scene.name, taken);
	Renaming renaming{work.added, work.prefix};
	renaming.Find(taken);
	report.renamed = renaming.Count();
	report.prefix = work.prefix;
	if (false == renaming.Any())
		return;
	renameScripts(work, renaming, stemOf(options.result));
	for (std::size_t index = 0; index < work.added.scene.items.size(); ++index) {
		auto &item{work.added.scene.items[index]};
		if (false == work.added.Kept(index) || aloneShape(item) != nullptr)
			continue;
		auto pieces{*item.pieces};
		renaming.Apply(pieces);
		Scene::SetPieces(item, std::move(pieces));
	}
	renaming.Apply(work.trains);
}

bool stopped(Progress *progress, int const percent) {
	if (progress == nullptr)
		return false;
	progress->percent = percent;
	return progress->stop;
}

std::string prepare(Scenery const &base, Scenery const &added, Options const &options, Work &work, Report &report, Progress *progress) {
	report = {};
	work.base.scene = base.Content();
	Scene own{added.Content()};
	takeScenario(own, work.trains);
	if (false == options.trains)
		work.trains.clear();
	own.Place(options.placement, work.added.scene);
	if (auto const box{boxOf(work.added.scene)}; false == box.Empty() && (glm::compMax(glm::abs(glm::dvec2{box.low.x, box.low.z})) > regionReach || glm::compMax(glm::abs(glm::dvec2{box.high.x, box.high.z})) > regionReach))
		return std::format(R"(the sceneries are too far apart: the tracks of "{}" would lie over {:.0f} km from the zero of "{}", past the edge of the world)", added.Name(), regionReach / 1000.0, base.Name());
	for (auto *side : {&work.base, &work.added})
		side->dropped.assign(side->scene.items.size(), 0);
	if (stopped(progress, 15))
		return "stopped";
	warnOf(work.base.scene, report);
	warnOf(work.added.scene, report);
	for (auto *side : {&work.base, &work.added}) {
		if (auto failure{takeGround(*side)}; false == failure.empty())
			return failure;
	}
	divideLand(work, options, report);
	if (options.divide) {
		keepReferred(work.base, report);
		keepReferred(work.added, report);
	}
	if (stopped(progress, 40))
		return "stopped";
	work.joining = joinGaps(work.base, work.added, options.joinTracks, report);
	leaveLogic(work.base, report);
	leaveLogic(work.added, report);
	auto const gone{goneNames(work.added)};
	Pruning pruning{gone};
	report.trains += std::erase_if(work.trains, [&pruning](Piece &piece) { return false == pruning.Keep(*piece.record); });
	if (stopped(progress, 60))
		return "stopped";
	renameAdded(work, options, report);
	return stopped(progress, 75) ? "stopped" : "";
}

// ---- writing it

// the engine's transformations a run opens with, and those which close it
void openRun(std::vector<Piece> &pieces, Location const &location) {
	auto const &turn{location.rotation};
	pieces.push_back(PlacementPiece("rotate", std::array{static_cast<double>(turn.x), static_cast<double>(turn.y), static_cast<double>(turn.z)}));
	pieces.back().record->lead.clear();
	if (auto const offset{location.Offset()}; offset != glm::dvec3{0.0})
		pieces.push_back(PlacementPiece("origin", std::array{offset.x, offset.y, offset.z}));
	if (auto const scale{location.Scale()}; scale != glm::vec3{1.f})
		pieces.push_back(PlacementPiece("scale", std::array{static_cast<double>(scale.x), static_cast<double>(scale.y), static_cast<double>(scale.z)}));
}
void closeRun(std::vector<Piece> &pieces, Location const &location) {
	if (location.Scale() != glm::vec3{1.f})
		pieces.push_back(PlacementPiece("endscale"));
	if (location.Offset() != glm::dvec3{0.0})
		pieces.push_back(PlacementPiece("endorigin"));
	pieces.emplace_back("\n");
}

bool sameLocation(Location const &left, Location const &right) {
	return left.Offset() == right.Offset() && left.Scale() == right.Scale() && left.rotation == right.rotation;
}

// the statements of a scene as the runs of its package: each of one file, one region and one set of transformations
class Runs {
public:
	Runs(world_source::package &made, Templates &templates) : m_made{made}, m_templates{templates} {}
	void Take(Item const &item, std::string const &file) {
		auto const surroundings{item.surroundings && item.anchor.has_value()};
		std::uint64_t region{0};
		if (item.anchor.has_value())
			region = surroundings ? world_source::surroundings_tile(item.anchor->x, item.anchor->z) : world_logic_cache::statement_region(item.anchor->x, item.anchor->z);
		if (false == m_open || m_turned || m_run.region != region || m_run.surroundings != surroundings || m_run.layer != file || false == sameLocation(m_location, item.location)) {
			Close();
			m_run = {region, {}, surroundings, file};
			m_location = item.location;
			openRun(m_run.pieces, m_location);
			m_open = true;
		}
		if (auto const &first{item.pieces->front()}; false == startsApart(first))
			m_run.pieces.emplace_back("\n");
		m_run.pieces.insert(m_run.pieces.end(), item.pieces->begin(), item.pieces->end());
		// a template may leave another rotation than the run opened with
		m_turned = item.opaque || leavesTurned(item);
	}
	void Close() {
		if (false == m_open)
			return;
		closeRun(m_run.pieces, m_location);
		m_run.text = world_source_record::Text(m_run.pieces);
		m_made.runs.push_back(std::move(m_run));
		m_run = {};
		m_open = false;
		m_turned = false;
	}

private:
	// the text the piece begins with
	static std::string const &beginning(Piece const &piece) {
		if (piece.record.has_value())
			return piece.record->lead;
		return piece.instance.has_value() ? piece.instance->marks : piece.text;
	}
	static bool startsApart(Piece const &piece) {
		auto const &text{beginning(piece)};
		return false == text.empty() && std::string_view{" \t\r\n"}.find(text.front()) != std::string_view::npos;
	}
	bool leavesTurned(Item const &item) const {
		auto after{item.location};
		if (std::ranges::all_of(*item.pieces, [](Piece const &piece) { return piece.record.has_value() ? piece.record->type != world_source_scenario::include_tag && piece.record->type != world_source_scenery::placement_tag : false == piece.instance.has_value(); }))
			return false;
		Walk(m_templates, *item.pieces, after, nullptr, nullptr, [](Record const &, Location const &, Parameters const *) {
			// only where the walk ends is asked for
		});
		return after.rotation != item.location.rotation;
	}

	world_source::package &m_made;
	Templates &m_templates;
	world_source::run m_run;
	Location m_location;
	bool m_open{false};
	bool m_turned{false};
};

// the files of the maps of the new scenery: those of the base in its folder, those of the added one in a folder of its own there
std::vector<std::string> newFiles(Scene const &scene, std::string const &folder, std::set<std::string, std::less<>> &taken) {
	std::vector<std::string> files;
	for (auto const &layer : scene.layers) {
		auto name{layer};
		if (name.ends_with(".scn"))
			name = name.substr(0, name.size() - 4) + "_scenario.scm";
		auto const dot{std::min(name.find_last_of('.'), name.size())};
		auto file{std::format("{}/{}", folder, name)};
		// a file included at two places is a file for each: they are edited apart from here on
		for (int number = 2; false == taken.insert(world_source_record::Lowered(file)).second; ++number)
			file = std::format("{}/{}_{}{}", folder, name.substr(0, dot), number, name.substr(dot));
		files.push_back(std::move(file));
	}
	return files;
}

// the runs of a scene in the order the scenery reads them; in one file those of a tile of the surroundings together
void writeRuns(Side &side, std::vector<std::string> const &files, world_source::package &made) {
	std::vector<std::size_t> order;
	for (std::size_t index = 0; index < side.scene.items.size(); ++index) {
		if (side.Kept(index) && side.scene.items[index].source == Item::noSource)
			order.push_back(index);
	}
	auto const place{[&side](std::size_t const index) {
		auto const &item{side.scene.items[index]};
		auto const tiled{item.surroundings && item.anchor.has_value()};
		return std::tuple{item.layer, tiled, tiled ? world_source::surroundings_tile(item.anchor->x, item.anchor->z) : std::uint64_t{0}};
	}};
	std::ranges::stable_sort(order, {}, place);
	Runs runs{made, *side.scene.templates};
	for (auto const index : order)
		runs.Take(side.scene.items[index], files[side.scene.items[index].layer]);
	runs.Close();
}

// the entries of the catenary of both, each with the names of its file, put into one file: the names of each file get a mark of their own
class Catenary {
public:
	Catenary(Work &work, world_source::package &made, std::string file) : m_runs{made, *work.base.scene.templates}, m_file{std::move(file)} {
		for (auto *side : {&work.base, &work.added})
			gather(*side);
		for (auto *side : {&work.base, &work.added})
			write(*side);
		m_runs.Close();
	}

private:
	static std::string scoped(std::size_t const source, std::string_view const name) { return std::format("{}|{}", source, world_source_record::Lowered(name)); }
	std::size_t number(Side const &side, std::size_t const source) const { return source + (&side.scene == m_first ? 0 : m_firstSources); }
	void gather(Side &side) {
		if (m_first == nullptr) {
			m_first = &side.scene;
			m_firstSources = side.scene.catenarySources.size();
		}
		for (std::size_t index = 0; index < side.scene.items.size(); ++index) {
			auto const &item{side.scene.items[index]};
			auto const *record{aloneRecord(item)};
			if (item.source == Item::noSource || false == side.Kept(index) || record == nullptr)
				continue;
			auto const source{number(side, item.source)};
			m_sources.insert(source);
			if (record->type == world_source_catenary::catenary_skin_tag)
				m_skins[source] = record->values.front();
			else if (auto const name{FieldAt(*record, "name")}; name < record->values.size() && false == record->values[name].items.empty())
				m_names.insert(scoped(source, WordOf(record->values[name].items.front(), nullptr)));
		}
	}
	std::string marked(std::size_t const source, std::string const &name) const {
		return m_sources.size() < 2 || false == isName(world_source_record::Lowered(name)) ? name : std::format("s{}_{}", source + 1, name);
	}
	void write(Side &side) {
		for (std::size_t index = 0; index < side.scene.items.size(); ++index) {
			auto item{side.scene.items[index]};
			auto const *held{aloneRecord(item)};
			if (item.source == Item::noSource || false == side.Kept(index) || (held != nullptr && held->type == world_source_catenary::catenary_skin_tag))
				continue;
			if (held != nullptr) {
				auto record{*held};
				if (false == settle(record, side, number(side, item.source)))
					continue;
				Scene::SetPieces(item, withRecord(item, std::move(record)));
			}
			// the catenary stays whole in memory (package_wide_catenary()): of no region
			item.anchor.reset();
			item.surroundings = false;
			m_runs.Take(item, m_file);
		}
	}
	// the names of the entry marked, those of the entries left out taken out; false for a chain of nothing
	bool settle(Record &record, Side &side, std::size_t const source) {
		auto pole{source};
		auto const *form{world_source_record::FormOf(record)};
		if (auto const file{FieldAt(record, "file")}; file < record.values.size() && record.values[file].present && false == record.values[file].items.empty()) {
			// the pole of an anchor is in another file: here in the same one
			pole = number(side, side.scene.CatenarySource(WordOf(record.values[file].items.front(), nullptr)));
			record.values[file] = world_source_record::AbsentValue();
		}
		if (auto const name{FieldAt(record, "name")}; name < record.values.size() && false == record.values[name].items.empty())
			record.values[name] = world_source_record::TextValue(marked(source, WordOf(record.values[name].items.front(), nullptr)));
		if (auto const skin{FieldAt(record, "skin")}; skin < record.values.size() && false == record.values[skin].present && form->name == "suspension") {
			if (auto const found{m_skins.find(source)}; found != m_skins.end())
				record.values[skin] = found->second;
		}
		names(form->fields, record.values, source, pole);
		auto const suspensions{FieldAt(record, "suspensions")};
		return form->name != "chain" || suspensions >= record.values.size() || false == record.values[suspensions].present || record.values[suspensions].items.size() > 1;
	}
	void names(std::span<Field const> const fields, std::vector<Value> &values, std::size_t const source, std::size_t const pole) {
		for (std::size_t index = 0; index < fields.size() && index < values.size(); ++index) {
			auto const &field{fields[index]};
			auto &value{values[index]};
			for (auto &group : value.groups)
				names(field.Group(), group, source, pole);
			if (field.kind != FieldKind::name || false == ofCatenary(field.refers))
				continue;
			// what an anchor stands on is in the file of its pole
			auto const where{field.name == "on" || field.name == "gantry" ? pole : source};
			auto const there{[this, where](world_source_record::Scalar const &item) { return m_names.contains(scoped(where, WordOf(item, nullptr))); }};
			if (field.name == "suspensions" && field.list)
				std::erase_if(value.items, [&there](world_source_record::Scalar const &item) { return false == there(item); });
			for (auto &item : value.items) {
				if (there(item))
					item = marked(where, WordOf(item, nullptr));
			}
		}
	}

	Runs m_runs;
	std::string m_file;
	Scene const *m_first{nullptr};
	std::size_t m_firstSources{0};
	std::set<std::size_t> m_sources;
	Names m_names;
	std::unordered_map<std::size_t, Value> m_skins;
};

void uniteCatenary(Work &work, world_source::package &made, std::string const &file) {
	auto const entries{[](Side const &side) { return std::ranges::any_of(side.scene.items, [](Item const &item) { return item.source != Item::noSource; }); }};
	if (entries(work.base) || entries(work.added))
		Catenary{work, made, file};
}

world_source::package packageOf(std::string const &sceneryFolder, Work &work, std::string const &stem) {
	world_source::package made;
	made.binary = true;
	made.newest = true;
	// of a model both have, as the base has it
	made.categories = work.base.scene.categories;
	made.categories.insert(work.added.scene.categories.begin(), work.added.scene.categories.end());
	std::set<std::string, std::less<>> taken;
	auto const baseFiles{newFiles(work.base.scene, stem, taken)};
	auto const addedFiles{newFiles(work.added.scene, std::format("{}/{}", stem, plainName(stemOf(work.added.scene.name))), taken)};
	writeRuns(work.base, baseFiles, made);
	writeRuns(work.added, addedFiles, made);
	if (false == work.joining.empty()) {
		Runs runs{made, *work.base.scene.templates};
		for (auto &track : work.joining) {
			Item item;
			item.anchor = PointOf(track, nullptr);
			Scene::SetPieces(item, {{{}, std::nullopt, std::move(track)}});
			runs.Take(item, stem + "/joining.scm");
		}
		runs.Close();
	}
	uniteCatenary(work, made, stem + "/catenary.scm");
	// what follows the map in the scenario is read with no rotation of it
	made.runs.emplace_back(0, "rotate 0 0 0\n");
	for (auto const &run : made.runs) {
		if (false == run.layer.empty() && std::ranges::find(made.layers, run.layer) == made.layers.end())
			made.layers.push_back(run.layer);
	}
	for (auto const &layer : made.layers)
		made.stands_for += std::format("{}include {} end", made.stands_for.empty() ? "" : "\n", layer);
	for (auto &run : made.runs) {
		if (false == run.layer.empty())
			run.layer = sceneryFolder + run.layer;
	}
	for (auto &layer : made.layers) {
		layer = sceneryFolder + layer;
		made.files.push_back(layer);
		made.stamps.emplace_back();
	}
	if (false == made.layers.empty())
		made.file = made.layers.front();
	made.source = world_logic_cache::source_hash(made.files, made.stamps, world_source::MapSettings());
	return made;
}

std::string markText(world_geometry::SceneryGeoreference const &place) {
	if (place.grid == world_geometry::SceneryGrid::none)
		return {};
	return std::format("//$g {} {} {}\n", place.grid == world_geometry::SceneryGrid::eu07424 ? "EU07-424" : "PUWG1992", place.east, place.north);
}

void addMaps(std::string &text, std::string const &maps) {
	text += (text.empty() || text.ends_with('\n') ? "" : "\n") + maps + "\n";
}

// the text of the new scenario: that of the base, the maps of both in the place of its first one
std::string scenarioText(Work const &work, Scenery const &base, std::string const &maps) {
	auto const &scenario{work.base.scene.scenario};
	std::string text;
	auto placed{false};
	Location open;
	for (auto const &[piece, mapAhead] : scenario) {
		if (auto const atRoot{open.origins.empty() && open.scales.empty() && open.rotation == glm::vec3{0.f}}; false == placed && ((mapAhead && atRoot) || (piece.record.has_value() && piece.record->type == world_source_scenario::first_init_tag))) {
			// with the first map inside a block of the scenario the maps go ahead of all of it: each of their runs has its place whole
			if (atRoot)
				addMaps(text, maps);
			else
				text = maps + "\n" + text;
			placed = true;
		}
		if (piece.record.has_value())
			open.Take(*piece.record, nullptr);
		text += world_source_record::Text({piece});
	}
	if (false == placed)
		addMaps(text, maps);
	for (auto const &piece : work.trains)
		text += (text.ends_with('\n') ? "" : "\n") + world_source_record::Text({piece}) + "\n";
	if (text.find("//$g") == std::string::npos)
		text = markText(base.Georeference()) + text;
	return text;
}

// the heightmap terrains of the two made into that of the new scenery, and the statement which reads it
std::string writeGround(Work &work, Options const &options, std::string const &stem, std::vector<std::filesystem::path> &written) {
	auto const &base{work.base.ground};
	auto const &added{work.added.ground};
	if (false == base.has_value() && false == added.has_value())
		return {};
	Owners owners{work.base, work.added};
	auto const share{[&owners, &options](double const x, double const z) {
		if (options.divide)
			return owners.Share(x, z);
		return options.keepBase ? 0.0 : 1.0;
	}};
	auto const cut{[&owners, &options, &work](bool const ofBase, double const x, double const z) { return options.divide && owners.Lost(ofBase, {x, 0.0, z}) && (ofBase ? work.added : work.base).Covers(x, z); }};
	auto const folder{FileOnDiskToWrite("terrain/" + stem)};
	written.emplace_back(folder);
	if (auto failure{JoinGround(base.has_value() ? &*base : nullptr, added.has_value() ? &*added : nullptr, options.placement, {share, cut}, folder)}; false == failure.empty())
		return failure;
	Record record;
	record.type = world_source_scenery::heightmap_tag;
	record.lead = "\n";
	record.values.push_back(world_source_record::TextValue(stem));
	work.joining.push_back(std::move(record));
	return {};
}

std::string writeScripts(Work const &work, std::string const &sceneryFolder, std::string const &stem, std::vector<std::filesystem::path> &written) {
	if (work.scripts.empty())
		return {};
	written.emplace_back(FileOnDiskToWrite(sceneryFolder + stem));
	for (auto const &[name, text] : work.scripts) {
		std::filesystem::path const path{FileOnDiskToWrite(sceneryFolder + name)};
		std::error_code error;
		std::filesystem::create_directories(path.parent_path(), error);
		std::ofstream file{path, std::ios_base::binary};
		file << text;
		if (false == file.good())
			return std::format(R"(the script "{}" can't be written)", name);
	}
	return {};
}

std::string writeIndex(Work const &work, std::string const &sceneryFolder, std::string const &result, world_source::package const &made, std::filesystem::path const &file) {
	std::vector<std::string> held;
	for (auto const &layer : made.files)
		held.push_back(layer.substr(sceneryFolder.size()));
	auto const reader{scenario_index::SceneryFiles(sceneryFolder, [](std::string const &path) { return FileOnDisk(path); })};
	scenario_index::Index index;
	if (auto failure{scenario_index::Make(result, reader, std::move(held), nullptr, index)}; false == failure.empty())
		return failure;
	if (auto const &first{work.base.scene.stored}, &second{work.added.scene.stored}; first.has_value() && second.has_value()) {
		index.stored = first;
		for (auto const &name : *second) {
			if (std::ranges::find(*first, name) == first->end())
				index.stored->push_back(name);
		}
	}
	return scenario_index::Write(file, index);
}

std::string writeAll(Work &work, Scenery const &base, Options const &options, std::string const &result, std::vector<std::filesystem::path> &written) {
	auto const &folder{work.base.scene.sceneryFolder};
	auto const stem{stemOf(result)};
	if (auto failure{writeGround(work, options, stem, written)}; false == failure.empty())
		return failure;
	if (auto failure{writeScripts(work, folder, stem, written)}; false == failure.empty())
		return failure;
	auto const made{packageOf(folder, work, stem)};
	auto const package{world_source::PackageFolder(folder, made)};
	if (package.empty())
		return "there is nothing to write";
	written.emplace_back(FileOnDiskToWrite(package));
	if (auto failure{world_source::write(written.back().string(), made)}; false == failure.empty())
		return failure;
	auto const text{scenarioText(work, base, made.stands_for)};
	auto const stored{FileOnDiskToWrite(world_source::StoredFileName(folder, folder + result))};
	written.emplace_back(stored);
	world_source::write_counts counts;
	if (auto failure{world_source::StoreScenario(stored, result, text, {{package.substr(folder.size()), made.stands_for}}, counts, world_source::StoredRecords::newest)}; false == failure.empty())
		return failure;
	written.emplace_back(FileOnDiskToWrite(scenario_index::FileName(folder, result)));
	return writeIndex(work, folder, result, made, written.back());
}

} // namespace

std::string Remark::Filled(std::string_view const translated) const {
	std::string filled;
	std::size_t from{0};
	for (auto const &value : values) {
		auto const at{translated.find("{}", from)};
		if (at == std::string_view::npos)
			break;
		filled += translated.substr(from, at - from);
		filled += value;
		from = at + 2;
	}
	return filled + std::string{translated.substr(from)};
}

Scenery::Scenery() : m_scene{std::make_unique<Scene>()} {}
Scenery::~Scenery() = default;
Scenery::Scenery(Scenery &&) noexcept = default;
Scenery &Scenery::operator=(Scenery &&) noexcept = default;

std::string Scenery::Read(std::string const &sceneryFolder, std::string const &scenario, Progress *progress) {
	m_scene = std::make_unique<Scene>();
	return m_scene->Read(sceneryFolder, scenario, progress);
}
std::string const &Scenery::Name() const { return m_scene->name; }
world_geometry::SceneryGeoreference const &Scenery::Georeference() const { return m_scene->georeference; }
void Scenery::Locate(world_geometry::SceneryGeoreference const &georeference) { m_scene->georeference = georeference; }
std::vector<TrackLine> const &Scenery::Lines() const { return m_scene->lines; }
std::vector<TrackEnd> const &Scenery::Ends() const { return m_scene->ends; }
std::vector<glm::dvec2> Scenery::Land() const {
	std::set<std::pair<double, double>> squares;
	for (auto const &item : m_scene->items) {
		if (false == item.surroundings || false == item.anchor.has_value())
			continue;
		squares.emplace(std::floor(item.anchor->x / landSquare), std::floor(item.anchor->z / landSquare));
	}
	std::vector<glm::dvec2> middles;
	for (auto const &[x, z] : squares)
		middles.emplace_back((x + 0.5) * landSquare, (z + 0.5) * landSquare);
	return middles;
}

Placement Join(TrackEnd const &base, TrackEnd const &added, bool const turn) {
	Placement placement;
	if (turn) {
		// the way out of the added one onto the way into the base: atan2 of x and z, as rotate turns z towards x
		auto const wanted{std::atan2(-base.outward.x, -base.outward.z)};
		placement.turn = static_cast<double>(static_cast<float>(glm::degrees(wanted - std::atan2(added.outward.x, added.outward.z))));
	}
	placement.shift = base.point - Placed({glm::dvec3{0.0}, placement.turn}, added.point);
	return placement;
}

std::optional<Snapped> Snap(Scenery const &base, Scenery const &added, Placement const &placement, double const reach, bool const turn, std::optional<std::size_t> const end) {
	// the ends of the base by x, so that each of the added one looks at those near it only
	std::vector<TrackEnd const *> targets;
	targets.reserve(base.Ends().size());
	for (auto const &target : base.Ends())
		targets.push_back(&target);
	auto const across{[](TrackEnd const *target) { return target->point.x; }};
	std::ranges::sort(targets, {}, across);
	// within some 75 degrees of going on in one line: the turn made is never a surprise
	constexpr double facing{0.25};
	std::optional<Snapped> found;
	auto nearest{reach};
	for (std::size_t index = 0; index < added.Ends().size(); ++index) {
		if (end.has_value() && *end != index)
			continue;
		auto const &moved{added.Ends()[index]};
		auto const point{Placed(placement, moved.point)};
		auto const outward{Placed({glm::dvec3{0.0}, placement.turn}, moved.outward)};
		for (auto target{std::ranges::lower_bound(targets, point.x - reach, {}, across)}; target != targets.end() && (*target)->point.x <= point.x + reach; ++target) {
			auto const &held{**target};
			auto const distance{std::hypot(held.point.x - point.x, held.point.z - point.z)};
			if (distance >= nearest || -glm::dot(held.outward, outward) < facing)
				continue;
			nearest = distance;
			found = Snapped{turn ? Join(held, moved, true) : Placement{placement.shift + held.point - point, placement.turn}, held.point};
		}
	}
	return found;
}

std::optional<Joint> Nearest(Scenery const &base, Scenery const &added, Placement const &placement) {
	std::optional<Joint> found;
	auto nearest{std::numeric_limits<double>::max()};
	for (auto const &moved : added.Ends()) {
		auto const point{Placed(placement, moved.point)};
		for (auto const &held : base.Ends()) {
			auto const distance{std::hypot(held.point.x - point.x, held.point.z - point.z)};
			if (distance >= nearest)
				continue;
			nearest = distance;
			found = Joint{held, {point, Placed({glm::dvec3{0.0}, placement.turn}, moved.outward), moved.line, moved.atStart}};
		}
	}
	return found;
}

double LevelWith(Scenery const &base, Scenery const &added, Placement const &placement) {
	auto const joint{Nearest(base, added, placement)};
	return joint.has_value() ? placement.shift.y + joint->base.point.y - joint->added.point.y : placement.shift.y;
}

Placement Turned(Placement const &placement, glm::dvec2 const &about, double const angle) {
	glm::dvec3 const pivot{about.x, placement.shift.y, about.y};
	auto const own{Placed({glm::dvec3{0.0}, -placement.turn}, pivot - placement.shift)};
	// a float, as the loader reads it
	auto const turn{static_cast<double>(static_cast<float>(std::remainder(placement.turn + angle, 360.0)))};
	return {pivot - Placed({glm::dvec3{0.0}, turn}, own), turn};
}

namespace {

// the shift most of the points of the added tracks near those of the base agree on: the same tracks laid in both. the points are the
// ends of the tracks, which two sceneries made of one another, or of the same data, share
struct Votes {
	static constexpr double reach{60.0};
	static constexpr double bin{0.5};
	std::unordered_map<std::uint64_t, std::vector<glm::dvec3>> bins;
	std::size_t shared{0};
};

std::optional<glm::dvec3> agreedShift(Votes const &votes) {
	auto const best{std::ranges::max_element(votes.bins, {}, [](auto const &held) { return held.second.size(); })};
	if (constexpr std::size_t fewest{8}; best == votes.bins.end() || best->second.size() < fewest || 5 * best->second.size() < 2 * votes.shared)
		return std::nullopt;
	glm::dvec3 sum{0.0};
	for (auto const &shift : best->second)
		sum += shift;
	return sum / static_cast<double>(best->second.size());
}

// the difference of the heights of the tracks both have, the middle one
std::optional<double> agreedHeight(Scenery const &base, Scenery const &added, glm::dvec3 const &shift) {
	AxisIndex axes;
	for (auto const &line : base.Lines())
		axes.Add(line);
	std::vector<double> heights;
	for (auto const &line : added.Lines()) {
		for (std::size_t point = 0; point + 1 < line.points.size(); ++point) {
			auto const place{line.points[point] + shift};
			if (auto const height{axes.Along(place, heading(line.points[point + 1] - line.points[point]), 8.0)}; height.has_value())
				heights.push_back(*height - place.y);
		}
	}
	if (constexpr std::size_t fewest{10}; heights.size() < fewest)
		return std::nullopt;
	auto const middle{heights.begin() + static_cast<std::ptrdiff_t>(heights.size() / 2)};
	std::ranges::nth_element(heights, middle);
	return *middle;
}

} // namespace

Suggestion Suggest(Scenery const &base, Scenery const &added) {
	auto const &from{base.Georeference()};
	auto const &to{added.Georeference()};
	Suggestion result;
	if (from.grid == world_geometry::SceneryGrid::none || from.grid != to.grid)
		return result;
	// x runs to the west of the zero, z to the north; EU07-424 is in kilometres
	auto const unit{from.grid == world_geometry::SceneryGrid::eu07424 ? 1000.0 : 1.0};
	result.match = Match::grid;
	result.placement.shift = {(from.east - to.east) * unit, 0.0, (to.north - from.north) * unit};
	std::unordered_map<std::uint64_t, std::vector<glm::dvec3>> places;
	for (auto const &line : base.Lines())
		places[cellKey(line.points.front().x, line.points.front().z, Votes::reach)].push_back(line.points.front());
	Votes votes;
	for (auto const &line : added.Lines()) {
		auto const point{line.points.front() + result.placement.shift};
		auto found{false};
		for (int cell = 0; cell < 9; ++cell) {
			auto const beside{places.find(cellKey(point.x + Votes::reach * (cell % 3 - 1), point.z + Votes::reach * (cell / 3 - 1), Votes::reach))};
			if (beside == places.end())
				continue;
			found = true;
			for (auto const &place : beside->second) {
				auto const shift{place - point};
				votes.bins[cellKey(shift.x + Votes::bin / 2.0, shift.z + Votes::bin / 2.0, Votes::bin)].push_back(shift);
			}
		}
		votes.shared += found ? 1 : 0;
	}
	if (auto const shift{agreedShift(votes)}; shift.has_value()) {
		result.match = Match::tracks;
		result.corrected = std::hypot(shift->x, shift->z);
		result.placement.shift += *shift;
	}
	else if (auto const height{agreedHeight(base, added, result.placement.shift)}; height.has_value())
		result.placement.shift.y = *height;
	return result;
}

std::string CheckResult(std::string const &sceneryFolder, std::string_view const result) {
	auto const stem{stemOf(result)};
	if (stem.empty() || plainName(stem) != stem)
		return "the name of the scenery takes small letters, digits, - and _ alone";
	std::error_code error;
	auto const file{sceneryFolder + stem + ".scn"};
	for (auto const &path : {file, world_source::StoredFileName(sceneryFolder, file), sceneryFolder + stem, sceneryFolder + "source/" + stem, "terrain/" + stem}) {
		if (std::filesystem::exists(FileOnDisk(path), error))
			return "there is a scenery of this name already";
	}
	return {};
}

std::string Check(Scenery const &base, Scenery const &added, Options const &options, Report &report, Progress *progress) {
	Work work;
	return prepare(base, added, options, work, report, progress);
}

std::string Make(Scenery const &base, Scenery const &added, Options const &options, Report &report, Progress *progress) {
	if (auto failure{CheckResult(base.Content().sceneryFolder, options.result)}; false == failure.empty())
		return failure;
	Work work;
	if (auto failure{prepare(base, added, options, work, report, progress)}; false == failure.empty())
		return failure;
	std::vector<std::filesystem::path> written;
	auto const result{stemOf(options.result) + ".scn"};
	std::string failure;
	try {
		failure = writeAll(work, base, options, result, written);
	}
	catch (std::exception const &caught) {
		failure = caught.what();
	}
	if (failure.empty()) {
		WriteLog(std::format(R"(Merge: "{}" and "{}" joined into "{}")", base.Name(), added.Name(), result));
		return {};
	}
	// all of them were made here: CheckResult() found none of them
	for (auto const &path : written) {
		std::error_code error;
		std::filesystem::remove_all(path, error);
	}
	return failure;
}

} // namespace scenery_merge
