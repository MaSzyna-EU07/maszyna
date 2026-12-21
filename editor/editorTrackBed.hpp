/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

// the track bed, the embankments and the cuttings cut out along the formation modifiers of the terrain: the geometry of it, worked
// out from the axes and the slopes found (application/editormodetrackbed_cut.cpp finds them in the ground). nothing here knows of
// the editor or the scene, so it's tested on its own (tests/unit/test_track_bed.cpp)
namespace track_bed
{

// a point of the axis of a formation modifier as the terrain keeps it
struct AxisPoint
{
	glm::dvec2 position{0.0};
	double formation{0.0};
	double halfWidth{0.0};
};

// the axis of a modifier every few metres: the points, the formation, the half width, the stations and the normals to the right
// (x to the west, z to the north: (-dz, dx) of the direction is its right)
struct Axis
{
	std::vector<glm::dvec2> points;
	std::vector<double> formation;
	std::vector<double> halfWidth;
	std::vector<double> station; // m along the modifier from its first point
	std::vector<glm::dvec2> right;
	// the km of the line at the k-th point, NaN where it has no kilometrage there; none for a modifier along no line with one.
	// asked only at the ends of the pieces, as it looks along the whole line
	std::function<double(std::size_t)> km;
	// what the pieces tell their modifier by where the km of a line aren't known (the name of the modifier)
	std::string label;

	std::size_t Size() const { return points.size(); }
	// the point offset metres to the side (0 right, 1 left, looking the way the modifier was drawn) of the k-th point
	glm::dvec2 Aside(std::size_t k, int side, double offset) const;
};

// the axis through the points, step metres apart at most, the first and the last kept
Axis Resampled(std::vector<AxisPoint> const &points, double step);

// one side of an axis: where the track bed ends, where its slope ends, and the kind of the slope (1 embankment, -1 cutting, 0 none)
struct SideProfile
{
	std::vector<double> edge;
	std::vector<double> outer;
	std::vector<int> kind;
};

// gaps of up to 3 samples between the same slope filled, their outer edge between the ones round them; not where a track beside
// cuts the track bed short
void FillGaps(SideProfile &profile, Axis const &line, std::vector<double> const &limit);
// slopes shorter than 3 samples dropped
void DropShort(SideProfile &profile);
// the end of the slope the median of 5 samples, no nearer the edge than leastSlope and no farther than the limit
void SmoothEnds(SideProfile &profile, Axis const &line, std::vector<double> const &limit, double leastSlope);

// a piece cut out: a painted surface of its own
struct Piece
{
	std::string name;
	bool bed{false};
	std::vector<glm::dvec2> outline;
};

// where the piece between the points a and b lies: "km 012.300-012.400" by the km of the line, or, where they aren't known at
// both ends, "<label> m 0000-0100" by the metres along the modifier
std::string Span(Axis const &line, std::size_t a, std::size_t b);
// the track bed every length metres
void BedPieces(Axis const &line, std::array<SideProfile, 2> const &sides, std::string_view base, double length, std::vector<Piece> &out);
// the embankments and the cuttings of both sides, each run of one slope split every length metres, the pieces next to each
// other sharing a point
void SlopePieces(Axis const &line, std::array<SideProfile, 2> const &sides, std::string_view base, double length, std::vector<Piece> &out);
// a name this cut gives its pieces
bool CutAlongTracks(std::string_view name);
// the middle of a piece across it: halfway between the points of its two long edges in the middle along it, for the outlines
// BedPieces() and SlopePieces() make (one edge along, the other back). On a bend it stays on the axis where the middle of the
// outline would lie off it, towards the track beside
glm::dvec2 PieceMiddle(std::vector<glm::dvec2> const &outline);
// the name of a line from the name of a track: L132_t1_00491 -> L132 t1, zw0001_lacz_00000 -> zw0001 lacz
std::string LineName(std::string name);

// the axes of the modifiers every metre, for the borders between tracks side by side and for which modifier a piece lies along
class AxisGrid
{
  public:
	void Add(Axis const &fine, std::size_t owner);
	// on each side of the k-th point of the axis of owner, the offset from which another axis is nearer; infinite where there's none
	std::array<double, 2> Limits(Axis const &line, std::size_t k, std::size_t owner, double range) const;
	// the modifier whose axis passes nearest to the point within range, and how far; none when no axis does
	std::optional<std::pair<std::size_t, double>> NearestOwner(glm::dvec2 const &point, double range) const;

  private:
	struct Point
	{
		glm::dvec2 position;
		std::size_t owner;
		double station;
	};
	struct Query
	{
		Axis const &line;
		std::size_t k;
		std::size_t owner;
		double range;
	};

	void limitsIn(std::int64_t key, Query const &asked, std::array<double, 2> &limit) const;
	void nearestIn(std::int64_t key, glm::dvec2 const &point, double &best, std::optional<std::pair<std::size_t, double>> &nearest) const;

	std::unordered_map<std::int64_t, std::vector<Point>> m_cells;
};

} // namespace track_bed
