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
#include <functional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "model/vertex.h"
#include "world/RoadBarrier.h"

// bridges carrying a road: the deck under the surface of the road and of what lies along it, the supports it stands on, and what
// keeps the traffic on it. a bridge is a part of a piece of the road; where the bridges of two pieces meet they're one bridge.
// scenery entry, among the properties of a road:
// bridge <from>:<to>:<kind>:<spans>:<depth>:<start>:<middle>:<end>:<railing>:<material>
// from, to: m along the axis, to -1 for the end of the piece, kind: slab, girders, spans: how many the bridge has in that piece,
// depth: m from the roadway to the bottom of the deck, start, middle, end: m from the roadway to the foot of the support at the start
// of the bridge, of those between the spans and of the one at its end, railing: none, steel, wall,
// material: of the concrete, none for a plain colour.
// it's a single token past the keyword, so a release which doesn't know it reads on in step
namespace road_bridge
{

enum class kind
{
	slab, // of concrete all through
	girders // a thin slab on girders of steel
};
enum class railing
{
	none,
	steel,
	wall
};

struct entry
{
	float from{0.f};
	float to{-1.f};
	kind type{kind::slab};
	int spans{1};
	float depth{1.f};
	std::array<float, 3> feet{6.f, 6.f, 6.f}; // at the start, between the spans, at the end
	railing rails{railing::steel};
	std::string material{"none"};

	bool operator==(entry const &Other) const = default;
};

// dimensions, metres
constexpr double cornice_width{0.4}; // of the edge beam past what lies along the road
constexpr double cornice_rise{0.12}; // of its top over that
constexpr double slab_depth{0.35}; // of the edge beam and of the slab over the girders
constexpr double abutment_depth{1.0}; // of the wall at an end of a bridge, along the road
constexpr double pier_depth{0.9};
constexpr double foundation{1.0}; // the supports go this far into the ground
constexpr double wing_slope{1.5}; // metres a bank takes for a metre of its height, the wings of the abutments close it
constexpr double shortest{3.0};
constexpr double snap{0.25}; // a bridge this close to an end of the axis starts or ends at that end
constexpr int most_spans{40};

// reads an entry from the text it's kept as in a scenery. returns: false if it isn't one
bool parse(std::string_view const Text, entry &Entry);
// the text an entry is kept as
std::string format(entry const &Entry);
// brings the bridges of a piece to the form they're kept in: within the piece and within their limits, in their order along it,
// none over another. Length: of the axis, 0 if it isn't known
void normalize(std::vector<entry> &Entries, double const Length);
// where a bridge ends along the axis
double end_of(entry const &Entry, double const Length);
// the bridges of a part of a piece, between two distances from the start of its axis
std::vector<entry> part(std::vector<entry> const &Entries, double const Length, double const From, double const To);
// the same bridges for the axis laid out the other way
std::vector<entry> flipped(std::vector<entry> const &Entries, double const Length);
// the bridges of two pieces made one, the second going on from the end of the first. Length: of the axis of that piece
std::vector<entry> joined(std::vector<entry> const &First, double const Firstlength, std::vector<entry> const &Second, double const Length);
// parts of a piece which aren't on a bridge, and with Over set the ones which are
std::vector<std::pair<double, double>> stretches(std::vector<entry> const &Entries, double const Length, bool const Over);
// true if any of the range is on a bridge
bool overlaps(std::vector<entry> const &Entries, double const Length, double const From, double const To);
// distances from the start of the axis the supports between the spans stand at
std::vector<double> piers(entry const &Entry, double const Length);
// how many spans to give a bridge so none of the supports between them stands in one of the blocked ranges, as near as it gets to the
// spans of a usual length. returns: 0 if there's no such number
int fitting_spans(entry const &Entry, double const Length, std::vector<std::pair<double, double>> const &Blocked);

// a bridge of a piece, with what it takes to make its shape
struct layout
{
	entry look;
	double from{0.0};
	double to{0.0};
	std::array<bool, 2> closed{true, true}; // it really ends there: on an abutment, and not with the bridge of the next piece
	std::array<bool, 2> shared{false, false}; // the support where it meets the bridge of the next piece is put by this one
	std::array<double, 2> levels{0.0, 0.0}; // how high over the roadway what lies along its left and right edge is
	double sunk{0.06}; // of the top of the deck under the roadway
	double step{2.0}; // longest piece of the deck
	std::function<road_barrier::frame(double)> at; // cross-section at a distance from the start of the axis
	std::function<double(double, bool)> edge; // distance from the axis to where the edge beam starts, there, true for the left one
};
struct mesh
{
	std::vector<world_vertex> concrete;
	std::vector<world_vertex> steel;
};
// adds the triangles of the bridge to the mesh
void build(layout const &Layout, mesh &Mesh);

} // namespace road_bridge
