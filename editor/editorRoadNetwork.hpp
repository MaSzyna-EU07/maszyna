/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The roads of a map (editor/editorRoadData) as a network to lay: where the roads meet a junction is made, with an arm for each
// of them cut back far enough for the corners, between the junctions a road runs in arcs and straights, and where only the width
// or the surface of a road changes its two parts meet along one direction. What can't be made is left out and told of.
// Seen from above, in metres of the plan of the scenery (x to the west, z to the north); the heights are the caller's

#include <array>
#include <cstddef>
#include <functional>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

namespace road_network
{

std::size_t constexpr none{std::numeric_limits<std::size_t>::max()};

struct Road
{
	std::vector<glm::dvec2> axis;
	double width{5.0}; // m, of all of its lanes
	double tightest{6.0}; // m, the smallest radius of a bend
	int importance{0}; // where a junction has no room for all the roads, the ones of the most importance keep it
	bool paved{true};
	int lanes{1}; // each way
	bool raised{false}; // on a bridge or a viaduct: it doesn't meet what runs under it
	bool wanted{true}; // false: it's there to tell where the others meet it and are cut, it isn't laid
};

// where the roads are laid, and what's there already
struct Ground
{
	// the rectangle they're laid in; without one everywhere. A road is cut near its edge, away from its junctions and in the same
	// place whichever side of the edge is laid, so what's laid in the rectangle next to it goes on from there. A bridge is never cut:
	// one which reaches into the rectangle is laid whole
	std::optional<std::pair<glm::dvec2, glm::dvec2>> within;
	// whether there's a road, or a junction, at the place of the road given already
	std::function<bool(glm::dvec2 const &, std::size_t Road)> laid;
};

// a cubic curve, or a straight with no controls; the controls are counted from the ends they're of
struct Piece
{
	glm::dvec2 start{0.0};
	glm::dvec2 control1{0.0};
	glm::dvec2 control2{0.0};
	glm::dvec2 end{0.0};
};

// a part of a road between two places where something changes
struct Section
{
	std::size_t road{0}; // the one given
	std::vector<Piece> pieces;
	double startWidth{0.0}; // m, other than the width of the road where it meets a road of another width
};

enum class EndKind
{
	loose,
	junction, // of the network
	edge, // cut at the edge of the rectangle: a road laid on the other side goes on from it
	laid // it's to be led into a road laid before, whose axis goes through the place
};

struct RunEnd
{
	EndKind kind{EndKind::loose};
	std::size_t junction{none};
	glm::dvec2 at{0.0}; // the place it's led to: for a laid road the run ends short of it
	glm::dvec2 away{0.0}; // the way the run goes from there
};

// sections one after another, each starting where the one before ends
struct Run
{
	std::vector<Section> sections;
	std::array<RunEnd, 2> ends;
};

struct Arm
{
	std::size_t road{0};
	glm::dvec2 at{0.0};
	glm::dvec2 outwards{0.0};
};

struct Junction
{
	glm::dvec2 centre{0.0};
	std::vector<Arm> arms;
};

enum class Fault
{
	crowded, // more than four roads meet
	sharp, // a road leaves too close to another one
	shortRoad, // no room for the road between its junctions
	tightBend // laid, but its bend is tighter than the road allows
};

struct Remark
{
	Fault what{Fault::crowded};
	glm::dvec2 at{0.0};
	std::size_t road{0};
};

struct Network
{
	std::vector<Run> runs;
	std::vector<Junction> junctions;
	std::vector<Remark> remarks;
};

Network Plan(std::vector<Road> const &Roads, Ground const &On = {});

// whether a road laid at the place, with a bridge of the map over it or in it, is one of the streets of the map and not the bridge:
// its axis goes by the place no farther than that of the bridge, or hardly
bool IsStreet(glm::dvec2 const &Place, std::vector<glm::dvec2> const &Bridge, std::vector<std::vector<glm::dvec2> const *> const &Streets);

glm::dvec2 PointOf(Piece const &Of, double T);
double LengthOf(Piece const &Of);

} // namespace road_network
