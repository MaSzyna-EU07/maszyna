/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The bridges of the topographic database as models: a deck along the axis the map gives, on abutments and, where it's long, on
// piers, with a railing on both sides. The deck lies under the road or the tracks which go over it, and the ground isn't led to
// those under it. Points are the scenery's, x and z the plan and y the height, metres

#include <functional>
#include <iosfwd>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "editor/editorStructure.hpp"
#include "scene/heightmapterrain.h"

namespace bridge_plan
{

enum class Carries
{
	path,
	road,
	tracks
};

// the top of a deck: what's known of a bridge once it's made
struct Deck
{
	struct Spot
	{
		double along{0.0}; // m from the start
		double beside{0.0}; // m from the axis, positive on one side
		double top{0.0};
	};

	std::vector<glm::dvec3> line;
	double half{0.0}; // of its width

	double Length() const; // in the plan
	glm::dvec3 At(double Along) const;
	// the place of the deck over or under a point of the plan, none beyond its ends, and none further than Wider past its sides
	std::optional<Spot> Over(glm::dvec2 const &Place, double Wider = 0.0) const;
	// how far the ground reaches under the deck from an end of it, hidden there by the deck and the abutment
	double Earth() const;
	// whether what's at the point, a road or the formation of a track, goes over the bridge, past the earth of its ends; what runs
	// under the bridge doesn't
	bool Carrying(glm::dvec3 const &Point) const;
};

// the bridges of a scenery, told quickly which of them is by a place
class Decks
{
  public:
	explicit Decks(std::vector<Deck> Of);
	std::vector<Deck> const &All() const { return m_decks; }
	bool Carrying(glm::dvec3 const &Point) const;
	// whether the bed of a water goes on through a place whatever comes over the bridge: under a deck or beside it, past the earth
	// of its ends
	bool Through(glm::dvec2 const &Place) const;
	// whether what's at the point is in the way of that bed: under a bridge, or beside it
	bool InTheWay(glm::dvec3 const &Point) const;

  private:
	std::vector<Deck> m_decks;
	std::map<std::pair<int, int>, std::vector<std::size_t>> m_cells;

	std::vector<std::size_t> const &by(glm::dvec2 const &Place) const;
};

// a point of the ground changed as the bridge was put up
struct GroundPoint
{
	glm::dvec2 at{0.0};
	float before{0.0f};
	float after{0.0f};
};

// what the bridge was made with, where it was made: it may have been moved since
struct Opening
{
	Deck deck;
	std::vector<GroundPoint> ground;
};

// beside its model, the points of the deck from the place the model stands at, then the ground changed under it
void Write(std::ostream &Out, Opening const &Of, glm::dvec3 const &Origin);
std::optional<Deck> Read(std::istream &In, glm::dvec3 const &Origin);
std::optional<Opening> ReadOpening(std::istream &In);

// the deck made as wide as what goes over it needs, and moved onto its middle: Spans has the edges of that at each point of the
// line, m from the axis. What comes on from aside by an end of it does so on the bank and counts for nothing. As it was where the map
// gives it no wider than that, or where the edges are no strip along it
void Fit(Deck &Of, std::vector<std::pair<double, double>> const &Spans);

struct Site
{
	Deck deck;
	Carries carries{Carries::road};
	std::function<double(glm::dvec2 const &)> ground;
	std::function<bool(glm::dvec2 const &)> open; // whether a pier may stand there: off the tracks and the roads under the bridge
	std::string material;
	std::string steel; // of the railings; empty: a plain colour
	double tile{2.0};
};

struct Bridge
{
	structure::model mesh;
	double thickness{0.0}; // of the deck
	std::size_t piers{0};
};

Bridge Build(Site const &Of);
// of the deck of such a span between its supports
double Thickness(Carries What, double Span);

// a modifier of the terrain which led the ground over the bridge, in the parts of it before and after; none: it doesn't go over it.
// A part more gets a name with a number, one Taken doesn't know
std::optional<std::vector<heightmap::modifier>> Parted(heightmap::modifier const &Of, Deck const &By, std::function<bool(std::string const &)> const &Taken);

// the modifiers which end at both ends of the deck, led over it again as they were before Parted(): those of All which change
std::vector<heightmap::modifier> Joined(std::vector<heightmap::modifier> const &All, Deck const &By);

// the ground taken down from in and over the deck, Thickness of it; true: the height changed
bool Clear(Deck const &Of, double Thickness, glm::dvec2 const &Place, float &Height);

} // namespace bridge_plan
